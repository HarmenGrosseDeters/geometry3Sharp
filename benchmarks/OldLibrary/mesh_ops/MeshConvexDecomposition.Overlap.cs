// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Threading;
using g3;

// Convex decomposition: resolving overlaps between the hulls of sibling pieces
namespace gs
{
    public partial class MeshConvexDecomposition
    {
        // The first pair of live pieces whose hulls overlap.
        static bool FindOverlap(List<WorkingPiece> leaves, double contactTol, out int first, out int second)
        {
            for (int i = 0; i < leaves.Count; ++i) {
                if (!leaves[i].Alive) continue;
                for (int j = i + 1; j < leaves.Count; ++j) {
                    if (leaves[j].Alive && HullsOverlapInterior(leaves[i].HullObj, leaves[j].HullObj, contactTol)) {
                        first = i;
                        second = j;
                        return true;
                    }
                }
            }
            first = second = -1;
            return false;
        }

        // Stage 1: exact-style touch/degenerate repair with zero ULP rounding drift.
        // Stage 2: fallback ULP rounding on a fresh copy, accepting only if clean and volume-preserving (<= 1e-4).
        // MeshRoundingRepair.MaxDisplacement and DegenerateArea are dimensionless relative factors.
        internal static bool TryRepairCallerFramePart(ref DMesh3 partOut)
        {
            DMesh3 stage1 = new DMesh3(partOut);
            var repair1 = new MeshRoundingRepair(stage1) {
                SharedPositionsTouch = true,
                UlpFactor = 0,
                AbsoluteTolerance = 0,
                MaxDisplacement = 1e-5,
                DegenerateArea = 1e-12
            };
            repair1.Apply();
            bool s1Clean = string.IsNullOrEmpty(MeshRobustRepair.NotCleanReason(stage1, checkSelfIntersections: true));
            if (s1Clean) {
                partOut = stage1;
                return true;
            }

            double volBefore = SignedVolume(partOut);
            DMesh3 stage2 = new DMesh3(partOut);
            var repair2 = new MeshRoundingRepair(stage2) {
                SharedPositionsTouch = true,
                UlpFactor = 256,
                MaxDisplacement = 1e-5,
                DegenerateArea = 1e-12
            };
            repair2.Apply();
            bool s2Clean = string.IsNullOrEmpty(MeshRobustRepair.NotCleanReason(stage2, checkSelfIntersections: true));
            double volAfter = s2Clean ? SignedVolume(stage2) : 0.0;
            if (s2Clean && volBefore > 0.0 && Math.Abs(volAfter - volBefore) / volBefore <= 1e-4) {
                partOut = stage2;
                return true;
            }

            partOut = stage1;
            return false;
        }

        // Deterministically split non-convex leaves whose hulls overlap a sibling hull's interior
        // (e.g., an enclosing C-bracket whose hull swallows a disjoint convex post).
        void ResolveHullOverlaps(
            List<WorkingPiece> leaves,
            int pieceLimit,
            bool cutAtOwnEdges,
            double tauWork,
            double rootDiamWork,
            out bool overlapBudgetHit,
            out bool cancelled,
            out long splitsPerformed,
            ref long exactCutAttempts)
        {
            overlapBudgetHit = false;
            cancelled = false;
            splitsPerformed = 0;

            double contactTol = 1e-9 * rootDiamWork;
            int maxSplits = Math.Max(pieceLimit, 1);
            StageProgressReporter rep = activeProgress;
            string ovStage = rep != null ? ProgressStageName("resolve_overlaps") : null;
            if (rep != null) {
                rep.BeginStage(ovStage, 0);
                if (IsCancelled()) {
                    cancelled = true;
                    return;
                }
            }

            for (int iter = 0; iter < maxSplits; ++iter) {
                if (IsCancelled()) {
                    cancelled = true;
                    return;
                }
                if (rep != null && iter > 0) {
                    rep.ReportIndeterminate(ovStage, (int)splitsPerformed);
                    if (IsCancelled()) {
                        cancelled = true;
                        return;
                    }
                }

                int liveCount = 0;
                for (int i = 0; i < leaves.Count; ++i) {
                    if (!leaves[i].Alive) continue;
                    liveCount++;
                }
                if (!FindOverlap(leaves, contactTol, out int ovI, out int ovJ))
                    return; // Zero pairwise interior overlaps remaining.

                WorkingPiece wi = leaves[ovI];
                WorkingPiece wj = leaves[ovJ];
                bool iConvex = wi.Concavity <= 0.0 && ConvexHull3.IsClosedMeshConvex(wi.Part);
                bool jConvex = wj.Concavity <= 0.0 && ConvexHull3.IsClosedMeshConvex(wj.Part);

                if (iConvex && jConvex) {
                    overlapBudgetHit = true;
                    return;
                }

                // Pick the non-convex leaf to split (if both non-convex, larger concavity, tie-break excess volume, then lower index).
                int targetIdx, otherIdx;
                if (iConvex) {
                    targetIdx = ovJ; otherIdx = ovI;
                } else if (jConvex) {
                    targetIdx = ovI; otherIdx = ovJ;
                } else {
                    int c = wi.Concavity.CompareTo(wj.Concavity);
                    if (c > 0) {
                        targetIdx = ovI; otherIdx = ovJ;
                    } else if (c < 0) {
                        targetIdx = ovJ; otherIdx = ovI;
                    } else {
                        double exI = wi.HullVolume - wi.PartVolume;
                        double exJ = wj.HullVolume - wj.PartVolume;
                        if (exJ > exI) { targetIdx = ovJ; otherIdx = ovI; }
                        else { targetIdx = ovI; otherIdx = ovJ; }
                    }
                }

                WorkingPiece target = leaves[targetIdx];
                WorkingPiece other = leaves[otherIdx];

                if (liveCount >= pieceLimit || target.Depth >= MaxDepth) {
                    overlapBudgetHit = true;
                    return;
                }

                // Build candidate planes: first facets of other.HullObj that strictly separate vertices of target.Part.
                var candidates = BuildSeparatingFacetPlanes(target.Part, other.HullObj, contactTol);
                bool splitDone = false;
                if (cutAtOwnEdges) {
                    if (candidates.Count > MaxOverlapCuts)
                        candidates.RemoveRange(MaxOverlapCuts, candidates.Count - MaxOverlapCuts);
                    candidates.AddRange(ExtractConcaveEdgePlanes(target.Part, rootDiamWork, 12));
                }

                if (candidates.Count > 0) {
                    splitDone = TryCommitOverlapSplit(
                        leaves, pieceLimit, targetIdx, other.HullObj, candidates, liveCount,
                        tauWork, rootDiamWork, contactTol,
                        out bool hitBudget, out bool splitCancel, ref exactCutAttempts, cutAtOwnEdges);
                    if (splitCancel) { cancelled = true; return; }
                    if (hitBudget) { overlapBudgetHit = true; return; }
                }

                if (!splitDone) {
                    // Fallback: search cutting planes on target at half the target concavity threshold.
                    Vector3d a0, a1, a2;
                    if (PlaneSearchMode == ConvexPlaneSearchMode.WorldAxes) {
                        a0 = Vector3d.AxisX; a1 = Vector3d.AxisY; a2 = Vector3d.AxisZ;
                    } else {
                        PcaFrameResult pca = ComputeDeterministicPcaFrame(target.Part, target.HullObj.HullVertices);
                        a0 = pca.Axis0; a1 = pca.Axis1; a2 = pca.Axis2;
                    }
                    ProbePiece probe = ProbePiece.FromDMesh(target.Part);
                    var ranked = SearchRankedPlanes(target.Part, probe, target.Concavity, a0, a1, a2, 0.5 * tauWork, rootDiamWork, target.Depth, out bool searchCancel);
                    if (searchCancel || IsCancelled()) { cancelled = true; return; }
                    if (ranked.Count > 0) {
                        splitDone = TryCommitOverlapSplit(
                            leaves, pieceLimit, targetIdx, other.HullObj, ranked, liveCount,
                            tauWork, rootDiamWork, contactTol,
                            out bool hitBudget, out bool splitCancel, ref exactCutAttempts, cutAtOwnEdges);
                        if (splitCancel) { cancelled = true; return; }
                        if (hitBudget) { overlapBudgetHit = true; return; }
                    }
                }

                if (!splitDone) {
                    // Could not make progress splitting target away from other.
                    // Try the other leaf if it is also non-convex.
                    bool otherConvex = targetIdx == ovI ? jConvex : iConvex;
                    if (!otherConvex && other.Depth < MaxDepth) {
                        var altCands = BuildSeparatingFacetPlanes(other.Part, target.HullObj, contactTol);
                        if (altCands.Count > 0) {
                            splitDone = TryCommitOverlapSplit(
                                leaves, pieceLimit, otherIdx, target.HullObj, altCands, liveCount,
                                tauWork, rootDiamWork, contactTol,
                                out bool hitBudget, out bool splitCancel, ref exactCutAttempts, cutAtOwnEdges);
                            if (splitCancel) { cancelled = true; return; }
                            if (hitBudget) { overlapBudgetHit = true; return; }
                        }
                    }
                }

                if (!splitDone)
                    return; // Caller-frame overlap check will report CutFailed cleanly.

                splitsPerformed++;
            }

            overlapBudgetHit = true;
        }

        // Propose outward-facing facet planes of `otherHull` that strictly split `targetPart`,
        // ranked canonically by how cleanly they divide `targetPart`'s vertices.
        static List<CuttingPlane> BuildSeparatingFacetPlanes(DMesh3 targetPart, ConvexHull3 otherHull, double contactTol)
        {
            var result = new List<CuttingPlane>();
            if (otherHull == null || otherHull.HullFacets == null || otherHull.HullFacets.Length == 0)
                return result;

            var tVerts = new List<Vector3d>();
            foreach (int vid in UsedVertexIdsSorted(targetPart))
                tVerts.Add(targetPart.GetVertex(vid));
            if (tVerts.Count < 4)
                return result;

            double diag = Math.Max(UsedBounds(targetPart).DiagonalLength, 1e-12);
            double minSideDist = Math.Max(contactTol, 1e-9 * diag);

            Vector3d[] ov = otherHull.HullVertices;
            var scored = new List<(CuttingPlane Plane, int NegCount, int PosCount, double MaxOutDist)>();

            for (int fi = 0; fi < otherHull.HullFacets.Length; ++fi) {
                int[] f = otherHull.HullFacets[fi];
                Vector3d a = ov[f[0]], b = ov[f[1]], c = ov[f[2]];
                Vector3d nRaw = (b - a).Cross(c - a);
                double nLen = nRaw.Length;
                if (nLen <= 0.0 || !IsFinite(nLen))
                    continue;
                Vector3d n = nRaw / nLen;
                double offset = n.Dot(a);

                bool dup = false;
                for (int si = 0; si < scored.Count; ++si) {
                    CuttingPlane prev = scored[si].Plane;
                    if (prev.Normal.Dot(n) > 1.0 - 1e-10 && Math.Abs(prev.Offset - offset) <= 1e-8 * diag) {
                        dup = true;
                        break;
                    }
                }
                if (dup) continue;

                int negCount = 0, posCount = 0;
                double maxOut = 0.0;
                double maxIn = 0.0;
                for (int vi = 0; vi < tVerts.Count; ++vi) {
                    double d = n.Dot(tVerts[vi]) - offset;
                    if (d > minSideDist) {
                        posCount++;
                        if (d > maxOut) maxOut = d;
                    } else if (d < -minSideDist) {
                        negCount++;
                        if (-d > maxIn) maxIn = -d;
                    }
                }

                // Must strictly split targetPart with meaningful extent on both sides.
                if (posCount > 0 && negCount > 0 && maxOut > minSideDist && maxIn > minSideDist) {
                    scored.Add((new CuttingPlane(n, offset, 0.0, isConcaveEdge: false), negCount, posCount, maxOut));
                }
            }

            // Sort canonically: prefer well-balanced splits with large outside protrusion first.
            scored.Sort((x, y) => {
                int minX = Math.Min(x.NegCount, x.PosCount);
                int minY = Math.Min(y.NegCount, y.PosCount);
                int c = minY.CompareTo(minX);
                if (c != 0) return c;
                c = y.MaxOutDist.CompareTo(x.MaxOutDist);
                if (c != 0) return c;
                c = x.Plane.Normal.x.CompareTo(y.Plane.Normal.x);
                if (c != 0) return c;
                c = x.Plane.Normal.y.CompareTo(y.Plane.Normal.y);
                if (c != 0) return c;
                c = x.Plane.Normal.z.CompareTo(y.Plane.Normal.z);
                if (c != 0) return c;
                return x.Plane.Offset.CompareTo(y.Plane.Offset);
            });

            int keep = Math.Min(scored.Count, 16);
            for (int i = 0; i < keep; ++i)
                result.Add(scored[i].Plane);
            return result;
        }

        // Smallest share of the volume that a cut takes off without being a sliver. In the overlap step the facet planes of a curved hull can shave off slivers of a
        // millionth of the volume until MaxDepth, while another plane or a cut of the other piece solves it; the search has a similar case.
        internal const double MinSeparatedShare = 0.02;

        const int MaxOverlapCuts = 6;

        internal bool TryCommitOverlapSplit(
            List<WorkingPiece> leaves,
            int pieceLimit,
            int targetIdx,
            ConvexHull3 otherHull,
            List<CuttingPlane> candidates,
            int liveCount,
            double tauWork,
            double rootDiamWork,
            double contactTol,
            out bool hitBudget,
            out bool cancelled,
            ref long exactCutAttempts,
            bool leastExcess = false)
        {
            hitBudget = false;
            cancelled = false;
            WorkingPiece target = leaves[targetIdx];

            // Try candidates that succeed in ExactPlaneCut and strictly separate at least one child from otherHull.
            // Screen cheaply with HullsOverlapInterior + Dir1 probe concavity; run certified Hausdorff only on the winner.
            List<WorkingPiece> bestChildren = null;
            int bestOvWithOther = int.MaxValue;
            int bestOverTau = 1;
            double bestOvVolume = double.PositiveInfinity;
            double bestMaxConc = double.PositiveInfinity;
            bool anyExceededLimit = false;

            double bestExcess = double.PositiveInfinity;
            int tryLimit = leastExcess ? candidates.Count : Math.Min(candidates.Count, MaxOverlapCuts);
            var singlePlane = new List<CuttingPlane>(1);
            for (int ci = 0; ci < tryLimit; ++ci) {
                if (IsCancelled()) { cancelled = true; return false; }
                singlePlane.Clear();
                singlePlane.Add(candidates[ci]);
                if (!TryCommitExactCut(target.Part, singlePlane, VolumeWeight,
                    out List<DMesh3> negComps, out List<DMesh3> posComps, out _, out _, ref exactCutAttempts, cutPastFilms)) {
                    continue;
                }
                filmsCut |= LeavesFilm(target.Part, negComps, posComps);

                int childCount = negComps.Count + posComps.Count;
                if (liveCount - 1 + childCount > pieceLimit) {
                    anyExceededLimit = true;
                    continue;
                }

                var children = new List<WorkingPiece>(childCount);
                bool childrenValid = true;
                int ovWithOther = 0;
                double ovVolume = 0.0;

                // Pass 1: build hulls and check overlap first (skip immediately if no child separates from otherHull).
                for (int side = 0; side < 2 && childrenValid; ++side) {
                    var comps = side == 0 ? negComps : posComps;
                    for (int k = 0; k < comps.Count; ++k) {
                        DMesh3 cm = comps[k];
                        double pVol = SignedVolume(cm);
                        if (pVol <= 0.0) { childrenValid = false; break; }
                        var ch = new ConvexHull3(cm) { BuildMesh = true, MergeCoplanarFaces = true };
                        if (!ch.Compute() || ch.Result == null) { childrenValid = false; break; }
                        if (HullsOverlapInterior(ch, otherHull, contactTol)) {
                            ovWithOther++;
                            ovVolume += pVol;
                        }

                        children.Add(new WorkingPiece {
                            Part = cm,
                            HullObj = ch,
                            HullMesh = ch.Result,
                            PartVolume = pVol,
                            HullVolume = ch.Volume,
                            Depth = target.Depth + 1,
                            Body = target.Body,
                            Bounds = PointsBounds(ch.HullVertices)
                        });
                    }
                }

                if (!childrenValid || ovWithOther >= childCount || (ovWithOther > 0 && ovVolume > (1.0 - MinSeparatedShare) * target.PartVolume))
                    continue;

                // Pass 2: fast Dir1 probe concavity for candidate ranking.
                double maxChildConc = 0.0;
                for (int k = 0; k < children.Count; ++k) {
                    WorkingPiece wp = children[k];
                    if (ConvexHull3.IsClosedMeshConvex(wp.Part)) {
                        wp.Concavity = 0.0;
                        wp.HbLow = 0.0;
                        wp.HbHigh = 0.0;
                        wp.Rv = 0.0;
                        wp.Certified = true;
                    } else {
                        ProbeConcavityResult pr = ComputeProbeConcavity(
                            ProbePiece.FromDMesh(wp.Part), VolumeWeight, Math.Min(SamplePointCount, 512),
                            computeHb: true, computeDir2: false, hullOverride: wp.HullObj);
                        wp.Concavity = pr.Concavity;
                        wp.HbLow = pr.BoundaryHausdorff;
                        wp.HbHigh = pr.BoundaryHausdorff;
                        wp.Rv = pr.VolumeConcavityRv;
                        wp.Certified = false;
                    }
                    if (wp.Concavity > maxChildConc)
                        maxChildConc = wp.Concavity;
                }

                int overTau = maxChildConc > tauWork ? 1 : 0;
                if (leastExcess) {
                    // All candidates are compared: a cut that separates the hulls, then one within the threshold, then the least volume of the hulls
                    // outside the pieces. The facets of a round pin shave the piece around it many times; its own slot divides it once.
                    double excess = 0.0;
                    foreach (WorkingPiece wp in children)
                        excess += wp.HullVolume - wp.PartVolume;
                    int overlaps = Math.Min(ovWithOther, 1);
                    if (overlaps < bestOvWithOther || (overlaps == bestOvWithOther && (overTau < bestOverTau || (overTau == bestOverTau && excess < bestExcess)))) {
                        bestOvWithOther = overlaps;
                        bestOverTau = overTau;
                        bestExcess = excess;
                        bestChildren = children;
                    }
                    continue;
                }
                if (ovWithOther < bestOvWithOther ||
                    (ovWithOther == bestOvWithOther && (overTau < bestOverTau ||
                    (overTau == bestOverTau && (ovVolume < bestOvVolume || (ovVolume == bestOvVolume && maxChildConc < bestMaxConc)))))) {
                    bestOvVolume = ovVolume;
                    bestOvWithOther = ovWithOther;
                    bestOverTau = overTau;
                    bestMaxConc = maxChildConc;
                    bestChildren = children;
                    // If zero children overlap otherHull and all are within concavity threshold, take immediately.
                    if (bestOvWithOther == 0 && bestOverTau == 0)
                        break;
                }
            }

            if (bestChildren != null) {
                // Certify only the winning non-convex children once.
                for (int k = 0; k < bestChildren.Count; ++k) {
                    WorkingPiece wp = bestChildren[k];
                    if (!wp.Certified && CertifyConcavity) {
                        bool ok = VerifyConcavityCertified(
                            wp.Part, wp.HullMesh, wp.HullVolume, wp.PartVolume,
                            VolumeWeight, tauWork, rootDiamWork,
                            out double hbLow, out double hbHigh, out double rv, out double conc, out _, IsCancelled);
                        if (OverlapCertifyFailsTestHook)
                            ok = false;
                        if (!ok) {
                            if (IsCancelled()) { cancelled = true; return false; }
                            wp.HbHigh = double.PositiveInfinity;
                            wp.Certified = false;
                            wp.Concavity = double.PositiveInfinity;   // (nothing is known about it: it must not pass the final check)
                            continue;
                        }
                        wp.HbLow = hbLow;
                        wp.HbHigh = hbHigh;
                        wp.Rv = rv;
                        wp.Concavity = conc;
                        wp.Certified = IsFinite(hbHigh) && hbHigh < double.MaxValue * 0.5;
                    }
                }

                target.Alive = false;
                for (int i = 0; i < bestChildren.Count; ++i)
                    leaves.Add(bestChildren[i]);
                return true;
            }

            if (anyExceededLimit)
                hitBudget = true;
            return false;
        }
    }
}
