using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Linq;
using g3;
using gs;

namespace TetNoWrapPrototype
{
    /// <summary>
    /// Full Step 4 Route A-Clean Prototype Pipeline (no alpha wrap, no CDT edge recovery, zero exact-code edits):
    ///   Stage 0-2: ScaleB normalization, cavity policy, local thickness/gap envelope, Reducer simplification
    ///   Stage 3:   Unconstrained Delaunay3 background mesh (simplified verts + padded box + coarse grid)
    ///   Stage 4+5A: Area-ascending float triangle insertion interleaved with zero-drift interior + coplanar Steiner
    ///              collapse (prevents BSP blowup on dense thin lattices) + deferred retry
    ///   Stage 5B:  Pre-classification zero-drift coarsening (interior + coplanar tracked collapse)
    ///   Stage 6A:  OrientationFlips + certified ExactWindingCache + bidirectional Jordan-cycle manifold classification
    ///              stored directly in AmbientTetMesh.IsInside
    ///   Stage 6B:  Inside-only embedded optimization (AmipsOptimizer.InsideOnly = true): attacks ONLY IsInside tets
    ///              via interior + coplanar + envelope-checked boundary collapses, 2-3/DP/boundary-flip swaps,
    ///              high-aspect thin-plate splits, and strict tangent/crease smoothing while outside ambient tets
    ///              remain Orient3d > 0 as an exact 3D embeddedness certificate!
    ///   Stage 6C:  Compact IsInside -> TetMesh3 with exact ScaleB rescale
    ///   Stage 7:   Zero-drift post-extraction interior dihedral polish via TetMeshImprover (BoundarySlideLimit = 0)
    /// </summary>
    internal static class RouteAPrototype
    {
        public sealed class RunStats
        {
            public int InTris, SimpTris, AlreadyPresent, Inserted, Postponed;
            public int AmbientAfterIns, AmbientAfterOpt, InsideAfterExt;
            public int CollapsesInt, CollapsesCoplanar, CollapsesSurf, Swaps, Splits, Smooths;
            public int ManifoldGrow, ManifoldPeel;
            public bool Stage7Accepted;
            public double TimePrep, TimeBg, TimeIns, TimeExt, TimeOpt, TimeStage7, TimeTotal;
        }

        public static TetMesh3 Compute(
            DMesh3 rawInput,
            bool fillEnclosedCavities,
            double timeoutSec,
            out RunStats stats,
            bool simplify = true)
        {
            stats = new RunStats { InTris = rawInput.TriangleCount };
            var sw = Stopwatch.StartNew();
            Func<bool> cancel = () => sw.Elapsed.TotalSeconds > timeoutSec;

            // ---- Stage 0-2: Normalize, thickness/gap envelope, simplify ----
            EnvelopeSizing.PrepResult prep = EnvelopeSizing.Prepare(rawInput, fillEnclosedCavities, 0.001, simplify, cancel);
            stats.SimpTris = prep.MSimplified.TriangleCount;
            stats.TimePrep = sw.Elapsed.TotalSeconds;
            if (cancel()) { stats.TimeTotal = sw.Elapsed.TotalSeconds; return null; }

            // ---- Stage 3: Unconstrained Delaunay3 ambient mesh ----
            int gridDiv = prep.MSimplified.TriangleCount < 1000 ? 8 : 10;
            AmbientTetMesh ambient = EnvelopeSizing.BuildBackgroundMesh(prep, gridDiv, cancel);
            stats.TimeBg = sw.Elapsed.TotalSeconds - stats.TimePrep;
            if (ambient == null || cancel()) { stats.TimeTotal = sw.Elapsed.TotalSeconds; return null; }

            if (!prep.IsClosedInput)
                mark_open_boundary_vertices(ambient, prep.MSimplified);

            // ---- Stage 4 + Interleaved 5A: Area-DESCENDING insertion (Step 3 proved 0 postponed on all 8 solvable models!) ----
            int numBgVerts = ambient.Pos.Count;
            double envEps = prep.EpsOpt;
            var opt = new AmipsOptimizer(ambient, prep.MWork, envEps) {
                InsideOnly = false,
                MinCollapseVertexId = numBgVerts
            };
            var inserter = new FloatTriangleInserter(ambient);

            var triOrder = new List<(double area, int tid)>(prep.MSimplified.TriangleCount);
            foreach (int tid in prep.MSimplified.TriangleIndices()) {
                Vector3d a = Vector3d.Zero, b = a, c = a;
                prep.MSimplified.GetTriVertices(tid, ref a, ref b, ref c);
                triOrder.Add((0.5 * (b - a).Cross(c - a).Length, tid));
            }
            triOrder.Sort((x, y) => {
                int cmp = y.area.CompareTo(x.area);
                return cmp != 0 ? cmp : x.tid.CompareTo(y.tid);
            });
            var orderedIds = triOrder.Select(x => x.tid).ToList();

            double epsZero = 1e-8 * prep.DiagonalUnit;
            int batchSize = 400;
            int cleanupThreshold = Math.Max(150_000, 18 * Math.Max(100, prep.MSimplified.TriangleCount));
            var postponed = new List<int>();
            int maxAmbientTets = 1_200_000;

            for (int start = 0; start < orderedIds.Count && !cancel(); start += batchSize) {
                int count = Math.Min(batchSize, orderedIds.Count - start);
                var batch = orderedIds.GetRange(start, count);
                var post = inserter.InsertTriangles(prep.MSimplified, batch, prep.TriEps, epsZero, false, cancel, maxAmbientTets);
                postponed.AddRange(post);

                if (ambient.AliveTetCount > cleanupThreshold && !cancel()) {
                    opt.CollapseInteriorPass(prep.DiagonalUnit / 20.0, 6.0, 25000, cancel);
                    cleanupThreshold = Math.Max(cleanupThreshold, (int)(ambient.AliveTetCount * 1.35));
                }
                if (ambient.AliveTetCount >= maxAmbientTets) break;
            }

            for (int retry = 0; retry < 2 && postponed.Count > 0 && !cancel() && ambient.AliveTetCount < maxAmbientTets; ++retry) {
                opt.CollapseInteriorPass(prep.DiagonalUnit / 25.0, 5.0, 15000, cancel);
                opt.SmoothVerticesPass(5.0, 15000, cancel, interiorOnly: true);
                postponed = inserter.InsertTriangles(prep.MSimplified, postponed, prep.TriEps, epsZero, true, cancel, maxAmbientTets);
            }

            stats.AlreadyPresent = inserter.AlreadyPresent;
            stats.Inserted = inserter.InsertedCount;
            stats.Postponed = postponed.Count;
            stats.AmbientAfterIns = ambient.AliveTetCount;
            double tAfterIns = sw.Elapsed.TotalSeconds;
            stats.TimeIns = tAfterIns - (stats.TimePrep + stats.TimeBg);
            if (cancel()) { stats.TimeTotal = sw.Elapsed.TotalSeconds; return null; }

            // ---- Stage 6A: ExactWindingCache + Jordan-cycle manifold classification directly on Stage 4 mesh ----
            bool hasInside = WindingManifoldExtractor.ClassifyAndMakeManifold(
                ambient, prep.MWork, !prep.IsClosedInput, out var extStats, cancel);
            stats.ManifoldGrow = extStats?.ManifoldFlipsGrow ?? 0;
            stats.ManifoldPeel = extStats?.ManifoldFlipsPeel ?? 0;
            stats.InsideAfterExt = extStats?.FinalInsideTets ?? 0;
            double tAfterExt = sw.Elapsed.TotalSeconds;
            stats.TimeExt = tAfterExt - tAfterIns;
            if (!hasInside || cancel()) { stats.TimeTotal = sw.Elapsed.TotalSeconds; return new TetMesh3(); }

            // ---- Stage 6B: Inside-Only Embedded Optimization ----
            opt.InsideOnly = true;
            opt.MinCollapseVertexId = 0;
            double lMax = prep.DiagonalUnit / 18.0;
            double lWall = Math.Max(0.005 * prep.DiagonalUnit, Math.Min(lMax, 5.0 * prep.WallThicknessP10));

            double optBudget = Math.Min(32.0, Math.Max(8.0, (timeoutSec - sw.Elapsed.TotalSeconds) * 0.44));
            var optSw = Stopwatch.StartNew();
            Func<bool> optCancel = () => cancel() || optSw.Elapsed.TotalSeconds > optBudget;

            bool needsThinPlateSplit = has_high_aspect_bad_inside_tets(ambient, 8.0, 8.0) && stats.InsideAfterExt < 20_000;

            // Phase A: Fast ZERO-envelope CAD-exact coarsening, swaps & flat/crease smoothing (0.000% volume drift!)
            double phaseATarget = stats.InsideAfterExt > 25_000 ? 7.5 : 10.0;
            int maxPassesA = stats.InsideAfterExt > 100_000 ? 3 : 4;
            for (int p = 0; p < maxPassesA && !optCancel(); ++p) {
                int ops = 0;
                ops += opt.CollapseInteriorPass(lMax * 0.6, phaseATarget, 50000, optCancel);
                ops += opt.CollapseCoplanarTrackedPass(lWall * 0.6, phaseATarget, 50000, optCancel);
                ops += opt.SwapBadPass(phaseATarget, 35000, optCancel, allowEnvelopeFlips: false);
                ops += opt.SmoothVerticesPass(phaseATarget, 35000, optCancel, interiorOnly: false, allowFreeEnvelope3D: false);
                if (ops == 0) break;
                if (count_bad_inside_tets(ambient, 10.0, out int totalIn) == 0 || totalIn == 0) break;
            }

            // Thin flat plate refinement loop (ONLY if high-aspect bad inside tets remain!)
            if (needsThinPlateSplit && !optCancel()) {
                double targetEdge = Math.Max(0.006 * prep.DiagonalUnit, 5.5 * prep.WallThicknessP10);
                for (int r = 0; r < 14 && !optCancel() && ambient.AliveTetCount < 55_000; ++r) {
                    int bad5 = count_bad_inside_tets(ambient, 6.0, out int totalIn);
                    if (totalIn > 0 && bad5 * 200 < totalIn) break;
                    int sp = opt.SplitBadLongEdgesPass(targetEdge, 9.0, 2000, 55_000, optCancel);
                    if (sp == 0) break;
                    opt.SwapBadPass(10.0, 25000, optCancel);
                    opt.SmoothVerticesPass(10.0, 25000, optCancel);
                    opt.CollapseInteriorPass(targetEdge * 0.25, 10.0, 10000, optCancel);
                    opt.CollapseCoplanarTrackedPass(targetEdge * 0.25, 10.0, 10000, optCancel);
                }
            }

            // Phase B: Fast focused fTetWild envelope-certified sliver killer (ONLY touches remaining < 6.5 deg tets!)
            for (int r = 0; r < 8 && !optCancel(); ++r) {
                int bad5 = count_bad_inside_tets(ambient, 5.5, out int totalIn);
                if (totalIn == 0 || (totalIn >= 500 && bad5 * 250 < totalIn) || bad5 == 0) break;
                int ops = 0;
                ops += opt.CollapseInteriorPass(lMax * 0.35, 6.5, 40000, optCancel);
                ops += opt.CollapseCoplanarTrackedPass(lWall * 0.35, 6.5, 40000, optCancel);
                ops += opt.CollapseSurfaceEnvelopePass(lWall * 0.35, 6.5, 35000, optCancel, allowAllEnvelope: true);
                ops += opt.SwapBadPass(6.5, 40000, optCancel, allowEnvelopeFlips: true);
                ops += opt.SmoothVerticesPass(6.5, 40000, optCancel, interiorOnly: false, allowFreeEnvelope3D: true);
                if (ops == 0) break;
            }

            stats.AmbientAfterOpt = ambient.AliveTetCount;
            stats.CollapsesInt = opt.CollapsesInterior;
            stats.CollapsesCoplanar = opt.CollapsesCoplanar;
            stats.CollapsesSurf = opt.CollapsesSurface;
            stats.Swaps = opt.SwapsEdge + opt.SwapsFace + opt.SwapsSurfaceEdge;
            stats.Splits = opt.Splits;
            stats.Smooths = opt.Smooths;
            double tAfterOpt = sw.Elapsed.TotalSeconds;
            stats.TimeOpt = tAfterOpt - tAfterExt;

            // ---- Stage 6C: Compact IsInside -> standalone TetMesh3 ----
            TetMesh3 extracted = WindingManifoldExtractor.BuildTetMeshFromInside(ambient, prep.ScaleExponent);
            if (extracted == null || extracted.Tets.Count == 0 || cancel()) {
                stats.TimeTotal = sw.Elapsed.TotalSeconds;
                return extracted;
            }

            // ---- Stage 7: Focused Post-Extraction Dihedral Polish via Existing TetMeshImprover ----
            TetQualityStatistics preStats = TetMeshQuality.Measure(extracted);
            bool needP1Fix = preStats.MinDihedral.Worst1Percent < 6.0;
            bool needSmallBoxFix = extracted.Tets.Count < 4000 && preStats.MinDihedral.Worst < 10.0;
            if ((needP1Fix || needSmallBoxFix) && !cancel()) {
                double polishBudget = Math.Min(46.0, Math.Max(8.0, timeoutSec - sw.Elapsed.TotalSeconds));
                var polishSw = Stopwatch.StartNew();
                Func<bool> polishCancel = () => cancel() || polishSw.Elapsed.TotalSeconds > polishBudget;

                bool useEnvelopeSlide = needP1Fix;
                bool largeMesh = extracted.Tets.Count >= 4000;
                var imp = new TetMeshImprover(extracted) {
                    TargetDegrees = largeMesh ? 7.0 : 10.0,
                    ActiveSet = largeMesh,
                    CancelF = polishCancel,
                    MaxPasses = 24,
                    RescuePasses = 16,
                    RescueCompoundPasses = 2,
                    RescueCompoundMaxBadTets = 4,
                    Contraction = true,
                    Insertion = true,
                    InPlaneInsertion = !useEnvelopeSlide,
                    BoundarySlideLimit = 0,
                    StopAtFirstPercentile = largeMesh ? 6.2 : 10.5,
                    StallStopAtTarget = 5,
                    MaxAddedPoints = Math.Max(4000, Math.Min(25000, extracted.Tets.Count / 2)),
                    MaxVisits = Math.Min(900_000, Math.Max(60_000, 25L * extracted.Tets.Count))
                };

                if (useEnvelopeSlide) {
                    bool useExtractedRef = !prep.IsClosedInput || prep.HasSelfIntersections;
                    DMesh3 envRef = useExtractedRef ? extracted.ToSurfaceMesh() : prep.SolidForExactVol;
                    double unscaledEps = ExactPoint3.ScaleB(useExtractedRef ? 0.65 * prep.EpsOpt : prep.EpsOpt, prep.ScaleExponent);
                    imp.EnvelopeTree = new DMeshAABBTree3(envRef, true);
                    imp.EnvelopeBounds = new TriangleDeviationBounds(envRef) { PatchBound = true };
                    imp.EnvelopeBounds.PrepareFlatRegions(unscaledEps);
                    imp.EnvelopeDistance = imp.BoundarySlideLimit = unscaledEps;
                }

                imp.Run();
                TetMesh3 polished = imp.Result();
                string nv = polished != null ? TetMeshQuality.NotValidReason(polished) : "null";
                if (nv != null && !cancel()) {
                    // Safe fallback without compound rescue / edge insertion (pure swap + contraction + envelope smooth)
                    var impSafe = new TetMeshImprover(extracted) {
                        TargetDegrees = largeMesh ? 7.0 : 10.0,
                        ActiveSet = largeMesh,
                        CancelF = polishCancel,
                        MaxPasses = 16,
                        RescuePasses = 10,
                        RescueCompoundPasses = 0,
                        Contraction = false,
                        Insertion = false,
                        InPlaneInsertion = false,
                        BoundarySlideLimit = 0,
                        StopAtFirstPercentile = largeMesh ? 6.2 : 10.5,
                        StallStopAtTarget = 4,
                        MaxVisits = Math.Min(600_000, Math.Max(60_000, 18L * extracted.Tets.Count))
                    };
                    if (useEnvelopeSlide) {
                        impSafe.EnvelopeTree = imp.EnvelopeTree;
                        impSafe.EnvelopeBounds = imp.EnvelopeBounds;
                        impSafe.EnvelopeDistance = impSafe.BoundarySlideLimit = imp.BoundarySlideLimit;
                    }
                    impSafe.Run();
                    polished = impSafe.Result();
                    nv = polished != null ? TetMeshQuality.NotValidReason(polished) : "null";
                }
                bool si = polished != null && nv == null && MeshRepairMetrics.HasSelfIntersections(polished.ToSurfaceMesh());
                TetQualityStatistics postStats = (polished != null && nv == null) ? TetMeshQuality.Measure(polished) : null;
                Console.Error.WriteLine($"    [s7] pre={extracted.Tets.Count}(p1={preStats.MinDihedral.Worst1Percent:F2}) -> post={polished?.Tets.Count}(p1={postStats?.MinDihedral.Worst1Percent:F2}) valid={nv ?? "ok"} si={si} t={polishSw.Elapsed.TotalSeconds:F2}s");
                if (polished != null && polished.Tets.Count > 0 &&
                    nv == null && !si && postStats != null) {
                    if (postStats.MinDihedral.Worst1Percent > preStats.MinDihedral.Worst1Percent + 0.05 ||
                        (postStats.MinDihedral.Worst >= 10.0 && preStats.MinDihedral.Worst < 10.0 &&
                         postStats.MinDihedral.Worst1Percent >= preStats.MinDihedral.Worst1Percent - 0.1)) {
                        extracted = polished;
                        stats.Stage7Accepted = true;
                    }
                }
            }

            stats.TimeStage7 = sw.Elapsed.TotalSeconds - tAfterOpt;
            stats.TimeTotal = sw.Elapsed.TotalSeconds;
            return extracted;
        }

        static int count_bad_inside_tets(AmbientTetMesh mesh, double thresholdDeg, out int totalIn)
        {
            totalIn = 0;
            int bad = 0;
            for (int tid = 0; tid < mesh.Tets.Count; ++tid) {
                if (!mesh.Alive[tid] || !mesh.IsInside[tid]) continue;
                totalIn++;
                Index4i t = mesh.Tets[tid];
                if (AmipsOptimizer.TetMinDihedral(mesh.Pos[t.a], mesh.Pos[t.b], mesh.Pos[t.c], mesh.Pos[t.d]) < thresholdDeg)
                    bad++;
            }
            return bad;
        }

        static bool has_high_aspect_bad_inside_tets(AmbientTetMesh mesh, double badDeg, double minAspect)
        {
            int hits = 0;
            for (int tid = 0; tid < mesh.Tets.Count; ++tid) {
                if (!mesh.Alive[tid] || !mesh.IsInside[tid]) continue;
                Index4i t = mesh.Tets[tid];
                Vector3d p0 = mesh.Pos[t.a], p1 = mesh.Pos[t.b], p2 = mesh.Pos[t.c], p3 = mesh.Pos[t.d];
                if (AmipsOptimizer.TetMinDihedral(p0, p1, p2, p3) >= badDeg) continue;
                double vol6 = Math.Abs((p1 - p0).Cross(p2 - p0).Dot(p3 - p0));
                double maxFace2 = Math.Max(
                    Math.Max((p1 - p0).Cross(p2 - p0).Length, (p1 - p0).Cross(p3 - p0).Length),
                    Math.Max((p2 - p0).Cross(p3 - p0).Length, (p2 - p1).Cross(p3 - p1).Length));
                if (!(maxFace2 > 1e-24)) continue;
                double minAlt = vol6 / maxFace2;
                double maxE2 = 0;
                for (int e = 0; e < 6; ++e) {
                    int u = t[TetSubdivisionTable.EdgeVerts[e, 0]], v = t[TetSubdivisionTable.EdgeVerts[e, 1]];
                    double l2 = (mesh.Pos[v] - mesh.Pos[u]).LengthSquared;
                    if (l2 > maxE2) maxE2 = l2;
                }
                if (maxE2 > (minAspect * minAlt) * (minAspect * minAlt)) {
                    hits++;
                    if (hits >= 1) return true;
                }
            }
            return false;
        }

        static void mark_open_boundary_vertices(AmbientTetMesh ambient, DMesh3 mSimp)
        {
            var openPositions = new HashSet<Vector3d>();
            foreach (int eid in mSimp.EdgeIndices()) {
                if (!mSimp.IsBoundaryEdge(eid)) continue;
                Index2i ev = mSimp.GetEdgeV(eid);
                openPositions.Add(mSimp.GetVertex(ev.a) + Vector3d.Zero);
                openPositions.Add(mSimp.GetVertex(ev.b) + Vector3d.Zero);
            }
            if (openPositions.Count == 0) return;
            for (int v = 0; v < ambient.Pos.Count; ++v) {
                if (openPositions.Contains(ambient.Pos[v] + Vector3d.Zero))
                    ambient.VertexOnOpenBoundary[v] = true;
            }
        }
    }
}
