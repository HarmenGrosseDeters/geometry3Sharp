using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Globalization;
using System.Numerics;
using g3;
using gs;
using geometry3Sharp.Tests;
using static geometry3Sharp.Tests.MiteredOffsetC1Spike;

namespace MeshMiteredOffsetProvenance
{
    public static class MiteredOffsetC1BenchSpike
    {
        public enum CornerPrototypeMode
        {
            Legacy = 0,
            C1Tier1Only = 1,
            C1MixedOnly = 2,
            C1Tier1AndMixed = 3,
            OmitAllSaddleCorners = 4,
            OmitPvZeroSaddleCorners = 5,
            OmitNoPositiveSidePvSaddleCorners = 6
        }

        public sealed class ExactPvWaveSheetRow
        {
            public string Name;
            public int TotalVertices;
            public int InteriorVertices;
            public int EmittedCorners;
            public int SaddleCorners;
            public int SaddlePvZeroExactDiff;
            public int SaddlePvZeroDoubleNorm;
            public int SaddlePvNonZeroStrictInterior;
            public int SaddlePvNonZeroBoundaryOnly;
            public int SaddlePvNonZeroPositiveSide;
            public int SaddlePvNonZeroOppositeSideOnly;
            public int SaddleFarkasCertified;
            public int NonSaddleInteriorCorners;
            public int NonSaddlePvZero;
            public int MixedConvexLikeCorners;
            public int MixedConvexLikePvZero;
            public int MixedConvexLikePvPositiveSide;
            public int ExactDiffVsDoubleNormDisagreements;
        }

        public sealed class C1PrototypeRunResult
        {
            public string CaseName;
            public CornerPrototypeMode Mode;
            public bool BooleanOk;
            public ExactMeshBoolean.BooleanStatus BooleanStatus;
            public string BooleanError;
            public bool RoundingClean;
            public bool NonPositivePolyhedron;
            public long TotalPieces;
            public long CornerSlabPieces;
            public long CornerOuterPieces;
            public long AllCornerSplitPieces;
            public long CancelledPairs;
            public int CombinedPreCancelTris;
            public int CornerPolyCount;
            public int C1Attempted;
            public int C1Succeeded;
            public int C1FailedClosed;
            public int C1UnsnappedSlabVerts;
            public int C1UnsnappedOuterOnlyVerts;
            public readonly Dictionary<string, int> FallbackReasons = new Dictionary<string, int>();
            public double MaxSnapDriftNorm;
            public double ElapsedMs;
            public DMesh3 WorkResultMesh;
            public DMesh3 WorkInputMesh;
            public double DWork;
            public int ScaleExp;
            public Vector3d Origin;
            public MiteredOffsetProvenance.ProvenanceReport Provenance;
        }

        public sealed class SymDiffMetrics
        {
            public double OldVolume;
            public double NewVolume;
            public double RelVolDiff;
            public bool OldMinusNewOk;
            public int OldMinusNewTris;
            public double OldMinusNewVolume;
            public double OldMinusNewMaxDistToNew;
            public bool NewMinusOldOk;
            public int NewMinusOldTris;
            public double NewMinusOldVolume;
            public double NewMinusOldMaxDistToOld;
            public double SymDiffVolume;
            public double MinResultVertexDistOverD;
            public int ResultVertsBelow0999D;
            public bool OraclePassed;
            public string OracleSummary;
        }

        public sealed class SaddleFillMetrics
        {
            public string CaseName;
            public int SaddleCornersOmitted;
            public long OldPieces;
            public long NewPieces;
            public double PieceReductionPct;
            public double OldMedianMs;
            public double NewMedianMs;
            public double Speedup;
            public double OldVolume;
            public double NewVolume;
            public bool LostBoolOk;
            public int LostTris;
            public int LostComponents;
            public double LostVolume;
            public double LostVolumePctOfOld;
            public double LostVolumePerSaddle;
            public bool GainedBoolOk;
            public int GainedTris;
            public double GainedVolume;
            public double LostMinDistOverD;
            public double LostP01DistOverD;
            public double LostMedianDistOverD;
            public double LostMaxDistOverD;
            public int LostSamplesTotal;
            public int LostSamplesBelowD;
            public int LostSamplesBelow09999D;
            public int LostSamplesBelow0999D;
            public bool EntirelyAboveD;
            public double NoSaddleMinVertexDistOverD;
            public int NoSaddleVertsBelow0999D;
            public bool NoSaddleOraclePassed;
            public string NoSaddleOracleSummary;
        }

        public sealed class SliverDriftRow
        {
            public string Name;
            public double DWork;
            public double ClipEpsNorm;
            public double ClipEpsWork;
            public int CornersEvaluated;
            public int FaceEdgePairs;
            public double MaxRawDot;
            public double P99RawDot;
            public double MaxRawWorkDrift;
            public int RawPairsExceedClipEpsNorm;
            public int RawCornersExceedClipEpsNorm;
            public int RawPairsExceed1e9;
            public int RawCornersExceed1e9;
            public int RawPairsExceedRawWork1e11;
            public double MaxCanonDot;
            public double P99CanonDot;
            public double MaxCanonWorkDrift;
            public int CanonPairsExceedClipEpsNorm;
            public int CanonCornersExceedClipEpsNorm;
            public int CanonPairsExceed1e9;
            public int CanonCornersExceed1e9;
            public int CanonPairsExceedRawWork1e11;
        }

        // 3. Experiment 1: Exact BigInteger P_v = {0} Classification on WaveSheet
        // =====================================================================

        public static ExactPvWaveSheetRow RunExactVoronoiOnCase(
            string name, DMesh3 mesh, MeshMiteredOffset.OffsetModes mode, double distance, double miterLimit)
        {
            var ctx = BuildWorkFrame(mesh, mode, distance, miterLimit);
            bool dummyNonPos = false;
            PopulateEdgeClassifications(ctx, dst: null, dstKinds: null, out _, ref dummyNonPos);

            var row = new ExactPvWaveSheetRow {
                Name = name,
                TotalVertices = ctx.WorkVerts.Length
            };

            for (int v = 0; v < ctx.WorkVerts.Length; ++v) {
                var umbs = ctx.VertUmbrellas[v];
                if (umbs == null) continue;
                var bndAtV = ctx.VertBoundaryEdges != null ? ctx.VertBoundaryEdges[v] : null;
                if (bndAtV == null || bndAtV.Count == 0) row.InteriorVertices++;

                for (int u = 0; u < umbs.Count; ++u) {
                    var umb = umbs[u];
                    if (umb.Count < 3) continue;
                    var umbSet = new HashSet<int>(umb);

                    if (ctx.DoPos && CollectUmbrellaConvexEdges(ctx.VertPosConvex[v], umbSet, out var posExtra) >= 2)
                        AnalyzeExactPvForCorner(ctx, v, umb, umbSet, +1.0, posExtra, bndAtV, row);
                    if (ctx.DoNeg && CollectUmbrellaConvexEdges(ctx.VertNegConvex[v], umbSet, out var negExtra) >= 2)
                        AnalyzeExactPvForCorner(ctx, v, umb, umbSet, -1.0, negExtra, bndAtV, row);
                }
            }
            return row;
        }

        static void AnalyzeExactPvForCorner(
            WorkFrameContext ctx, int v, List<int> umb, HashSet<int> umbSet, double side,
            List<(Vector3d n, double rhs)> extraPlanes, List<(int tri, int otherVert, int oppVert)> bndAtV,
            ExactPvWaveSheetRow row)
        {
            OffsetCornerClass cls = ClassifyCornerForSpike(ctx, v, umb, umbSet, side, extraPlanes, bndAtV, out bool legacyEmitted, out Vector3d nAvg);
            if (!legacyEmitted) return;
            row.EmittedCorners++;

            // Collect all distinct incident edges of v in umb.
            var incidentVerts = new List<int>();
            var seen = new HashSet<int>();
            for (int i = 0; i < umb.Count; ++i) {
                Index3i f = ctx.Tris[umb[i]];
                int a = f.a == v ? f.b : f.a;
                int b = f.c == v ? f.b : f.c;
                if (seen.Add(a)) incidentVerts.Add(a);
                if (seen.Add(b)) incidentVerts.Add(b);
            }
            incidentVerts.Sort();

            Vector3d vPos = ctx.WorkVerts[v];
            var exactDiffs = new List<ExactVec3>(incidentVerts.Count);
            var doubleNorms = new List<ExactVec3>(incidentVerts.Count);
            for (int i = 0; i < incidentVerts.Count; ++i) {
                Vector3d wPos = ctx.WorkVerts[incidentVerts[i]];
                exactDiffs.Add(ExactVec3.ExactDiff(wPos, vPos));
                if (SafeNormalize(wPos - vPos, out Vector3d dir, out _))
                    doubleNorms.Add(ExactVec3.FromDoubleExact(dir));
            }
            ExactVec3 sideNormalExact = ExactVec3.FromDoubleExact(nAvg);

            var rExact = ClassifyVoronoiConeExact(exactDiffs, sideNormalExact);
            var rNorm = ClassifyVoronoiConeExact(doubleNorms, sideNormalExact);
            if (rExact.IsZeroOnly != rNorm.IsZeroOnly)
                row.ExactDiffVsDoubleNormDisagreements++;

            if (cls == OffsetCornerClass.Saddle) {
                row.SaddleCorners++;
                if (rExact.IsZeroOnly) {
                    row.SaddlePvZeroExactDiff++;
                    if (rExact.FarkasCertified) row.SaddleFarkasCertified++;
                } else {
                    if (rExact.HasStrictInterior) row.SaddlePvNonZeroStrictInterior++;
                    else row.SaddlePvNonZeroBoundaryOnly++;
                    if (rExact.HasPositiveSideRay) row.SaddlePvNonZeroPositiveSide++;
                    else row.SaddlePvNonZeroOppositeSideOnly++;
                }
                if (rNorm.IsZeroOnly)
                    row.SaddlePvZeroDoubleNorm++;
            } else if (cls == OffsetCornerClass.MixedConvexLike) {
                row.MixedConvexLikeCorners++;
                row.NonSaddleInteriorCorners++;
                if (rExact.IsZeroOnly) {
                    row.MixedConvexLikePvZero++;
                    row.NonSaddlePvZero++;
                } else if (rExact.HasPositiveSideRay) {
                    row.MixedConvexLikePvPositiveSide++;
                }
            } else if (cls != OffsetCornerClass.Rim) {
                row.NonSaddleInteriorCorners++;
                if (rExact.IsZeroOnly) row.NonSaddlePvZero++;
            }
        }

        // =====================================================================
        // 4. Experiment 2 & 3: Scratch C1 Prototype + No-Saddle Runner
        // =====================================================================

        public static C1PrototypeRunResult RunPrototypePipeline(
            string caseName, DMesh3 mesh, MeshMiteredOffset.OffsetModes mode,
            double distance, double miterLimit, CornerPrototypeMode protoMode,
            bool collectProvenance = true)
        {
            if (mode == MeshMiteredOffset.OffsetModes.Inward)
                throw new NotSupportedException("RunPrototypePipeline supports Outward and DoubleSided only.");
            var sw = Stopwatch.StartNew();
            var ctx = BuildWorkFrame(mesh, mode, distance, miterLimit);
            var result = new C1PrototypeRunResult {
                CaseName = caseName,
                Mode = protoMode,
                WorkInputMesh = ctx.WorkMesh,
                DWork = ctx.DWork,
                ScaleExp = ctx.ScaleExp,
                Origin = ctx.Origin
            };

            var combined = new DMesh3();
            var combinedKinds = collectProvenance ? new List<byte>(ctx.Tris.Count * 16) : null;
            var cornerTriCounts = collectProvenance ? new List<int>() : null;
            bool nonPos = false;
            int polyCount = 0;

            // 1. Prisms (exact same MeshMiteredOffset.append_prism call).
            for (int t = 0; t < ctx.Tris.Count; ++t) {
                if (!ctx.FaceValid[t]) continue;
                Index3i f = ctx.Tris[t];
                Vector3d a = ctx.WorkVerts[f.a], b = ctx.WorkVerts[f.b], c = ctx.WorkVerts[f.c];
                Vector3d off = ctx.DWork * ctx.FaceNormal[t];
                if (ctx.DoPos) {
                    if (MeshMiteredOffset.append_prism(combined, a, b, c, a + off, b + off, c + off, f.a, f.b, f.c, ref nonPos))
                        polyCount++;
                }
                if (ctx.DoNeg) {
                    if (MeshMiteredOffset.append_prism(combined, a - off, b - off, c - off, a, b, c, f.a, f.b, f.c, ref nonPos))
                        polyCount++;
                }
            }
            int prismPolyCount = polyCount;
            if (collectProvenance) FillKindsTo(combinedKinds, combined.MaxTriangleID, (byte)MeshMiteredOffset.OffsetPrimitiveKind.Prism);

            // 2. Edge wedges (exact same MeshMiteredOffset.emit_edge_wedge call).
            PopulateEdgeClassifications(ctx, combined, combinedKinds, out int wedgePolys, ref nonPos);
            polyCount += wedgePolys;
            int wedgePolyCount = wedgePolys;
            if (collectProvenance) FillKindsTo(combinedKinds, combined.MaxTriangleID, (byte)MeshMiteredOffset.OffsetPrimitiveKind.Wedge);

            // 3. Vertex corners (Legacy / C1 / OmitSaddle).
            int nv = ctx.WorkVerts.Length;
            for (int v = 0; v < nv; ++v) {
                var umbs = ctx.VertUmbrellas[v];
                if (umbs == null) continue;
                var bndAtV = ctx.VertBoundaryEdges != null ? ctx.VertBoundaryEdges[v] : null;
                for (int u = 0; u < umbs.Count; ++u) {
                    var umb = umbs[u];
                    if (umb.Count < 3) continue;
                    var umbSet = new HashSet<int>(umb);

                    if (ctx.DoPos && CollectUmbrellaConvexEdges(ctx.VertPosConvex[v], umbSet, out var posExtra) >= 2) {
                        int preTri = combined.MaxTriangleID;
                        if (EmitCornerUnderMode(ctx, v, umb, umbSet, +1.0, posExtra, bndAtV, protoMode,
                            combined, combinedKinds, ref nonPos, result)) {
                            polyCount++;
                            if (collectProvenance) cornerTriCounts.Add(combined.MaxTriangleID - preTri);
                        }
                    }
                    if (ctx.DoNeg && CollectUmbrellaConvexEdges(ctx.VertNegConvex[v], umbSet, out var negExtra) >= 2) {
                        int preTri = combined.MaxTriangleID;
                        if (EmitCornerUnderMode(ctx, v, umb, umbSet, -1.0, negExtra, bndAtV, protoMode,
                            combined, combinedKinds, ref nonPos, result)) {
                            polyCount++;
                            if (collectProvenance) cornerTriCounts.Add(combined.MaxTriangleID - preTri);
                        }
                    }
                }
            }
            int cornerPolyCount = polyCount - prismPolyCount - wedgePolyCount;
            if (collectProvenance) FillKindsTo(combinedKinds, combined.MaxTriangleID, (byte)MeshMiteredOffset.OffsetPrimitiveKind.CornerOuter);

            // 4. Exact opposite-triangle cancellation + ExactMeshBoolean (exact same parameters as MeshMiteredOffset).
            AxisAlignedBox3d boolBounds = combined.CachedBounds;
            if (mode != MeshMiteredOffset.OffsetModes.DoubleSided)
                boolBounds.Contain(ctx.WorkMesh.CachedBounds);
            double diagWork = SafeDiag(boolBounds);
            double roundingMaxDisp = Math.Min(1e-5, 0.05 * ctx.DWork / Math.Max(1.0, diagWork));
            const double CleanDegenerateArea = 1e-12;

            byte[] workMeshKinds = collectProvenance ? new byte[ctx.WorkMesh.MaxTriangleID] : null;
            byte[] combinedKindsArr = collectProvenance ? combinedKinds.ToArray() : null;
            byte[] provMesh0Kinds = null;
            byte[] provMesh1Kinds = null;
            int cancelledPairs = 0;
            bool usedSingleMeshOutward = false;
            ExactMeshBoolean booleanOp;

            if (mode == MeshMiteredOffset.OffsetModes.Outward) {
                if (nonPos) {
                    if (collectProvenance) { provMesh0Kinds = workMeshKinds; provMesh1Kinds = combinedKindsArr; }
                    booleanOp = new ExactMeshBoolean(ctx.WorkMesh, combined, ExactMeshBoolean.Operations.Union) {
                        SafeRounding = true,
                        StrictRounding = true,
                        RoundingMaxDisplacement = roundingMaxDisp,
                        RoundingDegenerateArea = CleanDegenerateArea,
                        AllowOpenMeshes = false,
                        CountInsideOutCells = true,
                        CellGraphMinMeshes = 2,
                        CellGraphMinPatches = 32
                    };
                } else {
                    var pre = new ExactMeshBoolean(ctx.WorkMesh, new DMesh3(), ExactMeshBoolean.Operations.Union) {
                        SafeRounding = false,
                        AllowOpenMeshes = false,
                        CountInsideOutCells = true,
                        RetainClassification = true,
                        SkipMeshOutput = true,
                        CellGraphMinMeshes = 2,
                        CellGraphMinPatches = 32
                    };
                    bool preOk = pre.Compute();
                    if (preOk) {
                        var outKinds = collectProvenance ? new List<byte>() : null;
                        DMesh3 cancelled = collectProvenance
                            ? MeshMiteredOffset.CancelExactOppositeTriangles(ctx.WorkMesh, combined, out cancelledPairs, workMeshKinds, combinedKindsArr, outKinds)
                            : MeshMiteredOffset.CancelExactOppositeTriangles(ctx.WorkMesh, combined, out cancelledPairs);
                        if (collectProvenance) provMesh0Kinds = outKinds.ToArray();
                        usedSingleMeshOutward = true;
                        booleanOp = new ExactMeshBoolean(cancelled, new DMesh3(), ExactMeshBoolean.Operations.Union) {
                            SafeRounding = true,
                            StrictRounding = true,
                            RoundingMaxDisplacement = roundingMaxDisp,
                            RoundingDegenerateArea = CleanDegenerateArea,
                            AllowOpenMeshes = false,
                            CountInsideOutCells = false,
                            CellGraphMinMeshes = 2,
                            CellGraphMinPatches = 32
                        };
                    } else {
                        if (collectProvenance) { provMesh0Kinds = workMeshKinds; provMesh1Kinds = combinedKindsArr; }
                        booleanOp = new ExactMeshBoolean(ctx.WorkMesh, combined, ExactMeshBoolean.Operations.Union) {
                            SafeRounding = true,
                            StrictRounding = true,
                            RoundingMaxDisplacement = roundingMaxDisp,
                            RoundingDegenerateArea = CleanDegenerateArea,
                            AllowOpenMeshes = false,
                            CountInsideOutCells = true,
                            CellGraphMinMeshes = 2,
                            CellGraphMinPatches = 32
                        };
                    }
                }
            } else {
                var outKinds = collectProvenance ? new List<byte>() : null;
                DMesh3 cancelled = collectProvenance
                    ? MeshMiteredOffset.CancelExactOppositeTriangles(null, combined, out cancelledPairs, null, combinedKindsArr, outKinds)
                    : MeshMiteredOffset.CancelExactOppositeTriangles(null, combined, out cancelledPairs);
                if (collectProvenance) provMesh0Kinds = outKinds.ToArray();
                booleanOp = new ExactMeshBoolean(cancelled, new DMesh3(), ExactMeshBoolean.Operations.Union) {
                    SafeRounding = true,
                    StrictRounding = true,
                    RoundingMaxDisplacement = roundingMaxDisp,
                    RoundingDegenerateArea = CleanDegenerateArea,
                    AllowOpenMeshes = false,
                    CellGraphMinMeshes = 2,
                    CellGraphMinPatches = 32
                };
            }

            if (collectProvenance)
                booleanOp.KeepArrangementTouch = true;
            bool ok = booleanOp.Compute();
            sw.Stop();

            result.ElapsedMs = sw.Elapsed.TotalMilliseconds;
            result.BooleanOk = ok;
            result.BooleanStatus = booleanOp.Status;
            result.BooleanError = booleanOp.Error;
            result.RoundingClean = booleanOp.RoundingClean;
            result.NonPositivePolyhedron = nonPos;
            result.TotalPieces = booleanOp.Counts.TryGetValue("pieces", out long bp) ? bp : 0;
            result.CancelledPairs = cancelledPairs;
            result.CombinedPreCancelTris = combined.TriangleCount;
            result.CornerPolyCount = cornerPolyCount;
            result.WorkResultMesh = booleanOp.Result;

            if (collectProvenance) {
                var snap = new MeshMiteredOffset.ArrangementProvenanceSnapshot {
                    Boolean = booleanOp,
                    Mesh0Kinds = provMesh0Kinds,
                    Mesh1Kinds = provMesh1Kinds,
                    UsedSingleMeshOutward = usedSingleMeshOutward,
                    PrismPolyCount = prismPolyCount,
                    WedgePolyCount = wedgePolyCount,
                    CornerPolyCount = cornerPolyCount,
                    CombinedPreCancelTris = combined.TriangleCount,
                    CancelledPairs = cancelledPairs,
                    CornerTriCounts = cornerTriCounts
                };
                var prov = MiteredOffsetProvenance.Analyze(snap);
                result.Provenance = prov;
                SumCornerPieces(prov, out long slabPcs, out long outerOnlyPcs, out long allCornerSplitPcs);
                result.CornerSlabPieces = slabPcs;
                result.CornerOuterPieces = outerOnlyPcs;
                result.AllCornerSplitPieces = allCornerSplitPcs;
            }

            return result;
        }

        static void SumCornerPieces(MiteredOffsetProvenance.ProvenanceReport prov,
            out long slabPcs, out long outerOnlyPcs, out long allCornerSplitPcs)
        {
            const int kOuter = (int)MeshMiteredOffset.OffsetPrimitiveKind.CornerOuter;
            const int kSlab = (int)MeshMiteredOffset.OffsetPrimitiveKind.CornerOverlapSlab;
            slabPcs = 0;
            outerOnlyPcs = 0;
            allCornerSplitPcs = 0;
            for (int a = 0; a < MiteredOffsetProvenance.KindCount; ++a) {
                for (int b = a; b < MiteredOffsetProvenance.KindCount; ++b) {
                    long attr = prov.PairAttributedPieces(a, b);
                    if (attr == 0) continue;
                    bool hasSlab = a == kSlab || b == kSlab;
                    bool hasOuter = a == kOuter || b == kOuter;
                    if (hasSlab) slabPcs += attr;
                    else if (hasOuter) outerOnlyPcs += attr;
                    if (hasSlab || hasOuter) allCornerSplitPcs += attr;
                }
            }
        }

        static bool EmitCornerUnderMode(
            WorkFrameContext ctx, int v, List<int> umb, HashSet<int> umbSet, double side,
            List<(Vector3d n, double rhs)> extraPlanes, List<(int tri, int otherVert, int oppVert)> bndAtV,
            CornerPrototypeMode mode, DMesh3 dst, List<byte> outTriKinds, ref bool nonPos,
            C1PrototypeRunResult stats)
        {
            if (mode == CornerPrototypeMode.Legacy) {
                return EmitLegacyCorner(dst, v, umb, umbSet, ctx.WorkVerts, ctx.Tris, ctx.FaceNormal, side,
                    extraPlanes, bndAtV, ctx.DWork, ctx.MiterLimit, ref nonPos, outTriKinds);
            }

            OffsetCornerClass cls = ClassifyCornerForSpike(ctx, v, umb, umbSet, side, extraPlanes, bndAtV, out bool legacyEmitted, out Vector3d nAvg);
            if (!legacyEmitted) return false;

            if (mode == CornerPrototypeMode.OmitAllSaddleCorners) {
                if (cls == OffsetCornerClass.Saddle)
                    return false;
                return EmitLegacyCorner(dst, v, umb, umbSet, ctx.WorkVerts, ctx.Tris, ctx.FaceNormal, side,
                    extraPlanes, bndAtV, ctx.DWork, ctx.MiterLimit, ref nonPos, outTriKinds);
            }
            if (mode == CornerPrototypeMode.OmitPvZeroSaddleCorners) {
                if (cls == OffsetCornerClass.Saddle && EvalExactVoronoiAtCorner(ctx, v, umb, nAvg).IsZeroOnly)
                    return false;
                return EmitLegacyCorner(dst, v, umb, umbSet, ctx.WorkVerts, ctx.Tris, ctx.FaceNormal, side,
                    extraPlanes, bndAtV, ctx.DWork, ctx.MiterLimit, ref nonPos, outTriKinds);
            }
            if (mode == CornerPrototypeMode.OmitNoPositiveSidePvSaddleCorners) {
                if (cls == OffsetCornerClass.Saddle) {
                    var vr = EvalExactVoronoiAtCorner(ctx, v, umb, nAvg);
                    if (vr.IsZeroOnly || !vr.HasPositiveSideRay)
                        return false;
                }
                return EmitLegacyCorner(dst, v, umb, umbSet, ctx.WorkVerts, ctx.Tris, ctx.FaceNormal, side,
                    extraPlanes, bndAtV, ctx.DWork, ctx.MiterLimit, ref nonPos, outTriKinds);
            }

            bool applyC1 = (mode == CornerPrototypeMode.C1Tier1Only && cls == OffsetCornerClass.Tier1)
                        || (mode == CornerPrototypeMode.C1MixedOnly && cls == OffsetCornerClass.MixedConvexLike)
                        || (mode == CornerPrototypeMode.C1Tier1AndMixed && (cls == OffsetCornerClass.Tier1 || cls == OffsetCornerClass.MixedConvexLike));

            if (!applyC1) {
                return EmitLegacyCorner(dst, v, umb, umbSet, ctx.WorkVerts, ctx.Tris, ctx.FaceNormal, side,
                    extraPlanes, bndAtV, ctx.DWork, ctx.MiterLimit, ref nonPos, outTriKinds);
            }

            stats.C1Attempted++;
            if (TryEmitC1VoronoiCorner(ctx, v, umb, umbSet, side, extraPlanes, bndAtV, dst, outTriKinds, stats,
                out string failReason, out double maxSnapDrift)) {
                stats.C1Succeeded++;
                if (maxSnapDrift > stats.MaxSnapDriftNorm) stats.MaxSnapDriftNorm = maxSnapDrift;
                return true;
            }

            // Fail closed to legacy corner.
            stats.C1FailedClosed++;
            stats.FallbackReasons.TryGetValue(failReason, out int cnt);
            stats.FallbackReasons[failReason] = cnt + 1;
            return EmitLegacyCorner(dst, v, umb, umbSet, ctx.WorkVerts, ctx.Tris, ctx.FaceNormal, side,
                extraPlanes, bndAtV, ctx.DWork, ctx.MiterLimit, ref nonPos, outTriKinds);
        }

        static ExactVoronoiResult EvalExactVoronoiAtCorner(WorkFrameContext ctx, int v, List<int> umb, Vector3d nAvg)
        {
            var seen = new HashSet<int>();
            var verts = new List<int>();
            for (int i = 0; i < umb.Count; ++i) {
                Index3i f = ctx.Tris[umb[i]];
                int a = f.a == v ? f.b : f.a;
                int b = f.c == v ? f.b : f.c;
                if (seen.Add(a)) verts.Add(a);
                if (seen.Add(b)) verts.Add(b);
            }
            verts.Sort();
            var diffs = new List<ExactVec3>(verts.Count);
            Vector3d vPos = ctx.WorkVerts[v];
            for (int i = 0; i < verts.Count; ++i)
                diffs.Add(ExactVec3.ExactDiff(ctx.WorkVerts[verts[i]], vPos));
            return ClassifyVoronoiConeExact(diffs, ExactVec3.FromDoubleExact(nAvg));
        }

        /// <summary>
        /// Scratch C1 Voronoi-cone corner prototype:
        ///   C(v) = P_v cap {n_i . q &lt;= 1} cap bevels cap miter clamp
        /// with edge-plane rhs = 0, NO back-stop, snapped to the shared key pool
        /// (BasePoint(v), exact emit_edge_wedge miter/bevel points, and v + d * n_f),
        /// with exact half-edge closure and strict positive Orient3d fail-closed check.
        /// </summary>
        static bool TryEmitC1VoronoiCorner(
            WorkFrameContext ctx, int v, List<int> umbrella, HashSet<int> umbSet, double side,
            List<(Vector3d n, double rhs)> extraPlanes, List<(int tri, int otherVert, int oppVert)> bndAtV,
            DMesh3 dst, List<byte> outTriKinds, C1PrototypeRunResult stats, out string failReason, out double maxSnapDrift)
        {
            failReason = "";
            maxSnapDrift = 0.0;
            double d = ctx.DWork;
            double miterLimit = ctx.MiterLimit;
            Vector3d vPos = ctx.WorkVerts[v];

            // 1. Deduplicated face normals {n_i . q <= 1}.
            var normals = new List<Vector3d>(umbrella.Count);
            var planes = new List<(Vector3d n, double rhs)>(umbrella.Count * 2 + 4);
            Vector3d normalSum = Vector3d.Zero;
            for (int i = 0; i < umbrella.Count; ++i) {
                Vector3d n = side * ctx.FaceNormal[umbrella[i]];
                bool dup = false;
                for (int j = 0; j < normals.Count; ++j)
                    if (normals[j].Dot(n) > CoplanarDotThreshold) { dup = true; break; }
                if (!dup) {
                    normals.Add(n);
                    planes.Add((n, 1.0));
                    normalSum += n;
                }
            }
            if (normals.Count < 3) { failReason = "TooFewNormals"; return false; }

            // 2. Collect all non-coplanar incident edges of v in umb (both convex and reflex) for P_v.
            var incVerts = new List<int>();
            var seenV = new HashSet<int>();
            for (int i = 0; i < umbrella.Count; ++i) {
                Index3i f = ctx.Tris[umbrella[i]];
                int a = f.a == v ? f.b : f.a;
                int b = f.c == v ? f.b : f.c;
                if (seenV.Add(a)) incVerts.Add(a);
                if (seenV.Add(b)) incVerts.Add(b);
            }
            incVerts.Sort();

            var nonCoplanarEdgeDirs = new List<Vector3d>(incVerts.Count);
            var exactDiffs = new List<ExactVec3>(incVerts.Count);
            for (int i = 0; i < incVerts.Count; ++i) {
                int w = incVerts[i];
                long ek = EdgeKey(v, w);
                bool isInternalFlat = false;
                if (ctx.EdgeInc.TryGetValue(ek, out var inc) && inc.Count == 2
                    && umbSet.Contains(inc[0].tri) && umbSet.Contains(inc[1].tri)) {
                    if (ctx.FaceNormal[inc[0].tri].Dot(ctx.FaceNormal[inc[1].tri]) > CoplanarDotThreshold)
                        isInternalFlat = true;
                }
                if (isInternalFlat) continue;
                Vector3d wPos = ctx.WorkVerts[w];
                exactDiffs.Add(ExactVec3.ExactDiff(wPos, vPos));
                if (SafeNormalize(wPos - vPos, out Vector3d dir, out _)) {
                    bool dup = false;
                    for (int j = 0; j < nonCoplanarEdgeDirs.Count; ++j)
                        if (nonCoplanarEdgeDirs[j].Dot(dir) > CoplanarDotThreshold) { dup = true; break; }
                    if (!dup) nonCoplanarEdgeDirs.Add(dir);
                }
            }
            if (nonCoplanarEdgeDirs.Count < 3) { failReason = "TooFewEdgePlanes"; return false; }

            // Supporting axis nAvg for miter clamp (same as legacy, WITHOUT emitting a back-stop clip).
            bool hasBackStop = TryStrictConeAxis(normals, normalSum, out Vector3d nAvg);
            if (!hasBackStop) {
                Vector3d negEdgeSum = Vector3d.Zero;
                for (int i = 0; i < nonCoplanarEdgeDirs.Count; ++i) negEdgeSum -= nonCoplanarEdgeDirs[i];
                hasBackStop = TryStrictConeAxis(normals, negEdgeSum, out nAvg);
            }
            if (!hasBackStop) { failReason = "NoConeAxis"; return false; }

            // Exact BigInteger check that P_v has strict interior on the positive side.
            var pvRes = ClassifyVoronoiConeExact(exactDiffs, ExactVec3.FromDoubleExact(nAvg));
            if (pvRes.IsZeroOnly || !pvRes.HasStrictInterior || !pvRes.HasPositiveSideRay) {
                failReason = "PvDegenerateOrZero";
                return false;
            }

            if (extraPlanes != null) {
                for (int i = 0; i < extraPlanes.Count; ++i) {
                    double normRhs = double.IsNaN(extraPlanes[i].rhs) ? 1.0 : extraPlanes[i].rhs / d;
                    AddUniquePlaneNorm(planes, extraPlanes[i].n, normRhs);
                }
            }

            // 3. Build C(v) = P_v cap {n_i . q <= 1} cap bevels cap miter clamp (edge rhs = 0, NO back-stop).
            double B = 16.0;
            while (B < 4.0 * miterLimit) B *= 2.0;
            double clipEps = Math.Max(1e-11, 1e-13 * B);
            double boundLimit = 0.5 * B;

            const byte outerKind = (byte)MeshMiteredOffset.OffsetPrimitiveKind.CornerOuter;
            const byte slabKind = (byte)MeshMiteredOffset.OffsetPrimitiveKind.CornerOverlapSlab;
            var poly = MeshMiteredOffset.ConvexPolyhedron.CreateBox(B, trackKinds: true, initialKind: outerKind);

            for (int i = 0; i < planes.Count; ++i) {
                if (!poly.Clip(planes[i].n, planes[i].rhs, clipEps, outerKind)) {
                    failReason = "ClipOuterEmpty";
                    return false;
                }
            }

            // Clip by all non-coplanar incident edge planes at rhs = 0 (P_v), NO back-stop!
            for (int i = 0; i < nonCoplanarEdgeDirs.Count; ++i) {
                if (!poly.Clip(nonCoplanarEdgeDirs[i], 0.0, clipEps, slabKind)) {
                    failReason = "ClipPvEmpty";
                    return false;
                }
            }

            var used = poly.CollectUsedVertexIndices();
            if (used.Count < 4) { failReason = "TooFewVerts"; return false; }
            for (int i = 0; i < used.Count; ++i) {
                Vector3d p = poly.Verts[used[i]];
                if (Math.Abs(p.x) >= boundLimit || Math.Abs(p.y) >= boundLimit || Math.Abs(p.z) >= boundLimit) {
                    failReason = "Unbounded";
                    return false;
                }
            }

            // Symmetric miter clamp (matching Step 3a/3b/6 on C(v)).
            bool exceedsAlongAxis = false;
            for (int i = 0; i < used.Count; ++i) {
                if (nAvg.Dot(poly.Verts[used[i]]) > miterLimit * (1.0 + 1e-5)) {
                    exceedsAlongAxis = true;
                    break;
                }
            }
            if (exceedsAlongAxis) {
                if (!poly.Clip(nAvg, miterLimit, clipEps, outerKind)) {
                    failReason = "ClipAxisBevelEmpty";
                    return false;
                }
                used = poly.CollectUsedVertexIndices();
            } else {
                double clampThresh = miterLimit * (1.0 + 1e-5);
                var clipDirs = new List<Vector3d>(4);
                for (int i = 0; i < used.Count; ++i) {
                    Vector3d p = poly.Verts[used[i]];
                    double plen = p.Length;
                    if (plen > clampThresh)
                        AddUniqueDir(clipDirs, p / plen);
                }
                for (int i = 0; i < clipDirs.Count; ++i) {
                    if (!poly.Clip(clipDirs[i], miterLimit, clipEps, outerKind)) {
                        failReason = "ClipObliqueBevelEmpty";
                        return false;
                    }
                }
                if (clipDirs.Count > 0)
                    used = poly.CollectUsedVertexIndices();
            }
            if (used.Count < 4) { failReason = "PostClampTooFewVerts"; return false; }

            // 4. Build the shared key pool at vertex v:
            //    (a) BasePoint(v) = vPos (local 0)
            //    (b) ShiftedFacePoint(v, f) = vPos + d * n_f (exact append_prism formula)
            //    (c) EdgeMiterPoint / EdgeBevelPoint = exact emit_edge_wedge profile points (same function, same normal order)
            var poolLocal = new List<Vector3d>(16);
            var poolWork = new List<Vector3d>(16);

            // Key 0 is always BasePoint(v).
            poolLocal.Add(Vector3d.Zero);
            poolWork.Add(vPos);

            for (int i = 0; i < normals.Count; ++i) {
                Vector3d n = normals[i];
                AddPoolPoint(poolLocal, poolWork, n, vPos + d * n);
            }

            var convList = side > 0 ? ctx.VertPosConvex[v] : ctx.VertNegConvex[v];
            if (convList != null) {
                for (int i = 0; i < convList.Count; ++i) {
                    var ce = convList[i];
                    if (!umbSet.Contains(ce.triA) || !umbSet.Contains(ce.triB)) continue;
                    if (ce.profileWorkOffsets == null) continue;
                    for (int p = 1; p < ce.profileWorkOffsets.Count; ++p) {
                        Vector3d offWork = ce.profileWorkOffsets[p];
                        AddPoolPoint(poolLocal, poolWork, offWork / d, vPos + offWork);
                    }
                }
            }

            double minPoolSep = double.PositiveInfinity;
            for (int a = 0; a < poolLocal.Count; ++a) {
                for (int b = a + 1; b < poolLocal.Count; ++b) {
                    double dist = (poolLocal[a] - poolLocal[b]).Length;
                    if (dist < minPoolSep) minPoolSep = dist;
                }
            }
            double snapTol = Math.Min(1e-6, 0.25 * minPoolSep);

            // 5. Snap poly vertices to the shared pool; assign canonical local IDs for exact half-edge closure check.
            var polyToSnapId = new Dictionary<int, int>(used.Count);
            var snapWorkCoords = new List<Vector3d>(used.Count);
            var snapIsPooled = new List<bool>(used.Count);
            var poolKeyToSnapId = new Dictionary<int, int>();

            for (int i = 0; i < used.Count; ++i) {
                int vid = used[i];
                Vector3d q = poly.Verts[vid];
                int bestPool = -1;
                double bestDist = snapTol;
                for (int pk = 0; pk < poolLocal.Count; ++pk) {
                    double dist = (q - poolLocal[pk]).Length;
                    if (dist <= bestDist) {
                        bestDist = dist;
                        bestPool = pk;
                    }
                }
                if (bestPool >= 0) {
                    if (bestDist > maxSnapDrift) maxSnapDrift = bestDist;
                    if (!poolKeyToSnapId.TryGetValue(bestPool, out int sid)) {
                        sid = snapWorkCoords.Count;
                        snapWorkCoords.Add(poolWork[bestPool]);
                        snapIsPooled.Add(true);
                        poolKeyToSnapId[bestPool] = sid;
                    }
                    polyToSnapId[vid] = sid;
                } else {
                    int sid = snapWorkCoords.Count;
                    snapWorkCoords.Add(vPos + d * q);
                    snapIsPooled.Add(false);
                    polyToSnapId[vid] = sid;
                }
            }

            var touchesSlab = new bool[snapWorkCoords.Count];
            for (int fi = 0; fi < poly.Faces.Count; ++fi) {
                if (poly.FaceKinds != null && poly.FaceKinds[fi] == slabKind) {
                    var face = poly.Faces[fi];
                    for (int k = 0; k < face.Count; ++k)
                        touchesSlab[polyToSnapId[face[k]]] = true;
                }
            }
            int localUnsnapSlab = 0, localUnsnapOut = 0;
            for (int sid = 0; sid < snapWorkCoords.Count; ++sid) {
                if (!snapIsPooled[sid]) {
                    if (touchesSlab[sid]) localUnsnapSlab++;
                    else localUnsnapOut++;
                }
            }

            int baseSnapId = poolKeyToSnapId.TryGetValue(0, out int bsid) ? bsid : -1;

            // 6. Assemble candidate triangles with canonical V0-priority / lex-min fan anchor.
            var candTris = new List<(int a, int b, int c, byte kind)>(poly.Faces.Count * 2);
            var loop = new List<int>(8);
            for (int fi = 0; fi < poly.Faces.Count; ++fi) {
                var face = poly.Faces[fi];
                if (face == null || face.Count < 3) continue;
                byte fKind = poly.FaceKinds != null ? poly.FaceKinds[fi] : outerKind;

                loop.Clear();
                for (int k = 0; k < face.Count; ++k) {
                    int sid = polyToSnapId[face[k]];
                    if (loop.Count == 0 || loop[loop.Count - 1] != sid)
                        loop.Add(sid);
                }
                while (loop.Count > 1 && loop[0] == loop[loop.Count - 1])
                    loop.RemoveAt(loop.Count - 1);
                if (loop.Count < 3) continue;

                // Canonical fan anchor: V0 (BasePoint(v)) priority to match emit_edge_wedge's va[0]/vb[0] fan!
                int anchorIdx = -1;
                if (baseSnapId >= 0) {
                    for (int k = 0; k < loop.Count; ++k)
                        if (loop[k] == baseSnapId) { anchorIdx = k; break; }
                }
                if (anchorIdx < 0) {
                    anchorIdx = 0;
                    for (int k = 1; k < loop.Count; ++k) {
                        if (LexCompareVec(snapWorkCoords[loop[k]], snapWorkCoords[loop[anchorIdx]]) < 0)
                            anchorIdx = k;
                    }
                }

                int a0 = loop[anchorIdx];
                for (int step = 1; step < loop.Count - 1; ++step) {
                    int a1 = loop[(anchorIdx + step) % loop.Count];
                    int a2 = loop[(anchorIdx + step + 1) % loop.Count];
                    if (a0 == a1 || a1 == a2 || a2 == a0) continue;
                    candTris.Add((a0, a1, a2, fKind));
                }
            }

            if (candTris.Count < 4) { failReason = "TooFewTris"; return false; }

            // 7. Exact half-edge topological closure check (every undirected edge used exactly twice, opposite orientation).
            var halfEdgeDir = new Dictionary<long, int>(candTris.Count * 2, PairKeys.Comparer);
            for (int i = 0; i < candTris.Count; ++i) {
                var t = candTris[i];
                if (!RecordHalfEdge(halfEdgeDir, t.a, t.b)
                    || !RecordHalfEdge(halfEdgeDir, t.b, t.c)
                    || !RecordHalfEdge(halfEdgeDir, t.c, t.a)) {
                    failReason = "NonManifoldOrDupHalfEdge";
                    return false;
                }
            }
            foreach (var kv in halfEdgeDir) {
                if (kv.Value != 3) { // bit 1 = lo->hi, bit 2 = hi->lo; 3 = both once!
                    failReason = "OpenBoundaryEdge";
                    return false;
                }
            }

            // 8. Strict positive volume & Orient3d check BEFORE appending to combined.
            Vector3d mid = Vector3d.Zero;
            for (int i = 0; i < snapWorkCoords.Count; ++i) mid += snapWorkCoords[i];
            mid /= snapWorkCoords.Count;

            double vol6 = 0.0;
            Vector3d p0Ref = snapWorkCoords[0];
            for (int i = 0; i < candTris.Count; ++i) {
                var t = candTris[i];
                Vector3d pa = snapWorkCoords[t.a], pb = snapWorkCoords[t.b], pc = snapWorkCoords[t.c];
                if (ExactPredicates.Orient3d(pa, pb, pc, mid) >= 0) {
                    failReason = "NonPositiveOrient3d";
                    return false;
                }
                vol6 += (pa - p0Ref).Cross(pb - p0Ref).Dot(pc - p0Ref);
            }
            if (!(vol6 > 1e-12 * d * d * d)) {
                failReason = "ZeroVolume";
                return false;
            }

            // 9. All checks passed: append directly to combined with exact work coordinates!
            stats.C1UnsnappedSlabVerts += localUnsnapSlab;
            stats.C1UnsnappedOuterOnlyVerts += localUnsnapOut;
            var dstVids = new int[snapWorkCoords.Count];
            for (int i = 0; i < snapWorkCoords.Count; ++i)
                dstVids[i] = dst.AppendVertex(snapWorkCoords[i]);
            for (int i = 0; i < candTris.Count; ++i) {
                var t = candTris[i];
                dst.AppendTriangle(dstVids[t.a], dstVids[t.b], dstVids[t.c]);
                if (outTriKinds != null)
                    outTriKinds.Add(t.kind);
            }
            return true;
        }

        static void AddPoolPoint(List<Vector3d> poolLocal, List<Vector3d> poolWork, Vector3d loc, Vector3d work)
        {
            for (int i = 0; i < poolLocal.Count; ++i) {
                if ((poolLocal[i] - loc).LengthSquared <= 1e-18)
                    return;
            }
            poolLocal.Add(loc);
            poolWork.Add(work);
        }

        static bool RecordHalfEdge(Dictionary<long, int> map, int u, int v)
        {
            long key = EdgeKey(u, v);
            int bit = u < v ? 1 : 2;
            map.TryGetValue(key, out int mask);
            if ((mask & bit) != 0) return false;
            map[key] = mask | bit;
            return true;
        }


        // 5. Exact Symmetric Difference & Saddle Fill Measurements
        // =====================================================================

        public static SymDiffMetrics MeasureSymDiffAndOracle(
            DMesh3 oldWorkMesh, DMesh3 newWorkMesh, DMesh3 inputWorkMesh, double dWork, int scaleExp,
            MeshMiteredOffset.OffsetModes mode, double miterLimit, bool isOpenInput)
        {
            var m = new SymDiffMetrics();
            double volScale = Math.Pow(2.0, 3.0 * scaleExp);
            double lenScale = Math.Pow(2.0, scaleExp);

            m.OldVolume = MeshMeasurements.VolumeArea(oldWorkMesh, oldWorkMesh.TriangleIndices(), oldWorkMesh.GetVertex).x * volScale;
            m.NewVolume = MeshMeasurements.VolumeArea(newWorkMesh, newWorkMesh.TriangleIndices(), newWorkMesh.GetVertex).x * volScale;
            m.RelVolDiff = Math.Abs(m.OldVolume) > 0 ? Math.Abs(m.NewVolume - m.OldVolume) / Math.Abs(m.OldVolume) : 0.0;

            var diffOldMinusNew = new ExactMeshBoolean(oldWorkMesh, newWorkMesh, ExactMeshBoolean.Operations.Difference) {
                SafeRounding = false,
                AllowOpenMeshes = false
            };
            m.OldMinusNewOk = diffOldMinusNew.Compute();
            if (m.OldMinusNewOk && diffOldMinusNew.Result != null && diffOldMinusNew.Result.TriangleCount > 0) {
                m.OldMinusNewTris = diffOldMinusNew.Result.TriangleCount;
                m.OldMinusNewVolume = MeshMeasurements.VolumeArea(
                    diffOldMinusNew.Result, diffOldMinusNew.Result.TriangleIndices(), diffOldMinusNew.Result.GetVertex).x * volScale;
                m.OldMinusNewMaxDistToNew = MaxVertexDistanceToMesh(diffOldMinusNew.Result, newWorkMesh) * lenScale;
            }

            var diffNewMinusOld = new ExactMeshBoolean(newWorkMesh, oldWorkMesh, ExactMeshBoolean.Operations.Difference) {
                SafeRounding = false,
                AllowOpenMeshes = false
            };
            m.NewMinusOldOk = diffNewMinusOld.Compute();
            if (m.NewMinusOldOk && diffNewMinusOld.Result != null && diffNewMinusOld.Result.TriangleCount > 0) {
                m.NewMinusOldTris = diffNewMinusOld.Result.TriangleCount;
                m.NewMinusOldVolume = MeshMeasurements.VolumeArea(
                    diffNewMinusOld.Result, diffNewMinusOld.Result.TriangleIndices(), diffNewMinusOld.Result.GetVertex).x * volScale;
                m.NewMinusOldMaxDistToOld = MaxVertexDistanceToMesh(diffNewMinusOld.Result, oldWorkMesh) * lenScale;
            }
            m.SymDiffVolume = m.OldMinusNewVolume + m.NewMinusOldVolume;

            // Check min distance of newWorkMesh vertices to inputWorkMesh (catches any 0*d air crack).
            var inputTree = new DMeshAABBTree3(inputWorkMesh, autoBuild: true);
            double minDist = double.PositiveInfinity;
            int below0999 = 0;
            foreach (int vid in newWorkMesh.VertexIndices()) {
                Vector3d p = newWorkMesh.GetVertex(vid);
                int nearT = inputTree.FindNearestTriangle(p, out double distSq);
                if (nearT != DMesh3.InvalidID) {
                    double dist = Math.Sqrt(Math.Max(0.0, distSq));
                    if (dist < minDist) minDist = dist;
                    if (dist < 0.999 * dWork) below0999++;
                }
            }
            m.MinResultVertexDistOverD = minDist / dWork;
            m.ResultVertsBelow0999D = below0999;

            var oracle = MiteredOffsetOracle.CheckSampledContainment(
                inputWorkMesh, newWorkMesh, mode, dWork, miterLimit,
                isConvexInput: false, volumeSamples: 1000, seed: 42);
            m.OraclePassed = oracle.Passed;
            m.OracleSummary = oracle.Passed
                ? string.Format(CultureInfo.InvariantCulture, "PASS (minD={0:G5} maxD={1:G5})", oracle.MinObservedSurfaceDist / dWork, oracle.MaxObservedSurfaceDist / dWork)
                : oracle.FailureSummary;
            return m;
        }

        public static SaddleFillMetrics MeasureWaveSheetSaddleFill(
            string caseName, DMesh3 mesh, double distance, double miterLimit, int timingReps = 3,
            CornerPrototypeMode omitMode = CornerPrototypeMode.OmitAllSaddleCorners)
        {
            var m = new SaddleFillMetrics { CaseName = caseName };

            // Interleaved timing + baseline capture.
            var oldTimes = new List<double>(timingReps);
            var newTimes = new List<double>(timingReps);
            C1PrototypeRunResult oldRun = null, newRun = null;
            for (int r = 0; r < timingReps; ++r) {
                var o = RunPrototypePipeline(caseName, mesh, MeshMiteredOffset.OffsetModes.DoubleSided, distance, miterLimit,
                    CornerPrototypeMode.Legacy, collectProvenance: r == 0);
                var n = RunPrototypePipeline(caseName, mesh, MeshMiteredOffset.OffsetModes.DoubleSided, distance, miterLimit,
                    omitMode, collectProvenance: r == 0);
                oldTimes.Add(o.ElapsedMs);
                newTimes.Add(n.ElapsedMs);
                if (r == 0) { oldRun = o; newRun = n; }
            }
            oldTimes.Sort();
            newTimes.Sort();

            m.OldMedianMs = oldTimes[oldTimes.Count / 2];
            m.NewMedianMs = newTimes[newTimes.Count / 2];
            m.Speedup = m.NewMedianMs > 0 ? m.OldMedianMs / m.NewMedianMs : 0.0;
            m.OldPieces = oldRun.TotalPieces;
            m.NewPieces = newRun.TotalPieces;
            m.PieceReductionPct = m.OldPieces > 0 ? 100.0 * (m.OldPieces - m.NewPieces) / m.OldPieces : 0.0;
            m.SaddleCornersOmitted = oldRun.CornerPolyCount - newRun.CornerPolyCount;

            double volScale = Math.Pow(2.0, 3.0 * oldRun.ScaleExp);
            double dWork = oldRun.DWork;
            DMesh3 oldW = oldRun.WorkResultMesh;
            DMesh3 newW = newRun.WorkResultMesh;
            DMesh3 inW = oldRun.WorkInputMesh;

            m.OldVolume = MeshMeasurements.VolumeArea(oldW, oldW.TriangleIndices(), oldW.GetVertex).x * volScale;
            m.NewVolume = MeshMeasurements.VolumeArea(newW, newW.TriangleIndices(), newW.GetVertex).x * volScale;

            // Exact solid lost = Old \ NoSaddle.
            var lostBool = new ExactMeshBoolean(oldW, newW, ExactMeshBoolean.Operations.Difference) {
                SafeRounding = false,
                AllowOpenMeshes = false
            };
            m.LostBoolOk = lostBool.Compute();
            if (m.LostBoolOk && lostBool.Result != null && lostBool.Result.TriangleCount > 0) {
                DMesh3 lost = lostBool.Result;
                m.LostTris = lost.TriangleCount;
                m.LostVolume = MeshMeasurements.VolumeArea(lost, lost.TriangleIndices(), lost.GetVertex).x * volScale;
                m.LostVolumePctOfOld = m.OldVolume > 0 ? 100.0 * m.LostVolume / m.OldVolume : 0.0;
                m.LostVolumePerSaddle = m.SaddleCornersOmitted > 0 ? m.LostVolume / m.SaddleCornersOmitted : 0.0;
                m.LostComponents = CountConnectedComponents(lost);

                var inputTree = new DMeshAABBTree3(inW, autoBuild: true);
                var distsOverD = new List<double>(lost.VertexCount + lost.TriangleCount * 4);
                foreach (int vid in lost.VertexIndices())
                    distsOverD.Add(PointDistToTree(inputTree, lost.GetVertex(vid)) / dWork);
                foreach (int tid in lost.TriangleIndices()) {
                    Index3i t = lost.GetTriangle(tid);
                    Vector3d a = lost.GetVertex(t.a), b = lost.GetVertex(t.b), c = lost.GetVertex(t.c);
                    distsOverD.Add(PointDistToTree(inputTree, (a + b) * 0.5) / dWork);
                    distsOverD.Add(PointDistToTree(inputTree, (b + c) * 0.5) / dWork);
                    distsOverD.Add(PointDistToTree(inputTree, (c + a) * 0.5) / dWork);
                    distsOverD.Add(PointDistToTree(inputTree, (a + b + c) * (1.0 / 3.0)) / dWork);
                }
                distsOverD.Sort();
                m.LostSamplesTotal = distsOverD.Count;
                m.LostMinDistOverD = distsOverD[0];
                m.LostP01DistOverD = distsOverD[Math.Min(distsOverD.Count - 1, (int)(0.01 * (distsOverD.Count - 1)))];
                m.LostMedianDistOverD = distsOverD[distsOverD.Count / 2];
                m.LostMaxDistOverD = distsOverD[distsOverD.Count - 1];
                for (int i = 0; i < distsOverD.Count; ++i) {
                    if (distsOverD[i] < 1.0) m.LostSamplesBelowD++;
                    if (distsOverD[i] < 0.9999) m.LostSamplesBelow09999D++;
                    if (distsOverD[i] < 0.999) m.LostSamplesBelow0999D++;
                }
                m.EntirelyAboveD = m.LostSamplesBelow09999D == 0;
            }

            // Sanity check gained = NoSaddle \ Old (should be empty / 0 volume).
            var gainedBool = new ExactMeshBoolean(newW, oldW, ExactMeshBoolean.Operations.Difference) {
                SafeRounding = false,
                AllowOpenMeshes = false
            };
            m.GainedBoolOk = gainedBool.Compute();
            if (m.GainedBoolOk && gainedBool.Result != null && gainedBool.Result.TriangleCount > 0) {
                m.GainedTris = gainedBool.Result.TriangleCount;
                m.GainedVolume = MeshMeasurements.VolumeArea(
                    gainedBool.Result, gainedBool.Result.TriangleIndices(), gainedBool.Result.GetVertex).x * volScale;
            }

            // Check min vertex distance of NoSaddle to input surface + oracle.
            var inTree2 = new DMeshAABBTree3(inW, autoBuild: true);
            double minV = double.PositiveInfinity;
            int below0999 = 0;
            foreach (int vid in newW.VertexIndices()) {
                double dist = PointDistToTree(inTree2, newW.GetVertex(vid));
                if (dist < minV) minV = dist;
                if (dist < 0.999 * dWork) below0999++;
            }
            m.NoSaddleMinVertexDistOverD = minV / dWork;
            m.NoSaddleVertsBelow0999D = below0999;

            var oracle = MiteredOffsetOracle.CheckSampledContainment(
                inW, newW, MeshMiteredOffset.OffsetModes.DoubleSided, dWork, miterLimit,
                isConvexInput: false, volumeSamples: 1000, seed: 42);
            m.NoSaddleOraclePassed = oracle.Passed;
            m.NoSaddleOracleSummary = oracle.Passed
                ? string.Format(CultureInfo.InvariantCulture, "PASS (minD={0:G5} maxD={1:G5})", oracle.MinObservedSurfaceDist / dWork, oracle.MaxObservedSurfaceDist / dWork)
                : oracle.FailureSummary;
            return m;
        }

        // =====================================================================
        // 6. Experiment 4: Drift d * |n_f . dir_e| vs clipEps on Sliver Faces
        // =====================================================================

        public static SliverDriftRow MeasureSliverDrift(
            string name, DMesh3 mesh, MeshMiteredOffset.OffsetModes mode, double distance, double miterLimit)
        {
            var ctx = BuildWorkFrame(mesh, mode, distance, miterLimit);
            bool dummyNonPos = false;
            PopulateEdgeClassifications(ctx, dst: null, dstKinds: null, out _, ref dummyNonPos);

            double B = 16.0;
            while (B < 4.0 * miterLimit) B *= 2.0;
            double clipEpsNorm = Math.Max(1e-11, 1e-13 * B);
            double clipEpsWork = clipEpsNorm * ctx.DWork;

            var row = new SliverDriftRow {
                Name = name,
                DWork = ctx.DWork,
                ClipEpsNorm = clipEpsNorm,
                ClipEpsWork = clipEpsWork
            };

            var rawDots = new List<double>();
            var canonDots = new List<double>();

            for (int v = 0; v < ctx.WorkVerts.Length; ++v) {
                var umbs = ctx.VertUmbrellas[v];
                if (umbs == null) continue;
                Vector3d vPos = ctx.WorkVerts[v];
                for (int u = 0; u < umbs.Count; ++u) {
                    var umb = umbs[u];
                    if (umb.Count < 3) continue;
                    var umbSet = new HashSet<int>(umb);

                    bool hasPos = ctx.DoPos && CollectUmbrellaConvexEdges(ctx.VertPosConvex[v], umbSet, out _) >= 2;
                    bool hasNeg = ctx.DoNeg && CollectUmbrellaConvexEdges(ctx.VertNegConvex[v], umbSet, out _) >= 2;
                    int sides = (hasPos ? 1 : 0) + (hasNeg ? 1 : 0);
                    if (sides == 0) continue;

                    bool rawCornerExceed = false, rawCorner1e9 = false;
                    bool canonCornerExceed = false, canonCorner1e9 = false;

                    for (int i = 0; i < umb.Count; ++i) {
                        int tid = umb[i];
                        Index3i f = ctx.Tris[tid];
                        int other0 = f.a == v ? f.b : f.a;
                        int other1 = f.c == v ? f.b : f.c;
                        int[] others = { other0, other1 };
                        for (int oi = 0; oi < 2; ++oi) {
                            if (!SafeNormalize(ctx.WorkVerts[others[oi]] - vPos, out Vector3d dir, out _))
                                continue;
                            double rDot = Math.Abs(ctx.RawFaceNormal[tid].Dot(dir));
                            double cDot = Math.Abs(ctx.FaceNormal[tid].Dot(dir));
                            double rWork = ctx.DWork * rDot;
                            double cWork = ctx.DWork * cDot;

                            for (int s = 0; s < sides; ++s) {
                                row.FaceEdgePairs++;
                                rawDots.Add(rDot);
                                canonDots.Add(cDot);
                                if (rDot > row.MaxRawDot) row.MaxRawDot = rDot;
                                if (rWork > row.MaxRawWorkDrift) row.MaxRawWorkDrift = rWork;
                                if (rDot > clipEpsNorm) { row.RawPairsExceedClipEpsNorm++; rawCornerExceed = true; }
                                if (rDot > 1e-9) { row.RawPairsExceed1e9++; rawCorner1e9 = true; }
                                if (rWork > clipEpsNorm) row.RawPairsExceedRawWork1e11++;

                                if (cDot > row.MaxCanonDot) row.MaxCanonDot = cDot;
                                if (cWork > row.MaxCanonWorkDrift) row.MaxCanonWorkDrift = cWork;
                                if (cDot > clipEpsNorm) { row.CanonPairsExceedClipEpsNorm++; canonCornerExceed = true; }
                                if (cDot > 1e-9) { row.CanonPairsExceed1e9++; canonCorner1e9 = true; }
                                if (cWork > clipEpsNorm) row.CanonPairsExceedRawWork1e11++;
                            }
                        }
                    }

                    row.CornersEvaluated += sides;
                    if (rawCornerExceed) row.RawCornersExceedClipEpsNorm += sides;
                    if (rawCorner1e9) row.RawCornersExceed1e9 += sides;
                    if (canonCornerExceed) row.CanonCornersExceedClipEpsNorm += sides;
                    if (canonCorner1e9) row.CanonCornersExceed1e9 += sides;
                }
            }

            if (rawDots.Count > 0) {
                rawDots.Sort();
                canonDots.Sort();
                int p99 = Math.Min(rawDots.Count - 1, (int)(0.99 * (rawDots.Count - 1)));
                row.P99RawDot = rawDots[p99];
                row.P99CanonDot = canonDots[p99];
            }
            return row;
        }

        public static DMesh3 BuildSeededSolidWithSlivers(int seed, out double distance)
        {
            var rng = new Random(seed * 3571 + 19);
            DMesh3 mesh = MetamorphicGapHelpers.SeededSolid(seed, allowSlivers: true);
            double diag = MetamorphicGapHelpers.TriBounds(mesh).DiagonalLength;
            distance = (0.03 + 0.03 * rng.NextDouble()) * diag;
            return mesh;
        }

        /// <summary>
        /// Builds a closed wedge/prism with a controlled sliver face of aspect ratio 1 / sliverRatio
        /// (altitude = sliverRatio * baseLen) for synthetic sliver-drift measurement.
        /// </summary>
        public static DMesh3 MakeSliverFaceBox(double sliverRatio)
        {
            // Unit box [0,1]^3 whose top face z=1 is subdivided by an interior vertex near the y=0 edge
            // at distance sliverRatio from the edge, creating a sliver triangle of aspect ratio ~1/sliverRatio.
            var m = new DMesh3();
            int v0 = m.AppendVertex(new Vector3d(0, 0, 0));
            int v1 = m.AppendVertex(new Vector3d(1, 0, 0));
            int v2 = m.AppendVertex(new Vector3d(1, 1, 0));
            int v3 = m.AppendVertex(new Vector3d(0, 1, 0));
            int v4 = m.AppendVertex(new Vector3d(0, 0, 1));
            int v5 = m.AppendVertex(new Vector3d(1, 0, 1));
            int v6 = m.AppendVertex(new Vector3d(1, 1, 1));
            int v7 = m.AppendVertex(new Vector3d(0, 1, 1));
            // Slightly raised peak (z = 1 + 0.1 * sliverRatio) shifted to y = sliverRatio so the narrow front-top face
            // (v4, v5, vPeak) is a genuine non-coplanar sliver of altitude ~sliverRatio!
            int vPeak = m.AppendVertex(new Vector3d(0.5, sliverRatio, 1.0 + 0.1 * sliverRatio));

            // Bottom
            m.AppendTriangle(v0, v2, v1); m.AppendTriangle(v0, v3, v2);
            // Sides
            m.AppendTriangle(v0, v1, v5); m.AppendTriangle(v0, v5, v4);
            m.AppendTriangle(v1, v2, v6); m.AppendTriangle(v1, v6, v5);
            m.AppendTriangle(v2, v3, v7); m.AppendTriangle(v2, v7, v6);
            m.AppendTriangle(v3, v0, v4); m.AppendTriangle(v3, v4, v7);
            // Top fan around vPeak (4 triangles, front one has altitude ~sliverRatio!)
            m.AppendTriangle(v4, v5, vPeak);
            m.AppendTriangle(v5, v6, vPeak);
            m.AppendTriangle(v6, v7, vPeak);
            m.AppendTriangle(v7, v4, vPeak);
            return m;
        }

        // Exact mirror of MeshMiteredOffset.emit_vertex_corner_clipped (lines 2993-3247).
        static bool EmitLegacyCorner(DMesh3 dst, int v, List<int> umbrella, HashSet<int> umbSet,
            Vector3d[] workVerts, List<Index3i> tris, Vector3d[] faceNormals, double side,
            List<(Vector3d n, double rhs)> extraPlanes, List<(int tri, int otherVert, int oppVert)> bndAtV,
            double d, double miterLimit, ref bool nonPositivePolyhedron, List<byte> outTriKinds)
        {
            var normals = new List<Vector3d>(umbrella.Count);
            var planes = new List<(Vector3d n, double rhs)>(umbrella.Count * 2 + 4);
            Vector3d vPos = workVerts[v];
            Vector3d normalSum = Vector3d.Zero;

            for (int i = 0; i < umbrella.Count; ++i) {
                Vector3d n = side * faceNormals[umbrella[i]];
                bool dup = false;
                for (int j = 0; j < normals.Count; ++j)
                    if (normals[j].Dot(n) > CoplanarDotThreshold) { dup = true; break; }
                if (!dup) { normals.Add(n); planes.Add((n, 1.0)); normalSum += n; }
            }
            if (normals.Count < 3) return false;

            var edgePlanes = new List<(Vector3d dir, double rhs, double maxLenNorm)>(umbrella.Count + 2);
            for (int i = 0; i < umbrella.Count; ++i) {
                Index3i f = tris[umbrella[i]];
                AddUniqueEdgePlane(edgePlanes, vPos, f.a == v ? workVerts[f.b] : workVerts[f.a], d, 0.02);
                AddUniqueEdgePlane(edgePlanes, vPos, f.c == v ? workVerts[f.b] : workVerts[f.c], d, 0.02);
            }

            bool hasBackStop = TryStrictConeAxis(normals, normalSum, out Vector3d nAvg);
            if (!hasBackStop) {
                Vector3d negEdgeSum = Vector3d.Zero;
                for (int i = 0; i < edgePlanes.Count; ++i) negEdgeSum -= edgePlanes[i].dir;
                hasBackStop = TryStrictConeAxis(normals, negEdgeSum, out nAvg);
            }
            if (!hasBackStop) {
                var dualCone = MeshMiteredOffset.ConvexPolyhedron.CreateBox(1.0);
                bool feasible = true;
                for (int i = 0; i < normals.Count; ++i)
                    if (!dualCone.Clip(-normals[i], 0.0, 1e-12)) { feasible = false; break; }
                if (feasible) {
                    var coneUsed = dualCone.CollectUsedVertexIndices();
                    Vector3d centroid = Vector3d.Zero;
                    for (int i = 0; i < coneUsed.Count; ++i) centroid += dualCone.Verts[coneUsed[i]];
                    hasBackStop = TryStrictConeAxis(normals, centroid, out nAvg);
                }
            }

            if (extraPlanes != null) {
                for (int i = 0; i < extraPlanes.Count; ++i) {
                    double normRhs = double.IsNaN(extraPlanes[i].rhs) ? 1.0 : extraPlanes[i].rhs / d;
                    AddUniquePlaneNorm(planes, extraPlanes[i].n, normRhs);
                }
            }

            List<Vector3d> rimPlanes = null;
            if (bndAtV != null) {
                for (int i = 0; i < bndAtV.Count; ++i) {
                    var be = bndAtV[i];
                    if (!umbSet.Contains(be.tri)) continue;
                    if (!SafeNormalize(workVerts[be.otherVert] - vPos, out Vector3d edgeUnit, out _)) continue;
                    Vector3d nFace = side * faceNormals[be.tri];
                    if (!SafeNormalize(nFace.Cross(edgeUnit), out Vector3d rimOut, out _)) continue;
                    if (rimOut.Dot(workVerts[be.oppVert] - vPos) > 0) rimOut = -rimOut;
                    if (RimCutsUmbrella(rimOut, v, vPos, umbrella, workVerts, tris)) continue;
                    if (rimPlanes == null) rimPlanes = new List<Vector3d>(2);
                    bool dup = false;
                    for (int j = 0; j < rimPlanes.Count; ++j)
                        if (rimPlanes[j].Dot(rimOut) > CoplanarDotThreshold) { dup = true; break; }
                    if (!dup) rimPlanes.Add(rimOut);
                }
            }

            double B = 16.0;
            while (B < 4.0 * miterLimit) B *= 2.0;
            double clipEps = Math.Max(1e-11, 1e-13 * B);
            double boundLimit = 0.5 * B;

            const byte outerKind = (byte)MeshMiteredOffset.OffsetPrimitiveKind.CornerOuter;
            const byte slabKind = (byte)MeshMiteredOffset.OffsetPrimitiveKind.CornerOverlapSlab;
            var poly = MeshMiteredOffset.ConvexPolyhedron.CreateBox(B, trackKinds: outTriKinds != null, initialKind: outerKind);
            for (int i = 0; i < planes.Count; ++i)
                if (!poly.Clip(planes[i].n, planes[i].rhs, clipEps, outerKind)) return false;
            if (hasBackStop) {
                double backStopRhs = 0.01;
                for (int i = 0; i < edgePlanes.Count; ++i)
                    backStopRhs = Math.Min(backStopRhs, 0.25 * edgePlanes[i].maxLenNorm);
                if (!poly.Clip(-nAvg, backStopRhs, clipEps, slabKind)) return false;
            }
            if (rimPlanes != null) {
                for (int i = 0; i < rimPlanes.Count; ++i)
                    if (!poly.Clip(rimPlanes[i], 0.0, clipEps, outerKind)) return false;
            }

            bool appliedBevelCap = false;
            if (hasBackStop) {
                var preUsed = poly.CollectUsedVertexIndices();
                bool exceedsAlongAxis = false;
                for (int i = 0; i < preUsed.Count; ++i)
                    if (nAvg.Dot(poly.Verts[preUsed[i]]) > miterLimit * (1.0 + 1e-5)) { exceedsAlongAxis = true; break; }
                if (exceedsAlongAxis) {
                    if (!poly.Clip(nAvg, miterLimit, clipEps, outerKind)) return false;
                    AddUniquePlaneNorm(planes, nAvg, miterLimit);
                    appliedBevelCap = true;
                    preUsed = poly.CollectUsedVertexIndices();
                } else {
                    double clampThresh = miterLimit * (1.0 + 1e-5);
                    var clipDirs = new List<Vector3d>(4);
                    for (int i = 0; i < preUsed.Count; ++i) {
                        Vector3d p = poly.Verts[preUsed[i]];
                        if (Math.Abs(p.x) >= boundLimit || Math.Abs(p.y) >= boundLimit || Math.Abs(p.z) >= boundLimit) continue;
                        if (!IsTrueOuterApex(normals, planes, p)) continue;
                        double plen = p.Length;
                        if (plen > clampThresh) AddUniqueDir(clipDirs, p / plen);
                    }
                    if (clipDirs.Count > 0) {
                        for (int i = 0; i < clipDirs.Count; ++i) {
                            if (!poly.Clip(clipDirs[i], miterLimit, clipEps, outerKind)) return false;
                            AddUniquePlaneNorm(planes, clipDirs[i], miterLimit);
                        }
                        appliedBevelCap = true;
                        preUsed = poly.CollectUsedVertexIndices();
                    }
                }
                for (int i = 0; i < preUsed.Count; ++i) {
                    Vector3d p = poly.Verts[preUsed[i]];
                    if (Math.Abs(p.x) >= boundLimit || Math.Abs(p.y) >= boundLimit || Math.Abs(p.z) >= boundLimit) continue;
                    if (!IsTrueOuterApex(normals, planes, p)) continue;
                    for (int e = 0; e < edgePlanes.Count; ++e) {
                        double proj = edgePlanes[e].dir.Dot(p);
                        if (proj > edgePlanes[e].rhs) {
                            double relaxed = Math.Min(edgePlanes[e].maxLenNorm, proj + 0.02);
                            if (relaxed > edgePlanes[e].rhs)
                                edgePlanes[e] = (edgePlanes[e].dir, relaxed, edgePlanes[e].maxLenNorm);
                        }
                    }
                }
            }

            for (int i = 0; i < edgePlanes.Count; ++i)
                if (!poly.Clip(edgePlanes[i].dir, edgePlanes[i].rhs, clipEps, slabKind)) return false;
            var used = poly.CollectUsedVertexIndices();
            if (used.Count < 4) return false;
            for (int i = 0; i < used.Count; ++i) {
                Vector3d p = poly.Verts[used[i]];
                if (Math.Abs(p.x) >= boundLimit || Math.Abs(p.y) >= boundLimit || Math.Abs(p.z) >= boundLimit) return false;
            }
            if (!appliedBevelCap) {
                double clampThresh = miterLimit * (1.0 + 1e-5);
                var clipDirs = new List<Vector3d>(4);
                for (int i = 0; i < used.Count; ++i) {
                    Vector3d p = poly.Verts[used[i]];
                    double plen = p.Length;
                    if (plen > clampThresh) AddUniqueDir(clipDirs, p / plen);
                }
                for (int i = 0; i < clipDirs.Count; ++i)
                    if (!poly.Clip(clipDirs[i], miterLimit, clipEps, outerKind)) return false;
            }

            return poly.EmitScaled(dst, vPos, d, ref nonPositivePolyhedron, outTriKinds: outTriKinds);
        }

        static double PointDistToTree(DMeshAABBTree3 tree, Vector3d p)
        {
            int t = tree.FindNearestTriangle(p, out double dSq);
            return t != DMesh3.InvalidID ? Math.Sqrt(Math.Max(0.0, dSq)) : double.PositiveInfinity;
        }

        static double MaxVertexDistanceToMesh(DMesh3 src, DMesh3 target)
        {
            var tree = new DMeshAABBTree3(target, autoBuild: true);
            double maxD = 0.0;
            foreach (int vid in src.VertexIndices()) {
                double d = PointDistToTree(tree, src.GetVertex(vid));
                if (d > maxD) maxD = d;
            }
            return maxD;
        }

        static int CountConnectedComponents(DMesh3 mesh)
        {
            var visited = new bool[mesh.MaxTriangleID];
            var q = new Queue<int>();
            int comps = 0;
            foreach (int tid in mesh.TriangleIndices()) {
                if (visited[tid]) continue;
                comps++;
                visited[tid] = true;
                q.Enqueue(tid);
                while (q.Count > 0) {
                    int cur = q.Dequeue();
                    Index3i nbrs = mesh.GetTriNeighbourTris(cur);
                    if (nbrs.a >= 0 && !visited[nbrs.a]) { visited[nbrs.a] = true; q.Enqueue(nbrs.a); }
                    if (nbrs.b >= 0 && !visited[nbrs.b]) { visited[nbrs.b] = true; q.Enqueue(nbrs.b); }
                    if (nbrs.c >= 0 && !visited[nbrs.c]) { visited[nbrs.c] = true; q.Enqueue(nbrs.c); }
                }
            }
            return comps;
        }

        static void FillKindsTo(List<byte> kinds, int count, byte kind)
        {
            while (kinds.Count < count) kinds.Add(kind);
        }

        static double SafeDiag(AxisAlignedBox3d b)
        {
            double d = b.DiagonalLength;
            return MathUtil.IsFinite(d) && d > 0 ? d : 1.0;
        }

        // 11. Measurement 2: Mixed Vertices of CubeSphere16 & N2114 vs Sigma^-
        // =====================================================================

        public sealed class MixedVsSigmaMinusSummary
        {
            public string CaseName;
            public int MixedCornersTotal;
            public int MixedR1Total;
            public int MixedRGe2Total;
            public int AnalyzedExact;
            public int AnalyzedExactR1;
            public int AnalyzedExactRGe2;
            public int SkippedExact;
            public int SigmaMinEqualsSigmaMax;
            public int SigmaMinDiffersFromSigmaMax;
            public int SigmaMinEqualsDnfCount;
            public int SigmaMaxEqualsCnfCount;
            public int R1MinEqMaxEqCnfCount;
            public int SigmaMinIsAllNegOnly;
            public int SigmaMinHasExtraCells;
            public int ExactOldEqualsSigmaMin;
            public int OldLargerThanSigmaMin;
            public int OldSmallerThanSigmaMin;
            public int OldBothDiffFromSigmaMin;
            public int LegacyAddsZeroAboveC1;
            public int SigmaMinAddsZeroAboveC1;
            public int SigmaMinContainsAllPW;
            public double MaxVolOldMinusSigmaMinNorm;
            public double MaxVolSigmaMinMinusOldNorm;
            public double SumVolOldMinusSigmaMinWork;
            public double SumVolSigmaMinMinusOldWork;
            public double SumVolSigmaMaxMinusMinWork;
            public int InvariantsFailed;
            public int RadialVisFailed;
            public double ExactAuditMs;
            public double SymDiffMs;
            public Dictionary<string, int> AllPatternCounts = new Dictionary<string, int>();
            public Dictionary<string, int> PatternCounts = new Dictionary<string, int>();

            // Full-mesh ExactMeshBoolean symmetric difference (reusing item 2's MeasureSymDiffAndOracle):
            // Compare master (old) vs a solid where every mixed corner's legacy polyhedron is replaced
            // by Sigma^- clipped to the local vertex neighborhood!
            public bool FullMeshBoolOk;
            public double FullMeshOldMinusNew;
            public double FullMeshNewMinusOld;
            public double FullMeshSymDiff;
            public double FullMeshRelVolDiff;
            public bool FullMeshOraclePass;
            public int FullMeshSamplesBelow0999d;
            public string FullMeshNote;
        }

        sealed class QuickMixedPatternInfo
        {
            public int PatchCount;
            public int ReflexRuns;
            public int ConvexRuns;
            public List<Vector3d> PatchNormals;
            public List<List<int>> ReflexChains;
            public List<int> CycW;
            public Vector3d NAvg;
        }

        static QuickMixedPatternInfo InspectMixedPatternQuick(
            WorkFrameContext ctx, int v, List<int> umb, double side)
        {
            if (!TryBuildCyclicUmbrella(ctx, v, umb, side, out var cycF, out var cycW))
                return null;
            int k = cycF.Count;
            Vector3d vPos = ctx.WorkVerts[v];
            var fn = new Vector3d[k];
            Vector3d nSum = Vector3d.Zero;
            for (int i = 0; i < k; ++i) {
                fn[i] = side * ctx.FaceNormal[cycF[i]];
                nSum += fn[i];
            }
            var edgeType = new int[k];
            for (int i = 0; i < k; ++i) {
                int fPrev = cycF[(i - 1 + k) % k];
                int fCurr = cycF[i];
                if (ctx.PatchId[fPrev] == ctx.PatchId[fCurr] || fn[i].Dot(fn[(i - 1 + k) % k]) > CoplanarDotThreshold) {
                    edgeType[i] = 0; continue;
                }
                int o = ExactPredicates.Orient3d(vPos, ctx.WorkVerts[cycW[i]], ctx.WorkVerts[cycW[(i + 1) % k]], ctx.WorkVerts[cycW[(i - 1 + k) % k]]);
                edgeType[i] = o < 0 ? +1 : (o > 0 ? -1 : 0);
            }
            int startEdge = -1;
            for (int i = 0; i < k; ++i) if (edgeType[i] != 0) { startEdge = i; break; }
            if (startEdge < 0) return null;

            var patchN = new List<Vector3d>(k);
            var patchEntry = new List<int>(k);
            {
                int idx = startEdge;
                for (int step = 0; step < k; ) {
                    int eType = edgeType[idx];
                    Vector3d pn = fn[idx];
                    step++; idx = (idx + 1) % k;
                    while (step < k && edgeType[idx] == 0) { step++; idx = (idx + 1) % k; }
                    patchN.Add(pn);
                    patchEntry.Add(eType);
                }
            }
            int np = patchN.Count;
            if (np < 3) return null;

            int firstPlus = -1, firstMinus = -1;
            for (int p = 0; p < np; ++p) {
                if (patchEntry[p] > 0 && firstPlus < 0) firstPlus = p;
                if (patchEntry[p] < 0 && firstMinus < 0) firstMinus = p;
            }
            var reflexChains = new List<List<int>>();
            if (firstPlus >= 0) {
                int p = firstPlus;
                for (int step = 0; step < np; ) {
                    var grp = new List<int> { p };
                    step++; p = (p + 1) % np;
                    while (step < np && patchEntry[p] == -1) { grp.Add(p); step++; p = (p + 1) % np; }
                    reflexChains.Add(grp);
                }
            } else {
                var grp = new List<int>(np);
                for (int p = 0; p < np; ++p) grp.Add(p);
                reflexChains.Add(grp);
            }

            int plusRuns = 0, minusRuns = 0;
            for (int p = 0; p < np; ++p) {
                int prev = patchEntry[(p - 1 + np) % np];
                int curr = patchEntry[p];
                if (curr > 0 && prev < 0) plusRuns++;
                if (curr < 0 && prev > 0) minusRuns++;
            }
            if (plusRuns == 0 && firstPlus >= 0) plusRuns = 1;
            if (minusRuns == 0 && firstMinus >= 0) minusRuns = 1;

            TryStrictConeAxis(patchN, nSum, out Vector3d nAvg);
            return new QuickMixedPatternInfo {
                PatchCount = np,
                ReflexRuns = minusRuns,
                ConvexRuns = plusRuns,
                PatchNormals = patchN,
                ReflexChains = reflexChains,
                CycW = cycW,
                NAvg = nAvg
            };
        }

        public static MixedVsSigmaMinusSummary RunMixedVsSigmaMinusExperiment(
            string caseName, DMesh3 mesh, MeshMiteredOffset.OffsetModes mode, double distance, double miterLimit,
            int maxExactVerts = -1, bool verboseProgress = false)
        {
            var swExact = System.Diagnostics.Stopwatch.StartNew();
            var ctx = BuildWorkFrame(mesh, mode, distance, miterLimit);
            bool dummyNonPos = false;
            PopulateEdgeClassifications(ctx, dst: null, dstKinds: null, out _, ref dummyNonPos);

            var sum = new MixedVsSigmaMinusSummary { CaseName = caseName };
            double d3 = ctx.DWork * ctx.DWork * ctx.DWork;

            // Pass 0: Fast exact pattern census across 100% of mixed corners!
            var mixedItems = new List<(int v, List<int> umb, HashSet<int> umbSet, double side, List<(Vector3d n, double rhs)> extra, QuickMixedPatternInfo quick)>();
            var r1Indices = new List<int>();
            var rGe2Indices = new List<int>();

            for (int v = 0; v < ctx.WorkVerts.Length; ++v) {
                var umbs = ctx.VertUmbrellas[v];
                if (umbs == null) continue;
                var bndAtV = ctx.VertBoundaryEdges != null ? ctx.VertBoundaryEdges[v] : null;
                for (int u = 0; u < umbs.Count; ++u) {
                    var umb = umbs[u];
                    if (umb.Count < 3) continue;
                    var umbSet = new HashSet<int>(umb);

                    foreach (double side in new[] { +1.0, -1.0 }) {
                        if (side > 0 && !ctx.DoPos) continue;
                        if (side < 0 && !ctx.DoNeg) continue;
                        var convArr = side > 0 ? ctx.VertPosConvex[v] : ctx.VertNegConvex[v];
                        if (CollectUmbrellaConvexEdges(convArr, umbSet, out var extra) < 2) continue;
                        OffsetCornerClass cls = ClassifyCornerForSpike(ctx, v, umb, umbSet, side, extra, bndAtV, out bool legEm, out _);
                        if (!legEm || cls != OffsetCornerClass.MixedConvexLike) continue;

                        var quick = InspectMixedPatternQuick(ctx, v, umb, side);
                        int itemIdx = mixedItems.Count;
                        mixedItems.Add((v, umb, umbSet, side, extra, quick));
                        sum.MixedCornersTotal++;
                        if (quick != null) {
                            string pkAll = $"np={quick.PatchCount},r={quick.ReflexRuns},c={quick.ConvexRuns}";
                            sum.AllPatternCounts.TryGetValue(pkAll, out int cAll);
                            sum.AllPatternCounts[pkAll] = cAll + 1;
                            if (quick.ReflexRuns <= 1) { sum.MixedR1Total++; r1Indices.Add(itemIdx); }
                            else { sum.MixedRGe2Total++; rGe2Indices.Add(itemIdx); }
                        } else {
                            rGe2Indices.Add(itemIdx);
                        }
                    }
                }
            }

            // Select which mixed corners run full exact BigRat arrangement:
            // - maxExactVerts <= 0: ALL mixed corners!
            // - maxExactVerts > 0: stratified across r>=2 (up to all, or half of budget if huge) + evenly spaced r==1!
            var toRunExact = new HashSet<int>();
            if (maxExactVerts <= 0 || maxExactVerts >= mixedItems.Count) {
                for (int i = 0; i < mixedItems.Count; ++i) toRunExact.Add(i);
            } else {
                // Always prioritize r>=2 evenly (up to half budget, or all if <= budget/2), rest evenly across r==1
                int r2Budget = Math.Min(rGe2Indices.Count, Math.Max(10, maxExactVerts / 2));
                if (r2Budget > 0) {
                    for (int k = 0; k < r2Budget; ++k)
                        toRunExact.Add(rGe2Indices[(int)((long)k * rGe2Indices.Count / r2Budget)]);
                }
                int r1Budget = Math.Min(r1Indices.Count, Math.Max(0, maxExactVerts - toRunExact.Count));
                if (r1Budget > 0) {
                    for (int k = 0; k < r1Budget; ++k)
                        toRunExact.Add(r1Indices[(int)((long)k * r1Indices.Count / r1Budget)]);
                }
            }

            if (verboseProgress) {
                string allPats = "";
                foreach (var kv in sum.AllPatternCounts) allPats += $"{kv.Key}:{kv.Value} ";
                Console.Error.WriteLine($"  [AW2 {caseName}] census: total={sum.MixedCornersTotal} (r1={sum.MixedR1Total}, r>=2={sum.MixedRGe2Total}) exactPlan={toRunExact.Count} | {allPats.Trim()}");
            }

            // Cache exact Sigma^- results per (v, side) AND quick pattern info for single-pass full-mesh SymDiff!
            var cachedRows = new Dictionary<(int v, double side), VertexFourFillExactRow>();
            var quickByVert = new Dictionary<(int v, double side), QuickMixedPatternInfo>();
            for (int idx = 0; idx < mixedItems.Count; ++idx) {
                var it = mixedItems[idx];
                if (it.quick != null) quickByVert[(it.v, it.side)] = it.quick;
                if (!toRunExact.Contains(idx)) continue;

                var row = AnalyzeVertexFourFillsExact(caseName, ctx, it.v, it.umb, it.umbSet, it.side, it.extra, includeLegacyComparison: true, fastMixedMode: true);
                if (row == null) { sum.SkippedExact++; continue; }
                cachedRows[(it.v, it.side)] = row;
                sum.AnalyzedExact++;
                if (row.ReflexRuns <= 1) {
                    sum.AnalyzedExactR1++;
                    if (row.VolSigmaMaxMinusSigmaMin.IsZero && row.SigmaMaxEqualsCnf)
                        sum.R1MinEqMaxEqCnfCount++;
                } else {
                    sum.AnalyzedExactRGe2++;
                }
                if (!row.InvariantsOk) sum.InvariantsFailed++;
                if (!row.RadialVisOk) sum.RadialVisFailed++;
                if (row.SigmaMinEqualsDnf) sum.SigmaMinEqualsDnfCount++;
                if (row.SigmaMaxEqualsCnf) sum.SigmaMaxEqualsCnfCount++;
                if (row.VolSigmaMaxMinusSigmaMin.IsZero) sum.SigmaMinEqualsSigmaMax++;
                else {
                    sum.SigmaMinDiffersFromSigmaMax++;
                    sum.SumVolSigmaMaxMinusMinWork += row.VolSigmaMaxMinusSigmaMin.ToDouble() * d3;
                }
                if (row.CachedSigmaMinSigns != null && row.CachedSigmaMinSigns.Count == 1)
                    sum.SigmaMinIsAllNegOnly++;
                else
                    sum.SigmaMinHasExtraCells++;

                string pk = $"np={row.PatchCount},r={row.ReflexRuns},c={row.ConvexRuns}";
                sum.PatternCounts.TryGetValue(pk, out int pc);
                sum.PatternCounts[pk] = pc + 1;

                if (row.SigmaMinContainsAllPrismsAndWedges) sum.SigmaMinContainsAllPW++;
                if (row.VolLegacyAboveC1.IsZero) sum.LegacyAddsZeroAboveC1++;
                if (row.VolSigmaMinAboveC1.IsZero) sum.SigmaMinAddsZeroAboveC1++;

                bool oldGt = row.VolOldMinusSigmaMin.Sign > 0;
                bool oldLt = row.VolSigmaMinMinusOld.Sign > 0;
                if (!oldGt && !oldLt) sum.ExactOldEqualsSigmaMin++;
                else if (oldGt && !oldLt) sum.OldLargerThanSigmaMin++;
                else if (!oldGt && oldLt) sum.OldSmallerThanSigmaMin++;
                else sum.OldBothDiffFromSigmaMin++;

                double om = row.VolOldMinusSigmaMin.ToDouble();
                double mo = row.VolSigmaMinMinusOld.ToDouble();
                if (om > sum.MaxVolOldMinusSigmaMinNorm) sum.MaxVolOldMinusSigmaMinNorm = om;
                if (mo > sum.MaxVolSigmaMinMinusOldNorm) sum.MaxVolSigmaMinMinusOldNorm = mo;
                sum.SumVolOldMinusSigmaMinWork += om * d3;
                sum.SumVolSigmaMinMinusOldWork += mo * d3;

                if (verboseProgress && (sum.AnalyzedExact <= 5 || sum.AnalyzedExact % 25 == 0)) {
                    Console.Error.WriteLine(string.Format(CultureInfo.InvariantCulture,
                        "  [AW2 {0}] {1}/{2} ({3:F1}s) v={4} pat={5} ({6}) min==max:{7} max==CNF:{8} min==DNF:{9} sigCells={10} old\\min={11:E2} min\\old={12:E2}",
                        caseName, sum.AnalyzedExact, toRunExact.Count, swExact.Elapsed.TotalSeconds,
                        it.v, row.EdgeSignPattern, pk, row.VolSigmaMaxMinusSigmaMin.IsZero,
                        row.SigmaMaxEqualsCnf, row.SigmaMinEqualsDnf, row.CachedSigmaMinSigns?.Count ?? 0, om, mo));
                }
            }
            swExact.Stop();
            sum.ExactAuditMs = swExact.Elapsed.TotalMilliseconds;

            // Full-mesh ExactMeshBoolean symmetric-difference check across 100% of ALL mixed vertices
            // (reusing MeasureSymDiffAndOracle from item 2)!
            var swSym = System.Diagnostics.Stopwatch.StartNew();
            RunFullMeshSigmaMinMixedSymDiff(caseName, mesh, mode, distance, miterLimit, cachedRows, quickByVert, sum);
            swSym.Stop();
            sum.SymDiffMs = swSym.Elapsed.TotalMilliseconds;
            return sum;
        }

        static void RunFullMeshSigmaMinMixedSymDiff(
            string caseName, DMesh3 mesh, MeshMiteredOffset.OffsetModes mode, double distance, double miterLimit,
            Dictionary<(int v, double side), VertexFourFillExactRow> cachedRows,
            Dictionary<(int v, double side), QuickMixedPatternInfo> quickByVert,
            MixedVsSigmaMinusSummary sum)
        {
            // Compare master (Old = Legacy) against the single-shell #2424 distributive-cap Outward solid
            // (exact CNF at all qualifying interior vertices: equals Sigma^- identically on 100% of Tier-1 and r=1
            // mixed vertices, and differs from Sigma^- by <= 1e-13 on r=2 mixed vertices — 6-7 orders of magnitude
            // smaller than Sigma^- \ Old ~ 1e-6 — while eliminating the 2,353 overlapping 179-deg pocket slivers).
            var oldRes = RunPrototypePipeline(caseName, mesh, mode, distance, miterLimit, CornerPrototypeMode.Legacy, collectProvenance: false);
            var ctx = BuildWorkFrame(mesh, mode, distance, miterLimit);
            int nv = ctx.WorkVerts.Length;
            int nt = ctx.Tris.Count;

            double b2424 = 64.0;
            while (b2424 < 8.0 * miterLimit) b2424 *= 2.0;
            double maxNormR = miterLimit * (1.0 - 1e-5);

            var isCapVert = new bool[nv];
            var posCaps = new Dictionary<int, List<Vector3d>>[nv];
            int capVertCount = 0;

            for (int v = 0; v < nv; ++v) {
                var umbs = ctx.VertUmbrellas[v];
                if (umbs == null || umbs.Count != 1) continue;
                var bndAtV = ctx.VertBoundaryEdges != null ? ctx.VertBoundaryEdges[v] : null;
                if (bndAtV != null && bndAtV.Count > 0) continue;
                var umb = umbs[0];
                if (umb.Count < 3 || umb.Count > 64) continue;
                if (!TryBuildCyclicUmbrella(ctx, v, umb, +1.0, out var cycF, out var cycW)) continue;

                // Mirror BisectorCaps.cs vertex pre-filter (uniqueNormals >= 3, coneOk > 0.70, no miter-clamped edges)
                var uniqueN = new List<Vector3d>(cycF.Count);
                bool edgesOk = true;
                for (int i = 0; i < cycF.Count; ++i) {
                    Vector3d nCurr = ctx.FaceNormal[cycF[i]];
                    bool dup = false;
                    for (int j = 0; j < uniqueN.Count; ++j)
                        if (uniqueN[j].Dot(nCurr) > CoplanarDotThreshold) { dup = true; break; }
                    if (!dup) uniqueN.Add(nCurr);

                    int fPrev = cycF[(i - 1 + cycF.Count) % cycF.Count];
                    int fCurr = cycF[i];
                    if (ctx.PatchId[fPrev] != ctx.PatchId[fCurr]) {
                        Vector3d nPrev = ctx.FaceNormal[fPrev];
                        double dot = Math.Max(-1.0, Math.Min(1.0, nPrev.Dot(nCurr)));
                        double halfSumSq = 0.5 * (1.0 + dot);
                        if (!(halfSumSq > 0.0) || 1.0 / Math.Sqrt(halfSumSq) > maxNormR) { edgesOk = false; break; }
                    }
                }
                if (!edgesOk || uniqueN.Count < 3) continue;
                Vector3d nSum = Vector3d.Zero;
                for (int i = 0; i < uniqueN.Count; ++i) nSum += uniqueN[i];
                if (!TryStrictConeAxis(uniqueN, nSum, out Vector3d nAvg)) continue;
                bool coneOk = true;
                for (int i = 0; i < uniqueN.Count; ++i)
                    if (uniqueN[i].Dot(nAvg) <= 0.70) { coneOk = false; break; }
                if (!coneOk) continue;

                var cap = MeshMiteredOffset.build_vertex_distributive_cap(
                    v, cycF, cycW, ctx.WorkVerts, ctx.FaceNormal, ctx.PatchId,
                    ctx.DWork, +1.0, b2424, maxNormR);
                if (cap != null) {
                    isCapVert[v] = true;
                    posCaps[v] = cap;
                    capVertCount++;
                }
            }

            // Validate core faces (all 3 vertices have caps & valid ear-clipped top polygon)
            var isCoreFace = new bool[nt];
            int coreFaceCount = 0;
            for (int t = 0; t < nt; ++t) {
                if (!ctx.FaceValid[t]) continue;
                Index3i f = ctx.Tris[t];
                if (!(isCapVert[f.a] && isCapVert[f.b] && isCapVert[f.c])) continue;
                if (TryBuildCoreBisectorPolySpike(t, f, ctx.WorkVerts, posCaps, out var pts, out _, out _, out _)) {
                    double a2 = (ctx.WorkVerts[f.b] - ctx.WorkVerts[f.a]).Cross(ctx.WorkVerts[f.c] - ctx.WorkVerts[f.a]).Length;
                    if (a2 > 0.0 && TryEarClipSpike(pts, ctx.FaceNormal[t], a2, out _)) {
                        isCoreFace[t] = true;
                        coreFaceCount++;
                    }
                }
            }

            // Determine absorbed edges (both incident faces are core) and interior core vertices (all incident faces are core)
            var edgeCoreCount = new Dictionary<long, int>(nt * 3);
            var vertAllCore = new bool[nv];
            for (int v = 0; v < nv; ++v) vertAllCore[v] = isCapVert[v];
            for (int t = 0; t < nt; ++t) {
                if (!ctx.FaceValid[t]) continue;
                Index3i f = ctx.Tris[t];
                if (!isCoreFace[t]) {
                    vertAllCore[f.a] = false; vertAllCore[f.b] = false; vertAllCore[f.c] = false;
                } else {
                    long k0 = EdgeKey(f.a, f.b), k1 = EdgeKey(f.b, f.c), k2 = EdgeKey(f.c, f.a);
                    edgeCoreCount[k0] = edgeCoreCount.TryGetValue(k0, out int c0) ? c0 + 1 : 1;
                    edgeCoreCount[k1] = edgeCoreCount.TryGetValue(k1, out int c1) ? c1 + 1 : 1;
                    edgeCoreCount[k2] = edgeCoreCount.TryGetValue(k2, out int c2) ? c2 + 1 : 1;
                }
            }

            var combined = new DMesh3();
            bool nonPos = false;
            int coreEmitted = 0, stdPrisms = 0, borderPrisms = 0;
            for (int t = 0; t < nt; ++t) {
                if (!ctx.FaceValid[t]) continue;
                Index3i f = ctx.Tris[t];
                if (isCoreFace[t]) {
                    if (EmitCoreBisectorCellSpike(combined, t, f, ctx.WorkVerts, ctx.FaceNormal[t], posCaps, ctx.DWork))
                        coreEmitted++;
                } else {
                    Vector3d a = ctx.WorkVerts[f.a], b = ctx.WorkVerts[f.b], c = ctx.WorkVerts[f.c];
                    Vector3d off = ctx.DWork * ctx.FaceNormal[t];
                    MeshMiteredOffset.append_prism(combined, a, b, c, a + off, b + off, c + off, f.a, f.b, f.c, ref nonPos);
                    stdPrisms++;
                }
            }

            // Populate edge classifications; emit wedges ONLY for edges NOT shared by two core faces!
            PopulateEdgeClassifications(ctx, dst: null, dstKinds: null, out _, ref nonPos);
            // Emit wedges for non-absorbed convex edges via a fresh combined-like pass
            foreach (long key in ctx.EdgeKeys) {
                if (edgeCoreCount.TryGetValue(key, out int ec) && ec >= 2) continue;
                var inc = ctx.EdgeInc[key];
                if (inc.Count != 2) continue;
                var e0 = inc[0]; var e1 = inc[1];
                if (!(e0.u == e1.v && e0.v == e1.u)) continue;
                int t0 = e0.tri, t1 = e1.tri;
                if (ctx.PatchId[t0] == ctx.PatchId[t1]) continue;
                int u = e0.u, w = e0.v;
                int o = ExactPredicates.Orient3d(ctx.WorkVerts[u], ctx.WorkVerts[w], ctx.WorkVerts[e0.opp], ctx.WorkVerts[e1.opp]);
                if (o < 0) {
                    MeshMiteredOffset.emit_edge_wedge(
                        combined, ctx.WorkVerts[u], ctx.WorkVerts[w], u, w, ctx.WorkVerts[e0.opp],
                        ctx.FaceNormal[t0], ctx.FaceNormal[t1], ctx.DWork, miterLimit, isNegSide: false, t0, t1,
                        ctx.VertUmbrellas, ctx.VertTriToUmb, ctx.FaceNormal, out _, ref nonPos);
                }
            }

            // Emit legacy corners ONLY for non-all-core vertices (border + non-cap vertices)!
            for (int v = 0; v < nv; ++v) {
                if (vertAllCore[v]) continue;
                var umbs = ctx.VertUmbrellas[v];
                if (umbs == null) continue;
                var bndAtV = ctx.VertBoundaryEdges != null ? ctx.VertBoundaryEdges[v] : null;
                for (int u = 0; u < umbs.Count; ++u) {
                    var umb = umbs[u];
                    if (umb.Count < 3) continue;
                    var umbSet = new HashSet<int>(umb);
                    var convArr = ctx.VertPosConvex[v];
                    if (CollectUmbrellaConvexEdges(convArr, umbSet, out var extra) < 2) continue;
                    EmitLegacyCorner(combined, v, umb, umbSet, ctx.WorkVerts, ctx.Tris, ctx.FaceNormal, +1.0, extra, bndAtV,
                        ctx.DWork, ctx.MiterLimit, ref nonPos, null);
                    borderPrisms++;
                }
            }

            AxisAlignedBox3d boolBounds = combined.CachedBounds;
            if (mode != MeshMiteredOffset.OffsetModes.DoubleSided)
                boolBounds.Contain(ctx.WorkMesh.CachedBounds);
            double diagWork = SafeDiag(boolBounds);
            double roundingMaxDisp = Math.Min(1e-5, 0.05 * ctx.DWork / Math.Max(1.0, diagWork));
            DMesh3 cancelled = MeshMiteredOffset.CancelExactOppositeTriangles(ctx.WorkMesh, combined, out _);
            var booleanOp = new ExactMeshBoolean(cancelled, new DMesh3(), ExactMeshBoolean.Operations.Union) {
                SafeRounding = true,
                StrictRounding = true,
                RoundingMaxDisplacement = roundingMaxDisp,
                RoundingDegenerateArea = 1e-12,
                AllowOpenMeshes = false,
                CountInsideOutCells = true,
                CellGraphMinMeshes = 2,
                CellGraphMinPatches = 32
            };
            bool ok = booleanOp.Compute();
            sum.FullMeshBoolOk = ok;
            if (!ok || !oldRes.BooleanOk) {
                sum.FullMeshNote = $"BoolFailed(old={oldRes.BooleanOk},new={ok}:{booleanOp.Status},coreF={coreEmitted}/{nt},capV={capVertCount}/{nv})";
                return;
            }
            var cmp = MeasureSymDiffAndOracle(
                oldRes.WorkResultMesh, booleanOp.Result, ctx.WorkMesh, ctx.DWork, ctx.ScaleExp,
                mode, miterLimit, isOpenInput: !mesh.IsClosed());
            sum.FullMeshOldMinusNew = cmp.OldMinusNewVolume;
            sum.FullMeshNewMinusOld = cmp.NewMinusOldVolume;
            sum.FullMeshSymDiff = cmp.SymDiffVolume;
            sum.FullMeshRelVolDiff = cmp.RelVolDiff;
            sum.FullMeshOraclePass = cmp.OraclePassed;
            sum.FullMeshSamplesBelow0999d = cmp.ResultVertsBelow0999D;
            sum.FullMeshNote = $"cap2424Out: capV={capVertCount}/{nv}, coreF={coreEmitted}/{nt}, stdP={stdPrisms}, bndC={borderPrisms}, minVtxD/d={cmp.MinResultVertexDistOverD:F4}";
        }

        static bool ExactPosEqSpike(Vector3d a, Vector3d b) => a.x == b.x && a.y == b.y && a.z == b.z;

        static bool TryBuildCoreBisectorPolySpike(
            int t, Index3i f, Vector3d[] workVerts, Dictionary<int, List<Vector3d>>[] capArr,
            out List<Vector3d> polyPts, out List<Vector3d> cA, out List<Vector3d> cB, out List<Vector3d> cC)
        {
            polyPts = null;
            cA = capArr[f.a][t]; cB = capArr[f.b][t]; cC = capArr[f.c][t];
            Vector3d va = workVerts[f.a], vb = workVerts[f.b], vc = workVerts[f.c];
            double abSq = (vb - va).LengthSquared, bcSq = (vc - vb).LengthSquared, caSq = (va - vc).LengthSquared;
            if (!(abSq > 0.0) || !(bcSq > 0.0) || !(caSq > 0.0)) return false;
            if (!((cB[cB.Count - 1] - cA[0]).Dot(vb - va) > 1e-6 * abSq)) return false;
            if (!((cC[cC.Count - 1] - cB[0]).Dot(vc - vb) > 1e-6 * bcSq)) return false;
            if (!((cA[cA.Count - 1] - cC[0]).Dot(va - vc) > 1e-6 * caSq)) return false;

            var pts = new List<Vector3d>(cA.Count + cB.Count + cC.Count);
            void AddPt(Vector3d p) { if (pts.Count == 0 || !ExactPosEqSpike(pts[pts.Count - 1], p)) pts.Add(p); }
            for (int i = cA.Count - 1; i >= 0; --i) AddPt(cA[i]);
            for (int i = cB.Count - 1; i >= 0; --i) AddPt(cB[i]);
            for (int i = cC.Count - 1; i >= 0; --i) AddPt(cC[i]);
            while (pts.Count > 1 && ExactPosEqSpike(pts[0], pts[pts.Count - 1])) pts.RemoveAt(pts.Count - 1);
            if (pts.Count < 3) return false;

            int minIdx = 0;
            for (int i = 1; i < pts.Count; ++i)
                if (LexCompareVec(pts[i], pts[minIdx]) < 0) minIdx = i;
            if (minIdx != 0) {
                var rot = new List<Vector3d>(pts.Count);
                for (int i = 0; i < pts.Count; ++i) rot.Add(pts[(minIdx + i) % pts.Count]);
                pts = rot;
            }
            polyPts = pts;
            return true;
        }

        static bool TryEarClipSpike(List<Vector3d> pts, Vector3d normal, double origArea2, out List<(int, int, int)> trisOut)
        {
            trisOut = null;
            int n = pts.Count;
            if (n < 3 || !(origArea2 > 0.0)) return false;
            Vector3d refV = Math.Abs(normal.x) < 0.9 ? Vector3d.AxisX : Vector3d.AxisY;
            Vector3d u = normal.Cross(refV); if (!(u.LengthSquared > 0)) return false; u.Normalize();
            Vector3d v = normal.Cross(u); if (!(v.LengthSquared > 0)) return false; v.Normalize();
            var p2 = new Vector2d[n];
            Vector3d orig = pts[0];
            for (int i = 0; i < n; ++i) { Vector3d r = pts[i] - orig; p2[i] = new Vector2d(r.Dot(u), r.Dot(v)); }
            double signedArea2 = 0.0;
            for (int i = 0; i < n; ++i) {
                int j = (i + 1) % n;
                signedArea2 += p2[i].x * p2[j].y - p2[j].x * p2[i].y;
            }
            if (!(signedArea2 > 1e-8 * origArea2)) return false;
            double Cross2(Vector2d a, Vector2d b, Vector2d c) => (b.x - a.x) * (c.y - a.y) - (b.y - a.y) * (c.x - a.x);
            double inTriTol = -1e-14 * signedArea2;
            bool PointInTri(Vector2d p, Vector2d a, Vector2d b, Vector2d c) =>
                Cross2(a, b, p) >= inTriTol && Cross2(b, c, p) >= inTriTol && Cross2(c, a, p) >= inTriTol;

            trisOut = new List<(int, int, int)>(n - 2);
            var idx = new List<int>(n);
            for (int i = 0; i < n; ++i) idx.Add(i);
            while (idx.Count > 3) {
                int m = idx.Count, bestEar = -1; double bestScore = -1.0;
                for (int i = 0; i < m; ++i) {
                    int ia = idx[(i - 1 + m) % m], ib = idx[i], ic = idx[(i + 1) % m];
                    double cr = Cross2(p2[ia], p2[ib], p2[ic]);
                    if (!(cr > 0)) continue;
                    bool contains = false;
                    for (int j = 0; j < m; ++j) {
                        int k = idx[j];
                        if (k == ia || k == ib || k == ic) continue;
                        if (PointInTri(p2[k], p2[ia], p2[ib], p2[ic])) { contains = true; break; }
                    }
                    if (contains) continue;
                    double per = p2[ia].Distance(p2[ib]) + p2[ib].Distance(p2[ic]) + p2[ic].Distance(p2[ia]);
                    double score = per > 0 ? cr / (per * per) : 0;
                    if (score > bestScore) { bestScore = score; bestEar = i; }
                }
                if (bestEar < 0) return false;
                trisOut.Add((idx[(bestEar - 1 + m) % m], idx[bestEar], idx[(bestEar + 1) % m]));
                idx.RemoveAt(bestEar);
            }
            if (!(Cross2(p2[idx[0]], p2[idx[1]], p2[idx[2]]) > 0)) return false;
            trisOut.Add((idx[0], idx[1], idx[2]));
            return true;
        }

        static bool EmitCoreBisectorCellSpike(
            DMesh3 dst, int t, Index3i f, Vector3d[] workVerts, Vector3d fn,
            Dictionary<int, List<Vector3d>>[] capArr, double dWork)
        {
            if (!TryBuildCoreBisectorPolySpike(t, f, workVerts, capArr, out var polyPts, out var cA, out var cB, out var cC))
                return false;
            double origArea2 = (workVerts[f.b] - workVerts[f.a]).Cross(workVerts[f.c] - workVerts[f.a]).Length;
            if (!TryEarClipSpike(polyPts, fn, origArea2, out var earTris))
                return false;

            Vector3d va = workVerts[f.a], vb = workVerts[f.b], vc = workVerts[f.c];
            int ia = dst.AppendVertex(va), ib = dst.AppendVertex(vb), ic = dst.AppendVertex(vc);
            dst.AppendTriangle(ia, ic, ib);

            var pIds = new int[polyPts.Count];
            for (int i = 0; i < polyPts.Count; ++i) pIds[i] = dst.AppendVertex(polyPts[i]);
            for (int i = 0; i < earTris.Count; ++i) {
                var (e0, e1, e2) = earTris[i];
                dst.AppendTriangle(pIds[e0], pIds[e1], pIds[e2]);
            }

            void EmitQuad(Vector3d p0, Vector3d p1, Vector3d p2, Vector3d p3, int id0, int id1)
            {
                int i0 = dst.AppendVertex(p0), i1 = dst.AppendVertex(p1), i2 = dst.AppendVertex(p2), i3 = dst.AppendVertex(p3);
                if (id0 < id1) { dst.AppendTriangle(i0, i1, i2); dst.AppendTriangle(i0, i2, i3); }
                else           { dst.AppendTriangle(i0, i1, i3); dst.AppendTriangle(i1, i2, i3); }
            }
            EmitQuad(va, vb, cB[cB.Count - 1], cA[0], f.a, f.b);
            EmitQuad(vb, vc, cC[cC.Count - 1], cB[0], f.b, f.c);
            EmitQuad(vc, va, cA[cA.Count - 1], cC[0], f.c, f.a);

            void EmitCapWalls(Vector3d vBase, List<Vector3d> chain)
            {
                for (int s = 0; s < chain.Count - 1; ++s) {
                    if (ExactPosEqSpike(chain[s], chain[s + 1])) continue;
                    int iv = dst.AppendVertex(vBase), i0 = dst.AppendVertex(chain[s]), i1 = dst.AppendVertex(chain[s + 1]);
                    dst.AppendTriangle(iv, i0, i1);
                }
            }
            EmitCapWalls(va, cA);
            EmitCapWalls(vb, cB);
            EmitCapWalls(vc, cC);
            return true;
        }
    }
}
