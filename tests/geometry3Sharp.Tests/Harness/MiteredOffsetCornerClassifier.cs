using System;
using System.Collections.Generic;
using System.Globalization;
using System.Text;
using g3;
using gs;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// Disjoint geometric classification of emitted corner polyhedra in <see cref="MeshMiteredOffset"/>
    /// (MITERED_OFFSET_STRATEGY.md §8 cross-check spike). Computed purely from the input mesh and the
    /// read-only <see cref="MeshMiteredOffset.ArrangementProvenanceSnapshot"/> with zero library changes.
    /// </summary>
    public enum OffsetCornerClass : byte
    {
        /// <summary> Manifold interior, strictly convex (0 reflex edges), hasBackStop, cap-match OK, max_p dir_e.p &lt;= 0. </summary>
        Tier1 = 0,
        /// <summary> Manifold interior, strictly convex (0 reflex edges), hasBackStop, but cap-match blocked (bevel cut, clipped wedge, or asymmetric hip overshoot). </summary>
        Tier1Blocked = 1,
        /// <summary> Manifold interior, &gt;= 1 reflex edge, hasBackStop, max_p dir_{e_c}.p &lt;= 0 on all convex edges (rhs = 0 feasible on convex edges). </summary>
        MixedConvexLike = 2,
        /// <summary> Manifold interior, &gt;= 1 reflex edge, hasBackStop, max_p dir_{e_c}.p &gt; 0 on &gt;= 1 convex edge (true K &lt; 0 saddle requiring s_e &gt; 0). </summary>
        Saddle = 3,
        /// <summary> Open-sheet boundary umbrella (&gt;= 1 incident boundary rim edge). </summary>
        Rim = 4,
        /// <summary> Non-manifold multi-umbrella / non-manifold edge vertex, or !hasBackStop. </summary>
        Other = 5
    }

    public sealed class CornerClassificationReport
    {
        public const int ClassCount = 6;

        public static readonly string[] ClassNames = {
            "Tier1",
            "Tier1Blocked",
            "MixedConvexLike",
            "Saddle",
            "Rim",
            "Other"
        };

        /// <summary> True when replayed emitted corner count and per-corner triangle counts matched the provenance snapshot 1-to-1. </summary>
        public bool ExactSnapshotMatch;
        public int ReplayedCornerCount;
        public int SnapshotCornerCount;
        public int ReplayedCornerTriCount;
        public int SnapshotCornerTriCount;
        public int PerCornerTriCountMismatches;

        public readonly int[] CornerCountByClass = new int[ClassCount];
        public readonly long[] CornerTrisByClass = new long[ClassCount];

        /// <summary>
        /// Exact integer attribution of all CornerSlab-involved pieces (unsplit CornerSlab + every split pair
        /// involving CornerSlab) by corner class. Sums identically to <see cref="TotalCornerSlabPieces"/>.
        /// </summary>
        public readonly long[] CornerSlabPiecesByClass = new long[ClassCount];
        public long TotalCornerSlabPieces;

        /// <summary>
        /// Exact integer attribution of all Corner-involved pieces (unsplit CornerOuter/CornerSlab + every split pair
        /// involving CornerOuter or CornerSlab) by corner class. Sums identically to <see cref="TotalAllCornerPieces"/>.
        /// </summary>
        public readonly long[] AllCornerPiecesByClass = new long[ClassCount];
        public long TotalAllCornerPieces;

        // Mixed / Saddle structural diagnostics for the §8.3.4 design.
        public int MixedOrSaddleWith1ReflexEdge;
        public int MixedOrSaddleWith2ReflexEdges;
        public int MixedOrSaddleWith3PlusReflexEdges;
        public int MixedOrSaddleWithSingleReflexSector;
        public int MixedOrSaddleWithMultiReflexSectors;
        public int MixedOrSaddleWithPositiveReflexProj;
        public double MaxReflexApexProj;
        public int MixedConvexLikeAllConvCapsUnclipped;
        public int SaddleAllConvCapsUnclipped;

        // Breakdown of Tier1Blocked reasons.
        public int Tier1BlockedByBevelCut;
        public int Tier1BlockedByClippedWedge;
        public int Tier1BlockedByApexOvershoot;

        // Saddle s_e(u) + s_e(v) < lenNorm feasibility across convex edges where max(s_e(u), s_e(v)) > 0.
        public int SaddleConvexEdgesTotal;
        public int SaddleConvexEdgesFeasible;
        public int SaddleConvexEdgesStrictlyFeasible; // sum < 0.9 * lenNorm and max(sU, sV) <= 0.5 * lenNorm
        public double SaddleRatioMax;
        public double SaddleRatioP95;
        public double SaddleRatioMedian;
        public int SaddleCornersTotal;
        public int SaddleCornersAllConvexEdgesFeasible;

        public string FormatSummary(long totalArrangementPieces)
        {
            var sb = new StringBuilder();
            sb.AppendLine(string.Format(CultureInfo.InvariantCulture,
                "  cornerClasses (exactMatch={0} corners={1}/{2} tris={3}/{4} mismatches={5}):",
                ExactSnapshotMatch, ReplayedCornerCount, SnapshotCornerCount,
                ReplayedCornerTriCount, SnapshotCornerTriCount, PerCornerTriCountMismatches));
            for (int c = 0; c < ClassCount; ++c) {
                if (CornerCountByClass[c] == 0 && CornerSlabPiecesByClass[c] == 0 && AllCornerPiecesByClass[c] == 0)
                    continue;
                double cPct = SnapshotCornerCount > 0 ? 100.0 * CornerCountByClass[c] / SnapshotCornerCount : 0.0;
                double slabPct = totalArrangementPieces > 0 ? 100.0 * CornerSlabPiecesByClass[c] / totalArrangementPieces : 0.0;
                double allPct = totalArrangementPieces > 0 ? 100.0 * AllCornerPiecesByClass[c] / totalArrangementPieces : 0.0;
                sb.AppendLine(string.Format(CultureInfo.InvariantCulture,
                    "    {0,-16} corners={1,5} ({2,5:F1}%)  slabPcs={3,8} ({4,5:F1}% tot)  allCornerPcs={5,8} ({6,5:F1}% tot)",
                    ClassNames[c], CornerCountByClass[c], cPct,
                    CornerSlabPiecesByClass[c], slabPct,
                    AllCornerPiecesByClass[c], allPct));
            }
            if (CornerCountByClass[(int)OffsetCornerClass.Tier1Blocked] > 0) {
                sb.AppendLine(string.Format(CultureInfo.InvariantCulture,
                    "  tier1BlockedReasons: bevelCut={0} clippedWedge={1} apexOvershoot={2}",
                    Tier1BlockedByBevelCut, Tier1BlockedByClippedWedge, Tier1BlockedByApexOvershoot));
            }
            int mixedTot = CornerCountByClass[(int)OffsetCornerClass.MixedConvexLike] + CornerCountByClass[(int)OffsetCornerClass.Saddle];
            if (mixedTot > 0) {
                sb.AppendLine(string.Format(CultureInfo.InvariantCulture,
                    "  mixedStructure: total={0} reflEdges(1:{1} 2:{2} 3+:{3}) reflSectors(1:{4} 2+:{5}) posReflProj={6} (max={7:F4}) convCapMatchOk(mixed={8}/{9} saddle={10}/{11})",
                    mixedTot, MixedOrSaddleWith1ReflexEdge, MixedOrSaddleWith2ReflexEdges, MixedOrSaddleWith3PlusReflexEdges,
                    MixedOrSaddleWithSingleReflexSector, MixedOrSaddleWithMultiReflexSectors,
                    MixedOrSaddleWithPositiveReflexProj, MaxReflexApexProj,
                    MixedConvexLikeAllConvCapsUnclipped, CornerCountByClass[(int)OffsetCornerClass.MixedConvexLike],
                    SaddleAllConvCapsUnclipped, CornerCountByClass[(int)OffsetCornerClass.Saddle]));
            }
            if (SaddleConvexEdgesTotal > 0 || SaddleCornersTotal > 0) {
                double ePct = SaddleConvexEdgesTotal > 0 ? 100.0 * SaddleConvexEdgesFeasible / SaddleConvexEdgesTotal : 0.0;
                double cPct = SaddleCornersTotal > 0 ? 100.0 * SaddleCornersAllConvexEdgesFeasible / SaddleCornersTotal : 0.0;
                sb.AppendLine(string.Format(CultureInfo.InvariantCulture,
                    "  saddleTrim (s_e(u)+s_e(v)<lenNorm): edges={0}/{1} ({2:F1}%, strict<0.9={3}) ratio(med={4:F3} p95={5:F3} max={6:F3}) cornersAllFeas={7}/{8} ({9:F1}%)",
                    SaddleConvexEdgesFeasible, SaddleConvexEdgesTotal, ePct, SaddleConvexEdgesStrictlyFeasible,
                    SaddleRatioMedian, SaddleRatioP95, SaddleRatioMax,
                    SaddleCornersAllConvexEdgesFeasible, SaddleCornersTotal, cPct));
            }
            return sb.ToString();
        }
    }

    /// <summary>
    /// Read-only replay of <see cref="MeshMiteredOffset"/>'s work-frame vertex umbrellas and corner emission
    /// to classify every emitted corner polyhedron and attribute arrangement pieces per corner class without
    /// modifying any code in <c>mesh_ops/</c>.
    /// </summary>
    internal static class MiteredOffsetCornerClassifier
    {
        struct HalfEdgeInc
        {
            public int tri, u, v, opp;
        }

        struct SimConvexEdge
        {
            public int triA, triB;
            public int endU, endV;
            public (Vector3d n, double rhs)? bevel;
            public bool wasClipped;
            public List<Vector3d> profileNorm; // normalized (delta / d) cross-section profile [0, n1, ..., n2]
        }

        struct EmittedCornerInfo
        {
            public int Vertex;
            public int UmbrellaIdx;
            public double Side;
            public int SimTriCount;
            public OffsetCornerClass Class;
            public Vector3d VPos;
            public List<(long edgeKey, int otherVert, double sE, double lenNorm)> ConvexEdgeSe;
        }

        static double MaxAbs(Vector3d v) => Math.Max(Math.Abs(v.x), Math.Max(Math.Abs(v.y), Math.Abs(v.z)));
        static Vector3d CanonPos(Vector3d p) => new Vector3d(p.x + 0.0, p.y + 0.0, p.z + 0.0);
        static Vector3d ScaleVec(Vector3d v, int exp) => new Vector3d(
            ExactPoint3.ScaleB(v.x, exp),
            ExactPoint3.ScaleB(v.y, exp),
            ExactPoint3.ScaleB(v.z, exp));

        static int Pow2Exp(double v)
        {
            long bits = BitConverter.DoubleToInt64Bits(v);
            int biased = (int)((bits >> 52) & 0x7FFL);
            if (biased != 0)
                return biased - 1023;
            long sbits = BitConverter.DoubleToInt64Bits(v * 18014398509481984.0);
            return (int)((sbits >> 52) & 0x7FFL) - 1023 - 54;
        }

        static long EdgeKey(int a, int b) => a < b ? ((long)a << 32) | (uint)b : ((long)b << 32) | (uint)a;
        static long VtKey(int v, int tri) => ((long)v << 32) | (uint)tri;

        static bool SafeNormalize(Vector3d v, out Vector3d unit, out double len)
        {
            double m = MaxAbs(v);
            if (!(m > 0) || !MathUtil.IsFinite(m)) {
                unit = Vector3d.Zero;
                len = 0.0;
                return false;
            }
            int e = Pow2Exp(m);
            Vector3d s = ScaleVec(v, -e);
            double sl = s.Length;
            if (!(sl > 0) || !MathUtil.IsFinite(sl)) {
                unit = Vector3d.Zero;
                len = 0.0;
                return false;
            }
            unit = s / sl;
            len = ExactPoint3.ScaleB(sl, e);
            return MathUtil.IsFinite(len) && len > 0;
        }

        public static CornerClassificationReport Analyze(
            DMesh3 inputMesh,
            MeshMiteredOffset.OffsetModes mode,
            double distance,
            double miterLimit,
            MeshMiteredOffset.ArrangementProvenanceSnapshot snap,
            MiteredOffsetProvenance.ProvenanceReport provReport)
        {
            if (inputMesh == null || snap?.Boolean?.Arrangement == null || provReport == null || !provReport.Captured)
                return null;
            if (snap.CornerPolyCount <= 0)
                return null;

            // 1. Replay work-frame vertex welding & normalization identically to MeshMiteredOffset.compute_once.
            AxisAlignedBox3d box = AxisAlignedBox3d.Empty;
            var posToIdx = new Dictionary<Vector3d, int>();
            var vertsOrig = new List<Vector3d>();
            var tris = new List<Index3i>(inputMesh.TriangleCount);
            foreach (int tid in inputMesh.TriangleIndices()) {
                Index3i t = inputMesh.GetTriangle(tid);
                Vector3d a = inputMesh.GetVertex(t.a), b = inputMesh.GetVertex(t.b), c = inputMesh.GetVertex(t.c);
                if (!a.IsFinite || !b.IsFinite || !c.IsFinite) return null;
                if (a == b || b == c || c == a) continue;
                int ia = MapVertPos(a, posToIdx, vertsOrig, ref box);
                int ib = MapVertPos(b, posToIdx, vertsOrig, ref box);
                int ic = MapVertPos(c, posToIdx, vertsOrig, ref box);
                tris.Add(new Index3i(ia, ib, ic));
            }
            if (tris.Count == 0) return null;

            double extent = Math.Max(box.Width, Math.Max(box.Height, box.Depth));
            if (!MathUtil.IsFinite(extent) || !(extent > 0)) return null;
            int scaleExp = Pow2Exp(extent);
            Vector3d origin = new Vector3d(
                MeshMiteredOffset.ExactOriginAxis(vertsOrig, 0, box.Min.x, box.Max.x),
                MeshMiteredOffset.ExactOriginAxis(vertsOrig, 1, box.Min.y, box.Max.y),
                MeshMiteredOffset.ExactOriginAxis(vertsOrig, 2, box.Min.z, box.Max.z));
            double dWork = ExactPoint3.ScaleB(distance, -scaleExp);

            int nv = vertsOrig.Count;
            int nt = tris.Count;
            var workVerts = new Vector3d[nv];
            for (int i = 0; i < nv; ++i)
                workVerts[i] = ScaleVec(vertsOrig[i] - origin, -scaleExp);

            bool doPos = mode == MeshMiteredOffset.OffsetModes.Outward || mode == MeshMiteredOffset.OffsetModes.DoubleSided;
            bool doNeg = mode == MeshMiteredOffset.OffsetModes.Inward || mode == MeshMiteredOffset.OffsetModes.DoubleSided;

            // 2. Validate faces & compute normals.
            var faceValid = new bool[nt];
            var faceNormal = new Vector3d[nt];
            for (int t = 0; t < nt; ++t) {
                Index3i f = tris[t];
                Vector3d a = workVerts[f.a], b = workVerts[f.b], c = workVerts[f.c];
                Vector3d e1 = b - a, e2 = c - a, e3 = c - b;
                double maxEdgeComp = Math.Max(MaxAbs(e1), Math.Max(MaxAbs(e2), MaxAbs(e3)));
                if (!(maxEdgeComp > 0)) continue;
                int eExp = Pow2Exp(maxEdgeComp);
                Vector3d se1 = ScaleVec(e1, -eExp), se2 = ScaleVec(e2, -eExp), se3 = ScaleVec(e3, -eExp);
                double maxEdgeSq = Math.Max(se1.LengthSquared, Math.Max(se2.LengthSquared, se3.LengthSquared));
                Vector3d n = se1.Cross(se2);
                double len = n.Length;
                if (!MathUtil.IsFinite(len) || !(len > 1e-12 * maxEdgeSq)) continue;
                Vector3d unitN = n / len;
                Vector3d off = dWork * unitN;
                if (doPos && ExactPredicates.Orient3d(a, b, c, a + off) <= 0) continue;
                if (doNeg && ExactPredicates.Orient3d(a - off, b - off, c - off, a) <= 0) continue;
                faceNormal[t] = unitN;
                faceValid[t] = true;
            }

            if (mode == MeshMiteredOffset.OffsetModes.DoubleSided)
                OrientManifoldComponents(tris, faceValid, faceNormal);

            var edgeInc = new Dictionary<long, List<HalfEdgeInc>>(PairKeys.Comparer);
            var vertTris = new List<int>[nv];
            for (int i = 0; i < nv; ++i) vertTris[i] = new List<int>();
            for (int t = 0; t < nt; ++t) {
                if (!faceValid[t]) continue;
                Index3i f = tris[t];
                vertTris[f.a].Add(t);
                vertTris[f.b].Add(t);
                vertTris[f.c].Add(t);
                AddEdgeInc(edgeInc, f.a, f.b, f.c, t);
                AddEdgeInc(edgeInc, f.b, f.c, f.a, t);
                AddEdgeInc(edgeInc, f.c, f.a, f.b, t);
            }
            var edgeKeys = new List<long>(edgeInc.Keys);
            edgeKeys.Sort();

            var patchId = CanonicalizeCoplanarNormals(nt, workVerts, tris, faceValid, faceNormal, edgeKeys, edgeInc);

            // 3. Umbrellas & boundary edges.
            var vertTriAdj = new Dictionary<long, List<int>>(PairKeys.Comparer);
            var vertBoundaryEdges = mode == MeshMiteredOffset.OffsetModes.DoubleSided
                ? new List<(int tri, int otherVert, int oppVert)>[nv]
                : null;
            var hasNonManifoldEdge = new bool[nv];

            foreach (long key in edgeKeys) {
                var inc = edgeInc[key];
                if (inc.Count == 1 && vertBoundaryEdges != null) {
                    var e = inc[0];
                    AddBoundaryEdge(vertBoundaryEdges, e.u, e.tri, e.v, e.opp);
                    AddBoundaryEdge(vertBoundaryEdges, e.v, e.tri, e.u, e.opp);
                } else if (inc.Count == 2) {
                    var e0 = inc[0];
                    var e1 = inc[1];
                    if (e0.u == e1.v && e0.v == e1.u) {
                        LinkUmbrellaTris(vertTriAdj, e0.u, e0.tri, e1.tri);
                        LinkUmbrellaTris(vertTriAdj, e0.v, e0.tri, e1.tri);
                    } else {
                        hasNonManifoldEdge[e0.u] = true;
                        hasNonManifoldEdge[e0.v] = true;
                    }
                } else if (inc.Count > 2) {
                    hasNonManifoldEdge[inc[0].u] = true;
                    hasNonManifoldEdge[inc[0].v] = true;
                }
            }

            var vertUmbrellas = new List<List<int>>[nv];
            var vertTriToUmb = new Dictionary<long, int>(PairKeys.Comparer);
            for (int v = 0; v < nv; ++v) {
                if (vertTris[v].Count == 0) continue;
                var umbs = PartitionVertexUmbrellas(v, vertTris[v], vertTriAdj);
                vertUmbrellas[v] = umbs;
                for (int ui = 0; ui < umbs.Count; ++ui) {
                    var umb = umbs[ui];
                    for (int j = 0; j < umb.Count; ++j)
                        vertTriToUmb[VtKey(v, umb[j])] = ui;
                }
            }

            // 4. Classify manifold edges (convex / reflex on +1 and -1) and replay emit_edge_wedge.
            var vertPosConvex = doPos ? new List<SimConvexEdge>[nv] : null;
            var vertNegConvex = doNeg ? new List<SimConvexEdge>[nv] : null;
            // For each vertex and side, store non-coplanar manifold reflex edges: (edgeKey, otherVert, triA, triB).
            var vertPosReflex = doPos ? new List<(long key, int other, int triA, int triB)>[nv] : null;
            var vertNegReflex = doNeg ? new List<(long key, int other, int triA, int triB)>[nv] : null;

            bool dummyNonPos = false;
            var scratch = new DMesh3();
            foreach (long key in edgeKeys) {
                var inc = edgeInc[key];
                if (inc.Count != 2) continue;
                var e0 = inc[0];
                var e1 = inc[1];
                if (!(e0.u == e1.v && e0.v == e1.u)) continue;
                if (patchId[e0.tri] == patchId[e1.tri]) continue;

                Vector3d pa = workVerts[e0.u], pb = workVerts[e0.v], pc0 = workVerts[e0.opp], pc1 = workVerts[e1.opp];
                int orient = ExactPredicates.Orient3d(pa, pb, pc0, pc1);

                if (orient == 0) {
                    if (faceNormal[e0.tri].Dot(faceNormal[e1.tri]) < -0.5) {
                        if (doPos) {
                            scratch = new DMesh3();
                            if (MeshMiteredOffset.emit_edge_wedge(scratch, pa, pb, e0.u, e0.v, pc0, faceNormal[e0.tri], faceNormal[e1.tri],
                                dWork, miterLimit, isNegSide: false, e0.tri, e1.tri, vertUmbrellas, vertTriToUmb, faceNormal, out var bev, ref dummyNonPos)) {
                                AnalyzeEdgeWedgeProfile(pa, pb, e0.u, e0.v, pc0, faceNormal[e0.tri], faceNormal[e1.tri],
                                    dWork, miterLimit, false, e0.tri, e1.tri, vertUmbrellas, vertTriToUmb, faceNormal, out var profNorm, out bool clipped);
                                RecordSimConvexEdge(vertPosConvex, e0.u, e0.v, e0.tri, e1.tri, bev, clipped, profNorm);
                            }
                        } else if (doNeg) {
                            scratch = new DMesh3();
                            if (MeshMiteredOffset.emit_edge_wedge(scratch, pb, pa, e0.v, e0.u, pc0, -faceNormal[e0.tri], -faceNormal[e1.tri],
                                dWork, miterLimit, isNegSide: true, e0.tri, e1.tri, vertUmbrellas, vertTriToUmb, faceNormal, out var bev, ref dummyNonPos)) {
                                AnalyzeEdgeWedgeProfile(pb, pa, e0.v, e0.u, pc0, -faceNormal[e0.tri], -faceNormal[e1.tri],
                                    dWork, miterLimit, true, e0.tri, e1.tri, vertUmbrellas, vertTriToUmb, faceNormal, out var profNorm, out bool clipped);
                                RecordSimConvexEdge(vertNegConvex, e0.u, e0.v, e0.tri, e1.tri, bev, clipped, profNorm);
                            }
                        }
                    }
                    continue;
                }

                if (orient < 0) {
                    if (doPos) {
                        scratch = new DMesh3();
                        if (MeshMiteredOffset.emit_edge_wedge(scratch, pa, pb, e0.u, e0.v, pc0, faceNormal[e0.tri], faceNormal[e1.tri],
                            dWork, miterLimit, isNegSide: false, e0.tri, e1.tri, vertUmbrellas, vertTriToUmb, faceNormal, out var bev, ref dummyNonPos)) {
                            AnalyzeEdgeWedgeProfile(pa, pb, e0.u, e0.v, pc0, faceNormal[e0.tri], faceNormal[e1.tri],
                                dWork, miterLimit, false, e0.tri, e1.tri, vertUmbrellas, vertTriToUmb, faceNormal, out var profNorm, out bool clipped);
                            RecordSimConvexEdge(vertPosConvex, e0.u, e0.v, e0.tri, e1.tri, bev, clipped, profNorm);
                        }
                    }
                    if (doNeg) {
                        RecordReflexEdge(vertNegReflex, key, e0.u, e0.v, e0.tri, e1.tri);
                    }
                } else {
                    if (doPos) {
                        RecordReflexEdge(vertPosReflex, key, e0.u, e0.v, e0.tri, e1.tri);
                    }
                    if (doNeg) {
                        scratch = new DMesh3();
                        if (MeshMiteredOffset.emit_edge_wedge(scratch, pb, pa, e0.v, e0.u, pc0, -faceNormal[e0.tri], -faceNormal[e1.tri],
                            dWork, miterLimit, isNegSide: true, e0.tri, e1.tri, vertUmbrellas, vertTriToUmb, faceNormal, out var bev, ref dummyNonPos)) {
                            AnalyzeEdgeWedgeProfile(pb, pa, e0.v, e0.u, pc0, -faceNormal[e0.tri], -faceNormal[e1.tri],
                                dWork, miterLimit, true, e0.tri, e1.tri, vertUmbrellas, vertTriToUmb, faceNormal, out var profNorm, out bool clipped);
                            RecordSimConvexEdge(vertNegConvex, e0.u, e0.v, e0.tri, e1.tri, bev, clipped, profNorm);
                        }
                    }
                }
            }

            // 5. Replay Loop 3 in exact MeshMiteredOffset order and classify every emitted corner.
            var report = new CornerClassificationReport {
                SnapshotCornerCount = snap.CornerPolyCount,
                SnapshotCornerTriCount = (int)provReport.CornerTotalTris
            };
            var emitted = new List<EmittedCornerInfo>(snap.CornerPolyCount);

            for (int v = 0; v < nv; ++v) {
                var umbrellas = vertUmbrellas[v];
                if (umbrellas == null) continue;
                var bndAtV = vertBoundaryEdges != null ? vertBoundaryEdges[v] : null;
                for (int u = 0; u < umbrellas.Count; ++u) {
                    var umb = umbrellas[u];
                    if (umb.Count < 3) continue;
                    var umbSet = new HashSet<int>(umb);

                    if (doPos && CollectUmbrellaConvexEdges(vertPosConvex[v], umbSet, out var posExtra, out var posConvList) >= 2) {
                        if (SimulateAndClassifyCorner(v, u, umb, umbSet, workVerts, tris, faceNormal, +1.0,
                            posExtra, posConvList, vertPosReflex?[v], bndAtV, umbrellas.Count > 1 || hasNonManifoldEdge[v],
                            dWork, miterLimit, report, out var info)) {
                            emitted.Add(info);
                        }
                    }
                    if (doNeg && CollectUmbrellaConvexEdges(vertNegConvex[v], umbSet, out var negExtra, out var negConvList) >= 2) {
                        if (SimulateAndClassifyCorner(v, u, umb, umbSet, workVerts, tris, faceNormal, -1.0,
                            negExtra, negConvList, vertNegReflex?[v], bndAtV, umbrellas.Count > 1 || hasNonManifoldEdge[v],
                            dWork, miterLimit, report, out var info)) {
                            emitted.Add(info);
                        }
                    }
                }
            }

            report.ReplayedCornerCount = emitted.Count;
            int replayedTris = 0;
            for (int i = 0; i < emitted.Count; ++i) {
                replayedTris += emitted[i].SimTriCount;
                int cls = (int)emitted[i].Class;
                report.CornerCountByClass[cls]++;
                report.CornerTrisByClass[cls] += emitted[i].SimTriCount;
            }
            report.ReplayedCornerTriCount = replayedTris;

            if (snap.CornerTriCounts != null && emitted.Count == snap.CornerTriCounts.Count) {
                for (int i = 0; i < emitted.Count; ++i) {
                    if (emitted[i].SimTriCount != snap.CornerTriCounts[i])
                        report.PerCornerTriCountMismatches++;
                }
            }

            // 6. Measure s_e(u) + s_e(v) < lenNorm across all saddle-adjacent convex edges.
            ComputeSaddleTrimStats(emitted, report);

            // 7. Map arrangement corner triangles 1-to-1 to emitted corners and attribute pieces per class.
            AttributePiecesByCornerClass(snap, provReport, emitted, report);

            return report;
        }

        static bool SimulateAndClassifyCorner(
            int v, int uIdx, List<int> umbrella, HashSet<int> umbSet,
            Vector3d[] workVerts, List<Index3i> tris, Vector3d[] faceNormals, double side,
            List<(Vector3d n, double rhs)> extraPlanes,
            List<SimConvexEdge> convEdgesInUmb,
            List<(long key, int other, int triA, int triB)> reflEdgesAtV,
            List<(int tri, int otherVert, int oppVert)> bndAtV,
            bool isNonManifold,
            double d, double miterLimit,
            CornerClassificationReport report,
            out EmittedCornerInfo info)
        {
            info = default;
            Vector3d vPos = workVerts[v];
            var normals = new List<Vector3d>(umbrella.Count);
            var planes = new List<(Vector3d n, double rhs)>(umbrella.Count * 2 + 4);
            Vector3d normalSum = Vector3d.Zero;

            for (int i = 0; i < umbrella.Count; ++i) {
                Vector3d n = side * faceNormals[umbrella[i]];
                bool dup = false;
                for (int j = 0; j < normals.Count; ++j) {
                    if (normals[j].Dot(n) > MeshMiteredOffset.CoplanarDotThreshold) { dup = true; break; }
                }
                if (!dup) {
                    normals.Add(n);
                    planes.Add((n, 1.0));
                    normalSum += n;
                }
            }
            if (normals.Count < 3)
                return false;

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
                for (int i = 0; i < normals.Count; ++i) {
                    if (!dualCone.Clip(-normals[i], 0.0, 1e-12)) { feasible = false; break; }
                }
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

            bool isRim = false;
            List<Vector3d> rimPlanes = null;
            if (bndAtV != null) {
                for (int i = 0; i < bndAtV.Count; ++i) {
                    var be = bndAtV[i];
                    if (!umbSet.Contains(be.tri)) continue;
                    isRim = true;
                    if (!SafeNormalize(workVerts[be.otherVert] - vPos, out Vector3d edgeUnit, out _)) continue;
                    Vector3d nFace = side * faceNormals[be.tri];
                    if (!SafeNormalize(nFace.Cross(edgeUnit), out Vector3d rimOut, out _)) continue;
                    if (rimOut.Dot(workVerts[be.oppVert] - vPos) > 0) rimOut = -rimOut;
                    if (RimCutsUmbrella(rimOut, v, vPos, umbrella, workVerts, tris)) continue;
                    if (rimPlanes == null) rimPlanes = new List<Vector3d>(2);
                    bool dup = false;
                    for (int j = 0; j < rimPlanes.Count; ++j)
                        if (rimPlanes[j].Dot(rimOut) > MeshMiteredOffset.CoplanarDotThreshold) { dup = true; break; }
                    if (!dup) rimPlanes.Add(rimOut);
                }
            }

            double B = 16.0;
            while (B < 4.0 * miterLimit) B *= 2.0;
            double clipEps = Math.Max(1e-11, 1e-13 * B);
            double boundLimit = 0.5 * B;

            var poly = MeshMiteredOffset.ConvexPolyhedron.CreateBox(B);
            for (int i = 0; i < planes.Count; ++i)
                if (!poly.Clip(planes[i].n, planes[i].rhs, clipEps)) return false;

            if (hasBackStop) {
                double backStopRhs = 0.01;
                for (int i = 0; i < edgePlanes.Count; ++i)
                    backStopRhs = Math.Min(backStopRhs, 0.25 * edgePlanes[i].maxLenNorm);
                if (!poly.Clip(-nAvg, backStopRhs, clipEps)) return false;
            }
            if (rimPlanes != null) {
                for (int i = 0; i < rimPlanes.Count; ++i)
                    if (!poly.Clip(rimPlanes[i], 0.0, clipEps)) return false;
            }

            bool appliedBevelCap = false;
            List<Vector3d> trueOuterApices = new List<Vector3d>(8);
            if (hasBackStop) {
                var preUsed = poly.CollectUsedVertexIndices();
                bool exceedsAlongAxis = false;
                for (int i = 0; i < preUsed.Count; ++i) {
                    if (nAvg.Dot(poly.Verts[preUsed[i]]) > miterLimit * (1.0 + 1e-5)) {
                        exceedsAlongAxis = true;
                        break;
                    }
                }
                if (exceedsAlongAxis) {
                    if (!poly.Clip(nAvg, miterLimit, clipEps)) return false;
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
                            if (!poly.Clip(clipDirs[i], miterLimit, clipEps)) return false;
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
                    trueOuterApices.Add(p);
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
                if (!poly.Clip(edgePlanes[i].dir, edgePlanes[i].rhs, clipEps)) return false;

            var used = poly.CollectUsedVertexIndices();
            if (used.Count < 4) return false;
            for (int i = 0; i < used.Count; ++i) {
                Vector3d p = poly.Verts[used[i]];
                if (Math.Abs(p.x) >= boundLimit || Math.Abs(p.y) >= boundLimit || Math.Abs(p.z) >= boundLimit)
                    return false;
            }

            if (!appliedBevelCap) {
                double clampThresh = miterLimit * (1.0 + 1e-5);
                var clipDirs = new List<Vector3d>(4);
                for (int i = 0; i < used.Count; ++i) {
                    double plen = poly.Verts[used[i]].Length;
                    if (plen > clampThresh) AddUniqueDir(clipDirs, poly.Verts[used[i]] / plen);
                }
                for (int i = 0; i < clipDirs.Count; ++i) {
                    if (!poly.Clip(clipDirs[i], miterLimit, clipEps)) return false;
                    AddUniquePlaneNorm(planes, clipDirs[i], miterLimit);
                }
            }

            var dst = new DMesh3();
            bool nonPos = false;
            if (!poly.EmitScaled(dst, vPos, d, ref nonPos))
                return false;

            // Collect reflex edges belonging to this umbrella.
            var reflInUmb = new List<(long key, int other, int triA, int triB)>();
            if (reflEdgesAtV != null) {
                for (int i = 0; i < reflEdgesAtV.Count; ++i) {
                    var re = reflEdgesAtV[i];
                    if (umbSet.Contains(re.triA) && umbSet.Contains(re.triB))
                        reflInUmb.Add(re);
                }
            }

            // Evaluate per-convex-edge s_e and cap-match checks.
            bool anyClippedWedge = false;
            bool anyBevelCut = false;
            double maxConvApexProj = 0.0;
            var convEdgeSe = new List<(long edgeKey, int otherVert, double sE, double lenNorm)>(convEdgesInUmb.Count);

            for (int i = 0; i < convEdgesInUmb.Count; ++i) {
                var ce = convEdgesInUmb[i];
                if (ce.wasClipped) anyClippedWedge = true;
                int other = ce.endU == v ? ce.endV : ce.endU;
                if (SafeNormalize(workVerts[other] - vPos, out Vector3d dir, out double len)) {
                    double sE = 0.0;
                    for (int a = 0; a < trueOuterApices.Count; ++a) {
                        double proj = dir.Dot(trueOuterApices[a]);
                        if (proj > sE) sE = proj;
                    }
                    if (sE > maxConvApexProj) maxConvApexProj = sE;
                    convEdgeSe.Add((EdgeKey(v, other), other, sE, len / d));
                }
                if (ce.profileNorm != null) {
                    for (int p = 1; p < ce.profileNorm.Count; ++p) {
                        Vector3d q = ce.profileNorm[p];
                        for (int pl = 0; pl < planes.Count; ++pl) {
                            if (planes[pl].n.Dot(q) > planes[pl].rhs + 1e-6) {
                                anyBevelCut = true;
                                break;
                            }
                        }
                        if (anyBevelCut) break;
                    }
                }
            }

            OffsetCornerClass cls;
            if (isNonManifold || !hasBackStop) {
                cls = OffsetCornerClass.Other;
            } else if (isRim) {
                cls = OffsetCornerClass.Rim;
            } else if (reflInUmb.Count == 0) {
                if (!anyClippedWedge && !anyBevelCut && maxConvApexProj <= 1e-6) {
                    cls = OffsetCornerClass.Tier1;
                } else {
                    cls = OffsetCornerClass.Tier1Blocked;
                    if (anyBevelCut) report.Tier1BlockedByBevelCut++;
                    if (anyClippedWedge) report.Tier1BlockedByClippedWedge++;
                    if (maxConvApexProj > 1e-6) report.Tier1BlockedByApexOvershoot++;
                }
            } else {
                cls = maxConvApexProj <= 1e-6 ? OffsetCornerClass.MixedConvexLike : OffsetCornerClass.Saddle;
                if (!anyClippedWedge && !anyBevelCut) {
                    if (cls == OffsetCornerClass.MixedConvexLike) report.MixedConvexLikeAllConvCapsUnclipped++;
                    else report.SaddleAllConvCapsUnclipped++;
                }
                if (reflInUmb.Count == 1) report.MixedOrSaddleWith1ReflexEdge++;
                else if (reflInUmb.Count == 2) report.MixedOrSaddleWith2ReflexEdges++;
                else report.MixedOrSaddleWith3PlusReflexEdges++;

                int sectors = CountReflexSectors(v, umbrella, tris, reflInUmb);
                if (sectors <= 1) report.MixedOrSaddleWithSingleReflexSector++;
                else report.MixedOrSaddleWithMultiReflexSectors++;

                double maxReflProj = 0.0;
                for (int r = 0; r < reflInUmb.Count; ++r) {
                    if (SafeNormalize(workVerts[reflInUmb[r].other] - vPos, out Vector3d rDir, out _)) {
                        for (int a = 0; a < trueOuterApices.Count; ++a) {
                            double proj = rDir.Dot(trueOuterApices[a]);
                            if (proj > maxReflProj) maxReflProj = proj;
                        }
                    }
                }
                if (maxReflProj > 1e-6) report.MixedOrSaddleWithPositiveReflexProj++;
                if (maxReflProj > report.MaxReflexApexProj) report.MaxReflexApexProj = maxReflProj;
            }

            info = new EmittedCornerInfo {
                Vertex = v,
                UmbrellaIdx = uIdx,
                Side = side,
                SimTriCount = dst.TriangleCount,
                Class = cls,
                VPos = vPos,
                ConvexEdgeSe = convEdgeSe
            };
            return true;
        }

        static int CountReflexSectors(int v, List<int> umbrella, List<Index3i> tris, List<(long key, int other, int triA, int triB)> reflInUmb)
        {
            if (reflInUmb.Count <= 1) return reflInUmb.Count;
            // Two reflex edges belong to the same contiguous reflex sector iff they share a triangle in the umbrella.
            int m = reflInUmb.Count;
            var visited = new bool[m];
            var queue = new Queue<int>();
            int sectors = 0;
            for (int i = 0; i < m; ++i) {
                if (visited[i]) continue;
                sectors++;
                visited[i] = true;
                queue.Enqueue(i);
                while (queue.Count > 0) {
                    int cur = queue.Dequeue();
                    int a = reflInUmb[cur].triA, b = reflInUmb[cur].triB;
                    for (int j = 0; j < m; ++j) {
                        if (visited[j]) continue;
                        int ja = reflInUmb[j].triA, jb = reflInUmb[j].triB;
                        if (ja == a || ja == b || jb == a || jb == b) {
                            visited[j] = true;
                            queue.Enqueue(j);
                        }
                    }
                }
            }
            return sectors;
        }

        static void ComputeSaddleTrimStats(List<EmittedCornerInfo> emitted, CornerClassificationReport report)
        {
            // Map (side > 0 ? 1 : 0, edgeKey) -> (sU at lo vertex, sV at hi vertex, lenNorm).
            var edgeMap = new Dictionary<(int sideTag, long edgeKey), (double sLo, double sHi, double lenNorm)>();
            for (int i = 0; i < emitted.Count; ++i) {
                var c = emitted[i];
                if (c.ConvexEdgeSe == null) continue;
                int sideTag = c.Side > 0 ? 1 : 0;
                for (int j = 0; j < c.ConvexEdgeSe.Count; ++j) {
                    var e = c.ConvexEdgeSe[j];
                    var k = (sideTag, e.edgeKey);
                    edgeMap.TryGetValue(k, out var cur);
                    cur.lenNorm = e.lenNorm;
                    if (c.Vertex < e.otherVert) cur.sLo = Math.Max(cur.sLo, e.sE);
                    else cur.sHi = Math.Max(cur.sHi, e.sE);
                    edgeMap[k] = cur;
                }
            }

            var edgeKeys = new List<(int sideTag, long edgeKey)>(edgeMap.Keys);
            edgeKeys.Sort((a, b) => {
                int c = a.sideTag.CompareTo(b.sideTag);
                return c != 0 ? c : a.edgeKey.CompareTo(b.edgeKey);
            });
            var ratios = new List<double>();
            for (int ki = 0; ki < edgeKeys.Count; ++ki) {
                var val = edgeMap[edgeKeys[ki]];
                if (val.sLo <= 1e-6 && val.sHi <= 1e-6) continue;
                report.SaddleConvexEdgesTotal++;
                double sum = val.sLo + val.sHi;
                double ratio = val.lenNorm > 0 ? sum / val.lenNorm : double.PositiveInfinity;
                ratios.Add(ratio);
                if (sum < val.lenNorm) report.SaddleConvexEdgesFeasible++;
                if (sum < 0.9 * val.lenNorm && Math.Max(val.sLo, val.sHi) <= 0.5 * val.lenNorm)
                    report.SaddleConvexEdgesStrictlyFeasible++;
                if (ratio > report.SaddleRatioMax) report.SaddleRatioMax = ratio;
            }
            if (ratios.Count > 0) {
                ratios.Sort();
                report.SaddleRatioMedian = ratios[ratios.Count / 2];
                int p95Idx = Math.Min(ratios.Count - 1, (int)(0.95 * (ratios.Count - 1)));
                report.SaddleRatioP95 = ratios[p95Idx];
            }

            for (int i = 0; i < emitted.Count; ++i) {
                var c = emitted[i];
                if (c.Class != OffsetCornerClass.Saddle) continue;
                report.SaddleCornersTotal++;
                int sideTag = c.Side > 0 ? 1 : 0;
                bool allFeas = true;
                if (c.ConvexEdgeSe != null) {
                    for (int j = 0; j < c.ConvexEdgeSe.Count; ++j) {
                        var e = c.ConvexEdgeSe[j];
                        if (e.sE <= 1e-6) continue;
                        if (edgeMap.TryGetValue((sideTag, e.edgeKey), out var val)) {
                            if (!(val.sLo + val.sHi < val.lenNorm)) {
                                allFeas = false;
                                break;
                            }
                        }
                    }
                }
                if (allFeas) report.SaddleCornersAllConvexEdgesFeasible++;
            }
        }

        static void AttributePiecesByCornerClass(
            MeshMiteredOffset.ArrangementProvenanceSnapshot snap,
            MiteredOffsetProvenance.ProvenanceReport provReport,
            List<EmittedCornerInfo> emitted,
            CornerClassificationReport report)
        {
            ExactMeshArrangement arr = snap.Boolean.Arrangement;
            int nTris = arr.Triangles.Count;
            const byte kOuter = (byte)MeshMiteredOffset.OffsetPrimitiveKind.CornerOuter;
            const byte kSlab = (byte)MeshMiteredOffset.OffsetPrimitiveKind.CornerOverlapSlab;

            var triKinds = new byte[nTris];
            var cornerArrTris = new List<(int mesh, int tid, int arrIdx)>();
            for (int ti = 0; ti < nTris; ++ti) {
                var t = arr.Triangles[ti];
                byte[] table = t.Mesh == 0 ? snap.Mesh0Kinds : snap.Mesh1Kinds;
                byte k = (table != null && t.Tid >= 0 && t.Tid < table.Length) ? table[t.Tid] : (byte)0;
                if (k >= MiteredOffsetProvenance.KindCount) k = 0;
                triKinds[ti] = k;
                if (k == kOuter || k == kSlab)
                    cornerArrTris.Add((t.Mesh, t.Tid, ti));
            }
            cornerArrTris.Sort((a, b) => a.mesh != b.mesh ? a.mesh.CompareTo(b.mesh) : a.tid.CompareTo(b.tid));

            var triCornerClass = new sbyte[nTris];
            for (int i = 0; i < nTris; ++i) triCornerClass[i] = -1;

            bool exactSlice = snap.CornerTriCounts != null
                && emitted.Count == snap.CornerTriCounts.Count
                && report.PerCornerTriCountMismatches == 0
                && cornerArrTris.Count == report.SnapshotCornerTriCount;
            report.ExactSnapshotMatch = exactSlice;

            if (exactSlice) {
                int cursor = 0;
                for (int c = 0; c < emitted.Count; ++c) {
                    int cnt = snap.CornerTriCounts[c];
                    sbyte cls = (sbyte)emitted[c].Class;
                    for (int k = 0; k < cnt; ++k)
                        triCornerClass[cornerArrTris[cursor++].arrIdx] = cls;
                }
            } else if (emitted.Count > 0) {
                // Fallback: assign each corner arrangement triangle to the closest emitted corner vertex.
                for (int i = 0; i < cornerArrTris.Count; ++i) {
                    int ti = cornerArrTris[i].arrIdx;
                    var t = arr.Triangles[ti];
                    Vector3d p = (t.V0 + t.V1 + t.V2) * (1.0 / 3.0);
                    int bestC = 0;
                    double bestDistSq = double.PositiveInfinity;
                    for (int c = 0; c < emitted.Count; ++c) {
                        double dSq = (emitted[c].VPos - p).LengthSquared;
                        if (dSq < bestDistSq) { bestDistSq = dSq; bestC = c; }
                    }
                    triCornerClass[ti] = (sbyte)emitted[bestC].Class;
                }
            }

            // Count exact pieces per arrangement triangle.
            var pieceCounts = new int[nTris];
            for (int i = 0; i < arr.Output.Count; ++i) {
                int src = arr.Output[i].Source;
                if (src >= 0 && src < nTris) pieceCounts[src]++;
            }

            var seenPartners = new HashSet<int>();
            var partnerKindWeights = new long[MiteredOffsetProvenance.KindCount];
            var partnerKindCounts = new int[MiteredOffsetProvenance.KindCount];
            var slabClassWeights = new long[CornerClassificationReport.ClassCount];
            var slabClassCounts = new int[CornerClassificationReport.ClassCount];
            var outerClassWeights = new long[CornerClassificationReport.ClassCount];
            var outerClassCounts = new int[CornerClassificationReport.ClassCount];
            var kindFloors = new long[MiteredOffsetProvenance.KindCount];
            var classFloors = new long[CornerClassificationReport.ClassCount];

            for (int ti = 0; ti < nTris; ++ti) {
                int pcs = pieceCounts[ti];
                if (pcs == 0) continue;

                byte kHost = triKinds[ti];
                var t = arr.Triangles[ti];

                if (kHost == kSlab) {
                    int cls = triCornerClass[ti] >= 0 ? triCornerClass[ti] : (int)OffsetCornerClass.Other;
                    report.CornerSlabPiecesByClass[cls] += pcs;
                    report.AllCornerPiecesByClass[cls] += pcs;
                    continue;
                }

                if (kHost == kOuter) {
                    int cls = triCornerClass[ti] >= 0 ? triCornerClass[ti] : (int)OffsetCornerClass.Other;
                    report.AllCornerPiecesByClass[cls] += pcs;
                    // Check if any split pieces hosted on CornerOuter were attributed to CornerSlab partners.
                    if (t.Segments.Count == 0 && t.Points.Count == 0) continue;
                } else {
                    if (t.Segments.Count == 0 && t.Points.Count == 0) continue;
                }

                seenPartners.Clear();
                Array.Clear(partnerKindWeights, 0, MiteredOffsetProvenance.KindCount);
                Array.Clear(partnerKindCounts, 0, MiteredOffsetProvenance.KindCount);
                Array.Clear(slabClassWeights, 0, CornerClassificationReport.ClassCount);
                Array.Clear(slabClassCounts, 0, CornerClassificationReport.ClassCount);
                Array.Clear(outerClassWeights, 0, CornerClassificationReport.ClassCount);
                Array.Clear(outerClassCounts, 0, CornerClassificationReport.ClassCount);

                for (int i = 0; i < t.Partners.Count; ++i) {
                    int ui = t.Partners[i];
                    if (ui >= 0 && ui < nTris && ui != ti && seenPartners.Add(ui)) {
                        int kP = triKinds[ui];
                        partnerKindCounts[kP]++;
                        int clsP = triCornerClass[ui] >= 0 ? triCornerClass[ui] : (int)OffsetCornerClass.Other;
                        if (kP == kSlab) slabClassCounts[clsP]++;
                        else if (kP == kOuter) outerClassCounts[clsP]++;
                    }
                }
                for (int i = 0; i < t.Coplanar.Count; ++i) {
                    int ui = t.Coplanar[i];
                    if (ui >= 0 && ui < nTris && ui != ti && seenPartners.Add(ui)) {
                        int kP = triKinds[ui];
                        partnerKindCounts[kP]++;
                        int clsP = triCornerClass[ui] >= 0 ? triCornerClass[ui] : (int)OffsetCornerClass.Other;
                        if (kP == kSlab) slabClassCounts[clsP]++;
                        else if (kP == kOuter) outerClassCounts[clsP]++;
                    }
                }
                for (int i = 0; i < t.Segments.Count; ++i) {
                    int ui = t.Segments[i].Line >> 2;
                    if (ui >= 0 && ui < nTris && ui != ti) {
                        int kP = triKinds[ui];
                        partnerKindWeights[kP]++;
                        int clsP = triCornerClass[ui] >= 0 ? triCornerClass[ui] : (int)OffsetCornerClass.Other;
                        if (kP == kSlab) slabClassWeights[clsP]++;
                        else if (kP == kOuter) outerClassWeights[clsP]++;
                    }
                }

                // Compute exact kind-level split allocation matching MiteredOffsetProvenance.Analyze.
                DistributeLargestRemainder(pcs, partnerKindWeights, partnerKindCounts, kindFloors);

                long slabAlloc = kindFloors[kSlab];
                if (slabAlloc > 0) {
                    DistributeLargestRemainder(slabAlloc, slabClassWeights, slabClassCounts, classFloors);
                    for (int c = 0; c < CornerClassificationReport.ClassCount; ++c) {
                        report.CornerSlabPiecesByClass[c] += classFloors[c];
                        if (kHost != kOuter)
                            report.AllCornerPiecesByClass[c] += classFloors[c];
                    }
                }

                if (kHost != kOuter) {
                    long outerAlloc = kindFloors[kOuter];
                    if (outerAlloc > 0) {
                        DistributeLargestRemainder(outerAlloc, outerClassWeights, outerClassCounts, classFloors);
                        for (int c = 0; c < CornerClassificationReport.ClassCount; ++c)
                            report.AllCornerPiecesByClass[c] += classFloors[c];
                    }
                }
            }

            long sumSlab = 0, sumAll = 0;
            for (int c = 0; c < CornerClassificationReport.ClassCount; ++c) {
                sumSlab += report.CornerSlabPiecesByClass[c];
                sumAll += report.AllCornerPiecesByClass[c];
            }
            report.TotalCornerSlabPieces = sumSlab;
            report.TotalAllCornerPieces = sumAll;
        }

        static void DistributeLargestRemainder(long total, long[] segWeights, int[] fallbackCounts, long[] outAlloc)
        {
            int n = outAlloc.Length;
            Array.Clear(outAlloc, 0, n);
            if (total <= 0) return;

            long wSum = 0;
            for (int i = 0; i < n; ++i) wSum += segWeights[i];
            long[] w = segWeights;
            if (wSum == 0) {
                w = new long[n];
                for (int i = 0; i < n; ++i) { w[i] = fallbackCounts[i]; wSum += fallbackCounts[i]; }
            }
            if (wSum == 0) return;

            var rems = new long[n];
            long allocated = 0;
            for (int i = 0; i < n; ++i) {
                if (w[i] == 0) continue;
                long num = total * w[i];
                outAlloc[i] = num / wSum;
                rems[i] = num % wSum;
                allocated += outAlloc[i];
            }
            long leftover = total - allocated;
            while (leftover > 0) {
                int best = -1;
                long bestRem = -1;
                for (int i = 0; i < n; ++i) {
                    if (w[i] > 0 && rems[i] > bestRem) {
                        bestRem = rems[i];
                        best = i;
                    }
                }
                if (best < 0) break;
                outAlloc[best]++;
                rems[best] = -1;
                leftover--;
            }
        }

        // ---- Exact work-frame replay helpers (read-only mirrors of private MeshMiteredOffset helpers) ----

        static int MapVertPos(Vector3d p, Dictionary<Vector3d, int> map, List<Vector3d> verts, ref AxisAlignedBox3d box)
        {
            Vector3d key = CanonPos(p);
            if (map.TryGetValue(key, out int idx)) return idx;
            idx = verts.Count;
            verts.Add(key);
            map[key] = idx;
            box.Contain(key);
            return idx;
        }

        static void AddEdgeInc(Dictionary<long, List<HalfEdgeInc>> map, int u, int v, int opp, int tri)
        {
            long key = EdgeKey(u, v);
            if (!map.TryGetValue(key, out var list)) {
                list = new List<HalfEdgeInc>(2);
                map[key] = list;
            }
            list.Add(new HalfEdgeInc { tri = tri, u = u, v = v, opp = opp });
        }

        static void AddBoundaryEdge(List<(int tri, int otherVert, int oppVert)>[] perVert, int v, int tri, int otherVert, int oppVert)
        {
            if (perVert[v] == null) perVert[v] = new List<(int, int, int)>(2);
            perVert[v].Add((tri, otherVert, oppVert));
        }

        static void LinkUmbrellaTris(Dictionary<long, List<int>> vertTriAdj, int v, int t0, int t1)
        {
            AddVtLink(vertTriAdj, VtKey(v, t0), t1);
            AddVtLink(vertTriAdj, VtKey(v, t1), t0);
        }

        static void AddVtLink(Dictionary<long, List<int>> map, long key, int nbTri)
        {
            if (!map.TryGetValue(key, out var list)) {
                list = new List<int>(2);
                map[key] = list;
            }
            if (!list.Contains(nbTri)) list.Add(nbTri);
        }

        static List<List<int>> PartitionVertexUmbrellas(int v, List<int> incTris, Dictionary<long, List<int>> vertTriAdj)
        {
            var result = new List<List<int>>(1);
            var visited = new HashSet<int>();
            var queue = new Queue<int>();
            for (int i = 0; i < incTris.Count; ++i) {
                int seed = incTris[i];
                if (!visited.Add(seed)) continue;
                var comp = new List<int>();
                queue.Enqueue(seed);
                while (queue.Count > 0) {
                    int cur = queue.Dequeue();
                    comp.Add(cur);
                    if (vertTriAdj.TryGetValue(VtKey(v, cur), out var nbrs)) {
                        for (int j = 0; j < nbrs.Count; ++j)
                            if (visited.Add(nbrs[j])) queue.Enqueue(nbrs[j]);
                    }
                }
                comp.Sort();
                result.Add(comp);
            }
            return result;
        }

        static void OrientManifoldComponents(List<Index3i> tris, bool[] faceValid, Vector3d[] faceNormal)
        {
            int nt = tris.Count;
            var edgeInc = new Dictionary<long, List<(int tri, int u, int v)>>(nt * 2, PairKeys.Comparer);
            for (int t = 0; t < nt; ++t) {
                if (!faceValid[t]) continue;
                Index3i f = tris[t];
                AddOrientEdge(edgeInc, f.a, f.b, t);
                AddOrientEdge(edgeInc, f.b, f.c, t);
                AddOrientEdge(edgeInc, f.c, f.a, t);
            }
            var adj = new List<(int nb, bool sameDir)>[nt];
            for (int t = 0; t < nt; ++t) adj[t] = new List<(int, bool)>(3);
            var keys = new List<long>(edgeInc.Keys);
            keys.Sort();
            foreach (long key in keys) {
                var list = edgeInc[key];
                if (list.Count != 2) continue;
                var a = list[0];
                var b = list[1];
                bool sameDir = a.u == b.u && a.v == b.v;
                adj[a.tri].Add((b.tri, sameDir));
                adj[b.tri].Add((a.tri, sameDir));
            }
            var visited = new bool[nt];
            var flipped = new bool[nt];
            var queue = new Queue<int>();
            for (int seed = 0; seed < nt; ++seed) {
                if (!faceValid[seed] || visited[seed]) continue;
                visited[seed] = true;
                queue.Enqueue(seed);
                while (queue.Count > 0) {
                    int cur = queue.Dequeue();
                    bool curFlip = flipped[cur];
                    var nbrs = adj[cur];
                    for (int i = 0; i < nbrs.Count; ++i) {
                        int nb = nbrs[i].nb;
                        if (visited[nb]) continue;
                        visited[nb] = true;
                        flipped[nb] = nbrs[i].sameDir ? !curFlip : curFlip;
                        queue.Enqueue(nb);
                    }
                }
            }
            for (int t = 0; t < nt; ++t) {
                if (flipped[t]) {
                    Index3i f = tris[t];
                    tris[t] = new Index3i(f.a, f.c, f.b);
                    faceNormal[t] = -faceNormal[t];
                }
            }
        }

        static void AddOrientEdge(Dictionary<long, List<(int tri, int u, int v)>> map, int u, int v, int tri)
        {
            long key = EdgeKey(u, v);
            if (!map.TryGetValue(key, out var list)) {
                list = new List<(int, int, int)>(2);
                map[key] = list;
            }
            list.Add((tri, u, v));
        }

        static int[] CanonicalizeCoplanarNormals(int nt, Vector3d[] verts, List<Index3i> tris,
            bool[] faceValid, Vector3d[] faceNormal,
            List<long> edgeKeys, Dictionary<long, List<HalfEdgeInc>> edgeInc)
        {
            var adj = new List<int>[nt];
            for (int t = 0; t < nt; ++t) adj[t] = new List<int>(3);
            foreach (long key in edgeKeys) {
                var inc = edgeInc[key];
                if (inc.Count != 2) continue;
                var e0 = inc[0];
                var e1 = inc[1];
                if (!(e0.u == e1.v && e0.v == e1.u)) continue;
                if (faceNormal[e0.tri].Dot(faceNormal[e1.tri]) > MeshMiteredOffset.CoplanarDotThreshold) {
                    adj[e0.tri].Add(e1.tri);
                    adj[e1.tri].Add(e0.tri);
                }
            }
            var patchId = new int[nt];
            for (int t = 0; t < nt; ++t) patchId[t] = -1;
            int nextPatch = 0;
            var queue = new Queue<int>();
            var members = new List<int>();
            for (int seed = 0; seed < nt; ++seed) {
                if (!faceValid[seed] || patchId[seed] >= 0) continue;
                int pid = nextPatch++;
                Vector3d seedNormal = faceNormal[seed];
                patchId[seed] = pid;
                members.Clear();
                queue.Clear();
                queue.Enqueue(seed);
                while (queue.Count > 0) {
                    int cur = queue.Dequeue();
                    members.Add(cur);
                    var nbrs = adj[cur];
                    for (int i = 0; i < nbrs.Count; ++i) {
                        int nb = nbrs[i];
                        if (patchId[nb] >= 0) continue;
                        if (seedNormal.Dot(faceNormal[nb]) > MeshMiteredOffset.CoplanarDotThreshold) {
                            patchId[nb] = pid;
                            queue.Enqueue(nb);
                        }
                    }
                }
                if (members.Count > 1) {
                    members.Sort();
                    double maxPatchComp = 0;
                    for (int i = 0; i < members.Count; ++i) {
                        Index3i f = tris[members[i]];
                        maxPatchComp = Math.Max(maxPatchComp, Math.Max(MaxAbs(verts[f.b] - verts[f.a]), MaxAbs(verts[f.c] - verts[f.a])));
                    }
                    if (maxPatchComp > 0 && MathUtil.IsFinite(maxPatchComp)) {
                        int pExp = Pow2Exp(maxPatchComp);
                        Vector3d weighted = Vector3d.Zero;
                        for (int i = 0; i < members.Count; ++i) {
                            Index3i f = tris[members[i]];
                            Vector3d se1 = ScaleVec(verts[f.b] - verts[f.a], -pExp);
                            Vector3d se2 = ScaleVec(verts[f.c] - verts[f.a], -pExp);
                            weighted += se1.Cross(se2);
                        }
                        double len = weighted.Length;
                        if (len > 0 && MathUtil.IsFinite(len)) {
                            Vector3d canon = weighted / len;
                            for (int i = 0; i < members.Count; ++i)
                                faceNormal[members[i]] = canon;
                        }
                    }
                }
            }
            return patchId;
        }

        static void RecordSimConvexEdge(List<SimConvexEdge>[] perVert, int u, int v, int t0, int t1,
            (Vector3d n, double rhs)? bevel, bool wasClipped, List<Vector3d> profileNorm)
        {
            var info = new SimConvexEdge { triA = t0, triB = t1, endU = u, endV = v, bevel = bevel, wasClipped = wasClipped, profileNorm = profileNorm };
            if (perVert[u] == null) perVert[u] = new List<SimConvexEdge>(4);
            if (perVert[v] == null) perVert[v] = new List<SimConvexEdge>(4);
            perVert[u].Add(info);
            perVert[v].Add(info);
        }

        static void RecordReflexEdge(List<(long key, int other, int triA, int triB)>[] perVert, long key, int u, int v, int t0, int t1)
        {
            if (perVert[u] == null) perVert[u] = new List<(long, int, int, int)>(4);
            if (perVert[v] == null) perVert[v] = new List<(long, int, int, int)>(4);
            perVert[u].Add((key, v, t0, t1));
            perVert[v].Add((key, u, t0, t1));
        }

        static int CollectUmbrellaConvexEdges(List<SimConvexEdge> edgesAtV, HashSet<int> umbSet,
            out List<(Vector3d n, double rhs)> extraPlanes, out List<SimConvexEdge> inUmb)
        {
            extraPlanes = null;
            inUmb = new List<SimConvexEdge>(4);
            if (edgesAtV == null || edgesAtV.Count == 0) return 0;
            for (int i = 0; i < edgesAtV.Count; ++i) {
                var e = edgesAtV[i];
                if (!umbSet.Contains(e.triA) && !umbSet.Contains(e.triB)) continue;
                inUmb.Add(e);
                if (e.bevel.HasValue) {
                    if (extraPlanes == null) extraPlanes = new List<(Vector3d, double)>(2);
                    extraPlanes.Add(e.bevel.Value);
                }
            }
            return inUmb.Count;
        }

        static void AnalyzeEdgeWedgeProfile(Vector3d pa, Vector3d pb, int idA, int idB, Vector3d pc0,
            Vector3d n1, Vector3d n2, double d, double miterLimit, bool isNegSide, int refTriA, int refTriB,
            List<List<int>>[] vertUmbrellas, Dictionary<long, int> vertTriToUmb, Vector3d[] faceNormals,
            out List<Vector3d> profileNorm, out bool wasClipped)
        {
            profileNorm = new List<Vector3d>(5) { Vector3d.Zero, n1 };
            var profile = new List<Vector3d>(5) { Vector3d.Zero, d * n1 };

            Vector3d sum = n1 + n2;
            double sumLen = sum.Length;
            if (sumLen > 1e-12) {
                Vector3d u = sum / sumLen;
                bool swapped = n2.x < n1.x || (n2.x == n1.x && (n2.y < n1.y || (n2.y == n1.y && n2.z < n1.z)));
                Vector3d m1 = swapped ? n2 : n1;
                double cosAlpha = MathUtil.Clamp(u.Dot(m1), 1e-15, 1.0);
                double miterRatio = 1.0 / cosAlpha;
                if (miterRatio <= miterLimit) {
                    profileNorm.Add(miterRatio * u);
                    profile.Add((d * miterRatio) * u);
                } else {
                    double sinAlpha = Math.Sqrt(Math.Max(0.0, 1.0 - cosAlpha * cosAlpha));
                    Vector3d w = m1 - cosAlpha * u;
                    double wLen = w.Length;
                    double s = sinAlpha > 1e-12 ? (1.0 - miterLimit * cosAlpha) / sinAlpha : 0.0;
                    if (sinAlpha > 1e-12 && wLen > 1e-12 && s > Math.Min(1e-7 * miterLimit, 1e-6)) {
                        w /= wLen;
                        Vector3d bSmallN = miterLimit * u + s * w;
                        Vector3d bLargeN = miterLimit * u - s * w;
                        Vector3d b1N = swapped ? bLargeN : bSmallN;
                        Vector3d b2N = swapped ? bSmallN : bLargeN;
                        profileNorm.Add(b1N);
                        profileNorm.Add(b2N);
                        profile.Add(d * b1N);
                        profile.Add(d * b2N);
                    } else {
                        profileNorm.Add(miterLimit * u);
                        profile.Add((d * miterLimit) * u);
                    }
                }
            } else {
                if (SafeNormalize(pb - pa, out Vector3d edgeUnit, out _)) {
                    Vector3d outDir = (n2.x < n1.x || (n2.x == n1.x && (n2.y < n1.y || (n2.y == n1.y && n2.z < n1.z))) ? n2 : n1).Cross(edgeUnit);
                    double oLen = outDir.Length;
                    if (oLen > 1e-12) {
                        Vector3d u = outDir / oLen;
                        if (u.Dot(pc0 - pa) > 0) u = -u;
                        profileNorm.Add(n1 + miterLimit * u);
                        profileNorm.Add(n2 + miterLimit * u);
                        profile.Add(d * (n1 + miterLimit * u));
                        profile.Add(d * (n2 + miterLimit * u));
                    }
                }
            }
            profileNorm.Add(n2);
            profile.Add(d * n2);

            double sideSign = isNegSide ? -1.0 : +1.0;
            wasClipped = HasViolatedEndpointPlane(idA, refTriA, refTriB, pa, pb, profile, n1, n2, d, sideSign, vertUmbrellas, vertTriToUmb, faceNormals)
                      || HasViolatedEndpointPlane(idB, refTriA, refTriB, pb, pa, profile, n1, n2, d, sideSign, vertUmbrellas, vertTriToUmb, faceNormals);
        }

        static bool HasViolatedEndpointPlane(int vId, int refTriA, int refTriB, Vector3d vPos, Vector3d otherPos,
            List<Vector3d> profile, Vector3d n1, Vector3d n2, double d, double sideSign,
            List<List<int>>[] vertUmbrellas, Dictionary<long, int> vertTriToUmb, Vector3d[] faceNormals)
        {
            if (vertUmbrellas[vId] == null) return false;
            if (!SafeNormalize(otherPos - vPos, out Vector3d edgeUnit, out _)) return false;
            double tol = d * (1.0 + 1e-3);
            int uiA = vertTriToUmb.TryGetValue(VtKey(vId, refTriA), out int aIdx) ? aIdx : -1;
            int uiB = (refTriB != refTriA && vertTriToUmb.TryGetValue(VtKey(vId, refTriB), out int bIdx)) ? bIdx : -1;
            for (int which = 0; which < 2; ++which) {
                int ui = which == 0 ? uiA : uiB;
                if (ui < 0 || (which == 1 && ui == uiA)) continue;
                var umb = vertUmbrellas[vId][ui];
                for (int i = 0; i < umb.Count; ++i) {
                    Vector3d n = sideSign * faceNormals[umb[i]];
                    if (n.Dot(n1) > MeshMiteredOffset.CoplanarDotThreshold || n.Dot(n2) > MeshMiteredOffset.CoplanarDotThreshold) continue;
                    if (n.Dot(edgeUnit) >= -1e-6) continue;
                    for (int p = 1; p < profile.Count; ++p)
                        if (n.Dot(profile[p]) > tol) return true;
                }
            }
            return false;
        }

        static void AddUniqueEdgePlane(List<(Vector3d dir, double rhs, double maxLenNorm)> edgePlanes,
            Vector3d vPos, Vector3d otherPos, double d, double maxOverlap)
        {
            if (!SafeNormalize(otherPos - vPos, out Vector3d dir, out double len)) return;
            double lenNorm = len / d;
            double overlap = maxOverlap > 0 ? Math.Min(maxOverlap, 0.25 * lenNorm) : 0.0;
            for (int i = 0; i < edgePlanes.Count; ++i) {
                if (edgePlanes[i].dir.Dot(dir) > MeshMiteredOffset.CoplanarDotThreshold) {
                    edgePlanes[i] = (edgePlanes[i].dir, Math.Min(edgePlanes[i].rhs, overlap), Math.Min(edgePlanes[i].maxLenNorm, lenNorm));
                    return;
                }
            }
            edgePlanes.Add((dir, overlap, lenNorm));
        }

        static void AddUniquePlaneNorm(List<(Vector3d n, double rhs)> planes, Vector3d n, double rhs)
        {
            for (int i = 0; i < planes.Count; ++i)
                if (planes[i].n.Dot(n) > MeshMiteredOffset.CoplanarDotThreshold && Math.Abs(planes[i].rhs - rhs) <= 1e-9)
                    return;
            planes.Add((n, rhs));
        }

        static void AddUniqueDir(List<Vector3d> dirs, Vector3d u)
        {
            for (int i = 0; i < dirs.Count; ++i)
                if (dirs[i].Dot(u) > MeshMiteredOffset.CoplanarDotThreshold) return;
            dirs.Add(u);
        }

        static bool RimCutsUmbrella(Vector3d rimOut, int v, Vector3d vPos, List<int> umbrella, Vector3d[] workVerts, List<Index3i> tris)
        {
            for (int i = 0; i < umbrella.Count; ++i) {
                Index3i f = tris[umbrella[i]];
                for (int k = 0; k < 3; ++k) {
                    int w = f[k];
                    if (w == v) continue;
                    if (SafeNormalize(workVerts[w] - vPos, out Vector3d diffUnit, out _) && rimOut.Dot(diffUnit) > 1e-6)
                        return true;
                }
            }
            return false;
        }

        static bool IsTrueOuterApex(List<Vector3d> normals, List<(Vector3d n, double rhs)> planes, Vector3d p)
        {
            for (int i = 0; i < normals.Count; ++i)
                if (normals[i].Dot(p) <= 1e-9) return false;
            int active = 0;
            for (int i = 0; i < planes.Count; ++i) {
                if (Math.Abs(planes[i].n.Dot(p) - planes[i].rhs) <= 1e-4) {
                    if (++active >= 3) return true;
                }
            }
            return false;
        }

        static bool TryStrictConeAxis(List<Vector3d> normals, Vector3d candidate, out Vector3d axis)
        {
            axis = Vector3d.Zero;
            double len = candidate.Length;
            if (!(len > 1e-9) || !MathUtil.IsFinite(len)) return false;
            Vector3d u = candidate / len;
            for (int i = 0; i < normals.Count; ++i)
                if (u.Dot(normals[i]) <= 1e-9) return false;
            axis = u;
            return true;
        }
    }
}
