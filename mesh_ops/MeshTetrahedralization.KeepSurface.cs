using System;
using System.Collections.Generic;
using System.Linq;
using System.Numerics;
using g3;

namespace gs
{
    // KeepInputSurface (#3297): the tets fill the input itself, not an alpha wrap of it. Design, limits and measurements: docs/internal/design/TET_KEEP_SURFACE.md
    public partial class MeshTetrahedralization
    {
        /// <summary>
        /// true: the boundary of the tets is the input surface (its flat faces cut anew, within 1e-6 of the bounding box diagonal), not an alpha wrap; hollow
        /// spaces stay empty. Far fewer tets than a fine wrap at the same closeness; the price is the input: it has to be closed, consistently oriented and
        /// free of crossing or touching faces, with at most KeepSurfaceMaxVertices vertices, else InputNotSupported (never a silent wrap;
        /// MeshRobustRepair can repair it first). The wrap, size and crease options are not used; SliverDihedralDegrees, Improve and the improvement
        /// options are. Points are added until at most 1 % of the tets are below 5 degrees, so some tets below SliverDihedralDegrees usually stay: Targets
        /// counts them, and Success does not promise an angle. Off by default: the output as before bit for bit.
        /// </summary>
        public bool KeepInputSurface = false;
        /// <summary>
        /// KeepInputSurface refuses an input with more vertices (at different positions) than this. Real models are tested up to 400; the time grows steeply with
        /// the size, so raise it with care and set CancelF
        /// </summary>
        public int KeepSurfaceMaxVertices = 400;

        internal const double KeepSurfaceFlatness = 1e-6, KeepSurfaceNeedleRatio = 4;
        internal double KeepSurfacePercentileDegrees = 5;
        internal int KeepSurfaceMaxNeedleSplits = 500, KeepSurfaceMaxEdgeSplits = 20000;
        internal double KeepSurfaceMaxVolumeChange = TetSurfaceRecut.MaxVolumeChange;
        internal long KeepSurfaceMinGrowth = 4000; internal double KeepSurfaceGrowth = 2;     // points the improver may add: the larger of the two, the second per tet of the start

        bool ComputeKeepSurface()
        {
            ResetNotStarted();
            Error = null;
            try {
                read_surface(out List<Vector3d> verts, out List<Index3i> tris);
                TetMesh3 best = null; Dictionary<string, long> counts = null; TetCdtException failed = null;
                try { best = keep_surface_attempt(verts, tris, 0, out counts); }
                catch (TetCdtException e) when (e.Kind != TetCdtFailure.Input && e.Kind != TetCdtFailure.Cancelled) { failed = e; }
                // (within a tolerance the wrap is there: no second try of the same size after the work limit)
                if (Envelope != null && failed != null && failed.Kind == TetCdtFailure.WorkLimit) throw failed;
                if (failed != null || (Improve && !keep_surface_target_met(best))) {
                    // once more with needle triangles split: long thin parts of the surface give flat tets that no point inside can cure
                    TetMesh3 second = null; Dictionary<string, long> secondCounts = null;
                    try { second = keep_surface_attempt(verts, tris, KeepSurfaceNeedleRatio, out secondCounts); }
                    catch (TetCdtException e) when (e.Kind != TetCdtFailure.Cancelled) { }
                    bool keep = second != null && (best == null || keep_surface_target_met(second));
                    if (keep) { best = second; counts = secondCounts; }
                    if (best == null) throw failed;
                    counts["keep_surface_retry"] = 1;
                    if (keep) counts["keep_surface_retry_kept"] = 1;
                }
                Result = best; Counts = counts;
                Targets = TetMeshQuality.CheckTargets(Result, SliverDihedralDegrees, MaxRadiusEdgeRatio);
                Status = TetStatus.Success;
                return true;
            }
            catch (TetCdtException e) {
                Result = null;
                if (e.Kind == TetCdtFailure.Cancelled) { Status = TetStatus.Cancelled; return false; }
                Status = e.Kind == TetCdtFailure.Input ? TetStatus.InputNotSupported : e.Kind == TetCdtFailure.WorkLimit ? TetStatus.WorkLimitReached : TetStatus.SurfaceNotKept;
                Error = "KeepInputSurface: " + e.Message;
                return false;
            }
        }

        bool keep_surface_target_met(TetMesh3 m) { return TetMeshQuality.Measure(m).MinDihedral.Worst1Percent >= KeepSurfacePercentileDegrees; }

        /// <summary> the triangles with vertices at equal positions merged (a triangle with two equal corners is dropped), numbered in the order of the triangles </summary>
        void read_surface(out List<Vector3d> verts, out List<Index3i> tris)
        {
            if (Mesh == null || Mesh.TriangleCount == 0) throw new TetCdtException(TetCdtFailure.Input, "the input has no triangles");
            var list = new List<Vector3d>(); var ids = new Dictionary<Vector3d, int>(); tris = new List<Index3i>();
            int id(int v)
            {
                Vector3d p = Mesh.GetVertex(v) + Vector3d.Zero;        // (-0 becomes 0)
                if (!p.IsFinite) throw new TetCdtException(TetCdtFailure.Input, "a coordinate is not finite");
                if (!ids.TryGetValue(p, out int i)) { ids[p] = i = list.Count; list.Add(p); }
                return i;
            }
            foreach (int t in Mesh.TriangleIndices()) {
                Index3i tv = Mesh.GetTriangle(t); var f = new Index3i(id(tv.a), id(tv.b), id(tv.c));
                if (f.a != f.b && f.b != f.c && f.a != f.c) tris.Add(f);
            }
            verts = list;
            if (tris.Count == 0) throw new TetCdtException(TetCdtFailure.Input, "all triangles are degenerate");
            if (verts.Count > KeepSurfaceMaxVertices)
                throw new TetCdtException(TetCdtFailure.Input, "the input has " + verts.Count + " vertices, more than KeepSurfaceMaxVertices = " + KeepSurfaceMaxVertices);
        }

        /// <summary> one run: recut, exact tetrahedralization, rounding, improvement; needleRatio 0: no needles split. Throws if it gives no valid mesh, null if the needles need too many splits </summary>
        TetMesh3 keep_surface_attempt(List<Vector3d> verts, List<Index3i> tris, double needleRatio, out Dictionary<string, long> counts)
        {
            counts = new Dictionary<string, long>();
            var box = AxisAlignedBox3d.Empty;
            foreach (Vector3d v in verts) box.Contain(v);
            var recut = new TetSurfaceRecut(verts, tris, KeepSurfaceFlatness * box.DiagonalLength, KeepSurfaceMaxVolumeChange);
            recut.Flip();
            if (needleRatio > 0 && !recut.SplitNeedles(needleRatio, KeepSurfaceMaxNeedleSplits)) return null;
            ExactMeshTetCdt cdt; int scale, maxSplits = Envelope != null ? Math.Min(KeepSurfaceMaxEdgeSplits, SurfaceToleranceMaxSplits) : KeepSurfaceMaxEdgeSplits;
            ExactMeshTetCdt exact(List<Vector3d> v, IEnumerable<Index3i> t) { return new ExactMeshTetCdt(to_integers(v, out scale), t, maxSplits, CancelF) { MaxWork = Envelope != null ? SurfaceToleranceMaxWork : long.MaxValue }; }
            try {
                cdt = exact(recut.Vertices, recut.Triangles);
                cdt.Compute();
                counts["surface_flips"] = recut.Flips; counts["surface_splits"] = recut.Splits;
            }
            catch (TetCdtException e) when (e.Kind == TetCdtFailure.Input && recut.Flips + recut.Splits > 0) {
                // the recut made faces cross, or the input is not usable: the input as it is decides
                cdt = exact(verts, tris);
                cdt.Compute();
                counts["surface_recut_dropped"] = 1;
            }
            counts["edge_splits"] = cdt.Splits; counts["facets_recovered"] = cdt.FacetsRecovered; counts["exact_work"] = cdt.Work;

            // the inside cells in doubles; every one has to stay positive
            var m = new TetMesh3(); var ids = new Dictionary<int, int>(); List<ExactPoint3> pts = cdt.Points.ToList();
            int id(int v) { if (!ids.TryGetValue(v, out int i)) { ids[v] = i = m.Vertices.Count; m.Vertices.Add(pts[v].ToVector3d(scale)); } return i; }
            foreach (Index4i t in cdt.Inside) m.Tets.Add(new Index4i(id(t.a), id(t.b), id(t.c), id(t.d)));
            var faces = new Dictionary<(int, int, int), (int count, Index3i face)>(); var order = new List<(int, int, int)>();
            foreach (Index4i t in m.Tets) {
                if (ExactPredicates.Orient3d(m.Vertices[t.a], m.Vertices[t.b], m.Vertices[t.c], m.Vertices[t.d]) <= 0) {
                    // (with an envelope the improver can remove it, or move its points; the final exact check decides)
                    if (Envelope == null || !Improve) throw new TetCdtException(TetCdtFailure.Internal, "a tet is flat or inverted after rounding to doubles");
                    counts["flat_after_rounding"] = 1 + (counts.TryGetValue("flat_after_rounding", out long flat) ? flat : 0);
                }
                for (int i = 0; i < 4; ++i) {
                    var f = new Index3i(t[Delaunay3.FacetIndices[i, 0]], t[Delaunay3.FacetIndices[i, 1]], t[Delaunay3.FacetIndices[i, 2]]); var k = TetCdtDelaunay.FaceKey(f.a, f.b, f.c);
                    if (faces.TryGetValue(k, out var old)) faces[k] = (old.count + 1, old.face); else { faces[k] = (1, f); order.Add(k); }
                }
            }
            foreach (var k in order) if (faces[k].count == 1) m.BoundaryTriangles.Add(faces[k].face);

            if (Improve && SliverDihedralDegrees > 0) {
                TetMeshImprover imp = KeepSurfaceImprover(m);
                imp.Run();
                if (CancelF()) throw new TetCdtException(TetCdtFailure.Cancelled, "cancelled");
                m = imp.Result();
                foreach (var kv in imp.Counts) counts["improve_" + kv.Key] = kv.Value;
            }
            string bad = TetMeshQuality.NotValidReason(m);
            if (bad != null) throw new TetCdtException(TetCdtFailure.Internal, "the final check failed: " + bad);
            return m;
        }

        // the improver of a mesh on the input surface; with an Envelope its boundary may move within EnvelopeDistance of it
        TetMeshImprover KeepSurfaceImprover(TetMesh3 m)
        {
            var imp = new TetMeshImprover(m) {
                TargetDegrees = SliverDihedralDegrees, CancelF = CancelF, MaxPasses = ImprovePasses, RescuePasses = RescuePasses, RescueCompoundPasses = RescueCompoundPasses,
                RescueCompoundMaxBadTets = RescueCompoundMaxBadTets, StallStopPasses = StallStopPasses, Contraction = ContractEdges, Insertion = SplitEdges,
                InPlaneInsertion = SplitEdges, StopAtFirstPercentile = KeepSurfacePercentileDegrees,
                MaxAddedPoints = Math.Max(KeepSurfaceMinGrowth, (long)(KeepSurfaceGrowth * m.Tets.Count)) };
            // the work limit: models that reach the target need at most about 35 visits per tet of the start (250 on tiny ones), others would go on for all passes
            imp.MaxVisits = Envelope != null ? Math.Min(SurfaceToleranceMaxVisits, Math.Max(100000, 15L * m.Tets.Count)) : Math.Max(100000, 50L * m.Tets.Count);       // (with an envelope up to about 14 per tet were needed)
            if (MaxImproveVisitsPerVertex > 0 && !double.IsInfinity(MaxImproveVisitsPerVertex))
                imp.MaxVisits = (long)Math.Min(Math.Ceiling(MaxImproveVisitsPerVertex * m.Vertices.Count), long.MaxValue / 2);
            if (Envelope != null) {
                imp.EnvelopeTree = new DMeshAABBTree3(Envelope, true); imp.EnvelopeBounds = new TriangleDeviationBounds(Envelope) { PatchBound = true };
                imp.EnvelopeDistance = imp.BoundarySlideLimit = EnvelopeDistance;
                imp.StallStopAtTarget = 3;         // the same result status in about half the time (#2964)
            }
            return imp;
        }

        // FinishSurfaceTolerance: the finished tets of the tolerance route once more, without the stop at 1 %; a new run also counts the movement of the
        // surface points from where they are now (the envelope bounds the surface, whatever they moved before). null: cancelled
        internal TetMesh3 FinishOnEnvelope(TetMesh3 done)
        {
            TetMeshImprover imp = KeepSurfaceImprover(done);
            imp.StopAtFirstPercentile = 0; imp.StallStopAtTarget = 0; imp.StallStopPasses = 3;
            imp.Run();
            return CancelF() ? null : imp.Result();
        }

        /// <summary> the points as integers: p = result * 2^scale, exact </summary>
        internal static List<ExactPoint3> to_integers(List<Vector3d> points, out int scale)
        {
            int lo = int.MaxValue, hi = int.MinValue;
            foreach (Vector3d p in points)
                for (int k = 0; k < 3; ++k) {
                    if (p[k] == 0) continue;
                    ExactPoint3.Decompose(p[k], out BigInteger m, out int e);
                    lo = Math.Min(lo, e); hi = Math.Max(hi, e + (int)ExactPoint3.BitLength(m));
                }
            if (lo == int.MaxValue) lo = hi = 0;
            if (hi - lo > 400) throw new TetCdtException(TetCdtFailure.Input, "the coordinates span more than 400 bits");
            int s = scale = lo;
            BigInteger whole(double x) { if (x == 0) return BigInteger.Zero; ExactPoint3.Decompose(x, out BigInteger m, out int e); return m << (e - s); }
            return points.Select(p => ExactPoint3.FromInteger(whole(p.x), whole(p.y), whole(p.z))).ToList();
        }
    }
}
