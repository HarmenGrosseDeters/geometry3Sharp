using System;
using System.Collections.Generic;
using System.Linq;
using g3;

namespace gs
{
    // SurfaceTolerance (#2964): tets of a simplified copy of the input that stays within a tolerance of it, today's wrap if that is refused. Steps, limits and
    // measurements: docs/internal/design/TET_SURFACE_TOLERANCE.md
    public partial class MeshTetrahedralization
    {
        /// <summary>
        /// above 0: first try to mesh a simplified copy of the input that stays within this fraction of the bounding box diagonal (0.001 = 0.1 % is what the
        /// measurements used), instead of an alpha wrap. Far fewer tets than the wrap and closer to the input, holes and narrow gaps stay open; it takes about three times as long, up to minutes. If the input does
        /// not suit it (open, too large, or no mesh with good angles), the wrap runs as if this were 0: SurfaceToleranceRefusal says why, and
        /// Counts["surface_tolerance_fallback"] is 1; else Counts["surface_tolerance"] is 1. So the option never gives a worse status than without it.
        /// No point of the result is farther from the input than the tolerance, and no vertex of the input that lies on the outside farther than twice the tolerance from the result. Size, wrap and
        /// crease options are used by the wrap only. Hollow spaces stay empty unless FillEnclosedCavities. CancelF is asked in every step. Not used with KeepInputSurface, which is stricter.
        /// 0 (default), a negative value, NaN or infinity: off, the output as before bit for bit.
        /// </summary>
        public double SurfaceTolerance = 0;
        /// <summary>
        /// with SurfaceTolerance, after its route has succeeded: the tets are improved once more, without stopping once at most 1 % are below 5 degrees. The new
        /// tets are used only if they pass every check of the route, their smallest dihedral angle is not smaller and no more of them are below 5 degrees, else the
        /// tets before stay: Counts["surface_tolerance_finish"] is 1 or 0, and absent if this step did not run. So it cannot turn a success into a failure.
        /// The price is time and tets (on 100 real models about 20 % more time and 10 % more tets where the tolerance route ran). false (default): off
        /// </summary>
        public bool FinishSurfaceTolerance = false;
        /// <summary> SurfaceTolerance goes to the wrap at once for an input with more triangles than this: simplifying within a tolerance takes about 0.3 ms per triangle, more on fine ones </summary>
        public int SurfaceToleranceMaxTriangles = 250000;
        /// <summary> why the last Compute() with SurfaceTolerance used the wrap; null if it did not </summary>
        public string SurfaceToleranceRefusal { get; private set; }

        internal Func<TetMesh3, TetMesh3> FinishTamperForTest;
        /// <summary> (tests) called as the finishing run of FinishSurfaceTolerance starts </summary>
        internal Action FinishStartingForTest;
        internal double SurfaceToleranceMaxFactor = 2;        // of the tolerance: from the input to the tets
        internal int SurfaceToleranceMaxVertices = 5000;       // of the simplified copy
        // of the exact mesher, counted and not timed, so the same on every machine: the wrap is there, and what needs more took minutes and then had bad angles or no mesh.
        // The largest real model meshed so far needed 9,735 split points and stayed within both; two typical large ones took 1.7e8 and 1.1e9 steps
        internal int SurfaceToleranceMaxSplits = 12000; internal long SurfaceToleranceMaxWork = 4000000000, SurfaceToleranceMaxVisits = 300000;
        // (the run on the simplified copy) its boundary may move within EnvelopeDistance of Envelope
        internal DMesh3 Envelope; internal double EnvelopeDistance;

        // edges that are not used equally often in both directions, with the vertices at equal positions taken as one (as the exact mesher counts them): the
        // simplified copy would be open too, and that would show only after the slow part. turned: a triangle may be turned over, an edge only needs an even number of triangles
        static int OpenEdges(DMesh3 m, bool turned = false)
        {
            var ids = new Dictionary<Vector3d, int>(); var count = new Dictionary<Index2i, int>();
            int id(int v) { Vector3d p = m.GetVertex(v) + Vector3d.Zero; if (!ids.TryGetValue(p, out int i)) ids[p] = i = ids.Count; return i; }
            foreach (int t in m.TriangleIndices()) {
                Index3i tv = m.GetTriangle(t); int a = id(tv.a), b = id(tv.b), c = id(tv.c);
                if (a == b || b == c || a == c) continue;
                foreach (var (x, y) in new[] { (a, b), (b, c), (c, a) }) { var k = new Index2i(Math.Min(x, y), Math.Max(x, y)); count.TryGetValue(k, out int n); count[k] = n + (x < y ? 1 : -1); }
            }
            return count.Values.Count(n => turned ? n % 2 != 0 : n != 0);
        }

        // the joining keeps what has a positive winding number and drops what has a negative one: the same joining of the reversed surface gives exactly that.
        // true if a triangle of it is not certified to lie within d of the joined surface (rounding and small folds leave such rests, thinner than any real part); null: cancelled
        static bool? loses_inside_out(DMesh3 crossing, DMesh3 joined, double d, Func<bool> cancel)
        {
            var reversed = new DMesh3(crossing, true); reversed.ReverseOrientation();
            if (!TetMeshFidelity.ResolveCancellable(reversed, cancel, out DMesh3 lost)) return null;
            if (lost == null) return true;
            if (lost.TriangleCount == 0) return false;
            if (joined.TriangleCount == 0) return true;
            var tree = new DMeshAABBTree3(joined, true); var bounds = new TriangleDeviationBounds(joined) { PatchBound = true };
            foreach (int t in lost.TriangleIndices()) {
                Vector3d a = Vector3d.Zero, b = a, c0 = a; lost.GetTriVertices(t, ref a, ref b, ref c0);
                if (!bounds.IsWithin(tree, a, b, c0, d)) return true;
            }
            return false;
        }

        // whether the finished tets replace those of the route: valid, the 1 % target of the route, no lower smallest angle, no more tets below 5 degrees
        internal static bool FinishingIsBetter(TetMesh3 route, TetMesh3 finished, double percentileDegrees)
        {
            if (TetMeshQuality.NotValidReason(finished) != null) return false;
            TetQualityStatistics a = TetMeshQuality.Measure(route), b = TetMeshQuality.Measure(finished);
            return b.MinDihedral.Worst1Percent >= percentileDegrees && b.MinDihedral.Worst >= a.MinDihedral.Worst && b.MinDihedralBelow5 <= a.MinDihedralBelow5;
        }

        // false with Status Cancelled, or with SurfaceToleranceRefusal
        bool ComputeWithinTolerance()
        {
            ResetNotStarted(); Error = null; Fidelity = null;
            bool cancelled() { Status = TetStatus.Cancelled; Result = null; Targets = null; return false; }
            bool refuse(string why) { SurfaceToleranceRefusal = why; return false; }
            if (Mesh == null || Mesh.TriangleCount == 0) return refuse("the input has no triangles");
            if (Mesh.TriangleCount > SurfaceToleranceMaxTriangles) return refuse("the input has " + Mesh.TriangleCount + " triangles, more than SurfaceToleranceMaxTriangles = " + SurfaceToleranceMaxTriangles);
            foreach (int v in Mesh.VertexIndices()) if (!Mesh.GetVertex(v).IsFinite) return refuse("a coordinate is not finite");
            DMesh3 given = Mesh;
            if (FillEnclosedCavities) {
                List<(int[] Cavity, int[] Encloser)> cavities = MeshPostRepairCleanup.FindEnclosedCavities(Mesh);
                if (cavities.Count > 0) {
                    var filled = new HashSet<int>(); foreach (var c in cavities) filled.UnionWith(c.Cavity);
                    given = new DSubmesh3(Mesh, Mesh.TriangleIndices().Where(t => !filled.Contains(t)).ToArray()).SubMesh;
                }
            }
            // in the frame where the diagonal is in [1, 2): the same steps at every scale by a power of 2
            double diagonal = given.GetBounds().DiagonalLength;
            if (!(diagonal > 0) || double.IsInfinity(diagonal)) return refuse("the input has no size");
            int exponent = Pow2Exp(diagonal);
            var m = new DMesh3(given, true);
            foreach (int v in m.VertexIndices()) {
                Vector3d p = m.GetVertex(v), q = new Vector3d(ExactPoint3.ScaleB(p.x, -exponent), ExactPoint3.ScaleB(p.y, -exponent), ExactPoint3.ScaleB(p.z, -exponent));
                m.SetVertex(v, q);
            }
            new MergeCoincidentEdges(m) { MergeDistance = 0 }.Apply();
            m = new DMesh3(m, true); DMesh3 solid = m;          // (before parts are joined: the volumes are compared with the input as given)
            if (CancelF()) return cancelled();
            if (m.IsClosed() && MeshRepairMetrics.InconsistentlyOrientedEdges(m) > 0) {
                MeshEnvelopeTetrahedralization.OrientClosedShells(m, out _, out string orientRefusal);
                if (orientRefusal != null) {
                    Status = TetStatus.InputNotSupported;
                    Error = orientRefusal;
                    SurfaceToleranceRefusal = orientRefusal;
                    return false;
                }
            }
            double d = SurfaceTolerance * ExactPoint3.ScaleB(diagonal, -exponent);
            if (MeshRepairMetrics.HasSelfIntersections(m)) {
                if (!TetMeshFidelity.ResolveCancellable(m, cancel_or_null(), out DMesh3 joined)) return cancelled();
                if (joined == null) return refuse("the crossing faces of the input could not be resolved");
                bool? loses = loses_inside_out(m, joined, d, cancel_or_null());
                if (loses == null) return cancelled();
                if (loses.Value) return refuse("a part of the input that is inside out crosses another part, and joining them would lose it");
                m = new DMesh3(joined, true);
            }
            if (CancelF()) return cancelled();
            int open = OpenEdges(m);
            if (open > 0) return refuse("the surface is open or not consistently oriented (" + open + " edges)");

            var s = new DMesh3(m, true);
            // (EdgeFlipTolerance: the normal of a needle says nothing, and the check on it would keep edges far shorter than the tolerance; crossings are checked)
            new Reducer(s) { EdgeFlipTolerance = -1, MaxDeviation = 0.8 * d, MaxDeviationTwoSided = true, KeepShape = false, PreventSelfIntersections = true, Progress = new ProgressCancel(CancelF) }.ReduceToTriangleCount(4);
            if (CancelF()) return cancelled();
            s = new DMesh3(s, true);
            new RemeshQualityPass(s, m) { MaxDeviation = d, TwoSided = true, CancelF = CancelF }.Compute();
            if (CancelF()) return cancelled();
            s = new DMesh3(s, true);
            if (s.VertexCount > SurfaceToleranceMaxVertices) return refuse("the simplified input has " + s.VertexCount + " vertices, too many for an exact mesh in a sensible time");

            var inner = new MeshTetrahedralization(s) {
                KeepInputSurface = true, KeepSurfaceMaxVertices = int.MaxValue, Envelope = m, EnvelopeDistance = d, CancelF = CancelF, Improve = Improve, ImprovePasses = ImprovePasses,
                SliverDihedralDegrees = SliverDihedralDegrees, MaxRadiusEdgeRatio = MaxRadiusEdgeRatio, RescuePasses = RescuePasses, RescueCompoundPasses = RescueCompoundPasses,
                RescueCompoundMaxBadTets = RescueCompoundMaxBadTets, StallStopPasses = StallStopPasses, ContractEdges = ContractEdges, SplitEdges = SplitEdges,
                MaxImproveVisitsPerVertex = MaxImproveVisitsPerVertex, KeepSurfaceMaxEdgeSplits = KeepSurfaceMaxEdgeSplits, KeepSurfacePercentileDegrees = KeepSurfacePercentileDegrees,
                SurfaceToleranceMaxSplits = SurfaceToleranceMaxSplits, SurfaceToleranceMaxWork = SurfaceToleranceMaxWork, SurfaceToleranceMaxVisits = SurfaceToleranceMaxVisits
            };
            inner.ComputeKeepSurface();
            if (inner.Status == TetStatus.Cancelled) return cancelled();
            if (inner.Status != TetStatus.Success) return refuse(inner.Error);
            if (Improve && !inner.keep_surface_target_met(inner.Result)) return refuse("more than 1 % of the tets stay below " + KeepSurfacePercentileDegrees.ToString(System.Globalization.CultureInfo.InvariantCulture) + " degrees");
            // the checks of a finished mesh in the scaled frame: sets Result, Fidelity, Targets and Counts (those of the route); false with why null: cancelled
            bool accept(TetMesh3 tets, out string why)
            {
                why = null;
                var volumes = new TetMeshFidelity();
                if (!volumes.MeasureVolumesExactly(tets, solid, cancel_or_null()) || CancelF()) return false;
                var scaled = new TetMesh3();
                foreach (Vector3d p in tets.Vertices) scaled.Vertices.Add(new Vector3d(ExactPoint3.ScaleB(p.x, exponent), ExactPoint3.ScaleB(p.y, exponent), ExactPoint3.ScaleB(p.z, exponent)));
                scaled.Tets.AddRange(tets.Tets); scaled.BoundaryTriangles.AddRange(tets.BoundaryTriangles);
                Result = scaled; Targets = inner.Targets; Counts = inner.Counts;
                Fidelity = TetMeshFidelity.Measure(Result, Mesh, shared);
                // (a MaxWholeDistance that is not set does not overrule the tolerance that is: it allows twice the tolerance, below)
                double? set = whole_distance; List<string> misses;
                if (set == null && LimitOn(MaxWholeDistance)) whole_distance = Math.Max(MaxWholeDistance, SurfaceToleranceMaxFactor * SurfaceTolerance);
                try {
                    if (!Judge()) return false;
                    Fidelity.TakeVolumes(volumes);
                    misses = Misses(Fidelity);
                }
                finally { whole_distance = set; }
                if (misses.Count > 0) why = "the tets do not follow the input: " + string.Join("; ", misses);
                // always, whatever limits are set: the steps before are checked against the joined surface, this against the input as given
                else if (!(Fidelity.SurfaceDistance <= SurfaceToleranceMaxFactor * SurfaceTolerance * diagonal)) why = "a part of the input is more than twice the tolerance away from the tets";
                return why == null;
            }
            if (!accept(inner.Result, out string refusal)) return refusal == null ? cancelled() : refuse(refusal);
            if (FinishSurfaceTolerance && Improve && SliverDihedralDegrees > 0) {
                TetMesh3 first = Result; TetMeshFidelity firstFidelity = Fidelity;
                FinishStartingForTest?.Invoke();
                TetMesh3 finished = inner.FinishOnEnvelope(inner.Result);
                bool dropped() { ResetNotStarted(); Fidelity = null; return cancelled(); }
                if (finished == null) return dropped();
                if (FinishTamperForTest != null) finished = FinishTamperForTest(finished);
                bool better = FinishingIsBetter(inner.Result, finished, KeepSurfacePercentileDegrees);
                if (better && !accept(finished, out string worse)) {
                    if (worse == null) return dropped();
                    better = false;
                }
                if (better) Targets = TetMeshQuality.CheckTargets(Result, SliverDihedralDegrees, MaxRadiusEdgeRatio);
                else { Result = first; Fidelity = firstFidelity; }
                Counts["surface_tolerance_finish"] = better ? 1 : 0;
            }
            Counts["surface_tolerance"] = 1; Counts["surface_tolerance_vertices"] = s.VertexCount;
            Status = TetStatus.Success;
            return true;
        }
    }
}
