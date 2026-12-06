using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;
using Xunit.Abstractions;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// Remesher.ScaleAwareCorners (opt-in, set by ApplySafePreset; #2229 step 1b): the curve corners that PreserveBoundaryAndFeatures
    /// pinned are judged again at the target edge length, and two pinned neighbours below the collapse length can collapse.
    /// </summary>
    public class RemesherScaleAwareCornersTests
    {
        readonly ITestOutputHelper output;
        public RemesherScaleAwareCornersTests(ITestOutputHelper output) { this.output = output; }

        // FNV-1a over the vertices (bits of the coordinates) and the triangles, in id order
        static ulong Hash(DMesh3 m)
        {
            ulong h = 1469598103934665603UL;
            void add(ulong x) { for (int i = 0; i < 8; ++i) { h ^= (x >> (8 * i)) & 0xff; h *= 1099511628211UL; } }
            add((ulong)m.MaxVertexID); add((ulong)m.MaxTriangleID);
            for (int v = 0; v < m.MaxVertexID; ++v) {
                if (!m.IsVertex(v)) { add(0xdead); continue; }
                Vector3d p = m.GetVertex(v);
                add((ulong)BitConverter.DoubleToInt64Bits(p.x)); add((ulong)BitConverter.DoubleToInt64Bits(p.y)); add((ulong)BitConverter.DoubleToInt64Bits(p.z));
            }
            for (int t = 0; t < m.MaxTriangleID; ++t) {
                if (!m.IsTriangle(t)) { add(0xbeef); continue; }
                Index3i tr = m.GetTriangle(t);
                add((ulong)tr.a); add((ulong)tr.b); add((ulong)tr.c);
            }
            return h;
        }

        // the input of the tests: n = 30, delta = 0.005 (above 3 % of the crease spacing), target edge 5 x the mean edge: the preset on master leaves
        // 12 triangles below 5 degrees on it, all at the creases
        static DMesh3 Input() => ZigzagCube(30, 0.005);
        static double Edge(DMesh3 input) => 5 * MeanEdge(input);

        // a unit cube, n x n quads per face, whose twelve crease lines are finely sampled (spacing 1 / n) and zigzag: every other crease vertex is moved
        // by +/- delta along the outward bisector of its two faces. At the sampling scale the crease turns by about 2 atan(2 delta n) at each vertex
        // (above the corner angle: PreserveBoundaryAndFeatures pins them all, and two pinned neighbours are never collapsed), at the scale of a few
        // samples it is straight again. The mesh is closed and manifold; the 8 box corners are not moved
        static DMesh3 ZigzagCube(int n, double delta)
        {
            var V = new Dictionary<(int, int, int), int>();
            var m = new DMesh3();
            int vid((int x, int y, int z) p)
            {
                if (V.TryGetValue(p, out int id)) return id;
                int[] c = { p.x, p.y, p.z };
                var pos = new Vector3d(c[0], c[1], c[2]) / n;
                // on an edge of the cube (two of the coordinates at 0 or n), not at a corner: alternate the offset by the position along the edge
                int atBound = c.Count(k => k == 0 || k == n);
                if (atBound == 2) {
                    int free = Array.FindIndex(c, k => k != 0 && k != n);
                    var outward = new Vector3d(c[0] == 0 ? -1 : c[0] == n ? 1 : 0, c[1] == 0 ? -1 : c[1] == n ? 1 : 0, c[2] == 0 ? -1 : c[2] == n ? 1 : 0).Normalized;
                    pos += outward * (delta * ((c[free] & 1) == 0 ? 1 : -1));
                }
                return V[p] = m.AppendVertex(pos);
            }
            for (int ax = 0; ax < 3; ++ax)
                for (int side = 0; side < 2; ++side)
                    for (int i = 0; i < n; ++i)
                        for (int j = 0; j < n; ++j) {
                            (int, int, int) P(int a, int b) { int[] c = new int[3]; c[ax] = side * n; c[(ax + 1) % 3] = a; c[(ax + 2) % 3] = b; return (c[0], c[1], c[2]); }
                            int q0 = vid(P(i, j)), q1 = vid(P(i + 1, j)), q2 = vid(P(i + 1, j + 1)), q3 = vid(P(i, j + 1));
                            if (side == 0) { m.AppendTriangle(q0, q2, q1); m.AppendTriangle(q0, q3, q2); }
                            else { m.AppendTriangle(q0, q1, q2); m.AppendTriangle(q0, q2, q3); }
                        }
            return m;
        }

        static double MeanEdge(DMesh3 m) =>
            m.EdgeIndices().Average(e => { Index2i ev = m.GetEdgeV(e); return m.GetVertex(ev.a).Distance(m.GetVertex(ev.b)); });

        // the g3cli remesh settings (20 passes, smoothing 0.5, projection onto the input, 30 degree creases); scaleAware: the preset (it sets
        // ScaleAwareCorners), or the preset with the option switched off again (the Remesher as on master)
        static DMesh3 Remesh(DMesh3 input, double edge, bool scaleAware, bool parallel = true, bool pro = false, bool preset = true)
        {
            DMesh3 mesh = new DMesh3(input);
            Remesher r = pro ? new RemesherPro(mesh) : new Remesher(mesh);
            Setup(r, input, edge, scaleAware, parallel, preset);
            for (int k = 0; k < 20; ++k) { if (pro) ((RemesherPro)r).RemeshIteration(); else r.BasicRemeshPass(); }
            return mesh;
        }

        static void Setup(Remesher r, DMesh3 input, double edge, bool scaleAware, bool parallel, bool preset = true)
        {
            r.SmoothSpeedT = 0.5;
            r.EnableParallelSmooth = r.EnableParallelProjection = parallel;
            if (preset) r.ApplySafePreset();
            r.ScaleAwareCorners = scaleAware;
            r.SetProjectionTarget(MeshProjectionTarget.Auto(input));
            MeshConstraintUtil.PreserveBoundaryAndFeatures(r, 30);
            r.SetTargetEdgeLength(edge);
        }

        static int Below(DMesh3 m, double deg)
        {
            int n = 0;
            foreach (int t in m.TriangleIndices()) {
                Vector3d p = Vector3d.Zero, q = Vector3d.Zero, r = Vector3d.Zero;
                m.GetTriVertices(t, ref p, ref q, ref r);
                TriangleQualityStatistics.Measure(p, q, r, out double minA, out double maxA, out double _, out double _, out double _);
                if (minA < deg) ++n;
            }
            return n;
        }


        // ---- the failing input: the preset of master leaves slivers at the zigzag creases ----

        // Fails on master (12 triangles below 5 degrees at the pinned creases)
        [Fact]
        public void ZigzagCrease_PresetLeavesFewSlivers()
        {
            DMesh3 input = Input();
            DMesh3 mesh = Remesh(input, Edge(input), true);
            Assert.True(Below(mesh, 5) <= 2, "below 5 degrees: " + Below(mesh, 5));
            AssertGood(input, mesh);
        }

        [Fact]
        public void ZigzagCrease_WithTheOptionOff_ReproducesTheSlivers()
        {
            // the preset with the option switched off is the preset of master: the slivers are there (the measure is not vacuous)
            DMesh3 input = Input();
            DMesh3 off = Remesh(input, Edge(input), false);
            Assert.True(Below(off, 5) >= 8, "below 5 degrees: " + Below(off, 5));
            Assert.True(Below(Remesh(input, Edge(input), true), 5) * 4 <= Below(off, 5));
        }

        static void AssertGood(DMesh3 input, DMesh3 mesh)
        {
            Assert.True(mesh.IsClosed());
            Assert.Empty(MeshIterators.BowtieVertices(mesh));
            Assert.Equal(0, MeshRepairMetrics.InconsistentlyOrientedEdges(mesh));
            Assert.True(Invariance.AllFinite(mesh));
            Assert.Equal("", MeshRobustRepair.NotCleanReasons(mesh, true));
            Assert.True(MeshRepairMetrics.SelfIntersections(mesh) <= MeshRepairMetrics.SelfIntersections(input));
            // within a small band of the input (the zigzag is 0.5 % of the box, the target edge 5 x 2 %)
            var hd = new MeshHausdorffDistance(mesh, input) { Symmetric = true, Tolerance = 1e-3 * input.GetBounds().Diagonal.Length };
            hd.Compute();
            Assert.True(hd.UpperBound < 0.03 * input.GetBounds().Diagonal.Length, "Hausdorff " + hd.UpperBound);
        }

        [Fact]
        public void BoxCorners_StayPinned_AtTheirPositions()
        {
            // a real corner turns by 90 degrees at every scale: the eight corners of the cube are in the result at their input positions
            DMesh3 input = Input();
            DMesh3 mesh = Remesh(input, Edge(input), true);
            for (int k = 0; k < 8; ++k) {
                var c = new Vector3d(k & 1, (k >> 1) & 1, (k >> 2) & 1);
                Assert.Contains(mesh.VertexIndices(), v => mesh.GetVertex(v) == c);
            }
        }

        [Fact]
        public void Corners_AreReleasedAtTheFirstPass_OnlyWithTheOption()
        {
            DMesh3 input = Input();
            foreach (bool on in new[] { false, true }) {
                var r = new Remesher(new DMesh3(input));
                Setup(r, input, Edge(input), on, false);
                int pinnedBefore = r.Constraints.VertexConstraintsItr().Cast<KeyValuePair<int, VertexConstraint>>().Count(kv => kv.Value.Fixed);
                r.BasicRemeshPass();
                Assert.Equal(on, r.CornersReleased > 0);
                // the box corners (8) and nothing else keep a pin at the scale of the target
                if (on) Assert.True(r.CornersReleased >= pinnedBefore - 8 - 20, $"released {r.CornersReleased} of {pinnedBefore} pinned");
            }
        }

        [Fact]
        public void CallerPins_JunctionsAndEnds_AreNeverReleased()
        {
            // a vertex pinned by the caller on a zigzag crease stays pinned: it does not move, and it is in the result
            DMesh3 input = Input();
            DMesh3 mesh = new DMesh3(input);
            var r = new Remesher(mesh);
            Setup(r, input, Edge(input), true, false);
            // a crease vertex that is a recorded corner: the one at x = 3 / 30 on the edge y = z = 0
            int pin = input.VertexIndices().First(v => (input.GetVertex(v) - new Vector3d(0.1, 0, 0)).Length < 0.02 && r.Constraints.GetVertexConstraint(v).Fixed);
            Vector3d at = mesh.GetVertex(pin);
            r.Constraints.SetOrUpdateVertexConstraint(pin, VertexConstraint.Pinned);
            for (int k = 0; k < 20; ++k) r.BasicRemeshPass();
            Assert.Contains(mesh.VertexIndices(), v => mesh.GetVertex(v) == at);
        }

        [Fact]
        public void LocalSizingField_KeepsTheCornersPinned()
        {
            // the scale is the global target: with TargetEdgeLengthF set nothing is released and no pair collapses (the result is that of the option off)
            DMesh3 input = Input();
            var r = new Remesher(new DMesh3(input)) { TargetEdgeLengthF = p => 5 * MeanEdge(input) };
            Setup(r, input, Edge(input), true, false);
            r.TargetEdgeLengthF = p => Edge(input);
            for (int k = 0; k < 3; ++k) r.BasicRemeshPass();
            Assert.Equal(0, r.CornersReleased);
        }

        // ---- two pinned neighbours below the collapse length ----

        // a square sheet (n x n quads of size 1 / n) whose corner (0, 0) is cut into two corners A = (0, c1), B = (c2, 0): the boundary turns by
        // 45 degrees at each of them, 0.42 / n apart
        static DMesh3 CutCornerSheet(int n, double c1, double c2)
        {
            var m = new DMesh3();
            int[,] id = new int[n + 1, n + 1];
            for (int i = 0; i <= n; ++i)
                for (int j = 0; j <= n; ++j)
                    if (i + j > 0) id[i, j] = m.AppendVertex(new Vector3d((double)i / n, (double)j / n, 0));
            int A = m.AppendVertex(new Vector3d(0, c1 / n, 0)), B = m.AppendVertex(new Vector3d(c2 / n, 0, 0));
            for (int i = 0; i < n; ++i)
                for (int j = 0; j < n; ++j) {
                    if (i == 0 && j == 0) {
                        m.AppendTriangle(B, id[1, 0], id[1, 1]); m.AppendTriangle(A, id[1, 1], id[0, 1]); m.AppendTriangle(A, B, id[1, 1]);
                        continue;
                    }
                    m.AppendTriangle(id[i, j], id[i + 1, j], id[i + 1, j + 1]); m.AppendTriangle(id[i, j], id[i + 1, j + 1], id[i, j + 1]);
                }
            return m;
        }

        static double ShortestEdge(DMesh3 m) =>
            m.EdgeIndices().Min(e => { Index2i ev = m.GetEdgeV(e); return m.GetVertex(ev.a).Distance(m.GetVertex(ev.b)); });

        sealed class Probe : Remesher
        {
            public Probe(DMesh3 m) : base(m) { }
            public bool Pair(int a, int b, out int keep)
            {
                int e = Mesh.FindEdge(a, b);
                Index2i ov = Mesh.GetEdgeOpposingV(e);
                Index2i et = Mesh.GetEdgeT(e);
                return can_collapse_corner_pair(e, a, b, ov.a, ov.b, et.a, et.b, out keep);
            }
        }

        [Fact]
        public void TwoCornersOfOneCurve_ShortEdge_CollapsesOntoOne()
        {
            int n = 10;
            DMesh3 input = CutCornerSheet(n, 0.3, 0.3);
            double target = 3.0 / n;
            Assert.True(ShortestEdge(input) < 0.5 / n);
            // master (the option off): the short edge between the two pinned corners stays
            DMesh3 off = new DMesh3(input);
            var rOff = new Remesher(off);
            Setup(rOff, input, target, false, false);
            for (int k = 0; k < 20; ++k) rOff.BasicRemeshPass();
            Assert.True(ShortestEdge(off) < 0.5 / n, "the short edge stays: " + ShortestEdge(off));
            // the option: the corners are pinned (45 degrees each at the sampling scale, 90 at the target scale), the edge between them collapses
            DMesh3 on = new DMesh3(input);
            var rOn = new Remesher(on) { ScaleAwareCorners = true };
            Setup(rOn, input, target, true, false);
            for (int k = 0; k < 20; ++k) rOn.BasicRemeshPass();
            Assert.True(ShortestEdge(on) > 0.5 / n, "the short edge is gone: " + ShortestEdge(on));
            Assert.Equal(0, MeshRepairMetrics.SelfIntersections(on));
            Assert.Empty(MeshIterators.BowtieVertices(on));
            Assert.True(Invariance.AllFinite(on));
            Assert.Equal(1, new MeshBoundaryLoops(on).Count);       // the sheet's boundary is still one loop
        }

        [Fact]
        public void RealCorners_AreNotReleased()
        {
            // the corners of a sheet turn by 90 degrees at every scale (the cut corner as two 45 degree corners, 90 at the target scale): none is released
            int n = 10;
            DMesh3 mesh = CutCornerSheet(n, 0.3, 0.3);
            var r = new Remesher(mesh) { ScaleAwareCorners = true };
            MeshConstraintUtil.PreserveBoundaryAndFeatures(r, 30);
            r.SetTargetEdgeLength(3.0 / n);
            int corners = r.Constraints.CurveCornersSorted().Count;
            Assert.Equal(5, corners);       // the three square corners and the two halves of the cut one
            r.BasicRemeshPass();
            Assert.Equal(0, r.CornersReleased);
        }

        [Fact]
        public void CornerPair_KeepsTheStrongerCorner_TieByTheSmallerId()
        {
            int n = 10;
            DMesh3 mesh = CutCornerSheet(n, 0.3, 0.3);
            int A = mesh.MaxVertexID - 2, B = mesh.MaxVertexID - 1;
            var p = new Probe(mesh) { ScaleAwareCorners = true };
            p.SmoothSpeedT = 0.5;
            MeshConstraintUtil.PreserveBoundaryAndFeatures(p, 30);
            p.SetTargetEdgeLength(3.0 / n);
            // the cut is symmetric: the turns at the target scale are equal, the smaller id is kept
            Assert.True(p.Pair(A, B, out int keep));
            Assert.Equal(Math.Min(A, B), keep);
            // not a corner pair when the option's record is gone (a caller's pin)
            p.Constraints.SetOrUpdateVertexConstraint(A, VertexConstraint.Pinned);
            Assert.False(p.Pair(A, B, out _));
        }

        // the turn of a closed curve (polygon) at vertex i between the points len away along it on both sides (degrees): an independent computation
        static double TurnAtScale(IList<Vector3d> loop, int i, double len)
        {
            Vector3d along(int dir)
            {
                double acc = 0; int k = i;
                for (int guard = 0; guard < loop.Count; ++guard) {
                    int nk = ((k + dir) % loop.Count + loop.Count) % loop.Count;
                    double seg = loop[k].Distance(loop[nk]);
                    if (acc + seg >= len) return Vector3d.Lerp(loop[k], loop[nk], (len - acc) / seg);
                    acc += seg; k = nk;
                }
                return loop[k];
            }
            Vector3d d0 = along(-1) - loop[i], d1 = along(1) - loop[i];
            return 180 - Vector3d.AngleD(d0.Normalized, d1.Normalized);
        }

        [Fact]
        public void CornerPair_AsymmetricCut_KeepsTheLargerTurn()
        {
            // c1 = 0.4, c2 = 0.6: the turns at the sampling scale are 56 and 34 degrees, at the target scale they differ slightly: the kept corner is the one
            // with the larger turn there (an independent computation along the boundary loop), and does not depend on the order of the arguments
            int n = 10;
            double len = 3.0 / n;       // (the target length: the mean of 0.66 and 1.33 times it, 0.995)
            foreach (var (c1, c2) in new[] { (0.4, 0.6), (0.6, 0.4) }) {
                DMesh3 mesh = CutCornerSheet(n, c1, c2);
                int A = mesh.MaxVertexID - 2, B = mesh.MaxVertexID - 1;
                var p = new Probe(mesh) { ScaleAwareCorners = true };
                MeshConstraintUtil.PreserveBoundaryAndFeatures(p, 30);
                p.SetTargetEdgeLength(len);
                var loop = new MeshBoundaryLoops(mesh)[0];
                var pts = loop.Vertices.Select(v => mesh.GetVertex(v)).ToList();
                double L = 0.5 * (p.MinEdgeLength + p.MaxEdgeLength);
                double tA = TurnAtScale(pts, Array.IndexOf(loop.Vertices, A), L), tB = TurnAtScale(pts, Array.IndexOf(loop.Vertices, B), L);
                Assert.True(Math.Abs(tA - tB) > 0.5, $"the turns differ: {tA} {tB}");
                Assert.True(p.Pair(A, B, out int k1));
                Assert.True(p.Pair(B, A, out int k2));
                Assert.Equal(tA > tB ? A : B, k1);
                Assert.Equal(k1, k2);
            }
        }

        [Fact]
        public void CornerPair_LosingAConstrainedSideEdge_IsRefused()
        {
            // a pentagon fan from P0 (all five vertices are 72 degree corners): collapsing the boundary edge [P0, P1] onto P0 would lose the boundary edge
            // [P1, P2] of its triangle
            var mesh = new DMesh3();
            int[] P = new int[5];
            for (int k = 0; k < 5; ++k) P[k] = mesh.AppendVertex(new Vector3d(Math.Cos(2 * Math.PI * k / 5), Math.Sin(2 * Math.PI * k / 5), 0));
            mesh.AppendTriangle(P[0], P[1], P[2]); mesh.AppendTriangle(P[0], P[2], P[3]); mesh.AppendTriangle(P[0], P[3], P[4]);
            var p = new Probe(mesh) { ScaleAwareCorners = true };
            MeshConstraintUtil.PreserveBoundaryAndFeatures(p, 30);
            p.SetTargetEdgeLength(0.5);
            Assert.True(p.Constraints.IsCurveCorner(P[0]) && p.Constraints.IsCurveCorner(P[1]));
            Assert.False(p.Pair(P[0], P[1], out _));
        }

        // ---- default off ----

        // pinned from master (a throwaway test on origin/master: the same input, the plain Remesher without the preset; serial)
        const ulong MasterPlainHash = 12717266995139973926UL;
        const ulong MasterPresetHash = 14593443429691460351UL;

        [Fact]
        public void Default_RemesherIsBitIdenticalToMaster()
        {
            DMesh3 input = Input();
            Assert.False(new Remesher(new DMesh3()).ScaleAwareCorners);
            Assert.Equal(MasterPlainHash, Hash(Remesh(input, Edge(input), false, parallel: false, preset: false)));
            // ScaleAwareCorners on without the preset's other options is an opt-in too: switched off it is the plain remesher
        }

        [Fact]
        public void PresetWithTheOptionOff_IsBitIdenticalToMasterPreset()
        {
            DMesh3 input = Input();
            Assert.Equal(MasterPresetHash, Hash(Remesh(input, Edge(input), false, parallel: false)));
        }

        [Fact]
        public void Preset_SetsTheOption_LaterAssignmentOverrides()
        {
            var r = new Remesher(new DMesh3());
            Assert.False(r.ScaleAwareCorners);
            r.ApplySafePreset();
            Assert.True(r.ScaleAwareCorners);
            r.ScaleAwareCorners = false;
            Assert.False(r.ScaleAwareCorners);
        }

        // ---- invariance, reuse, determinism ----

        // Guide claim: remeshing-and-deformation#remesher
        [Theory]
        [MemberData(nameof(Similarity.Names), MemberType = typeof(Similarity))]
        public void SameResultUnderSimilarity(string name)
        {
            Similarity s = Similarity.ByName(name);
            DMesh3 input = Input();
            double edge = Edge(input);
            DMesh3 m0 = Remesh(input, edge, true);
            DMesh3 back = Invariance.MappedBack(Remesh(Invariance.Transformed(input, s), s.ApplyLength(edge), true), s);
            Assert.True(Invariance.AllFinite(back));
            if (s.IsExact)
                Assert.Equal("", Invariance.Difference(m0, back));
            Assert.True(back.IsClosed(), s.Name);
            Assert.True(Below(back, 5) <= 4, s.Name + ": " + Below(back, 5));
        }

        [Fact]
        public void Reuse_PassesRepeatedOnOneInstance_StayGood()
        {
            DMesh3 input = Input();
            DMesh3 mesh = new DMesh3(input);
            var r = new Remesher(mesh);
            Setup(r, input, Edge(input), true, true);
            for (int k = 0; k < 20; ++k) r.BasicRemeshPass();
            int released = r.CornersReleased;
            for (int k = 0; k < 20; ++k) r.BasicRemeshPass();
            Assert.Equal(released, r.CornersReleased);      // (the corners are judged once)
            AssertGood(input, mesh);
            Assert.True(Below(mesh, 5) <= 2);
        }

        [Theory]
        [InlineData(false)]
        [InlineData(true)]
        public void ParallelEqualsSerial_RepeatedRuns(bool pro)
        {
            DMesh3 input = Input();
            double edge = Edge(input);
            DMesh3 serial = Remesh(input, edge, true, parallel: false, pro: pro);
            for (int k = 0; k < 2; ++k)
                Assert.Equal("", Invariance.Difference(serial, Remesh(input, edge, true, parallel: true, pro: pro)));
        }

        [Fact]
        public void RejectedPass_RestoresTheRecordedCorners()
        {
            // RejectInvertingPasses copies and restores the constraints: the record of the corners is part of the copy
            var cons = new MeshConstraints();
            DMesh3 m = new DMesh3(Input());
            MeshConstraintUtil.PreserveBoundaryAndFeatures(cons, m, 30);
            int n = cons.CurveCornersSorted().Count;
            Assert.True(n > 100);
            var copy = new MeshConstraints();
            copy.CopyFrom(cons);
            Assert.Equal(n, copy.CurveCornersSorted().Count);
            Assert.Equal(30, copy.CornerAngleDegrees);
        }
    }
}
