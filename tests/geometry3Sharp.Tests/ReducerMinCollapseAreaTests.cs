using System;
using System.Collections.Generic;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// #3108: Reducer must not create a triangle below the degenerate area of NotCleanReason (1e-12 * diagonal^2) that is
    /// smaller than the one it replaces. Fixture: a small stretched icosphere (80 triangles, area/D^2 about 1.5e-12) beside
    /// a large cube; one collapse takes the smallest triangle from 1.64e-12 to 9.1e-13 (the fixture of the issue).
    /// </summary>
    public class ReducerMinCollapseAreaTests
    {
        static DMesh3 Cube(double side)
        {
            var m = new DMesh3();
            Vector3d[] p = { new(0,0,0), new(side,0,0), new(side,side,0), new(0,side,0), new(0,0,side), new(side,0,side), new(side,side,side), new(0,side,side) };
            foreach (var v in p) m.AppendVertex(v);
            int[] t = { 0,2,1, 0,3,2, 4,5,6, 4,6,7, 0,1,5, 0,5,4, 3,7,6, 3,6,2, 0,4,7, 0,7,3, 1,2,6, 1,6,5 };
            for (int i = 0; i < t.Length; i += 3) m.AppendTriangle(t[i], t[i + 1], t[i + 2]);
            return m;
        }

        static DMesh3 IcoSub1(double radius, Vector3d center)
        {
            double phi = (1.0 + Math.Sqrt(5.0)) * 0.5;
            var verts = new List<Vector3d> { new(-1, phi, 0), new(1, phi, 0), new(-1, -phi, 0), new(1, -phi, 0), new(0, -1, phi), new(0, 1, phi),
                new(0, -1, -phi), new(0, 1, -phi), new(phi, 0, -1), new(phi, 0, 1), new(-phi, 0, -1), new(-phi, 0, 1) };
            for (int i = 0; i < verts.Count; i++) verts[i] = verts[i].Normalized;
            int[] f = { 0,11,5, 0,5,1, 0,1,7, 0,7,10, 0,10,11, 1,5,9, 5,11,4, 11,10,2, 10,7,6, 7,1,8, 3,9,4, 3,4,2, 3,2,6, 3,6,8, 3,8,9, 4,9,5, 2,4,11, 6,2,10, 8,6,7, 9,8,1 };
            var cache = new Dictionary<(int, int), int>();
            var next = new List<(int, int, int)>();
            int Mid(int i, int j)
            {
                var key = i < j ? (i, j) : (j, i);
                if (cache.TryGetValue(key, out int idx)) return idx;
                idx = verts.Count; verts.Add((verts[i] + verts[j]).Normalized); cache[key] = idx; return idx;
            }
            for (int i = 0; i < f.Length; i += 3) {
                int a = f[i], b = f[i + 1], c = f[i + 2], ab = Mid(a, b), bc = Mid(b, c), ca = Mid(c, a);
                next.Add((a, ab, ca)); next.Add((b, bc, ab)); next.Add((c, ca, bc)); next.Add((ab, bc, ca));
            }
            var m = new DMesh3();
            foreach (var v in verts) m.AppendVertex(center + v * radius);
            foreach (var (a, b, c) in next) m.AppendTriangle(a, b, c);
            return m;
        }

        // (the random sequence of the issue, 39 trials, the last one counts)
        static DMesh3 Fixture()
        {
            var rng = new Random(12345);
            DMesh3 m = null;
            for (int trial = 0; trial <= 38; trial++) {
                m = Cube(1000.0);
                double r = 0.005 + rng.NextDouble() * 0.015;
                Vector3d c = new(-1.0, -1.0, -1.0);
                DMesh3 small = IcoSub1(r, c);
                foreach (int v in small.VertexIndices()) {
                    Vector3d p = small.GetVertex(v) - c;
                    double sx = 0.6 + rng.NextDouble() * 0.8, sy = 0.6 + rng.NextDouble() * 0.8, sz = 0.6 + rng.NextDouble() * 0.8;
                    small.SetVertex(v, c + new Vector3d(p.x * sx, p.y * sy, p.z * sz));
                }
                var map = new Dictionary<int, int>();
                foreach (int v in small.VertexIndices()) map[v] = m.AppendVertex(small.GetVertex(v));
                foreach (int t in small.TriangleIndices()) { var tri = small.GetTriangle(t); m.AppendTriangle(map[tri.a], map[tri.b], map[tri.c]); }
            }
            return m;
        }

        static Reducer Make(DMesh3 m, double areaRel, double quality = 0.05)
            => new Reducer(m) { PreventSelfIntersections = true, MinCollapseTriangleQuality = quality, MinCollapseTriangleAreaRelative = areaRel };

        static double MinAreaRel(DMesh3 m)
        {
            AxisAlignedBox3d b = m.GetBounds();
            double d2 = (b.Max - b.Min).LengthSquared, mn = double.MaxValue;
            foreach (int t in m.TriangleIndices()) mn = Math.Min(mn, m.GetTriArea(t) / d2);
            return mn;
        }

        [Fact]
        public void Default_IsTheDegenerateAreaOfNotCleanReason()
        {
            Assert.Equal(1e-12, new Reducer(new DMesh3()).MinCollapseTriangleAreaRelative);
        }

        [Fact]
        public void Default_IsTheFloor_WithAndWithoutSelfIntersectionPrevention()
        {
            DMesh3 input = Fixture(); int target = (input.TriangleCount * 3 / 4) & ~1;
            foreach (bool psi in new[] { true, false }) {
                var auto = new DMesh3(input); var floor = new DMesh3(input); var off = new DMesh3(input);
                new Reducer(auto) { PreventSelfIntersections = psi, MinCollapseTriangleQuality = 0.05 }.ReduceToTriangleCount(target);
                new Reducer(floor) { PreventSelfIntersections = psi, MinCollapseTriangleQuality = 0.05, MinCollapseTriangleAreaRelative = 1e-12 }.ReduceToTriangleCount(target);
                new Reducer(off) { PreventSelfIntersections = psi, MinCollapseTriangleQuality = 0.05, MinCollapseTriangleAreaRelative = 0 }.ReduceToTriangleCount(target);
                Assert.Equal("", Invariance.Difference(auto, floor));
                Assert.NotEqual("", Invariance.Difference(floor, off));   // (the fixture does change with the floor, so the two reductions differ)
            }
        }

        [Fact]
        public void Fixture_IsCleanBefore_AndOffReproducesTheIssue()
        {
            DMesh3 input = Fixture();
            Assert.Equal("", MeshRobustRepair.NotCleanReason(input, true));
            DMesh3 off = new DMesh3(input);
            Make(off, 0).ReduceToTriangleCount((input.TriangleCount * 3 / 4 & ~1));
            Assert.Equal("degenerate triangles", MeshRobustRepair.NotCleanReason(off, true));
        }

        [Fact]
        public void Fixture_DefaultStaysCleanAndReachesTheTarget()
        {
            DMesh3 input = Fixture();
            int target = (input.TriangleCount * 3 / 4 & ~1);
            var m = new DMesh3(input);
            new Reducer(m) { PreventSelfIntersections = true, MinCollapseTriangleQuality = 0.05 }.ReduceToTriangleCount(target);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(m, true));
            Assert.True(m.IsClosed());
            Assert.True(m.CheckValidity(false, FailMode.ReturnOnly));
            Assert.Equal(target, m.TriangleCount);
            Assert.True(MinAreaRel(m) >= 1e-12);
        }

        [Fact]
        public void Fixture_AlsoCleanWithoutTheQualityGuard()
        {
            DMesh3 input = Fixture();
            var m = new DMesh3(input);
            Make(m, 1e-12, 0).ReduceToTriangleCount((input.TriangleCount * 3 / 4 & ~1));
            Assert.Equal("", MeshRobustRepair.NotCleanReason(m, true));
        }

        [Fact]
        public void AFloorAboveTheInput_NeverRaisesTheMinimum_ButRefusesNothingThatImproves()
        {
            // floor 1e-9 is above every triangle of the sphere: a collapse is refused only if its new triangle is smaller than the old one
            DMesh3 input = Fixture();
            double before = MinAreaRel(input);
            var m = new DMesh3(input);
            Make(m, 1e-9).ReduceToTriangleCount((input.TriangleCount * 3 / 4 & ~1));
            Assert.True(MinAreaRel(m) >= before * (1 - 1e-12), $"{MinAreaRel(m):E3} < {before:E3}");
        }

        sealed class AreaProbe : Reducer
        {
            public AreaProbe(DMesh3 m, double area) : base(m) { MinCollapseTriangleArea = area; }
            public bool Rejects(Vector3d na, Vector3d nb, Vector3d nc, Vector3d va, Vector3d vb, Vector3d vc)
                => collapse_area_rejects(ref na, ref nb, ref nc, ref va, ref vb, ref vc);
        }

        [Fact]
        public void Rule_RefusesASmallerTriangleBelowTheFloor_AllowsTheOthers()
        {
            var r = new AreaProbe(new DMesh3(), 0.5);   // floor: area 0.5
            Vector3d o = Vector3d.Zero, x = new Vector3d(1, 0, 0), y = new Vector3d(0, 1, 0);
            // old area 0.5 (not below the floor), new 0.125: below the floor and smaller than the old one -> refused
            Assert.True(r.Rejects(o, x * 0.5, y * 0.5, o, x, y));
            // old 0.125, new 0.25 (below the floor, but larger than its predecessor) -> allowed
            Assert.False(r.Rejects(o, x * 0.5, y, o, x * 0.5, y * 0.5));
            // equal -> allowed
            Assert.False(r.Rejects(o, x * 0.5, y * 0.5, o, x * 0.5, y * 0.5));
            // new above the floor -> allowed, whatever the old one
            Assert.False(r.Rejects(o, x, y * 2, o, x * 10, y * 10));
            // a floor of 0 never refuses (the caller does not even ask)
            Assert.False(new AreaProbe(new DMesh3(), 0).Rejects(o, x * 1e-9, y * 1e-9, o, x, y));
            // NaN new area: no refusal
            Assert.False(r.Rejects(o, new Vector3d(double.NaN, 0, 0), y, o, x, y));
        }

        [Fact]
        public void LargeFloor_RefusesCollapses_TargetMissed()
        {
            DMesh3 input = Fixture();
            var off = new DMesh3(input); Make(off, 0).ReduceToTriangleCount(24);
            var on = new DMesh3(input); Make(on, 1e-9).ReduceToTriangleCount(24);
            Assert.True(on.TriangleCount > off.TriangleCount);
        }

        [Fact]
        public void WellShapedMeshAboveTheFloor_IsBitIdentical()
        {
            // a sphere far above 1e-12 of its diagonal: the floor never acts
            var a = IcoSub1(1.0, Vector3d.Zero); var b = new DMesh3(a);
            Make(a, 1e-12).ReduceToTriangleCount(30); Make(b, 0).ReduceToTriangleCount(30);
            Assert.Equal("", Invariance.Difference(a, b));
        }

        [Theory]
        [MemberData(nameof(Frames))]
        public void Fixture_InvariantUnderSimilarityAll(string frame)
        {
            Similarity sim = Similarity.ByName(frame);
            DMesh3 input = Fixture();
            int target = (input.TriangleCount * 3 / 4 & ~1);
            DMesh3 baseline = new DMesh3(input);
            Make(baseline, 1e-12).ReduceToTriangleCount(target);
            DMesh3 t = Invariance.Transformed(input, sim);
            Make(t, 1e-12).ReduceToTriangleCount(target);
            Assert.Equal(target, t.TriangleCount);
            DMesh3 mapped = Invariance.MappedBack(t, sim);
            if (sim.IsExact)
                Assert.Equal("", Invariance.Difference(baseline, mapped));
            else
                Assert.Equal(baseline.TriangleCount, mapped.TriangleCount);
        }

        public static IEnumerable<object[]> Frames()
        {
            foreach (var s in Similarity.All()) yield return new object[] { s.Name };
        }

        [Fact]
        public void RepeatedRuns_AreBitIdentical()
        {
            DMesh3 input = Fixture(); int target = (input.TriangleCount * 3 / 4 & ~1);
            var a = new DMesh3(input); var b = new DMesh3(input);
            Make(a, 1e-12).ReduceToTriangleCount(target); Make(b, 1e-12).ReduceToTriangleCount(target);
            Assert.Equal("", Invariance.Difference(a, b));
        }

        [Fact]
        public void WithoutReferenceNormals_TheFlipPathAlsoHoldsTheFloor()
        {
            DMesh3 input = Fixture();
            var m = new DMesh3(input);
            var r = Make(m, 1e-12); r.PreventFoldOver = false;
            r.ReduceToTriangleCount((input.TriangleCount * 3 / 4 & ~1));
            Assert.Equal("", MeshRobustRepair.NotCleanReason(m, true));
        }

        [Fact]
        public void OtherEntries_ReduceToEdgeLengthAndMaxQuadricError_HoldTheFloor()
        {
            DMesh3 input = Fixture();
            var a = new DMesh3(input);
            new Reducer(a) { PreventSelfIntersections = true, MinCollapseTriangleQuality = 0.05 }.ReduceToMaxQuadricError(1e-3);
            Assert.True(a.TriangleCount < input.TriangleCount);
            Assert.True(MinAreaRel(a) >= 1e-12);
            var b = new DMesh3(input);
            new Reducer(b) { PreventSelfIntersections = true, MinCollapseTriangleQuality = 0.05 }.ReduceToEdgeLength(0.05);
            Assert.True(b.TriangleCount < input.TriangleCount);
            Assert.True(MinAreaRel(b) >= 1e-12);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(a, true));
            Assert.Equal("", MeshRobustRepair.NotCleanReason(b, true));
        }

        [Fact]
        public void OneReducerInstance_SecondRunRecomputesTheFloor()
        {
            // the floor is taken from the mesh at the start of each run (a mesh that was scaled between two runs gets its own)
            var m = Fixture();
            var r = new Reducer(m) { PreventSelfIntersections = true, MinCollapseTriangleQuality = 0.05 };
            r.ReduceToTriangleCount(80);
            foreach (int v in m.VertexIndices()) m.SetVertex(v, m.GetVertex(v) * 1e-3);
            r.ReduceToTriangleCount(70);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(m, true));
            Assert.True(MinAreaRel(m) >= 1e-12);
        }

        [Fact]
        public void PartitionedReducer_WithTheFloor_IsDeterministicOverThreads()
        {
            DMesh3 input = Fixture();
            Action<Reducer> cfg = r => { r.PreventSelfIntersections = true; r.MinCollapseTriangleQuality = 0.05; };
            DMesh3 s1 = new PartitionedReducer() { MaxThreads = 1, MinTriangles = 0, Configure = cfg }.Reduce(new DMesh3(input), 1e-4);
            DMesh3 s2 = new PartitionedReducer() { MaxThreads = 2, MinTriangles = 0, Configure = cfg }.Reduce(new DMesh3(input), 1e-4);
            Assert.Equal("", Invariance.Difference(s1, s2));
            Assert.True(s1.TriangleCount > 0 && s1.TriangleCount < input.TriangleCount);
            Assert.True(MinAreaRel(s1) >= 1e-12, $"{MinAreaRel(s1):E3}");
        }
    }
}
