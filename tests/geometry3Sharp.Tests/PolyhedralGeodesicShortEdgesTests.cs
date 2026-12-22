using System;
using System.Linq;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary> PolyhedralGeodesicDistance.MergeShortEdges (#3306) </summary>
    public class PolyhedralGeodesicShortEdgesTests
    {
        static DMesh3 Grid(double[] xs, double[] ys)
        {
            var m = new DMesh3();
            foreach (double y in ys) foreach (double x in xs) m.AppendVertex(new Vector3d(x, y, 0));
            for (int j = 0; j < ys.Length - 1; ++j)
                for (int i = 0; i < xs.Length - 1; ++i) {
                    int a = j * xs.Length + i, b = a + 1, c = a + xs.Length, d = c + 1;
                    m.AppendTriangle(a, b, d); m.AppendTriangle(a, d, c);
                }
            return m;
        }

        // a flat sheet with a chain of 30 needle columns
        static DMesh3 NeedleSheet()
        {
            var xs = new[] { 0.0, 1 }.Concat(Enumerable.Range(1, 30).Select(k => 1 + k * 1e-14)).Concat(new[] { 2.0, 3 }).ToArray();
            return Grid(xs, new[] { 0.0, 1, 2, 3 });
        }

        static void AssertNoThinTriangleOrShortEdge(DMesh3 m, double h)
        {
            foreach (int e in m.EdgeIndices()) { Index2i v = m.GetEdgeV(e); Assert.True((m.GetVertex(v.a) - m.GetVertex(v.b)).Length > h); }
            foreach (int t in m.TriangleIndices()) {
                Index3i tri = m.GetTriangle(t);
                Vector3d a = m.GetVertex(tri.a), b = m.GetVertex(tri.b), c = m.GetVertex(tri.c);
                double longest = Math.Max((b - a).Length, Math.Max((c - b).Length, (a - c).Length));
                Assert.True((b - a).Cross(c - a).Length > h * longest);
            }
        }

        [Fact]
        public void Needles_AreMerged_AndEveryDistanceIsRight()
        {
            DMesh3 m = NeedleSheet();
            int vertices = m.VertexCount, triangles = m.TriangleCount;
            DMesh3 copy = PolyhedralGeodesicDistance.MergeShortEdges(m, 1e-6, out int[] map, out double shift);
            Assert.Equal(vertices, m.VertexCount);
            Assert.Equal(triangles, m.TriangleCount);
            Assert.True(copy.CheckValidity(false, FailMode.ReturnOnly));
            AssertNoThinTriangleOrShortEdge(copy, 1e-6);
            Assert.True(shift > 0 && shift < 1e-12, $"{shift}");
            var g = new PolyhedralGeodesicDistance(copy);
            foreach (int s in m.VertexIndices().Where(v => v % 17 == 0)) {
                Assert.Equal(PolyhedralGeodesicStatus.Ok, g.Compute(new[] { map[s] }));
                foreach (int v in m.VertexIndices()) {
                    double d = (m.GetVertex(v) - m.GetVertex(s)).Length;
                    Assert.True(Math.Abs(g.Distance[map[v]] - d) <= 1e-9, $"source {s}, vertex {v}: {g.Distance[map[v]]} instead of {d}");
                }
            }
        }

        static DMesh3 FlatMesh()
        {
            var m = new DMesh3();
            m.AppendVertex(new Vector3d(0, 0, 0)); m.AppendVertex(new Vector3d(2, 0, 0)); m.AppendVertex(new Vector3d(1, 1e-12, 0));
            m.AppendVertex(new Vector3d(1, -1, 0)); m.AppendVertex(new Vector3d(1, 1, 0));
            m.AppendTriangle(2, 0, 1); m.AppendTriangle(1, 0, 3); m.AppendTriangle(0, 2, 4); m.AppendTriangle(2, 1, 4);
            return m;
        }

        // a triangle with three long edges and no height: its longest edge is flipped, the surface stays
        [Fact]
        public void FlatTriangle_IsFlippedAway()
        {
            DMesh3 m = FlatMesh();
            DMesh3 copy = PolyhedralGeodesicDistance.MergeShortEdges(m, 1e-6, out int[] map, out double shift);
            Assert.True(copy.CheckValidity(false, FailMode.ReturnOnly));
            AssertNoThinTriangleOrShortEdge(copy, 1e-6);
            Assert.Equal(m.TriangleCount, copy.TriangleCount);
            Assert.Equal(Enumerable.Range(0, 5), map);
            Assert.Equal(1e-6, shift);
            Assert.True(copy.FindEdge(2, 3) >= 0);
        }

        [Fact]
        public void NothingShort_NothingChanges()
        {
            DMesh3 m = Grid(new[] { 0.0, 1, 2 }, new[] { 0.0, 1, 2 });
            DMesh3 copy = PolyhedralGeodesicDistance.MergeShortEdges(m, 1e-6, out int[] map, out double shift);
            Assert.Equal(0.0, shift);
            Assert.Equal(m.VertexIndices(), map);
            Assert.Equal(m.TriangleIndices().Select(m.GetTriangle), copy.TriangleIndices().Select(copy.GetTriangle));
        }

        [Fact]
        public void BadArguments_Throw()
        {
            Assert.Throws<ArgumentNullException>(() => PolyhedralGeodesicDistance.MergeShortEdges(null, 1, out _, out _));
            foreach (double h in new[] { -1.0, double.NaN, double.PositiveInfinity })
                Assert.Throws<ArgumentOutOfRangeException>(() => PolyhedralGeodesicDistance.MergeShortEdges(new DMesh3(), h, out _, out _));
        }

        // random tubes with rings crowded in places: what Compute accepts stays acceptable, the surface moves by at most maxShift <= 2 maxLength
        [Fact]
        public void RandomTubes_StayUsable()
        {
            var rnd = new Random(3306);
            int accepted = 0, changed = 0;
            for (int it = 0; it < 300; ++it) {
                int n = rnd.Next(3, 6), rings = rnd.Next(3, 7);
                var m = new DMesh3();
                double z = 0;
                for (int r = 0; r < rings; ++r) {
                    z += rnd.Next(2) == 0 ? 0.001 + 0.03 * rnd.NextDouble() : 0.3;
                    for (int i = 0; i < n; ++i) m.AppendVertex(new Vector3d(0.03 * Math.Cos(2 * Math.PI * i / n), 0.03 * Math.Sin(2 * Math.PI * i / n), z + 0.02 * rnd.NextDouble()));
                }
                for (int r = 0; r + 1 < rings; ++r)
                    for (int i = 0; i < n; ++i) {
                        int a = r * n + i, b = r * n + (i + 1) % n;
                        m.AppendTriangle(a, b, b + n); m.AppendTriangle(a, b + n, a + n);
                    }
                if (new PolyhedralGeodesicDistance(m).Compute(new[] { 0 }) != PolyhedralGeodesicStatus.Ok) continue;
                ++accepted;
                DMesh3 copy = PolyhedralGeodesicDistance.MergeShortEdges(m, 0.05, out int[] map, out double shift);
                Assert.True(copy.CheckValidity(false, FailMode.ReturnOnly));
                Assert.True(shift <= 0.1);
                if (copy.TriangleCount != m.TriangleCount) ++changed;
                Assert.All(m.VertexIndices(), v => Assert.True(copy.IsVertex(map[v])));
                Assert.Equal(PolyhedralGeodesicStatus.Ok, new PolyhedralGeodesicDistance(copy).Compute(new[] { map[0] }));
            }
            Assert.True(accepted >= 250 && changed >= 150, $"accepted {accepted}, changed {changed}");
        }

        // a long narrow strip: vertices are not passed along farther than maxLength
        [Fact]
        public void Chain_MovesNoVertexFartherThanMaxLength()
        {
            var m = new DMesh3();
            const int k = 200;
            const double h = 1e-3;
            for (int i = k; i >= 0; --i) { m.AppendVertex(new Vector3d(0.9 * h * i, 0, 0)); m.AppendVertex(new Vector3d(0.9 * h * i, 0.9 * h, 0)); }
            for (int i = 0; i < k; ++i) { int a = 2 * i; m.AppendTriangle(a, a + 1, a + 3); m.AppendTriangle(a, a + 3, a + 2); }
            DMesh3 copy = PolyhedralGeodesicDistance.MergeShortEdges(m, h, out int[] map, out double shift);
            Assert.True(shift > 0 && shift <= 2 * h, $"{shift / h}");
            foreach (int v in m.VertexIndices()) Assert.True((m.GetVertex(v) - copy.GetVertex(map[v])).Length <= h);
            Assert.True(copy.VertexCount < m.VertexCount);
        }

        [Fact]
        public void EdgeOfExactlyMaxLength_IsCollapsed_AndUnusedIdsMapToMinusOne()
        {
            DMesh3 m = Grid(new[] { 0.0, 1, 2, 3 }, new[] { 0.0, 1, 2, 3 });
            m.AppendVertex(new Vector3d(9, 9, 9));
            int gone = m.AppendVertex(new Vector3d(8, 8, 8));
            m.AppendVertex(new Vector3d(7, 7, 7));
            m.RemoveVertex(gone);
            DMesh3 copy = PolyhedralGeodesicDistance.MergeShortEdges(m, 1, out int[] map, out _);
            Assert.True(copy.TriangleCount < m.TriangleCount);
            Assert.Equal(-1, map[gone]);
        }

        [Theory]
        [InlineData(-300)]
        [InlineData(300)]
        public void FlipsAlikeAtAnyScale(int exponent)
        {
            double k = Math.Pow(2, exponent);
            foreach (bool flat in new[] { true, false }) {
                DMesh3 m = flat ? FlatMesh() : Grid(new[] { 0.0, 1, 2 }, new[] { 0.0, 1, 2 }), mb = new DMesh3(m);
                foreach (int v in mb.VertexIndices()) mb.SetVertex(v, mb.GetVertex(v) * k);
                DMesh3 a = PolyhedralGeodesicDistance.MergeShortEdges(m, 1e-6, out _, out double sa);
                DMesh3 b = PolyhedralGeodesicDistance.MergeShortEdges(mb, 1e-6 * k, out _, out double sb);
                Assert.Equal(a.TriangleIndices().Select(a.GetTriangle), b.TriangleIndices().Select(b.GetTriangle));
                Assert.Equal(sa * k, sb);
            }
        }

        // collapsing 3 onto 0 would leave the triangle (0, 1, 2) without area: the other end goes instead
        [Fact]
        public void CollapseThatLeavesNoArea_KeepsTheOtherEnd()
        {
            var m = new DMesh3();
            m.AppendVertex(new Vector3d(0, 0, 0)); m.AppendVertex(new Vector3d(1, 0, 0)); m.AppendVertex(new Vector3d(2, 0, 0));
            m.AppendVertex(new Vector3d(0, 1e-3, 0));
            m.AppendTriangle(0, 1, 3); m.AppendTriangle(3, 1, 2);
            DMesh3 copy = PolyhedralGeodesicDistance.MergeShortEdges(m, 1e-2, out int[] map, out _);
            Assert.Equal(1, copy.TriangleCount);
            Assert.Equal(3, map[0]);
            Assert.Equal(PolyhedralGeodesicStatus.Ok, new PolyhedralGeodesicDistance(copy).Compute(new[] { 3 }));
        }

        // the flat triangle (0, 4, 3) lies along an edge of the triangle that the first flip replaces: it is left, so the changes do not add up
        [Fact]
        public void TriangleMadeByAFlip_IsNotFlippedAgain()
        {
            var m = new DMesh3();
            m.AppendVertex(new Vector3d(0, 0, 0)); m.AppendVertex(new Vector3d(2, 0, 0)); m.AppendVertex(new Vector3d(1, 1e-12, 0));
            m.AppendVertex(new Vector3d(1, -1, 0)); m.AppendVertex(new Vector3d(0.5 - 1e-12, -0.5, 0));
            m.AppendTriangle(0, 1, 2); m.AppendTriangle(1, 0, 3); m.AppendTriangle(0, 4, 3);
            DMesh3 copy = PolyhedralGeodesicDistance.MergeShortEdges(m, 1e-6, out _, out double shift);
            Assert.Equal(1e-6, shift);
            Assert.True(copy.FindTriangle(0, 4, 3) >= 0);
        }

        public static System.Collections.Generic.IEnumerable<object[]> Frames() => Similarity.Names();

        [Theory]
        [MemberData(nameof(Frames))]
        public void IsInvariant(string name)
        {
            Similarity s = Similarity.ByName(name);
            DMesh3 m = Grid(new[] { 0.0, 1, 1 + 1e-9, 1 + 2e-9, 2, 3 }, new[] { 0.0, 1, 2 }), mb = Invariance.Transformed(m, s);
            DMesh3 a = PolyhedralGeodesicDistance.MergeShortEdges(m, 1e-6, out int[] ma, out double sa);
            DMesh3 b = PolyhedralGeodesicDistance.MergeShortEdges(mb, 1e-6 * s.Scale, out int[] mbm, out double sb);
            Assert.Equal(ma, mbm);
            Assert.Equal(a.TriangleIndices().Select(a.GetTriangle), b.TriangleIndices().Select(b.GetTriangle));
            if (s.IsExact) Assert.Equal(sa * s.Scale, sb);
        }

        // a unit factor 2^-exponent overflows for subnormal edges; ScaleB does not
        [Fact]
        public void SubnormalMesh_IsMerged()
        {
            double unit = Math.Pow(2, -1040);
            DMesh3 m = Grid(new[] { 0.0, 8 * unit, 9 * unit, 17 * unit }, new[] { 0.0, 8 * unit, 9 * unit, 17 * unit });
            DMesh3 b = PolyhedralGeodesicDistance.MergeShortEdges(m, 2 * unit, out _, out double shift);
            Assert.True(b.TriangleCount < m.TriangleCount, $"{b.TriangleCount}");
            Assert.True(shift > 0 && shift <= 2 * unit, $"{shift}");
        }
    }
}
