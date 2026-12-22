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

        // a triangle with three long edges and no height: its longest edge is flipped, the surface stays
        [Fact]
        public void FlatTriangle_IsFlippedAway()
        {
            var m = new DMesh3();
            m.AppendVertex(new Vector3d(0, 0, 0)); m.AppendVertex(new Vector3d(2, 0, 0)); m.AppendVertex(new Vector3d(1, 1e-12, 0));
            m.AppendVertex(new Vector3d(1, -1, 0)); m.AppendVertex(new Vector3d(1, 1, 0));
            m.AppendTriangle(2, 0, 1); m.AppendTriangle(1, 0, 3); m.AppendTriangle(0, 2, 4); m.AppendTriangle(2, 1, 4);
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
    }
}
