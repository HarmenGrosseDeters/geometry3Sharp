using System.Linq;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary> triangles thinner than the propagation's arithmetic resolves (#3306): Ok with distances such as 2.41 instead of 1 </summary>
    public class PolyhedralGeodesicThinTriangleTests
    {
        // a flat, convex grid: the distance is the straight line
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

        static void AssertStraightLines(DMesh3 m, int source)
        {
            var g = new PolyhedralGeodesicDistance(m);
            Assert.Equal(PolyhedralGeodesicStatus.Ok, g.Compute(new[] { source }));
            foreach (int v in m.VertexIndices()) {
                double d = (m.GetVertex(v) - m.GetVertex(source)).Length;
                Assert.True(System.Math.Abs(g.Distance[v] - d) <= 1e-8, $"source {source}, vertex {v}: {g.Distance[v]} instead of {d}");
            }
        }

        [Theory]
        [InlineData(1e-15)]
        [InlineData(1e-14)]
        public void NarrowColumn_EverySource(double gap)
        {
            DMesh3 m = Grid(new[] { 0.0, 1, 1 + gap }, new[] { 0.0, 1, 2 });
            foreach (int s in m.VertexIndices()) AssertStraightLines(m, s);
        }

        // the mesh of #3306 (before: 8 of 10 Ok sources wrong, 26 sources WindowLimit)
        [Fact]
        public void TwoNarrowStrips_EverySource()
        {
            DMesh3 m = Grid(new[] { 0.0, 1, 2, 3, 3 + 1e-14, 4 }, new[] { 0.0, 1, 1 + 4e-14, 2, 3, 4 });
            foreach (int s in m.VertexIndices()) AssertStraightLines(m, s);
        }

        public static System.Collections.Generic.IEnumerable<object[]> Frames() => Similarity.Names();

        [Theory]
        [MemberData(nameof(Frames))]
        public void NarrowColumn_IsInvariant_AndReuseGivesTheSameBits(string name)
        {
            Similarity s = Similarity.ByName(name);
            DMesh3 m = Grid(new[] { 0.0, 1, 1 + 1e-14 }, new[] { 0.0, 1, 2 });
            var a = new PolyhedralGeodesicDistance(m);
            Assert.Equal(PolyhedralGeodesicStatus.Ok, a.Compute(new[] { 5 }));
            double[] first = (double[])a.Distance.Clone();
            Assert.Equal(PolyhedralGeodesicStatus.Ok, a.Compute(new[] { 5 }));
            Assert.Equal(first, a.Distance);
            if (!s.IsExact) return;     // (a translation rounds the two columns together: DegenerateTriangles)
            DMesh3 mb = Invariance.Transformed(m, s);
            var b = new PolyhedralGeodesicDistance(mb);
            Assert.Equal(PolyhedralGeodesicStatus.Ok, b.Compute(new[] { 5 }));
            foreach (int v in m.VertexIndices()) Assert.Equal(first[v] * s.Scale, b.Distance[v]);
        }
    }
}
