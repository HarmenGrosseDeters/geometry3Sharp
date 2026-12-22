using System.Collections.Generic;
using System.Linq;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary> a finished run next to very short edges returns no distance far too long (#3357): the fan a window drops where it is
    /// collapsed onto an edge is carried on by the vertex it passes </summary>
    public class PolyhedralGeodesicCollapseTests
    {
        static DMesh3 Mesh(Vector3d[] vertices, string triangles)
        {
            var m = new DMesh3();
            foreach (Vector3d v in vertices) m.AppendVertex(v);
            foreach (string t in triangles.Split(',')) {
                int[] a = t.Split(' ').Select(int.Parse).ToArray();
                m.AppendTriangle(a[0], a[1], a[2]);
            }
            return m;
        }

        // a flat grid with nearly equal columns and rows: the distance is the straight line
        static DMesh3 FlatGrid()
        {
            double[] xs = { 0, 1.224856849445429, 1.224856849532398, 1.2248568496205714, 1.6579382225098338, 2.0930398957660215 };
            double[] ys = { 0, 0.4822848064742446, 1.646154098141079, 1.6461540982173066 };
            return Mesh(ys.SelectMany(y => xs.Select(x => new Vector3d(x, y, 0))).ToArray(),
                "0 1 6,1 7 6,1 2 8,1 8 7,2 3 8,3 9 8,3 4 9,4 10 9,4 5 11,4 11 10,6 7 13,6 13 12,7 8 14,7 14 13,8 9 14," +
                "9 15 14,9 10 15,10 16 15,10 11 16,11 17 16,12 13 18,13 19 18,13 14 20,13 20 19,14 15 20,15 21 20,15 16 21,16 22 21,16 17 22,17 23 22");
        }

        // a sheet bent along its columns, three of which nearly coincide (second review of PR 3354); vertex = 5 row + column
        static DMesh3 BentSheet()
        {
            double[] x = { 0, 0.3000729979947549, 0.30007299805044674, 0.3000729980648015, 0.5208887530955723 };
            double[] z = { 0, 0, 8.278651917538893E-11, 9.769574030324271E-11, 0.32207521179905696 };
            double[] off = { 0, 0.005926595901128763, 0.005926595903099384, 0.00592659590350815, 0.013639216817809345 };
            double[] ys = { 0, 1.0462004622193988, 2.11664599707194, 2.116645997133836 };
            return Mesh(ys.SelectMany(y => Enumerable.Range(0, 5).Select(i => new Vector3d(x[i], y + off[i], z[i]))).ToArray(),
                "0 1 6,0 6 5,1 2 6,2 7 6,2 3 8,2 8 7,3 4 9,3 9 8,5 6 11,5 11 10,6 7 12,6 12 11,7 8 12,8 13 12,8 9 13,9 14 13," +
                "10 11 16,10 16 15,11 12 17,11 17 16,12 13 17,13 18 17,13 14 18,14 19 18");
        }

        // vertex 8 was 2.1284 instead of 1.1639
        [Theory]
        [InlineData(20)]
        [InlineData(16, 20)]
        public void FlatGrid_EveryDistanceIsTheStraightLine(params int[] sources)
        {
            DMesh3 m = FlatGrid();
            var g = new PolyhedralGeodesicDistance(m);
            Assert.Equal(PolyhedralGeodesicStatus.Ok, g.Compute(sources));
            foreach (int v in m.VertexIndices()) {
                double d = sources.Min(s => m.GetVertex(v).Distance(m.GetVertex(s)));
                Assert.True(System.Math.Abs(g.Distance[v] - d) <= 1e-6, $"vertex {v}: {g.Distance[v]} instead of {d}");
            }
        }

        // vertex 7 was 3.1628 instead of 1.0704
        [Fact]
        public void BentSheet_TheShortWayIsFound()
        {
            var g = new PolyhedralGeodesicDistance(BentSheet());
            Assert.Equal(PolyhedralGeodesicStatus.Ok, g.Compute(new[] { 17 }));
            Assert.InRange(g.Distance[7], 1.0704, 1.0705);
        }

        // the gap behind the passed vertex need not be tiny: rows 1.9e-5 apart, columns 1e-11. Vertex 7 was 1.9088 instead of 0.5431
        [Fact]
        public void WideRowGap_NarrowColumns_TheShortWayIsFound()
        {
            double[] xs = { 0, 1.280902247587639, 1.2809022476002205, 1.2809022476187257, 1.721084119280727 };
            double[] ys = { 0, 0.6828775521288055, 1.2259262052485376, 1.225945236899753 };
            DMesh3 m = Mesh(ys.SelectMany(y => xs.Select(x => new Vector3d(x, y, 0))).ToArray(),
                "0 1 5,1 6 5,1 2 7,1 7 6,2 3 8,2 8 7,3 4 8,4 9 8,5 6 10,6 11 10,6 7 12,6 12 11,7 8 12,8 13 12,8 9 14,8 14 13," +
                "10 11 16,10 16 15,11 12 17,11 17 16,12 13 17,13 18 17,13 14 19,13 19 18");
            var g = new PolyhedralGeodesicDistance(m);
            Assert.Equal(PolyhedralGeodesicStatus.Ok, g.Compute(new[] { 17 }));
            foreach (int v in m.VertexIndices()) {
                double d = m.GetVertex(v).Distance(m.GetVertex(17));
                Assert.True(System.Math.Abs(g.Distance[v] - d) <= 1e-6, $"vertex {v}: {g.Distance[v]} instead of {d}");
            }
        }

        // the vertex at angle a from the edge is in the fan while a R <= 4 tolS
        [Theory]
        [InlineData(1.0, 1e-10, 3.9e-4, true)]
        [InlineData(1.0, 1e-10, 4.1e-4, false)]
        [InlineData(-1.0, -1e-10, 3.9e-4, true)]
        [InlineData(1e-3, 1e-10, 3.9e-4, false)]
        [InlineData(0.0, 1.0, 1e-3, false)]
        public void FanHoldsVertex_ComparesTheAngles(double cx, double cy, double R, bool holds) =>
            Assert.Equal(holds, PolyhedralGeodesicDistance.FanHoldsVertex(cx, cy, R, 1e-14));

        public static IEnumerable<object[]> Frames() => Similarity.Names();

        [Theory]
        [MemberData(nameof(Frames))]
        public void IsInvariant_AndReuseGivesTheSameBits(string name)
        {
            Similarity s = Similarity.ByName(name);
            DMesh3 m = FlatGrid();
            var a = new PolyhedralGeodesicDistance(m);
            a.Compute(new[] { 16, 20 });
            double[] first = (double[])a.Distance.Clone();
            a.Compute(new[] { 16, 20 });
            Assert.Equal(first, a.Distance);
            if (!s.IsExact) return;
            var b = new PolyhedralGeodesicDistance(Invariance.Transformed(m, s));
            Assert.Equal(PolyhedralGeodesicStatus.Ok, b.Compute(new[] { 16, 20 }));
            foreach (int v in m.VertexIndices()) Assert.Equal(first[v] * s.Scale, b.Distance[v]);
        }
    }
}
