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

        // a flat sheet with narrow columns or rows, whose fan passes the first face without a vertex and holds one farther on (review of PR 3371):
        // vertex 26 was 1.7361 instead of 1.3491, with a bound of 8e-5
        [Fact]
        public void FanHoldingAVertexFartherOn_TheShortWayIsFound()
        {
            (double x, double y)[] p = {
                (0, 0), (0.39039594376943815, 0), (1.3490969401547206, 0), (2.0591167734745506, 0),
                (0, 1.1160433339961076), (0.39039594376603104, 1.1160433339979956), (1.3490969401550414, 1.1160433339919753), (2.0591167734745506, 1.1160433339961076),
                (0, 1.1160433341213434), (0.3903959437728653, 1.1160433341176133), (1.3490969401529795, 1.1160433341175309), (2.0591167734745506, 1.1160433341213434),
                (0, 1.4842825173182528), (0.39039594376737463, 1.484282517320223), (1.3490969401580954, 1.4842825173223027), (2.0591167734745506, 1.4842825173182528),
                (0, 2.1792543017064205), (0.3903959437712255, 2.179254301710184), (1.3490969401517416, 2.1792543017098844), (2.0591167734745506, 2.1792543017064205),
                (0, 2.537978139802311), (0.390395943766122, 2.537978139801176), (1.3490969401562474, 2.537978139802997), (2.0591167734745506, 2.537978139802311),
                (0, 2.5379781405456097), (0.3903959437684012, 2.5379781405487267), (1.3490969401514266, 2.5379781405493365), (2.0591167734745506, 2.5379781405456097),
                (0, 2.8818246262366833), (0.39039594376943815, 2.8818246262366833), (1.3490969401547206, 2.8818246262366833), (2.0591167734745506, 2.8818246262366833)
            };
            DMesh3 m = Mesh(p.Select(q => new Vector3d(q.x, q.y, 0)).ToArray(),
                "0 1 5,0 5 4,1 2 5,2 6 5,2 3 6,3 7 6,4 5 9,4 9 8,5 6 9,6 10 9,6 7 10,7 11 10,8 9 12,9 13 12," +
                "9 10 14,9 14 13,10 11 14,11 15 14,12 13 16,13 17 16,13 14 17,14 18 17,14 15 19,14 19 18,16 17 20,17 21 20,17 18 21,18 22 21," +
                "18 19 22,19 23 22,20 21 25,20 25 24,21 22 25,22 26 25,22 23 27,22 27 26,24 25 28,25 29 28,25 26 30,25 30 29,26 27 31,26 31 30");
            var g = new PolyhedralGeodesicDistance(m);
            Assert.Equal(PolyhedralGeodesicStatus.Ok, g.Compute(new[] { 24 }));
            foreach (int v in m.VertexIndices()) {
                double d = m.GetVertex(v).Distance(m.GetVertex(24));
                Assert.True(System.Math.Abs(g.Distance[v] - d) <= 1e-6, $"vertex {v}: {g.Distance[v]} instead of {d}");
            }
        }

        // no triangle as narrow as NarrowHeight: here the angle alone decides. Vertex 7 was 0.47 of the extent too far when only narrow meshes were treated
        [Fact]
        public void NoTriangleBelowNarrowHeight_TheAngleDecides()
        {
            double[] xs = { 0, 0.7104294881273199, 0.7104380431659029, 0.7104418812791994, 1.1129433086160287 };
            double[] ys = { 0, 0.7428236081464326, 1.930840305113625, 1.9308403133139798, 3.183787521484269 };
            DMesh3 m = Mesh(ys.SelectMany(y => xs.Select(x => new Vector3d(x, y, 0))).ToArray(),
                "0 1 6,0 6 5,1 2 6,2 7 6,2 3 8,2 8 7,3 4 8,4 9 8,5 6 10,6 11 10,6 7 12,6 12 11,7 8 12,8 13 12,8 9 14,8 14 13," +
                "10 11 16,10 16 15,11 12 16,12 17 16,12 13 17,13 18 17,13 14 19,13 19 18,15 16 20,16 21 20,16 17 22,16 22 21,17 18 22,18 23 22,18 19 23,19 24 23");
            var g = new PolyhedralGeodesicDistance(m);
            Assert.Equal(PolyhedralGeodesicStatus.Ok, g.Compute(new[] { 17 }));
            foreach (int v in m.VertexIndices()) {
                double d = m.GetVertex(v).Distance(m.GetVertex(17));
                Assert.True(System.Math.Abs(g.Distance[v] - d) <= 1e-6, $"vertex {v}: {g.Distance[v]} instead of {d}");
            }
        }

        // the angle test takes the collapse's whole tolerance (P_c + 4 cEps): with 4 cEps alone these are 19 and 21 windows. (Above NarrowHeight
        // no distance was wrong with the smaller one in 170,000 runs, so the windows are what shows it)
        [Theory]
        [InlineData(2, 21)]
        [InlineData(3, 24)]
        public void AngleTest_TakesTheWholeTolerance(int source, long windows)
        {
            double[] xs = { 0, 0.8787700850417699, 1.3013411138678628, 1.3013411158245096 }, ys = { 0, 1.0510194223146045, 1.48782134274385 };
            DMesh3 m = Mesh(ys.SelectMany(y => xs.Select(x => new Vector3d(x, y, 0))).ToArray(),
                "0 1 5,0 5 4,1 2 6,1 6 5,2 3 7,2 7 6,4 5 9,4 9 8,5 6 10,5 10 9,6 7 11,6 11 10");
            var g = new PolyhedralGeodesicDistance(m) { UseReserve = false };      // (the windows of this rule alone)
            Assert.Equal(PolyhedralGeodesicStatus.Ok, g.Compute(new[] { source }));
            Assert.Equal(windows, g.Windows);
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
