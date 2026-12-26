using System;
using System.Collections.Generic;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>Terrain operations that answered Ok with a wrong result (bug hunt wave T5-8, #3930).</summary>
    public class TerrainSilentFaultTests
    {
        static HeightGrid Grid(int n, double x0, double cell, Func<int, int, double> height)
        {
            var grid = new HeightGrid(new double[n * n], n, n, x0, 0, cell);
            for (int j = 0; j < n; ++j)
                for (int i = 0; i < n; ++i)
                    grid[i, j] = height(i, j);
            return grid;
        }

        // breaklines along the east border and through grid nodes, for decimal cell sizes and origins
        [Theory]
        [InlineData(100, 0.1)]
        [InlineData(100, 0.05)]
        [InlineData(500000, 0.1)]
        [InlineData(500000, 0.3)]
        public void GridTinKeepsBreaklinesOnGridLines(double x0, double cell)
        {
            for (int n = 3; n <= 40; ++n) {
                HeightGrid grid = Grid(n, x0, cell, (i, j) => 0);
                var breaklines = new List<TerrainBreakline>();
                foreach (int i in new[] { n - 1, n / 2 }) {
                    var points = new List<Vector3d>();
                    for (int j = 0; j < n; ++j)
                        points.Add(new Vector3d(x0 + i * cell, j * cell, 0));
                    breaklines.Add(new TerrainBreakline(points.ToArray()));
                }
                var op = new TerrainGridTin { Grid = grid, Epsilon = 0.1, Breaklines = breaklines };
                Assert.True(op.Compute(), op.Message);
                Assert.Equal(0, op.DroppedBreaklineSegments);
                foreach (int tid in op.Result.TriangleIndices())
                    Assert.True(op.Result.GetTriArea(tid) > 1e-3 * cell * cell, "n " + n);
            }
        }

        // a grid as the reader of text files makes it: the cell size comes from the extent of the longer side, with the rounding of its large
        // northings, and that adds up over the easting as well. Breaklines along the east and the north border, at the coordinates of the file
        [Theory]
        [InlineData(500000.0, 5700000.0)]
        [InlineData(166021.4, 5648210.7)]
        [InlineData(3512.3, 5648210.7)]
        [InlineData(5648210.7, 3512.3)]
        public void GridTinKeepsBorderBreaklines_CellSizeFromTheExtent(double x0, double y0)
        {
            foreach (double cell in new[] { 0.05, 0.1, 0.2, 0.3 })
                for (int n = 3; n <= 40; ++n) {
                    int nx = x0 < y0 ? n : n + 20, ny = x0 < y0 ? n + 20 : n;
                    double X(int i) { return (double)((decimal)x0 + i * (decimal)cell); }
                    double Y(int j) { return (double)((decimal)y0 + j * (decimal)cell); }
                    double fromExtent = x0 < y0 ? (Y(ny - 1) - Y(0)) / (ny - 1) : (X(nx - 1) - X(0)) / (nx - 1);
                    var op = new TerrainGridTin { Grid = new HeightGrid(new double[nx * ny], nx, ny, X(0), Y(0), fromExtent), Epsilon = 0.1 };
                    var east = new List<Vector2d>(); var north = new List<Vector2d>();
                    for (int j = 0; j < ny; ++j) east.Add(new Vector2d(X(nx - 1), Y(j)));
                    for (int i = 0; i < nx; ++i) north.Add(new Vector2d(X(i), Y(ny - 1)));
                    op.Breaklines.Add(new TerrainBreakline(east)); op.Breaklines.Add(new TerrainBreakline(north));
                    Assert.True(op.Compute(), op.Message);
                    Assert.True(op.DroppedBreaklineSegments == 0, $"cell {cell}, {nx} x {ny}: {op.DroppedBreaklineSegments} dropped");
                    foreach (int tid in op.Result.TriangleIndices())
                        Assert.True(op.Result.GetTriArea(tid) > 1e-3 * cell * cell, $"cell {cell}, {nx} x {ny}");
                }
        }

        // a stray vertex that no triangle uses must not set the tolerance below which heights count as equal
        [Fact]
        public void VolumeDifferenceIgnoresUnusedVertices()
        {
            DMesh3 Square(double z)
            {
                var mesh = new DMesh3();
                foreach (Vector2d p in new[] { new Vector2d(0, 0), new Vector2d(10, 0), new Vector2d(10, 10), new Vector2d(0, 10) })
                    mesh.AppendVertex(new Vector3d(500000 + p.x, 5700000 + p.y, z));
                mesh.AppendTriangle(0, 1, 2);
                mesh.AppendTriangle(0, 2, 3);
                return mesh;
            }
            DMesh3 before = Square(100), after = Square(100.0001);
            before.AppendVertex(Vector3d.Zero);
            var op = new TerrainVolumeDifference(before, after);
            Assert.True(op.Compute());
            Assert.Equal(0.01, op.FillVolume, 6);
        }

        static TerrainGreedyTIN Hill(int seed)
        {
            var random = new Random(seed);
            double a = 1 + random.NextDouble(), b = 1 + random.NextDouble();
            var z = new double[12 * 12];
            for (int j = 0; j < 12; ++j)
                for (int i = 0; i < 12; ++i)
                    z[i + 12 * j] = 3 * Math.Sin(a * i / 4) * Math.Cos(b * j / 4) + 0.1 * random.NextDouble();
            return new TerrainGreedyTIN(z, 12, 12, 0, 0, 1) { MaxError = 0.15, RemoveVertices = true };
        }

        [Fact]
        public void GreedyTinStatesTheErrorOfTheResultAfterRemoval()
        {
            for (int seed = 0; seed < 100; ++seed) {
                TerrainGreedyTIN op = Hill(seed);
                Assert.True(op.Compute());
                double worst = 0;
                foreach (int tid in op.Result.TriangleIndices()) {
                    Vector3d a = default(Vector3d), b = default(Vector3d), c = default(Vector3d);
                    op.Result.GetTriVertices(tid, ref a, ref b, ref c);
                    double area = (b.x - a.x) * (c.y - a.y) - (b.y - a.y) * (c.x - a.x);
                    for (int j = 0; j < 12; ++j)
                        for (int i = 0; i < 12; ++i) {
                            double u = ((b.x - i) * (c.y - j) - (b.y - j) * (c.x - i)) / area;
                            double v = ((c.x - i) * (a.y - j) - (c.y - j) * (a.x - i)) / area;
                            if (u >= -1e-12 && v >= -1e-12 && u + v <= 1 + 1e-12)
                                worst = Math.Max(worst, Math.Abs(op.Z[i + 12 * j] - (u * a.z + v * b.z + (1 - u - v) * c.z)));
                        }
                }
                Assert.Equal(worst, op.AchievedError, 9);
            }
        }

        [Fact]
        public void GreedyTinCancelledDuringRemovalReturnsFalse()
        {
            TerrainGreedyTIN all = Hill(1);
            int calls = 0;
            all.CancelF = () => { calls++; return false; };
            Assert.True(all.Compute());
            Assert.True(all.RemovedVertices > 0);
            // the last poll is one of the removal passes
            TerrainGreedyTIN op = Hill(1);
            int seen = 0;
            op.CancelF = () => ++seen >= calls;
            Assert.False(op.Compute());
            Assert.Null(op.Result);
        }
    }
}
