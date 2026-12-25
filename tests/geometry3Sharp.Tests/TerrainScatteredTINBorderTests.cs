// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// The border of <see cref="TerrainScatteredTIN"/> without outline and holes (issue #4108): the hull of a grid that is not parallel to the axes passes
    /// most points of the outer row by, and a border straight along it is metres off them. All checks measure the result against the input points
    /// with their own arithmetic.
    /// </summary>
    public class TerrainScatteredTINBorderTests
    {
        public enum Stored { Doubles, Millimetres, Centimetres, Curved }

        // a grid of 1 m, turned, on steep hills
        static List<Vector3d> Grid(int nx, int ny, double angle, double x0, double y0, Stored stored, double height = 20)
        {
            double c = Math.Cos(angle), s = Math.Sin(angle), unit = stored == Stored.Millimetres ? 1e-3 : 1e-2;
            var points = new List<Vector3d>();
            for (int i = 0; i < nx; ++i)
                for (int j = 0; j < ny; ++j) {
                    double x = x0 + c * i - s * j, y = y0 + s * i + c * j;
                    if (stored == Stored.Curved) { x += 2e-7 * j * j; y -= 2e-7 * i * j; }   // another map projection
                    if (stored == Stored.Millimetres || stored == Stored.Centimetres) { x = Math.Round(x / unit) * unit; y = Math.Round(y / unit) * unit; }
                    points.Add(new Vector3d(x, y, height * Math.Sin(i * 0.17) * Math.Cos(j * 0.13)));
                }
            return points;
        }

        // the largest height difference between a border edge and a point at most depth beside it (0.02 m from its ends or more)
        static double WorstAtBorder(DMesh3 mesh, List<Vector3d> points, double depth)
        {
            double worst = 0;
            foreach (int e in mesh.BoundaryEdgeIndices()) {
                Index2i ev = mesh.GetEdgeV(e);
                Vector3d a = mesh.GetVertex(ev.a), b = mesh.GetVertex(ev.b);
                double dx = b.x - a.x, dy = b.y - a.y, length = Math.Sqrt(dx * dx + dy * dy);
                foreach (Vector3d p in points) {
                    double px = p.x - a.x, py = p.y - a.y, along = (px * dx + py * dy) / length;
                    if (along < 0.02 || along > length - 0.02 || Math.Abs(dx * py - dy * px) / length > depth) continue;
                    worst = Math.Max(worst, Math.Abs(a.z + along / length * (b.z - a.z) - p.z));
                }
            }
            return worst;
        }

        static double PlanArea(DMesh3 mesh)
        {
            double area = 0;
            foreach (Index3i t in mesh.Triangles()) {
                Vector3d a = mesh.GetVertex(t.a), b = mesh.GetVertex(t.b), c = mesh.GetVertex(t.c);
                double d = (b.x - a.x) * (c.y - a.y) - (b.y - a.y) * (c.x - a.x);
                Assert.True(d > 0);
                area += 0.5 * d;
            }
            return area;
        }

        // one closed border, every point inside or on it and within the bound (the class proves the bound; this finds a lost point)
        static void AssertCovers(TerrainScatteredTIN tin, List<Vector3d> points)
        {
            DMesh3 mesh = tin.Result;
            Assert.True(mesh.CheckValidity(true, FailMode.ReturnOnly));
            Assert.Equal(1, new MeshBoundaryLoops(mesh).Count);
            List<Index2i> border = mesh.BoundaryEdgeIndices().Select(e => mesh.GetOrientedBoundaryEdgeV(e)).ToList();
            foreach (Vector3d p in points) {
                int turns = 0;
                bool on = false;
                foreach (Index2i e in border) {
                    Vector2d a = mesh.GetVertex(e.a).xy, b = mesh.GetVertex(e.b).xy;
                    int side = ExactPredicates.Orient2d(a, b, p.xy);
                    if (side == 0 && (p.xy - a).Dot(p.xy - b) <= 0) { on = true; break; }
                    if (a.y <= p.y && b.y > p.y && side > 0) turns++;
                    if (a.y > p.y && b.y <= p.y && side < 0) turns--;
                }
                Assert.True(on || turns == 1, "outside: " + p);
            }
        }

        [Theory]
        [InlineData(Stored.Doubles, 0.0, 0.0)]
        [InlineData(Stored.Doubles, 570000.0, 5700000.0)]
        [InlineData(Stored.Millimetres, 570000.0, 5700000.0)]
        [InlineData(Stored.Centimetres, 570000.0, 5700000.0)]
        [InlineData(Stored.Curved, 570000.0, 5700000.0)]
        public void BorderOfATurnedGrid_FollowsTheOuterRow(Stored stored, double x0, double y0)
        {
            foreach (double maxError in new[] { 0.05, 0.5 })
                for (int seed = 0; seed < 12; ++seed) {
                    double angle = 0.1 + 0.52 * seed;
                    List<Vector3d> points = Grid(28, 23, angle, x0, y0, stored);
                    var tin = new TerrainScatteredTIN(points) { MaxError = maxError };
                    Assert.True(tin.Compute(), tin.Message);
                    Assert.True(tin.MaxErrorMet);
                    Assert.True(tin.AchievedError <= maxError * (1 + 1e-9), "no triangle as thin as the rounding is left: " + tin.AchievedError);
                    double worst = WorstAtBorder(tin.Result, points, 0.0199);
                    Assert.True(worst <= maxError + 1e-6, stored + " angle " + angle + ": " + worst);
                    Assert.True(Math.Abs(PlanArea(tin.Result) - 27 * 22) < 0.6);
                    AssertCovers(tin, points);
                }
        }

        [Fact]
        public void BorderWithoutAWall_StaysTheHull()
        {
            // parallel to the axes, and a turned grid on a plane: the straight hull is right
            List<Vector3d> straight = Grid(20, 20, 0, 1000, 2000, Stored.Doubles);
            var tin = new TerrainScatteredTIN(straight) { MaxError = 0.1 };
            Assert.True(tin.Compute());
            Assert.Equal(19.0 * 19.0, PlanArea(tin.Result), 9);
            var plane = Grid(20, 20, 0.7, 1000, 2000, Stored.Doubles).Select(p => new Vector3d(p.x, p.y, 0.3 * p.x + 0.2 * p.y)).ToList();
            tin = new TerrainScatteredTIN(plane) { MaxError = 0.1 };
            Assert.True(tin.Compute());
            Assert.Equal(tin.HullVertexCount, tin.Result.VertexCount);
        }

        [Fact]
        public void PointsFartherBehindTheHull_DoNotMoveIt()
        {
            // a dent of 5 cm in a side of 20 m: a real shape, not rounding; one of 1 cm is less than 2 % of the spacing
            foreach (double dent in new[] { 0.05, 0.01 }) {
                List<Vector3d> points = Grid(21, 21, 0, 0, 0, Stored.Doubles);
                for (int i = 0; i < points.Count; ++i)
                    if (points[i].y == 0 && points[i].x > 0 && points[i].x < 20) points[i] = new Vector3d(points[i].x, dent, points[i].z);
                var tin = new TerrainScatteredTIN(points) { MaxError = 0.1 };
                Assert.True(tin.Compute());
                Assert.Equal(dent == 0.05, tin.Result.BoundaryEdgeIndices().Any(e => {
                    Index2i ev = tin.Result.GetEdgeV(e);
                    return tin.Result.GetVertex(ev.a).y == 0 && tin.Result.GetVertex(ev.b).y == 0;
                }));
                AssertCovers(tin, points);
            }
        }

        [Fact]
        public void ANarrowStripOfPoints_StaysOnePiece()
        {
            // a few millimetres wide: both long sides have the same points behind them, and their chains must not cross
            for (int seed = 0; seed < 300; ++seed) {
                var random = new Random(seed);
                double angle = 6.283 * random.NextDouble(), c = Math.Cos(angle), s = Math.Sin(angle), width = Math.Pow(10, -1 - 13 * random.NextDouble());
                var points = new List<Vector3d>();
                for (int i = 0; i < 40; ++i) {
                    double u = 50 * random.NextDouble(), v = width * random.NextDouble();
                    points.Add(new Vector3d(c * u - s * v, s * u + c * v, 10 * random.NextDouble()));
                }
                var tin = new TerrainScatteredTIN(points) { MaxError = 0.5 };
                Assert.True(tin.Compute(), seed + ": " + tin.Status + " " + tin.Message);
                Assert.True(tin.MaxErrorMet);
                AssertCovers(tin, points);
            }
        }

        [Fact]
        public void ABreaklineAlongTheSide_IsKept()
        {
            for (int seed = 0; seed < 60; ++seed) {
                var random = new Random(seed);
                double angle = 6.283 * random.NextDouble(), c = Math.Cos(angle), s = Math.Sin(angle);
                List<Vector3d> points = Grid(13, 10, angle, 0, 0, Stored.Doubles);
                double from = seed % 3 == 0 ? 0 : seed % 3 == 1 ? 2 : 1 + random.NextDouble(), to = seed % 3 == 0 ? 12 : seed % 3 == 1 ? 9 : 8 + 3 * random.NextDouble();
                var line = new TerrainBreakline(new[] { new Vector3d(c * from, s * from, 30), new Vector3d(c * to, s * to, 32) }, TerrainBreaklineHeights.FromInput);
                var tin = new TerrainScatteredTIN(points) { MaxError = 0.1, Breaklines = new[] { line } };
                Assert.True(tin.Compute(), seed + ": " + tin.Status + " " + tin.Message);
                Assert.Equal(0, tin.PointsOutsideDomain);
                double covered = tin.BreaklineEdges.Sum(e => tin.Result.GetVertex(e.a).xy.Distance(tin.Result.GetVertex(e.b).xy));
                Assert.Equal(to - from, covered, 6);
                AssertCovers(tin, points);
            }
        }

        [Fact]
        public void ScalesByPowersOfTwo_GiveTheSameBits_AndARunCanBeRepeated()
        {
            foreach (Stored stored in new[] { Stored.Doubles, Stored.Centimetres }) {
                List<Vector3d> points = Grid(30, 30, 0.7, 3000, 5000, stored);
                var first = new TerrainScatteredTIN(points) { MaxError = 0.1 };
                Assert.True(first.Compute());
                List<Vector3d> v = first.Result.Vertices().ToList();
                List<Index3i> t = first.Result.Triangles().ToList();
                Assert.True(first.Compute());
                Assert.Equal(v, first.Result.Vertices());
                Assert.Equal(t, first.Result.Triangles());
                foreach (int k in new[] { -20, 10, 40 }) {
                    double scale = Math.Pow(2, k);
                    var tin = new TerrainScatteredTIN(points.Select(p => scale * p).ToList()) { MaxError = scale * 0.1 };
                    Assert.True(tin.Compute());
                    Assert.Equal(v.Select(p => scale * p), tin.Result.Vertices());
                    Assert.Equal(t, tin.Result.Triangles());
                }
            }
        }

        [Fact]
        public void MaxVerticesTooSmallForTheBorder_IsReported()
        {
            List<Vector3d> points = Grid(28, 23, 0.7, 0, 0, Stored.Doubles);
            var free = new TerrainScatteredTIN(points) { MaxError = 0.5 };
            Assert.True(free.Compute());
            for (int most = free.HullVertexCount; most <= free.Result.VertexCount; ++most) {
                var tin = new TerrainScatteredTIN(points) { MaxError = 0.5, MaxVertices = most };
                bool ok = tin.Compute();
                Assert.Equal(ok, tin.MaxErrorMet);
                Assert.Equal(ok ? TerrainScatteredTINStatus.Ok : TerrainScatteredTINStatus.VertexLimitReached, tin.Status);
                if (ok) Assert.True(tin.Result.VertexCount <= most && WorstAtBorder(tin.Result, points, 0.0199) <= 0.5 + 1e-6);
                else AssertCovers(tin, points);
            }
        }
    }
}
