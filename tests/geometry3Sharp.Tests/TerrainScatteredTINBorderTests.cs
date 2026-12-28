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
    /// The border of <see cref="TerrainScatteredTIN"/> (issue #4108): the hull of a grid that is not parallel to the axes passes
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
        static double WorstAtBorder(DMesh3 mesh, List<Vector3d> points, double depth, Func<Vector2d, Vector2d, bool> skip = null)
        {
            double worst = 0;
            foreach (int e in mesh.BoundaryEdgeIndices()) {
                Index2i ev = mesh.GetEdgeV(e);
                Vector3d a = mesh.GetVertex(ev.a), b = mesh.GetVertex(ev.b);
                if (skip != null && skip(a.xy, b.xy)) continue;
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

        // the distance of every point to its 8th nearest neighbour
        static double[] EighthNearest(List<Vector3d> points) => points.Select(p => {
            double[] d = points.Select(q => (q.xy - p.xy).LengthSquared).ToArray();
            Array.Sort(d);
            return Math.Sqrt(d[8]);
        }).ToArray();

        // Like WorstAtBorder, but with the depth of each point itself: 1/100 of its 8th nearest distance. Skip: border edges that are no part of the hull.
        static double WorstByOwnSpacing(DMesh3 mesh, List<Vector3d> points, Func<Vector2d, Vector2d, bool> skip = null)
        {
            double[] near = EighthNearest(points);
            double worst = 0;
            foreach (int e in mesh.BoundaryEdgeIndices()) {
                Index2i ev = mesh.GetOrientedBoundaryEdgeV(e);
                Vector3d a = mesh.GetVertex(ev.a), b = mesh.GetVertex(ev.b);
                if (skip != null && skip(a.xy, b.xy)) continue;
                Vector2d d = b.xy - a.xy;
                double length = d.Length;
                for (int i = 0; i < points.Count; ++i) {
                    Vector2d p = points[i].xy - a.xy;
                    double along = p.Dot(d) / length, off = Math.Abs(d.DotPerp(p)) / length;
                    if (off > 0.0099 * near[i] || along < 4 * off + 1e-7 || along > length - 4 * off - 1e-7) continue;
                    worst = Math.Max(worst, Math.Abs(a.z + along / length * (b.z - a.z) - points[i].z));
                }
            }
            return worst;
        }

        /// <summary> The spacing that counts is that around the point itself: one mean over the cloud is a hundred times too small or too large here. </summary>
        [Theory]
        [InlineData(0)]
        [InlineData(1)]
        [InlineData(2)]
        [InlineData(3)]
        [InlineData(4)]
        public void SpacingThatVariesAHundredTimes_IsTakenAtEachPoint(int kind)
        {
            for (int seed = 0; seed < 12; ++seed) {
                var random = new Random(seed);
                double angle = 6.283 * random.NextDouble(), c = Math.Cos(angle), s = Math.Sin(angle), unit = new[] { 0, 1e-3, 1e-2 }[seed % 3], f = 0.2 + random.NextDouble();
                var points = new List<Vector3d>();
                void Add(double u, double v, double z)
                {
                    double x = 570000 + c * u - s * v, y = 5700000 + s * u + c * v;
                    if (unit > 0) { x = Math.Round(x / unit) * unit; y = Math.Round(y / unit) * unit; }
                    points.Add(new Vector3d(x, y, z));
                }
                double Hills(double u, double v) => 15 * Math.Sin(f * u) * Math.Cos(0.8 * f * v);
                if (kind == 0) {   // a grid whose spacing grows from 1 cm to 1 m
                    for (double u = 0, du = 0.01; du < 1; u += du, du *= 1.12)
                        for (int j = 0; j <= 12; ++j) Add(u, j * 0.7, Hills(u, j * 0.7));
                } else if (kind == 1) {   // a grid of 1 m with a patch of 1 cm at its side
                    for (int i = 0; i <= 16; ++i) for (int j = 0; j <= 16; ++j) Add(i, j, Hills(i, j));
                    double at = 2 + 11 * random.NextDouble();
                    for (int i = 0; i <= 40; ++i) for (int j = 0; j <= 10; ++j) Add(at + 0.01 * i, 0.01 * j, Hills(at + 0.01 * i, 0.01 * j));
                } else if (kind == 2) {   // notches of 0.3 to 30 % of the spacing in one side
                    for (int i = 0; i <= 20; ++i)
                        for (int j = 0; j <= 12; ++j) {
                            double v = j == 0 && i > 0 && i < 20 ? Math.Pow(10, -2.5 + 2 * random.NextDouble()) : j;
                            Add(i, v, Hills(i, v));
                        }
                } else if (kind == 4) {   // 1 cm at the corners of a side, 1 m along it: its points matter by their own spacing, not by that of the corners
                    for (int i = 0; i <= 20; ++i)
                        for (int j = 0; j <= 12; ++j) {
                            double v = j == 0 && i > 0 && i < 20 ? 0.002 + 0.012 * random.NextDouble() : j;
                            Add(i, v, Hills(i, v));
                        }
                    for (int i = 0; i <= 12; ++i)
                        for (int j = 0; j <= 12; ++j) { Add(0.01 * i, 0.01 * j, Hills(0.01 * i, 0.01 * j)); Add(20 - 0.01 * i, 0.01 * j, Hills(20 - 0.01 * i, 0.01 * j)); }
                } else {   // random points far apart at the sides, 1 mm to 1 m behind them, close together inside: thin triangles that are real
                    for (int i = 0; i < 300; ++i) Add(1 + 28 * random.NextDouble(), 1 + 28 * random.NextDouble(), 20 * random.NextDouble());
                    foreach ((double u, double v) in new[] { (0.0, 0.0), (30.0, 0.0), (30.0, 30.0), (0.0, 30.0) }) Add(u, v, 0);
                    for (int i = 0; i < 12; ++i) {
                        double along = 30 * random.NextDouble(), behind = Math.Pow(10, -3 + 3 * random.NextDouble());
                        if (i % 2 == 0) Add(along, behind, 20 * random.NextDouble());
                        else Add(30 - behind, along, 20 * random.NextDouble());
                    }
                }
                points = points.GroupBy(p => p.xy).Select(g => g.First()).ToList();
                double maxError = new[] { 0.05, 0.3, 1 }[random.Next(3)];
                var tin = new TerrainScatteredTIN(points) { MaxError = maxError };
                Assert.True(tin.Compute(), tin.Message);
                Assert.True(tin.MaxErrorMet && tin.AchievedError <= maxError * (1 + 1e-9), seed + ": " + tin.AchievedError);
                double worst = WorstByOwnSpacing(tin.Result, points);
                Assert.True(worst <= maxError + 1e-6, seed + ": " + worst);
                AssertCovers(tin, points);
            }
        }

        // how many points are within their own depth behind the border edge nearest to them, but more than maxError off it
        static int PointsOffTheBorder(DMesh3 mesh, List<Vector3d> points, double maxError)
        {
            double[] near = EighthNearest(points);
            var hull = new ConvexHull2(points.Select(p => p.xy).ToList(), 0, QueryNumberType.QT_DOUBLE).GetHullPolygon();
            double most = 2 * Math.Abs(hull.SignedArea) / hull.Perimeter / 50;
            var edges = mesh.BoundaryEdgeIndices().Select(e => mesh.GetEdgeV(e)).Select(e => (A: mesh.GetVertex(e.a), B: mesh.GetVertex(e.b))).ToList();
            int count = 0;
            for (int i = 0; i < points.Count; ++i) {
                double nearest = double.PositiveInfinity, height = 0, margin = 0;
                foreach ((Vector3d a, Vector3d b) in edges) {
                    Vector2d d = b.xy - a.xy, p = points[i].xy - a.xy;
                    double t = p.Dot(d) / d.LengthSquared, off = Math.Abs(d.DotPerp(p)) / d.Length;
                    if (t < 0 || t > 1 || off >= nearest) continue;
                    (nearest, height, margin) = (off, a.z + t * (b.z - a.z), Math.Min(t, 1 - t) * d.Length - 2 * off - 1e-9);
                }
                if (nearest <= 0.98 * Math.Min(most, near[i] / 100) && margin > 0 && Math.Abs(height - points[i].z) > maxError * (1 + 1e-9) + 1e-9) count++;
            }
            return count;
        }

        /// <summary>
        /// Two long sides that meet at a sharp corner share the points between them: each side takes only those nearer to it. Where the wedge is
        /// thinner than the depth, the chain of the other side can pass such a point nearer than its own does: a point or two in one of 20 clouds.
        /// </summary>
        [Fact]
        public void SharpCorners_GiveEachPointToTheNearerSide()
        {
            int total = 0;
            for (int seed = 0; seed < 160; ++seed) {
                var random = new Random(seed);
                double slope = Math.Pow(10, -2 - seed % 4);
                var points = new List<Vector3d> { new Vector3d(0, 0, 1), new Vector3d(100, 0, 2), new Vector3d(100, 100 * slope, 3) };
                for (int i = 0; i < 300; ++i) {
                    double x = 100 * random.NextDouble();
                    points.Add(new Vector3d(x, slope * x * (random.Next(3) == 0 ? 0 : random.Next(3) == 0 ? 1 : random.NextDouble()), 10 * random.NextDouble()));
                }
                var tin = new TerrainScatteredTIN(points) { MaxError = 0.5 };
                Assert.True(tin.Compute(), tin.Message);
                Assert.True(tin.MaxErrorMet);
                AssertCovers(tin, points);
                int off = PointsOffTheBorder(tin.Result, points, 0.5);
                Assert.True(off <= 2, seed + ": " + off);
                total += off;
            }
            Assert.True(total <= 12, "points off: " + total);
        }

        /// <summary>
        /// Points stacked at a corner of the hull belong to the next side and can be in front of the chain by a rounding. The chain gives up a corner there,
        /// not all of them.
        /// </summary>
        [Fact]
        public void PointsStackedAtACornerOfTheHull_CostOneCornerOfTheChain()
        {
            int total = 0;
            for (int seed = 0; seed < 400; ++seed) {
                var random = new Random(seed);
                double angle = seed % 2 * 6.283 * random.NextDouble(), c = Math.Cos(angle), s = Math.Sin(angle);
                var points = new List<Vector3d>();
                void Add(double u, double v) => points.Add(new Vector3d(c * u - s * v, s * u + c * v, 10 * random.NextDouble()));
                for (int i = 0; i <= 25; ++i) {
                    Add(i, 1e-3 * random.Next(3));
                    for (int k = random.Next(5); k > 0; --k) Add(i, k * Math.Pow(10, -random.Next(1, 6)));
                }
                for (int i = 0; i < 60; ++i) Add(25 * random.NextDouble(), 1 + 15 * random.NextDouble());
                points = points.GroupBy(p => p.xy).Select(g => g.First()).ToList();
                var tin = new TerrainScatteredTIN(points) { MaxError = 0.5 };
                Assert.True(tin.Compute(), tin.Message);
                int off = PointsOffTheBorder(tin.Result, points, 0.5);
                Assert.True(off <= 2, seed + ": " + off);
                total += off;
            }
            Assert.True(total <= 12, "points off: " + total);
        }

        /// <summary>
        /// The 8th nearest neighbour of a point is not always near it in the Hilbert order that the points are stored in: the curve leaves a turned square and
        /// comes back far away. A distance taken only from there was 100 times too large, and the border went through the second row.
        /// </summary>
        [Fact]
        public void PointsWhoseNeighboursAreFarAwayInTheOrder_KeepTheirCells()
        {
            const int n = 400;
            double angle = 5.405793574045316, c = Math.Cos(angle), s = Math.Sin(angle);
            var random = new Random(6);
            random.NextDouble();
            var points = new List<Vector3d>();
            for (int i = 0; i < n; ++i)
                for (int j = 0; j < n; ++j) points.Add(new Vector3d(500000 + c * i - s * j, 5600000 + s * i + c * j, 20 * random.NextDouble()));
            var tin = new TerrainScatteredTIN(points) { MaxError = 0.5 };
            Assert.True(tin.Compute(), tin.Message);
            double lost = (n - 1.0) * (n - 1.0) - PlanArea(tin.Result);
            Assert.True(Math.Abs(lost) < 0.01, "cells lost at the border: " + lost);
        }

        /// <summary> Three points close together and far from all others: their 8th nearest neighbour is far away, so the middle one counts 4 mm behind the side. </summary>
        [Fact]
        public void AFewPointsFarFromTheRest_AreJudgedByTheirOwnDistance()
        {
            var points = new List<Vector3d>();
            for (int i = 0; i < 4; ++i)
                for (int j = 0; j < 4; ++j) points.Add(new Vector3d(0.1 * i, 0.1 * j - 0.15, 0));
            points.Add(new Vector3d(10, -0.1, 0));
            points.Add(new Vector3d(9.996, 0, 20));
            points.Add(new Vector3d(10, 0.1, 0));
            var tin = new TerrainScatteredTIN(points) { MaxError = 1 };
            Assert.True(tin.Compute(), tin.Message);
            Assert.True(WorstAtBorder(tin.Result, points, 0.0041) <= 1);
            AssertCovers(tin, points);
        }

        /// <summary> A hole across a side cuts the same border: next to it the side still goes through the outer row. With a breakline along that side too. </summary>
        [Theory]
        [InlineData(-1)]
        [InlineData(0)]
        [InlineData(1)]
        [InlineData(2)]
        [InlineData(3)]
        public void AHoleAcrossASide_LeavesTheRowOnTheBorder(int line)
        {
            foreach (Stored stored in new[] { Stored.Doubles, Stored.Millimetres })
                foreach (double y0 in new[] { 0, 5700000.0 })
                    for (int seed = 0; seed < 60; ++seed) {
                        var random = new Random(seed);
                        double angle = 6.283 * random.NextDouble(), c = Math.Cos(angle), s = Math.Sin(angle);
                        double R(double v) => stored == Stored.Millimetres ? Math.Round(v / 1e-3) * 1e-3 : v;
                        Vector2d P(double u, double v) => new Vector2d(R(y0 / 10 + c * u - s * v), R(y0 + s * u + c * v));
                        List<Vector3d> points = Grid(13, 10, angle, y0 / 10, y0, stored, 5);
                        double from = 3.1 + 0.8 * random.NextDouble(), to = 5.1 + 0.8 * random.NextDouble(), deep = 0.1 + 2.5 * random.NextDouble();
                        Vector2d[] hole = { P(from, -1), P(to, -1), P(to, deep), P(from, deep) };
                        var tin = new TerrainScatteredTIN(points) { MaxError = 0.1, Holes = new[] { hole } };
                        if (line >= 0) {
                            double[] at = line == 0 ? new[] { 0.0, 12 } : line == 1 ? new[] { 2.0, 9 } : line == 2 ? new[] { 1.4, 9.7 } : Enumerable.Range(0, 13).Select(i => (double)i).ToArray();
                            tin.Breaklines = new[] { new TerrainBreakline(at.Select(u => new Vector3d(P(u, 0).x, P(u, 0).y, u)), TerrainBreaklineHeights.FromInput) };
                        }
                        string name = stored + " " + y0 + " " + seed;
                        Assert.True(tin.Compute(), name + ": " + tin.Status + " " + tin.Message);
                        Assert.True(points.Count(p => InRing(hole, p.xy)) == tin.PointsOutsideDomain, name + ": " + tin.PointsOutsideDomain);
                        if (line < 0) Assert.True(tin.MaxErrorMet);
                        var lineEdges = new HashSet<Vector2d>(tin.BreaklineEdges.SelectMany(e => new[] { tin.Result.GetVertex(e.a).xy, tin.Result.GetVertex(e.b).xy }));
                        double worst = WorstAtBorder(tin.Result, points, 0.0199, (a, b) => ToRing(hole, 0.5 * (a + b)) < 1e-5 || (lineEdges.Count > 0 && Math.Abs((0.5 * (a + b) - P(0, 0)).Dot(new Vector2d(-s, c))) < 0.03));
                        Assert.True(worst <= 0.1 + 1e-6, name + ": " + worst);
                    }
        }

        /// <summary>
        /// Rounded files have points that are at exactly the same place along a side, one behind the other. The border goes through the outer one, also where the
        /// inner one is farther off the straight side.
        /// </summary>
        [Fact]
        public void TwoPointsAtOnePlaceAlongASide_TheOuterOneIsOnTheBorder()
        {
            for (int seed = 0; seed < 20; ++seed) {
                var random = new Random(seed);
                var points = new List<Vector3d> { new Vector3d(0, 0, 0), new Vector3d(20, 5, 0), new Vector3d(15, 25, 0), new Vector3d(-5, 20, 0) };
                for (int x = 1; x < 20; ++x) {
                    double behind = 0.001 + 0.002 * random.NextDouble(), z = 3 + 10 * random.NextDouble();
                    points.Add(new Vector3d(x, 0.25 * x + behind, z));
                    points.Add(new Vector3d(x, 0.25 * x + behind + 0.003, z + 0.5));
                    for (int j = 2; j < 18; ++j) points.Add(new Vector3d(x - 0.25 * j, 0.25 * x + j, 20 * random.NextDouble()));
                }
                var tin = new TerrainScatteredTIN(points) { MaxError = 0.2 };
                Assert.True(tin.Compute(), tin.Message);
                Assert.True(tin.MaxErrorMet);
                double worst = WorstAtBorder(tin.Result, points, 0.002);
                Assert.True(worst <= 0.2 + 1e-6, seed + ": " + worst);
                AssertCovers(tin, points);
            }
        }

        /// <summary>
        /// A breakline that ends on the side of a turned grid between two of its points ends a rounding behind or in front of it. The border goes through that
        /// end, and the points along the flat side (long border edges) are still all in the domain.
        /// </summary>
        [Fact]
        public void ABreaklineThatEndsOnASide_BendsNoPointOut()
        {
            for (int seed = 0; seed < 60; ++seed) {
                var random = new Random(seed);
                double angle = 6.283 * random.NextDouble(), c = Math.Cos(angle), s = Math.Sin(angle), x0 = 570000, y0 = 5700000;
                Vector2d P(double u, double v) => new Vector2d(x0 + c * u - s * v, y0 + s * u + c * v);
                List<Vector3d> points = Grid(13, 10, angle, x0, y0, Stored.Doubles, 0);
                double end = 6.2 + 5 * random.NextDouble();
                Vector2d[] hole = { P(3.1, -1), P(4.9, -1), P(4.9, 1.5), P(3.1, 1.5) };
                var line = new[] { P(end, 0), P(end - 1, 4.3) }.Select(p => new Vector3d(p.x, p.y, points[0].z));
                var tin = new TerrainScatteredTIN(points) { MaxError = 0.5, Holes = new[] { hole }, Breaklines = new[] { new TerrainBreakline(line, TerrainBreaklineHeights.FromInput) } };
                Assert.True(tin.Compute(), seed + ": " + tin.Status + " " + tin.Message);
                Assert.True(tin.MaxErrorMet);
                Assert.True(points.Count(p => InRing(hole, p.xy)) == tin.PointsOutsideDomain, seed + ": " + tin.PointsOutsideDomain);
            }
        }

        /// <summary> A row that rises to one peak and falls again needs one corner of the border, not one per point; and a flat side needs none, also at MaxError 0. </summary>
        [Fact]
        public void TheBorder_HasNoMoreCornersThanItNeeds()
        {
            List<Vector3d> points = Grid(41, 6, 0, 0, 0, Stored.Doubles);
            for (int i = 0; i < 41; ++i)
                for (int j = 0; j < 6; ++j) points[6 * i + j] = new Vector3d(i, j == 0 && i % 40 != 0 ? 0.005 : j, 10 - 0.5 * Math.Abs(i - 20));
            var tin = new TerrainScatteredTIN(points) { MaxError = 0.1 };
            Assert.True(tin.Compute(), tin.Message);
            Assert.True(WorstAtBorder(tin.Result, points, 0.0199) <= 0.1 + 1e-6);
            Assert.True(tin.Result.BoundaryEdgeIndices().Count() <= 6, "edges: " + tin.Result.BoundaryEdgeIndices().Count());

            // (1.0 / 49 * 49 is not 1 in doubles)
            var plane = Grid(50, 3, 0, 0, 0, Stored.Doubles).Select(p => new Vector3d(p.x, p.y, p.x)).ToList();
            tin = new TerrainScatteredTIN(plane) { MaxError = 0 };
            Assert.True(tin.Compute(), tin.Message);
            Assert.Equal(2, tin.Result.TriangleCount);
        }

        /// <summary> A vertex of a breakline millimetres behind the side at another height is a wall like that of a point. </summary>
        [Fact]
        public void ALineVertexRightBehindTheSide_IsOnTheBorder()
        {
            foreach (double behind in new[] { 0.002, 0.01, 0.015 }) {
                List<Vector3d> points = Grid(12, 10, 0, 0, 0, Stored.Doubles, 0);
                var line = new TerrainBreakline(new[] { new Vector3d(5.5, behind, 4), new Vector3d(5.5, 3.5, 4) }, TerrainBreaklineHeights.FromInput);
                var tin = new TerrainScatteredTIN(points) { MaxError = 0.1, Breaklines = new[] { line } };
                Assert.True(tin.Compute(), tin.Message);
                Assert.True(tin.MaxErrorMet);
                double worst = WorstAtBorder(tin.Result, new List<Vector3d>(points) { new Vector3d(5.5, behind, 4) }, 0.0199);
                Assert.True(worst <= 0.1 + 1e-6, behind + ": " + worst);
                AssertCovers(tin, points);
            }
        }

        /// <summary>
        /// A line along the outer row runs units beside most of its points, corners of the hull included. With a hole across that side such a point can be left just
        /// outside the line: it is judged by the line's height then, and listed if that is over the bound, for its duplicates too.
        /// </summary>
        [Fact]
        public void PointsUnitsBesideALineAlongTheBorder_AreJudgedByTheLine()
        {
            int beside = 0;
            for (int seed = 0; seed < 40; ++seed) {
                var random = new Random(seed);
                double angle = 6.283 * random.NextDouble(), c = Math.Cos(angle), s = Math.Sin(angle), x0 = 570000, y0 = 5700000;
                Vector2d P(double u, double v) => new Vector2d(x0 + c * u - s * v, y0 + s * u + c * v);
                List<Vector3d> points = Grid(13, 10, angle, x0, y0, Stored.Doubles, 0);
                int high = 10 * random.Next(6, 12), twice = 10 * random.Next(1, 3);
                points[high] += new Vector3d(0, 0, 3);
                Vector2d[] hole = { P(3.1, -1), P(4.9, -1), P(4.9, 1.5), P(3.1, 1.5) };
                // the ends are a unit or two beside the corners of the grid
                Vector2d from = P(0, 0) + 1e-9 * new Vector2d(random.Next(-2, 3), random.Next(-2, 3)), to = P(12, 0) + 1e-9 * new Vector2d(random.Next(-2, 3), random.Next(-2, 3));
                var line = new[] { from, to }.Select(p => new Vector3d(p.x, p.y, 0));
                TerrainScatteredTIN Make(List<Vector3d> cloud) => new TerrainScatteredTIN(cloud) {
                    MaxError = 0.1, Holes = new[] { hole }, Breaklines = new[] { new TerrainBreakline(line, TerrainBreaklineHeights.FromInput) }
                };
                TerrainScatteredTIN tin = Make(points);
                Assert.True(tin.Compute(), seed + ": " + tin.Status + " " + tin.Message);
                Assert.True(points.Count(p => InRing(hole, p.xy)) == tin.PointsOutsideDomain, seed + ": " + tin.PointsOutsideDomain);
                bool isVertex = tin.Result.Vertices().Any(v => v.xy == points[high].xy);
                Assert.True(isVertex || tin.Conflicts.Contains(high), seed + ": the high point is neither on the surface nor listed");
                Assert.Equal(tin.Conflicts.Count == 0, tin.MaxErrorMet);
                if (!isVertex) beside++;

                // twins above and below the line whose middle is right
                points[high] -= new Vector3d(0, 0, 3);
                points.Add(points[twice] + new Vector3d(0, 0, 0.3));
                points[twice] -= new Vector3d(0, 0, 0.3);
                tin = Make(points);
                Assert.True(tin.Compute(), tin.Message);
                Assert.True(tin.MaxErrorMet && !tin.RawMaxErrorMet, seed + ": " + tin.MaxErrorMet + " " + tin.RawMaxErrorMet);
                Assert.True(points.Count(p => InRing(hole, p.xy)) == tin.PointsOutsideDomain, seed + ", flat: " + tin.PointsOutsideDomain);
                Assert.True(Math.Abs(PlanArea(tin.Result) - (12 * 9 - 1.8 * 1.5)) < 1e-4, seed + ", area: " + PlanArea(tin.Result));
            }
            Assert.True(beside > 5, "too few points beside the line: " + beside);
        }

        /// <summary>
        /// A corner of the hull nanometres in front of the middle of a line along that side. The line is the border there, and the other side still goes through its
        /// row: that corner must not make the run fall back to the straight hull.
        /// </summary>
        [Fact]
        public void ACornerUnitsBesideTheMiddleOfALine_LeavesTheOtherSidesRight()
        {
            for (int seed = 0; seed < 10; ++seed) {
                var random = new Random(seed);
                double x0 = 570000, y0 = 5700000;
                List<Vector3d> points = Grid(13, 10, 0, x0, y0, Stored.Doubles, 8);
                points[60] = new Vector3d(points[60].x, y0 - 1e-6, points[60].z);
                for (int i = 1; i < 12; ++i) points[10 * i + 9] = new Vector3d(points[10 * i + 9].x, y0 + 9 - 0.01 * random.NextDouble(), 20 * random.NextDouble());
                var line = new[] { points[0], points[120] };
                Vector2d[] hole = { new Vector2d(x0 + 2.1, y0 - 1), new Vector2d(x0 + 3.9, y0 - 1), new Vector2d(x0 + 3.9, y0 + 1.5), new Vector2d(x0 + 2.1, y0 + 1.5) };
                var tin = new TerrainScatteredTIN(points) { MaxError = 0.1, Holes = new[] { hole }, Breaklines = new[] { new TerrainBreakline(line, TerrainBreaklineHeights.FromInput) } };
                Assert.True(tin.Compute(), tin.Message);
                double worst = WorstAtBorder(tin.Result, points, 0.0199, (a, b) => Math.Max(a.y, b.y) < y0 + 8);
                Assert.True(worst <= 0.1 + 1e-6, seed + ": " + worst);
                Assert.True(points.Count(p => InRing(hole, p.xy)) == tin.PointsOutsideDomain, seed + ": " + tin.PointsOutsideDomain);
            }
        }

        /// <summary> A side that recedes step by step, each point less than its depth behind the border through the others: the search has to follow it down. </summary>
        [Fact]
        public void ABorderThatRecedesStepByStep_IsFollowed()
        {
            var random = new Random(3);
            var behind = new double[1025];
            for (int step = 512; step > 0; step /= 2)
                for (int i = step; i < 1024; i += 2 * step) behind[i] = 0.5 * (behind[i - step] + behind[i + step]) + 0.019;
            List<Vector3d> points = Grid(1025, 9, 0, 0, 0, Stored.Doubles);
            for (int i = 0; i < 1025; ++i) points[9 * i] = new Vector3d(i, behind[i], 20 * random.NextDouble());
            var tin = new TerrainScatteredTIN(points) { MaxError = 0.1 };
            Assert.True(tin.Compute(), tin.Message);
            double worst = WorstByOwnSpacing(tin.Result, points);
            Assert.True(worst <= 0.1 + 1e-6, worst.ToString());
            AssertCovers(tin, points);
        }

        /// <summary> Lines that nearly meet in one point give pieces of micrometres. Bending the border must not move them, whatever else it does. </summary>
        [Fact]
        public void NearlyConcurrentLinesAtTheSide_StayWhereTheyAre()
        {
            for (int seed = 0; seed < 150; ++seed) {
                var random = new Random(seed);
                double angle = 6.283 * random.NextDouble(), c = Math.Cos(angle), s = Math.Sin(angle), x0 = 570000, y0 = 5700000;
                Vector2d P(double u, double v) => new Vector2d(x0 + c * u - s * v, y0 + s * u + c * v);
                List<Vector3d> points = Grid(13, 10, angle, x0, y0, Stored.Doubles, 5);
                double size = Math.Pow(10, -5 - random.NextDouble()), u0 = 6 + 3 * random.NextDouble(), v0 = 0.3 + 3 * random.NextDouble();
                var lines = new List<TerrainBreakline>();
                for (int i = 0; i < 5; ++i) {
                    double a = 0.3 + 0.55 * i, du = Math.Cos(a), dv = Math.Sin(a), ju = size * random.NextDouble(), jv = size * random.NextDouble();
                    lines.Add(new TerrainBreakline(new[] { P(u0 + ju - 0.25 * du, v0 + jv - 0.25 * dv), P(u0 + ju + 2 * du, v0 + jv + 2 * dv) }.Select(p => new Vector3d(p.x, p.y, 1)), TerrainBreaklineHeights.FromInput));
                }
                Vector2d[] hole = { P(1.1, -1), P(2.9, -1), P(2.9, 1.5), P(1.1, 1.5) };
                var tin = new TerrainScatteredTIN(points) { MaxError = 0.1, Holes = new[] { hole }, Breaklines = lines, CheckLineHeights = false };
                Assert.True(tin.Compute(), seed + ": " + tin.Status + " " + tin.Message);
                Assert.True(tin.MaxErrorMet, seed.ToString());
                Assert.True(points.Count(p => InRing(hole, p.xy)) == tin.PointsOutsideDomain, seed + ": " + tin.PointsOutsideDomain);
                double length = tin.BreaklineEdges.Sum(e => tin.Result.GetVertex(e.a).xy.Distance(tin.Result.GetVertex(e.b).xy));
                Assert.True(Math.Abs(length - 5 * 2.25) < 1e-4, seed + ": " + length);
                foreach (Index2i e in tin.BreaklineEdges)
                    foreach (int v in new[] { e.a, e.b }) {
                        Vector2d p = tin.Result.GetVertex(v).xy;
                        double off = lines.Min(l => Math.Sqrt(new Segment2d(l.Points[0], l.Points[1]).DistanceSquared(p)));
                        Assert.True(off < 3e-6, seed + ": " + off);
                    }
            }
        }

        static double ToRing(Vector2d[] ring, Vector2d p) => Enumerable.Range(0, ring.Length).Min(i => Math.Sqrt(new Segment2d(ring[i], ring[(i + 1) % ring.Length]).DistanceSquared(p)));

        static bool InRing(Vector2d[] ring, Vector2d p) => new Polygon2d(ring).Contains(p);

        /// <summary>
        /// Outlines in and beside the strip where the border runs: just outside it (which changes nothing), from corner to corner, through every point of the outer
        /// row, and a little inside of it, which cuts the row off, and exactly that is reported.
        /// </summary>
        [Fact]
        public void OutlinesAlongTheBorder_CutNothingElse()
        {
            foreach (Stored stored in new[] { Stored.Doubles, Stored.Millimetres, Stored.Centimetres })
                for (int seed = 0; seed < 8; ++seed) {
                    double angle = 0.05 + 0.77 * seed;
                    List<Vector3d> points = Grid(16, 12, angle, 570000, 5700000, stored, 5);
                    Vector2d At(int i, int j) => points[12 * i + j].xy;
                    Vector2d[] corners = { At(0, 0), At(15, 0), At(15, 11), At(0, 11) };
                    Vector2d[] row = Enumerable.Range(0, 15).Select(i => At(i, 0)).Concat(Enumerable.Range(0, 11).Select(j => At(15, j)))
                        .Concat(Enumerable.Range(0, 15).Select(i => At(15 - i, 11))).Concat(Enumerable.Range(0, 11).Select(j => At(0, 11 - j))).ToArray();
                    var plain = new TerrainScatteredTIN(points) { MaxError = 0.1 };
                    Assert.True(plain.Compute());
                    Vector2d middle = 0.25 * (corners[0] + corners[1] + corners[2] + corners[3]);
                    Vector2d[] around = corners.Select(p => middle + 1.002 * (p - middle)).ToArray();
                    foreach (Vector2d[] outline in new[] { around, corners, row }) {
                        var tin = new TerrainScatteredTIN(points) { MaxError = 0.1, Outline = outline };
                        Assert.True(tin.Compute(), tin.Status + " " + tin.Message);
                        Assert.True(tin.MaxErrorMet && tin.AchievedError <= 0.1 * (1 + 1e-9));
                        if (outline != around) {
                            // (Rounded points of the row lie on both sides of the straight way from corner to corner. The outline cuts those in front of it off:
                            // it is within MaxError of a surface that is within MaxError of them.)
                            double worst = WorstAtBorder(tin.Result, points, 0.0199);
                            Assert.True(worst <= 2 * 0.1 + 1e-6, stored + " " + seed + ": " + worst);
                            continue;
                        }
                        Assert.Equal(plain.Result.Vertices().OrderBy(v => v.x).ThenBy(v => v.y), tin.Result.Vertices().OrderBy(v => v.x).ThenBy(v => v.y));
                        Assert.Equal(0, tin.PointsOutsideDomain);
                        Assert.True(WorstAtBorder(tin.Result, points, 0.0199) <= 0.1 + 1e-6);
                        AssertCovers(tin, points);
                    }
                    Vector2d[] inside = corners.Select(p => middle + 0.995 * (p - middle)).ToArray();
                    var cut = new TerrainScatteredTIN(points) { MaxError = 0.1, Outline = inside };
                    Assert.True(cut.Compute());
                    Assert.Equal(2 * 16 + 2 * 10, cut.PointsOutsideDomain);
                    Assert.True(cut.MaxErrorMet);
                    // (the surface between the last two rows is at most as steep as the hills)
                    Assert.True(WorstAtBorder(cut.Result, points, 0.05) <= 0.1 + 0.05, "" + WorstAtBorder(cut.Result, points, 0.05));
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
                Vector2d[] hole = { points[30].xy + new Vector2d(0.4, 0.3), points[200].xy, points[700].xy + new Vector2d(0.1, 0.2), new Vector2d(2900, 5000) };
                TerrainScatteredTIN Holed(double scale)
                {
                    var tin = new TerrainScatteredTIN(points.Select(p => scale * p).ToList()) { MaxError = scale * 0.1, Holes = new[] { hole.Select(p => scale * p).ToArray() } };
                    Assert.True(tin.Compute(), tin.Message);
                    return tin;
                }
                TerrainScatteredTIN holed = Holed(1);
                foreach (int k in new[] { -20, 10, 40 }) {
                    double scale = Math.Pow(2, k);
                    TerrainScatteredTIN other = Holed(scale);
                    Assert.Equal(holed.Result.Vertices().Select(p => scale * p), other.Result.Vertices());
                    Assert.Equal(holed.Result.Triangles(), other.Result.Triangles());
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
