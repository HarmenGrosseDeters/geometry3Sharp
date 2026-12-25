using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    // Bug hunt wave R4b (#3930): boxes with axes that are no unit vectors, negative extents, and a refit that forgot the old box
    public class OrientedBoxFixesTests
    {
        static void AssertValid(Box3d box, double tolerance, string what)
        {
            Assert.True(Math.Abs(box.AxisX.Length - 1) <= tolerance && Math.Abs(box.AxisY.Length - 1) <= tolerance &&
                Math.Abs(box.AxisZ.Length - 1) <= tolerance, what + ": axes of length 1");
            Assert.True(Math.Abs(box.AxisX.Dot(box.AxisY)) <= tolerance && Math.Abs(box.AxisY.Dot(box.AxisZ)) <= tolerance &&
                Math.Abs(box.AxisZ.Dot(box.AxisX)) <= tolerance, what + ": perpendicular axes");
            Assert.True(box.Extent.x >= 0 && box.Extent.y >= 0 && box.Extent.z >= 0, what + ": extents " + box.Extent);
        }

        static double Handedness(Box3d box) { return box.AxisX.Cross(box.AxisY).Dot(box.AxisZ); }

        static Box3d Turned(Vector3d center, Vector3d extent, Vector3d axis, double angle)
        {
            Matrix3d m = Matrix3d.AxisAngleD(axis.Normalized, angle);
            return new Box3d(center, m.Column(0), m.Column(1), m.Column(2), extent);
        }

        // ---- segments that are a point

        [Fact]
        public void Box2_OfAPointSegment()
        {
            var p = new Vector2d(1, 2);
            var box = new Box2d(new Segment2d(p, p));
            Assert.Equal(Vector2d.Zero, box.Extent);
            Assert.Equal(Vector2d.AxisX, box.AxisX);
            Assert.Equal(Vector2d.AxisY, box.AxisY);
            Assert.True(box.Contains(p));
            Assert.False(box.Contains(new Vector2d(100, 100)));
            Assert.Equal(25, box.DistanceSquared(new Vector2d(4, 6)), 12);

            Box2d grown = box;
            grown.Contain(new Vector2d(4, 6));
            Assert.Equal(new Vector2d(2.5, 4), grown.Center);
            Assert.Equal(new Vector2d(1.5, 2), grown.Extent);

            var q = new Vector2d(9, 2);
            var other = new Box2d(new Segment2d(q, q));
            Box2d merged = Box2d.Merge(ref box, ref other);
            Assert.Equal(new Vector2d(5, 2), merged.Center);
            Assert.Equal(new Vector2d(4, 0), merged.Extent);
        }

        [Fact]
        public void Box3_OfAPointSegment()
        {
            var p = new Vector3d(1, 2, 3);
            var box = new Box3d(new Segment3d(p, p));
            AssertValid(box, 0, "point");
            Assert.Equal(1.0, Handedness(box));
            Assert.Equal(Vector3d.Zero, box.Extent);
            Assert.True(box.Contains(p));
            Assert.False(box.Contains(new Vector3d(1, 2, 8)));
            Assert.Equal(25, box.DistanceSquared(new Vector3d(1, 2, 8)), 12);
        }

        [Fact]
        public void Boxes_OfOtherSegments_AreUnchanged()
        {
            var box2 = new Box2d(new Segment2d(new Vector2d(1, 1), new Vector2d(1, 5)));
            Assert.Equal(new Vector2d(0, 1), box2.AxisX);
            Assert.Equal(new Vector2d(-1, 0), box2.AxisY);
            Assert.Equal(new Vector2d(2, 0), box2.Extent);
            var box3 = new Box3d(new Segment3d(new Vector3d(1, 1, 1), new Vector3d(5, 1, 1)));
            Assert.Equal(Vector3d.AxisX, box3.AxisZ);
            Assert.Equal(new Vector3d(0, 0, 2), box3.Extent);
        }

        // the two trees that use these boxes: same distances as brute force on curves with repeated points
        [Fact]
        public void Trees_OfCurvesWithRepeatedPoints_MatchBruteForce()
        {
            var random = new Random(39304);
            double next() { return 10 * random.NextDouble(); }
            for (int k = 0; k < 300; ++k) {
                int n = random.Next(3, 12);
                var points = new List<Vector3d>();
                while (points.Count < n) {
                    var p = new Vector3d(next(), next(), next());
                    for (int repeats = random.Next(1, 4); repeats > 0; --repeats)
                        points.Add(p);
                }
                var curve = new DCurve3(points, k % 2 == 0);
                var tree3 = new DCurve3BoxTree(curve);
                var polygon = new Polygon2d(points.Select(p => p.xy));
                var tree2 = new Polygon2dBoxTree(polygon);
                for (int i = 0; i < 10; ++i) {
                    var q = new Vector3d(next(), next(), next());
                    double best3 = double.MaxValue, best2 = double.MaxValue;
                    for (int j = 0; j < curve.SegmentCount; ++j)
                        best3 = Math.Min(best3, curve.GetSegment(j).DistanceSquared(q));
                    for (int j = 0; j < polygon.VertexCount; ++j)
                        best2 = Math.Min(best2, polygon.Segment(j).DistanceSquared(q.xy));
                    Assert.Equal(best3, tree3.SquaredDistance(q, out _, out _), 10);
                    Assert.Equal(best2, tree2.SquaredDistance(q.xy, out _, out _), 10);
                }
            }
        }

        // ---- boxes of an empty axis-aligned box

        [Fact]
        public void Box2_OfAnEmptyAxisAlignedBox()
        {
            var box = new Box2d(AxisAlignedBox2d.Empty);
            Assert.Equal(Vector2d.Zero, box.Extent);
            Assert.Equal(Vector2d.Zero, box.Center);
            var boxF = new Box2f(AxisAlignedBox2f.Empty);
            Assert.Equal(Vector2f.Zero, boxF.Extent);
            Assert.Equal(Vector2f.Zero, boxF.Center);

            // two boxes side by side: their intersection is empty in x only. As in 3D
            var gap = new AxisAlignedBox2d() { Min = new Vector2d(5, 0), Max = new Vector2d(3, 2) };
            Assert.Equal(new Vector2d(0, 1), new Box2d(gap).Extent);
            Assert.Equal(new Vector2d(4, 1), new Box2d(gap).Center);
            var gapF = new AxisAlignedBox2f() { Min = new Vector2f(0, 5), Max = new Vector2f(2, 3) };
            Assert.Equal(new Vector2f(1, 0), new Box2f(gapF).Extent);
            Assert.Equal(new Vector2f(1, 4), new Box2f(gapF).Center);

            var gapY = new AxisAlignedBox2d() { Min = new Vector2d(0, 5), Max = new Vector2d(2, 3) };
            Assert.Equal(new Vector2d(1, 0), new Box2d(gapY).Extent);
            var gapX = new AxisAlignedBox2f() { Min = new Vector2f(5, 0), Max = new Vector2f(3, 2) };
            Assert.Equal(new Vector2f(0, 1), new Box2f(gapX).Extent);

            var full = new Box2d(new AxisAlignedBox2d(1, 2, 5, 4));
            Assert.Equal(new Vector2d(2, 1), full.Extent);
            Assert.Equal(new Vector2d(3, 3), full.Center);
        }

        // ---- Contain(points)

        [Fact]
        public void Contain_OfPoints_KeepsTheOldBox()
        {
            var random = new Random(39305);
            double next() { return 6 * random.NextDouble() - 3; }
            for (int k = 0; k < 500; ++k) {
                Box3d box = Turned(new Vector3d(next(), next(), next()), new Vector3d(1, 0.5, 2), new Vector3d(1, next(), 2), 30 * next());
                var points = new List<Vector3d>();
                for (int i = random.Next(0, 5); i > 0; --i)
                    points.Add(new Vector3d(next(), next(), next()));
                Box3d all = box, each = box;
                all.Contain(points);
                foreach (Vector3d p in points)
                    each.Contain(p);
                Assert.True(all.Center.EpsilonEqual(each.Center, 1e-13) && all.Extent.EpsilonEqual(each.Extent, 1e-13), "case " + k);
                Assert.Equal(box.AxisX, all.AxisX);
            }
            var unit = new Box3d(Vector3d.Zero, Vector3d.One);
            unit.Contain(new List<Vector3d>() { new Vector3d(3, 0, 0) });
            Assert.Equal(new Vector3d(1, 0, 0), unit.Center);
            Assert.Equal(new Vector3d(2, 1, 1), unit.Extent);
        }

        [Fact]
        public void FitExtents_ForgetsTheOldBox()
        {
            var box = new Box3d(Vector3d.Zero, new Vector3d(10, 10, 10));
            box.FitExtents(new List<Vector3d>() { new Vector3d(1, 2, 3), new Vector3d(3, 8, 3), new Vector3d(2, 5, 4) });
            Assert.Equal(new Vector3d(2, 5, 3.5), box.Center);
            Assert.Equal(new Vector3d(1, 3, 0.5), box.Extent);
            Box3d before = box;
            box.FitExtents(new List<Vector3d>());
            Assert.Equal(before, box);
        }

        // ---- Scale

        static readonly double[] Factors = { 1, 2, -1, 0.5, 0, -3, 1e-9, 1e6 };

        // the scaled box is the image of the box: its corners are inside the result, and where the edges stay perpendicular the
        // corners of the result are the scaled corners
        [Fact]
        public void Scale_HoldsTheScaledBox()
        {
            var random = new Random(39306);
            double next() { return 2 * random.NextDouble() - 1; }
            for (int k = 0; k < 4000; ++k) {
                Vector3d s = new Vector3d(Factors[random.Next(8)], Factors[random.Next(8)], Factors[random.Next(8)]);
                Vector3d extent = new Vector3d(random.Next(3), random.Next(4), 0.1 + random.NextDouble());
                Box3d box = Turned(new Vector3d(next(), next(), next()), extent, new Vector3d(next(), next(), next()), 180 * next());
                if (k % 3 == 1)
                    box.AxisZ = -box.AxisZ;      // left-handed
                Box3d result = box;
                result.Scale(s);
                string what = "case " + k + ", factors " + s;
                AssertValid(result, 1e-14, what);
                Assert.Equal(Handedness(box), Handedness(result), 12);
                double size = Math.Max(s.MaxAbs, 1e-300);
                Box3d grown = result;
                grown.Expand(1e-14 * size * 8);
                foreach (Vector3d corner in box.ComputeVertices())
                    Assert.True(grown.Contains(corner * s), what);
                // not more than the sum of the scaled edges
                double sum = 0;
                for (int i = 0; i < 3; ++i)
                    sum += box.Extent[i] * (box.Axis(i) * s).Length;
                Assert.True(result.MaxExtent <= sum * (1 + 1e-12), what + ": too large");
            }
        }

        [Fact]
        public void Scale_OfABoxAlongTheAxes_IsExact()
        {
            var rows = new[] { new Vector3d(2, 3, 5), new Vector3d(-1, 1, 1), new Vector3d(1, 1, 0), new Vector3d(-2, -3, -5),
                new Vector3d(1e-9, 1e-9, 1e-9), new Vector3d(0, 0, 7), new Vector3d(0, 0, 0), new Vector3d(-2, -2, -2) };
            foreach (Vector3d s in rows) {
                var box = new Box3d(new Vector3d(2, 1, -1), new Vector3d(1, 2, 3));
                box.Scale(s);
                Assert.Equal(new Box3d(new Vector3d(2, 1, -1) * s, new Vector3d(Math.Abs(s.x), 2 * Math.Abs(s.y), 3 * Math.Abs(s.z))), box);

                // turned by a quarter about z: the first half-extent lies along y
                box = new Box3d(Vector3d.Zero, Vector3d.AxisY, -Vector3d.AxisX, Vector3d.AxisZ, new Vector3d(1, 2, 3));
                box.Scale(s);
                Assert.Equal(new Vector3d(Math.Abs(s.y), 2 * Math.Abs(s.x), 3 * Math.Abs(s.z)), box.Extent);
                Assert.Equal(Vector3d.AxisY, box.AxisX);
                Assert.Equal(-Vector3d.AxisX, box.AxisY);
                Assert.Equal(Vector3d.AxisZ, box.AxisZ);
            }
            var infinite = new Box3d(Vector3d.Zero, new Vector3d(1, double.PositiveInfinity, 1));
            infinite.Scale(new Vector3d(1, 1, 2));
            Assert.Equal(new Vector3d(1, double.PositiveInfinity, 2), infinite.Extent);
        }

        // infinite times 0 is no number, and neither is the middle of an infinite range
        [Fact]
        public void InfiniteBoxes_FlattenedOrGrown_StayValid()
        {
            double inf = double.PositiveInfinity;
            foreach (Vector3d s in new[] { new Vector3d(0, 1, 1), new Vector3d(0, 0, 1), Vector3d.Zero }) {
                var box = new Box3d(Vector3d.Zero, new Vector3d(inf, 2, 3));
                box.Scale(s);
                Assert.Equal(new Box3d(Vector3d.Zero, new Vector3d(0, 2 * s.y, 3 * s.z)), box);
            }
            var slab = new Box3d(Vector3d.Zero, new Vector3d(inf, 1, 1));
            slab.Contain(new List<Vector3d>() { new Vector3d(5, 3, 0), new Vector3d(6, 0, 0) });
            Assert.Equal(new Box3d(new Vector3d(0, 1, 0), new Vector3d(inf, 2, 1)), slab);
        }

        // axes of any length, also 0: the box is Center + x AxisX + y AxisY + z AxisZ with |x| <= Extent.x and so on
        [Fact]
        public void AxesOfAnyLength_ScaleAndContain()
        {
            var random = new Random(39313);
            double next() { return 2 * random.NextDouble() - 1; }
            double[] lengths = { 0, 0.75, 1, 3 };
            for (int k = 0; k < 2000; ++k) {
                Box3d box = Turned(new Vector3d(next(), next(), next()), new Vector3d(1, 2, 3), new Vector3d(next(), next(), next()), 180 * next());
                box.AxisX *= lengths[random.Next(4)]; box.AxisY *= lengths[random.Next(4)]; box.AxisZ *= lengths[random.Next(4)];
                Vector3d s = (k % 4 == 0) ? new Vector3d(0, 0, 1) : (k % 4 == 1) ? new Vector3d(0, 2, 1) : new Vector3d(2 * next(), 2 * next(), 2 * next());
                Box3d scaled = box;
                scaled.Scale(s);
                AssertValid(scaled, 1e-14, "case " + k);
                Box3d larger = scaled;
                larger.Expand(1e-12);
                foreach (Vector3d v in box.ComputeVertices())
                    Assert.True(larger.Contains(s * v), "case " + k + ": corner " + v);

                Box3d grown = box;
                var points = new List<Vector3d>() { box.Center + next() * box.AxisX, box.Center + 5 * box.AxisY };
                grown.Contain(points);
                foreach (Vector3d v in box.ComputeVertices().Concat(points))
                    Assert.True(grown.DistanceSquared(v) < 1e-24, "case " + k + ": " + v);
            }
        }

        // flattened to a line: one axis lies along it, a second one is the old axis furthest from it, made perpendicular
        [Fact]
        public void Scale_ToALine_KeepsAnOldAxis()
        {
            var random = new Random(39312);
            double next() { return 2 * random.NextDouble() - 1; }
            for (int k = 0; k < 500; ++k) {
                Vector3d line = Vector3d.Zero;
                line[k % 3] = 1;
                Box3d box = Turned(Vector3d.Zero, new Vector3d(1, 2, 3), new Vector3d(next(), next(), next()), 180 * next()), result = box;
                result.Scale(0.7 * line);
                AssertValid(result, 1e-14, "case " + k);
                int along = Enumerable.Range(0, 3).Single(i => Math.Abs(result.Axis(i).Dot(line)) > 0.999);
                double least = double.MaxValue;
                for (int i = 0; i < 3; ++i)
                    for (int j = 0; j < 3; ++j)
                        if (i != along)
                            least = Math.Min(least, Math.Abs(line.Cross(box.Axis(j)).Dot(result.Axis(i))));
                Assert.True(least < 1e-12, "case " + k + ": " + least);
            }
        }

        // factors whose squares underflow, and a box without size
        [Fact]
        public void Scale_ExtremeCases()
        {
            Box3d box = Turned(Vector3d.Zero, new Vector3d(1, 2, 3), new Vector3d(1, 2, 3), 40), small = box;
            box.Scale(new Vector3d(1, 2, 4));
            small.Scale(Math.Pow(2, -900) * new Vector3d(1, 2, 4));
            Assert.Equal(new Box3d(Vector3d.Zero, box.AxisX, box.AxisY, box.AxisZ, Math.Pow(2, -900) * box.Extent), small);

            foreach (Vector3d s in new[] { new Vector3d(0, 1, 2), new Vector3d(1, 0, 2), new Vector3d(1, 2, 0), new Vector3d(0, 0, 1), new Vector3d(3, 0, 0) }) {
                var point = new Box3d(new Vector3d(1, 1, 1));
                point.Scale(s);
                Assert.Equal(new Box3d(s), point);
                var stick = new Box3d(Vector3d.Zero, new Vector3d(1, 0, 0));
                stick.Scale(s);
                Assert.Equal(new Box3d(Vector3d.Zero, new Vector3d(s.x, 0, 0)), stick);
            }
        }

        // a uniform factor keeps the axes bit for bit, however small it is
        [Fact]
        public void Scale_ByOneFactor_KeepsTheAxes()
        {
            Box3d box = Turned(new Vector3d(1, 2, 3), new Vector3d(1, 2, 3), new Vector3d(1, 2, 3), 40);
            foreach (double f in new[] { 1e-9, 1e-200, 1e200, -2, 3 }) {
                Box3d scaled = box;
                scaled.Scale(new Vector3d(f, f, f));
                Assert.Equal(new Box3d(f * box.Center, box.AxisX, box.AxisY, box.AxisZ, Math.Abs(f) * box.Extent), scaled);
            }
            var boxF = new Box3f(Vector3f.Zero, new Vector3f(1e7f, 1e7f, 1e7f));      // nanometres to metres
            boxF.Scale(new Vector3f(1e-9f, 1e-9f, 1e-9f));
            Assert.True(boxF.ToAABB().Max.EpsilonEqual(new Vector3f(0.01f, 0.01f, 0.01f), 1e-8f));
            var mirrored = new Box3f(new Vector3f(2, 0, 0), Vector3f.One);
            mirrored.Scale(new Vector3f(-1, 1, 1));
            Assert.Equal(new Box3f(new Vector3f(-2, 0, 0), Vector3f.One), mirrored);
        }

        // a box turned by 45 degrees and stretched twofold in x is a rhombus with half diagonals 2 sqrt 2 and sqrt 2 (half edge
        // sqrt 2.5); a box along one of its edges with half extents sqrt 2.5 and |edge x other| / sqrt 2.5 is the smallest one there
        [Fact]
        public void Scale_OfATurnedBox()
        {
            Box3d box = Turned(Vector3d.Zero, Vector3d.One, Vector3d.AxisZ, 45);
            box.Scale(new Vector3d(2, 1, 1));
            double edge = Math.Sqrt(2.5);
            Assert.Equal(edge + 1.5 / edge, Math.Max(box.Extent.x, box.Extent.y), 12);      // the edge, and the other one along it
            Assert.Equal(2 / edge, Math.Min(box.Extent.x, box.Extent.y), 12);
            Assert.Equal(1.0, box.Extent.z, 12);
        }

        // ---- intervals

        [Fact]
        public void EmptyIntervals_StayEmpty()
        {
            Interval1d scaled = Interval1d.Empty * 0.0;
            Assert.False(scaled.Contains(0));
            scaled.Contain(5);
            Assert.Equal(new Interval1d(5.0), scaled);
            Assert.False((new Interval1d(3.0, 1.0) * 0).Contains(0));
            Assert.Equal(new Interval1d(0.0, 0.0), new Interval1d(1.0, 3.0) * 0);
            Assert.Equal(new Interval1d(-6.0, -2.0), new Interval1d(1.0, 3.0) * -2);

            foreach (Interval1i v in new[] { Interval1i.Empty * 2, Interval1i.Empty * -3, Interval1i.Empty * 0, Interval1i.Empty + 1,
                Interval1i.Empty - 1, -Interval1i.Empty, new Interval1i(3, 1) * 0 })
                Assert.Empty(v.Take(3));
            foreach (Interval1i v in new[] { Interval1i.Infinite * 2, Interval1i.Infinite * -1, Interval1i.Infinite + 5, Interval1i.Infinite - 5 })
                Assert.True(v.a == Interval1i.Infinite.a && v.b == Interval1i.Infinite.b);
            Assert.Equal(new[] { 0 }, Interval1i.Infinite * 0);
            Assert.Equal(new[] { -6, -5, -4, -3, -2 }, new Interval1i(1, 3) * -2);
            Assert.Equal(new[] { 3, 4, 5 }, new Interval1i(1, 3) + 2);
            Assert.Equal(new[] { -1, 0, 1 }, new Interval1i(1, 3) - 2);
        }
    }
}
