using System;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// DistLine3Triangle3, DistSegment3Triangle3 and DistTriangle3Triangle3 for triangles whose corners lie on one line (up to
    /// rounding, or a little more): a line that crosses the extension of that line got the distance 0, however far
    /// away the triangle was (#3916, B33 and B81)
    /// </summary>
    public class DistLine3Triangle3CollinearTests
    {
        // corners on one line through a; the third one is off it by height
        static Triangle3d Sliver(Random r, double height, out Vector3d a, out Vector3d b)
        {
            a = Rnd(r); b = Rnd(r);
            Vector3d side = (b - a).Cross(Rnd(r)).Normalized, c = a + r.NextDouble() * (b - a) + height * side;
            switch (r.Next(3)) {
                case 0: return new Triangle3d(a, b, c);
                case 1: return new Triangle3d(c, a, b);
                default: return new Triangle3d(a, c, b);
            }
        }

        static Vector3d Rnd(Random r) { return new Vector3d(2 * r.NextDouble() - 1, 2 * r.NextDouble() - 1, 2 * r.NextDouble() - 1); }

        static double PointSegment(Vector3d p, Vector3d a, Vector3d b)
        {
            double t = Math.Max(0, Math.Min(1, (p - a).Dot(b - a) / (b - a).LengthSquared));
            return p.Distance(a + t * (b - a));
        }

        // the distance of the line to the segment a b: seen along the line, the line is a point
        static double LineSegment(Line3d l, Vector3d a, Vector3d b)
        {
            Vector3d pa = a - l.Origin, pb = b - l.Origin;
            pa -= pa.Dot(l.Direction) * l.Direction; pb -= pb.Dot(l.Direction) * l.Direction;
            return PointSegment(Vector3d.Zero, pa, pb);
        }

        // the distance of the segments p q and a b: convex along p q, so a ternary search finds it
        static double SegmentSegment(Vector3d p, Vector3d q, Vector3d a, Vector3d b)
        {
            double lo = 0, hi = 1;
            for (int i = 0; i < 90; ++i) {
                double m0 = lo + (hi - lo) / 3, m1 = hi - (hi - lo) / 3;
                if (PointSegment(p + m0 * (q - p), a, b) < PointSegment(p + m1 * (q - p), a, b)) hi = m1; else lo = m0;
            }
            return PointSegment(p + lo * (q - p), a, b);
        }

        [Theory]
        [InlineData(0.0)] [InlineData(1e-16)] [InlineData(1e-15)] [InlineData(1e-14)] [InlineData(1e-13)] [InlineData(1e-12)]
        public void CrossingTheExtension_GivesTheTrueDistance(double height)
        {
            var r = new Random(3916);
            for (int k = 0; k < 20000; ++k) {
                Triangle3d tri = Sliver(r, height, out Vector3d a, out Vector3d b);
                // aimed at the extension of the triangle's line, beyond either end; one in four at the triangle itself
                double at = k % 4 == 0 ? r.NextDouble() : (k % 2 == 0 ? 1 + 20 * r.NextDouble() : -20 * r.NextDouble());
                Vector3d target = a + at * (b - a), d = Rnd(r).Normalized;
                var line = new Line3d(target + 5 * (r.NextDouble() - 0.5) * d, d);
                var q = new DistLine3Triangle3(line, tri).Compute();
                double truth = LineSegment(line, a, b);
                Assert.True(Math.Abs(q.Get() - truth) < 1e-11, $"line {k}: {q.Get()} instead of {truth}");
                Assert.True(Math.Abs(q.LineClosest.Distance(q.TriangleClosest) - truth) < 1e-11 && tri.PointAt(q.TriangleBaryCoords).Distance(q.TriangleClosest) < 1e-11, $"line {k}: points");

                var seg = new Segment3d(target - (0.1 + 3 * r.NextDouble()) * d, target + (0.1 + 3 * r.NextDouble()) * d);
                var s = new DistSegment3Triangle3(seg, tri).Compute();
                truth = SegmentSegment(seg.P0, seg.P1, a, b);
                Assert.True(Math.Abs(s.Get() - truth) < 1e-7, $"segment {k}: {s.Get()} instead of {truth}");
                Assert.True(Math.Abs(s.SegmentClosest.Distance(s.TriangleClosest) - truth) < 1e-7, $"segment {k}: points");
            }
        }

        [Fact]
        public void TriangleThroughTheExtension_GivesTheTrueDistance()
        {
            var r = new Random(81);
            for (int k = 0; k < 5000; ++k) {
                Triangle3d tri = Sliver(r, 0, out Vector3d a, out Vector3d b);
                Vector3d target = a + (2 + 10 * r.NextDouble()) * (b - a), d = Rnd(r).Normalized;
                // an edge of the other triangle crosses the extension, its third corner lies farther away
                var other = new Triangle3d(target - d, target + d, target + (1 + r.NextDouble()) * (b - a));
                double got = new DistTriangle3Triangle3(other, tri).Compute().Get(), back = new DistTriangle3Triangle3(tri, other).Compute().Get();
                double lo = 0, hi = 1;      // (the distance to a triangle is convex along a b)
                for (int i = 0; i < 90; ++i) {
                    double m0 = lo + (hi - lo) / 3, m1 = hi - (hi - lo) / 3;
                    if (new DistPoint3Triangle3(a + m0 * (b - a), other).Get() < new DistPoint3Triangle3(a + m1 * (b - a), other).Get()) hi = m1; else lo = m0;
                }
                double truth = new DistPoint3Triangle3(a + lo * (b - a), other).Get();
                Assert.True(Math.Abs(got - truth) < 1e-6 && Math.Abs(back - truth) < 1e-6, $"{k}: {got} and {back} instead of {truth}");
            }
        }

        [Fact]
        public void CollinearTriangle_FarLineAndSegment()
        {
            // B33 and B81 of #3916
            var tri = new Triangle3d(Vector3d.Zero, new Vector3d(0.1, 0.2, 0.3), new Vector3d(0.3, 0.6, 0.9));
            double expected = Math.Sqrt(19.4 * 19.4 + 29.1 * 29.1);
            var l = new DistLine3Triangle3(new Line3d(new Vector3d(10, 20, 30), Vector3d.AxisX), tri).Compute();
            var s = new DistSegment3Triangle3(new Segment3d(new Vector3d(-1, 20, 30), new Vector3d(21, 20, 30)), tri).Compute();
            Assert.Equal(expected, l.Get(), 9);
            Assert.Equal(expected, l.LineClosest.Distance(l.TriangleClosest), 9);
            Assert.Equal(expected, s.Get(), 9);
            Assert.Equal(expected, s.SegmentClosest.Distance(s.TriangleClosest), 9);
        }

        [Theory]
        [InlineData(1e-2)] [InlineData(1e-4)] [InlineData(1e-6)] [InlineData(1e-8)] [InlineData(1e-10)]
        public void LineThroughAThinTriangle_IsExactlyZero(double height)
        {
            // thin, but not collinear: a line through its inside keeps the distance 0
            var r = new Random(33);
            for (int k = 0; k < 5000; ++k) {
                Vector3d a = Rnd(r), b = Rnd(r), c = a + (0.2 + 0.6 * r.NextDouble()) * (b - a) + height * (b - a).Cross(Rnd(r)).Normalized;
                Vector3d n = (b - a).Cross(c - a).Normalized, d = (n + 0.5 * Rnd(r)).Normalized, hit = (a + b + c) / 3;
                var line = new Line3d(hit - 10 * r.NextDouble() * d, d);
                var q = new DistLine3Triangle3(line, new Triangle3d(a, b, c)).Compute();
                Assert.True(q.GetSquared() == 0, $"{k}: {q.Get()}");
                Assert.True(q.LineClosest.Distance(q.TriangleClosest) < 1e-12 && q.TriangleClosest.Distance(hit) < 1e-12 / height, $"{k}: points");
            }
        }

        [Theory]
        [InlineData(30)] [InlineData(-30)]
        public void ScaledByAPowerOfTwo_TheSameBitForBit(int exponent)
        {
            // (large and small enough that a threshold that does not follow the size decides otherwise)
            double f = Math.Pow(2, exponent);
            var r = new Random(20);
            for (int k = 0; k < 3000; ++k) {
                Triangle3d t = Sliver(r, k % 2 == 0 ? 0 : 1e-5, out Vector3d a, out Vector3d b);
                Vector3d o = a + 3 * r.NextDouble() * (b - a), d = Rnd(r).Normalized;
                var q = new DistLine3Triangle3(new Line3d(o, d), t).Compute();
                var g = new DistLine3Triangle3(new Line3d(f * o, d), new Triangle3d(f * t.V0, f * t.V1, f * t.V2)).Compute();
                Assert.True(g.Get() == f * q.Get() && g.TriangleBaryCoords == q.TriangleBaryCoords && g.LineClosest == f * q.LineClosest, $"{k}: {g.Get()} instead of {f * q.Get()}");
            }
        }

        [Fact]
        public void CollinearTriangle_SameDistanceInEveryFrame()
        {
            foreach (Similarity s in Similarity.All()) {
                var r = new Random(7);
                for (int k = 0; k < 500; ++k) {
                    Triangle3d t = Sliver(r, 0, out Vector3d a, out Vector3d b);
                    Vector3d target = a + (2 + 10 * r.NextDouble()) * (b - a), d = Rnd(r).Normalized;
                    var ts = new Triangle3d(s.Apply(t.V0), s.Apply(t.V1), s.Apply(t.V2));
                    double d0 = new DistLine3Triangle3(new Line3d(target, d), t).Get(), d1 = new DistLine3Triangle3(new Line3d(s.Apply(target), s.ApplyDirection(d)), ts).Get();
                    double e0 = new DistSegment3Triangle3(new Segment3d(target - d, target + d), t).Get();
                    double e1 = new DistSegment3Triangle3(new Segment3d(s.Apply(target - d), s.Apply(target + d)), ts).Get();
                    if (s.IsExact) {
                        Assert.True(d1 == s.Scale * d0 && e1 == s.Scale * e0, $"{s.Name}, {k}");
                    } else {
                        double tol = (1e-7 + 100 * s.Resolution(1)) * s.Scale;
                        Assert.True(Math.Abs(d1 - s.Scale * d0) <= tol && Math.Abs(e1 - s.Scale * e0) <= tol, $"{s.Name}, {k}: {d1} and {e1}, {s.Scale * d0} and {s.Scale * e0} at the origin");
                    }
                }
            }
        }
    }
}
