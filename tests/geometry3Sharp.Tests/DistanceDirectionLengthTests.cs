using System;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// The distances of lines, rays and segments in 3D and of a point and a box: they agree with the closest points they
    /// return, also for directions whose length is not quite 1 (the constructors accept 5e-9 off, the float types give 1e-7), for a
    /// segment that is a point and for parameters whose squares are much larger than the distance (#3916: B15, B20, B25, B32, B36,
    /// B38, B54, B57, B58, B59)
    /// </summary>
    public class DistanceDirectionLengthTests
    {
        const double Inf = double.PositiveInfinity;

        static Vector3d Rnd(Random r) { return new Vector3d(2 * r.NextDouble() - 1, 2 * r.NextDouble() - 1, 2 * r.NextDouble() - 1); }

        // (a cast to decimal keeps 15 digits only: in two parts, all of them)
        static decimal Dec(double x) { double high = (float)x; return (decimal)high + (decimal)(x - high); }

        // the distance of c0 + s0 d0 and c1 + s1 d1 in 128-bit decimals, for directions of any length; an angle below 1e-8 counts as
        // parallel, as in the library. The minimum is inside of both ranges or at a finite end of one of them
        static double Truth(Vector3d c0, Vector3d d0, double lo0, Vector3d c1, Vector3d d1, double lo1, double hi1)
        {
            decimal[] w = { Dec(c0.x) - Dec(c1.x), Dec(c0.y) - Dec(c1.y), Dec(c0.z) - Dec(c1.z) };
            decimal[] u = { Dec(d0.x), Dec(d0.y), Dec(d0.z) }, v = { Dec(d1.x), Dec(d1.y), Dec(d1.z) };
            decimal Dot(decimal[] a, decimal[] b) => a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
            decimal uu = Dot(u, u), uv = Dot(u, v), vv = Dot(v, v), uw = Dot(u, w), vw = Dot(v, w), best = decimal.MaxValue;
            void Try(decimal s, decimal t)
            {
                decimal[] p = { w[0] + s * u[0] - t * v[0], w[1] + s * u[1] - t * v[1], w[2] + s * u[2] - t * v[2] };
                best = Math.Min(best, Dot(p, p));
            }
            decimal In(decimal x, double lo, double hi) => (double)x < lo ? (decimal)lo : (double)x > hi ? (decimal)hi : x;
            decimal det = uu * vv - uv * uv;
            if (det > 1e-16m * uu * vv) {
                decimal s = (uv * vw - vv * uw) / det, t = (uu * vw - uv * uw) / det;
                if ((double)s >= lo0 && (double)t >= lo1 && (double)t <= hi1) Try(s, t);
            }
            if (!double.IsInfinity(lo0)) Try((decimal)lo0, vv == 0 ? 0 : In((vw + (decimal)lo0 * uv) / vv, lo1, hi1));
            Try(In(((decimal)lo1 * uv - uw) / uu, lo0, Inf), (decimal)lo1);
            if (!double.IsInfinity(hi1)) Try(In(((decimal)hi1 * uv - uw) / uu, lo0, Inf), (decimal)hi1);
            return Math.Sqrt((double)best);
        }

        // every class on the same two objects, against the 128-bit decimal answer
        static void CheckAll(Vector3d c0, Vector3d d0, Vector3d c1, Vector3d d1, double extent, double tol, string label)
        {
            var line = new Line3d(c0, d0); var ray = new Ray3d(c0, d0, true); var ray1 = new Ray3d(c1, d1, true); var seg = new Segment3d(c1, d1, extent);
            void Check(string name, double lo0, double lo1, double hi1, double sqr, double s0, double s1, Vector3d p0, Vector3d p1)
            {
                double truth = Truth(c0, d0, lo0, c1, d1, lo1, hi1), got = Math.Sqrt(sqr);
                Assert.True(Math.Abs(got - truth) <= tol, $"{label} {name}: {got:R} instead of {truth:R}");
                Assert.True(Math.Abs(p0.Distance(p1) - truth) <= tol, $"{label} {name}: the points are {p0.Distance(p1):R} apart instead of {truth:R}");
                Assert.True((c0 + s0 * d0).Distance(p0) <= tol && (c1 + s1 * d1).Distance(p1) <= tol, $"{label} {name}: parameters {s0:R}, {s1:R}");
                Assert.True(s0 >= lo0 && s1 >= lo1 && s1 <= hi1, $"{label} {name}: {s0:R}, {s1:R} outside of the range");
            }
            var lr = new DistLine3Ray3(ray1, line).Compute();
            Check("line, ray", -Inf, 0, Inf, lr.DistanceSquared, lr.LineParameter, lr.RayParameter, lr.LineClosest, lr.RayClosest);
            var ls = new DistLine3Segment3(line, seg).Compute();
            Check("line, segment", -Inf, -extent, extent, ls.DistanceSquared, ls.LineParameter, ls.SegmentParameter, ls.LineClosest, ls.SegmentClosest);
            var rr = new DistRay3Ray3(ray, ray1).Compute();
            Check("ray, ray", 0, 0, Inf, rr.DistanceSquared, rr.Ray1Parameter, rr.Ray2Parameter, rr.Ray1Closest, rr.Ray2Closest);
            var rs = new DistRay3Segment3(ray, seg).Compute();
            Check("ray, segment", 0, -extent, extent, rs.DistanceSquared, rs.RayParameter, rs.SegmentParameter, rs.RayClosest, rs.SegmentClosest);
            Assert.Equal(rs.DistanceSquared, DistRay3Segment3.SquaredDistance(ref ray, ref seg, out double t0, out double t1));
            Assert.True(t0 == rs.RayParameter && t1 == rs.SegmentParameter);
        }

        [Theory]
        [InlineData(0.0)] [InlineData(4.9e-9)] [InlineData(-4.9e-9)] [InlineData(1.3e-7)] [InlineData(-0.25)] [InlineData(2.0)]
        public void AnyDirectionLength_GivesTheTrueDistance(double off)
        {
            var r = new Random(3916);
            for (int k = 0; k < 3000; ++k) {
                Vector3d d0 = (1 + off) * Rnd(r).Normalized, d1 = (1 - 0.7 * off * r.NextDouble() / 2) * Rnd(r).Normalized;
                if (k % 3 == 0) d1 = (1 + off / 2) * (r.Next(2) == 0 ? d0 : -d0);       // parallel
                double size = Math.Pow(10, r.Next(7)), gap = size * Math.Pow(10, -r.Next(5));
                Vector3d n = (k % 3 == 0) ? d0.Cross(Rnd(r)).Normalized : d0.Cross(d1).Normalized;
                Vector3d c0 = Rnd(r), c1 = c0 + size * (r.NextDouble() - 0.5) * d0 + gap * n + size * (r.NextDouble() - 0.5) * d1;
                CheckAll(c0, d0, c1, d1, size * r.NextDouble(), 1e-8 * gap + 1e-13 * size, $"{k}, size {size}, gap {gap}:");
            }
        }

        [Fact]
        public void SegmentThatIsAPoint_GivesTheTrueDistance()
        {
            var r = new Random(59);
            for (int k = 0; k < 3000; ++k) {
                Vector3d d = (k % 2 == 0 ? 1 : 1 + 4e-9) * Rnd(r).Normalized;
                double along = 1e6 * (r.NextDouble() - 0.3), gap = Math.Pow(10, -r.Next(5));
                CheckAll(Vector3d.Zero, d, along * d + gap * d.Cross(Rnd(r)).Normalized, Vector3d.Zero, 0, 1e-9, $"{k}, gap {gap}:");
            }
        }

        [Fact]
        public void RayInsideACollinearSegment_IsAtDistanceZero()
        {
            // B57 and B58: the squared parameters are 1e13 and more, the distance is 0
            var r = new Random(57);
            for (int k = 0; k < 3000; ++k) {
                Vector3d d = (k == 0) ? Vector3d.AxisX : Rnd(r).Normalized;
                double extent = (k == 0) ? 1e8 : 7e6 * (0.1 + r.NextDouble());
                CheckAll((k == 0) ? -1 * d : (r.NextDouble() - 0.5) * extent * d, d, Vector3d.Zero, r.Next(2) == 0 ? d : -d, extent, 1e-7, $"{k}:");
            }
        }

        [Fact]
        public void ShallowSkewLines_CloseFarFromTheirOrigins()
        {
            // origins 1 apart, closest points 50 away with a gap of 0.01: the squared parameters cancel, the squared origin distance alone
            // does not show it
            var r = new Random(65);
            for (int k = 0; k < 3000; ++k) {
                Vector3d d0 = Rnd(r).Normalized, side = d0.Cross(Rnd(r)).Normalized, n = d0.Cross(side);
                double angle = 0.015 + 0.02 * r.NextDouble();
                Vector3d d1 = (Math.Cos(angle) * d0 - Math.Sin(angle) * side).Normalized;
                CheckAll(Vector3d.Zero, d0, side + 0.01 * n, d1, 100, 1e-13, $"{k}, angle {angle}:");
            }
        }

        [Fact]
        public void FloatDirections_GiveTheTrueDistance()
        {
            // B25: Segment3f and Ray3f have directions that are 1e-7 off
            Segment3d s = new Segment3f(Vector3f.Zero, new Vector3f(19, 20, 20).Normalized, 2e6f);
            Vector3d u = s.Direction, n = u.Cross(Vector3d.AxisX).Normalized, v = u.Cross(n).Normalized;
            Assert.True(Math.Abs(u.LengthSquared - 1) > 1e-8);
            var q = new DistLine3Segment3(new Line3d(1e6 * u + 5000 * n, v), s).Compute();
            Assert.Equal(5000, q.Get(), 6);
            Assert.Equal(5000, q.LineClosest.Distance(q.SegmentClosest), 6);
        }

        [Fact]
        public void EveryFrame_TheSameDistance()
        {
            foreach (Similarity s in Similarity.All()) {
                var r = new Random(15);
                for (int k = 0; k < 200; ++k) {
                    Vector3d c0 = Rnd(r), d0 = (1 + 3e-9) * Rnd(r).Normalized, c1 = Rnd(r), d1 = (k % 4 == 0) ? Vector3d.Zero : (1 - 4e-9) * Rnd(r).Normalized;
                    double extent = 2 * r.NextDouble();
                    double a = new DistRay3Segment3(new Ray3d(c0, d0, true), new Segment3d(c1, d1, extent)).Get();
                    double b = new DistRay3Segment3(new Ray3d(s.Apply(c0), s.ApplyDirection(d0), true), new Segment3d(s.Apply(c1), s.ApplyDirection(d1), s.Scale * extent)).Get();
                    if (s.IsExact) Assert.True(b == s.Scale * a, $"{s.Name}, {k}");
                    else Assert.True(Math.Abs(b / s.Scale - a) < 1e-10 + 100 * s.Resolution(1), $"{s.Name}, {k}: {b / s.Scale} instead of {a}");
                }
            }
        }

        // ---- boxes ----------------------------------------------------------------------------------------------------

        [Theory]
        [InlineData(0.0)] [InlineData(1e-7)] [InlineData(-3e-4)] [InlineData(1.5)]
        public void BoxAxesOfAnyLength_GiveTheTrueDistance(double off)
        {
            var r = new Random(36);
            for (int k = 0; k < 3000; ++k) {
                double size = Math.Pow(10, r.Next(7));
                Vector3d x = Rnd(r).Normalized, y = x.Cross(Rnd(r)).Normalized, z = x.Cross(y), c = Rnd(r);
                double lx = 1 + off, ly = 1 - off / 3, lz = 1 + off / 2;
                Vector3d e = size * new Vector3d(r.NextDouble(), r.NextDouble(), k % 5 == 0 ? 0 : r.NextDouble()), p = 2 * size * Rnd(r);
                var box = new Box3d(c, lx * x, ly * y, lz * z, e);
                Vector3d near = new Vector3d(MathUtil.Clamp(p.x, -e.x * lx, e.x * lx), MathUtil.Clamp(p.y, -e.y * ly, e.y * ly), MathUtil.Clamp(p.z, -e.z * lz, e.z * lz));
                Vector3d q = c + p.x * x + p.y * y + p.z * z, closest = c + near.x * x + near.y * y + near.z * z;
                Assert.True(Math.Abs(Math.Sqrt(box.DistanceSquared(q)) - near.Distance(p)) < 1e-14 * size + 1e-15 && box.ClosestPoint(q).Distance(closest) < 1e-14 * size + 1e-15, $"3D {k}");

                if (off != 0 && near == p) Assert.True(box.ClosestPoint(q) == q && box.DistanceSquared(q) == 0, $"3D {k}: inside");
                double angle = 7 * r.NextDouble();
                Vector2d x2 = new Vector2d(Math.Cos(angle), Math.Sin(angle)), y2 = x2.Perp, c2 = c.xy;
                var box2 = new Box2d(c2, lx * x2, ly * y2, e.xy);
                Vector2d q2 = c2 + p.x * x2 + p.y * y2, closest2 = c2 + near.x * x2 + near.y * y2;
                double truth = near.xy.Distance(p.xy);
                var d = new DistPoint2Box2(q2, box2).Compute();
                Assert.True(Math.Abs(d.Get() - truth) < 1e-14 * size + 1e-15 && d.BoxClosest.Distance(closest2) < 1e-14 * size + 1e-15, $"2D {k}: {d.Get()} instead of {truth}");
                if (off != 0 && near.xy == p.xy) Assert.True(d.BoxClosest == q2 && d.DistanceSquared == 0, $"2D {k}: inside");
                Assert.True(box2.DistanceSquared(q2) == d.DistanceSquared && box2.ClosestPoint(q2) == d.BoxClosest, $"2D {k}: Box2d differs from DistPoint2Box2");
            }
        }

        [Fact]
        public void BoxOfASegmentThatIsAPoint_IsThatPoint()
        {
            // B38: both axes have length 0
            var p = new Vector2d(1, 2);
            var box = new Box2d(new Segment2d(p, p));
            var d = new DistPoint2Box2(new Vector2d(4, 6), box).Compute();
            Assert.Equal(25, d.DistanceSquared, 12);
            Assert.Equal(p, d.BoxClosest);
            Assert.Equal(25, box.DistanceSquared(new Vector2d(4, 6)), 12);
            Assert.Equal(p, box.ClosestPoint(new Vector2d(4, 6)));
            Assert.Equal(0, new DistPoint2Box2(p, box).GetSquared());
            var box3 = new Box3d(new Vector3d(1, 2, 3), Vector3d.AxisX, Vector3d.Zero, Vector3d.Zero, new Vector3d(2, 0, 0));
            Assert.Equal(1 + 16 + 25, box3.DistanceSquared(new Vector3d(4, 6, 8)), 12);
            Assert.Equal(new Vector3d(3, 2, 3), box3.ClosestPoint(new Vector3d(4, 6, 8)));
        }

        [Fact]
        public void BoxWithOneUnevenAxis_GivesTheTrueDistance()
        {
            Vector3d[] axis = { Vector3d.AxisX, Vector3d.AxisY, Vector3d.AxisZ };
            for (int i = 0; i < 3; ++i) {
                foreach (double length in new[] { 0.5, 1 + 1e-6, 0 }) {
                    Vector3d[] a = { axis[0], axis[1], axis[2] };
                    a[i] = length * axis[i];
                    var box = new Box3d(Vector3d.Zero, a[0], a[1], a[2], Vector3d.One);
                    // inside for the other two axes, 3 away from the center along the uneven one
                    Vector3d p = 0.25 * Vector3d.One; p[i] = 3;
                    Vector3d closest = 0.25 * Vector3d.One; closest[i] = length;
                    Assert.Equal((3 - length) * (3 - length), box.DistanceSquared(p), 12);
                    Assert.True(box.ClosestPoint(p).Distance(closest) < 1e-14, $"axis {i}, length {length}: {box.ClosestPoint(p)}");
                    if (i == 2) continue;
                    var box2 = new Box2d(Vector2d.Zero, a[0].xy, a[1].xy, Vector2d.One);
                    Assert.Equal((3 - length) * (3 - length), box2.DistanceSquared(p.xy), 12);
                    Assert.True(box2.ClosestPoint(p.xy).Distance(closest.xy) < 1e-14, $"2D, axis {i}, length {length}: {box2.ClosestPoint(p.xy)}");
                }
            }
        }

        [Fact]
        public void PointInsideAFloatBox_IsItsOwnClosestPoint()
        {
            // B36
            Vector2f x = new Vector2f(1, 3).Normalized;
            Box2d box = new Box2f(Vector2f.Zero, x, x.Perp, new Vector2f(1e6f, 1e6f));
            Vector2d p = 5e5 * box.AxisX;
            var d = new DistPoint2Box2(p, box).Compute();
            Assert.Equal(0, d.DistanceSquared);
            Assert.Equal(p, d.BoxClosest);
        }
    }
}
