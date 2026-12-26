using System;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// Lines and segments in the plane at any angle, also just above 1e-4, where 1 - (d0.d1)^2 had lost half of its digits, far
    /// from their origins, and with directions whose length is not quite 1 (#3916: B01, B04, B07, B08, B66)
    /// </summary>
    public class Distance2DirectionTests
    {
        const double Inf = double.PositiveInfinity;

        // (a cast to decimal keeps 15 digits only: in two parts, all of them)
        static decimal Dec(double x) { double high = (float)x; return (decimal)high + (decimal)(x - high); }

        struct Answer { public double Distance; public bool Crossing; public Vector2d Point; }

        // the distance of c0 + s0 d0 (|s0| <= e0) and c1 + s1 d1 (|s1| <= e1) in 128-bit decimals, and where they cross
        static Answer Truth(Vector2d c0, Vector2d d0, double e0, Vector2d c1, Vector2d d1, double e1)
        {
            decimal wx = Dec(c1.x) - Dec(c0.x), wy = Dec(c1.y) - Dec(c0.y), ux = Dec(d0.x), uy = Dec(d0.y), vx = Dec(d1.x), vy = Dec(d1.y);
            decimal uu = ux * ux + uy * uy, vv = vx * vx + vy * vy, cross = ux * vy - uy * vx, best = decimal.MaxValue;
            decimal In(decimal x, double e) => (double)x < -e ? -Dec(e) : (double)x > e ? Dec(e) : x;
            if (cross * cross > 1e-16m * uu * vv) {
                decimal s = (wx * vy - wy * vx) / cross, t = (wx * uy - wy * ux) / cross;
                if (In(s, e0) == s && In(t, e1) == t)
                    return new Answer() { Crossing = true, Point = new Vector2d((double)(Dec(c0.x) + s * ux), (double)(Dec(c0.y) + s * uy)) };
            }
            void Try(decimal s, decimal t)
            {
                decimal x = wx + t * vx - s * ux, y = wy + t * vy - s * uy;
                best = Math.Min(best, x * x + y * y);
            }
            for (int sign = -1; sign <= 1; sign += 2) {
                if (e0 < Inf) { decimal s = sign * Dec(e0); Try(s, In(((s * ux - wx) * vx + (s * uy - wy) * vy) / vv, e1)); }
                if (e1 < Inf) { decimal t = sign * Dec(e1); Try(In(((t * vx + wx) * ux + (t * vy + wy) * uy) / uu, e0), t); }
            }
            if (e0 == Inf && e1 == Inf) Try((wx * ux + wy * uy) / uu, 0);
            return new Answer() { Distance = Math.Sqrt((double)best) };
        }

        // the three classes on the same two objects. tol: for the distances; crossTol: for the place of a crossing
        static void CheckAll(Vector2d c0, Vector2d d0, double e0, Vector2d c1, Vector2d d1, double e1, double tol, double crossTol, string label)
        {
            void Check(string name, double a0, double a1, double sqr, double s0, double s1, Vector2d p0, Vector2d p1)
            {
                Answer truth = Truth(c0, d0, a0, c1, d1, a1);
                Assert.True(Math.Abs(Math.Sqrt(sqr) - truth.Distance) <= tol, $"{label} {name}: {Math.Sqrt(sqr):R} instead of {truth.Distance:R}");
                Assert.True(Math.Abs(p0.Distance(p1) - truth.Distance) <= tol, $"{label} {name}: the points are {p0.Distance(p1):R} apart instead of {truth.Distance:R}");
                Assert.True((c0 + s0 * d0).Distance(p0) <= tol && (c1 + s1 * d1).Distance(p1) <= tol, $"{label} {name}: parameters {s0:R}, {s1:R}");
                Assert.True(Math.Abs(s0) <= a0 && Math.Abs(s1) <= a1, $"{label} {name}: {s0:R}, {s1:R} outside of the range");
                if (truth.Crossing && sqr == 0)
                    Assert.True(p0.Distance(truth.Point) <= crossTol, $"{label} {name}: the crossing is off by {p0.Distance(truth.Point):R}");
            }
            Line2d l0 = new Line2d(c0, d0), l1 = new Line2d(c1, d1); Segment2d g0 = new Segment2d(c0, d0, e0), g1 = new Segment2d(c1, d1, e1);
            var ll = new DistLine2Line2(l0, l1).Compute();
            Check("line, line", Inf, Inf, ll.DistanceSquared, ll.Line1Parameter, ll.Line2Parameter, ll.Line1Closest, ll.Line2Closest);
            var ls = new DistLine2Segment2(l0, g1).Compute();
            Check("line, segment", Inf, e1, ls.DistanceSquared, ls.LineParameter, ls.SegmentParameter, ls.LineClosest, ls.SegmentClosest);
            var ss = new DistSegment2Segment2(g0, g1).Compute();
            Check("segment, segment", e0, e1, ss.DistanceSquared, ss.Segment1Parameter, ss.Segment2Parameter, ss.Segment1Closest, ss.Segment2Closest);
        }

        static Vector2d Dir(double angle, double length = 1) { return length * new Vector2d(Math.Cos(angle), Math.Sin(angle)); }

        [Theory]
        [InlineData(0.0)] [InlineData(4.9e-9)] [InlineData(-4.9e-9)] [InlineData(1.3e-7)] [InlineData(-0.25)] [InlineData(2.0)]
        public void AnyAngleAndDirectionLength_GivesTheTrueDistance(double off)
        {
            var r = new Random(3916);
            for (int k = 0; k < 6000; ++k) {
                double turn = 2 * Math.PI * r.NextDouble(), angle = Math.Pow(10, -6.5 * r.NextDouble()) * (r.Next(2) == 0 ? 1 : -1);
                double size = Math.Pow(10, r.Next(7)), gap = (k % 2 == 0) ? 0 : size * Math.Pow(10, -r.Next(6));
                Vector2d u = Dir(turn), v = (r.Next(2) == 0 ? 1 : -1) * Dir(turn + angle);
                Vector2d c0 = Dir(6 * r.NextDouble()), at = c0 + size * (2 * r.NextDouble() - 1) * u, c1 = at + gap * u.Perp + size * (2 * r.NextDouble() - 1) * v;
                double tol = 1e-15 * (10 * size + 10) / Math.Abs(Math.Sin(angle));
                // (a line meets far away: the gap over the angle)
                CheckAll(c0, (1 + off) * u, size * r.NextDouble(), c1, (1 - 0.3 * off) * v, size * r.NextDouble(),
                         1e-14 * (size + 1) + 1e-14 * gap / Math.Abs(Math.Sin(angle)), tol * (1 + gap / size / Math.Abs(Math.Sin(angle))), $"{k}, angle {angle}, size {size}, gap {gap}:");
            }
        }

        [Theory]
        [InlineData(0.0)] [InlineData(4.9e-9)] [InlineData(1.3e-7)] [InlineData(-0.25)] [InlineData(2.0)]
        public void ParallelObjects_KeepTheirDistance(double off)
        {
            var r = new Random(4);
            for (int k = 0; k < 6000; ++k) {
                Vector2d u = Dir(2 * Math.PI * r.NextDouble()), v = r.Next(2) == 0 ? u : -u;
                double size = Math.Pow(10, r.Next(7)), gap = size * Math.Pow(10, -r.Next(6));
                Vector2d c1 = gap * u.Perp + 3 * size * (2 * r.NextDouble() - 1) * u;
                CheckAll(Vector2d.Zero, (1 + off) * u, size * r.NextDouble(), c1, (1 - 0.3 * off) * v, size * r.NextDouble(), 4e-14 * size, 0, $"{k}, size {size}, gap {gap}:");
            }
        }

        [Fact]
        public void FloatDirections_ParallelLinesApart_AreNotAtDistanceZero()
        {
            // B04, B08: the direction of a Line2f is 1e-8 to 1e-7 too long or too short
            foreach (Vector2f df in new[] { new Vector2f(1, 1).Normalized, new Vector2f(1, 3).Normalized }) {
                Line2d line = new Line2f(Vector2f.Zero, df);
                Vector2d d = ((Vector2d)df).Normalized;
                foreach (double along in new[] { 0.0, 1e3, 1e6 }) {
                    Vector2d c = 10 * d.Perp + along * d;
                    Assert.Equal(10, new DistLine2Line2(line, new Line2d(c, line.Direction)).Get(), 6);
                    Assert.Equal(10, new DistLine2Segment2(line, new Segment2d(c, d, 2)).Get(), 6);
                }
            }
        }

        [Fact]
        public void CrossingJustAboveAngle1eMinus4_IsAtItsPlace()
        {
            // B01, B07, B66: off by up to 9.5e-3, and 8 of 20 crossings of the short segment were not found
            for (int i = 0; i < 20; ++i) {
                double angle = (1.01 + 0.02 * i) * 1e-4, turn = 0.7;
                Vector2d v = Dir(angle), at = new Vector2d(1e6, 0);
                var ll = new DistLine2Line2(new Line2d(Vector2d.Zero, Vector2d.AxisX), new Line2d(at, v)).Compute();
                Assert.True(ll.DistanceSquared == 0 && ll.Line1Closest.Distance(at) < 1e-5 && ll.Line2Closest.Distance(at) < 1e-5, $"line, line {i}: {ll.Line1Closest}");
                Vector2d far = 1e6 * Dir(turn);
                var ls = new DistLine2Segment2(new Line2d(Vector2d.Zero, Dir(turn)), new Segment2d(far, Dir(turn + angle), 1e-3)).Compute();
                Assert.True(ls.DistanceSquared < 1e-18 && Math.Abs(ls.SegmentParameter) < 1e-5, $"line, segment {i}: {ls.Get()}, {ls.SegmentParameter}");
                var ss = new DistSegment2Segment2(new Segment2d(at, Vector2d.AxisX, 1e6 + 100), new Segment2d(1e6 * v, v, 1e6 + 100)).Compute();
                Assert.True(ss.DistanceSquared == 0 && ss.Segment1Closest.Length < 1e-5 && ss.Segment2Closest.Length < 1e-5, $"segment, segment {i}: {ss.Segment1Closest}");
            }
        }

        [Fact]
        public void PowerOfTwoScales_GiveTheSameResultBitForBit_AllSimilaritiesTheSameDistance()
        {
            var r = new Random(12);
            for (int k = 0; k < 60; ++k) {
                double angle = Math.Pow(10, -6 * r.NextDouble()), turn = 6 * r.NextDouble();
                Vector2d c0 = Dir(6 * r.NextDouble()), c1 = 3 * Dir(6 * r.NextDouble()), u = Dir(turn), v = Dir(turn + angle);
                double e0 = 2 * r.NextDouble(), e1 = 2 * r.NextDouble(), length = (k % 2 == 0) ? 1 : 1 + 1e-7;
                double[] Run(Func<Vector2d, Vector2d> point, Func<Vector2d, Vector2d> dir, double scale)
                {
                    Line2d l0 = new Line2d(point(c0), length * dir(u)), l1 = new Line2d(point(c1), dir(v));
                    Segment2d g0 = new Segment2d(l0.Origin, l0.Direction, scale * e0), g1 = new Segment2d(l1.Origin, l1.Direction, scale * e1);
                    var ls = new DistLine2Segment2(l0, g1).Compute(); var ss = new DistSegment2Segment2(g0, g1).Compute(); var ll = new DistLine2Line2(l0, l1).Compute();
                    return new[] { ls.Get() / scale, ss.Get() / scale, ll.Get() / scale, ls.LineParameter / scale, ss.Segment1Parameter / scale, ss.Segment2Parameter / scale, ll.Line1Parameter / scale };
                }
                double[] plain = Run(p => p, d => d, 1);
                foreach (Similarity s in Similarity.All()) {
                    if (s.IsExact) {
                        Assert.Equal(plain, Run(p => s.Scale * p, d => d, s.Scale));
                        continue;
                    }
                    // (only those that stay in the plane)
                    Vector3d x = s.ApplyDirection(Vector3d.AxisX), y = s.ApplyDirection(Vector3d.AxisY);
                    if (x.z != 0 || y.z != 0) continue;
                    double[] moved = Run(p => s.Apply2d(p), d => d.x * x.xy + d.y * y.xy, s.Scale);
                    double tol = 1e-13 * (1 + s.Translation.Length / s.Scale) / angle;
                    for (int i = 0; i < 3; ++i)
                        Assert.True(Math.Abs(plain[i] - moved[i]) <= tol, $"{k} {s} [{i}]: {plain[i]:R}, {moved[i]:R}");
                }
            }
        }

        [Theory]
        [InlineData(1.0)] [InlineData(1 + 1.3e-7)] [InlineData(0.75)] [InlineData(3.0)]
        public void SegmentThatIsAPoint_GivesItsDistance(double length)
        {
            var r = new Random(2);
            for (int k = 0; k < 500; ++k) {
                Vector2d u = Dir(6 * r.NextDouble()), c = 1e3 * r.NextDouble() * Dir(6 * r.NextDouble()); double extent = 10 * r.NextDouble(), along = 30 * r.NextDouble() - 15, gap = r.NextDouble();
                double clamped = MathUtil.Clamp(along, -extent, extent);
                Vector2d p = c + along * u + gap * u.Perp, near = c + clamped * u;
                Segment2d g = new Segment2d(c, length * u, extent / length), point = new Segment2d(p, Vector2d.Zero, 0);
                var a = new DistSegment2Segment2(point, g).Compute(); var b = new DistSegment2Segment2(g, point).Compute(); var l = new DistLine2Segment2(new Line2d(c, length * u), point).Compute();
                Assert.True(Math.Abs(a.Get() - p.Distance(near)) < 1e-11 && a.Segment1Closest == p && a.Segment2Closest.Distance(near) < 1e-11 && Math.Abs(length * a.Segment2Parameter - clamped) < 1e-11, $"{k}");
                Assert.True(a.Get() == b.Get() && b.Segment2Closest == p && b.Segment1Closest == a.Segment2Closest && b.Segment1Parameter == a.Segment2Parameter, $"{k}");
                Assert.True(Math.Abs(l.Get() - gap) < 1e-11 && l.SegmentClosest == p && Math.Abs(length * l.LineParameter - along) < 1e-11, $"{k}");
            }
        }

        [Theory]
        [InlineData(1.0)] [InlineData(1 + 1.3e-7)] [InlineData(0.75)] [InlineData(3.0)]
        public void LineThatIsAPoint_GivesItsDistance(double length)
        {
            // Line2d.FromPoints(p, p) has the direction 0: the distance is that of the point, not 0
            var r = new Random(3);
            for (int k = 0; k < 500; ++k) {
                Vector2d u = Dir(6 * r.NextDouble()), c = 1e3 * r.NextDouble() * Dir(6 * r.NextDouble()); double extent = 10 * r.NextDouble(), along = 30 * r.NextDouble() - 15, gap = r.NextDouble();
                double clamped = MathUtil.Clamp(along, -extent, extent);
                Vector2d p = c + along * u + gap * u.Perp;
                Line2d point = Line2d.FromPoints(p, p), line = new Line2d(c, length * u);
                var s = new DistLine2Segment2(point, new Segment2d(c, length * u, extent / length)).Compute();
                Assert.True(Math.Abs(s.Get() - p.Distance(c + clamped * u)) < 1e-11 && s.LineClosest == p && s.LineParameter == 0 && s.SegmentClosest.Distance(c + clamped * u) < 1e-11 && Math.Abs(length * s.SegmentParameter - clamped) < 1e-11, $"{k}: {s.Get()}");
                var a = new DistLine2Line2(point, line).Compute(); var b = new DistLine2Line2(line, point).Compute();
                Assert.True(Math.Abs(a.Get() - gap) < 1e-11 && a.Line1Closest == p && Math.Abs(length * a.Line2Parameter - along) < 1e-11, $"{k}: {a.Get()}");
                Assert.True(Math.Abs(b.Get() - gap) < 1e-11 && b.Line2Closest == p && Math.Abs(length * b.Line1Parameter - along) < 1e-11, $"{k}: {b.Get()}");
                Line2d other = Line2d.FromPoints(c, c);
                Assert.Equal(p.Distance(c), new DistLine2Line2(point, other).Get(), 11);
                Assert.Equal(p.Distance(c), new DistLine2Segment2(point, new Segment2d(c, Vector2d.Zero, 0)).Get(), 11);
            }
        }

        [Fact]
        public void ReusedObject_GivesTheSameAsANewOne_AlsoAfterInputThatIsNotFinite()
        {
            var r = new Random(6);
            var ll = new DistLine2Line2(new Line2d(Vector2d.Zero, Vector2d.AxisX), new Line2d(Vector2d.Zero, Vector2d.AxisY)).Compute();
            var ls = new DistLine2Segment2(ll.Line, new Segment2d(Vector2d.Zero, Vector2d.AxisY, 1)).Compute();
            var ss = new DistSegment2Segment2(ls.Segment, ls.Segment).Compute();
            for (int k = 0; k < 200; ++k) {
                Vector2d c0 = Dir(6 * r.NextDouble()), c1 = 3 * Dir(6 * r.NextDouble()), u = Dir(6 * r.NextDouble()), v = k % 3 == 0 ? u : Dir(6 * r.NextDouble());
                ll.Line = ls.Line = new Line2d(c0, u); ll.Line2 = new Line2d(c1, v);
                ls.Segment = ss.Segment1 = new Segment2d(c1, v, r.NextDouble()); ss.Segment2 = new Segment2d(c0, u, r.NextDouble());
                var a = new DistLine2Line2(ll.Line, ll.Line2).Compute(); var b = new DistLine2Segment2(ls.Line, ls.Segment).Compute(); var c = new DistSegment2Segment2(ss.Segment1, ss.Segment2).Compute();
                ll.Compute(); ls.Compute(); ss.Compute();
                Assert.True(ll.DistanceSquared == a.DistanceSquared && ll.Line1Closest == a.Line1Closest && ll.Line2Closest == a.Line2Closest && ll.Line1Parameter == a.Line1Parameter && ll.Line2Parameter == a.Line2Parameter);
                Assert.True(ls.DistanceSquared == b.DistanceSquared && ls.LineClosest == b.LineClosest && ls.SegmentClosest == b.SegmentClosest && ls.LineParameter == b.LineParameter && ls.SegmentParameter == b.SegmentParameter);
                Assert.True(ss.DistanceSquared == c.DistanceSquared && ss.Segment1Closest == c.Segment1Closest && ss.Segment2Closest == c.Segment2Closest && ss.Segment1Parameter == c.Segment1Parameter && ss.Segment2Parameter == c.Segment2Parameter);
            }

            // the closest points of an earlier query stayed when nothing could be computed
            var t = new Triangle3d(new Vector3d(1, 1, 1), new Vector3d(2, 1, 1), new Vector3d(1, 2, 1));
            var bad = new Triangle3d(new Vector3d(double.NaN, 0, 0), t.V1, t.V2);
            bad.V1 = bad.V2 = bad.V0;
            var lt = new DistLine3Triangle3(new Line3d(new Vector3d(5, 5, 5), Vector3d.AxisX), t).Compute();
            Assert.NotEqual(Vector3d.Zero, lt.TriangleClosest);
            lt.Triangle = bad; lt.Compute();
            var lt2 = new DistLine3Triangle3(lt.Line, bad).Compute();
            Assert.True(lt.DistanceSquared.Equals(lt2.DistanceSquared) && lt.LineClosest == lt2.LineClosest && lt.TriangleClosest == lt2.TriangleClosest && lt.TriangleBaryCoords == lt2.TriangleBaryCoords && lt.LineParam == lt2.LineParam);
            var tt = new DistTriangle3Triangle3(new Triangle3d(5 * t.V0, 5 * t.V1, 5 * t.V2), t).Compute();
            Assert.NotEqual(Vector3d.Zero, tt.Triangle1Closest);
            tt.Triangle1 = bad; tt.Compute();
            var tt2 = new DistTriangle3Triangle3(tt.Triangle0, bad).Compute();
            Assert.True(tt.DistanceSquared.Equals(tt2.DistanceSquared) && tt.Triangle0Closest == tt2.Triangle0Closest && tt.Triangle1Closest == tt2.Triangle1Closest
                        && tt.Triangle0BaryCoords == tt2.Triangle0BaryCoords && tt.Triangle1BaryCoords == tt2.Triangle1BaryCoords);
        }
    }
}
