using System;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    public class DistanceZeroLengthTests
    {
        static Vector3d Rnd(Random r) => new Vector3d(r.NextDouble() * 4 - 2, r.NextDouble() * 4 - 2, r.NextDouble() * 4 - 2);

        [Theory]
        [MemberData(nameof(Similarity.Names), MemberType = typeof(Similarity))]
        public void Segment3Triangle3_ZeroLengthSegment_IsItsPoint(string name)
        {
            Similarity s = Similarity.ByName(name);
            var r = new Random(1);
            for (int i = 0; i < 200; ++i) {
                var tri = new Triangle3d(s.Apply(Rnd(r)), s.Apply(Rnd(r)), s.Apply(Rnd(r)));
                Vector3d p = s.Apply(Rnd(r));
                var query = new DistSegment3Triangle3(new Segment3d(p, p), tri).Compute();
                var point = new DistPoint3Triangle3(p, tri).Compute();
                Assert.Equal(point.DistanceSquared, query.DistanceSquared);
                Assert.Equal(point.TriangleClosest, query.TriangleClosest);
                Assert.Equal(p, query.SegmentClosest);
                Assert.Equal(0, query.SegmentParam);
                Assert.Equal(point.TriangleBaryCoords, query.TriangleBaryCoords);
            }
        }

        [Theory]
        [MemberData(nameof(Similarity.Names2D), MemberType = typeof(Similarity))]
        public void Line2Segment2_ZeroLengthAndNearParallel(string name)
        {
            Similarity s = Similarity.ByName(name);
            Vector2d origin = s.Apply2d(Vector2d.Zero);
            var line = new Line2d(origin, (s.Apply2d(Vector2d.AxisX) - origin).Normalized);
            double tol = 8 * s.Resolution(5) + 1e-9;

            Vector2d p = s.Apply2d(new Vector2d(2, 5));
            var point = new DistLine2Segment2(line, new Segment2d(p, p)).Compute();
            Assert.True(Math.Abs(point.Get() / s.Scale - 5) < tol);
            Assert.Equal(p, point.SegmentClosest);
            Assert.Equal(0, point.SegmentParameter);
            Assert.True(Math.Abs(point.LineParameter / s.Scale - 2) < tol);
            Assert.True(s.Inverse2d(point.LineClosest).Distance(new Vector2d(2, 0)) < tol);

            // angle 5e-5: the end nearer to the line is the closest point
            var near = new DistLine2Segment2(line, new Segment2d(s.Apply2d(new Vector2d(0, 3)), s.Apply2d(new Vector2d(2, 3.0001)))).Compute();
            Assert.True(Math.Abs(near.Get() / s.Scale - 3) < tol);

            // and crossing at that angle
            var cross = new DistLine2Segment2(line, new Segment2d(s.Apply2d(new Vector2d(-1, -3e-5)), s.Apply2d(new Vector2d(1, 7e-5)))).Compute();
            Assert.True(cross.Get() / s.Scale < tol);
        }

        [Theory]
        [MemberData(nameof(Similarity.Names), MemberType = typeof(Similarity))]
        public void Point3Circle3_OnTheAxisOfAFrameCircle(string name)
        {
            Similarity s = Similarity.ByName(name);
            var r = new Random(2);
            for (int i = 0; i < 200; ++i) {
                var normal = ((Vector3f)Rnd(r)).Normalized;
                var circle = new Circle3d(new Frame3f((Vector3f)s.Apply(Vector3d.Zero), normal), s.Scale);
                double h = r.NextDouble() * 4 - 2;
                var query = new DistPoint3Circle3(circle.Center + h * s.Scale * circle.Normal, circle).Compute();
                double tol = 1e-6 + 8 * s.Resolution(3);
                Assert.True(Math.Abs(query.Get() / s.Scale - Math.Sqrt(1 + h * h)) < tol, $"{i} {query.Get()} {Math.Sqrt(1 + h * h)} h={h} c={query.CircleClosest.Distance(circle.Center)} along={(query.CircleClosest - circle.Center).Dot(circle.Normal)} n={circle.Normal.Length}");
                Assert.True(Math.Abs((query.CircleClosest - circle.Center).Dot(circle.Normal)) / s.Scale < tol);
            }
        }

        [Fact]
        public void ParallelFarFromTheLineOrigin_KeepsTheDistance()
        {
            var line = new Line2d(new Vector2d(1e9, 0), Vector2d.AxisX);
            var segment = new Segment2d(new Vector2d(0, 3), new Vector2d(2, 3));
            Assert.Equal(3, new DistLine2Segment2(line, segment).Get());
            Assert.Equal(3, new DistLine2Line2(line, new Line2d(new Vector2d(0, 3), Vector2d.AxisX)).Get());
            var nearer = new Line2d(new Vector2d(1e8, 0), Vector2d.AxisX);
            Assert.Equal(3, new DistLine2Segment2(nearer, segment).Get());
            Assert.Equal(3, new DistLine2Line2(nearer, new Line2d(new Vector2d(0, 3), Vector2d.AxisX)).Get());
        }

        [Theory]
        [InlineData(-40)]
        [InlineData(-10)]
        [InlineData(10)]
        [InlineData(40)]
        public void PowerOfTwoScales_GiveTheSameBits(int k)
        {
            double f = Math.Pow(2, k);
            var r = new Random(3);
            Vector2d V2() => new Vector2d(r.NextDouble() * 4 - 2, r.NextDouble() * 4 - 2);
            for (int i = 0; i < 300; ++i) {
                Vector2d o = V2(), d = V2().Normalized, a = V2();
                Vector2d b = i % 3 == 0 ? a : (i % 3 == 1 ? a + (1 + r.NextDouble()) * (d + 3e-5 * d.Perp) : V2());
                var one = new DistLine2Segment2(new Line2d(o, d), new Segment2d(a, b)).Compute();
                var two = new DistLine2Segment2(new Line2d(f * o, d), new Segment2d(f * a, f * b)).Compute();
                Assert.Equal(f * one.LineParameter, two.LineParameter);
                Assert.Equal(f * one.SegmentParameter, two.SegmentParameter);
                Assert.Equal(f * f * one.DistanceSquared, two.DistanceSquared);

                Vector3d p = Rnd(r), t0 = Rnd(r), t1 = Rnd(r), t2 = Rnd(r);
                var seg = new DistSegment3Triangle3(new Segment3d(p, p), new Triangle3d(t0, t1, t2)).Compute();
                var scaled = new DistSegment3Triangle3(new Segment3d(f * p, f * p), new Triangle3d(f * t0, f * t1, f * t2)).Compute();
                Assert.Equal(f * f * seg.DistanceSquared, scaled.DistanceSquared);
                Assert.Equal(f * seg.TriangleClosest, scaled.TriangleClosest);

                var circle = new DistPoint3Circle3(p, new Circle3d(t0, 1.5)).Compute();
                var big = new DistPoint3Circle3(f * p, new Circle3d(f * t0, f * 1.5)).Compute();
                Assert.Equal(f * circle.CircleClosest, big.CircleClosest);
            }
        }

        [Fact]
        public void ComputeAgainAfterAChangedInput_MatchesAFreshQuery()
        {
            var r = new Random(4);
            var tri = new Triangle3d(Rnd(r), Rnd(r), Rnd(r));
            Vector3d p = Rnd(r);
            var zero = new Segment3d(p, p);
            var st = new DistSegment3Triangle3(new Segment3d(Rnd(r), Rnd(r)), tri).Compute();
            st.Segment = zero;
            var fresh = new DistSegment3Triangle3(zero, tri).Compute();
            st.Compute();
            Assert.Equal(fresh.DistanceSquared, st.DistanceSquared);
            Assert.Equal(fresh.SegmentClosest, st.SegmentClosest);
            Assert.Equal(fresh.SegmentParam, st.SegmentParam);
            Assert.Equal(fresh.TriangleBaryCoords, st.TriangleBaryCoords);

            var line = new Line2d(Vector2d.Zero, Vector2d.AxisX);
            var ls = new DistLine2Segment2(line, new Segment2d(new Vector2d(0, 1), new Vector2d(1, 2))).Compute();
            ls.Segment = new Segment2d(new Vector2d(2, 5), new Vector2d(2, 5));
            ls.Compute();
            Assert.Equal(25, ls.DistanceSquared);
            Assert.Equal(0, ls.SegmentParameter);

            var circle = new Circle3d(new Frame3f(Vector3f.Zero, new Vector3f(1, 2, 3).Normalized), 1);
            var pc = new DistPoint3Circle3(p, circle).Compute();
            pc.Point = circle.Normal * 0.5;
            pc.Compute();
            var freshCircle = new DistPoint3Circle3(circle.Normal * 0.5, circle).Compute();
            Assert.Equal(freshCircle.DistanceSquared, pc.DistanceSquared);
            Assert.Equal(freshCircle.CircleClosest, pc.CircleClosest);
        }
    }
}
