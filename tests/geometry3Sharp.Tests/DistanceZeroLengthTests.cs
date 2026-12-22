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
    }
}
