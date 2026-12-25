using System;
using Xunit;
using g3;

namespace g3.Tests.BugHuntG5.Confirmed
{
    public class G7_R1_ConfirmedTests
    {
        [Fact]
        public void DistPoint2Box2_NaNPoint_ReturnsNaNDistance()
        {
            Box2d box = new Box2d(Vector2d.Zero, Vector2d.One);
            DistPoint2Box2 d = new DistPoint2Box2(new Vector2d(double.NaN, 5.0), box).Compute();
            Assert.True(double.IsNaN(d.DistanceSquared));
            Assert.True(double.IsNaN(d.Get()));
        }

        [Fact]
        public void DistPoint2Box2_DegenerateSegmentBox_DistanceMatchesCenter()
        {
            Segment2d seg = new Segment2d(new Vector2d(1.0, 2.0), new Vector2d(1.0, 2.0));
            Box2d box = new Box2d(seg);
            Vector2d pt = new Vector2d(4.0, 6.0);
            DistPoint2Box2 d = new DistPoint2Box2(pt, box).Compute();
            Assert.True(Math.Abs(d.DistanceSquared - 25.0) <= 1e-12);
            Assert.True(Math.Abs(d.Get() - 5.0) <= 1e-12);
        }

        [Fact]
        public void DistPoint2Box2_FloatConvertedBox_InteriorClosestMatchesPoint()
        {
            Vector2f ax = new Vector2f(1.0f, 3.0f).Normalized;
            Vector2f ay = new Vector2f(-ax.y, ax.x);
            Box2f boxf = new Box2f(Vector2f.Zero, ax, ay, new Vector2f(1e6f, 1e6f));
            Box2d box = boxf;
            Vector2d pt = 5e5 * box.AxisX;
            DistPoint2Box2 d = new DistPoint2Box2(pt, box).Compute();
            Assert.True(pt.Distance(d.BoxClosest) <= 1e-9);
        }

        [Fact]
        public void DistPoint2Box2_ExtremeScales_GetReturnsFiniteNonZeroDistance()
        {
            Box2d bigBox = new Box2d(Vector2d.Zero, new Vector2d(1e200, 1e200));
            DistPoint2Box2 dBig = new DistPoint2Box2(new Vector2d(2e200, 0.0), bigBox);
            double bigDist = dBig.Get();
            Assert.False(double.IsNaN(bigDist));
            Assert.False(double.IsInfinity(bigDist));
            Assert.True(Math.Abs(bigDist - 1e200) <= 1e188);

            Box2d smallBox = new Box2d(Vector2d.Zero, new Vector2d(1e-200, 1e-200));
            DistPoint2Box2 dSmall = new DistPoint2Box2(new Vector2d(2e-200, 0.0), smallBox);
            double smallDist = dSmall.Get();
            Assert.True(Math.Abs(smallDist - 1e-200) <= 1e-212);
        }

        [Fact]
        public void DistPoint2Circle2_LargeCenterOffset_PreservesSmallDistance()
        {
            Vector2d center = new Vector2d(1e6, 1e6);
            Circle2d c1 = new Circle2d(center, 1.0 - 5e-11);
            Vector2d p1 = new Vector2d(1e6 + 1.0, 1e6);
            DistPoint2Circle2 d1 = new DistPoint2Circle2(p1, c1).Compute();
            double expected1 = Math.Abs((p1 - center).Length - c1.Radius);
            Assert.True(Math.Abs(d1.Get() - expected1) <= 1e-14);

            Circle2d c2 = new Circle2d(center, 1e-11);
            DistPoint2Circle2 d2 = new DistPoint2Circle2(center, c2).Compute();
            Assert.True(Math.Abs(d2.Get() - 1e-11) <= 1e-15);
        }

        [Fact]
        public void DistPoint2Circle2_SmallRadius_PointOnCircleNotEquidistant()
        {
            Circle2d circle = new Circle2d(Vector2d.Zero, 1e-200);
            Vector2d pt = new Vector2d(0.0, 1e-200);
            DistPoint2Circle2 d = new DistPoint2Circle2(pt, circle).Compute();
            Assert.False(d.AllCirclePointsEquidistant);
            Assert.True(Math.Abs(d.CircleClosest.x) <= 1e-212);
            Assert.True(Math.Abs(d.CircleClosest.y - 1e-200) <= 1e-212);
        }

        [Fact]
        public void DistPoint2Circle2_LargeRadiusAndPoint_ClosestPointIsFiniteOnCircle()
        {
            Circle2d c1 = new Circle2d(Vector2d.Zero, 1e200);
            DistPoint2Circle2 d1 = new DistPoint2Circle2(new Vector2d(1e110, 0.0), c1).Compute();
            Assert.False(double.IsNaN(d1.CircleClosest.x));
            Assert.False(double.IsInfinity(d1.CircleClosest.x));
            Assert.True(Math.Abs(d1.CircleClosest.x - 1e200) <= 1e188);
            Assert.True(Math.Abs(d1.CircleClosest.y) <= 1e188);

            Circle2d c2 = new Circle2d(Vector2d.Zero, 1.0);
            DistPoint2Circle2 d2 = new DistPoint2Circle2(new Vector2d(1e200, 0.0), c2).Compute();
            Assert.True(Math.Abs(d2.CircleClosest.x - 1.0) <= 1e-12);
            Assert.True(Math.Abs(d2.CircleClosest.y) <= 1e-12);
        }

        [Fact]
        public void DistPoint2Circle2_SmallRadiusAtCenter_GetMatchesRadius()
        {
            Circle2d circle = new Circle2d(Vector2d.Zero, 1e-200);
            DistPoint2Circle2 d = new DistPoint2Circle2(Vector2d.Zero, circle).Compute();
            Assert.True(Math.Abs(d.Get() - 1e-200) <= 1e-212);
        }

        [Fact]
        public void DistPoint2Circle2_NaNPoint_DoesNotReportFiniteClosestOrEquidistant()
        {
            Circle2d circle = new Circle2d(Vector2d.Zero, 5.0);
            DistPoint2Circle2 d = new DistPoint2Circle2(new Vector2d(double.NaN, 0.0), circle).Compute();
            Assert.False(d.AllCirclePointsEquidistant);
            Assert.True(double.IsNaN(d.CircleClosest.x) || double.IsNaN(d.CircleClosest.y));
        }

        [Fact]
        public void DistPoint3Circle3_Frame3fCircle_OnAxisClosestLiesOnCircleInDoublePrecision()
        {
            Vector3f axis = new Vector3f(1.0f, 2.0f, 3.0f).Normalized;
            for (int k = 1; k <= 10; ++k)
            {
                Quaternionf q = Quaternionf.AxisAngleD(axis, 17.0f * k);
                Frame3f frame = new Frame3f(Vector3f.Zero, q);
                Circle3d circle = new Circle3d(frame, 1e6);
                Vector3d pt = circle.Center + 1e6 * circle.Normal;
                DistPoint3Circle3 d = new DistPoint3Circle3(pt, circle).Compute();
                Vector3d radial = d.CircleClosest - circle.Center;
                double radiusErr = Math.Abs(radial.Length - circle.Radius);
                double planeErr = Math.Abs(radial.Dot(circle.Normal.Normalized));
                Assert.True(radiusErr <= 1e-9 * circle.Radius);
                Assert.True(planeErr <= 1e-9 * circle.Radius);
            }
        }

        [Fact]
        public void DistPoint3Circle3_LargeCenterOffset_PreservesSmallDistance()
        {
            Vector3d center = new Vector3d(1e6, 1e6, 1e6);
            Circle3d c1 = new Circle3d(center, 1.0 - 5e-11);
            Vector3d p1 = new Vector3d(1e6 + 1.0, 1e6, 1e6);
            DistPoint3Circle3 d1 = new DistPoint3Circle3(p1, c1).Compute();
            double expected1 = Math.Abs((p1 - center).Length - c1.Radius);
            Assert.True(Math.Abs(d1.Get() - expected1) <= 1e-14);

            Circle3d c2 = new Circle3d(center, 1e-11);
            DistPoint3Circle3 d2 = new DistPoint3Circle3(center, c2).Compute();
            Assert.True(Math.Abs(d2.Get() - 1e-11) <= 1e-15);
        }

        [Fact]
        public void DistPoint3Circle3_SmallRadius_PointOnCircleNotEquidistant()
        {
            Circle3d circle = new Circle3d(Vector3d.Zero, 1e-200);
            Vector3d pt = new Vector3d(0.0, 0.0, -1e-200);
            DistPoint3Circle3 d = new DistPoint3Circle3(pt, circle).Compute();
            Assert.False(d.AllCirclePointsEquidistant);
            Assert.True(Math.Abs(d.CircleClosest.x) <= 1e-212);
            Assert.True(Math.Abs(d.CircleClosest.y) <= 1e-212);
            Assert.True(Math.Abs(d.CircleClosest.z + 1e-200) <= 1e-212);
        }

        [Fact]
        public void DistPoint3Circle3_LargeRadiusAndPoint_ClosestPointIsFiniteOnCircle()
        {
            Circle3d c1 = new Circle3d(Vector3d.Zero, 1e200);
            DistPoint3Circle3 d1 = new DistPoint3Circle3(new Vector3d(1e110, 0.0, 0.0), c1).Compute();
            Assert.False(double.IsNaN(d1.CircleClosest.x));
            Assert.False(double.IsInfinity(d1.CircleClosest.x));
            Assert.True(Math.Abs(d1.CircleClosest.x - 1e200) <= 1e188);
            Assert.True(Math.Abs(d1.CircleClosest.y) <= 1e188);
            Assert.True(Math.Abs(d1.CircleClosest.z) <= 1e188);

            Circle3d c2 = new Circle3d(Vector3d.Zero, 1.0);
            DistPoint3Circle3 d2 = new DistPoint3Circle3(new Vector3d(0.0, 0.0, 1e200), c2).Compute();
            Assert.False(d2.AllCirclePointsEquidistant);
            Assert.True(Math.Abs(d2.CircleClosest.x) <= 1e-12);
            Assert.True(Math.Abs(d2.CircleClosest.y) <= 1e-12);
            Assert.True(Math.Abs(d2.CircleClosest.z - 1.0) <= 1e-12);
        }

        [Fact]
        public void DistPoint3Circle3_NaNPoint_DoesNotReportFiniteClosestOrEquidistant()
        {
            Circle3d circle = new Circle3d(Vector3d.Zero, 5.0);
            DistPoint3Circle3 d = new DistPoint3Circle3(new Vector3d(double.NaN, 0.0, 0.0), circle).Compute();
            Assert.False(d.AllCirclePointsEquidistant);
            Assert.True(
                double.IsNaN(d.CircleClosest.x) ||
                double.IsNaN(d.CircleClosest.y) ||
                double.IsNaN(d.CircleClosest.z));
        }

        [Fact]
        public void DistPoint3Circle3_SmallRadiusAtCenter_GetMatchesRadius()
        {
            Circle3d circle = new Circle3d(Vector3d.Zero, 1e-200);
            DistPoint3Circle3 d = new DistPoint3Circle3(Vector3d.Zero, circle).Compute();
            Assert.True(Math.Abs(d.Get() - 1e-200) <= 1e-212);
        }
}
}
