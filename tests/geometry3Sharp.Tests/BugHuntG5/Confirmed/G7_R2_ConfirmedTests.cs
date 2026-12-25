using System;
using Xunit;
using g3;

namespace g3.Tests.BugHuntG5.Confirmed
{
    public class G7_R2_ConfirmedTests
    {
        [Fact]
        public void DistPoint2Box2_NaNPoint()
        {
            Box2d box = new Box2d(Vector2d.Zero, new Vector2d(1.0, 1.0));
            DistPoint2Box2 dist = new DistPoint2Box2(new Vector2d(double.NaN, 5.0), box);
            dist.Compute();
            Assert.True(double.IsNaN(dist.DistanceSquared));
            Assert.True(double.IsNaN(dist.Get()));
        }

        [Fact]
        public void DistPoint2Box2_FromRotatedBox2f_LargePoint()
        {
            Vector2f ax = new Vector2f(1.0f, 1.0f).Normalized;
            Vector2f ay = new Vector2f(-ax.y, ax.x);
            Box2d box = new Box2f(Vector2f.Zero, ax, ay, new Vector2f(1.0f, 1.0f));
            Vector2d point = new Vector2d(1e6, 1e6);
            DistPoint2Box2 dist = new DistPoint2Box2(point, box);
            dist.Compute();
            double dx = point.x - box.AxisX.x;
            double dy = point.y - box.AxisX.y;
            double expectedDistance = Math.Sqrt(dx * dx + dy * dy);
            Assert.True(Math.Abs(dist.Get() - expectedDistance) <= 1e-6);
        }

        [Fact]
        public void DistPoint2Box2_TinyScaleExteriorPoint()
        {
            Box2d box = new Box2d(Vector2d.Zero, new Vector2d(1e-200, 1e-200));
            Vector2d point = new Vector2d(2e-200, 0.0);
            DistPoint2Box2 dist = new DistPoint2Box2(point, box);
            double d = dist.Get();
            Assert.True(Math.Abs(d - 1e-200) <= 1e-212);
        }

        [Fact]
        public void DistPoint2Circle2_LargeCenterSmallRadius()
        {
            Vector2d center = new Vector2d(1e6, 0.0);
            double radius = 5e-11;
            Circle2d circle = new Circle2d(center, radius);
            DistPoint2Circle2 dist = new DistPoint2Circle2(center, circle);
            dist.Compute();
            Assert.True(Math.Abs(dist.Get() - radius) <= 1e-22);
            Assert.True(Math.Abs(dist.DistanceSquared - radius * radius) <= 1e-32);
        }

        [Fact]
        public void DistPoint2Circle2_TinyOffsetFromCenter()
        {
            Circle2d circle = new Circle2d(Vector2d.Zero, 1.0);
            DistPoint2Circle2 dist = new DistPoint2Circle2(new Vector2d(-1e-200, 0.0), circle);
            dist.Compute();
            Assert.False(dist.AllCirclePointsEquidistant);
            Assert.True(Math.Abs(dist.CircleClosest.x + 1.0) <= 1e-12);
            Assert.True(Math.Abs(dist.CircleClosest.y) <= 1e-12);
        }

        [Fact]
        public void DistPoint2Circle2_LargeFinitePoint()
        {
            Circle2d circle = new Circle2d(Vector2d.Zero, 10.0);
            DistPoint2Circle2 dist = new DistPoint2Circle2(new Vector2d(1e200, 0.0), circle);
            dist.Compute();
            Assert.False(dist.AllCirclePointsEquidistant);
            Assert.True(Math.Abs(dist.CircleClosest.x - 10.0) <= 1e-12);
            Assert.True(Math.Abs(dist.CircleClosest.y) <= 1e-12);
        }

        [Fact]
        public void DistPoint2Circle2_NaNPoint()
        {
            Circle2d circle = new Circle2d(Vector2d.Zero, 5.0);
            DistPoint2Circle2 dist = new DistPoint2Circle2(new Vector2d(double.NaN, 0.0), circle);
            dist.Compute();
            Assert.False(dist.AllCirclePointsEquidistant);
            Assert.True(double.IsNaN(dist.CircleClosest.x) || double.IsNaN(dist.CircleClosest.y));
        }

        [Fact]
        public void DistPoint3Circle3_Frame3fOnAxis()
        {
            Quaternionf q = new Quaternionf(new Vector3f(1.0f, 2.0f, 3.0f).Normalized, 37.0f);
            Frame3f frame = new Frame3f(Vector3f.Zero, q);
            Circle3d circle = new Circle3d(frame, 100.0);
            Vector3d unitNormal = circle.Normal.Normalized;
            Vector3d point = circle.Center + 10.0 * unitNormal;
            DistPoint3Circle3 dist = new DistPoint3Circle3(point, circle);
            dist.Compute();
            Vector3d offset = dist.CircleClosest - circle.Center;
            Assert.True(Math.Abs(offset.Dot(unitNormal)) <= 1e-10);
            Assert.True(Math.Abs(offset.Length - 100.0) <= 1e-10);
        }

        [Fact]
        public void DistPoint3Circle3_LargeCenterSmallRadius()
        {
            Vector3d center = new Vector3d(1e6, 0.0, 0.0);
            double radius = 5e-11;
            Circle3d circle = new Circle3d(center, radius);
            DistPoint3Circle3 dist = new DistPoint3Circle3(center, circle);
            dist.Compute();
            Assert.True(Math.Abs(dist.Get() - radius) <= 1e-22);
            Assert.True(Math.Abs(dist.DistanceSquared - radius * radius) <= 1e-32);
        }

        [Fact]
        public void DistPoint3Circle3_TinyOffsetFromCenter()
        {
            Circle3d circle = new Circle3d(Vector3d.Zero, 1.0);
            DistPoint3Circle3 dist = new DistPoint3Circle3(new Vector3d(-1e-200, 0.0, 0.0), circle);
            dist.Compute();
            Assert.False(dist.AllCirclePointsEquidistant);
            Assert.True(Math.Abs(dist.CircleClosest.x + 1.0) <= 1e-12);
            Assert.True(Math.Abs(dist.CircleClosest.y) <= 1e-12);
            Assert.True(Math.Abs(dist.CircleClosest.z) <= 1e-12);
        }

        [Fact]
        public void DistPoint3Circle3_LargeFinitePoint()
        {
            Circle3d circle = new Circle3d(Vector3d.Zero, 10.0);
            DistPoint3Circle3 dist = new DistPoint3Circle3(new Vector3d(-1e200, 0.0, 0.0), circle);
            dist.Compute();
            Assert.False(dist.AllCirclePointsEquidistant);
            Assert.True(Math.Abs(dist.CircleClosest.x + 10.0) <= 1e-12);
            Assert.True(Math.Abs(dist.CircleClosest.y) <= 1e-12);
            Assert.True(Math.Abs(dist.CircleClosest.z) <= 1e-12);
        }

        [Fact]
        public void DistPoint3Circle3_NaNPoint()
        {
            Circle3d circle = new Circle3d(Vector3d.Zero, 5.0);
            DistPoint3Circle3 dist = new DistPoint3Circle3(new Vector3d(double.NaN, 0.0, 0.0), circle);
            dist.Compute();
            Assert.False(dist.AllCirclePointsEquidistant);
            Assert.True(double.IsNaN(dist.CircleClosest.x) || double.IsNaN(dist.CircleClosest.y) || double.IsNaN(dist.CircleClosest.z));
        }
}
}
