using System;
using Xunit;
using g3;

namespace g3.Tests.BugHuntG5.OpenContract
{
    public class G7_R2_OpenContractTests
    {
        [Fact]
        public void DistPoint2Circle2_MutatedCircleRecompute()
        {
            Circle2d circle = new Circle2d(Vector2d.Zero, 1.0);
            DistPoint2Circle2 dist = new DistPoint2Circle2(new Vector2d(5.0, 0.0), circle);
            dist.Compute();
            circle.Radius = 3.0;
            dist.Compute();
            Assert.True(Math.Abs(dist.DistanceSquared - 4.0) <= 1e-12);
            Assert.True(Math.Abs(dist.CircleClosest.x - 3.0) <= 1e-12);
        }

        [Fact]
        public void DistPoint3Circle3_MutatedCircleRecompute()
        {
            Circle3d circle = new Circle3d(Vector3d.Zero, 1.0);
            DistPoint3Circle3 dist = new DistPoint3Circle3(new Vector3d(5.0, 0.0, 0.0), circle);
            dist.Compute();
            circle.Radius = 3.0;
            dist.Compute();
            Assert.True(Math.Abs(dist.DistanceSquared - 4.0) <= 1e-12);
            Assert.True(Math.Abs(dist.CircleClosest.x - 3.0) <= 1e-12);
        }
}
}
