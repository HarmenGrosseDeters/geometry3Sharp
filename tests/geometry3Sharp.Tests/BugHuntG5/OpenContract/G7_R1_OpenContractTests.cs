using System;
using Xunit;
using g3;

namespace g3.Tests.BugHuntG5.OpenContract
{
    public class G7_R1_OpenContractTests
    {
        [Fact]
        public void DistPoint2Circle2_MutatedCircleReference_ComputeUpdatesResult()
        {
            Circle2d circle = new Circle2d(Vector2d.Zero, 1.0);
            DistPoint2Circle2 d = new DistPoint2Circle2(new Vector2d(5.0, 0.0), circle).Compute();
            Assert.True(Math.Abs(d.Get() - 4.0) <= 1e-12);

            circle.Radius = 3.0;
            d.Compute();
            Assert.True(Math.Abs(d.Get() - 2.0) <= 1e-12);
            Assert.True(Math.Abs(d.CircleClosest.x - 3.0) <= 1e-12);
        }

        [Fact]
        public void DistPoint3Circle3_MutatedCircleReference_ComputeUpdatesResult()
        {
            Circle3d circle = new Circle3d(Vector3d.Zero, 1.0);
            DistPoint3Circle3 d = new DistPoint3Circle3(new Vector3d(5.0, 0.0, 0.0), circle).Compute();
            Assert.True(Math.Abs(d.Get() - 4.0) <= 1e-12);

            circle.Radius = 3.0;
            d.Compute();
            Assert.True(Math.Abs(d.Get() - 2.0) <= 1e-12);
            Assert.True(Math.Abs(d.CircleClosest.x - 3.0) <= 1e-12);
        }
}
}
