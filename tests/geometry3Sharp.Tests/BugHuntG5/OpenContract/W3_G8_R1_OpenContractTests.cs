using System;
using g3;
using Xunit;

namespace g3.Tests.BugHuntG5.OpenContract
{
    public class W3_G8_R1_OpenContractTests
    {
        [Fact]
        public void Cone3d_SignedDistance_ObtuseAngle_InsideApexRegionIsNegativeAndContinuous()
        {
            Cone3d cone = new Cone3d(Vector3d.Zero, Vector3d.AxisZ, 0.75 * Math.PI);
            double dAxis = cone.SignedDistance(new Vector3d(0.0, 0.0, 2.0));
            Assert.Equal(-2.0, dAxis, 12);
            double dAbove = cone.SignedDistance(new Vector3d(1.0 + 1e-4, 0.0, 1.0));
            double dBelow = cone.SignedDistance(new Vector3d(1.0 - 1e-4, 0.0, 1.0));
            Assert.True(Math.Abs(dAbove - dBelow) < 1e-3);
        }

        [Fact]
        public void Cone3d_RadiusAt_NegativeHeight_DoesNotReturnNegativeRadius()
        {
            Cone3d cone = new Cone3d(Vector3d.Zero, Vector3d.AxisZ, Math.PI / 4.0);
            try {
                double r = cone.RadiusAt(-2.0);
                Assert.True(r >= 0.0 || double.IsNaN(r));
            } catch (ArgumentException) {
            }
        }
}
}
