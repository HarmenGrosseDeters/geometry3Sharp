using System;
using g3;
using gs;
using Xunit;

namespace g3.Tests.BugHuntG5.OpenContract
{
    public class W3_G8_R2_OpenContractTests
    {
        [Fact]
        public void Cone3d_RadiusAt_NegativeHeight_IsNotNegative()
        {
            Cone3d cone = new Cone3d(Vector3d.Zero, Vector3d.AxisZ, Math.PI / 4.0);
            double r = cone.RadiusAt(-5.0);
            Assert.True(double.IsNaN(r) || r >= 0.0);
        }

        [Fact]
        public void Cone3d_ObtuseAngle_AxisPoint_NotReportedOutside()
        {
            Cone3d cone = new Cone3d(Vector3d.Zero, Vector3d.AxisZ, 3.0 * Math.PI / 4.0);
            double d = cone.SignedDistance(new Vector3d(0.0, 0.0, 10.0));
            Assert.True(double.IsNaN(d) || d <= 0.0);
        }
}
}
