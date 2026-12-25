using System;
using Xunit;
using g3;

namespace g3.Tests.BugHuntG5.OpenContract
{
    public class G4_R1_OpenContractTests
    {
        [Fact]
        public void Test_ZeroDirectionRay_DistanceMatchesClosestPoints()
        {
            Ray3d r1 = new Ray3d(new Vector3d(1e6, 5e-3, 0.0), Vector3d.Zero);
            Ray3d r2 = new Ray3d(Vector3d.Zero, Vector3d.AxisX);
            DistRay3Ray3 dist = new DistRay3Ray3(r1, r2).Compute();
            double d = dist.Get();
            double closestDist = dist.Ray1Closest.Distance(dist.Ray2Closest);
            Assert.True(Math.Abs(d - 5e-3) < 1e-6);
            Assert.True(Math.Abs(d - closestDist) < 1e-6);
        }
}
}
