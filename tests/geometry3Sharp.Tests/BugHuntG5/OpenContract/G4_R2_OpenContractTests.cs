using System;
using Xunit;

namespace g3.Tests.BugHuntG5.OpenContract
{
    public class G4_R2_OpenContractTests
    {
        [Fact]
        public void NaNOriginInput_ParametersAreNaN()
        {
            Ray3d r1 = new Ray3d(new Vector3d(double.NaN, 0.0, 0.0), Vector3d.AxisX);
            Ray3d r2 = new Ray3d(Vector3d.Zero, Vector3d.AxisX);

            double param2 = DistRay3Ray3.MinDistanceRay2Param(r1, r2);
            DistRay3Ray3 d = new DistRay3Ray3(r1, r2).Compute();

            Assert.True(double.IsNaN(d.DistanceSquared));
            Assert.True(double.IsNaN(d.Ray1Parameter));
            Assert.True(double.IsNaN(d.Ray2Parameter));
            Assert.True(double.IsNaN(param2));
        }

        [Fact]
        public void ZeroDirectionRayAndOffsetRay_DistanceMatchesClosestPoints()
        {
            Ray3d r1 = new Ray3d(new Vector3d(1e6, 0.0, 0.0), Vector3d.Zero);
            Ray3d r2 = new Ray3d(new Vector3d(0.0, 5e-3, 0.0), Vector3d.AxisX);

            DistRay3Ray3 d = new DistRay3Ray3(r1, r2).Compute();

            double expectedDist = 5e-3;
            double directDist = d.Ray1Closest.Distance(d.Ray2Closest);
            Assert.True(Math.Abs(d.Get() - expectedDist) <= 1e-9);
            Assert.True(Math.Abs(d.Get() - directDist) <= 1e-9);
        }
}
}
