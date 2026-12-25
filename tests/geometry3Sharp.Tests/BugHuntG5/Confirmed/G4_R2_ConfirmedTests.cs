using System;
using Xunit;

namespace g3.Tests.BugHuntG5.Confirmed
{
    public class G4_R2_ConfirmedTests
    {
        [Fact]
        public void DivergingNearParallelSameDirectionRays_ParametersAreNonNegative()
        {
            Ray3d r1 = new Ray3d(new Vector3d(0.0, 1e6, 0.0), new Vector3d(1.0, 0.0, 0.0));
            Ray3d r2 = new Ray3d(new Vector3d(0.0, 0.0, 0.0), new Vector3d(1.0, -5e-9, 0.0));

            DistRay3Ray3 d = new DistRay3Ray3(r1, r2).Compute();

            Assert.True(d.Ray1Parameter >= 0.0);
            Assert.True(d.Ray2Parameter >= 0.0);
            Assert.True(d.DistanceSquared >= 1e12 - 1e-6);
        }

        [Fact]
        public void ConvergingCoplanarNearParallelRays_DistanceIsZeroAtIntersection()
        {
            Ray3d r1 = new Ray3d(new Vector3d(0.0, 0.0, 0.0), new Vector3d(1.0, 0.0, 0.0));
            Ray3d r2 = new Ray3d(new Vector3d(0.0, 1.0, 0.0), new Vector3d(1.0, -5e-9, 0.0));

            Vector3d p1 = r1.PointAt(2e8);
            Vector3d p2 = r2.PointAt(2e8);
            Assert.Equal(0.0, p1.Distance(p2));

            double dist = DistRay3Ray3.MinDistance(r1, r2);
            Assert.True(dist <= 1e-6);
        }

        [Fact]
        public void NearAntiparallelRays_SwappingRaysPreservesClosestPoints()
        {
            Ray3d r1 = new Ray3d(new Vector3d(0.0, 1e9, 0.0), new Vector3d(1.0, 0.0, 0.0));
            Ray3d r2 = new Ray3d(new Vector3d(0.0, 0.0, 0.0), new Vector3d(-1.0, 5e-9, 0.0));

            DistRay3Ray3 d12 = new DistRay3Ray3(r1, r2).Compute();
            DistRay3Ray3 d21 = new DistRay3Ray3(r2, r1).Compute();

            Assert.True(Math.Abs(d12.Ray1Parameter - d21.Ray2Parameter) <= 1e-6);
            Assert.True(Math.Abs(d12.Ray2Parameter - d21.Ray1Parameter) <= 1e-6);
            Assert.True(d12.Ray1Closest.Distance(d21.Ray2Closest) <= 1e-6);
            Assert.True(d12.Ray2Closest.Distance(d21.Ray1Closest) <= 1e-6);
        }

        [Fact]
        public void LargeCoordinateIntersectingPerpendicularRays_DistanceIsZero()
        {
            Ray3d r1 = new Ray3d(new Vector3d(0.0, 0.0, 0.0), Vector3d.AxisX);
            Ray3d r2 = new Ray3d(new Vector3d(1e160, 1e160, 0.0), -Vector3d.AxisY);

            DistRay3Ray3 d = new DistRay3Ray3(r1, r2).Compute();

            Assert.True(!double.IsNaN(d.DistanceSquared) && !double.IsInfinity(d.DistanceSquared));
            Assert.Equal(0.0, d.DistanceSquared);
            Assert.Equal(0.0, d.Get());
        }

        [Fact]
        public void LargeCoordinateParallelRays_DistanceMatchesOffset()
        {
            Ray3d r1 = new Ray3d(new Vector3d(0.0, 0.0, 0.0), Vector3d.AxisX);
            Ray3d r2 = new Ray3d(new Vector3d(1e160, 1.0, 0.0), Vector3d.AxisX);

            DistRay3Ray3 d = new DistRay3Ray3(r1, r2).Compute();

            Assert.True(!double.IsNaN(d.DistanceSquared) && !double.IsInfinity(d.DistanceSquared));
            Assert.True(Math.Abs(d.DistanceSquared - 1.0) <= 1e-12);
            Assert.True(Math.Abs(d.Get() - 1.0) <= 1e-12);
        }

        [Fact]
        public void NearUnitDirectionRay_DistanceSquaredMatchesClosestPoints()
        {
            Ray3d r1 = new Ray3d(new Vector3d(0.0, 0.0, 0.0), new Vector3d(1.0 + 4e-9, 0.0, 0.0));
            Ray3d r2 = new Ray3d(new Vector3d(1e6, 4000.0, 0.0), Vector3d.AxisY);

            DistRay3Ray3 d = new DistRay3Ray3(r1, r2).Compute();

            double directSqrDist = d.Ray1Closest.DistanceSquared(d.Ray2Closest);
            Assert.True(Math.Abs(d.DistanceSquared - directSqrDist) <= 1e-3);
            Assert.True(Math.Abs(d.Get() - 4000.0) <= 1e-6);
        }

        [Fact]
        public void NearUnitDirectionRay_SmallPerpendicularOffsetDistance()
        {
            Ray3d r1 = new Ray3d(new Vector3d(0.0, 0.0, 0.0), new Vector3d(1.0 + 4e-9, 0.0, 0.0));
            Ray3d r2 = new Ray3d(new Vector3d(1e6, 1e-6, 0.0), Vector3d.AxisY);

            double dist = DistRay3Ray3.MinDistance(r1, r2);

            Assert.True(Math.Abs(dist - 1e-6) <= 1e-9);
        }

        [Fact]
        public void CoplanarSmallAngleConvergingRaysAtLargeOffset_DistanceIsZero()
        {
            Ray3d r1 = new Ray3d(new Vector3d(0.0, 0.0, 0.0), new Vector3d(1.0, 1.0, 0.0));
            Ray3d r2 = new Ray3d(new Vector3d(1e6, -1e6, 0.0), new Vector3d(1.0 - 2e-8, 1.0 + 2e-8, 0.0));

            double dist = DistRay3Ray3.MinDistance(r1, r2);

            Assert.True(dist <= 1e-6);
        }
}
}
