using System;
using Xunit;
using g3;

namespace g3.Tests.BugHuntG5.Confirmed
{
    public class G4_R1_ConfirmedTests
    {
        [Fact]
        public void Test_DivergingSameDirectionSmallAngle_ParametersNonNegative()
        {
            Ray3d r1 = new Ray3d(new Vector3d(0.0, 1e6, 0.0), new Vector3d(1.0, 0.0, 0.0));
            Ray3d r2 = new Ray3d(new Vector3d(0.0, 0.0, 0.0), new Vector3d(1.0, -5e-9, 0.0));
            DistRay3Ray3 dist = new DistRay3Ray3(r1, r2).Compute();
            double ray2Param = DistRay3Ray3.MinDistanceRay2Param(r1, r2);
            Assert.True(dist.Ray1Parameter >= 0.0);
            Assert.True(dist.Ray2Parameter >= 0.0);
            Assert.True(ray2Param >= 0.0);
        }

        [Fact]
        public void Test_AntiparallelSmallAngle_SymmetricDistance()
        {
            Ray3d r1 = new Ray3d(new Vector3d(0.0, 0.0, 0.0), new Vector3d(1.0, 0.0, 0.0));
            Ray3d r2 = new Ray3d(new Vector3d(1e6, 1e-3, 0.0), new Vector3d(-1.0, 5e-9, 0.0));
            double d12 = DistRay3Ray3.MinDistance(r1, r2);
            double d21 = DistRay3Ray3.MinDistance(r2, r1);
            Assert.True(Math.Abs(d12 - 1e-3) < 1e-6);
            Assert.True(Math.Abs(d21 - 1e-3) < 1e-6);
            Assert.True(Math.Abs(d12 - d21) < 1e-6);
        }

        [Fact]
        public void Test_ConvergingSmallAngleCoplanar_ZeroDistance()
        {
            Ray3d r1 = new Ray3d(new Vector3d(0.0, 0.0, 0.0), new Vector3d(1.0, 0.0, 0.0));
            Ray3d r2 = new Ray3d(new Vector3d(0.0, 1.0, 0.0), new Vector3d(1.0, -5e-9, 0.0));
            double d = DistRay3Ray3.MinDistance(r1, r2);
            Assert.True(d < 1e-6);
        }

        [Fact]
        public void Test_CoplanarSmallAngleIntersection_ZeroDistance()
        {
            Vector3d d0 = new Vector3d(0.6, 0.8, 0.0);
            Vector3d raw = new Vector3d(0.6 - 0.8 * 2e-8, 0.8 + 0.6 * 2e-8, 0.0);
            Vector3d d1 = raw / raw.Length;
            Ray3d r1 = new Ray3d(Vector3d.Zero, d0);
            Ray3d r2 = new Ray3d(new Vector3d(8e5, -6e5, 0.0), d1);
            double d = DistRay3Ray3.MinDistance(r1, r2);
            Assert.True(d < 1e-6);
        }

        [Fact]
        public void Test_LargeOriginOffsetSkewRays_TranslationInvariantDistance()
        {
            Vector3d shift = new Vector3d(500000.0, 5700000.0, 100.0);
            Vector3d d1 = new Vector3d(1.0, 0.0, 0.0);
            Vector3d d2 = new Vector3d(0.0, 4e-10, 1.0);
            Ray3d r1 = new Ray3d(shift, d1);
            Ray3d r2 = new Ray3d(shift + new Vector3d(1.0, 0.0, -1.0), d2);
            double d = DistRay3Ray3.MinDistance(r1, r2);
            double expected = 4e-10 / Math.Sqrt(1.0 + 4e-10 * 4e-10);
            Assert.True(Math.Abs(d - expected) < 1e-12);
        }

        [Fact]
        public void Test_Ray3dDefaultConstructorDirection_DistanceMatchesClosestPoints()
        {
            Ray3d r1 = new Ray3d(Vector3d.Zero, new Vector3d(1.0 - 4e-9, 0.0, 0.0));
            Ray3d r2 = new Ray3d(new Vector3d(1e6, 5000.0, 0.0), Vector3d.AxisY);
            DistRay3Ray3 dist = new DistRay3Ray3(r1, r2).Compute();
            double reported = dist.Get();
            double closestDistSq = dist.Ray1Closest.DistanceSquared(dist.Ray2Closest);
            Assert.True(Math.Abs(reported - 5000.0) < 1e-3);
            Assert.True(Math.Abs(dist.DistanceSquared - closestDistSq) < 1e-2);
        }

        [Fact]
        public void Test_LargeCoordinateIntersectingRays_FiniteZeroDistance()
        {
            Ray3d r1 = new Ray3d(new Vector3d(1e154, 0.0, 0.0), new Vector3d(-1.0, 0.0, 0.0));
            Ray3d r2 = new Ray3d(new Vector3d(0.0, 1e154, 0.0), new Vector3d(0.0, -1.0, 0.0));
            DistRay3Ray3 dist = new DistRay3Ray3(r1, r2).Compute();
            double d = dist.Get();
            Assert.False(double.IsNaN(dist.DistanceSquared));
            Assert.False(double.IsInfinity(dist.DistanceSquared));
            Assert.False(double.IsNaN(d));
            Assert.True(d < 1e-12);
        }
}
}
