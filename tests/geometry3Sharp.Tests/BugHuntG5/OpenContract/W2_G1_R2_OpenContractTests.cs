using System;
using g3;
using Xunit;

namespace g3.Tests.BugHuntG5.OpenContract
{
    public class W2_G1_R2_OpenContractTests
    {
        private static bool IsFinite(double v)
        {
            return !double.IsNaN(v) && !double.IsInfinity(v);
        }

        private static bool IsFinite(Vector2d v)
        {
            return IsFinite(v.x) && IsFinite(v.y);
        }

        [Fact]
        public void LineAndRaySphere_NonUnitAndZeroDirections_ConsistentWithGeometry()
        {
            Vector3d center = Vector3d.Zero;

            Vector3d originInside = Vector3d.Zero;
            Vector3d zeroDir = Vector3d.Zero;
            LinearIntersection lsZero = IntersectionUtil.LineSphere(ref originInside, ref zeroDir, ref center, 1.0);
            Assert.False(lsZero.intersects);
            Assert.Equal(0, lsZero.numIntersections);

            LinearIntersection rsZero = IntersectionUtil.RaySphere(ref originInside, ref zeroDir, ref center, 1.0);
            Assert.False(rsZero.intersects);
            Assert.Equal(0, rsZero.numIntersections);

            Vector3d missOrigin = new Vector3d(5.0, 2.0, 0.0);
            Vector3d longDir = new Vector3d(-2.0, 0.0, 0.0);
            Assert.False(IntersectionUtil.LineSphereTest(ref missOrigin, ref longDir, ref center, 1.0));
            Assert.False(IntersectionUtil.LineSphere(ref missOrigin, ref longDir, ref center, 1.0).intersects);
            Assert.False(IntersectionUtil.RaySphereTest(ref missOrigin, ref longDir, ref center, 1.0));
            Assert.False(IntersectionUtil.RaySphere(ref missOrigin, ref longDir, ref center, 1.0).intersects);

            Vector3d hitOrigin = new Vector3d(5.0, 0.0, 0.0);
            Vector3d shortDir = new Vector3d(-0.5, 0.0, 0.0);
            Assert.True(IntersectionUtil.LineSphereTest(ref hitOrigin, ref shortDir, ref center, 1.0));
            Assert.True(IntersectionUtil.RaySphereTest(ref hitOrigin, ref shortDir, ref center, 1.0));
            LinearIntersection shortRes = IntersectionUtil.RaySphere(ref hitOrigin, ref shortDir, ref center, 1.0);
            Assert.True(shortRes.intersects);
            Assert.Equal(2, shortRes.numIntersections);
            Assert.True(Math.Abs(shortRes.parameter.a - 8.0) < 1e-9);
            Assert.True(Math.Abs(shortRes.parameter.b - 12.0) < 1e-9);
        }
    }
}
