using System;
using Xunit;
using g3;

namespace g3.Tests.BugHuntG5.OpenContract
{
    public class W2_G1_R1_OpenContractTests
    {
        private static bool IsFinite(double v)
        {
            return !double.IsNaN(v) && !double.IsInfinity(v);
        }

        [Fact]
        public void IntersectionUtil_LineAndRaySphere_ZeroAndNonUnitDirection_ConsistentGeometry()
        {
            Vector3d center = Vector3d.Zero;

            Vector3d zeroOrigin = Vector3d.Zero;
            Vector3d zeroDir = Vector3d.Zero;
            Assert.False(IntersectionUtil.LineSphereTest(ref zeroOrigin, ref zeroDir, ref center, 2.0));
            Assert.False(IntersectionUtil.LineSphere(ref zeroOrigin, ref zeroDir, ref center, 2.0).intersects);
            Assert.False(IntersectionUtil.RaySphereTest(ref zeroOrigin, ref zeroDir, ref center, 2.0));
            Assert.False(IntersectionUtil.RaySphere(ref zeroOrigin, ref zeroDir, ref center, 2.0).intersects);

            Vector3d missOrigin = new Vector3d(-5.0, 2.0, 0.0);
            Vector3d longDir = new Vector3d(2.0, 0.0, 0.0);
            Assert.False(IntersectionUtil.LineSphereTest(ref missOrigin, ref longDir, ref center, 1.0));
            Assert.False(IntersectionUtil.LineSphere(ref missOrigin, ref longDir, ref center, 1.0).intersects);
            Assert.False(IntersectionUtil.RaySphereTest(ref missOrigin, ref longDir, ref center, 1.0));
            Assert.False(IntersectionUtil.RaySphere(ref missOrigin, ref longDir, ref center, 1.0).intersects);

            Vector3d hitOrigin = new Vector3d(-5.0, 0.0, 0.0);
            Vector3d shortDir = new Vector3d(0.5, 0.0, 0.0);
            Assert.True(IntersectionUtil.LineSphereTest(ref hitOrigin, ref shortDir, ref center, 1.0));
            Assert.True(IntersectionUtil.RaySphereTest(ref hitOrigin, ref shortDir, ref center, 1.0));
            LinearIntersection ls = IntersectionUtil.LineSphere(ref hitOrigin, ref shortDir, ref center, 1.0);
            LinearIntersection rs = IntersectionUtil.RaySphere(ref hitOrigin, ref shortDir, ref center, 1.0);
            Assert.True(ls.intersects);
            Assert.Equal(2, ls.numIntersections);
            Assert.True(Math.Abs(ls.parameter.a - 8.0) < 1e-12);
            Assert.True(Math.Abs(ls.parameter.b - 12.0) < 1e-12);
            Assert.True(rs.intersects);
            Assert.Equal(2, rs.numIntersections);
            Assert.True(Math.Abs(rs.parameter.a - 8.0) < 1e-12);
            Assert.True(Math.Abs(rs.parameter.b - 12.0) < 1e-12);
        }
    }
}
