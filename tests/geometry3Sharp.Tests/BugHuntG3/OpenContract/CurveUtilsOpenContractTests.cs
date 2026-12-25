using System;
using System.Collections.Generic;
using g3;
using Xunit;

namespace geometry3Sharp.Tests.BugHuntG3.OpenContract
{
    public class CurveUtilsOpenContractTests
    {
        [Fact]
        public void FindClosestRayIntersection_ZeroRadiusExactHit_ReturnsTrue()
        {
            var curve = new DCurve3(new List<Vector3d>
            {
                new Vector3d(0, -1, 0),
                new Vector3d(0, 1, 0)
            }, false);
            var ray = new Ray3d(new Vector3d(-5, 0, 0), new Vector3d(1, 0, 0));

            bool hit = CurveUtils.FindClosestRayIntersection(curve, 0.0, ray, out double minRayT);

            Assert.True(hit, "Ray intersects segment orthogonally at exact point (0,0,0) with distance 0, yet segRadius=0 returned false");
            Assert.Equal(5.0, minRayT, 12);
        }
    }
}
