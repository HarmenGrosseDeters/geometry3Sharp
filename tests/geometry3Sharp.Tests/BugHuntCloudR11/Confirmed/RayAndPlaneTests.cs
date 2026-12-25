using System;
using System.Collections.Generic;
using System.Globalization;
using System.Linq;
using System.Threading;
using g3;
using Xunit;

namespace geometry3Sharp.Tests.BugHuntCloudR11.Confirmed
{
    // Promise (Ray3d): PointAt: "parameter is distance along ray"; the constructor has bIsNormalized = false for a direction that still has to be normalized,
    // and its sibling for floats says "float cast may not be normalized in double, is trouble in algorithms!".
    // The constructor skips Normalize() if | |d|^2 - 1 | < 1e-8.
    public class VecA_03_RayDirectionNotUnit
    {
        // |d| = sqrt(1 + 8.1e-9) = 1 + 4.05e-9. Expected from the code: 1000.00000405 instead of 1000.
        [Fact]
        public void AlmostUnitDirection()
        {
            var ray = new Ray3d(Vector3d.Zero, new Vector3d(1, 9e-5, 0));
            double dist = ray.PointAt(1000).Length;
            Assert.True(Math.Abs(dist - 1000) <= 1e-9, "PointAt(1000) should be 1000 from the origin, is " + dist.ToString("R"));
        }
    }

    // Promise (Plane3d): "N = Cross(P1-P0,P2-P0)/Length(Cross(P1-P0,P2-P0)), c = Dot(N,P0) where P0, P1, P2 are points on the plane."
    // Triangle of size 1e-6 with the angle 1e-4 at p0: the cross product is (0, 0, 1e-16), so N = (0, 0, 1) and the point (0, 0, 1) is at distance 1.
    // Expected from the code: N = (0, 0, 0) and distance 0, as UnitCross gives zero for a length below 2.2e-16. (Double sibling of the known fault of the float UnitCross.)
    public class VecA_05_PlaneFromSmallTriangle
    {
        [Fact]
        public void NormalIsUnit()
        {
            Vector3d p0 = new Vector3d(0, 0, 0), p1 = new Vector3d(1e-6, 0, 0), p2 = new Vector3d(1e-6, 1e-10, 0);
            var plane = new Plane3d(p0, p1, p2);
            double d = plane.DistanceTo(new Vector3d(0, 0, 1));
            Assert.True(Math.Abs(d - 1) <= 1e-9, "distance of (0,0,1) should be 1, got " + d + ", normal " + plane.Normal);
        }
    }
}
