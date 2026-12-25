using System;
using System.Collections.Generic;
using System.Globalization;
using System.Linq;
using System.Threading;
using g3;
using Xunit;

namespace geometry3Sharp.Tests.BugHuntCloudR11.Confirmed
{
    // Promise (MathUtil.BarycentricCoords, called by Triangle3d.BarycentricCoords): "If point is in triangle plane and inside triangle,
    // coords will be positive and sum to 1. ie if result is a, then vPoint = a.x*V0 + a.y*V1 + a.z*V2."
    // Input: thin triangles with integer coordinates and their centroids (V0 + V1 + V2) / 3, which are integers too, so the exact result
    // is (1/3, 1/3, 1/3).
    public class VecA_01_BarycentricThin
    {
        // (0+300000+90000)/3 = 130000, (0+0+3)/3 = 1. Expected from the code: (0.33333333333, 0.33333334345, 0.33333332322), error 1.0e-8.
        // One ulp on any input coordinate changes the exact result by at most 1.1e-16.
        [Fact]
        public void CentroidOfFlatSliver()
        {
            var tri = new Triangle3d(new Vector3d(0, 0, 0), new Vector3d(300000, 0, 0), new Vector3d(90000, 3, 0));
            Vector3d b = tri.BarycentricCoords(new Vector3d(130000, 1, 0));
            double third = 1.0 / 3.0;
            double err = Math.Max(Math.Abs(b.x - third), Math.Max(Math.Abs(b.y - third), Math.Abs(b.z - third)));
            Assert.True(err <= 1e-11, "expected (1/3, 1/3, 1/3), got (" + b.x.ToString("R") + ", " + b.y.ToString("R") + ", " + b.z.ToString("R") + "), error " + err);
        }

        // (300000+90000)/3 = 130000, (150000+45003)/3 = 65001, (75000+22500)/3 = 32500. The round trip PointAt(BarycentricCoords(p)) must give p.
        // Expected from the code: a point 0.0081 away (coordinate error 7e-8). One ulp on the input moves the exact coordinates by at most 3.2e-12.
        [Fact]
        public void RoundTripInTiltedSliver()
        {
            var tri = new Triangle3d(new Vector3d(0, 0, 0), new Vector3d(300000, 150000, 75000), new Vector3d(90000, 45003, 22500));
            var p = new Vector3d(130000, 65001, 32500);
            Vector3d q = tri.PointAt(tri.BarycentricCoords(p));
            double d = q.Distance(p);
            Assert.True(d <= 1e-4, "PointAt(BarycentricCoords(p)) should be p, is " + d + " away");
        }
    }

    // Promise (MathUtil.AspectRatio, called by Triangle3d.AspectRatio): "aspect ratio of triangle", abc / (8 (s-a)(s-b)(s-c)) = circumradius / (2 inradius),
    // which is 1 for the equilateral triangle, above 1 for every other one and grows to +infinity as the triangle collapses.
    public class VecA_02_AspectRatioCollapsed
    {
        // Collinear points on the diagonal: a = sqrt2, b = 3 sqrt2, c = 4 sqrt2, s = 4 sqrt2 = c, so the exact value is +infinity.
        // Expected from the code: -7.96e14 (s - c is rounded to a negative number).
        [Fact]
        public void CollinearIsNotNegative()
        {
            var tri = new Triangle3d(new Vector3d(0, 0, 0), new Vector3d(1, 1, 0), new Vector3d(4, 4, 0));
            double r = tri.AspectRatio;
            Assert.True(r >= 1, "aspect ratio of a collapsed triangle should be +infinity (at least 1), got " + r);
        }
    }
}
