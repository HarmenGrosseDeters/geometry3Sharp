using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using Xunit;

namespace geometry3Sharp.Tests.BugHuntCloudR11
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

        // a = 300000, b = sqrt(210000^2 + 9), c = sqrt(90000^2 + 9), area = 300000 * 3 / 2 = 450000; by Heron (s-a)(s-b)(s-c) = area^2 / s, so the value is
        // a b c s / (8 area^2) = 1050000000.8154762 (60 digit arithmetic). Expected from the code: 1049999584.0, 417 too small.
        // One ulp on the input changes the exact value by about 5e-7 or less.
        [Fact]
        public void ThinCap()
        {
            var tri = new Triangle3d(new Vector3d(0, 0, 0), new Vector3d(300000, 0, 0), new Vector3d(90000, 3, 0));
            double expected = 1050000000.8154762;
            double r = tri.AspectRatio;
            Assert.True(Math.Abs(r - expected) <= 1, "expected " + expected.ToString("R") + ", got " + r.ToString("R"));
        }
    }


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

        // A unit float vector with a double origin binds to the (Vector3d, Vector3d, bool) constructor. (5,2,2).Normalized has |d|^2 - 1 = -7.2e-9 in double.
        // Expected from the code: 999.9999964 instead of 1000 (the (Vector3f, Vector3f) constructor gives 1000 for the same direction).
        [Fact]
        public void FloatDirectionWithDoubleOrigin()
        {
            Vector3f dir = new Vector3f(5, 2, 2).Normalized;
            var ray = new Ray3d(new Vector3d(0, 0, 0), dir);
            double dist = ray.PointAt(1000).Length;
            Assert.True(Math.Abs(dist - 1000) <= 1e-9, "PointAt(1000) should be 1000 from the origin, is " + dist.ToString("R"));
        }
    }


    // Promise: AngleR is the angle between two (unit) vectors; the angle of a vector with itself is 0.
    // v = (0,0,1,1).Normalized: both components are 0.7071067811865475, the dot product rounds to 1 - 2.2e-16, and acos of that is sqrt(2 * 2.2e-16) = 2.1e-8.
    // One ulp on a component turns the vector by about 1e-16. Expected from the code: 2.107e-8. (Double sibling of the known acos fault of the float vectors;
    // Vector3d and Vector2d have the same code.)
    public class VecA_04_Vector4dAngleNearZero
    {
        [Fact]
        public void AngleWithItself()
        {
            Vector4d v = new Vector4d(0, 0, 1, 1).Normalized;
            double a = v.AngleR(v);
            Assert.True(a <= 1e-13, "the angle of a vector with itself should be 0, got " + a.ToString("R"));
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
