using System;
using Xunit;
using g3;

namespace g3.Tests.BugHuntG5.Confirmed
{
    public class W3_G6_R1_ConfirmedTests
    {
        [Fact]
        public void RayIntersection_SphereSignedDouble_NaNAndInfinity_ShouldNotHit()
        {
            Vector3d origin = new Vector3d(-5.0, 0.0, 0.0);
            Vector3d dir = Vector3d.AxisX;
            Vector3d center = Vector3d.Zero;
            double t;

            Vector3d nanOrigin = new Vector3d(double.NaN, 0.0, 0.0);
            Assert.False(RayIntersection.SphereSigned(ref nanOrigin, ref dir, ref center, 1.0, out t));

            Vector3d nanDir = new Vector3d(double.NaN, 0.0, 0.0);
            Assert.False(RayIntersection.SphereSigned(ref origin, ref nanDir, ref center, 1.0, out t));

            Vector3d nanCenter = new Vector3d(0.0, double.NaN, 0.0);
            Assert.False(RayIntersection.SphereSigned(ref origin, ref dir, ref nanCenter, 1.0, out t));

            Assert.False(RayIntersection.SphereSigned(ref origin, ref dir, ref center, double.NaN, out t));
            Assert.False(RayIntersection.SphereSigned(ref origin, ref dir, ref center, double.PositiveInfinity, out t));
        }

        [Fact]
        public void RayIntersection_SphereFloat_NaNAndInfinity_ShouldNotHit()
        {
            Vector3f origin = new Vector3f(-5.0f, 0.0f, 0.0f);
            Vector3f dir = Vector3f.AxisX;
            Vector3f center = Vector3f.Zero;
            float t;

            Vector3f nanOrigin = new Vector3f(float.NaN, 0.0f, 0.0f);
            Assert.False(RayIntersection.Sphere(nanOrigin, dir, center, 1.0f, out t));
            Assert.False(RayIntersection.SphereSigned(ref nanOrigin, ref dir, ref center, 1.0f, out t));

            Vector3f nanDir = new Vector3f(float.NaN, 0.0f, 0.0f);
            Assert.False(RayIntersection.Sphere(origin, nanDir, center, 1.0f, out t));
            Assert.False(RayIntersection.SphereSigned(ref origin, ref nanDir, ref center, 1.0f, out t));

            Vector3f nanCenter = new Vector3f(0.0f, float.NaN, 0.0f);
            Assert.False(RayIntersection.Sphere(origin, dir, nanCenter, 1.0f, out t));
            Assert.False(RayIntersection.SphereSigned(ref origin, ref dir, ref nanCenter, 1.0f, out t));

            Assert.False(RayIntersection.Sphere(origin, dir, center, float.NaN, out t));
            Assert.False(RayIntersection.SphereSigned(ref origin, ref dir, ref center, float.NaN, out t));
            Assert.False(RayIntersection.Sphere(origin, dir, center, float.PositiveInfinity, out t));
            Assert.False(RayIntersection.SphereSigned(ref origin, ref dir, ref center, float.PositiveInfinity, out t));
        }

        [Fact]
        public void RayIntersection_InfiniteCylinder_NaNAndInfinity_ShouldNotHit()
        {
            Vector3f origin = Vector3f.Zero;
            Vector3f dir = Vector3f.AxisX;
            Vector3f cylOrigin = Vector3f.Zero;
            Vector3f cylAxis = Vector3f.AxisZ;
            float t;

            Vector3f nanVec = new Vector3f(float.NaN, 0.0f, 0.0f);
            Assert.False(RayIntersection.InfiniteCylinder(nanVec, dir, cylOrigin, cylAxis, 1.0f, out t));
            Assert.False(RayIntersection.InfiniteCylinderSigned(nanVec, dir, cylOrigin, cylAxis, 1.0f, out t));
            Assert.False(RayIntersection.InfiniteCylinder(origin, nanVec, cylOrigin, cylAxis, 1.0f, out t));
            Assert.False(RayIntersection.InfiniteCylinderSigned(origin, nanVec, cylOrigin, cylAxis, 1.0f, out t));
            Assert.False(RayIntersection.InfiniteCylinder(origin, dir, nanVec, cylAxis, 1.0f, out t));
            Assert.False(RayIntersection.InfiniteCylinderSigned(origin, dir, nanVec, cylAxis, 1.0f, out t));
            Assert.False(RayIntersection.InfiniteCylinder(origin, dir, cylOrigin, nanVec, 1.0f, out t));
            Assert.False(RayIntersection.InfiniteCylinderSigned(origin, dir, cylOrigin, nanVec, 1.0f, out t));
            Assert.False(RayIntersection.InfiniteCylinder(origin, dir, cylOrigin, cylAxis, float.NaN, out t));
            Assert.False(RayIntersection.InfiniteCylinderSigned(origin, dir, cylOrigin, cylAxis, float.NaN, out t));
            Assert.False(RayIntersection.InfiniteCylinder(origin, dir, cylOrigin, cylAxis, float.PositiveInfinity, out t));
            Assert.False(RayIntersection.InfiniteCylinderSigned(origin, dir, cylOrigin, cylAxis, float.PositiveInfinity, out t));
        }

        [Fact]
        public void RayIntersection_SphereFloat_FarOrigin_DirectHitAndClearMiss()
        {
            Vector3f center = Vector3f.Zero;
            float radius = 1.0f;
            float t;

            Vector3f dirHit = new Vector3f(1.0f, 1.0f, 1.0f).Normalized;
            Vector3f originHit = -10000.0f * dirHit;
            Assert.True(RayIntersection.Sphere(originHit, dirHit, center, radius, out t));
            Assert.InRange(t, 9998.9f, 9999.1f);
            Assert.True(RayIntersection.SphereSigned(ref originHit, ref dirHit, ref center, radius, out t));
            Assert.InRange(t, 9998.9f, 9999.1f);

            Vector3f dirMiss = new Vector3f(2.0f, 3.0f, 6.0f).Normalized;
            Vector3f perp = new Vector3f(-dirMiss.y, dirMiss.x, 0.0f).Normalized;
            Vector3f originMiss = -10000.0f * dirMiss + 2.0f * perp;
            Assert.False(RayIntersection.Sphere(originMiss, dirMiss, center, radius, out t));
            Assert.False(RayIntersection.SphereSigned(ref originMiss, ref dirMiss, ref center, radius, out t));
        }

        [Fact]
        public void RayIntersection_SphereSignedDouble_FarOrigin_DirectHitAndClearMiss()
        {
            Vector3d center = Vector3d.Zero;
            double radius = 5.0;
            double t;

            Vector3d dirHit = new Vector3d(2.0, 3.0, 6.0).Normalized;
            Vector3d originHit = -1e9 * dirHit;
            Assert.True(RayIntersection.SphereSigned(ref originHit, ref dirHit, ref center, radius, out t));
            Assert.InRange(t, 1e9 - 5.0 - 1e-3, 1e9 - 5.0 + 1e-3);

            Vector3d dirMiss = new Vector3d(1.0, 2.0, 2.0).Normalized;
            Vector3d perp = new Vector3d(-dirMiss.y, dirMiss.x, 0.0).Normalized;
            Vector3d originMiss = -1e9 * dirMiss + 10.0 * perp;
            Assert.False(RayIntersection.SphereSigned(ref originMiss, ref dirMiss, ref center, radius, out t));
        }

        [Fact]
        public void RayIntersection_SphereAndCylinder_NegativeRadius_ShouldNotHit()
        {
            Vector3f originF = new Vector3f(-5.0f, 0.0f, 0.0f);
            Vector3f dirF = Vector3f.AxisX;
            Vector3f centerF = Vector3f.Zero;
            float tf;

            Assert.False(RayIntersection.Sphere(originF, dirF, centerF, -2.0f, out tf));
            Assert.False(RayIntersection.SphereSigned(ref originF, ref dirF, ref centerF, -2.0f, out tf));

            Vector3d originD = new Vector3d(-5.0, 0.0, 0.0);
            Vector3d dirD = Vector3d.AxisX;
            Vector3d centerD = Vector3d.Zero;
            double td;
            Assert.False(RayIntersection.SphereSigned(ref originD, ref dirD, ref centerD, -2.0, out td));

            Vector3f insideOrigin = Vector3f.Zero;
            Vector3f axis = Vector3f.AxisZ;
            Assert.False(RayIntersection.InfiniteCylinder(insideOrigin, dirF, centerF, axis, -2.0f, out tf));
            Assert.False(RayIntersection.InfiniteCylinderSigned(insideOrigin, dirF, centerF, axis, -2.0f, out tf));
        }

        [Fact]
        public void RayIntersection_Sphere_ZeroDirectionInsideSphere_ShouldNotHit()
        {
            Vector3f originF = Vector3f.Zero;
            Vector3f zeroDirF = Vector3f.Zero;
            Vector3f centerF = Vector3f.Zero;
            float tf;

            Assert.False(RayIntersection.Sphere(originF, zeroDirF, centerF, 1.0f, out tf));
            Assert.False(RayIntersection.SphereSigned(ref originF, ref zeroDirF, ref centerF, 1.0f, out tf));

            Vector3d originD = Vector3d.Zero;
            Vector3d zeroDirD = Vector3d.Zero;
            Vector3d centerD = Vector3d.Zero;
            double td;
            Assert.False(RayIntersection.SphereSigned(ref originD, ref zeroDirD, ref centerD, 1.0, out td));
        }

        [Fact]
        public void IntrLine2Triangle2_TriangleLineRelations_NaNInput_ShouldNotClassifyAsOnLine()
        {
            Triangle2d triWithNaN = new Triangle2d(
                new Vector2d(double.NaN, double.NaN),
                new Vector2d(0.0, 2.0),
                new Vector2d(2.0, 2.0));
            Vector3d dist = Vector3d.Zero;
            Vector3i sign = Vector3i.Zero;
            int positive = 0, negative = 0, zero = 0;

            IntrLine2Triangle2.TriangleLineRelations(
                Vector2d.Zero, Vector2d.AxisX, triWithNaN,
                ref dist, ref sign, ref positive, ref negative, ref zero);

            Assert.Equal(0, zero);
            Assert.True(double.IsNaN(dist[0]));

            Triangle2d finiteTri = new Triangle2d(
                new Vector2d(0.0, 1.0),
                new Vector2d(2.0, 1.0),
                new Vector2d(1.0, 2.0));
            IntrLine2Triangle2.TriangleLineRelations(
                new Vector2d(double.NaN, 0.0), Vector2d.AxisX, finiteTri,
                ref dist, ref sign, ref positive, ref negative, ref zero);

            Assert.Equal(0, zero);
        }

        [Fact]
        public void IntrLine2Triangle2_DegenerateTriangle_TransverseCrossing_ShouldBeSinglePoint()
        {
            Triangle2d degenerateTri = new Triangle2d(
                new Vector2d(0.0, 0.0),
                new Vector2d(1.0, 1.0),
                new Vector2d(3.0, 3.0));
            Line2d line = new Line2d(new Vector2d(0.0, 0.7), new Vector2d(0.8, 0.6));

            IntrLine2Triangle2 intr = new IntrLine2Triangle2(line, degenerateTri).Compute();

            Assert.Equal(IntersectionResult.Intersects, intr.Result);
            Assert.Equal(IntersectionType.Point, intr.Type);
            Assert.Equal(1, intr.Quantity);
            Assert.True(intr.IsSimpleIntersection);
            Assert.InRange(intr.Param0, 3.5 - 1e-12, 3.5 + 1e-12);
            Assert.True(intr.Point0.Distance(new Vector2d(2.8, 2.8)) < 1e-12);
        }

        [Fact]
        public void RayIntersection_InfiniteCylinder_ExteriorRayAimedAtCylinder_ShouldHit()
        {
            Vector3f origin = new Vector3f(-5.0f, 0.0f, 0.0f);
            Vector3f dir = Vector3f.AxisX;
            Vector3f cylOrigin = Vector3f.Zero;
            Vector3f cylAxis = Vector3f.AxisZ;
            float t;

            Assert.True(RayIntersection.InfiniteCylinder(origin, dir, cylOrigin, cylAxis, 1.0f, out t));
            Assert.InRange(t, 4.0f - 1e-4f, 4.0f + 1e-4f);

            Assert.True(RayIntersection.InfiniteCylinderSigned(origin, dir, cylOrigin, cylAxis, 1.0f, out t));
            Assert.InRange(t, 4.0f - 1e-4f, 4.0f + 1e-4f);
        }

        [Fact]
        public void RayIntersection_InfiniteCylinder_NonUnitAxis_OriginOnAxis_ShouldHit()
        {
            Vector3f origin = new Vector3f(0.0f, 0.0f, 1.0f);
            Vector3f dir = Vector3f.AxisX;
            Vector3f cylOrigin = Vector3f.Zero;
            Vector3f nonUnitAxis = new Vector3f(0.0f, 0.0f, 2.0f);
            float t;

            Assert.True(RayIntersection.InfiniteCylinder(origin, dir, cylOrigin, nonUnitAxis, 1.0f, out t));
            Assert.InRange(t, 1.0f - 1e-4f, 1.0f + 1e-4f);

            Assert.True(RayIntersection.InfiniteCylinderSigned(origin, dir, cylOrigin, nonUnitAxis, 1.0f, out t));
            Assert.InRange(t, -1.0f - 1e-4f, -1.0f + 1e-4f);
        }

        [Fact]
        public void RayIntersection_InfiniteCylinder_TangentZeroRadiusAndSurfaceParallel_ShouldHit()
        {
            Vector3f cylOrigin = Vector3f.Zero;
            Vector3f cylAxis = Vector3f.AxisZ;
            float t;

            Vector3f onSurface = new Vector3f(1.0f, 0.0f, 0.0f);
            Assert.True(RayIntersection.InfiniteCylinder(onSurface, Vector3f.AxisY, cylOrigin, cylAxis, 1.0f, out t));
            Assert.InRange(t, -1e-4f, 1e-4f);
            Assert.True(RayIntersection.InfiniteCylinderSigned(onSurface, Vector3f.AxisY, cylOrigin, cylAxis, 1.0f, out t));
            Assert.InRange(t, -1e-4f, 1e-4f);

            Assert.True(RayIntersection.InfiniteCylinder(Vector3f.Zero, Vector3f.AxisX, cylOrigin, cylAxis, 0.0f, out t));
            Assert.InRange(t, -1e-4f, 1e-4f);
            Assert.True(RayIntersection.InfiniteCylinderSigned(Vector3f.Zero, Vector3f.AxisX, cylOrigin, cylAxis, 0.0f, out t));
            Assert.InRange(t, -1e-4f, 1e-4f);

            Assert.True(RayIntersection.InfiniteCylinder(onSurface, Vector3f.AxisZ, cylOrigin, cylAxis, 1.0f, out t));
            Assert.InRange(t, -1e-4f, 1e-4f);
            Assert.True(RayIntersection.InfiniteCylinderSigned(onSurface, Vector3f.AxisZ, cylOrigin, cylAxis, 1.0f, out t));
            Assert.InRange(t, -1e-4f, 1e-4f);
        }

        [Fact]
        public void IntrLine2Triangle2_Reuse_InvalidQuery_ShouldResetQuantity()
        {
            Triangle2d tri = new Triangle2d(new Vector2d(0.0, 0.0), new Vector2d(2.0, 0.0), new Vector2d(0.0, 2.0));
            Line2d hitLine = new Line2d(new Vector2d(0.0, 0.5), Vector2d.AxisX);

            IntrLine2Triangle2 intr = new IntrLine2Triangle2(hitLine, tri).Compute();
            Assert.Equal(IntersectionResult.Intersects, intr.Result);
            Assert.Equal(2, intr.Quantity);

            intr.Line = new Line2d(Vector2d.Zero, new Vector2d(2.0, 0.0));
            Assert.False(intr.Find());
            Assert.Equal(IntersectionResult.InvalidQuery, intr.Result);
            Assert.Equal(IntersectionType.Empty, intr.Type);
            Assert.Equal(0, intr.Quantity);

            intr.Line = hitLine;
            Assert.True(intr.Find());
            Assert.Equal(2, intr.Quantity);

            intr.Line = new Line2d(new Vector2d(double.NaN, 0.0), Vector2d.AxisX);
            Assert.False(intr.Find());
            Assert.Equal(IntersectionResult.InvalidQuery, intr.Result);
            Assert.Equal(IntersectionType.Empty, intr.Type);
            Assert.Equal(0, intr.Quantity);
        }

        [Fact]
        public void IntrLine2Triangle2_FarLineOrigin_SmallTriangle_CrossingPointsOrderAndAccuracy()
        {
            double sz = 1e-9;
            Vector2d v0 = new Vector2d(-sz, -sz);
            Vector2d v1 = new Vector2d(sz, -sz);
            Vector2d v2 = new Vector2d(0.0, sz);
            Triangle2d ccw = new Triangle2d(v0, v1, v2);
            Triangle2d cw = new Triangle2d(v0, v2, v1);

            Vector2d origin = new Vector2d(-600000000.0, -250000000.0);
            Vector2d dir = new Vector2d(12.0 / 13.0, 5.0 / 13.0);
            Line2d line = new Line2d(origin, dir);

            IntrLine2Triangle2 intrCcw = new IntrLine2Triangle2(line, ccw).Compute();
            IntrLine2Triangle2 intrCw = new IntrLine2Triangle2(line, cw).Compute();

            Assert.Equal(IntersectionResult.Intersects, intrCcw.Result);
            Assert.Equal(IntersectionType.Segment, intrCcw.Type);
            Assert.Equal(2, intrCcw.Quantity);

            Vector2d expectedP0 = new Vector2d(-12.0 / 19.0 * sz, -5.0 / 19.0 * sz);
            Vector2d expectedP1 = new Vector2d(12.0 / 29.0 * sz, 5.0 / 29.0 * sz);

            Assert.True(intrCcw.Point0.Distance(expectedP0) < 1e-12);
            Assert.True(intrCcw.Point1.Distance(expectedP1) < 1e-12);
            Assert.True((intrCcw.Point1 - intrCcw.Point0).Dot(dir) > 0.0);
            Assert.True(intrCcw.Point0.Distance(intrCw.Point0) < 1e-12);
            Assert.True(intrCcw.Point1.Distance(intrCw.Point1) < 1e-12);
        }
}
}
