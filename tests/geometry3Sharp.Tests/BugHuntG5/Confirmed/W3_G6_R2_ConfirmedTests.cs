using System;
using Xunit;

namespace g3.Tests.BugHuntG5.Confirmed
{
    public class W3_G6_R2_ConfirmedTests
    {
        [Fact]
        public void SphereSigned_Double_DeadCenterFarOrigin_MustHit()
        {
            Vector3d d = new Vector3d(2.0, 3.0, 6.0).Normalized;
            Vector3d o = -5e8 * d;
            Vector3d c = Vector3d.Zero;
            double r = 1.0;
            double t;
            bool hit = RayIntersection.SphereSigned(ref o, ref d, ref c, r, out t);
            Assert.True(hit);
            Assert.InRange(t, 5e8 - 1.0 - 1e-4, 5e8 - 1.0 + 1e-4);
        }

        [Fact]
        public void SphereSigned_Double_ClearMissFarOrigin_MustNotHit()
        {
            Vector3d d = new Vector3d(1.0, 1.0, 1.0).Normalized;
            Vector3d perp = new Vector3d(1.0, -1.0, 0.0).Normalized;
            Vector3d o = -5e8 * d + 5.0 * perp;
            Vector3d c = Vector3d.Zero;
            double r = 1.0;
            double t;
            bool hit = RayIntersection.SphereSigned(ref o, ref d, ref c, r, out t);
            Assert.False(hit);
        }

        [Fact]
        public void Sphere_Float_DeadCenterFarOrigin_MustHitAndMatchT()
        {
            Vector3f d = new Vector3f(1.0f, 2.0f, 3.0f).Normalized;
            Vector3f o = -10000.0f * d;
            Vector3f c = Vector3f.Zero;
            float r = 1.0f;
            float t;
            float tSigned;
            bool hit = RayIntersection.Sphere(o, d, c, r, out t);
            bool hitSigned = RayIntersection.SphereSigned(ref o, ref d, ref c, r, out tSigned);
            Assert.True(hit);
            Assert.True(hitSigned);
            Assert.InRange(t, 9998.9f, 9999.1f);
            Assert.InRange(tSigned, 9998.9f, 9999.1f);
        }

        [Fact]
        public void Sphere_Float_ModerateDistance_HitParameterAccuracy()
        {
            Vector3f d = new Vector3f(1.0f, 2.0f, 3.0f).Normalized;
            Vector3f o = -5000.0f * d;
            Vector3f c = Vector3f.Zero;
            float r = 1.0f;
            float t;
            bool hit = RayIntersection.Sphere(o, d, c, r, out t);
            Assert.True(hit);
            Assert.InRange(t, 4998.95f, 4999.05f);
        }

        [Fact]
        public void Sphere_And_SphereSigned_NonFiniteInputs_MustReturnFalse()
        {
            Vector3f ofNan = new Vector3f(float.NaN, 0.0f, 0.0f);
            Vector3f ofInf = new Vector3f(float.PositiveInfinity, 0.0f, 0.0f);
            Vector3f ofOk = new Vector3f(-5.0f, 0.0f, 0.0f);
            Vector3f dfNan = new Vector3f(float.NaN, 0.0f, 0.0f);
            Vector3f dfOk = Vector3f.AxisX;
            Vector3f cfNan = new Vector3f(float.NaN, 0.0f, 0.0f);
            Vector3f cfOk = Vector3f.Zero;
            float tf;

            Assert.False(RayIntersection.Sphere(ofNan, dfOk, cfOk, 1.0f, out tf));
            Assert.False(RayIntersection.Sphere(ofInf, dfOk, cfOk, 1.0f, out tf));
            Assert.False(RayIntersection.Sphere(ofOk, dfNan, cfOk, 1.0f, out tf));
            Assert.False(RayIntersection.Sphere(ofOk, dfOk, cfNan, 1.0f, out tf));
            Assert.False(RayIntersection.Sphere(ofOk, dfOk, cfOk, float.NaN, out tf));

            Assert.False(RayIntersection.SphereSigned(ref ofNan, ref dfOk, ref cfOk, 1.0f, out tf));
            Assert.False(RayIntersection.SphereSigned(ref ofInf, ref dfOk, ref cfOk, 1.0f, out tf));
            Assert.False(RayIntersection.SphereSigned(ref ofOk, ref dfNan, ref cfOk, 1.0f, out tf));
            Assert.False(RayIntersection.SphereSigned(ref ofOk, ref dfOk, ref cfNan, 1.0f, out tf));
            Assert.False(RayIntersection.SphereSigned(ref ofOk, ref dfOk, ref cfOk, float.NaN, out tf));

            Vector3d odNan = new Vector3d(double.NaN, 0.0, 0.0);
            Vector3d odInf = new Vector3d(double.PositiveInfinity, 0.0, 0.0);
            Vector3d odOk = new Vector3d(-5.0, 0.0, 0.0);
            Vector3d ddNan = new Vector3d(double.NaN, 0.0, 0.0);
            Vector3d ddOk = Vector3d.AxisX;
            Vector3d cdNan = new Vector3d(double.NaN, 0.0, 0.0);
            Vector3d cdOk = Vector3d.Zero;
            double td;

            Assert.False(RayIntersection.SphereSigned(ref odNan, ref ddOk, ref cdOk, 1.0, out td));
            Assert.False(RayIntersection.SphereSigned(ref odInf, ref ddOk, ref cdOk, 1.0, out td));
            Assert.False(RayIntersection.SphereSigned(ref odOk, ref ddNan, ref cdOk, 1.0, out td));
            Assert.False(RayIntersection.SphereSigned(ref odOk, ref ddOk, ref cdNan, 1.0, out td));
            Assert.False(RayIntersection.SphereSigned(ref odOk, ref ddOk, ref cdOk, double.NaN, out td));
        }

        [Fact]
        public void InfiniteCylinder_And_Signed_NonFiniteInputs_MustReturnFalse()
        {
            Vector3f okO = Vector3f.Zero;
            Vector3f okD = Vector3f.AxisX;
            Vector3f okC = Vector3f.Zero;
            Vector3f okA = Vector3f.AxisZ;
            Vector3f nanV = new Vector3f(float.NaN, 0.0f, 0.0f);
            float t;

            Assert.False(RayIntersection.InfiniteCylinder(nanV, okD, okC, okA, 1.0f, out t));
            Assert.False(RayIntersection.InfiniteCylinder(okO, nanV, okC, okA, 1.0f, out t));
            Assert.False(RayIntersection.InfiniteCylinder(okO, okD, nanV, okA, 1.0f, out t));
            Assert.False(RayIntersection.InfiniteCylinder(okO, okD, okC, nanV, 1.0f, out t));
            Assert.False(RayIntersection.InfiniteCylinder(okO, okD, okC, okA, float.NaN, out t));

            Assert.False(RayIntersection.InfiniteCylinderSigned(nanV, okD, okC, okA, 1.0f, out t));
            Assert.False(RayIntersection.InfiniteCylinderSigned(okO, nanV, okC, okA, 1.0f, out t));
            Assert.False(RayIntersection.InfiniteCylinderSigned(okO, okD, nanV, okA, 1.0f, out t));
            Assert.False(RayIntersection.InfiniteCylinderSigned(okO, okD, okC, nanV, 1.0f, out t));
            Assert.False(RayIntersection.InfiniteCylinderSigned(okO, okD, okC, okA, float.NaN, out t));
        }

        [Fact]
        public void RayIntersection_NegativeRadius_MustReturnFalse()
        {
            Vector3f of = new Vector3f(-5.0f, 0.0f, 0.0f);
            Vector3f df = Vector3f.AxisX;
            Vector3f cf = Vector3f.Zero;
            float tf;
            Assert.False(RayIntersection.Sphere(of, df, cf, -1.0f, out tf));
            Assert.False(RayIntersection.SphereSigned(ref of, ref df, ref cf, -1.0f, out tf));

            Vector3d od = new Vector3d(-5.0, 0.0, 0.0);
            Vector3d dd = Vector3d.AxisX;
            Vector3d cd = Vector3d.Zero;
            double td;
            Assert.False(RayIntersection.SphereSigned(ref od, ref dd, ref cd, -1.0, out td));

            Assert.False(RayIntersection.InfiniteCylinder(Vector3f.Zero, Vector3f.AxisX, Vector3f.Zero, Vector3f.AxisZ, -1.0f, out tf));
            Assert.False(RayIntersection.InfiniteCylinderSigned(Vector3f.Zero, Vector3f.AxisX, Vector3f.Zero, Vector3f.AxisZ, -1.0f, out tf));
        }

        [Fact]
        public void Sphere_And_SphereSigned_ZeroDirectionInsideSphere_MustReturnFalse()
        {
            Vector3f of = Vector3f.Zero;
            Vector3f df = Vector3f.Zero;
            Vector3f cf = Vector3f.Zero;
            float tf;
            Assert.False(RayIntersection.Sphere(of, df, cf, 1.0f, out tf));
            Assert.False(RayIntersection.SphereSigned(ref of, ref df, ref cf, 1.0f, out tf));

            Vector3d od = Vector3d.Zero;
            Vector3d dd = Vector3d.Zero;
            Vector3d cd = Vector3d.Zero;
            double td;
            Assert.False(RayIntersection.SphereSigned(ref od, ref dd, ref cd, 1.0, out td));
        }

        [Fact]
        public void IntrLine2Triangle2_CollinearTriangleOnLine_FarOrigin_MustFindExactSegment()
        {
            double dx = 0.6;
            double dy = 0.8;
            Vector2d dir = new Vector2d(dx, dy);
            Vector2d origin = new Vector2d(536870912.0 * dx, 536870912.0 * dy);
            Triangle2d tri = new Triangle2d(
                new Vector2d(2.0 * dx, 2.0 * dy),
                new Vector2d(4.0 * dx, 4.0 * dy),
                new Vector2d(32.0 * dx, 32.0 * dy));

            IntrLine2Triangle2 intr = new IntrLine2Triangle2(new Line2d(origin, dir), tri);
            Assert.True(intr.Find());
            Assert.Equal(IntersectionResult.Intersects, intr.Result);
            Assert.Equal(IntersectionType.Segment, intr.Type);
            Assert.Equal(2, intr.Quantity);
            Assert.True(intr.Point0.Distance(new Vector2d(2.0 * dx, 2.0 * dy)) < 1e-6);
            Assert.True(intr.Point1.Distance(new Vector2d(32.0 * dx, 32.0 * dy)) < 1e-6);
        }

        [Fact]
        public void IntrLine2Triangle2_CollinearTriangleOnLine_FarOrigin_PartialSignFlip_MustNotTruncateSegment()
        {
            double dx = 0.6;
            double dy = 0.8;
            Vector2d dir = new Vector2d(dx, dy);
            Vector2d origin = new Vector2d(536870912.0 * dx, 536870912.0 * dy);
            Triangle2d tri = new Triangle2d(
                new Vector2d(1.0 * dx, 1.0 * dy),
                new Vector2d(2.0 * dx, 2.0 * dy),
                new Vector2d(4.0 * dx, 4.0 * dy));

            IntrLine2Triangle2 intr = new IntrLine2Triangle2(new Line2d(origin, dir), tri);
            Assert.True(intr.Find());
            Assert.Equal(IntersectionType.Segment, intr.Type);
            Assert.Equal(2, intr.Quantity);
            Assert.InRange((intr.Point1 - intr.Point0).Length, 3.0 - 1e-6, 3.0 + 1e-6);
        }

        [Fact]
        public void IntrLine2Triangle2_CollinearTriangle_TransverseCrossing_MustBePointNotSegment()
        {
            Triangle2d triA = new Triangle2d(new Vector2d(0.0, 0.0), new Vector2d(1.0, 1.0), new Vector2d(5.0, 5.0));
            Line2d lineA = new Line2d(new Vector2d(2.0, 2.0), new Vector2d(0.6, 0.8));
            IntrLine2Triangle2 intrA = new IntrLine2Triangle2(lineA, triA);
            Assert.True(intrA.Find());
            Assert.Equal(IntersectionType.Point, intrA.Type);
            Assert.Equal(1, intrA.Quantity);
            Assert.True(intrA.IsSimpleIntersection);
            Assert.True(intrA.Point0.Distance(new Vector2d(2.0, 2.0)) < 1e-12);

            Triangle2d triB = new Triangle2d(new Vector2d(0.0, 0.0), new Vector2d(1.0, 1.0), new Vector2d(4.0, 4.0));
            Line2d lineB = new Line2d(new Vector2d(1.0, 1.0), new Vector2d(0.6, 0.8));
            IntrLine2Triangle2 intrB = new IntrLine2Triangle2(lineB, triB);
            Assert.True(intrB.Find());
            Assert.Equal(IntersectionType.Point, intrB.Type);
            Assert.Equal(1, intrB.Quantity);
            Assert.True(intrB.IsSimpleIntersection);
            Assert.True(intrB.Point0.Distance(new Vector2d(1.0, 1.0)) < 1e-12);
        }

        [Fact]
        public void TriangleLineRelations_NaNInput_MustNotClassifyVerticesAsOnLine()
        {
            Triangle2d tri = new Triangle2d(
                new Vector2d(double.NaN, 1.0),
                new Vector2d(0.0, 1.0),
                new Vector2d(1.0, 1.0));
            Vector3d dist = Vector3d.Zero;
            Vector3i sign = Vector3i.Zero;
            int pos = 0;
            int neg = 0;
            int zero = 0;
            IntrLine2Triangle2.TriangleLineRelations(
                Vector2d.Zero, Vector2d.AxisX, tri,
                ref dist, ref sign, ref pos, ref neg, ref zero);
            Assert.Equal(0, zero);
            Assert.True(double.IsNaN(dist[0]));
        }

        [Fact]
        public void IntrLine2Triangle2_UnitTriangle_FarLineOrigin_CrossingPointAccuracy()
        {
            double dx = 0.6;
            double dy = 0.8;
            Vector2d dir = new Vector2d(dx, dy);
            Vector2d origin = new Vector2d(1073741824.0 * dx, 1073741824.0 * dy);
            Triangle2d tri = new Triangle2d(
                new Vector2d(-1.0, 0.0),
                new Vector2d(1.0, 0.0),
                new Vector2d(0.0, 1.0));

            IntrLine2Triangle2 intr = new IntrLine2Triangle2(new Line2d(origin, dir), tri);
            Assert.True(intr.Find());
            Assert.Equal(IntersectionType.Segment, intr.Type);
            Assert.Equal(2, intr.Quantity);
            Assert.True(intr.Point0.Distance(Vector2d.Zero) < 1e-12);
            Assert.True(intr.Point1.Distance(new Vector2d(3.0 / 7.0, 4.0 / 7.0)) < 1e-12);
        }

        [Fact]
        public void IntrLine2Triangle2_SmallTriangle_FarLineOrigin_CrossingPointAndOrder()
        {
            double dx = 0.6;
            double dy = 0.8;
            Vector2d dir = new Vector2d(dx, dy);
            Vector2d origin = new Vector2d(1073741824.0 * dx, 1073741824.0 * dy);
            double s = 1e-8;
            Triangle2d tri = new Triangle2d(
                new Vector2d(0.5 * s, -0.5 * s),
                new Vector2d(1.0 * s, 1.5 * s),
                new Vector2d(-0.5 * s, 1.5 * s));

            IntrLine2Triangle2 intr = new IntrLine2Triangle2(new Line2d(origin, dir), tri);
            Assert.True(intr.Find());
            Assert.Equal(IntersectionType.Segment, intr.Type);
            Assert.Equal(2, intr.Quantity);
            Assert.True((intr.Point1 - intr.Point0).Dot(dir) > 0.0);
            Assert.True(intr.Point0.Distance(new Vector2d(1.5e-9, 2.0e-9)) < 1e-14);
            Assert.True(intr.Point1.Distance(new Vector2d(9.375e-9, 1.25e-8)) < 1e-14);
        }

        [Fact]
        public void IntrLine2Triangle2_Reuse_SegmentToInvalidQuery_MustResetQuantityAndOutputs()
        {
            Triangle2d tri = new Triangle2d(new Vector2d(0.0, 0.0), new Vector2d(4.0, 0.0), new Vector2d(0.0, 4.0));
            Line2d segLine = new Line2d(new Vector2d(-1.0, 1.0), Vector2d.AxisX);
            IntrLine2Triangle2 intr = new IntrLine2Triangle2(segLine, tri);
            Assert.True(intr.Find());
            Assert.Equal(2, intr.Quantity);

            intr.Line = new Line2d(Vector2d.Zero, Vector2d.Zero);
            Assert.False(intr.Find());
            Assert.Equal(IntersectionResult.InvalidQuery, intr.Result);
            Assert.Equal(IntersectionType.Empty, intr.Type);
            Assert.Equal(0, intr.Quantity);
            Assert.Equal(Vector2d.Zero, intr.Point0);
            Assert.Equal(Vector2d.Zero, intr.Point1);
            Assert.Equal(0.0, intr.Param0);
            Assert.Equal(0.0, intr.Param1);

            intr.Line = segLine;
            Assert.True(intr.Find());
            Assert.Equal(2, intr.Quantity);

            intr.Line = new Line2d(new Vector2d(double.NaN, 0.0), Vector2d.AxisX);
            Assert.False(intr.Find());
            Assert.Equal(IntersectionResult.InvalidQuery, intr.Result);
            Assert.Equal(IntersectionType.Empty, intr.Type);
            Assert.Equal(0, intr.Quantity);
            Assert.Equal(Vector2d.Zero, intr.Point0);
            Assert.Equal(Vector2d.Zero, intr.Point1);
            Assert.Equal(0.0, intr.Param0);
            Assert.Equal(0.0, intr.Param1);
        }

        [Fact]
        public void InfiniteCylinder_And_Signed_ExternalRayAimedAtCylinder_MustHit()
        {
            Vector3f o = new Vector3f(-5.0f, 0.0f, 0.0f);
            Vector3f d = Vector3f.AxisX;
            Vector3f c = Vector3f.Zero;
            Vector3f a = Vector3f.AxisZ;
            float t;
            float tSigned;
            Assert.True(RayIntersection.InfiniteCylinder(o, d, c, a, 1.0f, out t));
            Assert.InRange(t, 3.999f, 4.001f);
            Assert.True(RayIntersection.InfiniteCylinderSigned(o, d, c, a, 1.0f, out tSigned));
            Assert.InRange(tSigned, 3.999f, 4.001f);
        }

        [Fact]
        public void InfiniteCylinder_OnSurfaceInward_NonUnitAxis_And_FarOnAxis_MustHit()
        {
            double ang = 4.0 * Math.PI / 180.0;
            float cx = (float)Math.Cos(ang);
            float sy = (float)Math.Sin(ang);
            Vector3f surfO = new Vector3f(cx, sy, 0.0f);
            Vector3f surfD = new Vector3f(-cx, -sy, 0.0f);
            float t;
            Assert.True(RayIntersection.InfiniteCylinder(surfO, surfD, Vector3f.Zero, Vector3f.AxisZ, 1.0f, out t));
            Assert.InRange(t, 0.0f, 2.001f);

            Assert.True(RayIntersection.InfiniteCylinder(
                new Vector3f(0.0f, 0.0f, 1.0f), Vector3f.AxisX,
                Vector3f.Zero, new Vector3f(0.0f, 0.0f, 2.0f), 1.0f, out t));
            Assert.InRange(t, 0.999f, 1.001f);

            Vector3f tiltedAxis = new Vector3f(1.0f, 2.0f, 3.0f).Normalized;
            Vector3f farO = 1e7f * tiltedAxis;
            Assert.True(RayIntersection.InfiniteCylinder(farO, Vector3f.AxisX, Vector3f.Zero, tiltedAxis, 1.0f, out t));
            float expectedT = (float)Math.Sqrt(14.0 / 13.0);
            Assert.InRange(t, expectedT - 1e-2f, expectedT + 1e-2f);
        }

        [Fact]
        public void InfiniteCylinder_Tangent_Generator_And_ZeroRadius_MustHit()
        {
            float t;
            Assert.True(RayIntersection.InfiniteCylinder(
                new Vector3f(1.0f, 0.0f, 0.0f), Vector3f.AxisY,
                Vector3f.Zero, Vector3f.AxisZ, 1.0f, out t));
            Assert.InRange(t, -1e-4f, 1e-4f);

            Assert.True(RayIntersection.InfiniteCylinder(
                new Vector3f(1.0f, 0.0f, 0.0f), Vector3f.AxisZ,
                Vector3f.Zero, Vector3f.AxisZ, 1.0f, out t));
            Assert.InRange(t, -1e-4f, 1e-4f);

            Assert.True(RayIntersection.InfiniteCylinder(
                Vector3f.Zero, Vector3f.AxisX,
                Vector3f.Zero, Vector3f.AxisZ, 0.0f, out t));
            Assert.InRange(t, -1e-4f, 1e-4f);
        }
}
}
