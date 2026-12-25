using System;
using Xunit;
using g3;

namespace g3.Tests.BugHuntG5.Confirmed
{
    public class W2_G4_R1_ConfirmedTests
    {
        private static DMesh3 MakeUnitCubeMesh()
        {
            DMesh3 mesh = new DMesh3();
            int v0 = mesh.AppendVertex(new Vector3d(-1.0, -1.0, -1.0));
            int v1 = mesh.AppendVertex(new Vector3d(1.0, -1.0, -1.0));
            int v2 = mesh.AppendVertex(new Vector3d(1.0, 1.0, -1.0));
            int v3 = mesh.AppendVertex(new Vector3d(-1.0, 1.0, -1.0));
            int v4 = mesh.AppendVertex(new Vector3d(-1.0, -1.0, 1.0));
            int v5 = mesh.AppendVertex(new Vector3d(1.0, -1.0, 1.0));
            int v6 = mesh.AppendVertex(new Vector3d(1.0, 1.0, 1.0));
            int v7 = mesh.AppendVertex(new Vector3d(-1.0, 1.0, 1.0));

            mesh.AppendTriangle(v0, v2, v1);
            mesh.AppendTriangle(v0, v3, v2);
            mesh.AppendTriangle(v4, v5, v6);
            mesh.AppendTriangle(v4, v6, v7);
            mesh.AppendTriangle(v0, v1, v5);
            mesh.AppendTriangle(v0, v5, v4);
            mesh.AppendTriangle(v3, v7, v6);
            mesh.AppendTriangle(v3, v6, v2);
            mesh.AppendTriangle(v0, v4, v7);
            mesh.AppendTriangle(v0, v7, v3);
            mesh.AppendTriangle(v1, v2, v6);
            mesh.AppendTriangle(v1, v6, v5);
            return mesh;
        }

        [Fact]
        public void CylinderProjectionTarget_Frame3fAxis_AtLargeAxialCoordinate_PreservesAxialProjection()
        {
            Vector3f rotAxis = new Vector3f(1.0f, 2.0f, 3.0f).Normalized;
            for (int k = 0; k < 8; ++k) {
                float angle = 15.0f + 10.0f * k;
                Frame3f frame = new Frame3f(Vector3f.Zero, Quaternionf.AxisAngleD(rotAxis, angle));
                Cylinder3d cyl = new Cylinder3d(frame, 1.0, double.PositiveInfinity, 1);
                CylinderProjectionTarget target = new CylinderProjectionTarget { Cylinder = cyl };

                Vector3d axisUnit = cyl.Axis.Direction.Normalized;
                Vector3d radial = (Vector3d)frame.GetAxis(0);
                radial = (radial - radial.Dot(axisUnit) * axisUnit).Normalized;

                double axialCoord = 1e9;
                Vector3d query = axialCoord * axisUnit + 3.0 * radial;
                Vector3d proj = target.Project(query);
                Vector3d expected = axialCoord * axisUnit + 1.0 * radial;

                Assert.True(proj.IsFinite);
                Assert.True(proj.Distance(expected) < 1e-3);
            }
        }

        [Fact]
        public void Circle3d_FromFrame3f_AtLargeRadius_MaintainsRadiusAndPlaneInvariants()
        {
            Vector3f rotAxis = new Vector3f(1.0f, 2.0f, 3.0f).Normalized;
            double radius = 1e9;
            double[] ts = { 0.0, 0.125, 0.25, 0.375 };

            for (int k = 0; k < 8; ++k) {
                float angle = 15.0f + 10.0f * k;
                Frame3f frame = new Frame3f(Vector3f.Zero, Quaternionf.AxisAngleD(rotAxis, angle));
                Circle3d circle = new Circle3d(frame, radius, 1);
                Vector3d normalUnit = circle.Normal.Normalized;

                for (int i = 0; i < ts.Length; ++i) {
                    Vector3d pt = circle.SampleT(ts[i]);
                    Assert.True(Math.Abs(pt.Distance(circle.Center) - radius) < 1e-3);
                    Assert.True(Math.Abs((pt - circle.Center).Dot(normalUnit)) < 1e-3);
                }

                CircleProjectionTarget target = new CircleProjectionTarget { Circle = circle };
                Vector3d proj = target.Project(circle.Center + 10.0 * normalUnit);
                Assert.True(Math.Abs(proj.Distance(circle.Center) - radius) < 1e-3);
                Assert.True(Math.Abs((proj - circle.Center).Dot(normalUnit)) < 1e-3);
            }
        }

        [Fact]
        public void TransformedMeshProjectionTarget_NonUniformScale_ProjectsToClosestPointOnTiltedPlane()
        {
            DMesh3 mesh = new DMesh3();
            int v0 = mesh.AppendVertex(new Vector3d(-100.0, 100.0, -100.0));
            int v1 = mesh.AppendVertex(new Vector3d(100.0, -100.0, -100.0));
            int v2 = mesh.AppendVertex(new Vector3d(0.0, 0.0, 200.0));
            mesh.AppendTriangle(v0, v1, v2);

            TransformedMeshProjectionTarget target = new TransformedMeshProjectionTarget(mesh);
            TransformSequence xform = new TransformSequence();
            xform.AppendScale(new Vector3d(1.0, 10.0, 1.0));
            target.SetTransform(xform);

            Vector3d proj = target.Project(new Vector3d(1.0, 1.0, 0.0));
            Vector3d expected = new Vector3d(90.0 / 101.0, -9.0 / 101.0, 0.0);

            Assert.True(proj.Distance(expected) < 1e-9);
        }

        [Fact]
        public void TransformedMeshProjectionTarget_NonUniformScale_SelectsClosestFaceOfScaledBox()
        {
            DMesh3 cube = MakeUnitCubeMesh();
            TransformedMeshProjectionTarget target = new TransformedMeshProjectionTarget(cube);
            TransformSequence xform = new TransformSequence();
            xform.AppendScale(new Vector3d(1.0, 0.1, 1.0));
            target.SetTransform(xform);

            Vector3d proj = target.Project(new Vector3d(0.8, 9.5, 0.0));
            Vector3d expected = new Vector3d(1.0, 9.5, 0.0);

            Assert.True(proj.Distance(expected) < 1e-9);
        }

        [Fact]
        public void TransformedMeshProjectionTarget_NonUniformScale_ReturnsInverseTransposeNormal()
        {
            DMesh3 mesh = new DMesh3();
            int v0 = mesh.AppendVertex(new Vector3d(0.0, 0.0, 0.0));
            int v1 = mesh.AppendVertex(new Vector3d(1.0, -1.0, 0.0));
            int v2 = mesh.AppendVertex(new Vector3d(0.0, 0.0, 1.0));
            mesh.AppendTriangle(v0, v1, v2);

            TransformedMeshProjectionTarget target = new TransformedMeshProjectionTarget(mesh);
            TransformSequence xform = new TransformSequence();
            xform.AppendScale(new Vector3d(1.0, 2.0, 1.0));
            target.SetTransform(xform);

            Vector3d onSurface = new Vector3d(1.0 / 3.0, -1.0 / 6.0, 1.0 / 3.0);
            Vector3d normal;
            Vector3d proj = target.Project(onSurface, out normal);

            Assert.True(proj.Distance(onSurface) < 1e-9);
            Vector3d edge1Source = new Vector3d(1.0, -0.5, 0.0).Normalized;
            Assert.True(Math.Abs(normal.Dot(edge1Source)) < 1e-9);
            Vector3d expectedNormal = new Vector3d(-1.0, -2.0, 0.0).Normalized;
            Assert.True(normal.Distance(expectedNormal) < 1e-9);
        }

        [Fact]
        public void TransformedMeshProjectionTarget_SetTransform_NotAffectedByLaterSequenceMutation()
        {
            DMesh3 mesh = new DMesh3();
            int v0 = mesh.AppendVertex(new Vector3d(-100.0, -100.0, 0.0));
            int v1 = mesh.AppendVertex(new Vector3d(100.0, -100.0, 0.0));
            int v2 = mesh.AppendVertex(new Vector3d(0.0, 100.0, 0.0));
            mesh.AppendTriangle(v0, v1, v2);

            TransformedMeshProjectionTarget target = new TransformedMeshProjectionTarget(mesh);
            TransformSequence xform = new TransformSequence();
            xform.AppendTranslation(10.0, 0.0, 0.0);
            target.SetTransform(xform);

            xform.AppendTranslation(5.0, 0.0, 0.0);

            Vector3d proj = target.Project(new Vector3d(0.0, 0.0, 3.0));
            Vector3d expected = new Vector3d(0.0, 0.0, 0.0);

            Assert.True(proj.Distance(expected) < 1e-9);
        }

        [Fact]
        public void PlaneProjectionTarget_FloatPrecisionNormal_AtLargeDistance_StaysOnPlane()
        {
            Vector3f nf = new Vector3f(1.0f, 1.0f, 1.0f).Normalized;
            PlaneProjectionTarget target = new PlaneProjectionTarget
            {
                Origin = Vector3d.Zero,
                Normal = (Vector3d)nf
            };

            Vector3d unitN = target.Normal.Normalized;
            Vector3d proj = target.Project(1e9 * unitN);

            Assert.True(Math.Abs((proj - target.Origin).Dot(unitN)) < 1e-4);
        }

        [Fact]
        public void PlaneProjectionTarget_FarOrigin_PreservesSmallTangentialCoordinates()
        {
            PlaneProjectionTarget target = new PlaneProjectionTarget
            {
                Origin = new Vector3d(1e9, 0.0, 0.0),
                Normal = Vector3d.AxisY
            };

            Vector3d proj = target.Project(new Vector3d(1e-8, 1.0, 0.0));

            Assert.True(Math.Abs(proj.x - 1e-8) < 1e-15);
            Assert.True(Math.Abs(proj.y) < 1e-15);
            Assert.True(Math.Abs(proj.z) < 1e-15);
        }

        [Fact]
        public void CircleProjectionTarget_NaNAndInfinityInput_DoesNotReturnArbitraryFinitePoint()
        {
            CircleProjectionTarget target = new CircleProjectionTarget
            {
                Circle = new Circle3d(Vector3d.Zero, 2.0)
            };

            Vector3d projNaN = target.Project(new Vector3d(double.NaN, 0.0, 0.0));
            Assert.False(projNaN.IsFinite);

            Vector3d projNegInf = target.Project(new Vector3d(double.NegativeInfinity, 0.0, 0.0));
            Assert.True(!projNegInf.IsFinite || projNegInf.Distance(new Vector3d(-2.0, 0.0, 0.0)) < 1e-9);
        }

        [Fact]
        public void CylinderProjectionTarget_NaNHeight_DoesNotReturnFinitePoint()
        {
            CylinderProjectionTarget target = new CylinderProjectionTarget
            {
                Cylinder = new Cylinder3d(1.0, double.NaN)
            };

            Vector3d proj = target.Project(new Vector3d(3.0, 100.0, 0.0));

            Assert.False(proj.IsFinite);
        }

        [Fact]
        public void Circle3d_ZeroRadius_SampleArcLength_ReturnsCenter()
        {
            Circle3d circle = new Circle3d(new Vector3d(1.0, 2.0, 3.0), 0.0);

            Vector3d pt = circle.SampleArcLength(0.0);

            Assert.True(pt.IsFinite);
            Assert.True(pt.Distance(circle.Center) == 0.0);
        }
    }
}
