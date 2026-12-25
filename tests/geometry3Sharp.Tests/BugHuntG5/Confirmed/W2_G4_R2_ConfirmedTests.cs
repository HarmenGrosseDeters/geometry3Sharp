using System;
using Xunit;
using g3;

namespace g3.Tests.BugHuntG5.Confirmed
{
    public class W2_G4_R2_ConfirmedTests
    {
        static DMesh3 MakeSlantedTriangle()
        {
            DMesh3 mesh = new DMesh3();
            int v0 = mesh.AppendVertex(new Vector3d(-10.0, -10.0, -10.0));
            int v1 = mesh.AppendVertex(new Vector3d(10.0, -10.0, 10.0));
            int v2 = mesh.AppendVertex(new Vector3d(0.0, 10.0, 0.0));
            mesh.AppendTriangle(v0, v1, v2);
            return mesh;
        }

        static DMesh3 MakeTwoOrthogonalFaces()
        {
            DMesh3 mesh = new DMesh3();
            int a0 = mesh.AppendVertex(new Vector3d(1.0, 0.0, 0.0));
            int a1 = mesh.AppendVertex(new Vector3d(1.0, 1.0, 0.0));
            int a2 = mesh.AppendVertex(new Vector3d(1.0, 1.0, 1.0));
            int a3 = mesh.AppendVertex(new Vector3d(1.0, 0.0, 1.0));
            mesh.AppendTriangle(a0, a1, a2);
            mesh.AppendTriangle(a0, a2, a3);

            int b0 = mesh.AppendVertex(new Vector3d(0.0, 0.0, 1.0));
            int b1 = mesh.AppendVertex(new Vector3d(1.0, 0.0, 1.0));
            int b2 = mesh.AppendVertex(new Vector3d(1.0, 1.0, 1.0));
            int b3 = mesh.AppendVertex(new Vector3d(0.0, 1.0, 1.0));
            mesh.AppendTriangle(b0, b1, b2);
            mesh.AppendTriangle(b0, b2, b3);
            return mesh;
        }

        static DMesh3 MakeXYPlaneTriangle()
        {
            DMesh3 mesh = new DMesh3();
            int v0 = mesh.AppendVertex(new Vector3d(-10.0, -10.0, 0.0));
            int v1 = mesh.AppendVertex(new Vector3d(10.0, -10.0, 0.0));
            int v2 = mesh.AppendVertex(new Vector3d(0.0, 10.0, 0.0));
            mesh.AppendTriangle(v0, v1, v2);
            return mesh;
        }

        [Fact]
        public void TransformedMesh_NonUniformScale_ProjectsToTrueNearestPointOnSlantedTriangle()
        {
            DMesh3 mesh = MakeSlantedTriangle();
            TransformedMeshProjectionTarget target = new TransformedMeshProjectionTarget(mesh);
            TransformSequence sourceToTarget = new TransformSequence();
            sourceToTarget.AppendScale(new Vector3d(0.1, 1.0, 1.0));
            target.SetTransform(sourceToTarget);

            Vector3d query = new Vector3d(0.0, 0.0, 1.0);
            Vector3d expected = new Vector3d(10.0 / 101.0, 0.0, 1.0 / 101.0);

            Vector3d proj = target.Project(query);
            Vector3d projWithNormal = target.Project(query, out _);

            Assert.True(proj.Distance(expected) < 1e-9);
            Assert.True(projWithNormal.Distance(expected) < 1e-9);
        }

        [Fact]
        public void TransformedMesh_NonUniformScale_SelectsNearestFaceOnScaledBox()
        {
            DMesh3 mesh = MakeTwoOrthogonalFaces();
            TransformedMeshProjectionTarget target = new TransformedMeshProjectionTarget(mesh);
            TransformSequence sourceToTarget = new TransformSequence();
            sourceToTarget.AppendScale(new Vector3d(0.1, 1.0, 1.0));
            target.SetTransform(sourceToTarget);

            Vector3d query = new Vector3d(9.5, 0.5, 0.6);
            Vector3d expected = new Vector3d(9.5, 0.5, 1.0);

            Vector3d proj = target.Project(query);

            Assert.True(proj.Distance(expected) < 1e-9);
        }

        [Fact]
        public void TransformedMesh_NonUniformScale_NormalIsOrthogonalToTransformedTriangle()
        {
            DMesh3 mesh = MakeSlantedTriangle();
            TransformedMeshProjectionTarget target = new TransformedMeshProjectionTarget(mesh);
            TransformSequence sourceToTarget = new TransformSequence();
            sourceToTarget.AppendScale(new Vector3d(0.1, 1.0, 1.0));
            target.SetTransform(sourceToTarget);

            Vector3d onSurface = Vector3d.Zero;
            Vector3d proj = target.Project(onSurface, out Vector3d normal);

            Vector3d expectedNormal = new Vector3d(-1.0, 0.0, 10.0).Normalized;
            Vector3d edge1 = new Vector3d(200.0, 0.0, 20.0).Normalized;
            Vector3d edge2 = new Vector3d(100.0, 20.0, 10.0).Normalized;

            Assert.True(proj.Distance(onSurface) < 1e-9);
            Assert.True(Math.Abs(normal.Length - 1.0) < 1e-9);
            Assert.True(Math.Abs(normal.Dot(edge1)) < 1e-9);
            Assert.True(Math.Abs(normal.Dot(edge2)) < 1e-9);
            Assert.True(normal.Distance(expectedNormal) < 1e-9);
        }

        [Fact]
        public void TransformedMesh_MutatingSourceTransformAfterSetTransform_PreservesProjection()
        {
            DMesh3 mesh = MakeXYPlaneTriangle();
            TransformedMeshProjectionTarget target = new TransformedMeshProjectionTarget(mesh);
            TransformSequence sourceToTarget = new TransformSequence();
            sourceToTarget.AppendTranslation(new Vector3d(1.0, 0.0, 0.0));
            target.SetTransform(sourceToTarget);

            sourceToTarget.AppendTranslation(new Vector3d(4.0, 0.0, 0.0));

            Vector3d query = new Vector3d(0.0, 0.0, 2.0);
            Vector3d proj1 = target.Project(query);
            Vector3d proj2 = target.Project(proj1);
            Vector3d projWithNormal = target.Project(query, out Vector3d normal);

            Assert.True(proj1.Distance(Vector3d.Zero) < 1e-9);
            Assert.True(proj2.Distance(proj1) < 1e-9);
            Assert.True(projWithNormal.Distance(Vector3d.Zero) < 1e-9);
            Assert.True(normal.Distance(Vector3d.AxisZ) < 1e-9);
        }

        [Fact]
        public void TransformedMesh_EmptyMeshWithRotation_ReturnsInputPointUnchanged()
        {
            DMesh3 empty = new DMesh3();
            TransformedMeshProjectionTarget target = new TransformedMeshProjectionTarget(empty);
            TransformSequence sourceToTarget = new TransformSequence();
            sourceToTarget.AppendToFrame(new Frame3f(
                new Vector3f(10.0f, -20.0f, 30.0f),
                Quaternionf.AxisAngleD(new Vector3f(1.0f, 2.0f, 3.0f).Normalized, 37.0f)));
            target.SetTransform(sourceToTarget);

            Vector3d query = new Vector3d(1e8, 2e8, 3e8);
            Vector3d proj = target.Project(query);
            Vector3d proj2 = target.Project(query, out Vector3d normal);

            Assert.True(proj.Distance(query) < 1e-9);
            Assert.True(proj2.Distance(query) < 1e-9);
            Assert.Equal(Vector3d.Zero, normal);
        }

        [Fact]
        public void TransformedMesh_InfiniteQueryWithRotation_ReturnsInputPointUnchanged()
        {
            DMesh3 mesh = MakeXYPlaneTriangle();
            TransformedMeshProjectionTarget target = new TransformedMeshProjectionTarget(mesh);
            TransformSequence sourceToTarget = new TransformSequence();
            sourceToTarget.AppendRotation(Quaternionf.AxisAngleD(Vector3f.AxisZ, 45.0f));
            target.SetTransform(sourceToTarget);

            Vector3d query = new Vector3d(double.PositiveInfinity, 0.0, 0.0);
            Vector3d proj = target.Project(query);
            Vector3d proj2 = target.Project(query, out Vector3d normal);

            Assert.Equal(query, proj);
            Assert.Equal(query, proj2);
            Assert.Equal(Vector3d.Zero, normal);
        }

        [Fact]
        public void PlaneProjectionTarget_NonUnitAndFloatPrecisionNormal_ProjectsOntoPlane()
        {
            PlaneProjectionTarget scaled = new PlaneProjectionTarget
            {
                Origin = new Vector3d(1.0, 2.0, 3.0),
                Normal = new Vector3d(0.0, 2.0, 0.0)
            };
            Vector3d p1 = scaled.Project(new Vector3d(4.0, 5.0, 6.0));
            Assert.True(p1.Distance(new Vector3d(4.0, 2.0, 6.0)) < 1e-9);

            PlaneProjectionTarget diag = new PlaneProjectionTarget
            {
                Origin = Vector3d.Zero,
                Normal = new Vector3d(1.0, 1.0, 0.0)
            };
            Vector3d p2 = diag.Project(new Vector3d(2.0, 0.0, 0.0));
            Assert.True(p2.Distance(new Vector3d(1.0, -1.0, 0.0)) < 1e-9);

            float[] angles = new float[] { 17.0f, 29.0f, 37.0f, 53.0f, 71.0f };
            for (int i = 0; i < angles.Length; ++i)
            {
                Frame3f frame = new Frame3f(
                    Vector3f.Zero,
                    Quaternionf.AxisAngleD(new Vector3f(1.0f, 2.0f, 3.0f).Normalized, angles[i]));
                Vector3d n = frame.GetAxis(1);
                Vector3d nUnit = n.Normalized;
                PlaneProjectionTarget framePlane = new PlaneProjectionTarget
                {
                    Origin = Vector3d.Zero,
                    Normal = n
                };
                Vector3d q = 1e8 * nUnit;
                Vector3d proj = framePlane.Project(q);
                Assert.True(Math.Abs(proj.Dot(nUnit)) < 1e-3);
            }
        }

        [Fact]
        public void Cylinder3d_Frame3fConstructor_DoublePrecisionAxisAtLargeHeight()
        {
            float[] angles = new float[] { 17.0f, 29.0f, 37.0f, 53.0f, 71.0f };
            for (int i = 0; i < angles.Length; ++i)
            {
                Frame3f frame = new Frame3f(
                    Vector3f.Zero,
                    Quaternionf.AxisAngleD(new Vector3f(1.0f, 2.0f, 3.0f).Normalized, angles[i]));
                Cylinder3d cyl = new Cylinder3d(frame, 1e3, 1e9, 1);

                Assert.True(Math.Abs(cyl.Axis.Direction.Length - 1.0) < 1e-12);

                Vector3d dUnit = cyl.Axis.Direction.Normalized;
                Vector3d radial = dUnit.Cross(Vector3d.AxisX).Normalized;
                Vector3d onWall = cyl.Axis.Origin + 1e8 * dUnit + 1e3 * radial;

                CylinderProjectionTarget target = new CylinderProjectionTarget { Cylinder = cyl };
                Vector3d proj = target.Project(onWall);

                Assert.True(proj.Distance(onWall) < 1e-3);
            }
        }

        [Fact]
        public void CylinderProjectionTarget_NaNHeight_DoesNotReturnFinitePoint()
        {
            Cylinder3d cyl = new Cylinder3d(Vector3d.Zero, Vector3d.AxisY, 1.0, double.NaN);
            CylinderProjectionTarget target = new CylinderProjectionTarget { Cylinder = cyl };

            Vector3d proj = target.Project(new Vector3d(3.0, 100.0, 0.0));

            Assert.False(proj.IsFinite);
        }

        [Fact]
        public void CircleProjectionTarget_NonFiniteQueryPoints_DoNotReturnFiniteCirclePoint()
        {
            Circle3d circle = new Circle3d(Vector3d.Zero, 2.0);
            CircleProjectionTarget target = new CircleProjectionTarget { Circle = circle };

            Vector3d[] queries = new Vector3d[]
            {
                new Vector3d(double.NaN, 0.0, 0.0),
                new Vector3d(double.PositiveInfinity, 0.0, 0.0),
                new Vector3d(0.0, double.NegativeInfinity, 0.0)
            };

            for (int i = 0; i < queries.Length; ++i)
            {
                Vector3d proj = target.Project(queries[i]);
                Assert.False(proj.IsFinite);
            }
        }

        [Fact]
        public void Circle3d_Frame3fConstructor_DoublePrecisionOrthonormalFrameAndSampling()
        {
            float[] angles = new float[] { 17.0f, 29.0f, 37.0f, 53.0f, 71.0f };
            for (int i = 0; i < angles.Length; ++i)
            {
                Frame3f frame = new Frame3f(
                    Vector3f.Zero,
                    Quaternionf.AxisAngleD(new Vector3f(1.0f, 2.0f, 3.0f).Normalized, angles[i]));
                Circle3d circle = new Circle3d(frame, 1e9, 1);

                Assert.True(Math.Abs(circle.Normal.Length - 1.0) < 1e-12);
                Assert.True(Math.Abs(circle.PlaneX.Length - 1.0) < 1e-12);
                Assert.True(Math.Abs(circle.PlaneY.Length - 1.0) < 1e-12);
                Assert.True(Math.Abs(circle.PlaneX.Dot(circle.Normal)) < 1e-12);
                Assert.True(Math.Abs(circle.PlaneY.Dot(circle.Normal)) < 1e-12);
                Assert.True(Math.Abs(circle.PlaneX.Dot(circle.PlaneY)) < 1e-12);

                Vector3d nUnit = circle.Normal.Normalized;
                Vector3d sampled = circle.SampleT(0.125);
                Assert.True(Math.Abs(sampled.Distance(circle.Center) - 1e9) < 1e-3);
                Assert.True(Math.Abs((sampled - circle.Center).Dot(nUnit)) < 1e-3);

                CircleProjectionTarget target = new CircleProjectionTarget { Circle = circle };
                Vector3d onAxisProj = target.Project(circle.Center);
                Assert.True(Math.Abs(onAxisProj.Distance(circle.Center) - 1e9) < 1e-3);
                Assert.True(Math.Abs((onAxisProj - circle.Center).Dot(nUnit)) < 1e-3);
            }
        }

        [Fact]
        public void Circle3d_ZeroRadius_SampleArcLengthReturnsCenter()
        {
            Vector3d center = new Vector3d(1.0, 2.0, 3.0);
            Circle3d circle = new Circle3d(center, 0.0);

            Vector3d p0 = circle.SampleArcLength(0.0);
            Vector3d p1 = circle.SampleArcLength(1.0);

            Assert.True(p0.IsFinite);
            Assert.True(p0.Distance(center) < 1e-12);
            Assert.True(p1.IsFinite);
            Assert.True(p1.Distance(center) < 1e-12);
        }
    }
}
