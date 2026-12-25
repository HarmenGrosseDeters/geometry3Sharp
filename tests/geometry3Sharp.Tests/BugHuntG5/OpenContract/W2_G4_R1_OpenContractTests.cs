using System;
using Xunit;
using g3;

namespace g3.Tests.BugHuntG5.OpenContract
{
    public class W2_G4_R1_OpenContractTests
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
        public void PlaneProjectionTarget_NonUnitNormal_ProjectsOntoPlane()
        {
            PlaneProjectionTarget target = new PlaneProjectionTarget
            {
                Origin = Vector3d.Zero,
                Normal = new Vector3d(0.0, 2.0, 0.0)
            };

            Vector3d proj = target.Project(new Vector3d(1.0, 1.0, 0.0));
            Vector3d expected = new Vector3d(1.0, 0.0, 0.0);

            Assert.True(proj.Distance(expected) < 1e-9);
        }

        [Fact]
        public void Circle3d_Reversed_SampleDegAndSampleRad_MatchReversedOrientation()
        {
            Circle3d circle = new Circle3d(Vector3d.Zero, 2.0);
            circle.Reverse();
            Vector3d expected = new Vector3d(0.0, 0.0, 2.0);

            Assert.True(circle.SampleT(0.25).Distance(expected) < 1e-12);
            Assert.True(circle.SampleDeg(90.0).Distance(expected) < 1e-12);
            Assert.True(circle.SampleRad(Math.PI * 0.5).Distance(expected) < 1e-12);
        }
    }
}
