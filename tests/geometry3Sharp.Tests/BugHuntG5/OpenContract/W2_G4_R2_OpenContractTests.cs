using System;
using Xunit;
using g3;

namespace g3.Tests.BugHuntG5.OpenContract
{
    public class W2_G4_R2_OpenContractTests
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
        public void Circle3d_ReversedOrientation_SampleDegAndSampleRadMatchSampleT()
        {
            Circle3d circle = new Circle3d(Vector3d.Zero, 2.0);
            circle.Reverse();

            Vector3d expected = new Vector3d(0.0, 0.0, 2.0);
            Vector3d fromT = circle.SampleT(0.25);
            Vector3d fromDeg = circle.SampleDeg(90.0);
            Vector3d fromRad = circle.SampleRad(Math.PI * 0.5);

            Assert.True(fromT.Distance(expected) < 1e-12);
            Assert.True(fromDeg.Distance(expected) < 1e-12);
            Assert.True(fromRad.Distance(expected) < 1e-12);
        }
    }
}
