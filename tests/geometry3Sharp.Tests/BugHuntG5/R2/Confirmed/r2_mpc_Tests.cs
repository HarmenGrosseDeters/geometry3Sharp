using System;
using g3;
using gs;
using Xunit;

namespace g3.Tests.BugHuntG5.R2
{
    public class R2_MeshPrincipalCurvature_Tests
    {
        [Fact]
        public void BackToBackObliqueTriangles_CancellingNormals_AreInvalidWithZeroCurvature()
        {
            DMesh3 mesh = new DMesh3();
            int v0 = mesh.AppendVertex(new Vector3d(0.0, 0.0, 0.0));
            int v1 = mesh.AppendVertex(new Vector3d(1.0, 0.3, 0.7));
            int v2 = mesh.AppendVertex(new Vector3d(0.2, 1.1, -0.4));
            int v3 = mesh.AppendVertex(new Vector3d(0.2, 1.1, -0.4));
            Assert.True(mesh.AppendTriangle(v0, v1, v2) >= 0);
            Assert.True(mesh.AppendTriangle(v1, v0, v3) >= 0);

            MeshPrincipalCurvature pc = MeshPrincipalCurvature.Compute(mesh);

            foreach (int v in mesh.VertexIndices()) {
                Assert.False(pc.Valid[v]);
                Assert.Equal(0.0, pc.K1[v]);
                Assert.Equal(0.0, pc.K2[v]);
                Assert.Equal(Vector3d.Zero, pc.Dir1[v]);
                Assert.Equal(Vector3d.Zero, pc.Dir2[v]);
            }
        }

        [Fact]
        public void LongSmoothCylinder_ThinOrdinaryTriangles_ComputesValidUnitCurvature()
        {
            const double radius = 1.0;
            const double height = 40000.0;
            const int nTheta = 64;

            DMesh3 mesh = new DMesh3();
            for (int iz = 0; iz < 2; ++iz) {
                double z = iz * height;
                for (int it = 0; it < nTheta; ++it) {
                    double theta = 2.0 * Math.PI * it / nTheta;
                    mesh.AppendVertex(new Vector3d(radius * Math.Cos(theta), radius * Math.Sin(theta), z));
                }
            }
            for (int it = 0; it < nTheta; ++it) {
                int it2 = (it + 1) % nTheta;
                int v00 = it;
                int v10 = it2;
                int v01 = nTheta + it;
                int v11 = nTheta + it2;
                Assert.True(mesh.AppendTriangle(v00, v10, v11) >= 0);
                Assert.True(mesh.AppendTriangle(v00, v11, v01) >= 0);
            }

            MeshPrincipalCurvature pc = MeshPrincipalCurvature.Compute(mesh);

            foreach (int v in mesh.VertexIndices()) {
                Assert.True(pc.Valid[v]);
                Assert.InRange(pc.K1[v], 0.99, 1.01);
                Assert.InRange(pc.K2[v], -0.01, 0.01);
            }
        }
    }
}
