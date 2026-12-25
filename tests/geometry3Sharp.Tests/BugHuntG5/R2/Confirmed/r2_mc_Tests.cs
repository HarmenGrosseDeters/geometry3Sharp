using g3;
using gs;
using Xunit;

namespace g3.Tests.BugHuntG5.R2
{
    public class R2_MeshCurvature_Tests
    {
        [Fact]
        public void DoubleSidedTriangle_CyclicOppositeWinding_VanishingNormalIsNotValidAndZeroMean()
        {
            var mesh = new DMesh3();
            int v0 = mesh.AppendVertex(new Vector3d(0.1, 0.2, 0.3));
            int v1 = mesh.AppendVertex(new Vector3d(1.3, 0.7, 0.4));
            int v2 = mesh.AppendVertex(new Vector3d(0.4, 1.9, 1.1));
            mesh.AppendTriangle(v0, v1, v2);
            mesh.AppendTriangle(v1, v0, v2);

            MeshCurvature c = MeshCurvature.Compute(mesh);

            Assert.Equal(0, c.ValidVertices);
            int[] verts = new int[] { v0, v1, v2 };
            for (int i = 0; i < verts.Length; ++i)
            {
                int v = verts[i];
                Assert.False(c.Valid[v]);
                Assert.Equal(0.0, c.Mean[v], 12);
            }
        }
    }
}
