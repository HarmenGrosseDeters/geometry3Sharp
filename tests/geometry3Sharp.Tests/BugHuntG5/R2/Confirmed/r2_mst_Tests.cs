using g3;
using gs;
using Xunit;

namespace g3.Tests.BugHuntG5.R2
{
    public class R2_MeshScaleTolerance_Tests
    {
        [Fact]
        public void Relative_ZeroSizeMeshAwayFromOrigin_ReturnsFactor()
        {
            DMesh3 mesh = new DMesh3();
            int v0 = mesh.AppendVertex(new Vector3d(1.0, 0.0, 0.0));
            int v1 = mesh.AppendVertex(new Vector3d(1.0, 0.0, 0.0));
            int v2 = mesh.AppendVertex(new Vector3d(1.0, 0.0, 0.0));
            int tid = mesh.AppendTriangle(v0, v1, v2);
            Assert.True(tid >= 0);

            double factor = 1e-6;
            double actual = MeshScaleTolerance.Relative(mesh, factor);

            Assert.Equal(factor, actual);
        }

        [Fact]
        public void Relative_TriangleWithNaNSecondOrThirdVertex_ReturnsFactor()
        {
            DMesh3 mesh = new DMesh3();
            int v0 = mesh.AppendVertex(new Vector3d(0.0, 0.0, 0.0));
            int v1 = mesh.AppendVertex(new Vector3d(10.0, 0.0, 0.0));
            int v2 = mesh.AppendVertex(new Vector3d(double.NaN, 0.0, 0.0));
            int tid = mesh.AppendTriangle(v0, v1, v2);
            Assert.True(tid >= 0);

            double factor = 1e-6;
            double actual = MeshScaleTolerance.Relative(mesh, factor);

            Assert.Equal(factor, actual);
        }
    }
}
