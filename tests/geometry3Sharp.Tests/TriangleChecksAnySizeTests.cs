using System;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    public class TriangleChecksAnySizeTests
    {
        static DMesh3 Pair(double s, double dz)
        {
            var mesh = new DMesh3();
            int a = mesh.AppendVertex(new Vector3d(0, 0, 0) * s), b = mesh.AppendVertex(new Vector3d(2, 0, 0) * s);
            int c = mesh.AppendVertex(new Vector3d(1, 1, 0) * s), d = mesh.AppendVertex(new Vector3d(1.7, -0.3, dz) * s);
            mesh.AppendTriangle(a, b, c);
            mesh.AppendTriangle(b, a, d);
            return mesh;
        }

        [Theory]
        [InlineData(-260)]
        [InlineData(-60)]
        [InlineData(262)]
        [InlineData(520)]
        public void CornerAngleAndFlipCheck_DoNotDependOnTheSize(int k)
        {
            foreach (double dz in new[] { 0.0, 0.4, -2.5 }) {
                DMesh3 one = Pair(1, dz), scaled = Pair(Math.Pow(2, k), dz);
                int shared = one.FindEdge(0, 1);
                Assert.Equal(MeshUtil.CheckIfEdgeFlipCreatesFlip(one, shared), MeshUtil.CheckIfEdgeFlipCreatesFlip(scaled, shared));
                for (int t = 0; t < 2; ++t)
                    for (int i = 0; i < 3; ++i)
                        Assert.Equal(one.GetTriInternalAngleR(t, i), scaled.GetTriInternalAngleR(t, i));
            }
        }
    }
}
