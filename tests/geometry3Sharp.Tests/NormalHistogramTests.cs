using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary> Normals at the poles and triangles without a normal (issue 3916, wave 3 package 3: N28, N30) </summary>
    public class NormalHistogramTests
    {
        [Theory]
        [InlineData(-1.0)]
        [InlineData(1.0)]
        public void UnitNormalARoundingBeyondAPole_IsCountedThere(double pole)
        {
            var histogram = new NormalHistogram(1024);
            histogram.Count(new Vector3d(0, 0, pole * (1 + 2.3e-16)), 1.0, true);
            Assert.True(pole * histogram.FindMaxNormal().z > 0.99, $"{histogram.FindMaxNormal()}");
        }

        [Theory]
        [InlineData(true)]
        [InlineData(false)]
        public void TrianglesOfZeroArea_DoNotCount(bool weightByArea)
        {
            var mesh = new DMesh3();
            int a = mesh.AppendVertex(new Vector3d(0, 0, 0)), b = mesh.AppendVertex(new Vector3d(1, 0, 0)), c = mesh.AppendVertex(new Vector3d(0, 0, 1));
            mesh.AppendTriangle(a, b, c);       // normal -y
            for (int i = 0; i < 3; i++) {
                int p = mesh.AppendVertex(new Vector3d(i, 2, 2)), q = mesh.AppendVertex(new Vector3d(i, 2, 2)), r = mesh.AppendVertex(new Vector3d(i, 2, 2));
                mesh.AppendTriangle(p, q, r);
            }
            var histogram = new NormalHistogram(1024, true);
            histogram.CountFaceNormals(mesh, weightByArea);
            Assert.Single(histogram.UsedBins);
            Assert.True(histogram.FindMaxNormal().y < -0.99);
        }
    }
}
