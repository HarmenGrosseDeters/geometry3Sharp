using System.Linq;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    public class MeshChartSegmentationResumeTests
    {
        // a segmentation resumed from the state saved at a chart count is the segmentation with that limit
        [Theory]
        [InlineData(2, 50, 4, 30, 2.0)]
        [InlineData(17, 50, 4, 30, 2.0)]
        [InlineData(40, 10, 1, 30, 2.0)]
        [InlineData(100, 10, 4, 30, 2.0)]
        // the converging at 45 charts asks for more again: the state is the one of the first arrival
        [InlineData(45, 13, 1, 16, 0.3)]
        public void ResumedFromHalf_IsTheSegmentationWithThatLimit(int half, double angle, int lloyd, int size, double height)
        {
            var mesh = new DMesh3();
            var random = new System.Random(3);
            for (int j = 0; j <= size; ++j)
                for (int i = 0; i <= size; ++i)
                    mesh.AppendVertex(new Vector3d(i, j, height * random.NextDouble()));
            for (int j = 0; j < size; ++j)
                for (int i = 0; i < size; ++i) {
                    int a = j * (size + 1) + i;
                    mesh.AppendTriangle(a, a + 1, a + size + 2);
                    mesh.AppendTriangle(a, a + size + 2, a + size + 1);
                }
            int[] tris = mesh.TriangleIndices().ToArray();

            MeshChartSegmentation.Segment(mesh, tris, angle, 2 * half, 0.1, lloyd, 1, out _, out _, null, half,
                out MeshChartSegmentation.State saved);
            Assert.NotNull(saved);
            int n = MeshChartSegmentation.Segment(mesh, tris, angle, half, 0.1, lloyd, 1, out int[] fresh, out double freshAngle);
            int m = MeshChartSegmentation.Segment(mesh, tris, angle, half, 0.1, lloyd, 1, out int[] resumed, out double resumedAngle,
                saved, 0, out _);
            Assert.Equal(n, m);
            Assert.Equal(fresh, resumed);
            Assert.Equal(freshAngle, resumedAngle);
        }
    }
}
