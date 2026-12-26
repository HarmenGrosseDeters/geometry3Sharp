using System;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>GridRowCrossings (internal): the crossings that the signs of the mesh distance grids come from (#3898, M4-09).</summary>
    public class GridRowCrossingsTests
    {
        // The rows go through edges and vertices, and through faces seen edge-on: random closed surfaces with vertices on the lattice of the
        // grid. In exact arithmetic the directions along a row add up to 0, whatever the surface looks like (it may cut itself).
        [Theory]
        [InlineData(false)]
        [InlineData(true)]
        public void DirectionsAlongARowOfAClosedMesh_AddUpToZero(bool turned)
        {
            var rand = new Random(3898);
            for (int round = 0; round < 60; ++round) {
                const int n = 9;
                DMesh3 mesh = new Sphere3Generator_NormalizedCube() { EdgeVertices = 3, NoSharedVertices = false }.Generate().MakeDMesh();
                Assert.True(mesh.IsClosed());
                double angle = turned ? rand.NextDouble() : 0, c = Math.Cos(angle), s = Math.Sin(angle);
                foreach (int vid in mesh.VertexIndices()) {
                    // turned: the corners lie on few planes that contain the x direction, seen edge-on up to rounding
                    double u = rand.Next(1, n - 1), v = turned ? rand.Next(0, 2) : rand.Next(1, n - 1);
                    mesh.SetVertex(vid, new Vector3d(rand.Next(1, n - 1), turned ? 1 + u * c - v * s + 1 : u, turned ? 1 + u * s + v * c : v));
                }
                var counts = new DenseGrid3i(2 * n, 2 * n, 2 * n, 0);
                GridRowCrossings.Count(mesh, Vector3d.Zero, 1, 2 * n, 2 * n, 2 * n, true, false, () => false, counts);
                for (int k = 0; k < 2 * n; ++k)
                    for (int j = 0; j < 2 * n; ++j) {
                        int sum = 0;
                        for (int i = 0; i < 2 * n; ++i)
                            sum += counts[i, j, k];
                        Assert.True(sum == 0, $"round {round}, row ({j}, {k}): {sum}");
                    }
            }
        }

        // three points almost on a line through the origin: the products round to the same number, the exact area is not 0
        [Fact]
        public void Orientation_IsExactAndAntisymmetric()
        {
            double x1 = 1 + Math.Pow(2, -30), y1 = 1 + Math.Pow(2, -29), x2 = 1, y2 = 1 + Math.Pow(2, -30);
            // y1 x2 - x1 y2 = -2^-60
            Assert.Equal(-1, GridRowCrossings.Orientation(x1, y1, x2, y2, out double area));
            Assert.Equal(0, area);
            Assert.Equal(1, GridRowCrossings.Orientation(x2, y2, x1, y1, out _));
            // (the same turned by 180 degrees, where the rule for an area of 0 says the opposite)
            Assert.Equal(-1, GridRowCrossings.Orientation(-x1, -y1, -x2, -y2, out _));
            Assert.Equal(1, GridRowCrossings.Orientation(-x2, -y2, -x1, -y1, out _));
            Assert.Equal(1, GridRowCrossings.Orientation(1, 1, 2, 2, out _));
            Assert.Equal(-1, GridRowCrossings.Orientation(2, 2, 1, 1, out _));
            Assert.Equal(0, GridRowCrossings.Orientation(2, 2, 2, 2, out _));
            // no number: no orientation, no exception
            Assert.Equal(0, GridRowCrossings.PointInTriangle(0, 0, double.NaN, 0, 1, 0, 0, 1, out _, out _, out _));
        }

        // seen edge-on, all three areas can round to 0 although the exact signs agree: coordinates of a point of the triangle, no exception
        [Fact]
        public void PointInTriangle_GivesAConvexCombination()
        {
            var rand = new Random(1);
            int found = 0;
            for (int i = 0; i < 200000; ++i) {
                double t1 = rand.NextDouble() - 0.5, t2 = rand.NextDouble() - 0.5, t3 = rand.NextDouble() - 0.5, m = rand.NextDouble();
                if (GridRowCrossings.PointInTriangle(0, 0, t1, m * t1, t2, m * t2, t3, m * t3, out double a, out double b, out double c) == 0)
                    continue;
                ++found;
                Assert.True(a >= 0 && b >= 0 && c >= 0 && Math.Abs(a + b + c - 1) < 1e-12, $"{a} {b} {c}");
            }
            Assert.True(found > 100, found.ToString());
        }
    }
}
