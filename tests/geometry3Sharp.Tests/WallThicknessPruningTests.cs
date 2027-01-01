using System;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    // InscribedSphere skips the tree boxes that the ball sees within SeparationAngle: the values must be those of the search of every box
    public class WallThicknessPruningTests
    {
        static DMesh3 Box(Vector3d min, Vector3d max, int grid)
        {
            var gen = new GridBox3Generator { Box = new Box3d(0.5 * (min + max), 0.5 * (max - min)), EdgeVertices = grid, NoSharedVertices = false };
            return gen.Generate().MakeDMesh();
        }

        // bumps of many small triangles and a wall of large ones: boxes of every size, partly and wholly inside the cone
        static DMesh3 Shape()
        {
            var sphere = new Sphere3Generator_NormalizedCube { EdgeVertices = 17, Radius = 2 }.Generate().MakeDMesh();
            foreach (int vid in sphere.VertexIndices().ToArray()) {
                Vector3d v = sphere.GetVertex(vid);
                sphere.SetVertex(vid, v * (1 + 0.15 * Math.Sin(5 * v.x) * Math.Sin(4 * v.y) * Math.Sin(3 * v.z)));
            }
            MeshEditor.Append(sphere, Box(new Vector3d(4, -3, -3), new Vector3d(4.5, 3, 3), 2));
            MeshEditor.Append(sphere, Box(new Vector3d(-9, -1, -1), new Vector3d(-4, 1, -0.4), 9));
            return sphere;
        }

        static double[] Values(DMesh3 mesh, double angle, bool prune)
        {
            var w = new MeshWallThickness(mesh) { Method = MeshWallThickness.Methods.InscribedSphere, SeparationAngle = angle, PruneCone = prune };
            w.Compute();
            return w.TriangleThickness.Concat(w.VertexThickness).ToArray();
        }

        [Theory]
        [InlineData(0)]
        [InlineData(10)]
        [InlineData(30)]
        [InlineData(60)]
        [InlineData(90)]
        [InlineData(100)]
        [InlineData(135)]
        [InlineData(170)]
        [InlineData(180)]
        public void SkippingBoxes_DoesNotChangeAnyValue(double angle)
        {
            foreach (Similarity s in Similarity.All()) {
                DMesh3 mesh = Shape();
                mesh = Invariance.Transformed(mesh, s);
                Assert.Equal(Values(mesh, angle, false).Select(BitConverter.DoubleToInt64Bits), Values(mesh, angle, true).Select(BitConverter.DoubleToInt64Bits));
            }
        }

        // the test of the box itself: whatever it skips is inside the cone, at random boxes and angles
        [Fact]
        public void ASkippedBox_LiesInTheCone()
        {
            var random = new Random(4647);
            double R() => 2 * random.NextDouble() - 1;
            int skipped = 0;
            for (int i = 0; i < 200000; ++i) {
                double angle = Math.PI * random.NextDouble(), cos = Math.Cos(angle), sin = Math.Sin(angle);
                Vector3d n = new Vector3d(R(), R(), R()).Normalized;
                Vector3f min = new Vector3f((float)R(), (float)R(), (float)R());
                Vector3f max = min + new Vector3f((float)random.NextDouble(), (float)random.NextDouble(), (float)random.NextDouble()) * (float)random.NextDouble();
                var box = new AxisAlignedBox3f(min, max);
                if (!MeshWallThickness.box_inside_cone(box, Vector3d.Zero, n, cos, sin, 0))
                    continue;
                ++skipped;
                for (int k = 0; k < 8; ++k) {
                    var corner = new Vector3d((k & 1) == 0 ? min.x : max.x, (k & 2) == 0 ? min.y : max.y, (k & 4) == 0 ? min.z : max.z);
                    Assert.True(n.Dot(corner) > cos * corner.Length, $"case {i}: corner {k} outside the cone of {angle}");
                }
            }
            Assert.InRange(skipped, 10000, 200000);
        }
    }
}
