using System;
using System.Linq;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    public class ContOrientedBox3Tests
    {
        static Vector3d[] Cloud(int seed, Similarity s = null)
        {
            var random = new Random(seed);
            var points = new Vector3d[20];
            for (int i = 0; i < points.Length; ++i) {
                var p = new Vector3d(4 * random.NextDouble(), 2 * random.NextDouble(), random.NextDouble());
                points[i] = s == null ? p : s.Apply(p);
            }
            return points;
        }

        static double Handedness(Box3d box) => box.AxisX.Cross(box.AxisY).Dot(box.AxisZ);

        static double MeshVolume(Box3d box)
        {
            DMesh3 mesh = new TrivialBox3Generator { Box = box }.Generate().MakeDMesh();
            return MeshMeasurements.VolumeArea(mesh, mesh.TriangleIndices(), mesh.GetVertex).x;
        }

        // C36: about 300 of these 1000 boxes were left-handed, their mesh inside out
        [Fact]
        public void RandomClouds_BoxIsRightHandedAndItsMeshOutwards()
        {
            for (int seed = 0; seed < 1000; ++seed) {
                Vector3d[] points = Cloud(seed);
                var cont = new ContOrientedBox3(points);
                var weighted = new ContOrientedBox3(points, points.Select((p, i) => 1.0 + i % 3));
                foreach (ContOrientedBox3 fit in new[] { cont, weighted }) {
                    Assert.True(fit.ResultValid);
                    Assert.Equal(1.0, Handedness(fit.Box), 1e-12);
                    Vector3d e = fit.Box.Extent;
                    Assert.Equal(8 * e.x * e.y * e.z, MeshVolume(fit.Box), 1e-9);
                    Box3d grown = fit.Box;
                    grown.Expand(1e-12);
                    Assert.All(points, p => Assert.True(grown.Contains(p)));
                }
                Assert.Equal(1.0, Handedness(new GaussPointsFit3(points).Box), 1e-12);
            }
        }

        [Fact]
        public void Box_IsRightHandedAndScalesUnderSimilarity()
        {
            for (int seed = 0; seed < 20; ++seed) {
                Box3d reference = new ContOrientedBox3(Cloud(seed)).Box;
                foreach (Similarity s in Similarity.All()) {
                    Box3d box = new ContOrientedBox3(Cloud(seed, s)).Box;
                    Assert.Equal(1.0, Handedness(box), 1e-9);
                    Vector3d extent = box.Extent / s.Scale;
                    if (s.IsExact) {
                        Assert.Equal(reference.Extent, extent);
                        Assert.Equal(reference.AxisX, box.AxisX);
                        Assert.Equal(reference.AxisY, box.AxisY);
                        Assert.Equal(reference.AxisZ, box.AxisZ);
                    } else
                        Assert.True(extent.EpsilonEqual(reference.Extent, 1e-9 + 100 * s.Resolution(5)), s + " " + extent);
                }
            }
        }
    }
}
