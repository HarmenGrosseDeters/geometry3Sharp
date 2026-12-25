using System;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    public class PointAABBTree3Tests
    {
        // 2000 points evenly on the unit sphere, each with its share of the area
        static PointAABBTree3 Sphere(Similarity s, PointAABBTree3.BuildStrategy strategy)
        {
            var points = new DMesh3(true, false, false, false);
            const int n = 2000;
            for (int i = 0; i < n; ++i) {
                double z = 1 - (2 * i + 1.0) / n, r = Math.Sqrt(1 - z * z), a = i * Math.PI * (3 - Math.Sqrt(5));
                var p = new Vector3d(r * Math.Cos(a), r * Math.Sin(a), z);
                var info = new NewVertexInfo(s.Apply(p)) { bHaveN = true, n = (Vector3f)s.ApplyDirection(p) };
                points.AppendVertex(info);
            }
            var tree = new PointAABBTree3(points, false);
            tree.FWNAreaEstimateF = vid => 4 * Math.PI * s.Scale * s.Scale / n;
            tree.Build(strategy);
            return tree;
        }

        // N32: the cache of the first tree was read with the boxes of the second
        [Theory]
        [InlineData(PointAABBTree3.BuildStrategy.TopDownMidpoint, PointAABBTree3.BuildStrategy.TopDownMedian)]
        [InlineData(PointAABBTree3.BuildStrategy.TopDownMedian, PointAABBTree3.BuildStrategy.TopDownMidpoint)]
        public void WindingNumber_AfterBuildWithAnotherStrategy_IsThatOfAFreshTree(
            PointAABBTree3.BuildStrategy first, PointAABBTree3.BuildStrategy second)
        {
            foreach (Similarity s in Similarity.All()) {
                PointAABBTree3 reused = Sphere(s, first), fresh = Sphere(s, second);
                reused.FastWindingNumber(s.Apply(Vector3d.Zero));
                reused.Build(second);
                foreach (var p in new[] { new Vector3d(0.3, 0.2, -0.1), new Vector3d(-0.6, 0.1, 0.5), new Vector3d(2, 1, 0) }) {
                    double expected = fresh.FastWindingNumber(s.Apply(p));
                    Assert.Equal(p.Length < 1 ? 1.0 : 0.0, expected, 0.1);
                    Assert.Equal(expected, reused.FastWindingNumber(s.Apply(p)));
                }
            }
        }
    }
}
