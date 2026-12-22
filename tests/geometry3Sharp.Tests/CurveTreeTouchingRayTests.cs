using System;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    // DCurve3BoxTree.FindClosestRayIntersction must find what the segment test finds: a ray that touches the curve
    // (radius 0, starting on a vertex) was lost by the rounding of the box pruning.
    public class CurveTreeTouchingRayTests
    {
        [Theory]
        [InlineData(1.0, 0.0)]
        [InlineData(1.0, 1e7)]
        [InlineData(1e-9, 0.0)]
        public void RayFromAVertexHitsWithRadiusZero(double scale, double offset)
        {
            var random = new Random(1);
            Vector3d Point() => new Vector3d(random.NextDouble() + offset, random.NextDouble() + offset, random.NextDouble() + offset) * scale;
            int touching = 0;
            for (int round = 0; round < 2000; ++round) {
                var vertices = new Vector3d[2 + random.Next(6)];
                for (int i = 0; i < vertices.Length; ++i)
                    vertices[i] = Point();
                var curve = new DCurve3(vertices, false);
                var direction = new Vector3d(random.NextDouble() - .5, random.NextDouble() - .5, random.NextDouble() - .5).Normalized;
                var ray = new Ray3d(vertices[random.Next(vertices.Length)], direction);
                double first = double.MaxValue;
                for (int i = 0; i < curve.SegmentCount; ++i) {
                    Segment3d segment = curve.GetSegment(i);
                    if (DistRay3Segment3.SquaredDistance(ref ray, ref segment, out double t, out _) <= 0)
                        first = Math.Min(first, t);
                }
                if (first == double.MaxValue)
                    continue;
                ++touching;
                Assert.True(new DCurve3BoxTree(curve).FindClosestRayIntersction(ray, 0, out _, out double hit), $"round {round}");
                Assert.Equal(first, hit);
            }
            Assert.True(touching > 100, $"only {touching} touching rays");
        }

        [Fact]
        public void TouchingRaysAreFoundUnderSimilarities()
        {
            foreach (Similarity similarity in Similarity.All()) {
                var random = new Random(2);
                for (int round = 0; round < 500; ++round) {
                    var vertices = new Vector3d[2 + random.Next(6)];
                    for (int i = 0; i < vertices.Length; ++i)
                        vertices[i] = similarity.Apply(new Vector3d(random.NextDouble(), random.NextDouble(), random.NextDouble()));
                    var curve = new DCurve3(vertices, false);
                    var direction = similarity.ApplyDirection(new Vector3d(random.NextDouble() - .5, random.NextDouble() - .5, random.NextDouble() - .5).Normalized);
                    var ray = new Ray3d(vertices[random.Next(vertices.Length)], direction);
                    double first = double.MaxValue;
                    for (int i = 0; i < curve.SegmentCount; ++i) {
                        Segment3d segment = curve.GetSegment(i);
                        if (DistRay3Segment3.SquaredDistance(ref ray, ref segment, out double t, out _) <= 0)
                            first = Math.Min(first, t);
                    }
                    bool found = new DCurve3BoxTree(curve).FindClosestRayIntersction(ray, 0, out _, out double hit);
                    Assert.True(found == (first != double.MaxValue), $"{similarity} round {round}");
                    if (found)
                        Assert.Equal(first, hit);
                }
            }
        }
    }
}
