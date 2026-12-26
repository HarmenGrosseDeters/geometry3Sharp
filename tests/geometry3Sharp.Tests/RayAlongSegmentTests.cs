using System;
using System.Collections.Generic;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    // A ray parallel to a segment has the same distance to many of its points. The query took the far end, so a ray along a
    // curve found the curve too late, or another part of it first (#3898, follow-up of #3916)
    public class RayAlongSegmentTests
    {
        [Fact]
        public void CurveTree_FindsTheNearEnd()
        {
            var ray = new Ray3d(Vector3d.Zero, Vector3d.AxisX);
            var tree = new DCurve3BoxTree(new DCurve3(new[] { new Vector3d(5, 0, 0), new Vector3d(10, 0, 0) }, false));
            Assert.True(tree.FindClosestRayIntersction(ray, 0.1, out int segment, out double t));
            Assert.Equal(5, t, 12);

            // along the ray from 5 to 10, and back across it at 7
            var points = new[] { new Vector3d(5, 0, 0), new Vector3d(10, 0, 0), new Vector3d(10, 5, 0), new Vector3d(7, 5, 0), new Vector3d(7, -5, 0) };
            tree = new DCurve3BoxTree(new DCurve3(points, false));
            Assert.True(tree.FindClosestRayIntersction(ray, 0.1, out segment, out t));
            Assert.Equal(0, segment);
            Assert.Equal(5, t, 12);
        }

        // segment from "from" to "to" along the ray and at height h beside it
        [Theory]
        [InlineData(5, 10, 5, 5)]
        [InlineData(10, 5, 5, 5)]
        [InlineData(-3, 8, 0, 0)]       // beside the origin
        [InlineData(8, -3, 0, 0)]
        [InlineData(-8, 3, 0, 0)]
        [InlineData(0, 4, 0, 0)]
        [InlineData(4, 0, 0, 0)]
        [InlineData(-9, -2, 0, -2)]     // behind it
        [InlineData(-2, -9, 0, -2)]
        [InlineData(-6, 0, 0, 0)]
        public void ParallelSegment_GivesTheFirstPoint(double from, double to, double rayAt, double segmentAt)
        {
            foreach (Similarity s in Similarity.All()) {
                foreach (double h in new[] { 0.0, 1.5 }) {
                    Vector3d at(double x) { return s.Apply(new Vector3d(x, h, 0)); }
                    var ray = new Ray3d(s.Apply(Vector3d.Zero), s.ApplyDirection(Vector3d.AxisX));
                    // (from its direction and not its ends, whose rounding far from the origin would turn it)
                    var segment = new Segment3d(at((from + to) / 2), (to > from ? 1 : -1) * ray.Direction, Math.Abs(to - from) / 2 * s.Scale);
                    var r = new DistRay3Segment3(ray, segment).Compute();
                    double eps = 8 * s.Resolution(10) * s.Scale;
                    double distance = Math.Sqrt(h * h + (rayAt - segmentAt) * (rayAt - segmentAt)) * s.Scale;
                    Assert.True(Math.Abs(Math.Sqrt(r.DistanceSquared) - distance) <= eps, s + ": distance " + Math.Sqrt(r.DistanceSquared));
                    Assert.True(Math.Abs(r.RayParameter - rayAt * s.Scale) <= eps, s + ": ray " + r.RayParameter / s.Scale);
                    Assert.True(r.SegmentClosest.Distance(at(segmentAt)) <= eps, s + ": segment " + r.SegmentParameter / s.Scale);
                }
            }
        }

        // random parallel pairs against samples of the segment
        [Fact]
        public void RandomParallelPairs_HaveTheLeastDistanceAndParameter()
        {
            var random = new Random(39161);
            double next() { return 2 * random.NextDouble() - 1; }
            for (int k = 0; k < 3000; ++k) {
                var d = new Vector3d(k % 5 == 0 ? 0 : next(), next(), next()).Normalized;
                var ray = new Ray3d(new Vector3d(next(), next(), next()), d);
                var segment = new Segment3d(5 * new Vector3d(next(), next(), next()), k % 2 == 0 ? d : -d, 3 * random.NextDouble());
                double squared = DistRay3Segment3.SquaredDistance(ref ray, ref segment, out double t, out double u);
                double least = double.MaxValue, first = double.MaxValue;
                foreach (double w in new[] { -segment.Extent, segment.Extent, MathUtil.Clamp((ray.Origin - segment.Center).Dot(segment.Direction), -segment.Extent, segment.Extent) }) {
                    Vector3d p = segment.Center + w * segment.Direction;
                    double at = Math.Max(0, ray.Project(p)), dist = ray.PointAt(at).Distance(p);
                    if (dist < least - 1e-9)
                        first = at;
                    else if (dist < least + 1e-9)
                        first = Math.Min(first, at);
                    least = Math.Min(least, dist);
                }
                Assert.True(Math.Abs(Math.Sqrt(squared) - least) < 1e-7, "case " + k + ": " + Math.Sqrt(squared) + " " + least);
                Assert.True(Math.Abs(t - first) < 1e-7, "case " + k + ": " + t + " " + first);
                Assert.True(Math.Abs(u) <= segment.Extent && ray.PointAt(t).Distance(segment.PointAt(u)) < least + 1e-7, "case " + k);
            }
        }
    }
}
