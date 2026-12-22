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

        // needs most of the slack: one epsilon of the coordinate magnitudes loses this hit
        [Fact]
        public void RayNeedingMoreThanOneEpsilonOfSlackHits()
        {
            var curve = new DCurve3(new[] {
                new Vector3d(-0.24437706533091935, -0.10483035287113412, 0.2731079141484145),
                new Vector3d(-0.2546080354389772, 0.28203255719599896, 0.33545831583228813),
                new Vector3d(0.17909202383788858, -0.2825846973725523, -0.47434627682638647),
                new Vector3d(0.12978584767774948, -0.17730193197601563, -0.134175956078887),
                new Vector3d(-0.32905379628252884, 0.027447998769324244, 0.23592915653061552) }, false);
            var ray = new Ray3d(curve[1], new Vector3d(0.29077859695166025, -0.3153053788076067, 0.903343968624253));
            Assert.True(new DCurve3BoxTree(curve).FindClosestRayIntersction(ray, 0, out int segment, out double t));
            Assert.Equal(1, segment);
            Assert.Equal(0, t);
        }

        [Theory]
        [InlineData(1.0, 0.0)]
        [InlineData(1.0, 1e7)]
        [InlineData(1e-9, 0.0)]
        public void PointAndRayDistanceEqualTheSegmentsAlsoAtTheLimit(double scale, double offset)
        {
            var random = new Random(3);
            Vector3d Point() => new Vector3d(random.NextDouble() + offset, random.NextDouble() + offset, random.NextDouble() + offset) * scale;
            for (int round = 0; round < 2000; ++round) {
                var vertices = new Vector3d[3 + random.Next(6)];
                for (int i = 0; i < vertices.Length; ++i)
                    vertices[i] = Point();
                var curve = new DCurve3(vertices, false);
                var tree = new DCurve3BoxTree(curve);
                Vector3d query = vertices[random.Next(vertices.Length)];
                bool onCurve = false;
                for (int i = 0; i < curve.SegmentCount; ++i)
                    onCurve |= curve.GetSegment(i).DistanceSquared(query) == 0;
                tree.SquaredDistance(query, out int near, out _, 0);
                Assert.True(onCurve == (near >= 0), $"point on vertex, round {round}");

                Vector3d other = Point();
                var ray = new Ray3d(other, new Vector3d(random.NextDouble() - .5, random.NextDouble() - .5, random.NextDouble() - .5).Normalized);
                double point = double.MaxValue, line = double.MaxValue;
                for (int i = 0; i < curve.SegmentCount; ++i) {
                    Segment3d segment = curve.GetSegment(i);
                    point = Math.Min(point, segment.DistanceSquared(other));
                    line = Math.Min(line, Math.Sqrt(DistRay3Segment3.SquaredDistance(ref ray, ref segment, out _, out _)));
                }
                Assert.Equal(point, tree.DistanceSquared(other));
                Assert.Equal(line * line, tree.SquaredDistance(ray, out _, out _, out _));
                Assert.Equal(line * line, tree.SquaredDistance(ray, out _, out _, out _, line));
                var touching = new Ray3d(query, ray.Direction);
                tree.SquaredDistance(touching, out near, out _, out _, 0);
                bool brute = false;
                for (int i = 0; i < curve.SegmentCount; ++i) {
                    Segment3d segment = curve.GetSegment(i);
                    brute |= DistRay3Segment3.SquaredDistance(ref touching, ref segment, out _, out _) == 0;
                }
                Assert.True(brute == (near >= 0), $"ray from vertex, round {round}");
            }
        }

        [Fact]
        public void PowerOfTwoScalesGiveTheSameResultBitForBit()
        {
            var random = new Random(4);
            for (int round = 0; round < 500; ++round) {
                var vertices = new Vector3d[3 + random.Next(6)];
                for (int i = 0; i < vertices.Length; ++i)
                    vertices[i] = new Vector3d(random.NextDouble(), random.NextDouble(), random.NextDouble());
                var direction = new Vector3d(random.NextDouble() - .5, random.NextDouble() - .5, random.NextDouble() - .5).Normalized;
                var origin = vertices[random.Next(vertices.Length)];
                var expected = Results(1);
                foreach (double scale in new[] { 1.0 / 1024, 1024.0 })
                    Assert.Equal(expected, Results(scale));

                (bool, int, double, int, double, int, double) Results(double scale)
                {
                    var curve = new DCurve3(Array.ConvertAll(vertices, v => v * scale), false);
                    var tree = new DCurve3BoxTree(curve);
                    var ray = new Ray3d(origin * scale, direction);
                    bool hit = tree.FindClosestRayIntersction(ray, 0, out int segment, out double t);
                    double point = tree.SquaredDistance(new Vector3d(0.5, 0.25, 0.75) * scale, out int near, out _);
                    double line = tree.SquaredDistance(ray, out int nearRay, out _, out _);
                    return (hit, segment, hit ? t / scale : 0, near, point / (scale * scale), nearRay, line / (scale * scale));
                }
            }
        }

        [Fact]
        public void PointAndRayDistanceEqualTheSegmentsUnderSimilarities()
        {
            foreach (Similarity similarity in Similarity.All()) {
                var random = new Random(5);
                Vector3d Point() => similarity.Apply(new Vector3d(random.NextDouble(), random.NextDouble(), random.NextDouble()));
                for (int round = 0; round < 500; ++round) {
                    var vertices = new Vector3d[3 + random.Next(6)];
                    for (int i = 0; i < vertices.Length; ++i)
                        vertices[i] = Point();
                    var curve = new DCurve3(vertices, false);
                    var tree = new DCurve3BoxTree(curve);
                    Vector3d query = Point();
                    var ray = new Ray3d(query, similarity.ApplyDirection(new Vector3d(random.NextDouble() - .5, random.NextDouble() - .5, random.NextDouble() - .5).Normalized));
                    double point = double.MaxValue, line = double.MaxValue;
                    for (int i = 0; i < curve.SegmentCount; ++i) {
                        Segment3d segment = curve.GetSegment(i);
                        point = Math.Min(point, segment.DistanceSquared(query));
                        line = Math.Min(line, Math.Sqrt(DistRay3Segment3.SquaredDistance(ref ray, ref segment, out _, out _)));
                    }
                    Assert.True(point == tree.DistanceSquared(query), $"point, {similarity} round {round}");
                    Assert.True(line * line == tree.SquaredDistance(ray, out _, out _, out _), $"ray, {similarity} round {round}");
                }
            }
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
