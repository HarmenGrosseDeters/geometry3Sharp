using System;
using g3;
using gs;
using geometry3Sharp.Tests;
using Xunit;

namespace g3.tests
{
    // MeshAlphaWrap.ResultDistanceBound (#3494): an upper bound of the distance from the result to the input, and large where
    // the manifold step left facets far above alpha
    public class AlphaWrapDistanceBoundTests
    {
        // 300 small random triangles: the soup of benchmarks/AlphaWrapPromises
        static DMesh3 Soup()
        {
            var rng = new Random(20261228);
            Vector3d P() => new Vector3d(rng.NextDouble(), rng.NextDouble(), rng.NextDouble());
            var soup = new DMesh3();
            for (int i = 0; i < 300; ++i) {
                Vector3d c = P();
                soup.AppendTriangle(soup.AppendVertex(c), soup.AppendVertex(c + 0.1 * (P() - 0.5 * Vector3d.One)),
                    soup.AppendVertex(c + 0.1 * (P() - 0.5 * Vector3d.One)));
            }
            return soup;
        }

        static DMesh3 Sphere()
        {
            var gen = new Sphere3Generator_NormalizedCube { EdgeVertices = 10, Radius = 1 };
            return gen.Generate().MakeDMesh();
        }

        // the largest distance to the input over a lattice of points on every result triangle (a lower bound of the true one)
        static double SampledDistance(DMesh3 input, DMesh3 result)
        {
            var tree = new DMeshAABBTree3(input, true);
            double worst = 0;
            const int N = 6;
            foreach (int t in result.TriangleIndices()) {
                Vector3d a = Vector3d.Zero, b = a, c = a;
                result.GetTriVertices(t, ref a, ref b, ref c);
                for (int i = 0; i <= N; ++i)
                    for (int j = 0; j <= N - i; ++j) {
                        Vector3d q = a + (b - a) * (i / (double)N) + (c - a) * (j / (double)N);
                        int near = tree.FindNearestTriangle(q);
                        worst = Math.Max(worst, Math.Sqrt(MeshQueries.TriangleDistance(input, near, q).DistanceSquared));
                    }
            }
            return worst;
        }

        [Fact]
        public void SoupResultBeyondTheUsualDistanceIsVisible()
        {
            DMesh3 input = Soup();
            var wrap = new MeshAlphaWrap(input) { SkipNearFacets = false, RelativeAlpha = 20, RelativeOffset = 600 };
            Assert.True(wrap.Compute(), wrap.Error);
            double usual = wrap.UsedOffset + wrap.UsedAlpha, sampled = SampledDistance(input, wrap.Result);
            Assert.True(sampled > 1.1 * usual, $"the case must go beyond the usual distance: {sampled / usual}");
            Assert.True(wrap.ResultDistanceBound >= sampled, $"{wrap.ResultDistanceBound} < {sampled}");
            // (not arbitrarily loose: 1.62 of the usual distance here)
            Assert.InRange(wrap.ResultDistanceBound / usual, 1.1, 1.8);
        }

        [Fact]
        public void OrdinaryModelStaysWithinTheUsualDistance()
        {
            DMesh3 input = Sphere();
            var wrap = new MeshAlphaWrap(input);
            Assert.True(wrap.Compute(), wrap.Error);
            double usual = wrap.UsedOffset + wrap.UsedAlpha, bound = wrap.ResultDistanceBound;
            Assert.True(bound >= SampledDistance(input, wrap.Result));
            Assert.InRange(bound, wrap.UsedOffset, usual * 1.000001);
            // the same instance again
            Assert.True(wrap.Compute(), wrap.Error);
            Assert.Equal(BitConverter.DoubleToInt64Bits(bound), BitConverter.DoubleToInt64Bits(wrap.ResultDistanceBound));
        }

        [Fact]
        public void BoundFollowsTheFrame()
        {
            DMesh3 input = Sphere();
            var reference = new MeshAlphaWrap(input) { RelativeAlpha = 40, RelativeOffset = 1200 };
            Assert.True(reference.Compute(), reference.Error);
            foreach (Similarity s in Similarity.All()) {
                var moved = new DMesh3(input, true);
                foreach (int v in moved.VertexIndices())
                    moved.SetVertex(v, s.Apply(moved.GetVertex(v)));
                var wrap = new MeshAlphaWrap(moved) { RelativeAlpha = 40, RelativeOffset = 1200 };
                Assert.True(wrap.Compute(), s.Name + ": " + wrap.Error);
                double expected = s.ApplyLength(reference.ResultDistanceBound);
                bool powerOfTwo = s.Name.StartsWith("scale 2^") || s.Name == "identity";
                if (powerOfTwo)
                    Assert.Equal(BitConverter.DoubleToInt64Bits(expected), BitConverter.DoubleToInt64Bits(wrap.ResultDistanceBound));
                else
                    Assert.InRange(wrap.ResultDistanceBound / expected, 0.9, 1.1);
                Assert.True(wrap.ResultDistanceBound >= SampledDistance(moved, wrap.Result), s.Name);
            }
        }

        [Fact]
        public void NoResultNoBound()
        {
            var wrap = new MeshAlphaWrap(Sphere());
            Assert.True(double.IsNaN(wrap.ResultDistanceBound));
            Assert.True(wrap.Compute(), wrap.Error);
            wrap.CancelF = () => true;
            Assert.False(wrap.Compute());
            Assert.Null(wrap.Result);
            Assert.True(double.IsNaN(wrap.ResultDistanceBound));
        }

        // vertices off the offset surface (box corners of a wrap stopped at the point limit) are measured, not assumed
        [Fact]
        public void BoundHoldsAtThePointLimit()
        {
            DMesh3 input = Sphere();
            var wrap = new MeshAlphaWrap(input) { MaxSteinerPoints = 30 };
            wrap.Compute();
            Assert.Equal(MeshAlphaWrap.WrapStatus.PointLimitReached, wrap.Status);
            var tree = new DMeshAABBTree3(input, true);
            double farthest = 0, radius = 0;
            foreach (int v in wrap.Result.VertexIndices()) {
                Vector3d p = wrap.Result.GetVertex(v);
                farthest = Math.Max(farthest, Math.Sqrt(MeshQueries.TriangleDistance(input, tree.FindNearestTriangle(p), p).DistanceSquared));
            }
            foreach (int t in wrap.Result.TriangleIndices()) {
                Vector3d a = Vector3d.Zero, b = a, c = a;
                wrap.Result.GetTriVertices(t, ref a, ref b, ref c);
                radius = Math.Max(radius, MeshAlphaWrap.EnclosingRadius(a, b, c));
            }
            Assert.True(farthest > 2 * wrap.UsedOffset, "the case must have vertices off the offset surface");
            Assert.True(wrap.ResultDistanceBound >= (farthest + radius) * (1 - 1e-9), $"{wrap.ResultDistanceBound} < {farthest} + {radius}");
            Assert.True(wrap.ResultDistanceBound >= SampledDistance(input, wrap.Result));
        }

        [Theory]
        [InlineData(0, 0, 0, 4, 0, 0, 2, 0.1, 0, 2)]      // obtuse: half the longest edge
        [InlineData(0, 0, 0, 3, 0, 0, 0, 4, 0, 2.5)]      // right
        [InlineData(0, 0, 0, 1, 0, 0, 2, 0, 0, 1)]        // collinear
        [InlineData(1, 0, 0, 0, 1, 0, 0, 0, 1, 0.81649658092772603)]   // equilateral: circumradius sqrt(2/3)
        public void EnclosingRadius(double ax, double ay, double az, double bx, double by, double bz, double cx, double cy, double cz, double radius)
        {
            Assert.Equal(radius, MeshAlphaWrap.EnclosingRadius(new Vector3d(ax, ay, az), new Vector3d(bx, by, bz), new Vector3d(cx, cy, cz)), 12);
        }
    }
}
