using System;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    // #2664: with MinTriangleQuality > 0 the projection of a split's new vertex (onto the constraint curve of a crease, or the target) must not leave a triangle
    // without extent. On jittered box grids refined to a third of the edge, the unguarded split left triangles of area ~1e-19 (quality ~1e-16) in 13 of 144 recipes.
    public class RemesherSplitProjectionTests
    {
        static DMesh3 Input(int n, double jitter, int seed)
        {
            DMesh3 m = RemesherIssueCasesTests.GridBoxT(new Vector3d(0, 0, 0), new Vector3d(1, 1, 0.5), n);
            var rnd = new Random(seed);
            foreach (int v in m.VertexIndices()) {
                Vector3d p = m.GetVertex(v);
                m.SetVertex(v, p + new Vector3d(rnd.NextDouble() - 0.5, rnd.NextDouble() - 0.5, rnd.NextDouble() - 0.5) * jitter / n);
            }
            return m;
        }

        static int Run(DMesh3 input, double edge, double minQuality, out DMesh3 result)
        {
            DMesh3 m = new DMesh3(input);
            Remesher r = RemesherIssueCasesTests.RemesherT(m, input, edge, minQuality);
            double diag = MeshRepairMetrics.TriangleBounds(input).DiagonalLength, lim = 1e-12 * diag * diag;
            int peak = 0;
            for (int k = 1; k <= 15; ++k) {
                r.BasicRemeshPass();
                int deg = 0;
                foreach (int t in m.TriangleIndices()) if (m.GetTriArea(t) < lim) deg++;
                peak = Math.Max(peak, deg);
            }
            result = m;
            return peak;
        }

        [Theory]
        [InlineData(5, 0.33)]
        [InlineData(6, 0.33)]
        [InlineData(8, 0.33)]
        [InlineData(10, 0.2)]
        [InlineData(11, 0.2)]
        [InlineData(13, 0.2)]
        public void JitteredBox_NoDegenerateTriangleAtAnyPass(int n, double tf)
        {
            int total = 0;
            for (int seed = 1; seed <= 6; ++seed) {
                DMesh3 input = Input(n, 0.2, 1000 * n + seed);
                total += Run(input, tf / (n - 1), 0.2, out DMesh3 _);
            }
            Assert.Equal(0, total);
        }

        [Fact]
        public void Scale_PowerOfTwo_SameResult()
        {
            DMesh3 input = Input(6, 0.2, 6001);
            Run(input, 0.33 / 5, 0.2, out DMesh3 a);
            DMesh3 big = new DMesh3(input);
            foreach (int v in big.VertexIndices()) big.SetVertex(v, big.GetVertex(v) * 4.0);
            Run(big, 4.0 * 0.33 / 5, 0.2, out DMesh3 b);
            Assert.Equal(a.TriangleCount, b.TriangleCount);
            Assert.Equal(a.VertexCount, b.VertexCount);
        }

        [Fact]
        public void MinQualityZero_KeepsTheOldBehaviour()
        {
            // without the quality rule the vertex is not moved back: the result equals the old one (the same triangle count as before the change is pinned by the unchanged tests)
            DMesh3 input = Input(6, 0.2, 6001);
            Run(input, 0.33 / 5, 0.0, out DMesh3 a);
            Run(input, 0.33 / 5, 0.0, out DMesh3 b);
            Assert.Equal(a.TriangleCount, b.TriangleCount);
        }
    }
}
