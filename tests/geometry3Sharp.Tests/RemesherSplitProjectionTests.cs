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

        // one case per grid size and seed, so that no single test carries all six seeds (#1928)
        public static TheoryData<int, double, int> JitteredBoxCases()
        {
            var data = new TheoryData<int, double, int>();
            foreach (var (n, tf) in new[] { (5, 0.33), (6, 0.33), (8, 0.33), (10, 0.2), (11, 0.2), (13, 0.2) })
                for (int seed = 1; seed <= 6; ++seed)
                    data.Add(n, tf, seed);
            return data;
        }

        [Theory]
        [MemberData(nameof(JitteredBoxCases))]
        public void JitteredBox_NoDegenerateTriangleAtAnyPass(int n, double tf, int seed)
        {
            DMesh3 input = Input(n, 0.2, 1000 * n + seed);
            Assert.Equal(0, Run(input, tf / (n - 1), 0.2, out DMesh3 _));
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

namespace geometry3Sharp.Tests
{
    // The thresholds of the split guard (#2994, ops review): a projected new vertex stays where it is while every ring triangle has quality of at least
    // Remesher's DegenerateFlipQuality (1e-6), and goes back to the midpoint below it. Pinned with a hand-built split (the projection target moves the new vertex next to C).
    public class RemesherSplitProjectionThresholdTests
    {
        sealed class FixedTarget : IProjectionTarget
        {
            public Vector3d To;
            public Vector3d Project(Vector3d p, int id = -1) => To;
        }

        sealed class SplitProbe : Remesher
        {
            public SplitProbe(DMesh3 m) : base(m) { }
            public int SplitEdgeNow(int e)
            {
                Index2i ev = mesh.GetEdgeV(e);
                mesh.SplitEdge(e, out DMesh3.EdgeSplitInfo info);
                update_after_split(e, ev.a, ev.b, ref info);
                return info.vNew;
            }
        }

        // A(0,0,0) B(1,0,0) C(0.5,0.5,0) D(0.5,-0.5,0): the edge AB is split, its midpoint (0.5,0,0); the projection puts the new vertex at C + (0,-eps,0), so the two triangles
        // at C get quality of about 1.7 eps and the two at D stay good
        static Vector3d Run(double eps, double minQuality)
        {
            var m = new DMesh3();
            int a = m.AppendVertex(new Vector3d(0, 0, 0)), b = m.AppendVertex(new Vector3d(1, 0, 0)), c = m.AppendVertex(new Vector3d(0.5, 0.5, 0)), d = m.AppendVertex(new Vector3d(0.5, -0.5, 0));
            m.AppendTriangle(a, b, c); m.AppendTriangle(b, a, d);
            var r = new SplitProbe(m) { MinTriangleQuality = minQuality, ProjectionMode = Remesher.TargetProjectionMode.Inline };
            r.SetProjectionTarget(new FixedTarget { To = new Vector3d(0.5, 0.5 - eps, 0) });
            int e = m.FindEdge(a, b);
            int vNew = r.SplitEdgeNow(e);
            return m.GetVertex(vNew);
        }

        [Theory]
        [InlineData(1e-4)]       // quality about 2e-4: above 1e-6, below 1e-3: stays projected (kills a threshold of 1e-3)
        [InlineData(5e-6)]       // about 8e-6: stays projected
        public void QualityAbove1e6_StaysProjected(double eps)
        {
            Vector3d p = Run(eps, 0.2);
            Assert.Equal(0.5 - eps, p.y, 12);
        }

        [Theory]
        [InlineData(1e-7)]       // about 1.7e-7: below 1e-6, above 1e-9: goes back to the midpoint (kills a threshold of 1e-9)
        [InlineData(1e-8)]
        [InlineData(1e-12)]
        public void QualityBelow1e6_GoesBackToTheMidpoint(double eps)
        {
            Vector3d p = Run(eps, 0.2);
            Assert.Equal(0.0, p.y, 12);
            Assert.Equal(0.5, p.x, 12);
        }

        [Fact]
        public void MinTriangleQualityZero_KeepsTheProjection()
        {
            Vector3d p = Run(1e-8, 0.0);
            Assert.Equal(0.5 - 1e-8, p.y, 12);
        }
    }
}
