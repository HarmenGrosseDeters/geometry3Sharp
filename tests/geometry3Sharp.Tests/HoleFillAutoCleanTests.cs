using System;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// #2657, with the API of 1.0.324 only (so the CI check "new tests on base" can run it against the base library): AutoHoleFill.Apply() that returns
    /// true leaves a mesh without self-intersections. On a torus whose tube radius is modulated, a hole of about two tube radii made the
    /// minimal fill (a triangulation of the loop vertices) cut through the tube in about half of the holes.
    /// </summary>
    public class HoleFillAutoCleanTests
    {
        static DMesh3 Torus(int N, int M, double bump)
        {
            var m = new DMesh3();
            var id = new int[N, M];
            for (int i = 0; i < N; ++i) for (int j = 0; j < M; ++j) {
                double a = 2 * Math.PI * i / N, b = 2 * Math.PI * j / M;
                double rr = 1 + bump * Math.Sin(5 * a + 3 * b);
                id[i, j] = m.AppendVertex(new Vector3d((3 + rr * Math.Cos(b)) * Math.Cos(a), (3 + rr * Math.Cos(b)) * Math.Sin(a), rr * Math.Sin(b)));
            }
            for (int i = 0; i < N; ++i) for (int j = 0; j < M; ++j) {
                int i1 = (i + 1) % N, j1 = (j + 1) % M;
                m.AppendTriangle(id[i, j], id[i1, j], id[i1, j1]); m.AppendTriangle(id[i, j], id[i1, j1], id[i, j1]);
            }
            return m;
        }

        [Fact]
        public void AutoHoleFill_TrueMeansNoSelfIntersection()
        {
            int tried = 0, filled = 0;
            for (int seed = 0; seed < 24; ++seed) {
                var rng = new Random(seed);
                DMesh3 m = Torus(60, 28, 0.7);
                double a = rng.NextDouble() * 6.28, b = rng.NextDouble() * 6.28;
                var c = new Vector3d((3 + Math.Cos(b)) * Math.Cos(a), (3 + Math.Cos(b)) * Math.Sin(a), Math.Sin(b));
                foreach (int t in m.TriangleIndices().ToList())
                    if (m.GetTriCentroid(t).Distance(c) < 2.0) m.RemoveTriangle(t, true, false);
                var loops = new MeshBoundaryLoops(m);
                if (loops.Count != 1 || loops.Loops[0].VertexCount > 150) continue;
                ++tried;
                var f = new AutoHoleFill(m, loops.Loops[0]) { TargetEdgeLength = 0.2 };
                if (!f.Apply()) continue;
                ++filled;
                Assert.False(MeshRepairMetrics.HasSelfIntersections(m), "seed " + seed);
                Assert.True(m.IsClosed(), "seed " + seed);
            }
            Assert.True(tried >= 10, "scene has holes");
            Assert.True(filled >= 5, "most holes are filled");
        }
    }
}
