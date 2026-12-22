using System;
using System.Collections.Generic;
using System.Diagnostics;
using g3;
using gs;
using Xunit;
using Xunit.Abstractions;

namespace geometry3Sharp.Tests
{
    public class PointCloudSurfaceNodeCacheTests
    {
        readonly ITestOutputHelper output;
        public PointCloudSurfaceNodeCacheTests(ITestOutputHelper output) { this.output = output; }

        // a Fibonacci sphere of radius 1 with correctly rounded sine and cosine (PortableMath: the same input bits on every platform)
        internal static List<Vector3d> Sphere(int n)
        {
            var pts = new List<Vector3d>();
            double ga = Math.PI * (3 - Math.Sqrt(5));
            for (int i = 0; i < n; i++) {
                double y = 1 - 2.0 * (i + 0.5) / n, r = Math.Sqrt(1 - y * y), th = ga * i;
                pts.Add(new Vector3d(r * PortableMath.Cos(th), y, r * PortableMath.Sin(th)));
            }
            return pts;
        }

        internal static ulong Hash(DMesh3 m)
        {
            ulong h = 14695981039346656037UL;
            Action<ulong> add = x => { h ^= x; h *= 1099511628211UL; };
            add((ulong)m.MaxVertexID); add((ulong)m.MaxTriangleID);
            for (int v = 0; v < m.MaxVertexID; ++v) {
                if (!m.IsVertex(v)) { add(1); continue; }
                Vector3d p = m.GetVertex(v);
                add((ulong)BitConverter.DoubleToInt64Bits(p.x)); add((ulong)BitConverter.DoubleToInt64Bits(p.y)); add((ulong)BitConverter.DoubleToInt64Bits(p.z));
            }
            for (int t = 0; t < m.MaxTriangleID; ++t) {
                if (!m.IsTriangle(t)) { add(2); continue; }
                Index3i tv = m.GetTriangle(t);
                add((ulong)tv.a); add((ulong)tv.b); add((ulong)tv.c);
            }
            return h;
        }

        static bool PinnedPlatform =>
            System.Runtime.InteropServices.RuntimeInformation.IsOSPlatform(System.Runtime.InteropServices.OSPlatform.Linux)
            && System.Runtime.InteropServices.RuntimeInformation.ProcessArchitecture == System.Runtime.InteropServices.Architecture.X64
            && !System.Runtime.InteropServices.RuntimeInformation.FrameworkDescription.StartsWith(".NET Framework");

        // the dense cache of every node against the band-only memo of before (DenseNodeLimit 0: the path of master, kept for grids above the
        // limit), in process: the same mesh bit for bit on every platform. Small inputs (the time rule: two runs each): n = 400 with the default
        // cube, n = 1000 with a cube twice the default. Also the hash of master's mesh (0b445b1f), on Linux x64 net10.0 only: the normals stage
        // and the wrap use the platform's libm (#1843), so the bits elsewhere are not those of the pin. And the speed-up itself: with the dense
        // cache the field is evaluated about once per lattice node (at most 1.1 times: two threads can evaluate the same node), with the band-only
        // memo the wrap-only nodes are evaluated up to four times each (1.8 to 2.4 times the nodes here, asserted above 1.5)
        [Theory]
        [InlineData(400, 0.0, 0xBF2F7AF550211507UL)]
        [InlineData(1000, 0.08, 0x5F2E4166B7F1728FUL)]
        public void DenseCache_GivesTheMeshOfTheBandMemo_EvaluatingEachNodeOnce(int n, double cube, ulong masterHash)
        {
            List<Vector3d> pts = Sphere(n);
            var dense = new PointCloudSurface(pts) { CubeSize = cube };
            Assert.True(dense.Compute(), dense.Status + " " + dense.Error);
            Assert.True(dense.DenseNodeCache);
            var band = new PointCloudSurface(pts) { CubeSize = cube, DenseNodeLimit = 0 };
            Assert.True(band.Compute(), band.Status + " " + band.Error);
            Assert.False(band.DenseNodeCache);
            ulong h = Hash(dense.Result);
            Assert.Equal(Hash(band.Result), h);
            if (PinnedPlatform) Assert.True(h == masterHash, "hash " + h.ToString("X16"));
            Assert.True(dense.LatticeNodes > 0 && dense.LatticeNodes == band.LatticeNodes);
            Assert.True(dense.LatticeEvaluations <= 1.1 * dense.LatticeNodes, "dense: " + dense.LatticeEvaluations + " evaluations for " + dense.LatticeNodes + " nodes");
            Assert.True(band.LatticeEvaluations > 1.5 * band.LatticeNodes, "band memo: " + band.LatticeEvaluations + " evaluations for " + band.LatticeNodes + " nodes");
            // #3412: the dense path evaluates only near the surface (the band-memo path above evaluates every node, and gives the same mesh)
            Assert.True(dense.LatticeEvaluations < dense.LatticeNodes / 2, "dense: " + dense.LatticeEvaluations + " evaluations for " + dense.LatticeNodes + " nodes");
        }

        // bubbles of a noisy cloud: a bubble that no point is near is not traced, the surface that is kept has the same triangles as
        // with every node evaluated (#3412). Vertex numbers can differ: the removed bubbles leave other gaps
        [Fact]
        public void NoisyCloud_KeptSurfaceEqualsTheFullyEvaluatedOne()
        {
            var rng = new Random(3);
            List<Vector3d> pts = Sphere(1000);
            for (int i = 0; i < pts.Count; ++i)
                pts[i] += 0.03 * new Vector3d(rng.NextDouble() - 0.5, rng.NextDouble() - 0.5, rng.NextDouble() - 0.5);
            var near = new PointCloudSurface(pts) { CubeSize = 0.06 };
            near.Compute();
            var all = new PointCloudSurface(pts) { CubeSize = 0.06, DenseNodeLimit = 0 };
            all.Compute();
            Assert.NotNull(near.Result);
            Assert.Equal(all.Status, near.Status);
            Assert.Equal(Triangles(all.Result), Triangles(near.Result));
            Assert.True(near.ComponentsRemoved <= all.ComponentsRemoved);
            Assert.True(near.LatticeEvaluations < near.LatticeNodes / 2);
        }

        // outliers near the edge of the grid: the surface leaves the grid there, so the first node of a row can be inside. Every triangle is
        // one of the full evaluation (what is missing are surfaces that no point is near), and most nodes are still not evaluated (#3412)
        [Theory]
        [InlineData(7)]
        [InlineData(8)]
        public void CloudWithOutliers_HasOnlyTrianglesOfTheFullEvaluation(int seed)
        {
            var rng = new Random(seed);
            List<Vector3d> pts = Sphere(500);
            for (int i = 0; i < 20; ++i)
                pts.Add(2 * new Vector3d(2 * rng.NextDouble() - 1, 2 * rng.NextDouble() - 1, 2 * rng.NextDouble() - 1));
            var near = new PointCloudSurface(pts) { CubeSize = 0.08, MinComponentAreaFraction = 0 };
            near.Compute();
            var all = new PointCloudSurface(pts) { CubeSize = 0.08, MinComponentAreaFraction = 0, DenseNodeLimit = 0 };
            all.Compute();
            var full = new HashSet<string>(Triangles(all.Result));
            Assert.True(Triangles(near.Result).TrueForAll(full.Contains), "a triangle that the full evaluation does not have");
            Assert.True(near.Result.TriangleCount > 0.9 * all.Result.TriangleCount);
            Assert.True(near.LatticeEvaluations < near.LatticeNodes / 2, near.LatticeEvaluations + " evaluations for " + near.LatticeNodes + " nodes");
        }

        static List<string> Triangles(DMesh3 m)
        {
            var list = new List<string>();
            foreach (int t in m.TriangleIndices()) {
                Index3i i = m.GetTriangle(t);
                Vector3d a = m.GetVertex(i.a), b = m.GetVertex(i.b), c = m.GetVertex(i.c);
                list.Add(FormattableString.Invariant($"{a.x:R} {a.y:R} {a.z:R} {b.x:R} {b.y:R} {b.z:R} {c.x:R} {c.y:R} {c.z:R}"));
            }
            list.Sort(StringComparer.Ordinal);
            return list;
        }

        // parallel equals serial with the shared node array (threads that compute the same node store the same bits), and Compute twice on one
        // instance gives the same mesh and counts (the array and the counters belong to the run). n = 400, a cube twice the default
        [Fact]
        public void ParallelEqualsSerial_AndReuse()
        {
            List<Vector3d> pts = Sphere(400);
            var parallel = new PointCloudSurface(pts) { Parallel = true, CubeSize = 0.2 };
            Assert.True(parallel.Compute(), "parallel Compute: " + parallel.Status + " " + parallel.Error);
            ulong h = Hash(parallel.Result);
            long nodes = parallel.LatticeNodes;
            var serial = new PointCloudSurface(pts) { Parallel = false, CubeSize = 0.2 };
            Assert.True(serial.Compute(), "serial Compute: " + serial.Status + " " + serial.Error);
            Assert.Equal(h, Hash(serial.Result));
            long evaluations = serial.LatticeEvaluations;           // (serial: exactly once per node that is asked)
            Assert.InRange(evaluations, 1, nodes);
            Assert.True(parallel.Compute(), "parallel Compute, second run on the instance: " + parallel.Status + " " + parallel.Error);
            Assert.True(parallel.DenseNodeCache, "the dense node cache was not used (the grid is small enough for it)");
            Assert.Equal(h, Hash(parallel.Result));
            Assert.Equal(nodes, parallel.LatticeNodes);
            // (parallel: two threads can evaluate the same node before either stores it, so there is no upper bound that does not depend
            // on the schedule, #1940; the same nodes are asked as in the serial run)
            Assert.True(evaluations <= parallel.LatticeEvaluations,
                "parallel evaluations " + parallel.LatticeEvaluations + " are fewer than the serial " + evaluations);
        }
    }
}
