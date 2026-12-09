using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Linq;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// Option C (#2220) Phase 1 groundwork test harness:
    /// verifies deterministic alternating x/y median-cut partitioning (K(N) fixed by N, ties broken by input index),
    /// parallel leaf builds + flat half-edge assembly, oracle canonical triangle-set equality against serial master,
    /// adversarial generators (cocircular grid, collinear/along-cut lines, duplicates, rotated diagonal O(N)-seam strip,
    /// clustered, UTM, tiny/huge scales), determinism (serial == parallel == repeated across MaxThreads &amp; OrderAdversary),
    /// Similarity.All2D() at 2^k, and golden-path invariance below 16,384 points.
    /// </summary>
    public class DelaunayMesh2OptionCPhase1Tests
    {
        static Vector2d[] MakeAdversarial(string kind, int n)
        {
            var p = new Vector2d[n];
            ulong s = 0x2545F4914F6CDD1DUL ^ (ulong)n;
            double Next() { s ^= s << 13; s ^= s >> 7; s ^= s << 17; return (s >> 11) * (1.0 / (1UL << 53)); }
            switch (kind) {
                case "uniform":
                    for (int i = 0; i < n; ++i) p[i] = new Vector2d(Next(), Next());
                    break;
                case "grid": {
                    int side = (int)Math.Ceiling(Math.Sqrt(n));
                    for (int i = 0; i < n; ++i) p[i] = new Vector2d(i % side, i / side);
                    break;
                }
                case "collinear":
                    for (int i = 0; i < n; ++i) p[i] = new Vector2d(i % 128, 3.0 * (i % 128) - 5.0);
                    break;
                case "along_cuts": {
                    // Points lying on shared vertical x = 0.5 and horizontal y = 0.5 cut lines plus grid corners,
                    // forcing heavy tie-breaking by input index in PartitionAlternatingCuts.
                    for (int i = 0; i < n; ++i) {
                        int mod = i % 5;
                        if (mod == 0) p[i] = new Vector2d(0.5, Next());
                        else if (mod == 1) p[i] = new Vector2d(Next(), 0.5);
                        else if (mod == 2) p[i] = new Vector2d(0.5, 0.5);
                        else p[i] = new Vector2d(Next(), Next());
                    }
                    break;
                }
                case "duplicates":
                    for (int i = 0; i < n; ++i) {
                        double x = (i % 31) == 0 ? -0.0 : (i % 31);
                        double y = (i % 23) == 0 ? -0.0 : ((i * 5) % 23);
                        p[i] = new Vector2d(x, y);
                    }
                    break;
                case "rotated_diagonal": {
                    // Adversarial O(N)-seam strip rotated ~37 degrees: y = 0.75 * x + small perturbation.
                    for (int i = 0; i < n; ++i) {
                        double t = i / (double)n;
                        double x = t * 100.0;
                        double y = 0.75 * x + (Next() - 0.5) * 0.05;
                        p[i] = new Vector2d(x, y);
                    }
                    break;
                }
                case "clustered":
                    for (int i = 0; i < n; ++i) {
                        if (i % 100 < 50) p[i] = new Vector2d(Next(), Next());
                        else {
                            double cx = (i / 100 % 17) / 17.0, cy = (i / 100 % 13) / 13.0;
                            p[i] = new Vector2d(cx + Next() * 1e-6, cy + Next() * 1e-6);
                        }
                    }
                    break;
                case "utm":
                    for (int i = 0; i < n; ++i)
                        p[i] = new Vector2d(500000 + Math.Floor(Next() * 100000) / 100, 5700000 + Math.Floor(Next() * 100000) / 100);
                    break;
                case "tiny": {
                    double scale = Math.Pow(2.0, -500);
                    for (int i = 0; i < n; ++i) p[i] = new Vector2d((1.0 + Next()) * scale, (1.0 + Next()) * scale);
                    break;
                }
                case "huge": {
                    double scale = Math.Pow(2.0, 200);
                    for (int i = 0; i < n; ++i) p[i] = new Vector2d((1.0 + Next()) * scale, (1.0 + Next()) * scale);
                    break;
                }
                default:
                    throw new ArgumentException(kind);
            }
            return p;
        }

        static HashSet<Index3i> CanonicalTriangleSet(TriangulationMesh2 m)
        {
            var set = new HashSet<Index3i>(m.TriangleCount);
            for (int i = 0; i < m.TriangleCount; ++i) {
                var t = m.Triangles[i];
                // Triangles are already rotated to start at smallest vertex id.
                Assert.True(set.Add(t), $"Duplicate triangle {t}");
            }
            return set;
        }

        static void AssertBitIdentical(Triangulation2Result expected, Triangulation2Result actual, string context)
        {
            Assert.Equal(expected.Status, actual.Status);
            Assert.Equal(expected.FailureKind, actual.FailureKind);
            Assert.Equal(expected.FailureDetail, actual.FailureDetail);
            if (expected.Mesh == null) { Assert.Null(actual.Mesh); return; }
            Assert.NotNull(actual.Mesh);
            var em = expected.Mesh;
            var am = actual.Mesh;
            Assert.Equal(em.Vertices.Count, am.Vertices.Count);
            for (int i = 0; i < em.Vertices.Count; ++i) {
                Assert.Equal(BitConverter.DoubleToInt64Bits(em.Vertices[i].x), BitConverter.DoubleToInt64Bits(am.Vertices[i].x));
                Assert.Equal(BitConverter.DoubleToInt64Bits(em.Vertices[i].y), BitConverter.DoubleToInt64Bits(am.Vertices[i].y));
            }
            Assert.Equal(em.InputToVertex.Count, am.InputToVertex.Count);
            for (int i = 0; i < em.InputToVertex.Count; ++i)
                Assert.Equal(em.InputToVertex[i], am.InputToVertex[i]);
            Assert.Equal(em.TriangleCount, am.TriangleCount);
            for (int i = 0; i < em.TriangleCount; ++i) {
                Assert.Equal(em.Triangles[i], am.Triangles[i]);
                Assert.Equal(em.Neighbours[i], am.Neighbours[i]);
            }
        }

        [Fact]
        public void LeafCountFor_FixedByN_IndependentOfThreadCount()
        {
            Assert.Equal(1, DelaunayMesh2.LeafCountFor(0));
            Assert.Equal(1, DelaunayMesh2.LeafCountFor(16383));
            Assert.Equal(4, DelaunayMesh2.LeafCountFor(16384));
            Assert.Equal(4, DelaunayMesh2.LeafCountFor(65535));
            Assert.Equal(8, DelaunayMesh2.LeafCountFor(65536));
            Assert.Equal(8, DelaunayMesh2.LeafCountFor(262143));
            Assert.Equal(16, DelaunayMesh2.LeafCountFor(262144));
            Assert.Equal(16, DelaunayMesh2.LeafCountFor(1_000_000));
        }

        [Theory]
        [InlineData("uniform", 2048)]
        [InlineData("grid", 2025)]
        [InlineData("along_cuts", 2048)]
        [InlineData("duplicates", 2048)]
        [InlineData("rotated_diagonal", 2048)]
        [InlineData("collinear", 2048)]
        public void PartitionAndFlatAssembly_InvariantsHold_AndMatchBetweenSerialAndParallel(string kind, int n)
        {
            var pts = MakeAdversarial(kind, n);
            var vertices = DelaunayMesh2.CopyAndValidateSerial(pts);
            int k = 16;

            var permSer = DelaunayMesh2.PartitionAlternatingCuts(vertices, k, null, out var cutsSer, out var loSer, out var hiSer);
            DelaunayMesh2.FlatLeafAssembly asmSer, asmPar;
            {
                var lr = DelaunayMesh2.BuildLeaves(vertices, permSer, loSer, hiSer, null, default);
                asmSer = DelaunayMesh2.AssembleFlatLeaves(n, permSer, cutsSer, lr, null);
            }

            using (var runner = new DelaunayKernel2.ParallelRunner(4)) {
                var permPar = DelaunayMesh2.PartitionAlternatingCuts(vertices, k, runner, out var cutsPar, out var loPar, out var hiPar);
                Assert.Equal(permSer, permPar);
                Assert.Equal(cutsSer.Length, cutsPar.Length);
                for (int i = 0; i < cutsSer.Length; ++i) {
                    Assert.Equal(cutsSer[i].AxisX, cutsPar[i].AxisX);
                    Assert.Equal(cutsSer[i].Lo, cutsPar[i].Lo);
                    Assert.Equal(cutsSer[i].Mid, cutsPar[i].Mid);
                    Assert.Equal(cutsSer[i].Hi, cutsPar[i].Hi);
                    Assert.Equal(cutsSer[i].SplitInputIndex, cutsPar[i].SplitInputIndex);
                }
                var lrPar = DelaunayMesh2.BuildLeaves(vertices, permPar, loPar, hiPar, runner, default);
                asmPar = DelaunayMesh2.AssembleFlatLeaves(n, permPar, cutsPar, lrPar, runner);
            }

            // Every input index appears once across the K leaves, and alternating x/y cut ordering holds (ties by input index).
            var seen = new bool[n];
            for (int i = 0; i < n; ++i) {
                Assert.InRange(permSer[i], 0, n - 1);
                Assert.False(seen[permSer[i]]);
                seen[permSer[i]] = true;
            }
            for (int level = 0, idx = 0; (1 << level) < k; ++level) {
                bool expectedAxisX = (level & 1) == 0;
                for (int node = 0; node < (1 << level); ++node, ++idx) {
                    var c = cutsSer[idx];
                    Assert.Equal(expectedAxisX, c.AxisX);
                    double pivotCoord = c.AxisX ? vertices[c.SplitInputIndex].x : vertices[c.SplitInputIndex].y;
                    for (int i = c.Lo; i < c.Mid; ++i) {
                        int a = permSer[i];
                        double va = c.AxisX ? vertices[a].x : vertices[a].y;
                        Assert.True(va < pivotCoord || (va == pivotCoord && a < c.SplitInputIndex));
                    }
                    for (int i = c.Mid; i < c.Hi; ++i) {
                        int a = permSer[i];
                        double va = c.AxisX ? vertices[a].x : vertices[a].y;
                        Assert.True(va > pivotCoord || (va == pivotCoord && a >= c.SplitInputIndex));
                    }
                }
            }

            // Flat assembly invariants: identical V/H between serial and parallel, valid global vertex ids & twin symmetry.
            Assert.Equal(asmSer.TotalSlots, asmPar.TotalSlots);
            Assert.Equal(asmSer.V, asmPar.V);
            Assert.Equal(asmSer.H, asmPar.H);
            for (int e = 0; e < 3 * asmSer.TotalSlots; ++e) {
                Assert.InRange(asmSer.V[e], 0, asmSer.Infinite);
                int f = asmSer.H[e];
                Assert.InRange(f, 0, 3 * asmSer.TotalSlots - 1);
                Assert.Equal(e, asmSer.H[f]);
            }
        }

        [Theory]
        [InlineData("uniform")]
        [InlineData("grid")]
        [InlineData("collinear")]
        [InlineData("along_cuts")]
        [InlineData("duplicates")]
        [InlineData("rotated_diagonal")]
        [InlineData("clustered")]
        [InlineData("utm")]
        [InlineData("tiny")]
        [InlineData("huge")]
        public void Oracle_CanonicalTriangleSet_AndDeterminism_AcrossAdversarialInputs(string kind)
        {
            int n = kind == "grid" ? 2025 : 2048;
            var pts = MakeAdversarial(kind, n);

            var oracle = new DelaunayMesh2 { MaxThreads = 1, DivideAndConquer = false }.Compute(pts);
            var dcSerial = new DelaunayMesh2 { MaxThreads = 1, ParallelMinPoints = 512, DivideAndConquer = true }.Compute(pts);
            Assert.True(DelaunayMesh2.LastComputeUsedDivideAndConquerOnThisThread);

            Assert.Equal(oracle.Status, dcSerial.Status);
            if (oracle.Status == Triangulation2Status.Success) {
                Assert.True(dcSerial.Mesh.IsValid(out string why), $"{kind}: {why}");
                Assert.Equal(CanonicalTriangleSet(oracle.Mesh), CanonicalTriangleSet(dcSerial.Mesh));
            }
            AssertBitIdentical(oracle, dcSerial, $"{kind}-oracle");

            foreach (int threads in new[] { 0, 2, 4, 8 }) {
                var dcPar = new DelaunayMesh2 { MaxThreads = threads, ParallelMinPoints = 512, DivideAndConquer = true }.Compute(pts);
                AssertBitIdentical(dcSerial, dcPar, $"{kind}-t{threads}");
            }

            // Repeated run determinism
            var dcRepeat = new DelaunayMesh2 { MaxThreads = 4, ParallelMinPoints = 512, DivideAndConquer = true }.Compute(pts);
            AssertBitIdentical(dcSerial, dcRepeat, $"{kind}-repeat");
        }

        [Fact]
        public void AdversarialRotatedDiagonal_MeetsTimeAndWorkBound()
        {
            int n = 16384;
            var pts = MakeAdversarial("rotated_diagonal", n);
            // Warm-up JIT
            _ = new DelaunayMesh2 { MaxThreads = 2, ParallelMinPoints = 16384, DivideAndConquer = true }.Compute(pts);

            var sw = Stopwatch.StartNew();
            var res = new DelaunayMesh2 { MaxThreads = 2, ParallelMinPoints = 16384, DivideAndConquer = true }.Compute(pts);
            sw.Stop();

            Assert.Equal(Triangulation2Status.Success, res.Status);
            Assert.True(res.Mesh.IsValid(out string why), why);
            Assert.True(sw.Elapsed.TotalMilliseconds < 3000.0, $"Rotated diagonal {n} took {sw.Elapsed.TotalMilliseconds:F1} ms");
            Assert.InRange(res.Mesh.TriangleCount, n - 2, 2 * n - 2);
        }

        [Fact]
        public void Determinism_OrderAdversary_AndReuse_MatchSerial()
        {
            var a = MakeAdversarial("along_cuts", 2048);
            var b = MakeAdversarial("grid", 2025);
            var serA = new DelaunayMesh2 { MaxThreads = 1, ParallelMinPoints = 512, DivideAndConquer = true }.Compute(a);

            bool prevSerial = gParallel.SerialOnThisThread;
            int prevOrder = gParallel.SerialOrderOnThisThread;
            try {
                gParallel.SerialOnThisThread = true;
                foreach (int seed in new[] { -1, 0, 1, 7 }) {
                    gParallel.SerialOrderOnThisThread = seed;
                    var adv = new DelaunayMesh2 { MaxThreads = 4, ParallelMinPoints = 512, DivideAndConquer = true }.Compute(a);
                    AssertBitIdentical(serA, adv, $"OrderAdversary-{seed}");
                }
            } finally {
                gParallel.SerialOnThisThread = prevSerial;
                gParallel.SerialOrderOnThisThread = prevOrder;
            }

            var reused = new DelaunayMesh2 { MaxThreads = 2, ParallelMinPoints = 512, DivideAndConquer = true };
            var r1 = reused.Compute(a);
            _ = reused.Compute(b);
            var r2 = reused.Compute(a);
            AssertBitIdentical(serA, r1, "reuse-1");
            AssertBitIdentical(serA, r2, "reuse-2");
        }

        [Fact]
        public void SimilarityAll2D_AndPowerOfTwo2k_OptionCMatchSerial()
        {
            var basePts = MakeAdversarial("uniform", 1024).Select(p =>
                new Vector2d(Math.Floor(p.x * (1 << 20)), Math.Floor(p.y * (1 << 20)))).ToArray();
            var baseDc = new DelaunayMesh2 { MaxThreads = 4, ParallelMinPoints = 256, DivideAndConquer = true }.Compute(basePts);
            Assert.Equal(Triangulation2Status.Success, baseDc.Status);
            Assert.True(baseDc.Mesh.IsValid(out string whyBase), whyBase);

            foreach (var sim in Similarity.All2D()) {
                var e = sim.Rotation * Vector3d.AxisX;
                double cos = e.x, sin = e.y;
                var transformed = new Vector2d[basePts.Length];
                for (int i = 0; i < basePts.Length; ++i) {
                    transformed[i] = new Vector2d(
                        sim.Scale * (cos * basePts[i].x - sin * basePts[i].y) + sim.Translation.x,
                        sim.Scale * (sin * basePts[i].x + cos * basePts[i].y) + sim.Translation.y);
                }

                var ser = new DelaunayMesh2 { MaxThreads = 1, ParallelMinPoints = 256, DivideAndConquer = true }.Compute(transformed);
                var par = new DelaunayMesh2 { MaxThreads = 4, ParallelMinPoints = 256, DivideAndConquer = true }.Compute(transformed);
                Assert.Equal(Triangulation2Status.Success, par.Status);
                Assert.True(par.Mesh.IsValid(out string why), sim.Name + ": " + why);
                AssertBitIdentical(ser, par, "sim-" + sim.Name);
                if (sim.IsExact) {
                    Assert.Equal(baseDc.Mesh.Triangles, par.Mesh.Triangles);
                    Assert.Equal(baseDc.Mesh.Neighbours, par.Mesh.Neighbours);
                }
            }

            foreach (int exp in new[] { -1054, 200 }) {
                double scale = Math.Pow(2.0, exp);
                var scaled = basePts.Select(v => new Vector2d(v.x * scale, v.y * scale)).ToArray();
                var ser = new DelaunayMesh2 { MaxThreads = 1, ParallelMinPoints = 256, DivideAndConquer = true }.Compute(scaled);
                var par = new DelaunayMesh2 { MaxThreads = 4, ParallelMinPoints = 256, DivideAndConquer = true }.Compute(scaled);
                Assert.Equal(Triangulation2Status.Success, par.Status);
                Assert.True(par.Mesh.IsValid(out string why), $"2^{exp}: {why}");
                AssertBitIdentical(ser, par, $"exp-2^{exp}");
                Assert.Equal(baseDc.Mesh.Triangles, par.Mesh.Triangles);
                Assert.Equal(baseDc.Mesh.Neighbours, par.Mesh.Neighbours);
            }
        }
    }
}
