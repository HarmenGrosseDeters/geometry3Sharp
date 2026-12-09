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

        [Fact]
        public void DefaultPath_SwitchesAt16384_AndTryLocateAtSharedEdgeIsValid()
        {
            var belowPts = MakeAdversarial("uniform", 16383);
            var belowDefault = new DelaunayMesh2 { MaxThreads = 2 }.Compute(belowPts);
            Assert.False(DelaunayMesh2.LastComputeUsedDivideAndConquerOnThisThread);
            var belowOld = new DelaunayMesh2 { MaxThreads = 2, DivideAndConquer = false }.Compute(belowPts);
            AssertBitIdentical(belowOld, belowDefault, "below-16384-unchanged");

            var atPts = MakeAdversarial("grid", 16384);
            var atSer = new DelaunayMesh2 { MaxThreads = 1 }.Compute(atPts);
            Assert.True(DelaunayMesh2.LastComputeUsedDivideAndConquerOnThisThread);
            var atPar = new DelaunayMesh2 { MaxThreads = 4 }.Compute(atPts);
            Assert.True(DelaunayMesh2.LastComputeUsedDivideAndConquerOnThisThread);
            AssertBitIdentical(atSer, atPar, "at-16384-serial-eq-parallel");

            var atOld = new DelaunayMesh2 { MaxThreads = 1, DivideAndConquer = false }.Compute(atPts);
            AssertOracleContract(atOld, atSer, "at-16384-oracle");

            // TryLocate on a shared interior grid edge (x = 64, y = 64.5) must return a valid incident triangle.
            var query = new Vector2d(64.0, 64.5);
            Assert.True(atSer.Mesh.TryLocate(query, out int tid));
            Assert.InRange(tid, 0, atSer.Mesh.TriangleCount - 1);
            var tri = atSer.Mesh.Triangles[tid];
            var pa = atSer.Mesh.Vertices[tri.a];
            var pb = atSer.Mesh.Vertices[tri.b];
            var pc = atSer.Mesh.Vertices[tri.c];
            Assert.True(ExactPredicates.Orient2d(pa, pb, query) >= 0);
            Assert.True(ExactPredicates.Orient2d(pb, pc, query) >= 0);
            Assert.True(ExactPredicates.Orient2d(pc, pa, query) >= 0);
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
                    for (int i = c.Lo; i < c.Mid; ++i)
                        Assert.True(DelaunayMesh2.LessCut(vertices, permSer[i], c.SplitInputIndex, c.AxisX));
                    for (int i = c.Mid; i < c.Hi; ++i)
                        Assert.True(permSer[i] == c.SplitInputIndex || DelaunayMesh2.LessCut(vertices, c.SplitInputIndex, permSer[i], c.AxisX));
                }
            }

            // Flat assembly invariants: identical V/H between serial and parallel, valid global vertex ids & twin symmetry on live slots.
            Assert.Equal(asmSer.TotalSlots, asmPar.TotalSlots);
            Assert.Equal(asmSer.V, asmPar.V);
            Assert.Equal(asmSer.H, asmPar.H);
            for (int s = 0; s < asmSer.TotalSlots; ++s) {
                if (asmSer.V[3 * s] < 0) continue;
                for (int j = 0; j < 3; ++j) {
                    int e = 3 * s + j;
                    Assert.InRange(asmSer.V[e], 0, asmSer.Infinite);
                    int f = asmSer.H[e];
                    Assert.InRange(f, 0, 3 * asmSer.TotalSlots - 1);
                    Assert.Equal(e, asmSer.H[f]);
                }
            }
        }

        static void AssertOracleContract(Triangulation2Result oracle, Triangulation2Result dc, string context)
        {
            Assert.Equal(oracle.Status, dc.Status);
            Assert.Equal(oracle.FailureKind, dc.FailureKind);
            if (oracle.Mesh == null) { Assert.Null(dc.Mesh); return; }
            Assert.NotNull(dc.Mesh);
            var om = oracle.Mesh;
            var dm = dc.Mesh;
            Assert.Equal(om.Vertices.Count, dm.Vertices.Count);
            for (int i = 0; i < om.Vertices.Count; ++i) {
                Assert.Equal(BitConverter.DoubleToInt64Bits(om.Vertices[i].x), BitConverter.DoubleToInt64Bits(dm.Vertices[i].x));
                Assert.Equal(BitConverter.DoubleToInt64Bits(om.Vertices[i].y), BitConverter.DoubleToInt64Bits(dm.Vertices[i].y));
            }
            Assert.Equal(om.InputToVertex.Count, dm.InputToVertex.Count);
            for (int i = 0; i < om.InputToVertex.Count; ++i)
                Assert.Equal(om.InputToVertex[i], dm.InputToVertex[i]);
            if (oracle.Status == Triangulation2Status.Success) {
                Assert.True(dm.IsValid(out string why), $"{context}: {why}");
                Assert.Equal(CanonicalTriangleSet(om), CanonicalTriangleSet(dm));
            } else {
                Assert.Equal(0, dm.TriangleCount);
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

            AssertOracleContract(oracle, dcSerial, kind);

            foreach (int threads in new[] { 0, 2, 4, 8 }) {
                var dcPar = new DelaunayMesh2 { MaxThreads = threads, ParallelMinPoints = 512, DivideAndConquer = true }.Compute(pts);
                AssertBitIdentical(dcSerial, dcPar, $"{kind}-t{threads}");
            }

            // Repeated run determinism
            var dcRepeat = new DelaunayMesh2 { MaxThreads = 4, ParallelMinPoints = 512, DivideAndConquer = true }.Compute(pts);
            AssertBitIdentical(dcSerial, dcRepeat, $"{kind}-repeat");
        }

        [Fact]
        public void Degenerate_CocircularGrid_MergesViaZipperWithoutFallback_AndMatchesOracle()
        {
            var pts = MakeAdversarial("grid", 2025);
            var oracle = new DelaunayMesh2 { MaxThreads = 1, DivideAndConquer = false }.Compute(pts);
            var dc = new DelaunayMesh2 { MaxThreads = 4, ParallelMinPoints = 512, DivideAndConquer = true }.Compute(pts);
            Assert.Equal(0, DelaunayMesh2.LastDivideAndConquerSeamFallbackCountOnThisThread);
            Assert.Equal(0, DelaunayMesh2.LastDivideAndConquerDegenerateFallbackCountOnThisThread);
            AssertOracleContract(oracle, dc, "grid-no-fallback");
        }

        [Fact]
        public void Degenerate_CocircularSeamTie_BreaksDeterministicallyByGlobalVertexIndex()
        {
            // Two leaves separated by vertical x-cut at x = 0.5:
            // Left leaf: (-1, 0.5), (0, 0), (0, 1) -> indices 0, 1, 2
            // Right leaf: (1, 0), (1, 1), (2, 0.5) -> indices 3, 4, 5
            // Across the seam, (0,0)-(1,0) is lower tangent; lCand = (0,1) [idx 2] and rCand = (1,1) [idx 4]
            // are cocircular with (0,0) and (1,0) (InCircle == 0). The tie rule picks lCand < rCand (2 < 4),
            // emitting triangle (1, 3, 2) [i.e. (0,0)-(1,0)-(0,1)] BEFORE CanonicalizeTies runs.
            var pts = new[] {
                new Vector2d(-1, 0.5), // 0
                new Vector2d(0, 0),    // 1
                new Vector2d(0, 1),    // 2 (lCand)
                new Vector2d(1, 0),    // 3
                new Vector2d(1, 1),    // 4 (rCand)
                new Vector2d(2, 0.5),  // 5
            };
            var verts = DelaunayMesh2.CopyAndValidateSerial(pts);
            var perm = DelaunayMesh2.PartitionAlternatingCuts(verts, 2, null, out var cuts, out var lo, out var hi);
            var leaves = DelaunayMesh2.BuildLeaves(verts, perm, lo, hi, null, default);
            var asm = DelaunayMesh2.AssembleFlatLeaves(verts.Length, perm, cuts, leaves, null);
            var kernel = DelaunayMesh2.MergeTree(verts, asm, null, default, out bool hasArea);
            Assert.True(hasArea);
            Assert.Equal(0, DelaunayMesh2.LastDivideAndConquerSeamFallbackCountOnThisThread);
            Assert.Equal(0, DelaunayMesh2.LastDivideAndConquerDegenerateFallbackCountOnThisThread);

            // Inspect raw pre-canonicalization triangles: (1, 3, 2) must be present (diagonal 2-3), not (1, 3, 4) (diagonal 1-4).
            bool hasLeftPick = false, hasRightPick = false;
            for (int t = 0; t < kernel.TriangleSlots; ++t) {
                int a = kernel.V[3 * t], b = kernel.V[3 * t + 1], c = kernel.V[3 * t + 2];
                if (a == kernel.Infinite || b == kernel.Infinite || c == kernel.Infinite) continue;
                var tri = new[] { a, b, c };
                Array.Sort(tri);
                if (tri[0] == 1 && tri[1] == 2 && tri[2] == 3) hasLeftPick = true;
                if (tri[0] == 1 && tri[1] == 3 && tri[2] == 4) hasRightPick = true;
            }
            Assert.True(hasLeftPick, "Expected lCand (2) < rCand (4) tie-break triangle (1,2,3) before CanonicalizeTies.");
            Assert.False(hasRightPick, "Did not expect rCand (4) tie-break triangle (1,3,4).");

            // Publishing must still match serial oracle after CanonicalizeTies.
            var pub = DelaunayMesh2.Publish(kernel, verts, hasArea, null, null);
            var oracle = new DelaunayMesh2 { MaxThreads = 1, DivideAndConquer = false }.Compute(pts);
            AssertOracleContract(oracle, pub, "cocircular-tie");
        }

        [Fact]
        public void Degenerate_InnerHullDegree2Ear_SpurPrunesCleanly()
        {
            // Case A (rightChain ear): right leaf = {(0.5, 6), (1, 0), (2, 1), (20, 0)} has degree-2 ear (0.5, 6)
            // in triangle ((0.5,6), (1,0), (2,1)). With curL = (0, 5), curR = (1, 0), InCircle(curL, curR, (0.5,6), (2,1)) > 0
            // forces pruning the ear triangle and creating a two-sided spur on rightChain.
            var rightEar = new[] {
                new Vector2d(-10.0, 6.0),
                new Vector2d(-5.0, 8.0),
                new Vector2d(-1.0, 9.0),
                new Vector2d(0.0, 5.0),
                new Vector2d(0.5, 6.0),   // degree-2 ear on right leaf's inner hull
                new Vector2d(1.0, 0.0),
                new Vector2d(2.0, 1.0),
                new Vector2d(20.0, 0.0),
            };
            // Case B (leftChain ear): x-mirror of Case A, exercising the two-sided spur path on leftChain.
            var leftEar = new[] {
                new Vector2d(-20.0, 0.0),
                new Vector2d(-2.0, 1.0),
                new Vector2d(-1.0, 0.0),
                new Vector2d(-0.5, 6.0),  // degree-2 ear on left leaf's inner hull
                new Vector2d(0.0, 5.0),
                new Vector2d(1.0, 9.0),
                new Vector2d(5.0, 8.0),
                new Vector2d(10.0, 6.0),
            };

            foreach (var (name, pts) in new[] { ("left-ear", leftEar), ("right-ear", rightEar) }) {
                var verts = DelaunayMesh2.CopyAndValidateSerial(pts);
                var perm = DelaunayMesh2.PartitionAlternatingCuts(verts, 2, null, out var cuts, out var lo, out var hi);
                var leaves = DelaunayMesh2.BuildLeaves(verts, perm, lo, hi, null, default);
                var asm = DelaunayMesh2.AssembleFlatLeaves(verts.Length, perm, cuts, leaves, null);
                var kernel = DelaunayMesh2.MergeTree(verts, asm, null, default, out bool hasArea);
                Assert.True(hasArea);
                Assert.Equal(0, DelaunayMesh2.LastDivideAndConquerSeamFallbackCountOnThisThread);
                Assert.Equal(0, DelaunayMesh2.LastDivideAndConquerDegenerateFallbackCountOnThisThread);

                var pub = DelaunayMesh2.Publish(kernel, verts, hasArea, null, null);
                var oracle = new DelaunayMesh2 { MaxThreads = 1, DivideAndConquer = false }.Compute(pts);
                AssertOracleContract(oracle, pub, name);
            }
        }

        [Fact]
        public void Degenerate_CollinearOnAndAlongCut_MatchesOracle()
        {
            // Points densely placed on the vertical x = 0 cut line plus a few points strictly left and right.
            var pts = new List<Vector2d>();
            for (int i = 0; i < 60; ++i) pts.Add(new Vector2d(0.0, i));
            for (int i = 0; i < 30; ++i) pts.Add(new Vector2d(-1.0 - (i % 5), i * 2.0 + 0.5));
            for (int i = 0; i < 30; ++i) pts.Add(new Vector2d(1.0 + (i % 5), i * 2.0 + 0.25));
            var arr = pts.ToArray();

            var oracle = new DelaunayMesh2 { MaxThreads = 1, DivideAndConquer = false }.Compute(arr);
            var dcSer = new DelaunayMesh2 { MaxThreads = 1, ParallelMinPoints = 16, DivideAndConquer = true }.Compute(arr);
            var dcPar = new DelaunayMesh2 { MaxThreads = 4, ParallelMinPoints = 16, DivideAndConquer = true }.Compute(arr);
            AssertOracleContract(oracle, dcSer, "collinear-on-cut");
            AssertBitIdentical(dcSer, dcPar, "collinear-on-cut-par");
        }

        [Fact]
        public void Degenerate_TinyAndCollinearLeaves_MatchesOracle()
        {
            // Case 1: N = 8 with K = 4 -> every leaf has only 2 points (< 3, HasArea == false).
            var tiny = new[] {
                new Vector2d(0, 0), new Vector2d(4, 0), new Vector2d(4, 4), new Vector2d(0, 4),
                new Vector2d(1, 1), new Vector2d(3, 1), new Vector2d(3, 3), new Vector2d(1, 3)
            };
            var oracleTiny = new DelaunayMesh2 { MaxThreads = 1, DivideAndConquer = false }.Compute(tiny);
            var dcTiny = new DelaunayMesh2 { MaxThreads = 4, ParallelMinPoints = 4, DivideAndConquer = true }.Compute(tiny);
            Assert.True(DelaunayMesh2.LastDivideAndConquerDegenerateFallbackCountOnThisThread > 0);
            AssertOracleContract(oracleTiny, dcTiny, "tiny-leaves");

            // Case 2: Left half is purely collinear (x = 0), right half is 2D -> one leaf has HasArea == false, sibling has HasArea == true.
            var halfCollinear = new List<Vector2d>();
            for (int i = 0; i < 16; ++i) halfCollinear.Add(new Vector2d(0.0, i));
            for (int i = 0; i < 16; ++i) halfCollinear.Add(new Vector2d(1.0 + (i % 4), (i / 4) * 4.0 + (i % 3) * 0.3));
            var hcArr = halfCollinear.ToArray();
            var oracleHc = new DelaunayMesh2 { MaxThreads = 1, DivideAndConquer = false }.Compute(hcArr);
            var dcHc = new DelaunayMesh2 { MaxThreads = 4, ParallelMinPoints = 8, DivideAndConquer = true }.Compute(hcArr);
            Assert.True(DelaunayMesh2.LastDivideAndConquerDegenerateFallbackCountOnThisThread > 0);
            AssertOracleContract(oracleHc, dcHc, "half-collinear");
        }

        [Fact]
        public void Degenerate_DuplicatesAcrossCut_MapsToFirstInputIndex()
        {
            // Place 10 identical copies of (5, 5) right at the median x-cut so they straddle left and right leaves.
            var pts = new List<Vector2d>();
            for (int i = 0; i < 20; ++i) pts.Add(new Vector2d(i % 4, (i / 4) * 2.0 + 0.1 * (i % 3)));
            for (int i = 0; i < 10; ++i) pts.Add(new Vector2d(5.0, 5.0)); // indices 20..29 -> must all map to 20
            for (int i = 0; i < 20; ++i) pts.Add(new Vector2d(7.0 + (i % 4), (i / 4) * 2.0 + 0.2 * (i % 3)));
            var arr = pts.ToArray();

            var oracle = new DelaunayMesh2 { MaxThreads = 1, DivideAndConquer = false }.Compute(arr);
            var dcSer = new DelaunayMesh2 { MaxThreads = 1, ParallelMinPoints = 16, DivideAndConquer = true }.Compute(arr);
            var dcPar = new DelaunayMesh2 { MaxThreads = 4, ParallelMinPoints = 16, DivideAndConquer = true }.Compute(arr);
            Assert.True(DelaunayMesh2.LastDivideAndConquerDegenerateFallbackCountOnThisThread > 0);
            AssertOracleContract(oracle, dcSer, "dup-across-cut");
            AssertBitIdentical(dcSer, dcPar, "dup-across-cut-par");
            for (int i = 20; i < 30; ++i) Assert.Equal(20, dcSer.Mesh.InputToVertex[i]);
        }

        [Fact]
        public void WorstCaseGuard_AdversarialSeamStrip_TriggersDeterministicFallback()
        {
            // Two tall parallel columns at x = 0 and x = 1 with slightly jittered y so the vertical median cut
            // separates the entire left column from the entire right column, forcing a Theta(N) seam of ~2048 steps
            // which exceeds SeamWorkLimit(2048) = 368 and triggers the deterministic worst-case fallback.
            int half = 1024;
            var pts = new Vector2d[2 * half];
            for (int i = 0; i < half; ++i) {
                pts[2 * i] = new Vector2d(0.0 + (i & 1) * 1e-4, i);
                pts[2 * i + 1] = new Vector2d(1.0 + (i & 1) * 1e-4, i + 0.37);
            }

            var oracle = new DelaunayMesh2 { MaxThreads = 1, DivideAndConquer = false }.Compute(pts);
            var dcSer = new DelaunayMesh2 { MaxThreads = 1, ParallelMinPoints = 512, DivideAndConquer = true }.Compute(pts);
            int fbSer = DelaunayMesh2.LastDivideAndConquerSeamFallbackCountOnThisThread;
            var dcPar = new DelaunayMesh2 { MaxThreads = 4, ParallelMinPoints = 512, DivideAndConquer = true }.Compute(pts);
            int fbPar = DelaunayMesh2.LastDivideAndConquerSeamFallbackCountOnThisThread;

            Assert.True(fbSer > 0, $"Expected worst-case seam guard to fire on Theta(N) vertical strip, got {fbSer}.");
            Assert.Equal(fbSer, fbPar);
            AssertOracleContract(oracle, dcSer, "vertical-seam-strip");
            AssertBitIdentical(dcSer, dcPar, "vertical-seam-strip-par");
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
            var baseSet = CanonicalTriangleSet(baseDc.Mesh);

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
                if (sim.IsExact)
                    Assert.Equal(baseSet, CanonicalTriangleSet(par.Mesh));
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
