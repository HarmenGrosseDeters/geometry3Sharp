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
            var atOld = new DelaunayMesh2 { MaxThreads = 1, DivideAndConquer = false }.Compute(atPts);
            // Option (a): from 16,384 points up, 1T uses the same D&C path as parallel runs so output never depends on thread count.
            var atSer = new DelaunayMesh2 { MaxThreads = 1 }.Compute(atPts);
            Assert.True(DelaunayMesh2.LastComputeUsedDivideAndConquerOnThisThread);
            var atDefault = new DelaunayMesh2 { MaxThreads = 0 }.Compute(atPts);
            var atT2 = new DelaunayMesh2 { MaxThreads = 2 }.Compute(atPts);
            var atPar = new DelaunayMesh2 { MaxThreads = 4 }.Compute(atPts);
            Assert.True(DelaunayMesh2.LastComputeUsedDivideAndConquerOnThisThread);
            AssertBitIdentical(atSer, atDefault, "at-16384-1T-eq-0T");
            AssertBitIdentical(atSer, atT2, "at-16384-1T-eq-2T");
            AssertBitIdentical(atSer, atPar, "at-16384-1T-eq-4T");
            AssertOracleContract(atOld, atSer, "at-16384-oracle");

            // TryLocate on a shared interior grid edge (x = 64, y = 64.5) must return a valid incident triangle.
            var query = new Vector2d(64.0, 64.5);
            Assert.True(atPar.Mesh.TryLocate(query, out int tid));
            Assert.InRange(tid, 0, atPar.Mesh.TriangleCount - 1);
            var tri = atPar.Mesh.Triangles[tid];
            var pa = atPar.Mesh.Vertices[tri.a];
            var pb = atPar.Mesh.Vertices[tri.b];
            var pc = atPar.Mesh.Vertices[tri.c];
            Assert.True(ExactPredicates.Orient2d(pa, pb, query) >= 0);
            Assert.True(ExactPredicates.Orient2d(pb, pc, query) >= 0);
            Assert.True(ExactPredicates.Orient2d(pc, pa, query) >= 0);
        }

        static (ulong triSetHash, ulong inputToVertexHash) SortedTriSetAndInputHash(TriangulationMesh2 m)
        {
            const ulong Offset = 14695981039346656037UL;
            const ulong Prime = 1099511628211UL;
            var sorted = new Index3i[m.TriangleCount];
            for (int i = 0; i < m.TriangleCount; ++i) sorted[i] = m.Triangles[i];
            Array.Sort(sorted, (x, y) => {
                int c = x.a.CompareTo(y.a); if (c != 0) return c;
                c = x.b.CompareTo(y.b); if (c != 0) return c;
                return x.c.CompareTo(y.c);
            });
            ulong th = Offset;
            foreach (var t in sorted) {
                th ^= (ulong)(uint)t.a; th *= Prime;
                th ^= (ulong)(uint)t.b; th *= Prime;
                th ^= (ulong)(uint)t.c; th *= Prime;
            }
            ulong ih = Offset;
            for (int i = 0; i < m.InputToVertex.Count; ++i) {
                ih ^= (ulong)(uint)m.InputToVertex[i];
                ih *= Prime;
            }
            return (th, ih);
        }

        [Theory]
        [InlineData("uniform", 16384, 11811938709878973503UL, 13849189828036846373UL)]
        [InlineData("grid", 16384, 7214845502354500482UL, 13849189828036846373UL)]
        [InlineData("duplicates", 16384, 3276255299246402374UL, 2023348398689727602UL)]
        [InlineData("along_cuts", 16384, 6402923043016632254UL, 17514679815179948005UL)]
        public void MasterPinned_SortedTriangleSet_AndInputToVertex_MatchAt16384(string kind, int n, ulong expectedTriHash, ulong expectedInputHash)
        {
            var pts = MakeAdversarial(kind, n);
            var res = new DelaunayMesh2 { MaxThreads = 4 }.Compute(pts);
            Assert.True(DelaunayMesh2.LastComputeUsedDivideAndConquerOnThisThread);
            Assert.Equal(Triangulation2Status.Success, res.Status);
            Assert.True(res.Mesh.IsValid(out string why), why);
            var (th, ih) = SortedTriSetAndInputHash(res.Mesh);
            Assert.Equal(expectedTriHash, th);
            Assert.Equal(expectedInputHash, ih);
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

            var itemsSer = DelaunayMesh2.PartitionAlternatingCutsPacked(vertices, k, null, out var cutsSer, out var loSer, out var hiSer);
            var permSer = new int[n];
            for (int i = 0; i < n; ++i) permSer[i] = itemsSer[i].Idx;
            DelaunayMesh2.FlatLeafAssembly asmSer = DelaunayMesh2.BuildAndAssembleFlatLeaves(itemsSer, cutsSer, loSer, hiSer, null, default);
            DelaunayMesh2.FlatLeafAssembly asmPar;

            using (var runner = new DelaunayKernel2.ParallelRunner(4)) {
                var itemsPar = DelaunayMesh2.PartitionAlternatingCutsPacked(vertices, k, runner, out var cutsPar, out var loPar, out var hiPar);
                var permPar = new int[n];
                for (int i = 0; i < n; ++i) permPar[i] = itemsPar[i].Idx;
                Assert.Equal(permSer, permPar);
                Assert.Equal(cutsSer.Length, cutsPar.Length);
                for (int i = 0; i < cutsSer.Length; ++i) {
                    Assert.Equal(cutsSer[i].AxisX, cutsPar[i].AxisX);
                    Assert.Equal(cutsSer[i].Lo, cutsPar[i].Lo);
                    Assert.Equal(cutsSer[i].Mid, cutsPar[i].Mid);
                    Assert.Equal(cutsSer[i].Hi, cutsPar[i].Hi);
                    Assert.Equal(cutsSer[i].SplitInputIndex, cutsPar[i].SplitInputIndex);
                }
                asmPar = DelaunayMesh2.BuildAndAssembleFlatLeaves(itemsPar, cutsPar, loPar, hiPar, runner, default);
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
            var items = DelaunayMesh2.PartitionAlternatingCutsPacked(verts, 2, null, out var cuts, out var lo, out var hi);
            var asm = DelaunayMesh2.BuildAndAssembleFlatLeaves(items, cuts, lo, hi, null, default);
            var kernel = DelaunayMesh2.MergeTree(asm, null, default, out bool hasArea);
            Assert.True(hasArea);
            Assert.Equal(0, DelaunayMesh2.LastDivideAndConquerSeamFallbackCountOnThisThread);
            Assert.Equal(0, DelaunayMesh2.LastDivideAndConquerDegenerateFallbackCountOnThisThread);

            // Inspect raw pre-canonicalization triangles: (1, 3, 2) must be present (diagonal 2-3), not (1, 3, 4) (diagonal 1-4).
            bool hasLeftPick = false, hasRightPick = false;
            for (int t = 0; t < kernel.TriangleSlots; ++t) {
                int a = kernel.V[3 * t], b = kernel.V[3 * t + 1], c = kernel.V[3 * t + 2];
                if (a == kernel.Infinite || b == kernel.Infinite || c == kernel.Infinite) continue;
                var tri = new[] { kernel.Representative[a], kernel.Representative[b], kernel.Representative[c] };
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
                var items = DelaunayMesh2.PartitionAlternatingCutsPacked(verts, 2, null, out var cuts, out var lo, out var hi);
                var asm = DelaunayMesh2.BuildAndAssembleFlatLeaves(items, cuts, lo, hi, null, default);
                var kernel = DelaunayMesh2.MergeTree(asm, null, default, out bool hasArea);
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
            // Case 1: N = 8 with K = 4 -> every leaf has only 2 points (< 3, HasArea == false), merged via sorted chains.
            var tiny = new[] {
                new Vector2d(0, 0), new Vector2d(4, 0), new Vector2d(4, 4), new Vector2d(0, 4),
                new Vector2d(1, 1), new Vector2d(3, 1), new Vector2d(3, 3), new Vector2d(1, 3)
            };
            var oracleTiny = new DelaunayMesh2 { MaxThreads = 1, DivideAndConquer = false }.Compute(tiny);
            var dcTiny1 = new DelaunayMesh2 { MaxThreads = 1, ParallelMinPoints = 4, DivideAndConquer = true }.Compute(tiny);
            Assert.Equal(0, DelaunayMesh2.LastDivideAndConquerSeamFallbackCountOnThisThread);
            Assert.Equal(0, DelaunayMesh2.LastDivideAndConquerDegenerateFallbackCountOnThisThread);
            var dcTiny = new DelaunayMesh2 { MaxThreads = 4, ParallelMinPoints = 4, DivideAndConquer = true }.Compute(tiny);
            Assert.Equal(0, DelaunayMesh2.LastDivideAndConquerSeamFallbackCountOnThisThread);
            Assert.Equal(0, DelaunayMesh2.LastDivideAndConquerDegenerateFallbackCountOnThisThread);
            AssertBitIdentical(dcTiny1, dcTiny, "tiny-1T-eq-4T");
            AssertOracleContract(oracleTiny, dcTiny, "tiny-leaves");

            // Case 2: Left half is purely collinear (x = 0), right half is 2D -> one side HasArea == false, sibling HasArea == true.
            var halfCollinear = new List<Vector2d>();
            for (int i = 0; i < 16; ++i) halfCollinear.Add(new Vector2d(0.0, i));
            for (int i = 0; i < 16; ++i) halfCollinear.Add(new Vector2d(1.0 + (i % 4), (i / 4) * 4.0 + (i % 3) * 0.3));
            var hcArr = halfCollinear.ToArray();
            var oracleHc = new DelaunayMesh2 { MaxThreads = 1, DivideAndConquer = false }.Compute(hcArr);
            var dcHc1 = new DelaunayMesh2 { MaxThreads = 1, ParallelMinPoints = 8, DivideAndConquer = true }.Compute(hcArr);
            Assert.Equal(0, DelaunayMesh2.LastDivideAndConquerSeamFallbackCountOnThisThread);
            Assert.Equal(0, DelaunayMesh2.LastDivideAndConquerDegenerateFallbackCountOnThisThread);
            var dcHc = new DelaunayMesh2 { MaxThreads = 4, ParallelMinPoints = 8, DivideAndConquer = true }.Compute(hcArr);
            Assert.Equal(0, DelaunayMesh2.LastDivideAndConquerSeamFallbackCountOnThisThread);
            Assert.Equal(0, DelaunayMesh2.LastDivideAndConquerDegenerateFallbackCountOnThisThread);
            AssertBitIdentical(dcHc1, dcHc, "half-collinear-1T-eq-4T");
            AssertOracleContract(oracleHc, dcHc, "half-collinear");
        }

        [Fact]
        public void Degenerate_DuplicatesAcrossCut_MapsToFirstInputIndex()
        {
            // Place 10 identical copies of (5, 5) right at the median x-cut; PartitionAlternatingCuts shifts
            // mid deterministically past the duplicate class so the zipper merges cleanly without fallback.
            var pts = new List<Vector2d>();
            for (int i = 0; i < 20; ++i) pts.Add(new Vector2d(i % 4, (i / 4) * 2.0 + 0.1 * (i % 3)));
            for (int i = 0; i < 10; ++i) pts.Add(new Vector2d(5.0, 5.0)); // indices 20..29 -> must all map to 20
            for (int i = 0; i < 20; ++i) pts.Add(new Vector2d(7.0 + (i % 4), (i / 4) * 2.0 + 0.2 * (i % 3)));
            var arr = pts.ToArray();

            var oracle = new DelaunayMesh2 { MaxThreads = 1, DivideAndConquer = false }.Compute(arr);
            var dcSer = new DelaunayMesh2 { MaxThreads = 1, ParallelMinPoints = 16, DivideAndConquer = true }.Compute(arr);
            var dcPar = new DelaunayMesh2 { MaxThreads = 4, ParallelMinPoints = 16, DivideAndConquer = true }.Compute(arr);
            Assert.Equal(0, DelaunayMesh2.LastDivideAndConquerDegenerateFallbackCountOnThisThread);
            AssertOracleContract(oracle, dcSer, "dup-across-cut");
            AssertBitIdentical(dcSer, dcPar, "dup-across-cut-par");
            for (int i = 20; i < 30; ++i) Assert.Equal(20, dcSer.Mesh.InputToVertex[i]);
        }

        [Fact]
        public void WorstCaseGuard_AdversarialSeamStrip_TriggersDeterministicFallback()
        {
            // Two tall parallel columns at x = 0 and x = 1: under the O(m) budget, the zipper completes
            // without falling back; with SeamWorkLimitOverrideForTests = 8, the guard fires deterministically.
            int half = 1024;
            var pts = new Vector2d[2 * half];
            for (int i = 0; i < half; ++i) {
                pts[2 * i] = new Vector2d(0.0 + (i & 1) * 1e-4, i);
                pts[2 * i + 1] = new Vector2d(1.0 + (i & 1) * 1e-4, i + 0.37);
            }

            var oracle = new DelaunayMesh2 { MaxThreads = 1, DivideAndConquer = false }.Compute(pts);
            var dcFull = new DelaunayMesh2 { MaxThreads = 4, ParallelMinPoints = 512, DivideAndConquer = true }.Compute(pts);
            Assert.Equal(0, DelaunayMesh2.LastDivideAndConquerSeamFallbackCountOnThisThread);
            AssertOracleContract(oracle, dcFull, "vertical-seam-strip-no-fallback");

            int prev = DelaunayMesh2.SeamWorkLimitOverrideForTests;
            try {
                DelaunayMesh2.SeamWorkLimitOverrideForTests = 8;
                var dcSer = new DelaunayMesh2 { MaxThreads = 1, ParallelMinPoints = 512, DivideAndConquer = true }.Compute(pts);
                int fbSer = DelaunayMesh2.LastDivideAndConquerSeamFallbackCountOnThisThread;
                var dcPar = new DelaunayMesh2 { MaxThreads = 4, ParallelMinPoints = 512, DivideAndConquer = true }.Compute(pts);
                int fbPar = DelaunayMesh2.LastDivideAndConquerSeamFallbackCountOnThisThread;

                Assert.True(fbSer > 0, $"Expected SeamWorkLimitOverrideForTests to trigger fallback, got {fbSer}.");
                Assert.Equal(fbSer, fbPar);
                AssertOracleContract(oracle, dcSer, "vertical-seam-strip-override");
                AssertBitIdentical(dcSer, dcPar, "vertical-seam-strip-override-par");

                new DelaunayMesh2 { MaxThreads = 1, DivideAndConquer = false }.Compute(new[] {
                    new Vector2d(0, 0), new Vector2d(1, 0), new Vector2d(0, 1)
                });
                Assert.False(DelaunayMesh2.LastComputeUsedDivideAndConquerOnThisThread);
                Assert.Equal(0, DelaunayMesh2.LastDivideAndConquerSeamFallbackCountOnThisThread);
                Assert.Equal(0, DelaunayMesh2.LastDivideAndConquerDegenerateFallbackCountOnThisThread);
            } finally {
                DelaunayMesh2.SeamWorkLimitOverrideForTests = prev;
            }
        }

        [Fact]
        public void RightPrune_CocircularStep_PreservesExistingRightTriangle()
        {
            // Circle centered at (5, 5) with radius 5: (1, 2) [1], (9, 2) [3], (9, 8) [4], (1, 8) [2], (10, 5) [5].
            // Left leaf: (-10, 5) [0], (1, 2) [1], (1, 8) [2].
            // Right leaf: (9, 2) [3], (9, 8) [4], (10, 5) [5].
            // Lower tangent is (1, 2) -> (9, 2). Right-leaf triangle is ((9, 8), (9, 2), (10, 5)) [4, 3, 5].
            // Since InCircle((1,2), (9,2), (9,8), (10,5)) == 0, strict InCircle > 0 must NOT prune (4, 3, 5).
            var pts = new[] {
                new Vector2d(-10.0, 5.0), // 0
                new Vector2d(1.0, 2.0),   // 1
                new Vector2d(1.0, 8.0),   // 2
                new Vector2d(9.0, 2.0),   // 3
                new Vector2d(9.0, 8.0),   // 4
                new Vector2d(10.0, 5.0),  // 5
            };
            var verts = DelaunayMesh2.CopyAndValidateSerial(pts);
            var items = DelaunayMesh2.PartitionAlternatingCutsPacked(verts, 2, null, out var cuts, out var lo, out var hi);
            var asm = DelaunayMesh2.BuildAndAssembleFlatLeaves(items, cuts, lo, hi, null, default);
            var kernel = DelaunayMesh2.MergeTree(asm, null, default, out bool hasArea);
            Assert.True(hasArea);
            Assert.Equal(0, DelaunayMesh2.LastDivideAndConquerSeamFallbackCountOnThisThread);

            // Pre-canonicalization raw mesh must preserve right-leaf triangle (3, 4, 5).
            bool hasRightTri = false;
            for (int t = 0; t < kernel.TriangleSlots; ++t) {
                int a = kernel.V[3 * t], b = kernel.V[3 * t + 1], c = kernel.V[3 * t + 2];
                if (a == kernel.Infinite || b == kernel.Infinite || c == kernel.Infinite) continue;
                var s = new[] { kernel.Representative[a], kernel.Representative[b], kernel.Representative[c] };
                Array.Sort(s);
                if (s[0] == 3 && s[1] == 4 && s[2] == 5) { hasRightTri = true; break; }
            }
            Assert.True(hasRightTri, "Strict InCircle > 0 pruning must preserve cocircular right triangle (3, 4, 5).");

            var pub = DelaunayMesh2.Publish(kernel, verts, hasArea, null, null);
            var oracle = new DelaunayMesh2 { MaxThreads = 1, DivideAndConquer = false }.Compute(pts);
            AssertOracleContract(oracle, pub, "right-prune-cocircular");
        }

        [Fact]
        public void CutBoundaryAdversary_UlpAndDuplicatePointsOnRealCuts_NoVertexLost()
        {
            // Geogram PR #404 class: take actual PartitionAlternatingCuts coordinates from a 20k uniform set,
            // inject points at -1, 0, +1 ulp from each cut coordinate plus duplicate split points at start and end.
            var basePts = MakeAdversarial("uniform", 20000);
            var baseVerts = DelaunayMesh2.CopyAndValidateSerial(basePts);
            _ = DelaunayMesh2.PartitionAlternatingCuts(baseVerts, DelaunayMesh2.LeafCountFor(basePts.Length), null, out var cuts, out _, out _);

            var list = new List<Vector2d>(basePts.Length + cuts.Length * 8 + 16);
            foreach (var c in cuts) list.Add(baseVerts[c.SplitInputIndex]);
            list.AddRange(basePts);
            ulong s = 0x9E3779B97F4A7C15UL;
            double Next() { s ^= s << 13; s ^= s >> 7; s ^= s << 17; return (s >> 11) * (1.0 / (1UL << 53)); }
            foreach (var c in cuts) {
                double sc = c.SplitCoord;
                double up = sc + (Math.Abs(sc) > 0 ? Math.Abs(sc) * 2.220446049250313e-16 : 1e-300);
                double dn = sc - (Math.Abs(sc) > 0 ? Math.Abs(sc) * 2.220446049250313e-16 : 1e-300);
                foreach (double v in new[] { dn, sc, up }) {
                    for (int r = 0; r < 20; ++r) {
                        double other = Math.Floor(Next() * 50.0) / 50.0; // triggers duplicates along cuts
                        list.Add(c.AxisX ? new Vector2d(v, other) : new Vector2d(other, v));
                    }
                }
            }
            foreach (var c in cuts) list.Add(baseVerts[c.SplitInputIndex]);
            var pts = list.ToArray();

            var oracle = new DelaunayMesh2 { MaxThreads = 1, DivideAndConquer = false }.Compute(pts);
            var dcSer = new DelaunayMesh2 { MaxThreads = 1, DivideAndConquer = true }.Compute(pts);
            AssertOracleContract(oracle, dcSer, "cut-boundary-adversary");

            // InputToVertex completeness: every mapped target is used by >= 1 triangle, distinct targets == distinct points.
            var used = new bool[dcSer.Mesh.Vertices.Count];
            for (int t = 0; t < dcSer.Mesh.TriangleCount; ++t) {
                var tri = dcSer.Mesh.Triangles[t];
                used[tri.a] = true; used[tri.b] = true; used[tri.c] = true;
            }
            var distinctPts = new HashSet<Vector2d>();
            var distinctTargets = new HashSet<int>();
            for (int i = 0; i < pts.Length; ++i) {
                var pNorm = new Vector2d(pts[i].x == 0 ? 0.0 : pts[i].x, pts[i].y == 0 ? 0.0 : pts[i].y);
                distinctPts.Add(pNorm);
                int v = dcSer.Mesh.InputToVertex[i];
                Assert.True(used[v], $"Input {i} mapped to unused vertex {v}");
                Assert.Equal(pNorm, dcSer.Mesh.Vertices[v]);
                distinctTargets.Add(v);
            }
            Assert.Equal(distinctPts.Count, distinctTargets.Count);

            foreach (int threads in new[] { 2, 4, 8 }) {
                var dcPar = new DelaunayMesh2 { MaxThreads = threads }.Compute(pts);
                AssertBitIdentical(dcSer, dcPar, $"cut-boundary-t{threads}");
            }
        }

        // these tests assert on wall time: they run while no other test runs (WallClockCollection). The class inside has the
        // name of the outer one, so the name filters of the checks (`+DelaunayMesh2OptionCPhase1Tests.`) still select them
        public class WallClock
        {
            [Collection(geometry3Sharp.Tests.WallClockCollection.Name)]
            public class DelaunayMesh2OptionCPhase1Tests
            {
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
            }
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

        [Fact]
        public void FindingB_SmallLeafReproAndEnvelopmentEdges_MergeDirectlyWithoutFallback()
        {
            void AssertMatchesOracleAndSerial(string name, Vector2d[] pts, int minPts)
            {
                var oracle = new DelaunayMesh2 { MaxThreads = 1, DivideAndConquer = false }.Compute(pts);
                var dc1 = new DelaunayMesh2 { MaxThreads = 1, ParallelMinPoints = minPts, DivideAndConquer = true }.Compute(pts);
                Assert.Equal(0, DelaunayMesh2.LastDivideAndConquerSeamFallbackCountOnThisThread);
                Assert.Equal(0, DelaunayMesh2.LastDivideAndConquerDegenerateFallbackCountOnThisThread);
                var dc4 = new DelaunayMesh2 { MaxThreads = 4, ParallelMinPoints = minPts, DivideAndConquer = true }.Compute(pts);
                Assert.Equal(0, DelaunayMesh2.LastDivideAndConquerSeamFallbackCountOnThisThread);
                Assert.Equal(0, DelaunayMesh2.LastDivideAndConquerDegenerateFallbackCountOnThisThread);
                AssertBitIdentical(dc1, dc4, name + "-1T-eq-4T");
                AssertOracleContract(oracle, dc4, name);
            }

            // Reviewer's exact 12-point Finding B repro (triggers full left envelopment gLBot == gLTop at level 1).
            var repro12 = new[] {
                new Vector2d(12, 24), new Vector2d(8, 7), new Vector2d(13, 26), new Vector2d(15, 0),
                new Vector2d(7, 14), new Vector2d(2, 39), new Vector2d(17, 34), new Vector2d(3, 6),
                new Vector2d(10, 20), new Vector2d(13, 38), new Vector2d(10, 32), new Vector2d(8, 33)
            };
            AssertMatchesOracleAndSerial("finding-b-12pt", repro12, 4);
            AssertMatchesOracleAndSerial("finding-b-12pt-mirrorX", repro12.Select(p => new Vector2d(-p.x, p.y)).ToArray(), 4);
            AssertMatchesOracleAndSerial("finding-b-12pt-mirrorY", repro12.Select(p => new Vector2d(p.x, -p.y)).ToArray(), 4);

            // Minimal 6-point subset where L2+L3 envelopment occurs directly.
            var repro6 = new[] {
                new Vector2d(15, 0), new Vector2d(12, 24), new Vector2d(13, 26),
                new Vector2d(10, 32), new Vector2d(17, 34), new Vector2d(13, 38)
            };
            AssertMatchesOracleAndSerial("finding-b-6pt", repro6, 2);

            // Collinear endpoints strictly between tangent bridges across collinear chain merges.
            var lowerTangentCollinearBetween = new[] {
                new Vector2d(-2, 4), new Vector2d(0, 2), new Vector2d(0, 3), new Vector2d(0, 5),
                new Vector2d(0, -2), new Vector2d(0, -1), new Vector2d(2, -1), new Vector2d(2, 1)
            };
            AssertMatchesOracleAndSerial("lower-tangent-collinear-between", lowerTangentCollinearBetween, 4);
            AssertMatchesOracleAndSerial("t-shape-chain-chain", new[] {
                new Vector2d(0, 0), new Vector2d(0, 2), new Vector2d(1, 0), new Vector2d(2, 0)
            }, 2);

            // Enveloped collinear chain inside 2D area hull.
            var envelopedChain = new[] {
                new Vector2d(0, 10), new Vector2d(0, 15), new Vector2d(0, 20),
                new Vector2d(-5, 0), new Vector2d(10, 15), new Vector2d(-5, 30),
                new Vector2d(2, 12), new Vector2d(3, 18)
            };
            AssertMatchesOracleAndSerial("enveloped-chain-area", envelopedChain, 4);

            // 1-pt + chain and multi-point chain cases.
            AssertMatchesOracleAndSerial("1pt-plus-chain", new[] {
                new Vector2d(0, 0), new Vector2d(5, 0), new Vector2d(5, 1), new Vector2d(5, 2), new Vector2d(5, 3)
            }, 2);

            // Duplicate-heavy splits where one child collapses to an empty/single-point range.
            AssertMatchesOracleAndSerial("dup-A-BBBB", new[] {
                new Vector2d(0, 0), new Vector2d(1, 1), new Vector2d(1, 1), new Vector2d(1, 1), new Vector2d(1, 1)
            }, 4);
            AssertMatchesOracleAndSerial("dup-mixed-6", new[] {
                new Vector2d(0, 0), new Vector2d(1, 0), new Vector2d(1, 0), new Vector2d(1, 0), new Vector2d(1, 0), new Vector2d(0, 1)
            }, 4);
            AssertMatchesOracleAndSerial("all-identical-9", Enumerable.Repeat(new Vector2d(3, 4), 9).ToArray(), 4);

            // N - 1 collinear points plus one outlier.
            var nMinus1Collinear = new Vector2d[32];
            for (int i = 0; i < 31; ++i) nMinus1Collinear[i] = new Vector2d(i, 2.0 * i);
            nMinus1Collinear[31] = new Vector2d(10.0, 5.0);
            AssertMatchesOracleAndSerial("n-minus-1-collinear-outlier", nMinus1Collinear, 4);
        }

        [Fact]
        public void SmallLeaf_CollinearAndDuplicateFuzz_ZeroFallbacksAndMatchesOracle()
        {
            // Reviewer's negative-slope collinear+duplicate repro (kills M2 if merged chain is sorted by (y, x) instead of (x, y)).
            var negSlopeRepro = new[] {
                new Vector2d(12, -80), new Vector2d(6, -59), new Vector2d(21, -44), new Vector2d(46, -87),
                new Vector2d(26, -47), new Vector2d(42, -79), new Vector2d(23, -41), new Vector2d(42, -79),
                new Vector2d(26, -47), new Vector2d(8, -11)
            };
            {
                var oracleNeg = new DelaunayMesh2 { MaxThreads = 1, DivideAndConquer = false }.Compute(negSlopeRepro);
                var dc1Neg = new DelaunayMesh2 { MaxThreads = 1, ParallelMinPoints = 4, DivideAndConquer = true }.Compute(negSlopeRepro);
                Assert.Equal(0, DelaunayMesh2.LastDivideAndConquerSeamFallbackCountOnThisThread);
                Assert.Equal(0, DelaunayMesh2.LastDivideAndConquerDegenerateFallbackCountOnThisThread);
                var dc4Neg = new DelaunayMesh2 { MaxThreads = 4, ParallelMinPoints = 4, DivideAndConquer = true }.Compute(negSlopeRepro);
                Assert.Equal(0, DelaunayMesh2.LastDivideAndConquerSeamFallbackCountOnThisThread);
                Assert.Equal(0, DelaunayMesh2.LastDivideAndConquerDegenerateFallbackCountOnThisThread);
                AssertBitIdentical(dc1Neg, dc4Neg, "neg-slope-repro-1T-eq-4T");
                AssertOracleContract(oracleNeg, dc4Neg, "neg-slope-repro-oracle");
            }

            var rng = new Random(2503);
            int[] thresholds = { 4, 8, 16 };
            for (int iter = 0; iter < 420; ++iter) {
                int n = 4 + (iter % 37);
                int minPts = thresholds[iter % thresholds.Length];
                int mode = (iter / thresholds.Length) % 8;
                var pts = new Vector2d[n];
                switch (mode) {
                    case 0:
                        for (int i = 0; i < n; ++i) pts[i] = new Vector2d(rng.Next(20), rng.Next(40));
                        break;
                    case 1: {
                        int dir = rng.Next(4);
                        for (int i = 0; i < n; ++i) {
                            int k = rng.Next(12);
                            pts[i] = dir == 0 ? new Vector2d(k, 3) : dir == 1 ? new Vector2d(5, k) : dir == 2 ? new Vector2d(k, 2 * k - 1) : new Vector2d(k, -2 * k + 10);
                        }
                        break;
                    }
                    case 2: {
                        bool horiz = (iter & 1) == 0;
                        for (int i = 0; i < n; ++i) {
                            int a = rng.Next(15);
                            int b = (i % 2) * (1 + rng.Next(3));
                            pts[i] = horiz ? new Vector2d(a, b) : new Vector2d(b, a);
                        }
                        break;
                    }
                    case 3: {
                        int off = 1 + rng.Next(3);
                        for (int i = 0; i < n - off; ++i) pts[i] = new Vector2d(rng.Next(12), 0);
                        for (int i = n - off; i < n; ++i) pts[i] = new Vector2d(rng.Next(12), rng.Next(-6, 7));
                        break;
                    }
                    case 4: {
                        int uniq = 1 + rng.Next(4);
                        var pool = new Vector2d[uniq];
                        for (int u = 0; u < uniq; ++u) pool[u] = new Vector2d(rng.Next(6), rng.Next(6));
                        for (int i = 0; i < n; ++i) pts[i] = pool[rng.Next(uniq)];
                        break;
                    }
                    case 5:
                        for (int i = 0; i < n; ++i) {
                            pts[i] = (i % 4 == 0)
                                ? new Vector2d(rng.Next(-50, 51), rng.Next(-50, 51))
                                : new Vector2d(rng.Next(-3, 4), rng.Next(0, 40));
                        }
                        break;
                    case 6: {
                        int slope = 1 + rng.Next(3);
                        int intercept = rng.Next(-10, 11);
                        int off = 1 + rng.Next(Math.Min(3, n));
                        for (int i = 0; i < n - off; ++i) {
                            int x = rng.Next(-20, 21);
                            pts[i] = new Vector2d(x, -slope * x + intercept);
                        }
                        for (int i = n - off; i < n; ++i) pts[i] = new Vector2d(rng.Next(-20, 21), rng.Next(-50, 10));
                        break;
                    }
                    default:
                        for (int i = 0; i < n; ++i) {
                            double t = rng.Next(-20, 21);
                            pts[i] = new Vector2d(t + rng.Next(-1, 2) * 0.25, t + rng.Next(-1, 2) * 0.5);
                        }
                        break;
                }

                string tag = $"fuzz-{iter}-m{mode}-n{n}-p{minPts}";
                var oracle = new DelaunayMesh2 { MaxThreads = 1, DivideAndConquer = false }.Compute(pts);
                var dc1 = new DelaunayMesh2 { MaxThreads = 1, ParallelMinPoints = minPts, DivideAndConquer = true }.Compute(pts);
                Assert.Equal(0, DelaunayMesh2.LastDivideAndConquerSeamFallbackCountOnThisThread);
                Assert.Equal(0, DelaunayMesh2.LastDivideAndConquerDegenerateFallbackCountOnThisThread);
                AssertOracleContract(oracle, dc1, tag);
                if (iter % 10 == 0) {
                    var dc4 = new DelaunayMesh2 { MaxThreads = 4, ParallelMinPoints = minPts, DivideAndConquer = true }.Compute(pts);
                    Assert.Equal(0, DelaunayMesh2.LastDivideAndConquerSeamFallbackCountOnThisThread);
                    Assert.Equal(0, DelaunayMesh2.LastDivideAndConquerDegenerateFallbackCountOnThisThread);
                    AssertBitIdentical(dc1, dc4, tag + "-1T-eq-4T");
                }
            }

            // Additional 20 cases targeting the ParallelMinPoints=64 crash family (4 vertical lines with heavy duplicates, n=80..320).
            for (int iter = 0; iter < 20; ++iter) {
                int n = 80 + iter * 12;
                var pts = new Vector2d[n];
                for (int i = 0; i < n; ++i) {
                    int col = i & 3;
                    int ySlot = rng.Next(Math.Max(4, n / 6));
                    pts[i] = new Vector2d(col * 5, ySlot);
                }
                string tag = $"fuzz64-4vlines-{iter}-n{n}";
                var oracle = new DelaunayMesh2 { MaxThreads = 1, DivideAndConquer = false }.Compute(pts);
                var dc1 = new DelaunayMesh2 { MaxThreads = 1, ParallelMinPoints = 64, DivideAndConquer = true }.Compute(pts);
                Assert.Equal(0, DelaunayMesh2.LastDivideAndConquerSeamFallbackCountOnThisThread);
                Assert.Equal(0, DelaunayMesh2.LastDivideAndConquerDegenerateFallbackCountOnThisThread);
                AssertOracleContract(oracle, dc1, tag);
                if (iter % 5 == 0) {
                    var dc4 = new DelaunayMesh2 { MaxThreads = 4, ParallelMinPoints = 64, DivideAndConquer = true }.Compute(pts);
                    Assert.Equal(0, DelaunayMesh2.LastDivideAndConquerSeamFallbackCountOnThisThread);
                    Assert.Equal(0, DelaunayMesh2.LastDivideAndConquerDegenerateFallbackCountOnThisThread);
                    AssertBitIdentical(dc1, dc4, tag + "-1T-eq-4T");
                }
            }
        }

        [Fact]
        public void TwoParallelLines_HorizontalAndVertical_MergeDirectlyWithoutFallback()
        {
            static Vector2d[] MakeTwoLines(int n, bool horizontal)
            {
                var pts = new Vector2d[n];
                int half = n / 2;
                for (int i = 0; i < half; ++i) pts[i] = horizontal ? new Vector2d(i, 0.0) : new Vector2d(0.0, i);
                for (int i = half; i < n; ++i) pts[i] = horizontal ? new Vector2d(i - half, 1.0) : new Vector2d(1.0, i - half);
                return pts;
            }

            static DelaunayMesh2 MakeMesher(int maxThreads, int minPts, bool forceSmall)
            {
                var m = new DelaunayMesh2 { MaxThreads = maxThreads, ParallelMinPoints = minPts };
                if (forceSmall) m.DivideAndConquer = true;
                return m;
            }

            foreach (bool horizontal in new[] { true, false }) {
                string label = horizontal ? "twoHLines" : "twoVLines";
                foreach (int n in new[] { 200, DelaunayMesh2.DefaultParallelMinPoints }) {
                    var pts = MakeTwoLines(n, horizontal);
                    var oracle = new DelaunayMesh2 { MaxThreads = 1, DivideAndConquer = false }.Compute(pts);
                    bool forceSmall = n < DelaunayMesh2.DefaultParallelMinPoints;
                    int minPts = forceSmall ? 16 : DelaunayMesh2.DefaultParallelMinPoints;
                    var dc1 = MakeMesher(1, minPts, forceSmall).Compute(pts);
                    Assert.True(DelaunayMesh2.LastComputeUsedDivideAndConquerOnThisThread, label + "-dc-1T");
                    Assert.Equal(0, DelaunayMesh2.LastDivideAndConquerSeamFallbackCountOnThisThread);
                    Assert.Equal(0, DelaunayMesh2.LastDivideAndConquerDegenerateFallbackCountOnThisThread);
                    var dc4 = MakeMesher(4, minPts, forceSmall).Compute(pts);
                    Assert.True(DelaunayMesh2.LastComputeUsedDivideAndConquerOnThisThread, label + "-dc-4T");
                    Assert.Equal(0, DelaunayMesh2.LastDivideAndConquerSeamFallbackCountOnThisThread);
                    Assert.Equal(0, DelaunayMesh2.LastDivideAndConquerDegenerateFallbackCountOnThisThread);
                    AssertBitIdentical(dc1, dc4, $"{label}-{n}-1T-eq-4T");
                    AssertOracleContract(oracle, dc4, $"{label}-{n}-oracle");
                }

                // Multi-level K=8 default-path check (n=65,536).
                var pts65k = MakeTwoLines(65_536, horizontal);
                var dc1_65k = new DelaunayMesh2 { MaxThreads = 1 }.Compute(pts65k);
                Assert.True(DelaunayMesh2.LastComputeUsedDivideAndConquerOnThisThread, label + "-65k-dc-1T");
                Assert.Equal(0, DelaunayMesh2.LastDivideAndConquerSeamFallbackCountOnThisThread);
                Assert.Equal(0, DelaunayMesh2.LastDivideAndConquerDegenerateFallbackCountOnThisThread);
                Assert.Equal(Triangulation2Status.Success, dc1_65k.Status);
                Assert.True(dc1_65k.Mesh.IsValid(out string why), $"{label}-65k-1T: {why}");
                var dc4_65k = new DelaunayMesh2 { MaxThreads = 4 }.Compute(pts65k);
                Assert.True(DelaunayMesh2.LastComputeUsedDivideAndConquerOnThisThread, label + "-65k-dc-4T");
                Assert.Equal(0, DelaunayMesh2.LastDivideAndConquerSeamFallbackCountOnThisThread);
                Assert.Equal(0, DelaunayMesh2.LastDivideAndConquerDegenerateFallbackCountOnThisThread);
                AssertBitIdentical(dc1_65k, dc4_65k, $"{label}-65k-1T-eq-4T");
            }
        }

        [Fact]
        public void SeamWorkLimit_LargeN_UsesLongWithoutOverflow()
        {
            Assert.Equal(2_400_000_000L, DelaunayMesh2.SeamWorkLimit(300_000_000));
            Assert.Equal(256L, DelaunayMesh2.SeamWorkLimit(0));
            Assert.Equal(256L, DelaunayMesh2.SeamWorkLimit(32));
        }

        static ulong ExactSlotOrderHash(TriangulationMesh2 m)
        {
            const ulong Offset = 14695981039346656037UL;
            const ulong Prime = 1099511628211UL;
            ulong h = Offset;
            h ^= (ulong)(uint)m.Vertices.Count; h *= Prime;
            h ^= (ulong)(uint)m.TriangleCount; h *= Prime;
            for (int i = 0; i < m.Vertices.Count; ++i) {
                h ^= (ulong)BitConverter.DoubleToInt64Bits(m.Vertices[i].x); h *= Prime;
                h ^= (ulong)BitConverter.DoubleToInt64Bits(m.Vertices[i].y); h *= Prime;
            }
            for (int i = 0; i < m.InputToVertex.Count; ++i) {
                h ^= (ulong)(uint)m.InputToVertex[i]; h *= Prime;
            }
            for (int t = 0; t < m.TriangleCount; ++t) {
                var tri = m.Triangles[t];
                var nb = m.Neighbours[t];
                h ^= (ulong)(uint)tri.a; h *= Prime;
                h ^= (ulong)(uint)tri.b; h *= Prime;
                h ^= (ulong)(uint)tri.c; h *= Prime;
                h ^= (ulong)(uint)nb.a; h *= Prime;
                h ^= (ulong)(uint)nb.b; h *= Prime;
                h ^= (ulong)(uint)nb.c; h *= Prime;
            }
            return h;
        }

        [Theory]
        [InlineData("uniform", 16384, 10241614620578070276UL)]
        [InlineData("grid", 16384, 16204560873103875542UL)]
        [InlineData("duplicates", 16384, 12804902216767830721UL)]
        [InlineData("along_cuts", 16384, 14791842565980337460UL)]
        [InlineData("clustered", 16384, 17856886015583076239UL)]
        [InlineData("utm", 16384, 9115060622437321705UL)]
        [InlineData("rotated_diagonal", 16384, 17416386745169515782UL)]
        [InlineData("uniform", 65536, 17607892202206728121UL)]
        public void MasterOptionC_ExactSlotOrderHashes_MatchBitIdentically(string kind, int n, ulong expectedHash)
        {
            var pts = MakeAdversarial(kind, n);
            var res1 = new DelaunayMesh2 { MaxThreads = 1 }.Compute(pts);
            Assert.True(DelaunayMesh2.LastComputeUsedDivideAndConquerOnThisThread);
            Assert.Equal(0, DelaunayMesh2.LastDivideAndConquerSeamFallbackCountOnThisThread);
            Assert.Equal(0, DelaunayMesh2.LastDivideAndConquerDegenerateFallbackCountOnThisThread);
            Assert.Equal(Triangulation2Status.Success, res1.Status);
            Assert.True(res1.Mesh.IsValid(out string why), why);
            ulong h1 = ExactSlotOrderHash(res1.Mesh);
            Assert.Equal(expectedHash, h1);

            var res4 = new DelaunayMesh2 { MaxThreads = 4 }.Compute(pts);
            AssertBitIdentical(res1, res4, $"{kind}-{n}-1T-eq-4T");
        }

        [Theory]
        [InlineData("uniform", 16384, 0, 3566865663904843311UL)]
        [InlineData("grid", 16384, 0, 8278175376908940228UL)]
        [InlineData("duplicates", 16384, 0, 6306783676270555456UL)]
        [InlineData("two_column_strip", 2048, 512, 7632860835085017080UL)]
        public void MasterOptionC_ForcedFallback_ExactSlotOrderHashes_MatchBitIdentically(
            string kind, int n, int parallelMinPoints, ulong expectedHash)
        {
            Vector2d[] pts;
            if (kind == "two_column_strip") {
                int half = n / 2;
                pts = new Vector2d[2 * half];
                for (int i = 0; i < half; ++i) {
                    pts[2 * i] = new Vector2d(0.0 + (i & 1) * 1e-4, i);
                    pts[2 * i + 1] = new Vector2d(1.0 + (i & 1) * 1e-4, i + 0.37);
                }
            } else {
                pts = MakeAdversarial(kind, n);
            }

            int prev = DelaunayMesh2.SeamWorkLimitOverrideForTests;
            try {
                DelaunayMesh2.SeamWorkLimitOverrideForTests = 8;

                var opt1 = new DelaunayMesh2 { MaxThreads = 1 };
                var opt4 = new DelaunayMesh2 { MaxThreads = 4 };
                if (parallelMinPoints > 0) {
                    opt1.ParallelMinPoints = parallelMinPoints;
                    opt1.DivideAndConquer = true;
                    opt4.ParallelMinPoints = parallelMinPoints;
                    opt4.DivideAndConquer = true;
                }

                var res1 = opt1.Compute(pts);
                Assert.True(DelaunayMesh2.LastComputeUsedDivideAndConquerOnThisThread);
                int fb1 = DelaunayMesh2.LastDivideAndConquerSeamFallbackCountOnThisThread;
                Assert.True(fb1 > 0, $"Expected SeamWorkLimitOverrideForTests=8 to trigger fallback on {kind}-{n}, got {fb1}.");
                Assert.Equal(Triangulation2Status.Success, res1.Status);
                Assert.True(res1.Mesh.IsValid(out string why), why);
                Assert.Equal(expectedHash, ExactSlotOrderHash(res1.Mesh));

                var res4 = opt4.Compute(pts);
                Assert.True(DelaunayMesh2.LastComputeUsedDivideAndConquerOnThisThread);
                Assert.Equal(fb1, DelaunayMesh2.LastDivideAndConquerSeamFallbackCountOnThisThread);
                Assert.Equal(expectedHash, ExactSlotOrderHash(res4.Mesh));
                AssertBitIdentical(res1, res4, $"{kind}-{n}-fallback-1T-eq-4T");
            } finally {
                DelaunayMesh2.SeamWorkLimitOverrideForTests = prev;
            }
        }

        [Fact]
        public void LeafScratch_StampWraparound_AndLazyMarkStartAt_WorkCorrectly()
        {
            // 1. Force stamp wraparound in BuildSliceInPlace across two leaves reusing one LeafScratch.
            var pts = MakeAdversarial("uniform", 512);
            var verts = DelaunayMesh2.CopyAndValidateSerial(pts);
            var items = DelaunayMesh2.PartitionAlternatingCutsPacked(verts, 4, null, out var cuts, out var lo, out var hi);
            int n = items.Length;
            int totalSlots = Math.Max(4, 2 * n);
            var flatPts = new Vector2d[n];
            var flatInput = new int[n];
            var flatVertex = new int[n];
            var flatRep = new int[n];
            var flatV = new int[3 * totalSlots];
            var flatH = new int[3 * totalSlots];
            var spans = new DelaunayMesh2.LeafSpan[4];
            var sc = new DelaunayKernel2.LeafScratch(256);
            // Pre-seed Mark with values that unchecked int overflow would collide with.
            for (int k = 0; k < sc.Mark.Length; ++k) sc.Mark[k] = (k & 1) == 0 ? int.MinValue : int.MinValue + 1;
            sc.Stamp = int.MaxValue - 3;
            for (int b = 0; b < 4; ++b) {
                int l = lo[b], h = hi[b], m = h - l;
                var ord = DelaunayKernel2.InsertionOrderSlice(items, l, m, sc);
                for (int r = 0; r < m; ++r) {
                    var it = items[l + ord[r]];
                    int pos = l + r;
                    flatPts[pos] = new Vector2d(it.X, it.Y);
                    flatInput[pos] = it.Idx;
                    flatVertex[pos] = -1;
                    flatRep[pos] = it.Idx;
                }
                bool area = DelaunayKernel2.BuildSliceInPlace(flatPts, flatInput, flatVertex, flatRep,
                    l, m, flatV, flatH, 2 * l, n, sc, default, out int used, out int anyGhost);
                Assert.True(area);
                for (int s = 2 * l + used; s < 2 * h; ++s) flatV[3 * s] = -1;
                spans[b] = new DelaunayMesh2.LeafSpan(l, h, 2 * l, used, 2 * l + used, 2 * h, anyGhost, true);
            }
            Assert.True(sc.Stamp > 0 && sc.Stamp < int.MaxValue - 3,
                $"Expected LeafScratch stamp to wrap cleanly to a small positive value, got {sc.Stamp}.");
            var asm = new DelaunayMesh2.FlatLeafAssembly(flatPts, flatInput, flatVertex, flatRep, flatV, flatH, totalSlots, n, cuts, spans);
            var kernel = DelaunayMesh2.MergeTree(asm, null, default, out bool hasArea);
            Assert.False(kernel.HasMarkAboveStampForTests());
            var wrapped = DelaunayMesh2.Publish(kernel, verts, hasArea, null, null);
            var normal = new DelaunayMesh2 { MaxThreads = 1, ParallelMinPoints = 256, DivideAndConquer = true }.Compute(pts);
            AssertBitIdentical(normal, wrapped, "stamp-wraparound");

            // 2. Small cocircular tie count (0 < ties <= 4096) exercises lazy EnsureMark() in CanonicalizeSmallTies
            //    and lazy EnsureStartAt() in Fan on the prebuilt Option C kernel.
            var smallTiePts = new List<Vector2d>(16384);
            // 16 disjoint cocircular unit squares -> 16 ties (well below SmallTieCap = 4096).
            for (int q = 0; q < 16; ++q) {
                double ox = 10.0 + q * 3.0;
                smallTiePts.Add(new Vector2d(ox, 10.0));
                smallTiePts.Add(new Vector2d(ox + 1.0, 10.0));
                smallTiePts.Add(new Vector2d(ox + 1.0, 11.0));
                smallTiePts.Add(new Vector2d(ox, 11.0));
            }
            var extra = MakeAdversarial("uniform", 16384 - smallTiePts.Count);
            smallTiePts.AddRange(extra);
            var arr = smallTiePts.ToArray();
            var oracle = new DelaunayMesh2 { MaxThreads = 1, DivideAndConquer = false }.Compute(arr);
            var dc1 = new DelaunayMesh2 { MaxThreads = 1 }.Compute(arr);
            var dc4 = new DelaunayMesh2 { MaxThreads = 4 }.Compute(arr);
            Assert.True(DelaunayMesh2.LastComputeUsedDivideAndConquerOnThisThread);
            AssertOracleContract(oracle, dc1, "lazy-mark-small-ties");
            AssertBitIdentical(dc1, dc4, "lazy-mark-small-ties-1T-eq-4T");
        }
    }
}
