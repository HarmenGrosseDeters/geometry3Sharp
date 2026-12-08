using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// Regression, permutation-invariance, Similarity.All(), reuse, and ordinary-input bit-identity tests
    /// for R40 (GraphCells2d.FindCells must check arrival through the start wedge outgoing_e == e0).
    /// </summary>
    public class GraphCells2dFindCellsTests
    {
        static readonly Vector2d[] Figure8Points = {
            new Vector2d(0, 0),   // 0: pinch vertex
            new Vector2d(1, 1),   // 1: right top
            new Vector2d(1, -1),  // 2: right bottom
            new Vector2d(-1, 1),  // 3: left top
            new Vector2d(-1, -1), // 4: left bottom
        };

        static readonly (int a, int b)[] Figure8Edges = {
            (0, 1), (1, 2), (2, 0),
            (0, 3), (3, 4), (4, 0),
        };

        static readonly Vector2d[] SquareSpurPoints = {
            new Vector2d(0, 0),
            new Vector2d(1, 0),
            new Vector2d(1, 1),
            new Vector2d(0, 1),
            new Vector2d(0.5, 0.5), // dangling spur inside square
        };

        static readonly (int a, int b)[] SquareSpurEdges = {
            (0, 1), (1, 2), (2, 3), (3, 0), (0, 4),
        };

        static DGraph2 BuildGraph(Vector2d[] pts, (int a, int b)[] edges, int[] perm = null, Func<Vector2d, Vector2d> map = null)
        {
            int n = pts.Length;
            int[] vidOfOrig = new int[n];
            var g = new DGraph2();
            for (int newId = 0; newId < n; ++newId) {
                int orig = perm != null ? perm[newId] : newId;
                Vector2d p = map != null ? map(pts[orig]) : pts[orig];
                vidOfOrig[orig] = g.AppendVertex(p);
            }
            foreach (var (a, b) in edges)
                g.AppendEdge(vidOfOrig[a], vidOfOrig[b]);
            return g;
        }

        static double SignedArea(DGraph2 g, int[] loop)
        {
            double s = 0;
            int n = loop.Length;
            Vector2d p0 = g.GetVertex(loop[0]);
            for (int i = 0; i < n; ++i) {
                Vector2d a = g.GetVertex(loop[i]) - p0;
                Vector2d b = g.GetVertex(loop[(i + 1) % n]) - p0;
                s += a.x * b.y - a.y * b.x;
            }
            return 0.5 * s;
        }

        // Checks planar cell-decomposition invariants:
        // - every loop has length >= 2 and every step is an edge of g
        // - every directed half-edge (u -> v) of g appears exactly once across all loops
        // - all vertex coordinates are finite
        // - the sum of signed cell areas is 0 (inner CW cells cancel the outer CCW cell)
        static void AssertValidPlanarCells(DGraph2 g, List<int[]> loops, double areaTol = 1e-12)
        {
            Assert.NotNull(loops);
            var seenHalfEdges = new HashSet<(int, int)>();
            double areaSum = 0;
            double maxAbsArea = 0;
            foreach (int[] loop in loops) {
                Assert.True(loop.Length >= 2, $"cell loop too short: {loop.Length}");
                for (int i = 0; i < loop.Length; ++i) {
                    int u = loop[i];
                    int v = loop[(i + 1) % loop.Length];
                    Assert.True(g.IsVertex(u), $"invalid vertex id {u}");
                    Vector2d pu = g.GetVertex(u);
                    Assert.True(MathUtil.IsFinite(pu.x) && MathUtil.IsFinite(pu.y), $"non-finite vertex {pu}");
                    Assert.NotEqual(DGraph2.InvalidID, g.FindEdge(u, v));
                    Assert.True(seenHalfEdges.Add((u, v)), $"directed half-edge ({u}->{v}) visited more than once");
                }
                double a = SignedArea(g, loop);
                areaSum += a;
                maxAbsArea = Math.Max(maxAbsArea, Math.Abs(a));
            }
            Assert.Equal(2 * g.EdgeCount, seenHalfEdges.Count);
            double tol = areaTol * maxAbsArea;
            Assert.True(Math.Abs(areaSum) <= tol, $"signed area sum {areaSum} exceeds tolerance {tol}");
        }

        // Canonical signature of a cell decomposition in original-vertex index space (up to cyclic rotation of each loop and cell list order).
        static string CanonicalSignature(List<int[]> loops, int[] perm)
        {
            var sigs = new List<string>(loops.Count);
            foreach (int[] loop in loops) {
                int[] orig = loop.Select(v => perm != null ? perm[v] : v).ToArray();
                int n = orig.Length;
                string best = null;
                for (int r = 0; r < n; ++r) {
                    string cand = string.Join("-", Enumerable.Range(0, n).Select(k => orig[(r + k) % n]));
                    if (best == null || string.CompareOrdinal(cand, best) < 0)
                        best = cand;
                }
                sigs.Add(best);
            }
            sigs.Sort(StringComparer.Ordinal);
            return string.Join(" | ", sigs);
        }

        static string SortedSizes(List<int[]> loops) =>
            string.Join(",", loops.Select(l => l.Length).OrderBy(x => x));

        static IEnumerable<int[]> AllPermutations(int n)
        {
            int[] a = Enumerable.Range(0, n).ToArray();
            yield return (int[])a.Clone();
            while (true) {
                int i = n - 2;
                while (i >= 0 && a[i] >= a[i + 1]) --i;
                if (i < 0) yield break;
                int j = n - 1;
                while (a[j] <= a[i]) --j;
                int tmp = a[i]; a[i] = a[j]; a[j] = tmp;
                Array.Reverse(a, i + 1, n - i - 1);
                yield return (int[])a.Clone();
            }
        }

        // Audit case 1 (fails on master when pinchFirst == true: master produces 3,3,3,3 instead of 3,3,6).
        [Theory]
        [InlineData(true)]
        [InlineData(false)]
        public void Figure8_PinchFirstAndLast_ProducesTwoTrianglesAndOuterSixLoop(bool pinchFirst)
        {
            int[] perm = pinchFirst ? new[] { 0, 1, 2, 3, 4 } : new[] { 1, 2, 3, 4, 0 };
            DGraph2 g = BuildGraph(Figure8Points, Figure8Edges, perm);
            var cells = new GraphCells2d(g);
            cells.FindCells();

            Assert.Equal("3,3,6", SortedSizes(cells.CellLoops));
            AssertValidPlanarCells(g, cells.CellLoops, areaTol: 0.0);

            // Inner triangles are CW (area -1 each); outer 6-loop is CCW (area +2).
            double[] areas = cells.CellLoops.Select(l => SignedArea(g, l)).OrderBy(x => x).ToArray();
            Assert.Equal(new[] { -1.0, -1.0, 2.0 }, areas);
        }

        // Audit case 2 (fails on master: master produces 2,4,4 instead of 4,6).
        [Theory]
        [InlineData(0.5, 0.5)]   // interior dangling spur (audit case)
        [InlineData(-0.5, -0.5)] // exterior dangling spur
        public void SquareWithDanglingSpur_ProducesFourLoopAndSixLoop(double sx, double sy)
        {
            Vector2d[] pts = (Vector2d[])SquareSpurPoints.Clone();
            pts[4] = new Vector2d(sx, sy);
            DGraph2 g = BuildGraph(pts, SquareSpurEdges);
            var cells = new GraphCells2d(g);
            cells.FindCells();

            Assert.Equal("4,6", SortedSizes(cells.CellLoops));
            AssertValidPlanarCells(g, cells.CellLoops, areaTol: 0.0);

            double[] areas = cells.CellLoops.Select(l => SignedArea(g, l)).OrderBy(x => x).ToArray();
            Assert.Equal(new[] { -1.0, 1.0 }, areas);
        }

        // All 120 vertex ID permutations of the figure-8 produce the exact same canonical cells (3,3,6).
        [Fact]
        public void Figure8_AllVertexIdPermutations_ProduceSameCanonicalCells()
        {
            string expectedSig = null;
            foreach (int[] perm in AllPermutations(Figure8Points.Length)) {
                DGraph2 g = BuildGraph(Figure8Points, Figure8Edges, perm);
                var cells = new GraphCells2d(g);
                cells.FindCells();

                Assert.Equal("3,3,6", SortedSizes(cells.CellLoops));
                AssertValidPlanarCells(g, cells.CellLoops, areaTol: 0.0);
                string sig = CanonicalSignature(cells.CellLoops, perm);
                if (expectedSig == null)
                    expectedSig = sig;
                else
                    Assert.Equal(expectedSig, sig);
            }
        }

        // All 120 vertex ID permutations of the square with dangling spur produce the exact same canonical cells (4,6).
        [Fact]
        public void SquareWithSpur_AllVertexIdPermutations_ProduceSameCanonicalCells()
        {
            string expectedSig = null;
            foreach (int[] perm in AllPermutations(SquareSpurPoints.Length)) {
                DGraph2 g = BuildGraph(SquareSpurPoints, SquareSpurEdges, perm);
                var cells = new GraphCells2d(g);
                cells.FindCells();

                Assert.Equal("4,6", SortedSizes(cells.CellLoops));
                AssertValidPlanarCells(g, cells.CellLoops, areaTol: 0.0);
                string sig = CanonicalSignature(cells.CellLoops, perm);
                if (expectedSig == null)
                    expectedSig = sig;
                else
                    Assert.Equal(expectedSig, sig);
            }
        }

        // Bridge edge joining two squares (both bridge endpoints revisited on the outer face: 4,4,10)
        // and a 2-edge tree chain (middle vertex revisited: single 4-loop, fails on master when middle vertex has id 0).
        [Fact]
        public void BridgedSquaresAndTreeChain_AndSparseVertexIds_ProduceCorrectCells()
        {
            // Two squares [0,1]^2 and [2,3]x[0,1] joined by bridge (1,0)-(2,0).
            Vector2d[] bridgePts = {
                new Vector2d(1, 0), new Vector2d(2, 0), // 0, 1: bridge endpoints first to trigger revisit on start_vid
                new Vector2d(0, 0), new Vector2d(0, 1), new Vector2d(1, 1),
                new Vector2d(2, 1), new Vector2d(3, 1), new Vector2d(3, 0),
            };
            (int, int)[] bridgeEdges = {
                (0, 1),
                (2, 0), (0, 4), (4, 3), (3, 2),
                (1, 7), (7, 6), (6, 5), (5, 1),
            };
            DGraph2 gBridge = BuildGraph(bridgePts, bridgeEdges);
            var bridgeCells = new GraphCells2d(gBridge);
            bridgeCells.FindCells();
            Assert.Equal("4,4,10", SortedSizes(bridgeCells.CellLoops));
            AssertValidPlanarCells(gBridge, bridgeCells.CellLoops, areaTol: 0.0);

            // 2-edge chain with middle vertex at id 0 (master splits into 2,2 instead of 4).
            Vector2d[] chainPts = { new Vector2d(0, 0), new Vector2d(1, 0), new Vector2d(-1, 0) };
            (int, int)[] chainEdges = { (0, 1), (0, 2) };
            foreach (int[] perm in AllPermutations(3)) {
                DGraph2 gChain = BuildGraph(chainPts, chainEdges, perm);
                var chainCells = new GraphCells2d(gChain);
                chainCells.FindCells();
                Assert.Equal("4", SortedSizes(chainCells.CellLoops));
                AssertValidPlanarCells(gChain, chainCells.CellLoops, areaTol: 0.0);
            }

            // Sparse vertex IDs (genuine deletion holes in 0..MaxVertexID-1) plus a live isolated vertex on figure-8.
            var gSparse = new DGraph2();
            int dummy0 = gSparse.AppendVertex(new Vector2d(10, 10));
            int p = gSparse.AppendVertex(Figure8Points[0]);
            int dummy1 = gSparse.AppendVertex(new Vector2d(20, 20));
            int de = gSparse.AppendEdge(dummy0, dummy1);
            int[] rest = new int[4];
            for (int i = 0; i < 4; ++i)
                rest[i] = gSparse.AppendVertex(Figure8Points[i + 1]);
            int isolated = gSparse.AppendVertex(new Vector2d(30, 30));
            gSparse.RemoveEdge(de, true);
            Assert.False(gSparse.IsVertex(dummy0));
            Assert.False(gSparse.IsVertex(dummy1));
            Assert.True(gSparse.IsVertex(isolated));
            Assert.False(gSparse.IsCompactV);
            Assert.True(gSparse.VertexCount < gSparse.MaxVertexID);
            gSparse.AppendEdge(p, rest[0]); gSparse.AppendEdge(rest[0], rest[1]); gSparse.AppendEdge(rest[1], p);
            gSparse.AppendEdge(p, rest[2]); gSparse.AppendEdge(rest[2], rest[3]); gSparse.AppendEdge(rest[3], p);
            var sparseCells = new GraphCells2d(gSparse);
            sparseCells.FindCells();
            Assert.Equal("3,3,6", SortedSizes(sparseCells.CellLoops));
            AssertValidPlanarCells(gSparse, sparseCells.CellLoops, areaTol: 0.0);

            // 3-petal pinch vertex (revisited 3 times on the outer 9-loop: 3,3,3,9).
            var g3 = new DGraph2();
            int c0 = g3.AppendVertex(Vector2d.Zero);
            for (int k = 0; k < 3; ++k) {
                double a1 = (2 * Math.PI * k) / 3.0;
                double a2 = a1 + Math.PI / 3.0;
                int v1 = g3.AppendVertex(new Vector2d(Math.Cos(a1), Math.Sin(a1)));
                int v2 = g3.AppendVertex(new Vector2d(Math.Cos(a2), Math.Sin(a2)));
                g3.AppendEdge(c0, v1); g3.AppendEdge(v1, v2); g3.AppendEdge(v2, c0);
            }
            var cells3 = new GraphCells2d(g3);
            cells3.FindCells();
            Assert.Equal("3,3,3,9", SortedSizes(cells3.CellLoops));
            AssertValidPlanarCells(g3, cells3.CellLoops, areaTol: 1e-12);
        }

        // Ordinary inputs (no revisited vertices) keep exact loops and exact order, plus single-edge / empty / isolated-vertex graphs.
        [Fact]
        public void OrdinaryPlanarGraphs_AndEdgeCases_KeepExactLoopsAndOrder()
        {
            // 2x2 grid of 4 unit squares (9 vertices, 12 edges -> 4 inner 4-loops + 1 outer 8-loop).
            var g = new DGraph2();
            for (int y = 0; y <= 2; ++y)
                for (int x = 0; x <= 2; ++x)
                    g.AppendVertex(new Vector2d(x, y));
            for (int y = 0; y <= 2; ++y)
                for (int x = 0; x < 2; ++x)
                    g.AppendEdge(y * 3 + x, y * 3 + x + 1);
            for (int y = 0; y < 2; ++y)
                for (int x = 0; x <= 2; ++x)
                    g.AppendEdge(y * 3 + x, (y + 1) * 3 + x);

            var cells = new GraphCells2d(g);
            cells.FindCells();
            Assert.Equal("4,4,4,4,8", SortedSizes(cells.CellLoops));
            AssertValidPlanarCells(g, cells.CellLoops, areaTol: 0.0);

            // Pin exact upstream order on a simple CCW square (all faces simple -> identical to 1.0.324 bit-for-bit).
            var sq = new DGraph2();
            sq.AppendVertex(new Vector2d(0, 0));
            sq.AppendVertex(new Vector2d(1, 0));
            sq.AppendVertex(new Vector2d(1, 1));
            sq.AppendVertex(new Vector2d(0, 1));
            sq.AppendEdge(0, 1); sq.AppendEdge(1, 2); sq.AppendEdge(2, 3); sq.AppendEdge(3, 0);
            var sqCells = new GraphCells2d(sq);
            sqCells.FindCells();
            Assert.Equal(2, sqCells.CellLoops.Count);
            Assert.Equal(new[] { 0, 3, 2, 1 }, sqCells.CellLoops[0]);
            Assert.Equal(new[] { 0, 1, 2, 3 }, sqCells.CellLoops[1]);

            // Single edge -> one 2-loop [0, 1].
            var singleEdge = new DGraph2();
            singleEdge.AppendVertex(new Vector2d(0, 0));
            singleEdge.AppendVertex(new Vector2d(1, 0));
            singleEdge.AppendEdge(0, 1);
            var seCells = new GraphCells2d(singleEdge);
            seCells.FindCells();
            Assert.Single(seCells.CellLoops);
            Assert.Equal(new[] { 0, 1 }, seCells.CellLoops[0]);
            AssertValidPlanarCells(singleEdge, seCells.CellLoops, areaTol: 0.0);

            // Empty graph and isolated vertices -> 0 cells.
            var empty = new DGraph2();
            var emptyCells = new GraphCells2d(empty);
            emptyCells.FindCells();
            Assert.Empty(emptyCells.CellLoops);

            empty.AppendVertex(new Vector2d(0, 0));
            empty.AppendVertex(new Vector2d(1, 1));
            emptyCells.FindCells();
            Assert.Empty(emptyCells.CellLoops);
        }

        // Invariance over Similarity.All() (2D frames):
        // - 2^k exact scales produce bit-identical CellLoops (same order and vertex IDs) and exact mapped polygon vertices.
        // - All frames (including rotation, 1e-3, 1e3, UTM, rotated+scale 1e-3+UTM) produce the same canonical cells.
        [Theory]
        [MemberData(nameof(Similarity.Names2D), MemberType = typeof(Similarity))]
        public void SimilarityAll_Figure8AndSquareWithSpur_BitIdenticalOnPow2AndInvariantAcrossFrames(string name)
        {
            Similarity s = Similarity.ByName(name);

            void CheckCase(Vector2d[] pts, (int a, int b)[] edges, string expectedSizes)
            {
                DGraph2 refG = BuildGraph(pts, edges);
                var refCells = new GraphCells2d(refG);
                refCells.FindCells();

                DGraph2 movedG = BuildGraph(pts, edges, map: s.Apply2d);
                var movedCells = new GraphCells2d(movedG);
                movedCells.FindCells();

                Assert.Equal(expectedSizes, SortedSizes(movedCells.CellLoops));
                AssertValidPlanarCells(movedG, movedCells.CellLoops, areaTol: s.IsExact ? 0.0 : 1e-6);
                Assert.Equal(CanonicalSignature(refCells.CellLoops, null), CanonicalSignature(movedCells.CellLoops, null));

                if (s.IsExact) {
                    Assert.Equal(refCells.CellLoops.Count, movedCells.CellLoops.Count);
                    for (int i = 0; i < refCells.CellLoops.Count; ++i)
                        Assert.Equal(refCells.CellLoops[i], movedCells.CellLoops[i]);
                    List<Polygon2d> refPolys = refCells.CellsToPolygons();
                    List<Polygon2d> movedPolys = movedCells.CellsToPolygons();
                    Assert.Equal(refPolys.Count, movedPolys.Count);
                    for (int i = 0; i < refPolys.Count; ++i) {
                        Assert.Equal(refPolys[i].VertexCount, movedPolys[i].VertexCount);
                        for (int k = 0; k < refPolys[i].VertexCount; ++k) {
                            Vector2d expectedPt = s.Apply2d(refPolys[i][k]);
                            Assert.Equal(BitConverter.DoubleToInt64Bits(expectedPt.x), BitConverter.DoubleToInt64Bits(movedPolys[i][k].x));
                            Assert.Equal(BitConverter.DoubleToInt64Bits(expectedPt.y), BitConverter.DoubleToInt64Bits(movedPolys[i][k].y));
                        }
                    }
                }
            }

            CheckCase(Figure8Points, Figure8Edges, "3,3,6");
            CheckCase(SquareSpurPoints, SquareSpurEdges, "4,6");
        }

        // Reuse: calling FindCells() twice on the same instance is bit-identical, and mutating Graph updates cleanly.
        [Fact]
        public void Reuse_CallingFindCellsTwiceAndAfterGraphMutation_IsCleanAndBitIdentical()
        {
            DGraph2 g = BuildGraph(Figure8Points, Figure8Edges);
            var cells = new GraphCells2d(g);
            cells.FindCells();
            int[][] first = cells.CellLoops.Select(l => (int[])l.Clone()).ToArray();

            cells.FindCells();
            Assert.Equal(first.Length, cells.CellLoops.Count);
            for (int i = 0; i < first.Length; ++i)
                Assert.Equal(first[i], cells.CellLoops[i]);

            // Add a dangling spur at the pinch vertex and rerun on the same instance -> 3,3,8.
            int spur = g.AppendVertex(new Vector2d(0, 2));
            g.AppendEdge(0, spur);
            cells.FindCells();
            Assert.Equal("3,3,8", SortedSizes(cells.CellLoops));
            AssertValidPlanarCells(g, cells.CellLoops, areaTol: 0.0);
        }
    }
}
