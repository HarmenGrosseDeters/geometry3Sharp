using System;
using System.Collections.Generic;
using System.Linq;
using System.Threading;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// The hangs of the 2026-12 upstream audit (docs/ROBUSTNESS_SWEEP.md R59 to R63): each now ends, and ordinary input
    /// gives what it gave before. The reproducers themselves are cases of RobustnessSweepTests.Audit.cs. The tests here run
    /// against the old library too (new-tests-on-base): none of them may grow without bound there, so the reproducers that
    /// allocate until the memory is gone (a walk around a ring, a length of 0 for SplitToTargetLength) are the sweep cases
    /// only, and the splitting of an edge is bounded by a graph that stops it (RunawayGraph).
    /// </summary>
    public class UpstreamAuditHangFixTests
    {
        static readonly TimeSpan Budget = TimeSpan.FromSeconds(2);

        static void AssertFinishes(Action a, string what) => Assert.True(Timed.Finishes(a, Budget), what + " did not finish");

        static DGraph2 Ring(int n)
        {
            var g = new DGraph2();
            for (int i = 0; i < n; ++i) g.AppendVertex(new Vector2d(Math.Cos(i * 2 * Math.PI / n), Math.Sin(i * 2 * Math.PI / n)));
            for (int i = 0; i < n; ++i) g.AppendEdge(i, (i + 1) % n);
            return g;
        }

        /// <summary> a graph whose edge splits end in an exception after a limit: a splitting that never ends fails here, not by the memory </summary>
        sealed class RunawayGraph : DGraph2
        {
            int splits;
            protected override int append_new_split_vertex(int a, int b)
            {
                if (++splits > 5000) throw new InvalidOperationException("the splitting does not end");
                return base.append_new_split_vertex(a, b);
            }
        }

        static RunawayGraph RunawayRing(int n)
        {
            var g = new RunawayGraph();
            for (int i = 0; i < n; ++i) g.AppendVertex(new Vector2d(Math.Cos(i * 2 * Math.PI / n), Math.Sin(i * 2 * Math.PI / n)));
            for (int i = 0; i < n; ++i) g.AppendEdge(i, (i + 1) % n);
            return g;
        }

        // ---- R59 DGraph2Util.WalkToNextNonRegularVtx (the ring: sweep case "ring of valence-2 vertices") ----

        [Fact]
        public void WalkToNextNonRegularVtx_ToAJunction_Unchanged()
        {
            // a ring 0..5 with a spur 3-6: from 0 towards 1 the walk ends at the junction 3, the other way round at 3 too
            DGraph2 g = Ring(6);
            int s = g.AppendVertex(new Vector2d(3, 0));
            g.AppendEdge(3, s);
            Assert.Equal(new[] { 0, 1, 2, 3 }, DGraph2Util.WalkToNextNonRegularVtx(g, 0, g.FindEdge(0, 1)).ToArray());
            Assert.Equal(new[] { 0, 5, 4, 3 }, DGraph2Util.WalkToNextNonRegularVtx(g, 0, g.FindEdge(0, 5)).ToArray());
            // an open chain ends at its end vertex
            Assert.Equal(new[] { 3, 6 }, DGraph2Util.WalkToNextNonRegularVtx(g, 3, g.FindEdge(3, s)).ToArray());
        }

        [Fact]
        public void WalkToNextNonRegularVtx_Ring_EndsBackAtTheStart()
        {
            // a ring of regular vertices has no junction: the walk goes once round and ends at its start vertex, the closing
            // vertex included. (On the old library the walk never ends and its path grows until the memory is gone: it runs on
            // a thread that is given 200 ms, and a runaway is stopped by cutting the ring, so the memory stays bounded.)
            DGraph2 g = Ring(6);
            List<int> path = null;
            var started = new ManualResetEventSlim(false);
            var walker = new Thread(() => { started.Set(); path = DGraph2Util.WalkToNextNonRegularVtx(g, 0, g.FindEdge(0, 1)); }) { IsBackground = true };
            walker.Start();
            started.Wait();
            bool ended = walker.Join(200);
            if (!ended) {
                g.RemoveEdge(g.FindEdge(3, 4), true);     // (the old walk then reaches the open end and stops)
                walker.Join(5000);
            }
            Assert.True(ended, "the walk around a ring did not end");
            Assert.Equal(new[] { 0, 1, 2, 3, 4, 5, 0 }, path.ToArray());
        }

        // ---- R60 Polygon2dBoxTree ----

        [Fact]
        public void Polygon2dBoxTree_EmptyPolygon_FindsNothing()
        {
            Polygon2dBoxTree tree = null;
            AssertFinishes(() => tree = new Polygon2dBoxTree(new Polygon2d()), "the tree of an empty polygon");
            Assert.Equal(double.MaxValue, tree.SquaredDistance(Vector2d.Zero, out int seg, out double t));
            Assert.Equal(-1, seg);
        }

        [Fact]
        public void Polygon2dBoxTree_OneVertex_FindsTheSingleVertex()
        {
            var pt = new Vector2d(1, 2);
            var tree = new Polygon2dBoxTree(new Polygon2d(new[] { pt }));
            Assert.Equal(5.0, tree.SquaredDistance(Vector2d.Zero, out int seg, out double t));
            Assert.Equal(0, seg);
            Assert.Equal(0.0, t);
            Assert.Equal(pt, tree.NearestPoint(Vector2d.Zero));
        }

        [Fact]
        public void Polygon2dBoxTree_SameAsBruteForce_AndInvariant()
        {
            // 2 to 20 vertices (odd and even layer counts); exact under the power-of-two scales, close under the others
            var rnd = new Random(7);
            for (int nv = 2; nv <= 20; ++nv) {
                var pts = Enumerable.Range(0, nv).Select(i => new Vector2d(rnd.NextDouble(), rnd.NextDouble())).ToList();
                var q = new Vector2d(rnd.NextDouble() * 3 - 1, rnd.NextDouble() * 3 - 1);
                var poly = new Polygon2d(pts);
                double brute = Enumerable.Range(0, nv).Min(i => poly.Segment(i).DistanceSquared(q));
                double d = new Polygon2dBoxTree(poly).DistanceSquared(q);
                Assert.True(Math.Abs(d - brute) <= 1e-15 * Math.Max(1, brute), $"{nv} vertices: {d} vs {brute}");
                foreach (Similarity s in Similarity.All2D()) {
                    var tp = new Polygon2d(pts.Select(s.Apply2d));
                    double ds = new Polygon2dBoxTree(tp).DistanceSquared(s.Apply2d(q)) / (s.Scale * s.Scale);
                    if (s.IsExact)
                        Assert.Equal(d, ds);
                    else
                        Assert.True(Math.Abs(ds - d) <= 1e-5, $"{s.Name}, {nv} vertices: {ds} vs {d}");     // (the coordinates resolve about 1e-6 at 1e-3 and UTM)
                }
            }
        }

        // ---- R61 DGraph2Resampler.SplitToMaxEdgeLength ----

        [Fact]
        public void SplitToMaxEdgeLength_EdgeOfOneUlp_IsLeft()
        {
            var g = new RunawayGraph();
            // x has an odd last mantissa bit, so the midpoint of x and x + 1 ulp rounds (ties to even) onto the UPPER end point:
            // both end points must be checked, not only the lower one
            long bits = BitConverter.DoubleToInt64Bits(1e6);
            if ((bits & 1) == 0) ++bits;
            double x = BitConverter.Int64BitsToDouble(bits), x1 = BitConverter.Int64BitsToDouble(bits + 1);
            Assert.Equal(x1, 0.5 * (x + x1));
            g.AppendVertex(new Vector2d(x, 0)); g.AppendVertex(new Vector2d(x1, 0));
            g.AppendEdge(0, 1);
            AssertFinishes(() => new DGraph2Resampler(g).SplitToMaxEdgeLength(1e-12), "splitting an edge of one ulp");
            Assert.Equal(2, g.VertexCount);
            Assert.Equal(1, g.EdgeCount);
        }

        [Theory]
        [InlineData(0.0)]
        [InlineData(-1.0)]
        [InlineData(double.NegativeInfinity)]
        public void SplitToMaxEdgeLength_NonPositiveLength_Throws(double len)
        {
            DGraph2 g = RunawayRing(4);
            bool threw = false;
            AssertFinishes(() => { try { new DGraph2Resampler(g).SplitToMaxEdgeLength(len); } catch (ArgumentException) { threw = true; } }, "SplitToMaxEdgeLength(" + len + ")");
            Assert.True(threw);
            Assert.Equal(4, g.VertexCount);
        }

        [Fact]
        public void SplitToMaxEdgeLength_EdgeOfTwoUlps_SplitsAsBefore()
        {
            // 2 ulps with fMaxLen 0.6 ulp: halved into two edges of 1 ulp, each split once more (a midpoint rounds onto an end
            // point, and 1 ulp is not above 2 fMaxLen, so the halves are not split again): 5 vertices, as before
            double x = 1e6, ulp = BitConverter.Int64BitsToDouble(BitConverter.DoubleToInt64Bits(x) + 1) - x;
            var g = new DGraph2();
            g.AppendVertex(new Vector2d(x, 0)); g.AppendVertex(new Vector2d(x + 2 * ulp, 0));
            g.AppendEdge(0, 1);
            new DGraph2Resampler(g).SplitToMaxEdgeLength(0.6 * ulp);
            Assert.Equal(5, g.VertexCount);
        }

        [Fact]
        public void SplitToMaxEdgeLength_HalvesOfOneUlp_AreNotSplitAgain()
        {
            // 2 ulps with fMaxLen 0.4 ulp: the edge is halved, its halves (1 ulp, above 2 fMaxLen) cannot get shorter, so the
            // queue leaves them: 3 vertices (the queue must check the progress as the first pass does)
            double x = 1e6, ulp = BitConverter.Int64BitsToDouble(BitConverter.DoubleToInt64Bits(x) + 1) - x;
            var g = new RunawayGraph();
            g.AppendVertex(new Vector2d(x, 0)); g.AppendVertex(new Vector2d(x + 2 * ulp, 0));
            g.AppendEdge(0, 1);
            AssertFinishes(() => new DGraph2Resampler(g).SplitToMaxEdgeLength(0.4 * ulp), "splitting the halves of one ulp");
            Assert.Equal(3, g.VertexCount);
        }

        [Fact]
        public void SplitToMaxEdgeLength_ZeroWithNothingToSplit_ReturnsAsBefore()
        {
            new DGraph2Resampler(new DGraph2()).SplitToMaxEdgeLength(0);
            var g = new DGraph2();
            g.AppendVertex(new Vector2d(1, 1)); g.AppendVertex(new Vector2d(1, 1));
            g.AppendEdge(0, 1);
            new DGraph2Resampler(g).SplitToMaxEdgeLength(0);
            Assert.Equal(2, g.VertexCount);
        }

        [Fact]
        public void SplitToMaxEdgeLength_NaN_DoesNothingAsBefore()
        {
            DGraph2 g = Ring(4);
            new DGraph2Resampler(g).SplitToMaxEdgeLength(double.NaN);
            Assert.Equal(4, g.VertexCount);
        }

        [Fact]
        public void SplitToMaxEdgeLength_Square_SplitsAndIsInvariant()
        {
            // a unit square with edges of 1 and fMaxLen 0.3: every edge into 4 (midpoints of midpoints)
            Vector2d[] sq = { new Vector2d(0, 0), new Vector2d(1, 0), new Vector2d(1, 1), new Vector2d(0, 1) };
            List<Vector2d> Run(Similarity s) {
                var g = new DGraph2();
                foreach (var p in sq) g.AppendVertex(s.Apply2d(p));
                for (int i = 0; i < 4; ++i) g.AppendEdge(i, (i + 1) % 4);
                new DGraph2Resampler(g).SplitToMaxEdgeLength(s.ApplyLength(0.3));
                foreach (int e in g.EdgeIndices()) { Index2i ev = g.GetEdgeV(e); Assert.True(g.GetVertex(ev.a).Distance(g.GetVertex(ev.b)) <= s.ApplyLength(0.3) * (1 + 1e-12)); }
                return g.VertexIndices().Select(v => s.Inverse2d(g.GetVertex(v))).ToList();
            }
            List<Vector2d> baseline = Run(Similarity.Identity);
            Assert.Equal(16, baseline.Count);
            foreach (Similarity s in Similarity.All2D()) {
                List<Vector2d> r = Run(s);
                Assert.Equal(baseline.Count, r.Count);
                for (int i = 0; i < r.Count; ++i)
                    if (s.IsExact) Assert.Equal(baseline[i], r[i]);
                    else Assert.True(baseline[i].Distance(r[i]) < 1e-6, s.Name);
            }
        }

        // ---- R62 CurveUtils2 ----

        static Polygon2d StallPolygon()
        {
            // vertex 0 is at 1 + 2^-52 (odd last bit); half a step towards the neighbours' midpoint at 1 + 3 * 2^-52 lands at
            // 1 + 2^-51, and halving back towards vertex 0 rounds (ties to even) to 1 + 2^-51 again
            double a = 1 + 3 * Math.Pow(2, -52);
            return new Polygon2d(new[] { new Vector2d(1 + Math.Pow(2, -52), 0), new Vector2d(a, -1), new Vector2d(a, 1) });
        }

        [Theory]
        [InlineData(true)]
        [InlineData(false)]
        public void LaplacianSmoothConstrained_StalledHalving_KeepsTheVertex(bool perVertex)
        {
            Polygon2d poly = StallPolygon();
            Vector2d v0 = poly[0];
            AssertFinishes(() => CurveUtils2.LaplacianSmoothConstrained(poly, 0.5, 1, 0, true, true, perVertex), "LaplacianSmoothConstrained");
            Assert.Equal(v0, poly[0]);
        }

        [Fact]
        public void LaplacianSmoothConstrained_Ordinary_HalvesAsBefore()
        {
            // a square of side 1 with one corner pulled out to (1.5, 1.5): alpha 1 moves it to its neighbours' midpoint
            // (0.5, 0.5); max_dist 0.1 halves that step four times, to 1/16 of it
            var poly = new Polygon2d(new[] { new Vector2d(0, 0), new Vector2d(1, 0), new Vector2d(1.5, 1.5), new Vector2d(0, 1) });
            CurveUtils2.LaplacianSmoothConstrained(poly, 1, 1, 0.1, true, true);
            Assert.Equal(new Vector2d(1.4375, 1.4375), poly[2]);
            Assert.True(poly[2].Distance(new Vector2d(1.5, 1.5)) <= 0.1);
        }

        [Fact]
        public void LaplacianSmoothConstrained_StallCheck_ComparesBothCoordinates()
        {
            // vertex 0 at (0, 0), its neighbours' midpoint (0, 3): the step is halved 3 -> 0.375 (within 0.5) in y only; x
            // stays 0 all along, so a stall test on x alone would keep the vertex
            var poly = new Polygon2d(new[] { new Vector2d(0, 0), new Vector2d(1, 3), new Vector2d(-1, 3) });
            CurveUtils2.LaplacianSmoothConstrained(poly, 1, 1, 0.5, true, true);
            Assert.Equal(new Vector2d(0, 0.375), poly[0]);
            // and the same with the axes swapped: y stays 0 all along, x is halved
            var swapped = new Polygon2d(new[] { new Vector2d(0, 0), new Vector2d(3, 1), new Vector2d(3, -1) });
            CurveUtils2.LaplacianSmoothConstrained(swapped, 1, 1, 0.5, true, true);
            Assert.Equal(new Vector2d(0.375, 0), swapped[0]);
        }

        [Fact]
        public void LaplacianSmoothConstrained_IsInvariant()
        {
            var pts = new[] { new Vector2d(0, 0), new Vector2d(1, 0), new Vector2d(1.5, 1.5), new Vector2d(0, 1), new Vector2d(-0.5, 0.5) };
            Polygon2d Run(Similarity s) {
                var poly = new Polygon2d(pts.Select(s.Apply2d));
                CurveUtils2.LaplacianSmoothConstrained(poly, 0.7, 3, s.ApplyLength(0.2), true, true);
                return poly;
            }
            Polygon2d baseline = Run(Similarity.Identity);
            foreach (Similarity s in Similarity.All2D()) {
                if (!s.IsExact) continue;       // (the number of halvings is a threshold: a rounded copy may take one more or less)
                Polygon2d r = Run(s);
                for (int i = 0; i < r.VertexCount; ++i)
                    Assert.Equal(baseline[i], s.Inverse2d(r[i]));
            }
        }

        [Fact]
        public void SplitToTargetLength_EmptyPolygon_ReturnsEmpty_AndNothingToSplitIsAsBefore()
        {
            Polygon2d sq = Polygon2d.MakeRectangle(Vector2d.Zero, 1, 1);
            Assert.Equal(0, CurveUtils2.SplitToTargetLength(new Polygon2d(), 1).VertexCount);
            // nothing to split (one vertex, or coincident vertices) with length 0: returned as before
            Assert.Equal(1, CurveUtils2.SplitToTargetLength(new Polygon2d(new[] { new Vector2d(1, 2) }), 0).VertexCount);
            Assert.Equal(3, CurveUtils2.SplitToTargetLength(new Polygon2d(new[] { new Vector2d(1, 2), new Vector2d(1, 2), new Vector2d(1, 2) }), 0).VertexCount);
            // a negative, NaN or negative-zero length was no hang and stays as it was: the polygon itself (-0 gave no split,
            // as steps = int.MinValue; only +0, int.MaxValue steps, is refused: the sweep case "length 0")
            Assert.Equal(4, CurveUtils2.SplitToTargetLength(sq, -1).VertexCount);
            Assert.Equal(4, CurveUtils2.SplitToTargetLength(sq, double.NaN).VertexCount);
            Assert.Equal(4, CurveUtils2.SplitToTargetLength(sq, -0.0).VertexCount);
        }

        [Fact]
        public void SplitToTargetLength_Square_IsInvariant()
        {
            Vector2d[] sq = { new Vector2d(0, 0), new Vector2d(1, 0), new Vector2d(1, 1), new Vector2d(0, 1) };
            Polygon2d baseline = CurveUtils2.SplitToTargetLength(new Polygon2d(sq), 0.3);
            Assert.Equal(16, baseline.VertexCount);
            foreach (Similarity s in Similarity.All2D()) {
                Polygon2d r = CurveUtils2.SplitToTargetLength(new Polygon2d(sq.Select(s.Apply2d)), s.ApplyLength(0.3));
                Assert.Equal(baseline.VertexCount, r.VertexCount);
                for (int i = 0; i < r.VertexCount; ++i)
                    if (s.IsExact) Assert.Equal(baseline[i], s.Inverse2d(r[i]));
                    else Assert.True(baseline[i].Distance(s.Inverse2d(r[i])) < 1e-6, s.Name);
            }
        }

        [Fact]
        public void LaplacianSmooth_EmptyList_IsNoOp_OneVertexDoesNothing()
        {
            var empty = new List<Vector2d>();
            CurveUtils2.LaplacianSmooth(empty, 0.5, 3, false);
            Assert.Empty(empty);
            var one = new List<Vector2d> { new Vector2d(1, 2) };
            CurveUtils2.LaplacianSmooth(one, 0.5, 3, false);
            Assert.Equal(new Vector2d(1, 2), one[0]);
        }

        // ---- R63 TriangleBinsGrid2d ----

        [Fact]
        public void TriangleBinsGrid2d_TriangleOutsideBounds_ThrowsAndLeavesTheGridUsable()
        {
            // a triangle whose bins do not exist throws (as before) before any bin is changed, and releases the lock: the next
            // call, from this or another thread, works. (On the old library the lock stays taken: the next call on the same thread
            // throws LockRecursionException, and on another thread it spins forever.)
            var grid = new TriangleBinsGrid2d(new AxisAlignedBox2d(0, 0, 1, 1), 4);
            Vector2d a = new Vector2d(100, 100), b = new Vector2d(101, 100), c = new Vector2d(100, 101);
            Assert.Throws<ArgumentOutOfRangeException>(() => grid.InsertTriangle(0, ref a, ref b, ref c));
            Vector2d p = new Vector2d(0.1, 0.1), q = new Vector2d(0.2, 0.1), r = new Vector2d(0.1, 0.2);
            AssertFinishes(() => grid.InsertTriangle(1, ref p, ref q, ref r), "the next insert");
            bool threw = false;
            AssertFinishes(() => { try { grid.RemoveTriangle(0, ref a, ref b, ref c); } catch (ArgumentOutOfRangeException) { threw = true; } }, "removing it");
            Assert.True(threw);
            var found = new HashSet<int>();
            grid.FindTrianglesInRange(new AxisAlignedBox2d(0, 0, 1, 1), found);
            Assert.Equal(new[] { 1 }, found.ToArray());
        }

        [Fact]
        public void TriangleBinsGrid2d_ThrowingInserts_FromManyThreads_DoNotBlockTheOthers()
        {
            // every thread inserts valid triangles and some that throw; each throw releases the lock
            var grid = new TriangleBinsGrid2d(new AxisAlignedBox2d(0, 0, 1, 1), 8);
            const int threads = 4, per = 40;
            int thrown = 0, unexpected = 0;
            bool finished = Timed.Finishes(() => {
                var ts = new List<Thread>();
                for (int t = 0; t < threads; ++t) {
                    int tt = t;
                    var th = new Thread(() => {
                        for (int i = 0; i < per; ++i) {
                            double x = 0.01 + 0.2 * tt + 0.004 * i, y = 0.5;
                            Vector2d a = new Vector2d(x, y), b = new Vector2d(x + 0.001, y), c = new Vector2d(x, y + 0.001);
                            try {
                                grid.InsertTriangle(tt * 1000 + i, ref a, ref b, ref c);
                                Vector2d fa = new Vector2d(100, 100), fb = new Vector2d(101, 100), fc = new Vector2d(100, 101);
                                try { grid.InsertTriangle(-1, ref fa, ref fb, ref fc); } catch (ArgumentOutOfRangeException) { Interlocked.Increment(ref thrown); }
                            } catch (Exception) { Interlocked.Increment(ref unexpected); }     // (the old library: LockRecursionException; it must not end the test host)
                        }
                    }) { IsBackground = true };
                    ts.Add(th); th.Start();
                }
                foreach (var th in ts) th.Join();
            }, Budget, TimeSpan.FromSeconds(20));      // (a thread that spins on a lock nobody releases uses no time of the joining thread)
            Assert.True(finished, "inserting from several threads, some of them throwing, did not finish");
            Assert.Equal(0, unexpected);
            Assert.Equal(threads * per, thrown);
            var found = new HashSet<int>();
            grid.FindTrianglesInRange(new AxisAlignedBox2d(0, 0, 1, 1), found);
            Assert.Equal(threads * per, found.Count);
            Assert.DoesNotContain(-1, found);
        }

        [Fact]
        public void TriangleBinsGrid2d_TriangleRightOfBounds_KeepsTheBinsOfBefore()
        {
            // cells of 0.25 with a half-cell margin: x in [1.4, 1.45] is column 6 = bins_x, which wraps to column 0 of the
            // next row (y in [0.375, 0.625)), as it always did (unchanged)
            var grid = new TriangleBinsGrid2d(new AxisAlignedBox2d(0, 0, 1, 1), 4);
            Vector2d a = new Vector2d(1.4, 0.3), b = new Vector2d(1.45, 0.3), c = new Vector2d(1.4, 0.35);
            grid.InsertTriangle(7, ref a, ref b, ref c);
            var found = new HashSet<int>();
            grid.FindTrianglesInRange(new AxisAlignedBox2d(0, 0.45, 0.05, 0.5), found);
            Assert.Equal(new[] { 7 }, found.ToArray());
        }

        [Fact]
        public void TriangleBinsGrid2d_TriangleReachingTheLastBin_KeepsTheBinsOfBefore()
        {
            // 6 x 6 bins (cells of 0.25 with a margin of half a cell). The second triangle is in the top row (y = 1.2),
            // outside the queried cells up to (1, 1), and reaches column 6 = bins_x (index 36, one past the last bin but
            // inside the 2048-entry storage). The old block-backed DVector returned 2 only because uninitialized spare
            // entries held 0 and mapped index 36 to bin 0; now spare entries are empty lists, so the query returns {1}.
            var grid = new TriangleBinsGrid2d(new AxisAlignedBox2d(0, 0, 1, 1), 4);
            Vector2d a1 = new Vector2d(0.1, 0.1), b1 = new Vector2d(0.12, 0.1), c1 = new Vector2d(0.1, 0.12);
            Vector2d a2 = new Vector2d(0.05, 1.2), b2 = new Vector2d(1.42, 1.2), c2 = new Vector2d(0.05, 1.22);
            grid.InsertTriangle(1, ref a1, ref b1, ref c1);
            grid.InsertTriangle(2, ref a2, ref b2, ref c2);
            var found = new HashSet<int>();
            grid.FindTrianglesInRange(new AxisAlignedBox2d(0, 0, 1, 1), found);
            Assert.Equal(new[] { 1 }, found.OrderBy(x => x).ToArray());
            grid.RemoveTriangle(2, ref a2, ref b2, ref c2);
            found.Clear();
            grid.FindTrianglesInRange(new AxisAlignedBox2d(0, 0, 1, 1), found);
            Assert.Equal(new[] { 1 }, found.ToArray());
        }

        [Fact]
        public void TriangleBinsGrid2d_LastIndexAtTheEndOfTheStorage_IsTheLimit()
        {
            // 36 bins live in one block of 2048 entries: bin 2047 (column 1 of row 341) is storage, bin 2048 (column 2) is not
            var grid = new TriangleBinsGrid2d(new AxisAlignedBox2d(0, 0, 1, 1), 4);
            Vector2d a = new Vector2d(0.35, 85.25), b = new Vector2d(0.36, 85.25), c = new Vector2d(0.35, 85.26);
            grid.InsertTriangle(5, ref a, ref b, ref c);
            grid.RemoveTriangle(5, ref a, ref b, ref c);
            Vector2d d = new Vector2d(0.6, 85.25), e = new Vector2d(0.61, 85.25), f = new Vector2d(0.6, 85.26);
            Assert.Throws<ArgumentOutOfRangeException>(() => grid.InsertTriangle(6, ref d, ref e, ref f));
            // a triangle that starts in bin 0 and ends at bin 2048 throws before any bin is changed (master inserted it into the
            // bins before the one that threw)
            Vector2d h1 = new Vector2d(0.05, 0.05), h2 = new Vector2d(0.6, 0.05), h3 = new Vector2d(0.6, 85.25);
            Assert.Throws<ArgumentOutOfRangeException>(() => grid.InsertTriangle(8, ref h1, ref h2, ref h3));
            var inGrid = new HashSet<int>();
            grid.FindTrianglesInRange(new AxisAlignedBox2d(0, 0, 1, 1), inGrid);
            Assert.Empty(inGrid);
            // and the first bin: index -1 (column 5 of row -1) is outside, index 0 is inside
            Vector2d g1 = new Vector2d(1.25, -0.25), g2 = new Vector2d(1.26, -0.25), g3 = new Vector2d(1.25, -0.24);
            Assert.Throws<ArgumentOutOfRangeException>(() => grid.InsertTriangle(7, ref g1, ref g2, ref g3));
        }

        [Theory]
        [InlineData(0.5, 1e9)]
        [InlineData(0.5, -1e9)]
        [InlineData(1e300, 1e300)]
        public void TriangleBinsGrid2d_FarTriangle_ThrowsWithoutChangingTheGrid(double x, double y)
        {
            var grid = new TriangleBinsGrid2d(new AxisAlignedBox2d(0, 0, 1, 1), 4);
            Vector2d a = new Vector2d(x, y), b = new Vector2d(x + 0.1, y), c = new Vector2d(x, y + 0.1);
            bool threw = false;
            AssertFinishes(() => { try { grid.InsertTriangle(3, ref a, ref b, ref c); } catch (ArgumentOutOfRangeException) { threw = true; } }, "a far triangle");
            Assert.True(threw);
            var found = new HashSet<int>();
            grid.FindTrianglesInRange(new AxisAlignedBox2d(0, 0, 1, 1), found);
            Assert.Empty(found);
        }

        static bool Inside(Vector2d[] t, Vector2d p)
        {
            double a = (t[1] - t[0]).DotPerp(p - t[0]), b = (t[2] - t[1]).DotPerp(p - t[1]), c = (t[0] - t[2]).DotPerp(p - t[2]);
            return (a >= 0 && b >= 0 && c >= 0) || (a <= 0 && b <= 0 && c <= 0);
        }

        [Fact]
        public void TriangleBinsGrid2d_InsideBounds_FindsTheSameTriangles_AndIsInvariant()
        {
            // the triangles of a 6x6 grid of the unit square; each centroid finds its own triangle
            var tris = new List<Vector2d[]>();
            for (int i = 0; i < 6; ++i)
                for (int j = 0; j < 6; ++j) {
                    Vector2d p00 = new Vector2d(i, j) / 6, p10 = new Vector2d(i + 1, j) / 6, p01 = new Vector2d(i, j + 1) / 6, p11 = new Vector2d(i + 1, j + 1) / 6;
                    tris.Add(new[] { p00, p10, p11 }); tris.Add(new[] { p00, p11, p01 });
                }
            foreach (Similarity s in Similarity.All2D()) {
                var t = tris.Select(x => x.Select(s.Apply2d).ToArray()).ToList();
                var bounds = new AxisAlignedBox2d(false);
                foreach (var x in t) foreach (var v in x) bounds.Contain(v);
                var grid = new TriangleBinsGrid2d(bounds, 8);
                for (int k = 0; k < t.Count; ++k) grid.InsertTriangle(k, ref t[k][0], ref t[k][1], ref t[k][2]);
                for (int k = 0; k < t.Count; ++k) {
                    Vector2d cen = (t[k][0] + t[k][1] + t[k][2]) / 3;
                    int found = grid.FindContainingTriangle(cen, (id, pt) => Inside(t[id], pt));
                    Assert.True(found == k, $"{s.Name}: triangle {k} found {found}");
                }
            }
        }
    }
}
