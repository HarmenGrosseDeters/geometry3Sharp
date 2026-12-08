using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// Regression, hang-guard, invariance, reuse, and determinism tests for DijkstraGraphDistance
    /// findings R68 (duplicate/queued/frozen AddSeed hang), R66 (ComputeToNode resume), and
    /// R67 (dense late seed and bounded limit checks).
    /// </summary>
    public class DijkstraR66R67R68Tests
    {
        const float Invalid = DijkstraGraphDistance.InvalidValue;
        static readonly TimeSpan HangBudget = TimeSpan.FromSeconds(2);

        static int FloatBits(float f) => BitConverter.ToInt32(BitConverter.GetBytes(f), 0);

        static DijkstraGraphDistance PathGraph(int n, bool sparse)
        {
            Func<int, IEnumerable<int>> nbrs = id => new[] { id - 1, id + 1 }.Where(x => x >= 0 && x < n);
            return new DijkstraGraphDistance(n, sparse, id => true, (a, b) => 1.0f, nbrs);
        }

        static void AssertFinishes(Action a, string what)
        {
            Assert.True(Timed.Finishes(a, HangBudget), what + " did not finish within budget");
        }

        // ---- R68: AddSeed on queued or frozen nodes (hang in sparse Release) ----

        [Theory]
        [InlineData(true)]
        [InlineData(false)]
        public void AddSeed_DuplicateQueuedSeed_ThrowsInBoundedTimeAndPreservesHeap(bool sparse)
        {
            var dj = PathGraph(4, sparse);
            dj.TrackOrder = true;
            dj.AddSeed(0, 0f);

            // On master (sparse Release), the second AddSeed(0, ...) hangs forever in DynamicPriorityQueue.move_up.
            AssertFinishes(() => {
                ArgumentException ex1 = Assert.Throws<ArgumentException>(() => dj.AddSeed(0, 0f));
                Assert.Equal(typeof(DijkstraGraphDistance), ex1.TargetSite?.DeclaringType);

                ArgumentException ex2 = Assert.Throws<ArgumentException>(() => dj.AddSeed(0, 5f));
                Assert.Equal(typeof(DijkstraGraphDistance), ex2.TargetSite?.DeclaringType);

                dj.Compute();
            }, "AddSeed duplicate queued seed");

            Assert.Equal(new[] { 0f, 1f, 2f, 3f }, Enumerable.Range(0, 4).Select(dj.GetDistance).ToArray());
            Assert.Equal(new[] { 0, 1, 2, 3 }, dj.GetOrder());
        }

        [Theory]
        [InlineData(true)]
        [InlineData(false)]
        public void Constructor_DuplicateSeeds_ThrowsInBoundedTime(bool sparse)
        {
            Func<int, IEnumerable<int>> nbrs = id => new[] { id - 1, id + 1 }.Where(x => x >= 0 && x < 4);
            Vector2d[] dupSeeds = { new Vector2d(0, 0), new Vector2d(0, 1) };

            AssertFinishes(() => {
                ArgumentException ex = Assert.Throws<ArgumentException>(() =>
                    new DijkstraGraphDistance(4, sparse, id => true, (a, b) => 1.0f, nbrs, dupSeeds));
                Assert.Equal(typeof(DijkstraGraphDistance), ex.TargetSite?.DeclaringType);
            }, "Constructor duplicate seeds");
        }

        [Theory]
        [InlineData(true)]
        [InlineData(false)]
        public void AddSeed_TentativelyQueuedOrFrozenNode_ThrowsAndPreservesState(bool sparse)
        {
            var dj = PathGraph(4, sparse);
            dj.AddSeed(0, 0f);
            dj.ComputeToMaxDistance(1.5f);
            // Frozen: 0 (dist 0), 1 (dist 1). Queued (not frozen): 2 (prio 2). Unvisited: 3.

            AssertFinishes(() => {
                // Node 2 is currently queued as a tentative neighbour.
                ArgumentException exQueued = Assert.Throws<ArgumentException>(() => dj.AddSeed(2, 0f));
                Assert.Equal(typeof(DijkstraGraphDistance), exQueued.TargetSite?.DeclaringType);
                Assert.False(dj.IsSeed(2));

                // Nodes 0 and 1 are already frozen.
                ArgumentException exFrozen0 = Assert.Throws<ArgumentException>(() => dj.AddSeed(0, 5f));
                Assert.Equal(typeof(DijkstraGraphDistance), exFrozen0.TargetSite?.DeclaringType);
                ArgumentException exFrozen1 = Assert.Throws<ArgumentException>(() => dj.AddSeed(1, 0f));
                Assert.Equal(typeof(DijkstraGraphDistance), exFrozen1.TargetSite?.DeclaringType);
                Assert.False(dj.IsSeed(1));

                // Resume must finish cleanly with untouched distances and paths.
                dj.Compute();
            }, "AddSeed queued or frozen node");

            Assert.Equal(new[] { 0f, 1f, 2f, 3f }, Enumerable.Range(0, 4).Select(dj.GetDistance).ToArray());
            var path = new List<int>();
            Assert.True(dj.GetPathToSeed(3, path));
            Assert.Equal(new[] { 3, 2, 1, 0 }, path);

            // Adding a seed on a frozen node after full Compute() also throws and keeps distances/paths intact.
            AssertFinishes(() => {
                Assert.Throws<ArgumentException>(() => dj.AddSeed(2, 9f));
            }, "AddSeed after full Compute");
            Assert.Equal(2f, dj.GetDistance(2));
            Assert.False(dj.IsSeed(2));

            // Reset clears state so node 0 can be seeded again cleanly.
            dj.Reset();
            dj.AddSeed(0, 0f);
            dj.Compute();
            Assert.Equal(new[] { 0f, 1f, 2f, 3f }, Enumerable.Range(0, 4).Select(dj.GetDistance).ToArray());
        }

        [Theory]
        [InlineData(true)]
        [InlineData(false)]
        public void AddSeed_NodeTouchedByBlockedEdge_WithNonEmptyQueueAndAfterReset_Succeeds(bool sparse)
        {
            // Edge 0-1 is blocked (InvalidValue), edge 0-2 has weight 10.
            // ComputeToMaxDistance(5) leaves node 2 queued (SparseQueue.Count > 0) while node 1 was allocated
            // in SparseNodes without being frozen or queued; adding node 1 as a seed must succeed both on a
            // fresh instance and after Reset() (recycled pooled GraphNode with stale index).
            Func<int, IEnumerable<int>> nbrs = id => id == 0 ? new[] { 1, 2 } : new[] { 0 };
            Func<int, int, float> dist = (a, b) => (a == 1 || b == 1) ? Invalid : 10f;
            var dj = new DijkstraGraphDistance(3, sparse, id => true, dist, nbrs);

            for (int round = 0; round < 2; ++round) {
                if (round > 0)
                    dj.Reset();
                dj.AddSeed(0, 0f);
                dj.ComputeToMaxDistance(5f);
                Assert.Equal(0f, dj.GetDistance(0));
                Assert.Equal(Invalid, dj.GetDistance(1));
                Assert.Equal(Invalid, dj.GetDistance(2));

                dj.AddSeed(1, 0.5f);
                dj.Compute();
                Assert.Equal(0.5f, dj.GetDistance(1));
                Assert.Equal(10f, dj.GetDistance(2));
            }
        }

        [Fact]
        public void AddSeed_DictionaryBackedSparseList_RejectsDuplicateAndAllowsBlockedEdgeNode()
        {
            // nMaxID = 2000 switches SparseObjectList from array-backed to dictionary-backed (>= 1024).
            Func<int, IEnumerable<int>> nbrs = id => id == 10 ? new[] { 1500 } : new[] { 10 };
            var dj = new DijkstraGraphDistance(2000, true, id => true, (a, b) => Invalid, nbrs);
            dj.AddSeed(10, 0f);
            AssertFinishes(() => {
                Assert.Throws<ArgumentException>(() => dj.AddSeed(10, 0f));
                dj.Compute();
            }, "Dictionary-backed duplicate seed");
            Assert.Equal(0f, dj.GetDistance(10));
            Assert.Equal(Invalid, dj.GetDistance(1500));

            dj.AddSeed(1500, 1.25f);
            dj.Compute();
            Assert.Equal(1.25f, dj.GetDistance(1500));
            Assert.Throws<ArgumentException>(() => dj.AddSeed(1500, 0f));
        }

        // ---- R66: ComputeToNode resume (both overloads, both modes) ----

        [Theory]
        [InlineData(true)]
        [InlineData(false)]
        public void ComputeToNode_Int_ThenResume_ComputesRemainingNodes(bool sparse)
        {
            var dj = PathGraph(4, sparse);
            dj.TrackOrder = true;
            dj.AddSeed(0, 0f);
            dj.ComputeToNode(1);

            // Immediately after ComputeToNode(1), observable outputs match master: 0 and 1 frozen, 2 and 3 InvalidValue.
            Assert.Equal(new[] { 0f, 1f, Invalid, Invalid }, Enumerable.Range(0, 4).Select(dj.GetDistance).ToArray());
            Assert.Equal(new[] { 0, 1 }, dj.GetOrder());
            Assert.Equal(1f, dj.MaxDistance);
            Assert.False(dj.GetPathToSeed(2, new List<int>()));

            // Resuming Compute() must reach nodes 2 and 3 (on master they stayed InvalidValue).
            dj.Compute();
            Assert.Equal(new[] { 0f, 1f, 2f, 3f }, Enumerable.Range(0, 4).Select(dj.GetDistance).ToArray());
            var path = new List<int>();
            Assert.True(dj.GetPathToSeed(3, path));
            Assert.Equal(new[] { 3, 2, 1, 0 }, path);
        }

        [Theory]
        [InlineData(true)]
        [InlineData(false)]
        public void ComputeToNode_Predicate_ThenResume_AndCallbackOrderPreserved(bool sparse)
        {
            var events = new List<string>();
            Func<int, IEnumerable<int>> nbrs = id => {
                events.Add("nbrs:" + id);
                return new[] { id - 1, id + 1 }.Where(x => x >= 0 && x < 4);
            };
            var dj = new DijkstraGraphDistance(4, sparse, id => true, (a, b) => 1.0f, nbrs);
            dj.TrackOrder = true;
            dj.AddSeed(0, 0f);
            int hit = dj.ComputeToNode(id => {
                events.Add("term:" + id);
                return id == 1;
            });
            Assert.Equal(1, hit);
            // terminatingNodeF(id) must still run before NeighboursF(id) for every dequeued node (upstream callback order).
            Assert.Equal(new[] { "term:0", "nbrs:0", "term:1", "nbrs:1" }, events);
            Assert.Equal(new[] { 0f, 1f, Invalid, Invalid }, Enumerable.Range(0, 4).Select(dj.GetDistance).ToArray());
            Assert.Equal(new[] { 0, 1 }, dj.GetOrder());

            int hit2 = dj.ComputeToNode(id => id == 3);
            Assert.Equal(3, hit2);
            Assert.Equal(new[] { 0f, 1f, 2f, 3f }, Enumerable.Range(0, 4).Select(dj.GetDistance).ToArray());
            var path = new List<int>();
            Assert.True(dj.GetPathToSeed(3, path));
            Assert.Equal(new[] { 3, 2, 1, 0 }, path);

            // If terminatingNodeF throws, NeighboursF must not have been invoked for that node.
            int nbrsCalled = 0;
            var djThrow = new DijkstraGraphDistance(4, sparse, id => true, (a, b) => 1.0f, id => {
                nbrsCalled++;
                return new[] { id - 1, id + 1 }.Where(x => x >= 0 && x < 4);
            });
            djThrow.AddSeed(0, 0f);
            Assert.Throws<InvalidOperationException>(() => djThrow.ComputeToNode(id => throw new InvalidOperationException("stop")));
            Assert.Equal(0, nbrsCalled);
        }

        // ---- R67: dense late seed and bounded limit checks ----

        [Theory]
        [InlineData(true)]
        [InlineData(false)]
        public void LateSeedBelowMaxValue_ComputeToMaxDistance_GivesTrueDistance(bool sparse)
        {
            var dj = PathGraph(4, sparse);
            dj.AddSeed(0, 0f);
            dj.ComputeToMaxDistance(1.5f);
            Assert.Equal(new[] { 0f, 1f, Invalid, Invalid }, Enumerable.Range(0, 4).Select(dj.GetDistance).ToArray());

            dj.AddSeed(3, 0f);
            dj.ComputeToMaxDistance(10f);
            Assert.Equal(new[] { 0f, 1f, 1f, 0f }, Enumerable.Range(0, 4).Select(dj.GetDistance).ToArray());
            var p2 = new List<int>();
            Assert.True(dj.GetPathToSeed(2, p2));
            Assert.Equal(new[] { 2, 3 }, p2);
            var p3 = new List<int>();
            Assert.True(dj.GetPathToSeed(3, p3));
            Assert.Equal(new[] { 3 }, p3);
        }

        [Theory]
        [InlineData(true)]
        [InlineData(false)]
        public void LateSeedBelowMaxValue_AllComputeMethodsAndTightLimit_MatchSparse(bool sparse)
        {
            // 1. Compute() after late seed
            var d1 = PathGraph(4, sparse);
            d1.AddSeed(0, 0f);
            d1.ComputeToMaxDistance(1.5f);
            d1.AddSeed(3, 0f);
            d1.Compute();
            Assert.Equal(new[] { 0f, 1f, 1f, 0f }, Enumerable.Range(0, 4).Select(d1.GetDistance).ToArray());

            // 2. ComputeToMaxDistance with same limit (1.5 < max_value == 2)
            var d2 = PathGraph(4, sparse);
            d2.AddSeed(0, 0f);
            d2.ComputeToMaxDistance(1.5f);
            d2.AddSeed(3, 0f);
            d2.ComputeToMaxDistance(1.5f);
            Assert.Equal(new[] { 0f, 1f, 1f, 0f }, Enumerable.Range(0, 4).Select(d2.GetDistance).ToArray());

            // 3. ComputeToNode(int, 1.5f) after late seed
            var d3 = PathGraph(4, sparse);
            d3.AddSeed(0, 0f);
            d3.ComputeToMaxDistance(1.5f);
            d3.AddSeed(3, 0f);
            d3.ComputeToNode(2, 1.5f);
            Assert.Equal(new[] { 0f, 1f, 1f, 0f }, Enumerable.Range(0, 4).Select(d3.GetDistance).ToArray());

            // 4. ComputeToNode(Func, 1.5f) after late seed
            var d4 = PathGraph(4, sparse);
            d4.AddSeed(0, 0f);
            d4.ComputeToMaxDistance(1.5f);
            d4.AddSeed(3, 0f);
            Assert.Equal(2, d4.ComputeToNode(id => id == 2, 1.5f));
            Assert.Equal(new[] { 0f, 1f, 1f, 0f }, Enumerable.Range(0, 4).Select(d4.GetDistance).ToArray());
        }

        // ---- Similarity.All() invariance, reuse vs fresh instance, determinism, and sparse == dense bit identity ----

        static DMesh3 MakeGrid(Similarity s)
        {
            DMesh3 m = new GriddedRectGenerator { Width = 1, Height = 1, EdgeVertices = 5 }.Generate().MakeDMesh();
            foreach (int v in m.VertexIndices())
                m.SetVertex(v, s.Apply(m.GetVertex(v)));
            return m;
        }

        static void AssertInstancesBitIdentical(int n, DijkstraGraphDistance expected, DijkstraGraphDistance actual)
        {
            Assert.Equal(FloatBits(expected.MaxDistance), FloatBits(actual.MaxDistance));
            Assert.Equal(expected.GetOrder(), actual.GetOrder());
            for (int v = 0; v < n; ++v) {
                Assert.Equal(FloatBits(expected.GetDistance(v)), FloatBits(actual.GetDistance(v)));
                var pExp = new List<int>();
                var pAct = new List<int>();
                Assert.Equal(expected.GetPathToSeed(v, pExp), actual.GetPathToSeed(v, pAct));
                Assert.Equal(pExp, pAct);
            }
        }

        static float[] RunResumeAndLateSeed(Similarity s, bool sparse, out List<int> order)
        {
            DMesh3 m = MakeGrid(s);
            int n = m.MaxVertexID;
            int lastV = n - 1;
            int midV = n / 2;

            // Step A: ComputeToNode(midV) then resume Compute() must match a fresh single Compute() bit-for-bit.
            var dj = DijkstraGraphDistance.MeshVertices(m, sparse);
            dj.TrackOrder = true;
            dj.AddSeed(0, 0f);
            dj.ComputeToNode(midV);
            dj.Compute();

            var freshSingle = DijkstraGraphDistance.MeshVertices(m, sparse);
            freshSingle.TrackOrder = true;
            freshSingle.AddSeed(0, 0f);
            freshSingle.Compute();
            for (int v = 0; v < n; ++v) {
                Assert.Equal(FloatBits(freshSingle.GetDistance(v)), FloatBits(dj.GetDistance(v)));
                var pFresh = new List<int>();
                var pResumed = new List<int>();
                Assert.True(freshSingle.GetPathToSeed(v, pFresh));
                Assert.True(dj.GetPathToSeed(v, pResumed));
                Assert.Equal(pFresh, pResumed);
            }

            // Step B: Reset and run late-seed sequence; must match a fresh instance running Step B bit-for-bit.
            float limit = (float)(0.6 * s.Scale);
            dj.Reset();
            dj.AddSeed(0, 0f);
            dj.ComputeToMaxDistance(limit);
            dj.AddSeed(lastV, 0f);
            dj.ComputeToMaxDistance(limit);
            dj.Compute();

            var freshLate = DijkstraGraphDistance.MeshVertices(m, sparse);
            freshLate.TrackOrder = true;
            freshLate.AddSeed(0, 0f);
            freshLate.ComputeToMaxDistance(limit);
            freshLate.AddSeed(lastV, 0f);
            freshLate.ComputeToMaxDistance(limit);
            freshLate.Compute();
            AssertInstancesBitIdentical(n, freshLate, dj);

            order = new List<int>(dj.GetOrder());

            return Enumerable.Range(0, n)
                .Select(v => {
                    float d = dj.GetDistance(v);
                    return d == Invalid ? Invalid : (float)(d / s.Scale);
                }).ToArray();
        }

        [Fact]
        public void MeshVertices_AllSimilarities_SparseMatchesDenseBitIdenticalAndDeterministic()
        {
            float[] refSparse = RunResumeAndLateSeed(Similarity.Identity, true, out List<int> refOrder);
            float[] refDense = RunResumeAndLateSeed(Similarity.Identity, false, out List<int> refDenseOrder);
            Assert.Equal(refOrder, refDenseOrder);
            for (int i = 0; i < refSparse.Length; ++i)
                Assert.Equal(FloatBits(refDense[i]), FloatBits(refSparse[i]));

            foreach (Similarity s in Similarity.All()) {
                float[] sp = RunResumeAndLateSeed(s, true, out List<int> spOrder);
                float[] de = RunResumeAndLateSeed(s, false, out List<int> deOrder);
                Assert.Equal(deOrder, spOrder);

                for (int i = 0; i < sp.Length; ++i) {
                    Assert.Equal(FloatBits(de[i]), FloatBits(sp[i]));
                    if (s.IsExact) {
                        Assert.Equal(FloatBits(refSparse[i]), FloatBits(sp[i]));
                    } else {
                        float tol = 1e-4f * (1f + refSparse[i]) + (float)(8 * s.Resolution(1.5));
                        Assert.True(Math.Abs(sp[i] - refSparse[i]) <= tol, $"{s.Name} v{i}: {sp[i]} vs {refSparse[i]}");
                    }
                }
            }
        }
    }
}
