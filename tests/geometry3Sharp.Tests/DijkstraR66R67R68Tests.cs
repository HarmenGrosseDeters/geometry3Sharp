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
        public void AddSeed_DuplicateQueuedSeed_SameDistance_SucceedsInBoundedTime(bool sparse)
        {
            var dj = PathGraph(6, sparse);
            dj.TrackOrder = true;
            dj.AddSeed(2, 0f);

            // On master (sparse Release), the second AddSeed(2, 0f) hangs in DynamicPriorityQueue.move_up;
            // on dense master it gives 2, 1, 0, 1, 2, 3 without throwing.
            AssertFinishes(() => {
                dj.AddSeed(2, 0f);
                dj.Compute();
            }, "AddSeed duplicate queued seed same distance");

            Assert.Equal(new[] { 2f, 1f, 0f, 1f, 2f, 3f }, Enumerable.Range(0, 6).Select(dj.GetDistance).ToArray());
            List<int> order = dj.GetOrder();
            Assert.Equal(6, order.Count);
            Assert.Equal(1, order.Count(id => id == 2));
            Assert.True(dj.IsSeed(2));

            // Duplicate same-distance seeds in the constructor list must also succeed cleanly.
            Func<int, IEnumerable<int>> nbrs = id => new[] { id - 1, id + 1 }.Where(x => x >= 0 && x < 6);
            Vector2d[] dupSeeds = { new Vector2d(2, 0), new Vector2d(2, 0) };
            DijkstraGraphDistance djCtor = null;
            AssertFinishes(() => {
                djCtor = new DijkstraGraphDistance(6, sparse, id => true, (a, b) => 1.0f, nbrs, dupSeeds);
                djCtor.TrackOrder = true;
                djCtor.Compute();
            }, "Constructor duplicate same-distance seeds");
            Assert.Equal(new[] { 2f, 1f, 0f, 1f, 2f, 3f }, Enumerable.Range(0, 6).Select(djCtor.GetDistance).ToArray());
            Assert.Equal(6, djCtor.GetOrder().Count);
        }

        [Theory]
        [InlineData(true)]
        [InlineData(false)]
        public void AddSeed_DuplicateQueuedSeed_DifferentDistances_KeepsSmallerInBothOrders(bool sparse)
        {
            // Larger then smaller then intermediate: must keep 1f (and update stored dense distance so 3f does not overwrite 1f).
            var dj1 = PathGraph(4, sparse);
            dj1.TrackOrder = true;
            AssertFinishes(() => {
                dj1.AddSeed(3, 2f);
                dj1.AddSeed(0, 5f);
                dj1.AddSeed(0, 1f);
                dj1.AddSeed(0, 3f);
                dj1.Compute();
            }, "AddSeed duplicate queued seed decreasing then intermediate");
            Assert.Equal(new[] { 1f, 2f, 3f, 2f }, Enumerable.Range(0, 4).Select(dj1.GetDistance).ToArray());
            Assert.Equal(4, dj1.GetOrder().Count);
            Assert.Equal(0, dj1.GetOrder()[0]);

            // Smaller then larger: must keep 1f.
            var dj2 = PathGraph(4, sparse);
            dj2.TrackOrder = true;
            AssertFinishes(() => {
                dj2.AddSeed(0, 1f);
                dj2.AddSeed(0, 5f);
                dj2.Compute();
            }, "AddSeed duplicate queued seed increasing");
            Assert.Equal(new[] { 1f, 2f, 3f, 4f }, Enumerable.Range(0, 4).Select(dj2.GetDistance).ToArray());
            Assert.Equal(new[] { 0, 1, 2, 3 }, dj2.GetOrder());

            // Constructor seed list with different distances in both orders keeps the smaller seed.
            Func<int, IEnumerable<int>> nbrs = id => new[] { id - 1, id + 1 }.Where(x => x >= 0 && x < 4);
            Vector2d[][] seedLists = {
                new[] { new Vector2d(0, 5), new Vector2d(0, 1) },
                new[] { new Vector2d(0, 1), new Vector2d(0, 5) }
            };
            foreach (Vector2d[] seeds in seedLists) {
                DijkstraGraphDistance djCtor = null;
                AssertFinishes(() => {
                    djCtor = new DijkstraGraphDistance(4, sparse, id => true, (a, b) => 1.0f, nbrs, seeds);
                    djCtor.TrackOrder = true;
                    djCtor.Compute();
                }, "Constructor duplicate different-distance seeds");
                Assert.Equal(new[] { 1f, 2f, 3f, 4f }, Enumerable.Range(0, 4).Select(djCtor.GetDistance).ToArray());
                Assert.Equal(new[] { 0, 1, 2, 3 }, djCtor.GetOrder());
            }
        }

        [Theory]
        [InlineData(true)]
        [InlineData(false)]
        public void AddSeed_TentativelyQueuedOrFrozenNode_ThrowsAndPreservesState(bool sparse)
        {
            var dj = PathGraph(4, sparse);
            dj.TrackOrder = true;
            dj.AddSeed(0, 0f);
            dj.ComputeToMaxDistance(1.5f);
            // Frozen: 0 (dist 0), 1 (dist 1). Queued as neighbour (not frozen): 2 (prio 2). Unvisited: 3.

            AssertFinishes(() => {
                // Node 2 is currently queued as a tentative neighbour.
                ArgumentException exQueued = Assert.Throws<ArgumentException>(() => dj.AddSeed(2, 0f));
                Assert.Equal(typeof(DijkstraGraphDistance), exQueued.TargetSite?.DeclaringType);
                Assert.False(dj.IsSeed(2));

                // Node 1 is frozen at dist 1: smaller seed_dist (0f) throws in both modes.
                ArgumentException exFrozen1 = Assert.Throws<ArgumentException>(() => dj.AddSeed(1, 0f));
                Assert.Equal(typeof(DijkstraGraphDistance), exFrozen1.TargetSite?.DeclaringType);
                Assert.False(dj.IsSeed(1));

                if (sparse) {
                    // Sparse N1: re-seeding a frozen node at >= frozen distance is a no-op (no throw, no Seeds/order change).
                    dj.AddSeed(0, 0f);
                    dj.AddSeed(0, 5f);
                    dj.AddSeed(1, 1f);
                    dj.AddSeed(1, 5f);
                    Assert.False(dj.IsSeed(1));
                } else {
                    // Dense: any frozen node throws (same or larger distance corrupts on dense master).
                    ArgumentException exFrozen0Same = Assert.Throws<ArgumentException>(() => dj.AddSeed(0, 0f));
                    Assert.Equal(typeof(DijkstraGraphDistance), exFrozen0Same.TargetSite?.DeclaringType);
                    ArgumentException exFrozen0Diff = Assert.Throws<ArgumentException>(() => dj.AddSeed(0, 5f));
                    Assert.Equal(typeof(DijkstraGraphDistance), exFrozen0Diff.TargetSite?.DeclaringType);
                }

                // Resume must finish cleanly with untouched distances and paths.
                dj.Compute();
            }, "AddSeed queued or frozen node");

            Assert.Equal(new[] { 0f, 1f, 2f, 3f }, Enumerable.Range(0, 4).Select(dj.GetDistance).ToArray());
            Assert.Equal(new[] { 2, 3 }, dj.GetOrder());
            var path = new List<int>();
            Assert.True(dj.GetPathToSeed(3, path));
            Assert.Equal(new[] { 3, 2, 1, 0 }, path);

            // Re-seeding after full Compute(): sparse >= frozen is a no-op, sparse < frozen and dense always throw.
            AssertFinishes(() => {
                if (sparse) {
                    dj.AddSeed(0, 0f);
                    dj.AddSeed(2, 2f);
                    dj.AddSeed(2, 9f);
                    Assert.Throws<ArgumentException>(() => dj.AddSeed(0, -1f));
                    Assert.Throws<ArgumentException>(() => dj.AddSeed(2, 1.5f));
                    dj.Compute();
                    Assert.Empty(dj.GetOrder());
                } else {
                    Assert.Throws<ArgumentException>(() => dj.AddSeed(0, 0f));
                    Assert.Throws<ArgumentException>(() => dj.AddSeed(2, 9f));
                }
            }, "AddSeed after full Compute");
            Assert.Equal(2f, dj.GetDistance(2));
            Assert.False(dj.IsSeed(2));

            // Exact N1 repro on sparse: Compute(); AddSeed(2, 0); Compute() keeps distances [2,1,0,1,2,3] without repeating node 2.
            if (sparse) {
                var djRepro = PathGraph(6, true);
                djRepro.TrackOrder = true;
                djRepro.AddSeed(2, 0f);
                djRepro.Compute();
                djRepro.AddSeed(2, 0f);
                djRepro.Compute();
                Assert.Equal(new[] { 2f, 1f, 0f, 1f, 2f, 3f }, Enumerable.Range(0, 6).Select(djRepro.GetDistance).ToArray());
                Assert.Empty(djRepro.GetOrder());
            }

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
        public void AddSeed_DictionaryBackedSparseList_UpdatesDuplicateRejectsFrozenAndAllowsBlockedEdgeNode()
        {
            // nMaxID = 2000 switches SparseObjectList from array-backed to dictionary-backed (>= 1024).
            Func<int, IEnumerable<int>> nbrs = id => id == 10 ? new[] { 1500 } : new[] { 10 };
            var dj = new DijkstraGraphDistance(2000, true, id => true, (a, b) => Invalid, nbrs);
            dj.AddSeed(10, 5f);
            AssertFinishes(() => {
                dj.AddSeed(10, 0f);
                dj.Compute();
            }, "Dictionary-backed duplicate seed");
            Assert.Equal(0f, dj.GetDistance(10));
            Assert.Equal(Invalid, dj.GetDistance(1500));

            dj.AddSeed(1500, 1.25f);
            dj.Compute();
            Assert.Equal(1.25f, dj.GetDistance(1500));
            Assert.Throws<ArgumentException>(() => dj.AddSeed(1500, 0f));
        }

        // ---- R66: ComputeToNode resume (both overloads, both modes) with unchanged first-call callbacks ----

        [Theory]
        [InlineData(true)]
        [InlineData(false)]
        public void ComputeToNode_Int_PreservesFirstCallCallbacks_ThenResumeAndReset(bool sparse)
        {
            var events = new List<string>();
            Func<int, bool> filter = id => {
                events.Add("filter:" + id);
                return true;
            };
            Func<int, int, float> dist = (a, b) => {
                events.Add("dist:" + a + "-" + b);
                return 1.0f;
            };
            Func<int, IEnumerable<int>> nbrs = id => {
                events.Add("nbrs:" + id);
                return new[] { id - 1, id + 1 }.Where(x => x >= 0 && x < 4);
            };
            var dj = new DijkstraGraphDistance(4, sparse, filter, dist, nbrs);
            dj.TrackOrder = true;
            dj.AddSeed(0, 0f);
            dj.ComputeToNode(1);

            // First call matches master bit-for-bit AND callback-for-callback: target node 1 is not relaxed yet.
            Assert.Equal(new[] { "nbrs:0", "filter:1", "dist:0-1" }, events);
            Assert.Equal(new[] { 0f, 1f, Invalid, Invalid }, Enumerable.Range(0, 4).Select(dj.GetDistance).ToArray());
            Assert.Equal(new[] { 0, 1 }, dj.GetOrder());
            Assert.Equal(1f, dj.MaxDistance);
            Assert.False(dj.GetPathToSeed(2, new List<int>()));

            // Chained resume via ComputeToNode(2) relaxes node 1 first and stops before relaxing node 2.
            dj.ComputeToNode(2);
            Assert.Equal(new[] { "nbrs:0", "filter:1", "dist:0-1", "nbrs:1", "filter:0", "filter:2", "dist:1-2" }, events);
            Assert.Equal(new[] { 0f, 1f, 2f, Invalid }, Enumerable.Range(0, 4).Select(dj.GetDistance).ToArray());

            // Final resume via Compute() relaxes node 2 and reaches node 3; a second Compute() must not re-relax node 2.
            dj.Compute();
            int eventsAfterComplete = events.Count;
            Assert.Equal(new[] {
                "nbrs:0", "filter:1", "dist:0-1",
                "nbrs:1", "filter:0", "filter:2", "dist:1-2",
                "nbrs:2", "filter:1", "filter:3", "dist:2-3",
                "nbrs:3", "filter:2"
            }, events);
            dj.Compute();
            Assert.Equal(eventsAfterComplete, events.Count);
            Assert.Equal(new[] { 0f, 1f, 2f, 3f }, Enumerable.Range(0, 4).Select(dj.GetDistance).ToArray());
            var path = new List<int>();
            Assert.True(dj.GetPathToSeed(3, path));
            Assert.Equal(new[] { 3, 2, 1, 0 }, path);

            // Resuming via ComputeToMaxDistance after ComputeToNode also relaxes pending target.
            var djMax = PathGraph(4, sparse);
            djMax.AddSeed(0, 0f);
            djMax.ComputeToNode(1);
            djMax.ComputeToMaxDistance(2.5f);
            Assert.Equal(new[] { 0f, 1f, 2f, Invalid }, Enumerable.Range(0, 4).Select(djMax.GetDistance).ToArray());
            djMax.Compute();
            Assert.Equal(new[] { 0f, 1f, 2f, 3f }, Enumerable.Range(0, 4).Select(djMax.GetDistance).ToArray());

            // Exact boundary fMaxDistance == 1.0f freezes node 1 (dist 1.0) and leaves node 2 (dist 2.0) uncomputed.
            var djExactMax = PathGraph(4, sparse);
            djExactMax.AddSeed(0, 0f);
            djExactMax.ComputeToMaxDistance(1.0f);
            Assert.Equal(new[] { 0f, 1f, Invalid, Invalid }, Enumerable.Range(0, 4).Select(djExactMax.GetDistance).ToArray());
            var djExactNode = PathGraph(4, sparse);
            djExactNode.AddSeed(0, 0f);
            djExactNode.ComputeToNode(3, 1.0f);
            Assert.Equal(new[] { 0f, 1f, Invalid, Invalid }, Enumerable.Range(0, 4).Select(djExactNode.GetDistance).ToArray());
            var djExactPred = PathGraph(4, sparse);
            djExactPred.AddSeed(0, 0f);
            Assert.Equal(-1, djExactPred.ComputeToNode(id => id == 3, 1.0f));
            Assert.Equal(new[] { 0f, 1f, Invalid, Invalid }, Enumerable.Range(0, 4).Select(djExactPred.GetDistance).ToArray());

            // Late seed added on unrelaxed neighbour between ComputeToNode(1) and Compute() takes shorter distance.
            var djSeed = PathGraph(4, sparse);
            djSeed.AddSeed(0, 0f);
            djSeed.ComputeToNode(1);
            djSeed.AddSeed(2, 0f);
            djSeed.Compute();
            Assert.Equal(new[] { 0f, 1f, 0f, 1f }, Enumerable.Range(0, 4).Select(djSeed.GetDistance).ToArray());

            // Seed whose queued entry was already improved by another seed has a parent and rejects re-seeding.
            var djImproved = PathGraph(4, sparse);
            djImproved.AddSeed(0, 0f);
            djImproved.AddSeed(2, 10f);
            djImproved.ComputeToMaxDistance(1.5f); // freezes 0, 1; improves queued node 2 from 10 to 2 (parent = 1)
            Assert.Throws<ArgumentException>(() => djImproved.AddSeed(2, 0f));

            // If NeighboursF throws during flush_pending_relax, pending state is already cleared so a follow-up Compute does not re-throw.
            int throwCalls = 0;
            var djFlushThrow = new DijkstraGraphDistance(4, sparse, id => true, (a, b) => 1.0f, id => {
                if (id == 1) {
                    throwCalls++;
                    throw new InvalidOperationException("flush-stop");
                }
                return new[] { id - 1, id + 1 }.Where(x => x >= 0 && x < 4);
            });
            djFlushThrow.AddSeed(0, 0f);
            djFlushThrow.ComputeToNode(1);
            Assert.Equal(0, throwCalls);
            Assert.Throws<InvalidOperationException>(() => djFlushThrow.Compute());
            Assert.Equal(1, throwCalls);
            djFlushThrow.Compute();
            Assert.Equal(1, throwCalls);

            // Reset must clear pending relaxation so node 1 is not relaxed on the next run.
            var resetEvents = new List<string>();
            Func<int, IEnumerable<int>> twoCompNbrs = id => {
                resetEvents.Add("nbrs:" + id);
                if (id == 0) return new[] { 1 };
                if (id == 1) return new[] { 0, 2 };
                if (id == 2) return new[] { 1 };
                return Array.Empty<int>();
            };
            var djReset = new DijkstraGraphDistance(4, sparse, id => true, (a, b) => 1.0f, twoCompNbrs);
            djReset.AddSeed(0, 0f);
            djReset.ComputeToNode(1);
            Assert.Equal(new[] { "nbrs:0" }, resetEvents);
            resetEvents.Clear();
            djReset.Reset();
            djReset.AddSeed(3, 0f);
            djReset.Compute();
            Assert.Equal(new[] { "nbrs:3" }, resetEvents);
            Assert.Equal(new[] { Invalid, Invalid, Invalid, 0f }, Enumerable.Range(0, 4).Select(djReset.GetDistance).ToArray());
        }

        [Theory]
        [InlineData(true)]
        [InlineData(false)]
        public void ComputeToNode_Predicate_PreservesFirstCallCallbacks_ThenResumeAndReset(bool sparse)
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
            // Exact master callback log: stops at term:1 without relaxing node 1's neighbours yet.
            Assert.Equal(new[] { "term:0", "nbrs:0", "term:1" }, events);
            Assert.Equal(new[] { 0f, 1f, Invalid, Invalid }, Enumerable.Range(0, 4).Select(dj.GetDistance).ToArray());
            Assert.Equal(new[] { 0, 1 }, dj.GetOrder());

            int hit2 = dj.ComputeToNode(id => {
                events.Add("term:" + id);
                return id == 3;
            });
            Assert.Equal(3, hit2);
            Assert.Equal(new[] { "term:0", "nbrs:0", "term:1", "nbrs:1", "term:2", "nbrs:2", "term:3" }, events);
            Assert.Equal(new[] { 0f, 1f, 2f, 3f }, Enumerable.Range(0, 4).Select(dj.GetDistance).ToArray());
            var path = new List<int>();
            Assert.True(dj.GetPathToSeed(3, path));
            Assert.Equal(new[] { 3, 2, 1, 0 }, path);

            // Reset must clear pending relaxation set by predicate ComputeToNode.
            var resetEvents = new List<string>();
            Func<int, IEnumerable<int>> twoCompNbrs = id => {
                resetEvents.Add("nbrs:" + id);
                if (id == 0) return new[] { 1 };
                if (id == 1) return new[] { 0, 2 };
                if (id == 2) return new[] { 1 };
                return Array.Empty<int>();
            };
            var djReset = new DijkstraGraphDistance(4, sparse, id => true, (a, b) => 1.0f, twoCompNbrs);
            djReset.AddSeed(0, 0f);
            Assert.Equal(1, djReset.ComputeToNode(id => id == 1));
            resetEvents.Clear();
            djReset.Reset();
            djReset.AddSeed(3, 0f);
            djReset.Compute();
            Assert.Equal(new[] { "nbrs:3" }, resetEvents);
            Assert.Equal(Invalid, djReset.GetDistance(2));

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
