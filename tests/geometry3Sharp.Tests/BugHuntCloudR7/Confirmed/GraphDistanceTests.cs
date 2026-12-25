using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using Xunit;

namespace BugHuntCloudR7
{
    // Red tests of bug hunt wave R7 (issue #3930): core/DijkstraGraphDistance.cs. Not for master before a fix.
    public class GraphDistanceTests
    {
        // path graph 0-1-...-(n-1) with unit edges
        static DijkstraGraphDistance PathGraph(int n, bool sparse)
        {
            Func<int, IEnumerable<int>> nbrs = id => new[] { id - 1, id + 1 }.Where(x => x >= 0 && x < n);
            return new DijkstraGraphDistance(n, sparse, id => true, (a, b) => 1.0f, nbrs);
        }

        // Compute: "Compute distances from seeds to all other ids." GetPathToSeed: "Walk from node fromv back to the
        // (graph-)nearest seed point." By hand on the path 0..5 with the seeds 0 and 5: distance min(i, 5 - i), and the path of 3 is
        // 3,4,5. A refusal (ArgumentException, InvalidOperationException), as for a frozen seed, passes too.
        [Theory]
        [InlineData(false)]
        [InlineData(true)]
        public void SeedAddedAfterALimitedRun_AllDistancesAreToTheNearestSeed(bool sparse)
        {
            var dj = PathGraph(6, sparse);
            dj.AddSeed(0, 0f);
            dj.ComputeToMaxDistance(3f);
            try {
                dj.AddSeed(5, 0f);
                dj.Compute();
            } catch (ArgumentException) {
                return;
            } catch (InvalidOperationException) {
                return;
            }
            var path = new List<int>();
            Assert.True(dj.GetPathToSeed(3, path));
            string got = string.Join(",", Enumerable.Range(0, 6).Select(i => ((int)dj.GetDistance(i)).ToString()).ToArray())
                + " path " + string.Join(",", path.Select(i => i.ToString()).ToArray());
            Assert.Equal("0,1,2,2,1,0 path 3,4,5", got);
        }

        // ComputeToNode: "Compute distances until node_id is frozen, or (optional) max distance is reached. Terminates early".
        // GetDistance: "returns InvalidValue if node was not computed". By hand on the path 0..5, seed 0: node 1 is frozen when the
        // second call starts, so nothing beyond node 2 is computed.
        [Theory]
        [InlineData(false)]
        [InlineData(true)]
        public void ComputeToNode_OfANodeThatIsFrozen_ComputesNothingMore(bool sparse)
        {
            var dj = PathGraph(6, sparse);
            dj.AddSeed(0, 0f);
            dj.ComputeToNode(2);
            Assert.Equal(1f, dj.GetDistance(1));
            Assert.Equal(DijkstraGraphDistance.InvalidValue, dj.GetDistance(5));
            dj.ComputeToNode(1);
            Assert.Equal(DijkstraGraphDistance.InvalidValue, dj.GetDistance(5));
            Assert.Equal(2f, dj.MaxDistance);
        }

        // Reset: "reset internal data structures/etc"; GetOrder: "Get (internal) list of frozen nodes in increasing distance-order."
        // After Reset no node is frozen, so the list is empty (or null, as on a new instance).
        [Theory]
        [InlineData(false)]
        [InlineData(true)]
        public void GetOrder_AfterReset_HasNoNodes(bool sparse)
        {
            var dj = PathGraph(3, sparse);
            dj.TrackOrder = true;
            dj.AddSeed(0, 0f);
            dj.Compute();
            Assert.Equal(new[] { 0, 1, 2 }, dj.GetOrder().ToArray());
            dj.Reset();
            for (int i = 0; i < 3; ++i)
                Assert.Equal(DijkstraGraphDistance.InvalidValue, dj.GetDistance(i));
            List<int> order = dj.GetOrder();
            Assert.Equal(0, order == null ? 0 : order.Count);
        }

        // MaxDistance: "Get the maximum distance encountered during the Compute()". By hand on the path 0..3 with the seeds 0 and 3:
        // the distances are 0,1,1,0, so the maximum of the complete computation is 1.
        [Theory]
        [InlineData(false)]
        [InlineData(true)]
        public void MaxDistance_AfterACompleteCompute_IsTheLargestDistance(bool sparse)
        {
            var dj = PathGraph(4, sparse);
            dj.AddSeed(0, 0f);
            dj.ComputeToMaxDistance(1.5f);
            dj.AddSeed(3, 0f);
            dj.Compute();
            Assert.Equal(new[] { 0f, 1f, 1f, 0f }, Enumerable.Range(0, 4).Select(i => dj.GetDistance(i)).ToArray());
            Assert.Equal(1f, dj.MaxDistance);
        }
    }
}
