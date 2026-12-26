using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// DijkstraGraphDistance (#3930): a seed added after a run that stopped early, ComputeToNode of a node that is
    /// already computed, and GetOrder after Reset.
    /// </summary>
    public class DijkstraLateSeedTests
    {
        const float Invalid = DijkstraGraphDistance.InvalidValue;

        // path graph 0-1-...-(n-1) with unit edges
        static DijkstraGraphDistance PathGraph(int n, bool sparse, Func<int, bool> filter = null, List<string> calls = null)
        {
            Func<int, IEnumerable<int>> nbrs = id => new[] { id - 1, id + 1 }.Where(x => x >= 0 && x < n);
            return new DijkstraGraphDistance(n, sparse, filter ?? (id => true),
                (a, b) => { calls?.Add(a + "-" + b); return 1.0f; }, nbrs);
        }

        static float[] Distances(DijkstraGraphDistance dj, int n) => Enumerable.Range(0, n).Select(dj.GetDistance).ToArray();

        static int[] PathToSeed(DijkstraGraphDistance dj, int from)
        {
            var path = new List<int>();
            Assert.True(dj.GetPathToSeed(from, path));
            return path.ToArray();
        }

        [Theory]
        [InlineData(false)]
        [InlineData(true)]
        public void SeedAddedAfterALimitedRun_GivesDistancesToTheNearestSeed(bool sparse)
        {
            var dj = PathGraph(6, sparse);
            dj.AddSeed(0, 0f);
            dj.ComputeToMaxDistance(3f);
            dj.AddSeed(5, 0f);
            // the results of the run before are still there until the next run
            Assert.Equal(new[] { 0f, 1f, 2f, 3f, Invalid, Invalid }, Distances(dj, 6));
            dj.Compute();
            Assert.Equal(new[] { 0f, 1f, 2f, 2f, 1f, 0f }, Distances(dj, 6));
            Assert.Equal(new[] { 3, 4, 5 }, PathToSeed(dj, 3));
        }

        // a seed that is still queued (beyond the limit of the run) and gets a smaller distance
        [Theory]
        [InlineData(false)]
        [InlineData(true)]
        public void QueuedSeedLoweredAfterALimitedRun_GivesDistancesToTheNearestSeed(bool sparse)
        {
            var dj = PathGraph(6, sparse);
            dj.AddSeed(5, 10f);
            dj.AddSeed(0, 0f);
            dj.ComputeToMaxDistance(3f);
            dj.AddSeed(5, 0f);
            dj.ComputeToMaxDistance(1f);
            Assert.Equal(new[] { 0f, 1f, Invalid, Invalid, 1f, 0f }, Distances(dj, 6));
            dj.Compute();
            Assert.Equal(new[] { 0f, 1f, 2f, 2f, 1f, 0f }, Distances(dj, 6));
        }

        // a seed the filter leaves out is never queued as a neighbour, so it can lie next to computed nodes
        [Theory]
        [InlineData(false)]
        [InlineData(true)]
        public void SeedOnAFilteredNodeAfterAFullRun_GivesDistancesToTheNearestSeed(bool sparse)
        {
            var dj = PathGraph(5, sparse, filter: id => id != 4);
            dj.AddSeed(0, 0f);
            dj.Compute();
            Assert.Equal(3f, dj.GetDistance(3));
            dj.AddSeed(4, 0f);
            dj.Compute();
            Assert.Equal(new[] { 0f, 1f, 2f, 1f, 0f }, Distances(dj, 5));
        }

        // after a run to the end a seed in another part of the graph changes nothing: the first part is kept as it is
        [Theory]
        [InlineData(false)]
        [InlineData(true)]
        public void SeedInAnotherComponentAfterAFullRun_KeepsTheComputedDistances(bool sparse)
        {
            var calls = new List<string>();
            var nbr = new Dictionary<int, int[]> { { 0, new[] { 1 } }, { 1, new[] { 0 } }, { 2, new[] { 3 } }, { 3, new[] { 2 } } };
            var dj = new DijkstraGraphDistance(4, sparse, id => true, (a, b) => { calls.Add(a + "-" + b); return 1f; }, id => nbr[id]);
            dj.AddSeed(0, 0f);
            dj.Compute();
            calls.Clear();
            dj.AddSeed(2, 0f);
            dj.ComputeToNode(2);
            Assert.Equal(new[] { 0f, 1f, 0f, Invalid }, Distances(dj, 4));
            dj.Compute();
            Assert.Equal(new[] { 0f, 1f, 0f, 1f }, Distances(dj, 4));
            Assert.Equal(new[] { "2-3" }, calls);
        }

        // ComputeToNode of a computed node does not go on
        [Theory]
        [InlineData(false)]
        [InlineData(true)]
        public void ComputeToNode_OfAComputedNode_ComputesNothingMore(bool sparse)
        {
            var calls = new List<string>();
            var dj = PathGraph(6, sparse, calls: calls);
            dj.TrackOrder = true;
            dj.AddSeed(0, 0f);
            dj.ComputeToNode(2);
            calls.Clear();
            dj.ComputeToNode(1);
            Assert.Empty(calls);
            Assert.Empty(dj.GetOrder());
            Assert.Equal(new[] { 0f, 1f, 2f, Invalid, Invalid, Invalid }, Distances(dj, 6));
            Assert.Equal(2f, dj.MaxDistance);
            dj.Compute();       // the node the run before stopped at is still relaxed
            Assert.Equal(new[] { 0f, 1f, 2f, 3f, 4f, 5f }, Distances(dj, 6));
            dj.ComputeToNode(-1);       // no such node: nothing left to do, as before
        }

        [Theory]
        [InlineData(false)]
        [InlineData(true)]
        public void GetOrder_AfterReset_HasNoNodes(bool sparse)
        {
            var dj = PathGraph(3, sparse);
            dj.TrackOrder = true;
            dj.AddSeed(0, 0f);
            dj.Compute();
            Assert.Equal(new[] { 0, 1, 2 }, dj.GetOrder());
            dj.Reset();
            Assert.Null(dj.GetOrder());     // as on a new instance
        }

        // random graphs, seeds added between limited runs: the end is the same as with all seeds from the start
        [Theory]
        [InlineData(false)]
        [InlineData(true)]
        public void SeedsAddedBetweenLimitedRuns_EndAsWithAllSeedsFromTheStart(bool sparse)
        {
            int late = 0;
            for (int trial = 0; trial < 300; ++trial) {
                var rng = new Random(trial);
                int n = 5 + rng.Next(30);
                var adj = Enumerable.Range(0, n).Select(_ => new Dictionary<int, float>()).ToArray();
                for (int i = 0; i < n + n / 2; ++i) {
                    int a = i < n - 1 ? i : rng.Next(n), b = i < n - 1 ? i + 1 : rng.Next(n);
                    if (a == b || rng.Next(8) == 0) continue;
                    adj[a][b] = adj[b][a] = 0.5f + (float)rng.NextDouble();
                }
                Func<DijkstraGraphDistance> make = () =>
                    new DijkstraGraphDistance(n, sparse, id => true, (a, b) => adj[a][b], a => adj[a].Keys);

                var dj = make();
                var seeds = new Dictionary<int, float>();
                for (int step = 0; step < 6; ++step) {
                    int id = rng.Next(n);
                    float d = (float)rng.NextDouble() * 2;
                    try {
                        dj.AddSeed(id, d);
                        float old;
                        if (!seeds.TryGetValue(id, out old) || d < old) seeds[id] = d;
                        if (step > 0) late++;
                    } catch (ArgumentException) {
                        // computed or queued as a neighbour: refused
                    }
                    if (rng.Next(2) == 0) dj.ComputeToMaxDistance((float)rng.NextDouble() * 6);
                    else dj.ComputeToNode(rng.Next(n));
                }
                dj.Compute();

                var fresh = make();
                foreach (var s in seeds) fresh.AddSeed(s.Key, s.Value);
                fresh.Compute();
                Assert.Equal(Distances(fresh, n), Distances(dj, n));
            }
            Assert.True(late > 250, "late seeds: " + late);
        }

        // the same on a mesh under every similarity (2^k scales: the same distances scaled, bit for bit)
        [Theory]
        [InlineData(false)]
        [InlineData(true)]
        public void SeedAddedAfterALimitedRun_Invariance(bool sparse)
        {
            var sphere = new Sphere3Generator_NormalizedCube { EdgeVertices = 8 }.Generate().MakeDMesh();
            Func<Similarity, float[]> run = sim => {
                var mesh = new DMesh3(sphere);
                MeshTransforms.PerVertexTransform(mesh, v => sim.Apply(v));
                var dj = DijkstraGraphDistance.MeshVertices(mesh, sparse);
                dj.AddSeed(0, 0f);
                dj.ComputeToMaxDistance((float)sim.ApplyLength(1.5));
                // a node that is neither computed nor queued as a neighbour (those are refused)
                int far = mesh.VertexIndices().Last(v => dj.GetDistance(v) == Invalid
                    && mesh.VtxVerticesItr(v).All(n => dj.GetDistance(n) == Invalid));
                int near = mesh.VertexIndices().Last(v => dj.GetDistance(v) != Invalid);
                Assert.True(dj.GetDistance(near) > sim.ApplyLength(0.5));
                dj.AddSeed(far, 0f);
                dj.Compute();

                var fresh = DijkstraGraphDistance.MeshVertices(mesh, sparse);
                fresh.AddSeed(0, 0f);
                fresh.AddSeed(far, 0f);
                fresh.Compute();
                var result = mesh.VertexIndices().Select(dj.GetDistance).ToArray();
                Assert.Equal(mesh.VertexIndices().Select(fresh.GetDistance).ToArray(), result);
                return result;
            };
            var reference = run(Similarity.Identity);
            foreach (var sim in Similarity.All()) {
                var got = run(sim);
                Assert.Equal(reference.Length, got.Length);
                for (int i = 0; i < got.Length; ++i) {
                    if (sim.IsExact)
                        Assert.Equal(reference[i], (float)(got[i] / sim.Scale));
                    else
                        Assert.InRange(got[i] / sim.Scale, reference[i] - 1e-3, reference[i] + 1e-3);
                }
            }
        }
    }
}
