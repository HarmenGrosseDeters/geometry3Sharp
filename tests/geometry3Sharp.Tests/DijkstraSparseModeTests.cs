using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// R41 of docs/ROBUSTNESS_SWEEP.md: the sparse mode of DijkstraGraphDistance behaves as the dense mode (the reference):
    /// GetDistance of a node that is not frozen is InvalidValue, GetPathToSeed does not create the node it asks for,
    /// ComputeToMaxDistance and ComputeToNode leave the node beyond the limit in the queue, so a resumed computation
    /// finishes it. Checked by running both modes through the same call sequences on random graphs and on a mesh
    /// under every similarity (2^k scales bit for bit). The creation of a node by GetPathToSeed is not observable by the
    /// public interface (GetDistance of a created, queued-less node is InvalidValue after the frozen check), so no test pins it.
    /// </summary>
    public class DijkstraSparseModeTests
    {
        const float Invalid = DijkstraGraphDistance.InvalidValue;

        class Graph
        {
            public int N;
            public List<(int, float)>[] Adj;
            public IEnumerable<int> Nbrs(int a) => Adj[a].Select(e => e.Item1);
            public float Dist(int a, int b) => Adj[a].First(e => e.Item1 == b).Item2;
            public DijkstraGraphDistance Make(bool sparse) => new DijkstraGraphDistance(N, sparse, id => true, Dist, Nbrs);
        }

        // connected random graph on a path backbone plus chords, distinct float weights, and a second component
        static Graph RandomGraph(int seed, int n)
        {
            var rng = new Random(seed);
            var g = new Graph { N = n + 3, Adj = Enumerable.Range(0, n + 3).Select(_ => new List<(int, float)>()).ToArray() };
            Action<int, int> add = (a, b) => {
                if (a == b || g.Adj[a].Any(e => e.Item1 == b)) return;
                float w = (float)(0.5 + rng.NextDouble() * 2);
                g.Adj[a].Add((b, w)); g.Adj[b].Add((a, w));
            };
            for (int i = 1; i < n; ++i) add(i - 1, i);
            for (int i = 0; i < n; ++i) add(rng.Next(n), rng.Next(n));
            add(n, n + 1); add(n + 1, n + 2);          // unreachable from the seeds in 0..n-1
            return g;
        }

        static void AssertSame(Graph g, DijkstraGraphDistance sp, DijkstraGraphDistance de, string where)
        {
            Assert.Equal(de.MaxDistance, sp.MaxDistance);
            for (int i = 0; i < g.N; ++i) {
                float a = sp.GetDistance(i), b = de.GetDistance(i);
                Assert.True(a == b, $"{where}: node {i}: sparse {a}, dense {b}");
                var ps = new List<int>(); var pd = new List<int>();
                bool rs = sp.GetPathToSeed(i, ps), rd = de.GetPathToSeed(i, pd);
                Assert.True(rs == rd, $"{where}: path of {i}: sparse {rs}, dense {rd}");
                if (rs) {
                    Assert.Equal(0, ps[ps.Count - 1]);
                    float len = 0; for (int k = 1; k < ps.Count; ++k) len += g.Dist(ps[k - 1], ps[k]);
                    Assert.True(Math.Abs(len - a) <= 1e-4f * (1 + a), $"{where}: path of {i} has length {len}, distance {a}");
                }
            }
            // asking must not change anything
            for (int i = 0; i < g.N; ++i)
                Assert.Equal(de.GetDistance(i), sp.GetDistance(i));
        }

        public static IEnumerable<object[]> Seeds() => Enumerable.Range(1, 12).Select(i => new object[] { i });

        [Theory]
        [MemberData(nameof(Seeds))]
        public void Sparse_EveryResumeSequence_MatchesDense(int seed)
        {
            Graph g = RandomGraph(seed, 40);
            var rng = new Random(seed * 7);
            float l1 = (float)(1 + rng.NextDouble() * 3), l2 = l1 + (float)(1 + rng.NextDouble() * 3);
            int target = 1 + rng.Next(39);

            // ComputeToMaxDistance, resumed, then to completion
            var sp = g.Make(true); var de = g.Make(false);
            sp.AddSeed(0, 0); de.AddSeed(0, 0);
            sp.ComputeToMaxDistance(l1); de.ComputeToMaxDistance(l1);
            AssertSame(g, sp, de, "to max 1");
            sp.ComputeToMaxDistance(l2); de.ComputeToMaxDistance(l2);
            AssertSame(g, sp, de, "to max 2");
            sp.Compute(); de.Compute();
            AssertSame(g, sp, de, "complete");
            sp.Compute(); de.Compute();                       // a second Compute on a finished instance
            AssertSame(g, sp, de, "complete twice");

            // ComputeToNode with a limit, resumed
            sp = g.Make(true); de = g.Make(false);
            sp.AddSeed(0, 0); de.AddSeed(0, 0);
            sp.ComputeToNode(target, l1); de.ComputeToNode(target, l1);
            AssertSame(g, sp, de, "to node, limit");
            sp.ComputeToNode(target); de.ComputeToNode(target);
            AssertSame(g, sp, de, "to node");
            sp.Compute(); de.Compute();
            AssertSame(g, sp, de, "to node, resumed");

            // ComputeToNode(func) with a limit, resumed
            sp = g.Make(true); de = g.Make(false);
            sp.AddSeed(0, 0); de.AddSeed(0, 0);
            Assert.Equal(de.ComputeToNode(id => id == target, l1), sp.ComputeToNode(id => id == target, l1));
            AssertSame(g, sp, de, "to func, limit");
            Assert.Equal(de.ComputeToNode(id => id == target), sp.ComputeToNode(id => id == target));
            AssertSame(g, sp, de, "to func");

            // Reset and reuse
            sp.Reset(); de.Reset();
            sp.AddSeed(5, 0); de.AddSeed(5, 0);
            sp.ComputeToMaxDistance(l1); de.ComputeToMaxDistance(l1);
            sp.ComputeToMaxDistance(l2); de.ComputeToMaxDistance(l2);
            for (int i = 0; i < g.N; ++i) Assert.Equal(de.GetDistance(i), sp.GetDistance(i));
        }

        [Theory]
        [InlineData(true)]
        [InlineData(false)]
        public void PathGraph_ResumeAtTheLimit_FindsTheNodeAtTheLimit(bool sparse)
        {
            // a path of 3 unit edges: the node at distance 2 is the first beyond the limit 1.5
            Func<int, IEnumerable<int>> nbrs = id => new[] { id - 1, id + 1 }.Where(x => x >= 0 && x < 4);
            var dj = new DijkstraGraphDistance(4, sparse, id => true, (a, b) => 1.0f, nbrs);
            dj.AddSeed(0, 0);
            dj.ComputeToMaxDistance(1.5f);
            Assert.Equal(1f, dj.GetDistance(1));
            Assert.Equal(Invalid, dj.GetDistance(2));
            Assert.Equal(Invalid, dj.GetDistance(3));
            dj.ComputeToMaxDistance(10f);
            Assert.Equal(new[] { 0f, 1f, 2f, 3f }, Enumerable.Range(0, 4).Select(dj.GetDistance).ToArray());
            var path = new List<int>();
            Assert.True(dj.GetPathToSeed(3, path));
            Assert.Equal(new[] { 3, 2, 1, 0 }, path);
        }

        [Theory]
        [InlineData(true)]
        [InlineData(false)]
        public void PathGraph_NodeAtTheLimit_IsKeptByComputeToNode(bool sparse)
        {
            Func<int, IEnumerable<int>> nbrs = id => new[] { id - 1, id + 1 }.Where(x => x >= 0 && x < 4);
            var dj = new DijkstraGraphDistance(4, sparse, id => true, (a, b) => 1.0f, nbrs);
            dj.AddSeed(0, 0);
            Assert.Equal(-1, dj.ComputeToNode(id => id == 3, 1.5f));
            Assert.Equal(3, dj.ComputeToNode(id => id == 3));
            Assert.Equal(3f, dj.GetDistance(3));
        }

        [Fact]
        public void ComputeToNode_Int_LimitThenResume_Deterministic()
        {
            Func<int, IEnumerable<int>> nbrs = id => new[] { id - 1, id + 1 }.Where(x => x >= 0 && x < 4);
            foreach (bool sparse in new[] { true, false }) {
                var dj = new DijkstraGraphDistance(4, sparse, id => true, (a, b) => 1.0f, nbrs);
                dj.AddSeed(0, 0);
                dj.ComputeToNode(3, 1.5f);
                Assert.Equal(Invalid, dj.GetDistance(2));
                dj.ComputeToNode(3);
                Assert.Equal(3f, dj.GetDistance(3));
            }
        }

        [Fact]
        public void LargeIdSpace_SparseStorageByDictionary_MatchesDense_WithSeedsOrderAndReset()
        {
            // ids spread over 0..99999 (the sparse list switches from an array to a dictionary above 1024)
            int[] ids = Enumerable.Range(0, 30).Select(i => i * 3331 + 7).ToArray();
            Func<int, IEnumerable<int>> nbrs = id => { int k = Array.IndexOf(ids, id); var r = new List<int>(); if (k > 0) r.Add(ids[k - 1]); if (k >= 0 && k < ids.Length - 1) r.Add(ids[k + 1]); return r; };
            Func<int, int, float> dist = (a, b) => 1 + (Math.Abs(a - b) % 7) * 0.25f;
            var sp = new DijkstraGraphDistance(100000, true, id => true, dist, nbrs) { TrackOrder = true };
            var de = new DijkstraGraphDistance(100000, false, id => true, dist, nbrs) { TrackOrder = true };
            foreach (var dj in new[] { sp, de }) { dj.AddSeed(ids[0], 0); dj.AddSeed(ids[20], 0.5f); }
            sp.ComputeToMaxDistance(6); de.ComputeToMaxDistance(6);
            Assert.Equal(de.GetOrder(), sp.GetOrder());
            foreach (int id in ids) Assert.Equal(de.GetDistance(id), sp.GetDistance(id));
            Assert.Equal(Invalid, sp.GetDistance(123));
            Assert.False(sp.GetPathToSeed(123, new List<int>()));
            sp.ComputeToMaxDistance(1000); de.ComputeToMaxDistance(1000);
            foreach (int id in ids) Assert.Equal(de.GetDistance(id), sp.GetDistance(id));
            Assert.True(ids.All(id => sp.GetDistance(id) != Invalid));
            // Reset with nodes still queued, then reuse
            foreach (var dj in new[] { sp, de }) { dj.Reset(); dj.AddSeed(ids[5], 0); dj.ComputeToMaxDistance(3); }
            foreach (int id in ids) Assert.Equal(de.GetDistance(id), sp.GetDistance(id));
            Assert.Equal(de.GetOrder(), sp.GetOrder());
        }

        // ---- a mesh under every similarity ----------------------------------------------------------------------------

        static DMesh3 Grid(Similarity s)
        {
            DMesh3 m = new GriddedRectGenerator() { Width = 1, Height = 1, EdgeVertices = 5 }.Generate().MakeDMesh();
            foreach (int v in m.VertexIndices()) m.SetVertex(v, s.Apply(m.GetVertex(v)));
            return m;
        }

        // distances in input units after a limited computation, a resume and the rest
        static float[][] Run(Similarity s, bool sparse)
        {
            DMesh3 m = Grid(s);
            var dj = DijkstraGraphDistance.MeshVertices(m, sparse);
            dj.AddSeed(0, 0);
            float limit = (float)(0.9 * s.Scale);
            dj.ComputeToMaxDistance(limit);
            float[] first = Enumerable.Range(0, m.MaxVertexID).Select(v => dj.GetDistance(v)).ToArray();
            dj.ComputeToMaxDistance(2 * limit);
            float[] second = Enumerable.Range(0, m.MaxVertexID).Select(v => dj.GetDistance(v)).ToArray();
            dj.Compute();
            float[] third = Enumerable.Range(0, m.MaxVertexID).Select(v => dj.GetDistance(v)).ToArray();
            Func<float, float> unit = d => d == Invalid ? d : (float)(d / s.Scale);
            return new[] { first.Select(unit).ToArray(), second.Select(unit).ToArray(), third.Select(unit).ToArray() };
        }

        public static IEnumerable<object[]> Frames() => Similarity.All().Select(s => new object[] { s.Name });

        [Theory]
        [MemberData(nameof(Frames))]
        public void Mesh_AllSimilarities_SparseEqualsDense_AndFramesAgree(string frame)
        {
            Similarity s = Similarity.ByName(frame);
            var sparse = Run(s, true); var dense = Run(s, false);
            var reference = Run(Similarity.Identity, true);
            for (int stage = 0; stage < 3; ++stage)
                for (int v = 0; v < reference[stage].Length; ++v) {
                    float a = sparse[stage][v], b = dense[stage][v], r = reference[stage][v];
                    Assert.True(a == b, $"{s.Name} stage {stage} vertex {v}: sparse {a}, dense {b}");
                    Assert.Equal(r == Invalid, a == Invalid);
                    if (s.IsExact) Assert.Equal(r, a);
                    else if (r != Invalid) Assert.True(Math.Abs(a - r) <= 1e-4f * (1 + r) + (float)(8 * s.Resolution(1) / 1), $"{s.Name} vertex {v}: {a} vs {r}");
                }
            Assert.Contains(sparse[0], d => d == Invalid);      // the limit was reached before the whole grid
            Assert.DoesNotContain(sparse[2], d => d == Invalid);
        }
    }
}
