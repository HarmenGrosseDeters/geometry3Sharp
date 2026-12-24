using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using Xunit;
using Xunit.Abstractions;

namespace geometry3Sharp.Tests
{
    /// <summary> #2230: a position of two vertices with thousands of edges each, where two solids touch at the apex of a fan </summary>
    public class RoundingContactOrderHubTests
    {
        readonly ITestOutputHelper output;
        public RoundingContactOrderHubTests(ITestOutputHelper output) { this.output = output; }

        // two cones tip to tip, each closed, with its own vertex at the common apex
        static DMesh3 TwoCones(int n)
        {
            var m = new DMesh3();
            foreach (double side in new[] { 1.0, -1.0 }) {
                int apex = m.AppendVertex(Vector3d.Zero), cap = m.AppendVertex(new Vector3d(0, side, 0));
                int[] ring = Enumerable.Range(0, n).Select(i => m.AppendVertex(new Vector3d(Math.Cos(2 * Math.PI * i / n), side, Math.Sin(2 * Math.PI * i / n)))).ToArray();
                for (int i = 0; i < n; ++i) {
                    int a = ring[side > 0 ? i : (i + 1) % n], b = ring[side > 0 ? (i + 1) % n : i];
                    m.AppendTriangle(apex, a, b);
                    m.AppendTriangle(cap, b, a);
                }
            }
            return m;
        }

        /// <summary>
        /// The edges by position are collected in a dictionary. Keyed by a KeyValuePair of the two ends, its hash read the first
        /// end only, so the n edges of an apex shared one hash and each look-up compared, and allocated, along all of them: about
        /// n^2 / 2 comparisons (above 500 MB at n = 3000). Allocated bytes do not depend on the machine's load.
        /// </summary>
        [Fact]
        public void EdgesAtAHubPosition_AreCollectedInLinearWork()
        {
            DMesh3 m = TwoCones(3000);
            var ids = new Dictionary<Vector3d, int>();
            int[] point = Enumerable.Range(0, m.MaxVertexID).Select(v => { if (!ids.TryGetValue(m.GetVertex(v), out int i)) ids[m.GetVertex(v)] = i = ids.Count; return i; }).ToArray();
            var repair = new MeshRoundingRepair(m) { SharedPositionsTouch = true, PointIdF = v => point[v] };
            long before = GC.GetAllocatedBytesForCurrentThread();
            repair.Apply();
            long allocated = GC.GetAllocatedBytesForCurrentThread() - before;
            output.WriteLine($"{allocated} bytes");
            Assert.True(repair.IsClean);
            Assert.Equal(0, repair.InitialCrossedContacts);
            Assert.InRange(allocated, 0, 100L << 20);
        }
    }
}
