using System;
using System.Collections.Generic;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// The defect count of Policy R2 tests the pairs that were defects at an earlier position of the vertex first
    /// (#3555). The count must be that of a fresh count, at every position and abort limit.
    /// </summary>
    public class ExactMeshPartitionPairOrderTests
    {
        // every pair with an incident triangle, each tested once: integer corners, so degenerate means exactly so
        static int BruteForce(List<int> incident, Vector3d[] pos, Index3i[] tris, List<Index3i> nearbyIdx, List<Triangle3d> nearbyTri)
        {
            var idx = new List<Index3i>();
            var tri = new List<Triangle3d>();
            int defects = 0;
            foreach (int t in incident) {
                idx.Add(tris[t]);
                tri.Add(new Triangle3d(pos[tris[t].a], pos[tris[t].b], pos[tris[t].c]));
            }
            idx.AddRange(nearbyIdx);
            tri.AddRange(nearbyTri);
            for (int k = 0; k < incident.Count; ++k) {
                Triangle3d a = tri[k];
                bool degenerate = ExactTriangleIntersection.IsDegenerate(ref a);
                if (degenerate) defects++;
                for (int b = k + 1; b < idx.Count && !degenerate; ++b) {
                    Triangle3d other = tri[b];
                    if (ExactTriangleIntersection.IsDegenerate(ref other)) continue;
                    if (ExactTriangleIntersection.IntersectsBeyondShared(idx[k], ref a, idx[b], ref other)) defects++;
                }
            }
            return defects;
        }

        [Theory]
        [InlineData(1)]
        [InlineData(2)]
        [InlineData(3)]
        [InlineData(4)]
        [InlineData(5)]
        [InlineData(6)]
        public void RememberedPairs_GiveTheSameCount(int seed)
        {
            var r = new Random(seed);
            Vector3d P() => new Vector3d(r.Next(-3, 4), r.Next(-3, 4), r.Next(-3, 4));
            var reused = new ExactMeshPartition.PairOrder();
            // two vertex stars on one instance, the second one larger than the first buffer
            foreach (int ring in new[] { 40, 7 }) {
                var pos = new List<Vector3d> { P() };
                var tris = new List<Index3i>();
                var incident = new List<int>();
                for (int i = 0; i < ring; ++i) pos.Add(P());
                for (int i = 0; i < ring; ++i) {
                    incident.Add(tris.Count);
                    tris.Add(new Index3i(0, 1 + i, 1 + (i + 1) % ring));
                }
                var nearbyIdx = new List<Index3i>();
                var nearbyTri = new List<Triangle3d>();
                var nearbyBox = new List<AxisAlignedBox3d>();
                while (nearbyIdx.Count < 30) {
                    var t = new Triangle3d(P(), P(), P());
                    if (ExactTriangleIntersection.IsDegenerate(ref t)) continue;
                    nearbyIdx.Add(new Index3i(pos.Count, pos.Count + 1, pos.Count + 2));
                    pos.Add(t.V0); pos.Add(t.V1); pos.Add(t.V2);
                    var box = new AxisAlignedBox3d(t.V0);
                    box.Contain(t.V1); box.Contain(t.V2);
                    nearbyTri.Add(t); nearbyBox.Add(box);
                }
                Vector3d[] p = pos.ToArray();
                Index3i[] tr = tris.ToArray();
                var incTri = new List<Triangle3d>();
                var incBox = new List<AxisAlignedBox3d>();
                var incDeg = new List<bool>();
                reused.Reset(ring, ring + nearbyIdx.Count);
                int Count(ExactMeshPartition.PairOrder order, int abortAt)
                    => ExactMeshPartition.count_local_defects(incident, p, tr, nearbyIdx, nearbyTri, nearbyBox,
                        incTri, incBox, incDeg, 10, abortAt, order);
                for (int step = 0; step < 60; ++step) {
                    p[0] = P();
                    var fresh = new ExactMeshPartition.PairOrder();
                    fresh.Reset(ring, ring + nearbyIdx.Count);
                    int all = Count(fresh, int.MaxValue);
                    Assert.Equal(BruteForce(incident, p, tr, nearbyIdx, nearbyTri), all);
                    int abortAt = 1 + r.Next(2 * all + 2);
                    int limited = Count(reused, abortAt);
                    if (all < abortAt)
                        Assert.Equal(all, limited);
                    else
                        Assert.True(limited >= abortAt, limited + " below " + abortAt);
                    Assert.Equal(all, Count(reused, int.MaxValue));
                }
                Assert.NotEmpty(reused.Found);
            }
        }

        // a corner with thousands of triangles beside a very fine mesh: a table of all pairs would overflow an int (or take gigabytes)
        [Theory]
        [InlineData(3000, 1000000)]
        [InlineData(50000, 90000)]
        public void TooManyPairs_AreNotRemembered(int incident, int all)
        {
            var order = new ExactMeshPartition.PairOrder();
            order.Reset(10, 20);
            order.Add(3, 7);
            order.Reset(incident, all);
            order.Add(incident - 1, all - 1);
            Assert.False(order.Contains(incident - 1, all - 1));
            Assert.Empty(order.Found);
            order.Reset(10, 20); // and it remembers again for the next vertex
            Assert.False(order.Contains(3, 7));
            order.Add(3, 7);
            Assert.True(order.Contains(3, 7));
            Assert.Single(order.Found);
        }
    }
}
