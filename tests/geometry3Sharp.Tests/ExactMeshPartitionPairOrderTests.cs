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
                    int a = 1 + i, b = 1 + (i + 1) % ring;
                    tris.Add(i % 3 == 0 ? new Index3i(0, a, b) : i % 3 == 1 ? new Index3i(b, 0, a) : new Index3i(a, b, 0));
                }
                var nearbyIdx = new List<Index3i>();
                var nearbyTri = new List<Triangle3d>();
                var nearbyBox = new List<AxisAlignedBox3d>();
                while (nearbyIdx.Count < 30) {
                    // some with corners of the ring
                    var ids = new Index3i(r.Next(3) == 0 ? 1 + r.Next(ring) : -1, r.Next(3) == 0 ? 1 + r.Next(ring) : -1, -1);
                    var t = new Triangle3d(ids.a > 0 ? pos[ids.a] : P(), ids.b > 0 ? pos[ids.b] : P(), P());
                    if (ExactTriangleIntersection.IsDegenerate(ref t) || ids.a > 0 && ids.a == ids.b) continue;
                    for (int k = 0; k < 3; ++k)
                        if (ids[k] < 0) { ids[k] = pos.Count; pos.Add(t[k]); }
                    nearbyIdx.Add(ids);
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
                    if (step == 20 || step == 40) {
                        // (the crossings of the sides that stay are counted once: they need no test at the next positions)
                        int found = reused.Found.Count, set = reused.Fixed.Count;
                        reused.SetAsideFixed(0, incident, tr, p, nearbyIdx, nearbyTri);
                        Assert.Equal(found + set, reused.Found.Count + reused.Fixed.Count);
                        Assert.True(step == 40 || reused.Fixed.Count > 0);
                    }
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
