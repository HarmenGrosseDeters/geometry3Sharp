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
                        reused.SetAsideFixed(0, -1, incident, tr, p, nearbyIdx, nearbyTri);
                        Assert.Equal(found + set, reused.Found.Count + reused.Fixed.Count);
                        Assert.True(step == 40 || reused.Fixed.Count > 0);
                    }
                }
                Assert.NotEmpty(reused.Found);
            }
        }

        // the coupled phase: what it remembers of earlier positions must not change which position is better, nor the defects of a better one
        [Theory]
        [InlineData(1)]
        [InlineData(2)]
        [InlineData(3)]
        [InlineData(4)]
        public void CoupledDefects_WithRememberedCrossings_CompareTheSame(int seed)
        {
            var r = new Random(seed);
            Vector3d P() => new Vector3d(r.Next(-3, 4), r.Next(-3, 4), r.Next(-3, 4));
            var state = new ExactMeshPartition.CoupledComplexState();
            int better = 0, set = 0, doubled = 0;
            foreach (bool two in new[] { false, true, false }) {
                const int ring = 9;
                var pos = new List<Vector3d>();
                for (int i = 0; i <= ring; ++i) pos.Add(P());
                var tris = new List<Index3i>();
                for (int i = 0; i < ring; ++i) tris.Add(i % 2 == 0 ? new Index3i(0, 1 + i, 1 + (i + 1) % ring) : new Index3i(1 + (i + 1) % ring, 0, 1 + i));
                if (two) tris.Add(new Index3i(4, 1, 6));           // (the second vertex that moves is 1)
                tris.Add(new Index3i(2, 0, 1));                    // a double face
                var near = new ExactMeshPartition.NearTrisCache {
                    Ids = new List<int>(), Idx = new List<Index3i>(), Tri = new List<Triangle3d>(), Box = new List<AxisAlignedBox3d>(), Exempt = new List<bool>()
                };
                while (near.Ids.Count < 25) {
                    var t = new Triangle3d(P(), P(), P());
                    if (ExactTriangleIntersection.IsDegenerate(ref t)) continue;
                    near.Ids.Add(100 + near.Ids.Count);
                    near.Idx.Add(new Index3i(pos.Count, pos.Count + 1, pos.Count + 2));
                    for (int k = 0; k < 3; ++k) pos.Add(t[k]);
                    near.Tri.Add(t);
                    var box = new AxisAlignedBox3d(t.V0);
                    box.Contain(t.V1); box.Contain(t.V2);
                    near.Box.Add(box);
                }
                state.Pos = pos.ToArray();
                state.Tris = tris.ToArray();
                var inc = new List<int>();
                for (int k = 0; k < tris.Count; ++k) inc.Add(k);
                var incTri = new Triangle3d[inc.Count];
                var incBox = new AxisAlignedBox3d[inc.Count];
                var incDeg = new bool[inc.Count];
                ExactMeshPartition.DefectTuple Defects(ExactMeshPartition.CoupledComplexState of, bool hasTarget, ExactMeshPartition.DefectTuple target, List<Index2i> crossings)
                    => ExactMeshPartition.evaluate_local_defects(of, false, inc, new List<int>(), near, incTri, incBox, incDeg, hasTarget, target, crossings);

                state.Pairs.Reset(inc.Count, inc.Count + near.Ids.Count);
                for (int step = 0; step < 150; ++step) {
                    state.Pos[0] = P();
                    if (two) state.Pos[1] = P();
                    var fresh = new ExactMeshPartition.CoupledComplexState { Pos = state.Pos, Tris = state.Tris };
                    fresh.Pairs.Reset(inc.Count, inc.Count + near.Ids.Count);
                    var crossings = new List<Index2i>();
                    ExactMeshPartition.DefectTuple all = Defects(fresh, false, default, crossings);
                    Assert.Equal(all.Crossings, crossings.Count);
                    // each pair on its own: the crossings, the double faces and the triangles without area
                    int count = 0, faces = 0, flat = 0;
                    for (int k = 0; k < inc.Count; ++k) {
                        Index3i a = state.Tris[k];
                        var own = new Triangle3d(state.Pos[a.a], state.Pos[a.b], state.Pos[a.c]);
                        bool isFlat = ExactTriangleIntersection.IsDegenerate(ref own);
                        if (isFlat) ++flat;
                        for (int b = k + 1; b < inc.Count + near.Ids.Count; ++b) {
                            bool isNear = b >= inc.Count;
                            Index3i c = isNear ? near.Idx[b - inc.Count] : state.Tris[b];
                            var other = new Triangle3d(state.Pos[c.a], state.Pos[c.b], state.Pos[c.c]);
                            if (new HashSet<int> { a.a, a.b, a.c, c.a, c.b, c.c }.Count == 3) ++faces;
                            else if (!isFlat && !ExactTriangleIntersection.IsDegenerate(ref other) && ExactTriangleIntersection.IntersectsBeyondShared(a, ref own, c, ref other)) ++count;
                        }
                    }
                    Assert.Equal((count, faces, flat), (all.Crossings, all.Shared3, all.Degen));
                    doubled += faces;

                    var target = new ExactMeshPartition.DefectTuple { Shared3 = r.Next(4) == 0 ? r.Next(3) : faces, Crossings = Math.Max(0, count + r.Next(-2, 3)), Degen = Math.Max(0, flat + r.Next(-1, 2)) };
                    ExactMeshPartition.DefectTuple with = Defects(state, true, target, null);
                    Assert.Equal(all.IsStrictlyBetterThan(target), with.IsStrictlyBetterThan(target));
                    if (all.IsStrictlyBetterThan(target)) {
                        ++better;
                        Assert.Equal((all.Crossings, all.Shared3, all.Degen), (with.Crossings, with.Shared3, with.Degen));
                    }
                    if (step == 30 || step == 60) {
                        state.Pairs.SetAsideFixed(0, two ? 1 : -1, inc, state.Tris, state.Pos, near.Idx, near.Tri);
                        set += state.Pairs.Fixed.Count;
                    }
                }
            }
            Assert.True(better > 50 && set > 5 && doubled > 0, better + " better, " + set + " set aside, " + doubled + " double faces");
        }

        // two vertices of one edge move: the crossings set aside are those of triangles with one of them only, by the side that stays
        [Theory]
        [InlineData(1)]
        [InlineData(2)]
        [InlineData(3)]
        public void FixedCrossings_OfTwoMovingVertices_CrossEverywhere(int seed)
        {
            var r = new Random(seed);
            Vector3d P() => new Vector3d(r.Next(-3, 4), r.Next(-3, 4), r.Next(-3, 4));
            var tris = new[] { new Index3i(0, 1, 2), new Index3i(1, 0, 3), new Index3i(2, 4, 0), new Index3i(5, 0, 4), new Index3i(1, 6, 7), new Index3i(7, 2, 1), new Index3i(3, 8, 1) };
            var incident = new List<int> { 0, 1, 2, 3, 4, 5, 6 };
            int set = 0;
            for (int scene = 0; scene < 40; ++scene) {
                var pos = new List<Vector3d>();
                for (int i = 0; i < 9; ++i) pos.Add(P());
                var nearbyIdx = new List<Index3i>();
                var nearbyTri = new List<Triangle3d>();
                while (nearbyIdx.Count < 12) {
                    var t = new Triangle3d(P(), P(), P());
                    if (ExactTriangleIntersection.IsDegenerate(ref t)) continue;
                    nearbyIdx.Add(new Index3i(pos.Count, pos.Count + 1, pos.Count + 2));
                    pos.Add(t.V0); pos.Add(t.V1); pos.Add(t.V2);
                    nearbyTri.Add(t);
                }
                Vector3d[] p = pos.ToArray();
                bool Crosses(Index2i pair, out bool degenerate)
                {
                    Index3i t = tris[pair.a];
                    var own = new Triangle3d(p[t.a], p[t.b], p[t.c]);
                    Triangle3d other = nearbyTri[pair.b - 7];
                    degenerate = ExactTriangleIntersection.IsDegenerate(ref own);
                    return !degenerate && ExactTriangleIntersection.IntersectsBeyondShared(t, ref own, nearbyIdx[pair.b - 7], ref other);
                }
                var order = new ExactMeshPartition.PairOrder();
                order.Reset(7, 7 + 12);
                for (int k = 0; k < 7; ++k)
                    for (int b = 7; b < 19; ++b)
                        if (Crosses(new Index2i(k, b), out _)) order.Add(k, b);
                int found = order.Found.Count;
                order.SetAsideFixed(0, 1, incident, tris, p, nearbyIdx, nearbyTri);
                Assert.Equal(found, order.Found.Count + order.Fixed.Count);
                Assert.Equal(order.Fixed.Count, System.Linq.Enumerable.Sum(System.Linq.Enumerable.Range(0, 7), k => order.FixedOf[k]));
                set += order.Fixed.Count;
                for (int step = 0; step < 20; ++step) {
                    p[0] = P();
                    p[1] = P();
                    foreach (Index2i pair in order.Fixed)
                        Assert.True(Crosses(pair, out bool degenerate) || degenerate, pair.ToString());
                }
            }
            Assert.True(set > 20, set + " pairs set aside");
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
