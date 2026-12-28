using System;
using System.Collections.Generic;
using System.Linq;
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

        // the count may stop early only against a target with as many inverted shells
        [Fact]
        public void CoupledDefects_WithInvertedShells_CompareTheSame()
        {
            var r = new Random(11);
            Vector3d P() => new Vector3d(r.Next(-3, 4), r.Next(-3, 4), r.Next(-3, 4));
            int fewer = 0, equal = 0;
            for (int scene = 0; scene < 400; ++scene) {
                // two tetrahedra at one corner that moved, turned at random, and triangles through them
                var pos = new List<Vector3d>();
                for (int i = 0; i < 7; ++i) pos.Add(P());
                var tris = new List<Index3i>();
                bool share = scene % 3 == 0;       // (a common side: a double face)
                var shells = new[] { new Index3i(1, 2, 3), share ? new Index3i(1, 2, 6) : new Index3i(4, 5, 6) };
                foreach (Index3i c in shells) {
                    tris.Add(new Index3i(0, c.b, c.a)); tris.Add(new Index3i(0, c.a, c.c)); tris.Add(new Index3i(0, c.c, c.b)); tris.Add(c);
                }
                var near = new ExactMeshPartition.NearTrisCache {
                    Ids = new List<int>(), Idx = new List<Index3i>(), Tri = new List<Triangle3d>(), Box = new List<AxisAlignedBox3d>(), Exempt = new List<bool>()
                };
                while (near.Ids.Count < 8) {
                    var t = new Triangle3d(P(), P(), P());
                    if (ExactTriangleIntersection.IsDegenerate(ref t)) continue;
                    near.Ids.Add(tris.Count);
                    near.Idx.Add(new Index3i(pos.Count, pos.Count + 1, pos.Count + 2));
                    tris.Add(near.Idx[near.Idx.Count - 1]);
                    for (int k = 0; k < 3; ++k) pos.Add(t[k]);
                    near.Tri.Add(t);
                    var box = new AxisAlignedBox3d(t.V0);
                    box.Contain(t.V1); box.Contain(t.V2);
                    near.Box.Add(box);
                }
                var back = new int[tris.Count];
                var front = new int[tris.Count];
                for (int t = 0; t < back.Length; ++t) { back[t] = t < 8 ? t / 4 : -1; front[t] = -1; }
                var state = new ExactMeshPartition.CoupledComplexState {
                    Owner = new ExactMeshPartition(Array.Empty<DMesh3>()) { RoundingMaxDisplacement = 0.25 },
                    Pos = pos.ToArray(), OrigPos = pos.ToArray(), VComp = new int[pos.Count], CompMaxAbs = new[] { 8.0 }, CompDiag = new[] { 8.0 }, AreaDiag = new[] { 8.0 },
                    MergedVerts = new List<int>[pos.Count], Tris = tris.ToArray(), Sheets = new int[tris.Count], SheetKeys = new List<Index2i> { new Index2i(1, 0) },
                    ShellBack = back, ShellFront = front,
                    Shells = Enumerable.Range(0, 2).Select(_ => new ExactMeshPartition.CoupledShell { MaterialId = 1, ExpectedSign = 1, FlatTris = new List<int>(), SortedVerts = new List<int>() }).ToList()
                };
                state.RebuildAdjacencyAndTree();
                var inc = new List<int> { 0, 1, 2, 4, 5, 6 };
                ExactMeshPartition.DefectTuple Defects(bool hasTarget, ExactMeshPartition.DefectTuple target)
                {
                    state.Pairs.Reset(inc.Count, inc.Count + near.Ids.Count);
                    return ExactMeshPartition.evaluate_local_defects(state, false, inc, new List<int> { 0, 1 }, near, new Triangle3d[6], new AxisAlignedBox3d[6], new bool[6], hasTarget, target, null);
                }
                ExactMeshPartition.DefectTuple all = Defects(false, default);
                int turned = 0;
                foreach (Index3i c in shells)
                    if ((pos[c.a] - pos[0]).Dot((pos[c.b] - pos[0]).Cross(pos[c.c] - pos[0])) <= 0) ++turned;
                Assert.Equal((turned, share ? 1 : 0), (all.InvShells, all.Shared3));
                for (int k = 0; k < 6; ++k) {
                    var target = new ExactMeshPartition.DefectTuple { InvShells = r.Next(3), Shared3 = r.Next(2), Crossings = Math.Max(0, all.Crossings + r.Next(-3, 3)), Degen = r.Next(2) };
                    ExactMeshPartition.DefectTuple with = Defects(true, target);
                    Assert.Equal(all.IsStrictlyBetterThan(target), with.IsStrictlyBetterThan(target));
                    if (!all.IsStrictlyBetterThan(target)) continue;
                    if (all.InvShells < target.InvShells) ++fewer; else ++equal;
                    Assert.Equal((all.InvShells, all.Crossings, all.Shared3, all.Degen), (with.InvShells, with.Crossings, with.Shared3, with.Degen));
                }
            }
            Assert.True(fewer > 100 && equal > 100, fewer + " with fewer inverted shells, " + equal + " with as many");
        }

        // the moves of one vertex and of two in the coupled phase, with and without what is remembered (crossings, the sweep rejected last): the same ones, to the same places
        [Theory]
        [InlineData(1)]
        [InlineData(2)]
        [InlineData(3)]
        [InlineData(13)]           // (a pair whose sweep crosses a triangle that crossed before, and may)
        public void CoupledMoves_WithRememberedCrossings_AreTheSame(int seed)
        {
            var r = new Random(seed);
            int single = 0, pairs = 0, sweptSingle = 0, sweptPairs = 0;
            for (int scene = 0; scene < 50; ++scene) {
                // a crumpled net, and triangles through it
                const int n = 4;
                var pos = new List<Vector3d>();
                var tris = new List<Index3i>();
                for (int i = 0; i <= n; ++i)
                    for (int j = 0; j <= n; ++j) pos.Add(new Vector3d(i + 0.25 * r.Next(-3, 4), j + 0.25 * r.Next(-3, 4), 0.25 * r.Next(-2, 3)));
                for (int i = 0; i < n; ++i)
                    for (int j = 0; j < n; ++j) {
                        int a = i * (n + 1) + j, b = a + n + 1;
                        tris.Add(new Index3i(a, b, a + 1));
                        tris.Add(new Index3i(b, b + 1, a + 1));
                    }
                for (int k = 0; k < 6; ++k) {
                    var at = new Vector3d(r.Next(n), r.Next(n), -1);
                    tris.Add(new Index3i(pos.Count, pos.Count + 1, pos.Count + 2));
                    for (int c = 0; c < 3; ++c) pos.Add(at + 0.25 * new Vector3d(r.Next(8), r.Next(8), r.Next(9)));
                }
                ExactMeshPartition.CoupledComplexState State(bool forget)
                {
                    var none = new int[tris.Count];
                    for (int i = 0; i < none.Length; ++i) none[i] = -1;
                    var state = new ExactMeshPartition.CoupledComplexState {
                        Owner = new ExactMeshPartition(Array.Empty<DMesh3>()) { RoundingMaxDisplacement = 0.25 },
                        Pos = pos.ToArray(), OrigPos = pos.ToArray(), VComp = new int[pos.Count],
                        CompMaxAbs = new[] { Math.Pow(2, 50) }, CompDiag = new[] { 8.0 }, AreaDiag = new[] { 8.0 },      // (steps from 0.25 on)
                        MergedVerts = new List<int>[pos.Count], Tris = tris.ToArray(), Sheets = new int[tris.Count],
                        SheetKeys = new List<Index2i> { new Index2i(1, 0) }, ShellBack = none, ShellFront = none, Shells = new List<ExactMeshPartition.CoupledShell>()
                    };
                    state.Pairs.ForgetForTest = forget;
                    state.ForgetSweepForTest = forget;
                    state.RebuildAdjacencyAndTree();
                    return state;
                }
                ExactMeshPartition.CoupledComplexState with = State(false), without = State(true);
                for (int k = 0; k < 12; ++k) {
                    int u = r.Next((n + 1) * (n + 1)), v = r.Next(2) == 0 ? u + 1 : u + n + 1, swept = with.SweptRejectsFirst;
                    if (k % 2 == 0 || v >= (n + 1) * (n + 1)) {
                        bool moved = ExactMeshPartition.try_move_single_vertex_discrete(with, u, false, new List<int>(), new List<Index2i>());
                        Assert.Equal(ExactMeshPartition.try_move_single_vertex_discrete(without, u, false, new List<int>(), new List<Index2i>()), moved);
                        if (moved) ++single;
                        sweptSingle += with.SweptRejectsFirst - swept;
                    } else {
                        bool moved = ExactMeshPartition.try_move_pair_discrete(with, u, v, false);
                        Assert.Equal(ExactMeshPartition.try_move_pair_discrete(without, u, v, false), moved);
                        if (moved) ++pairs;
                        sweptPairs += with.SweptRejectsFirst - swept;
                    }
                    Assert.Equal(without.Pos, with.Pos);
                    Assert.Equal(0, without.SweptRejectsFirst);
                    Assert.Equal((without.TotalSingleEvals, without.TotalJointEvals), (with.TotalSingleEvals, with.TotalJointEvals));
                }
            }
            Assert.True(single > 5 && pairs > 5, single + " moves of one vertex, " + pairs + " of two");
            // (and rejected places were found by the triangle whose sweep was in the way before, without counting their defects)
            Assert.True(sweptSingle + sweptPairs > 50, sweptSingle + " and " + sweptPairs + " places");
        }

        // a sweep left out would let a triangle pass through another one
        [Fact]
        public void SweptOrder_TakesEveryTriangleOnce_TheLastRejectedFirst()
        {
            for (int count = 1; count < 8; ++count)
                for (int last = -1; last < count + 2; ++last) {
                    var state = new ExactMeshPartition.CoupledComplexState { LastSweptReject = last };
                    int[] order = Enumerable.Range(0, count).Select(i => ExactMeshPartition.swept_order(state, i, count)).ToArray();
                    Assert.Equal(Enumerable.Range(0, count), order.OrderBy(k => k));
                    if (last >= 0 && last < count) Assert.Equal(last, order[0]);
                }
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
