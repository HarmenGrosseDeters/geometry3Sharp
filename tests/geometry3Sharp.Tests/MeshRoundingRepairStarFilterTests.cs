using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;
using Ops = g3.ExactMeshBoolean.Operations;

namespace geometry3Sharp.Tests
{
    // The star filter of the rounding's new side (#1630, O3a): an added triangle and a current one that share only a hub vertex
    // are tested only where their azimuth ranges around the hub overlap (MeshStarIntersections, #2230). The result, evaluations
    // and pair tests must be those without the filter, bit for bit; with CheckOnThisThread every pair the filter takes is tested
    // and must not intersect
    public class MeshRoundingRepairStarFilterTests
    {
        struct Run
        {
            public string Hash;
            public long Evaluations, PairTests, Skipped, Enumerated, Made, Remaining, Taken;
            public bool LimitReached, Clean, Checked;
            public int Triangles;
        }

        static Run Boolean(DMesh3 a, DMesh3 b, Ops operation, bool filter, bool check = false, long maxPairTests = 5000000)
        {
            MeshRoundingRepair.NoStarFilterOnThisThread = filter == false;
            MeshRoundingRepair.CheckOnThisThread = check;
            // (the star filter alone: the hub batch of O3b step 1 takes most star triangles without asking it, so the pairs it
            // takes, Skipped, would not count them; MeshRoundingRepairHubBatchTests show the batch gives the same run)
            MeshRoundingRepair.NoHubBatchOnThisThread = true;
            try {
                var op = new ExactMeshBoolean(a, b, operation) { RoundingMaxPairTests = maxPairTests };
                Assert.True(op.Compute(), op.Error);
                var r = new Run {
                    Hash = MeshRoundingRepairPartnerListsTests.Hash(op.Result),
                    Evaluations = op.Rounding.Evaluations, PairTests = op.Rounding.PairTests, Skipped = op.Rounding.StarSkippedPairs,
                    LimitReached = op.Rounding.EvaluationLimitReached, Clean = op.RoundingClean, Triangles = op.Result.TriangleCount,
                    Enumerated = op.Rounding.EnumeratedNeighbours, Made = op.Rounding.ExactPairTests,
                    Taken = op.Rounding.StarTakenNeighbours, Checked = check,
                    Remaining = op.Rounding.RemainingIntersections + op.Rounding.RemainingDegenerate + op.Rounding.RemainingFalseContacts
                };
                if (r.LimitReached == false && r.Triangles > 0)
                    Assert.Equal("", MeshRobustRepair.NotCleanReason(op.Result));
                return r;
            } finally {
                MeshRoundingRepair.NoStarFilterOnThisThread = false;
                MeshRoundingRepair.CheckOnThisThread = false;
                MeshRoundingRepair.NoHubBatchOnThisThread = false;
            }
        }

        static void AssertSame(Run reference, Run filtered)
        {
            Assert.Equal(reference.Hash, filtered.Hash);
            Assert.Equal(reference.Evaluations, filtered.Evaluations);
            AssertFilterEffort(reference, filtered);
            Assert.Equal(reference.LimitReached, filtered.LimitReached);
            Assert.Equal(reference.Clean, filtered.Clean);
        }

        // (b2, #2380): the budget counts the exact tests made, so a filter that makes fewer of them changes the count by design;
        // what is independent of the filter is the box neighbours enumerated, and the filter makes no more exact tests
        internal static void AssertSameEffort(long enumeratedOff, long madeOff, long enumeratedOn, long madeOn)
        {
            Assert.Equal(enumeratedOff, enumeratedOn);
            Assert.True(madeOn <= madeOff, $"{madeOn} exact tests with the filter, {madeOff} without");
        }

        // (#2478 lever 2) the effort counts the box neighbours the new side keeps, those not removed and not taken by the filter: with
        // the filter it is at most the one without, and where CheckOnThisThread counts what the filter takes (StarTakenNeighbours:
        // those the index and the batch do not list, too), exactly that less. (Before lever 2 every neighbour counted, with or
        // without the filter: AssertSameEffort's equality, which the partner lists keep)
        static void AssertFilterEffort(Run reference, Run filtered)
        {
            Assert.True(filtered.Enumerated <= reference.Enumerated, $"{filtered.Enumerated} neighbours counted with the filter, {reference.Enumerated} without");
            if (filtered.Checked)
                Assert.Equal(reference.Enumerated, filtered.Enumerated + filtered.Taken);
            Assert.True(filtered.Made <= reference.Made, $"{filtered.Made} exact tests with the filter, {reference.Made} without");
        }

        // a budget that stops the run without the filter: with it the effort counted is at most as large at every evaluation, so
        // the stop comes at the same evaluation or later (or not at all), and the defects left are at most as many (#2380 (b2))
        internal static void AssertStopsNoEarlier(long evaluationsOff, long remainingOff, long evaluationsOn, long remainingOn)
        {
            Assert.True(evaluationsOn >= evaluationsOff, $"the stop with the filter at {evaluationsOn} evaluations, without at {evaluationsOff}");
            Assert.True(remainingOn <= remainingOff, $"{remainingOn} defects left with the filter, {remainingOff} without");
        }

        // the #1630 union: the same mesh, evaluations and pair tests as without the filter, which takes most of the new side's
        // hub pairs (about 2.5M of 2.7M box neighbours at n = 1920)
        [Theory]
        [InlineData(240)]
        [InlineData(480)]
        [InlineData(960)]
        public void ShiftedCylinderUnion_IsTheUnfilteredResultBitForBit(int n)
        {
            DMesh3[] m = MeshRoundingRepairPartnerListsTests.ShiftedCylinder(n);
            Run reference = Boolean(m[0], m[1], Ops.Union, filter: false);
            Run filtered = Boolean(m[0], m[1], Ops.Union, filter: true);
            AssertSame(reference, filtered);
            Assert.Equal(0, reference.Skipped);
            Assert.True(filtered.Skipped > 100L * n, $"{filtered.Skipped} pairs taken");
        }

        // every pair the filter takes is tested (CheckOnThisThread) and does not intersect, on the cylinder; the bumpy blob and its
        // 2-ulp shift (no hub: nothing taken) and a cylinder minus its copy turned by 1e-9 rad give the unfiltered result
        [Theory]
        [InlineData("cylinder", 70)]
        [InlineData("cylinder", 130)]
        [InlineData("blob", 0)]
        [InlineData("turned cylinder", 30)]
        public void EveryPairTheFilterTakes_DoesNotIntersect(string shape, int n)
        {
            DMesh3 a, b;
            Ops op = Ops.Union;
            if (shape == "cylinder") {
                DMesh3[] m = MeshRoundingRepairPartnerListsTests.ShiftedCylinder(n);
                a = m[0]; b = m[1];
            } else if (shape == "blob") {
                a = MeshRoundingRepairPartnerListsTests.Blob(Vector3d.Zero, 12);
                b = MeshRoundingRepairPartnerListsTests.Shifted(a, 2);
            } else {
                a = MeshRoundingRepairPartnerListsTests.ShiftedCylinder(n)[0];
                b = new DMesh3(a);
                MeshTransforms.Rotate(b, Vector3d.Zero, new Quaterniond(Vector3d.AxisZ, 1e-9));
                op = Ops.Difference;
            }
            Run reference = Boolean(a, b, op, filter: false);
            Run checkedRun = Boolean(a, b, op, filter: true, check: true);
            AssertSame(reference, checkedRun);
            if (shape == "cylinder")
                Assert.True(checkedRun.Skipped > 0);
            else if (shape == "blob")
                Assert.Equal(0, checkedRun.Skipped);
        }

        // a budget that stops the repair part way: the filter makes fewer exact tests, so the stop comes no earlier and leaves no
        // more defects (#2380 (b2))
        [Fact]
        public void ShiftedCylinderUnion_TheEffortLimitStopsNoEarlier()
        {
            DMesh3[] m = MeshRoundingRepairPartnerListsTests.ShiftedCylinder(240);
            // (#2478 lever 2: was 60000; the reference counts about 72k in all now, its last evaluations starting below 60k)
            Run reference = Boolean(m[0], m[1], Ops.Union, filter: false, maxPairTests: 40000);
            Run filtered = Boolean(m[0], m[1], Ops.Union, filter: true, maxPairTests: 40000);
            Assert.True(reference.LimitReached);
            AssertStopsNoEarlier(reference.Evaluations, reference.Remaining, filtered.Evaluations, filtered.Remaining);
        }

        // in every frame the filtered result is the unfiltered one (the rotated frame's union is not clean either way at this size:
        // its rounding, not the filter); the 2^k frames give the same bits after mapping back and take the same pairs
        [Theory, MemberData(nameof(Similarity.Names), MemberType = typeof(Similarity))]
        public void ShiftedCylinderUnion_EveryFrame_IsTheUnfilteredResult(string frame)
        {
            Similarity s = Similarity.ByName(frame);
            DMesh3[] m = MeshRoundingRepairPartnerListsTests.ShiftedCylinder(70);
            DMesh3 a = Invariance.Transformed(m[0], s), b = Invariance.Transformed(m[1], s);
            Run reference = Boolean(a, b, Ops.Union, filter: false);
            Run filtered = Boolean(a, b, Ops.Union, filter: true);
            AssertSame(reference, filtered);
            if (s.IsExact) {
                Run identity = Boolean(m[0], m[1], Ops.Union, filter: true);
                Assert.True(identity.Skipped > 0);
                Assert.Equal(identity.Skipped, filtered.Skipped);
                var op = new ExactMeshBoolean(a, b, Ops.Union);
                Assert.True(op.Compute(), op.Error);
                Assert.Equal(identity.Hash, MeshRoundingRepairPartnerListsTests.Hash(Invariance.MappedBack(op.Result, s)));
            }
        }

        // Compute twice on one instance: the same result and the same pairs taken (the axes and ranges of one Apply are not reused)
        [Fact]
        public void ShiftedCylinderUnion_ComputeTwice_SameResult()
        {
            DMesh3[] m = MeshRoundingRepairPartnerListsTests.ShiftedCylinder(130);
            var op = new ExactMeshBoolean(m[0], m[1], Ops.Union);
            Assert.True(op.Compute(), op.Error);
            string first = MeshRoundingRepairPartnerListsTests.Hash(op.Result);
            long skipped = op.Rounding.StarSkippedPairs;
            Assert.True(op.Compute(), op.Error);
            Assert.Equal(first, MeshRoundingRepairPartnerListsTests.Hash(op.Result));
            Assert.Equal(skipped, op.Rounding.StarSkippedPairs);
        }

        // WedgeInterval and IntervalsOverlap give the pairs of Candidates: on random stars (with link vertices across the cut at
        // +-pi and near-antiparallel wedges), a pair of two non-wide wedges is a candidate exactly where their intervals overlap
        [Theory]
        [InlineData(1)]
        [InlineData(2)]
        [InlineData(3)]
        public void IntervalFunctions_GiveTheCandidatesOfTheSweep(int seed)
        {
            var rnd = new Random(seed);
            for (int it = 0; it < 40; ++it) {
                int count = 3 + rnd.Next(20);
                var hub = new Vector3d(rnd.NextDouble() * 10 - 5, rnd.NextDouble() * 10 - 5, rnd.NextDouble() * 10 - 5);
                var a = new Vector3d[count];
                var b = new Vector3d[count];
                for (int i = 0; i < count; ++i) {
                    double t0 = rnd.NextDouble() * 2 * Math.PI, w = rnd.NextDouble() * (i % 7 == 0 ? 3.1 : 1.2);
                    a[i] = hub + new Vector3d(Math.Cos(t0), Math.Sin(t0), 0.3 * (rnd.NextDouble() - 0.5));
                    b[i] = hub + new Vector3d(Math.Cos(t0 + w), Math.Sin(t0 + w), 0.3 * (rnd.NextDouble() - 0.5));
                }
                var axis = new Vector3d(0.1 * rnd.NextDouble(), 0.1 * rnd.NextDouble(), 1);
                long[] keys = MeshStarIntersections.Candidates(hub, a, b, count, axis);
                if (keys == null)
                    continue;
                var candidates = new HashSet<long>(keys);
                Vector3d e1, e2;
                MeshStarIntersections.Basis(axis, out e1, out e2);
                var ok = new bool[count];
                var lo = new double[count];
                var hi = new double[count];
                for (int i = 0; i < count; ++i)
                    ok[i] = MeshStarIntersections.WedgeInterval(a[i] - hub, b[i] - hub, e1, e2, out lo[i], out hi[i]);
                for (int i = 0; i < count; ++i)
                    for (int j = i + 1; j < count; ++j) {
                        if (ok[i] == false || ok[j] == false) {
                            Assert.Contains(((long)i << 32) | (uint)j, candidates);
                            continue;
                        }
                        bool overlap = MeshStarIntersections.IntervalsOverlap(lo[i], hi[i], lo[j], hi[j]);
                        Assert.True(overlap == MeshStarIntersections.IntervalsOverlap(lo[j], hi[j], lo[i], hi[i]), "symmetric");
                        Assert.True(overlap == candidates.Contains(((long)i << 32) | (uint)j), $"seed {seed}, star {it}, pair {i} {j}: overlap {overlap}");
                    }
            }
        }

        // ---- star_apart on a constructed fan (the state the new loop relies on) ----

        // a fan of 80 wedges in z = 0 around a hub (unit radius), and optionally a second fan at (3, 0, 0) with a bridge triangle
        // (hub, hub2, (1.5, 0.5, 0)); rim[k] are the rim vertices of the first fan
        sealed class Fans
        {
            public DMesh3 Mesh = new DMesh3();
            public int Hub, Hub2 = -1, Bridge = -1;
            public int[] Rim, Wedge;

            public Fans(bool two)
            {
                Hub = Mesh.AppendVertex(Vector3d.Zero);
                Rim = new int[80];
                for (int k = 0; k < 80; ++k)
                    Rim[k] = Mesh.AppendVertex(new Vector3d(Math.Cos(2 * Math.PI * k / 80), Math.Sin(2 * Math.PI * k / 80), 0));
                Wedge = new int[80];
                for (int k = 0; k < 80; ++k)
                    Wedge[k] = Mesh.AppendTriangle(Hub, Rim[k], Rim[(k + 1) % 80]);
                if (two) {
                    Hub2 = Mesh.AppendVertex(new Vector3d(3, 0, 0));
                    var rim2 = new int[80];
                    for (int k = 0; k < 80; ++k)
                        rim2[k] = Mesh.AppendVertex(new Vector3d(3 + Math.Cos(2 * Math.PI * k / 80), Math.Sin(2 * Math.PI * k / 80), 0));
                    for (int k = 0; k < 80; ++k)
                        Mesh.AppendTriangle(Hub2, rim2[k], rim2[(k + 1) % 80]);
                    int p = Mesh.AppendVertex(new Vector3d(1.5, 0.5, 0));
                    Bridge = Mesh.AppendTriangle(Hub, Hub2, p);
                }
            }

            public Vector3d P(int v) => Mesh.GetVertex(v);
            public Triangle3d T(Index3i t) => new Triangle3d(P(t.a), P(t.b), P(t.c));
        }

        // the proposed triangle (hub, rim 0, rim 1) against the wedges: apart from a wedge across the hub, not from one that shares
        // an edge, nor from one whose rim was moved next to it after its range was cached (by set_vertex alone, or by an edit of the
        // mesh and mark_dirty alone: either drops the range)
        [Theory]
        [InlineData("set_vertex")]
        [InlineData("mark_dirty")]
        public void StarApart_SeesTheCurrentWedge_AfterAMove(string how)
        {
            var f = new Fans(false);
            var r = new MeshRoundingRepair(f.Mesh);
            var t = new Index3i(f.Hub, f.Rim[0], f.Rim[1]);
            Assert.True(r.StarApartForTests(t, f.T(t), f.Wedge[40]));
            Assert.False(r.StarApartForTests(t, f.T(t), f.Wedge[1]));
            // rim 41 (a corner of wedge 40) moved next to rim 0: wedge 40 now spans the directions of t
            Vector3d to = new Vector3d(Math.Cos(0.01), Math.Sin(0.01), 0);
            if (how == "set_vertex")
                r.SetVertexForTests(f.Rim[41], to);
            else {
                f.Mesh.SetVertex(f.Rim[41], to);
                r.MarkDirtyForTests(f.Wedge[40]);
            }
            Assert.False(r.StarApartForTests(t, f.T(t), f.Wedge[40]));
        }

        // a hub that the edit moves is not one point for the two triangles: no decision; at its own position it is
        [Fact]
        public void StarApart_DecidesNothing_WhereTheHubMoves()
        {
            var f = new Fans(false);
            var r = new MeshRoundingRepair(f.Mesh);
            var t = new Index3i(f.Hub, f.Rim[0], f.Rim[1]);
            Vector3d moved = new Vector3d(0, 0, 0.5);
            var T = new Triangle3d(moved, f.P(f.Rim[0]), f.P(f.Rim[1]));
            Assert.False(r.StarApartForTests(t, T, f.Wedge[40], f.Hub, moved));
            Assert.True(r.StarApartForTests(t, f.T(t), f.Wedge[40], f.Hub, f.P(f.Hub)));
        }

        // an added triangle whose range is not determined (a link vertex on the axis: WIDE) is tested with every neighbour, also
        // right after a triangle whose range was apart
        [Fact]
        public void StarApart_DecidesNothing_ForAWideAddedTriangle()
        {
            var f = new Fans(false);
            var r = new MeshRoundingRepair(f.Mesh);
            var t = new Index3i(f.Hub, f.Rim[0], f.Rim[1]);
            Assert.True(r.StarApartForTests(t, f.T(t), f.Wedge[40]));
            var wide = new Triangle3d(f.P(f.Hub), new Vector3d(0, 0, 1), f.P(f.Rim[1]));
            Assert.False(r.StarApartForTests(t, wide, f.Wedge[40]));
        }

        // a triangle at two hubs has a range per hub: the bridge (hub, hub2, p), seen first from hub, then from hub2 by a wedge of
        // hub2's fan that points at it
        [Fact]
        public void StarApart_KeepsTheRangeOfTheHubAsked()
        {
            var f = new Fans(true);
            var r = new MeshRoundingRepair(f.Mesh);
            var t1 = new Index3i(f.Hub, f.Rim[0], f.Rim[1]);
            Assert.False(r.StarApartForTests(t1, f.T(t1), f.Bridge));
            // from hub2 the bridge spans the directions from about 162 to 180 degrees; this wedge spans 165 to 175
            var a = new Vector3d(3 + Math.Cos(Math.PI * 165 / 180), Math.Sin(Math.PI * 165 / 180), 0);
            var b = new Vector3d(3 + Math.Cos(Math.PI * 175 / 180), Math.Sin(Math.PI * 175 / 180), 0);
            int va = f.Mesh.AppendVertex(a), vb = f.Mesh.AppendVertex(b);
            var t2 = new Index3i(f.Hub2, va, vb);
            Assert.False(r.StarApartForTests(t2, new Triangle3d(f.P(f.Hub2), a, b), f.Bridge));
            // and a wedge of hub2 that points away from it is apart
            var c = new Vector3d(3 + Math.Cos(0.1), Math.Sin(0.1), 0);
            var d = new Vector3d(3 + Math.Cos(0.2), Math.Sin(0.2), 0);
            int vc = f.Mesh.AppendVertex(c), vd = f.Mesh.AppendVertex(d);
            Assert.True(r.StarApartForTests(new Index3i(f.Hub2, vc, vd), new Triangle3d(f.P(f.Hub2), c, d), f.Bridge));
        }

        // a current wedge whose range is not determined (a link vertex on the axis: WIDE) is tested with every added triangle:
        // x crosses t along the ray (-1, 0, 0) (review of #2385, M11)
        [Fact]
        public void StarApart_DecidesNothing_ForAWideCurrentWedge()
        {
            var f = new Fans(false);
            var r = new MeshRoundingRepair(f.Mesh);
            var t = new Index3i(f.Hub, f.Rim[38], f.Rim[42]);
            Assert.True(r.StarApartForTests(t, f.T(t), f.Wedge[0]));   // (fixes the hub's axis: z)
            int top = f.Mesh.AppendVertex(new Vector3d(0, 0, 1)), q = f.Mesh.AppendVertex(new Vector3d(-1, 0, -0.5));
            int x = f.Mesh.AppendTriangle(f.Hub, top, q);
            Assert.True(x >= 0);
            Assert.False(r.StarApartForTests(t, f.T(t), x));
        }

        // a reused instance: the caller moves a vertex between two Apply calls; the second Apply must drop the cached ranges and
        // its counter (review of #2385, M14 and M20). A fan of 70 wedges over 0 .. 315 degrees with float-exact corners, so that
        // Apply makes no edit; the proposed t is in the empty sector, and the caller's move turns the last wedge into it
        [Fact]
        public void StarApart_AfterACallerEditAndApply_SeesTheCurrentWedge()
        {
            var m = new DMesh3();
            int hub = m.AppendVertex(Vector3d.Zero);
            Func<double, Vector3d> at = (deg) => new Vector3d((float)Math.Cos(deg * Math.PI / 180), (float)Math.Sin(deg * Math.PI / 180), 0);
            var rim = new int[71];
            for (int k = 0; k <= 70; ++k) rim[k] = m.AppendVertex(at(4.5 * k));
            var w = new int[70];
            for (int k = 0; k < 70; ++k) w[k] = m.AppendTriangle(hub, rim[k], rim[k + 1]);
            int a = m.AppendVertex(at(330)), b = m.AppendVertex(at(340));
            var t = new Index3i(hub, a, b);
            var T = new Triangle3d(Vector3d.Zero, at(330), at(340));
            var r = new MeshRoundingRepair(m);
            Assert.True(r.StarApartForTests(t, T, w[69]));
            m.SetVertex(rim[70], at(335));
            r.StarSkippedPairs = 5;
            r.Apply();
            // (Apply made no edit at the wedge: only its reset can drop the cached range; and it counts from 0)
            Assert.Equal(at(335), m.GetVertex(rim[70]));
            Assert.Equal(new Index3i(hub, rim[69], rim[70]), m.GetTriangle(w[69]));
            Assert.Equal(0, r.StarSkippedPairs);
            Assert.False(r.StarApartForTests(t, T, w[69]));
        }

        // intervals that touch at one end overlap (closed comparisons, as the sweep of Candidates; review of #2385, M3)
        [Fact]
        public void IntervalsOverlap_IsClosed()
        {
            Assert.True(MeshStarIntersections.IntervalsOverlap(0, 1, 1, 2));
            Assert.True(MeshStarIntersections.IntervalsOverlap(1, 2, 0, 1));
            Assert.False(MeshStarIntersections.IntervalsOverlap(0, 1, 1.5, 2));
            // across the cut: [3, 3.5] and [-2.9, -2.7] are 2 pi - 0.4 apart one way, overlapping after the shift by 2 pi
            Assert.True(MeshStarIntersections.IntervalsOverlap(3.0, 3.5, -2.9, -2.7));
        }
    }
}
