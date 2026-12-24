using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;
using Ops = g3.ExactMeshBoolean.Operations;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// #2478 lever 2: the hub queries of the rounding's new side answered by a persistent index (the rest of the mesh in a box tree,
    /// each hub's star by azimuth), and the effort counting the neighbours the loop keeps (not removed, not taken by the star filter)
    /// instead of every box neighbour. The reference is LegacyEffortOnThisThread: the code before (no index, every neighbour counted,
    /// the old side's too). Where it finishes, the run is the same, test for test; where it stops at the budget, the run makes the
    /// same tests up to that stop with no more effort at any evaluation, and goes on.
    /// </summary>
    public class MeshRoundingRepairHubIndexTests
    {
        sealed class Run
        {
            public string Hash;
            public long Evaluations, ExactTests, Effort, Enumerated, IndexQueries, IndexFallbacks, DirtyTreeBuilds, Sorts, RestBuilds, ChargeChecks;
            public bool LimitReached, Clean;
            public int Degenerate;
            public List<long> Tests, Efforts, DirtyTrees;
            public long[] Reasons;
            public DMesh3 Result;
        }

        static Run Union(DMesh3[] m, bool legacy = false, long budget = 5000000, bool check = false, bool logs = true)
        {
            MeshRoundingRepair.LegacyEffortOnThisThread = legacy;
            MeshRoundingRepair.NoFarPairsOnThisThread = true; // (#2764: test for test as the reference, which has no such filter; MeshRoundingRepairFarPairsTests has the runs with it)
            MeshRoundingRepair.CheckOnThisThread = check;
            var tests = logs ? new List<long>() : null;
            var efforts = logs ? new List<long>() : null;
            var dirtyTrees = logs ? new List<long>() : null;
            MeshRoundingRepair.TestLogOnThisThread = tests;
            MeshRoundingRepair.EffortLogOnThisThread = efforts;
            MeshRoundingRepair.DirtyTreeLogOnThisThread = dirtyTrees;
            try {
                var op = new ExactMeshBoolean(new DMesh3(m[0]), new DMesh3(m[1]), Ops.Union) { RoundingMaxPairTests = budget };
                Assert.True(op.Compute(), op.Error);
                MeshRoundingRepair R = op.Rounding;
                var r = new Run {
                    Hash = MeshRoundingRepairPartnerListsTests.Hash(op.Result), Result = op.Result,
                    Evaluations = R.Evaluations, ExactTests = R.ExactPairTests, Effort = R.PairTests, Enumerated = R.EnumeratedNeighbours,
                    IndexQueries = R.HubIndexQueries, IndexFallbacks = R.HubIndexFallbacks, Reasons = (long[])R.HubIndexFallbackReasons.Clone(),
                    LimitReached = R.EvaluationLimitReached, Clean = op.RoundingClean, Degenerate = R.RemainingDegenerate,
                    Tests = tests, Efforts = efforts, DirtyTreeBuilds = R.DirtyTreeBuilds, DirtyTrees = dirtyTrees,
                    Sorts = R.HubIndexSorts, RestBuilds = R.HubIndexRestBuilds, ChargeChecks = R.ChargeChecks
                };
                if (r.LimitReached == false)
                    Assert.Equal("", MeshRobustRepair.NotCleanReason(op.Result));
                return r;
            } finally {
                MeshRoundingRepair.LegacyEffortOnThisThread = false;
                MeshRoundingRepair.NoFarPairsOnThisThread = false;
                MeshRoundingRepair.CheckOnThisThread = false;
                MeshRoundingRepair.TestLogOnThisThread = null;
                MeshRoundingRepair.EffortLogOnThisThread = null;
                MeshRoundingRepair.DirtyTreeLogOnThisThread = null;
            }
        }

        // the effort at the start of every evaluation is at most the reference's, up to the reference's last evaluation
        static void AssertNoMoreEffort(Run reference, Run run)
        {
            int n = Math.Min(reference.Efforts.Count, run.Efforts.Count);
            Assert.Equal(reference.Efforts.Count, n);
            for (int k = 0; k < n; ++k)
                Assert.True(run.Efforts[k] <= reference.Efforts[k], $"evaluation {k}: effort {run.Efforts[k]}, reference {reference.Efforts[k]}");
        }

        // where the reference finishes: the same run, test for test (the exact tests, in their order, with their evaluations)
        [Theory]
        [InlineData(500)]
        [InlineData(1000)]
        public void WhereTheReferenceFinishes_TheSameRun_TestForTest(int n)
        {
            DMesh3[] m = MeshRoundingRepairFanCylinderTests.FanCylZ(n);
            Run reference = Union(m, legacy: true), run = Union(m);
            Assert.False(reference.LimitReached);
            Assert.Equal(reference.Hash, run.Hash);
            Assert.Equal(reference.Evaluations, run.Evaluations);
            Assert.Equal(reference.ExactTests, run.ExactTests);
            Assert.Equal(reference.Tests, run.Tests);
            AssertNoMoreEffort(reference, run);
            // (near's structures rebuilt where the reference's were: sync_near where a query of near is no longer made)
            Assert.Equal(reference.DirtyTreeBuilds, run.DirtyTreeBuilds);
            Assert.Equal(reference.DirtyTrees, run.DirtyTrees);
            Assert.Equal(4L * n, run.IndexQueries);
            Assert.Equal(0, run.IndexFallbacks);
            Assert.Equal(0, reference.IndexQueries);
            // (the effort counts the exact tests and 1/16 of the neighbours kept: far below the reference's, which counted every
            // neighbour, the hub's whole star per query)
            Assert.True(16 * run.Effort < 3 * reference.Effort, $"{run.Effort} against {reference.Effort}");
        }

        // where the reference stops at the budget: the same tests up to its stop, no more effort at any of its evaluations, and the
        // run goes on to clean
        [Fact]
        public void WhereTheReferenceStops_TheSameTestsUpToTheStop_AndTheRunGoesOn()
        {
            DMesh3[] m = MeshRoundingRepairFanCylinderTests.FanCylZ(2000);
            Run reference = Union(m, legacy: true, budget: 1000000), run = Union(m, budget: 1000000);
            Assert.True(reference.LimitReached);
            Assert.True(reference.Degenerate > 1000, $"{reference.Degenerate} degenerate triangles left");
            Assert.False(run.LimitReached);
            Assert.True(run.Clean);
            Assert.Equal(0, run.Degenerate);
            long last = reference.Tests.Count > 0 ? reference.Tests[reference.Tests.Count - 1] >> 32 : 0;
            Assert.True(last > 1000);
            Assert.Equal(reference.Tests, run.Tests.Where(e => (e >> 32) <= last).ToList());
            AssertNoMoreEffort(reference, run);
        }

        // with CheckOnThisThread every indexed query is compared with near (the neighbours it leaves out are removed or taken by the
        // star filter, and it lists no others) and every pair the filter takes is tested: the same run as unchecked
        [Fact]
        public void TheCheckedRun_IsTheRun()
        {
            DMesh3[] m = MeshRoundingRepairFanCylinderTests.FanCylZ(300);
            Run run = Union(m, logs: false), check = Union(m, check: true, logs: false);
            Assert.True(check.IndexQueries > 1000);
            Assert.Equal(run.Hash, check.Hash);
            Assert.Equal(run.Evaluations, check.Evaluations);
        }

        // a fan whose every other rim vertex has a twin one ulp away: every edit adds triangles at the hub only, so no query of near is
        // made but those of the index; near's dirty tree must be rebuilt where the reference rebuilt it (sync_near), in the index's
        // query and in the old side from the partner lists
        static DMesh3 FanOfNeedles(int n)
        {
            var m = new DMesh3();
            int h = m.AppendVertex(new Vector3d(0, 0, 0));
            var rim = new List<int>();
            for (int i = 0; i < n; ++i) {
                double a = 2 * Math.PI * i / n;
                double x = (float)PortableMath.Cos(a), y = (float)PortableMath.Sin(a);
                rim.Add(m.AppendVertex(new Vector3d(x, y, 0)));
                if (i % 2 == 0)
                    rim.Add(m.AppendVertex(new Vector3d(BitConverter.Int64BitsToDouble(BitConverter.DoubleToInt64Bits(x) + 1), y, 0)));
            }
            for (int i = 0; i < rim.Count; ++i)
                Assert.True(m.AppendTriangle(h, rim[i], rim[(i + 1) % rim.Count]) >= 0);
            return m;
        }

        [Theory]
        [InlineData(300)]
        public void TheDirtyTree_IsBuiltWhereTheReferenceBuiltIt_WhenOnlyTheIndexQueries(int n)
        {
            var logs = new List<long>[2];
            string[] hashes = new string[2];
            long[] builds = new long[2], queries = new long[2];
            for (int k = 0; k < 2; ++k) {
                logs[k] = new List<long>();
                MeshRoundingRepair.LegacyEffortOnThisThread = k == 0;
                MeshRoundingRepair.DirtyTreeLogOnThisThread = logs[k];
                try {
                    var m = FanOfNeedles(n);
                    var r = new MeshRoundingRepair(m);
                    r.Apply();
                    hashes[k] = MeshRoundingRepairPartnerListsTests.Hash(m);
                    builds[k] = r.DirtyTreeBuilds;
                    queries[k] = r.HubIndexQueries;
                } finally {
                    MeshRoundingRepair.LegacyEffortOnThisThread = false;
                    MeshRoundingRepair.NoFarPairsOnThisThread = false;
                    MeshRoundingRepair.DirtyTreeLogOnThisThread = null;
                }
            }
            Assert.Equal(hashes[0], hashes[1]);
            Assert.True(queries[1] > 0, "the index answered nothing");
            Assert.True(builds[0] > 1, $"the reference built the dirty tree {builds[0]} times");
            Assert.Equal(builds[0], builds[1]);
            Assert.Equal(logs[0], logs[1]);
        }

        // ---- the charge, exactly (#2478: kills the mutants that charge removed or taken neighbours, or list outside the box) ----

        // CheckOnThisThread compares every query's charge with near's neighbours of the added triangle that are not removed, not
        // tested by the old partners' pass and not taken by star_apart: an equality, not a bound
        [Theory]
        [InlineData("fan", 240)]
        [InlineData("clustered fan", 240)]
        public void TheCharge_OfEveryQuery_IsExactlyNearsKeptNeighbours(string shape, int n)
        {
            DMesh3[] m = MeshRoundingRepairFanCylinderTests.FanCylZ(n, shape == "fan" ? 0 : 0.6);
            Run run = Union(m, check: true, logs: false);
            Assert.False(run.LimitReached);
            Assert.True(run.ChargeChecks > 0, "no query was checked");
            Assert.Equal(run.Evaluations > 0, run.ChargeChecks > 0);
        }

        // the fan's stars are re-sorted after many changes and the rest index is rebuilt: bounds both ways (without the re-sort the
        // sorts stay at one per hub; without the rebuild the rest index is built once and its changed set grows with the run)
        [Fact]
        public void TheStarsAreResorted_AndTheRestRebuilt_WithTheChanges()
        {
            Run run = Union(MeshRoundingRepairFanCylinderTests.FanCylZ(1000), logs: false);
            Assert.Equal(2000, run.Evaluations);
            Assert.InRange(run.Sorts, 10, 120);
            Assert.InRange(run.RestBuilds, 2, 40);
            Assert.Equal(0, run.IndexFallbacks);
        }

        // ---- the queries the index leaves to near, one reason each (HubIndexQueryForTests, the hubs of an Apply on the mesh) ----

        static MeshRoundingRepair Applied(DMesh3 m)
        {
            var r = new MeshRoundingRepair(m);
            r.Apply();
            return r;
        }

        // a fan of n triangles around (cx, cy, 0) in z = 0, radius 1
        static int Fan(DMesh3 m, double cx, double cy, int n, out int[] rim)
        {
            int h = m.AppendVertex(new Vector3d(cx, cy, 0));
            rim = new int[n];
            for (int i = 0; i < n; ++i) {
                double a = 2 * Math.PI * i / n;
                rim[i] = m.AppendVertex(new Vector3d(cx + PortableMath.Cos(a), cy + PortableMath.Sin(a), 0));
            }
            for (int i = 0; i < n; ++i)
                Assert.True(m.AppendTriangle(h, rim[i], rim[(i + 1) % n]) >= 0);
            return h;
        }

        static bool At(DMesh3 m, int tid, int v)
        {
            Index3i t = m.GetTriangle(tid);
            return t.a == v || t.b == v || t.c == v;
        }

        static Triangle3d Tri(DMesh3 m, Index3i t) => new Triangle3d(m.GetVertex(t.a), m.GetVertex(t.b), m.GetVertex(t.c));

        [Fact]
        public void AnAddedTriangleAtOneHub_IsAnswered_WithNearsNeighboursTheFilterDoesNotTake()
        {
            var m = new DMesh3();
            int[] rim;
            int h = Fan(m, 0, 0, 96, out rim);
            MeshRoundingRepair r = Applied(m);
            // a triangle at h over three wedges (a proposed one, not in the mesh)
            var t = new Index3i(h, rim[10], rim[13]);
            var list = new List<int>();
            Assert.Equal(MeshRoundingRepair.HubIndexReason.Answered, r.HubIndexQueryForTests(t, Tri(m, t), list));
            // the wedges 9 .. 13 (overlapping azimuths, or sharing rim 10 or 13) and no wedge far away
            for (int k = 10; k <= 12; ++k)
                Assert.True(list.Contains(m.FindTriangle(h, rim[k], rim[k + 1])), $"wedge {k} ({m.FindTriangle(h, rim[k], rim[k + 1])}) not in [{string.Join(",", list)}]");
            Assert.DoesNotContain(m.FindTriangle(h, rim[50], rim[51]), list);
            // (the window holds one wedge width beyond t: a few of the 96)
            Assert.True(list.Count <= 16, $"{list.Count} listed");
        }

        // a wedge of the star that has no azimuth range (its link vertices are opposite around the hub: it may contain the axis) is
        // listed with every query
        [Fact]
        public void AWideWedgeOfTheStar_IsListed()
        {
            var m = new DMesh3();
            int[] rim;
            int h = Fan(m, 0, 0, 96, out rim);
            // (its own vertices: the spoke to rim[40] has its two triangles already)
            int up = m.AppendVertex(-0.5 * m.GetVertex(rim[40])), side = m.AppendVertex(0.5 * m.GetVertex(rim[40]));
            int wide = m.AppendTriangle(h, side, up);
            Assert.True(wide >= 0);
            MeshRoundingRepair r = Applied(m);
            var t = new Index3i(h, rim[10], rim[13]);
            var list = new List<int>();
            Assert.Equal(MeshRoundingRepair.HubIndexReason.Answered, r.HubIndexQueryForTests(t, Tri(m, t), list));
            Assert.Contains(wide, list);
        }

        // a wedge of the star wider than the median by a factor (a width class of its own) is listed where its range overlaps the added
        // triangle's, and not far from it (the star filter takes it there)
        [Fact]
        public void AWedgeInAWiderClass_IsListedWhereItsRangeOverlaps_AndNotElsewhere()
        {
            var m = new DMesh3();
            int[] rim;
            int h = Fan(m, 0, 0, 96, out rim);
            // (a wedge from azimuth 40 to 80 of the 96: 2.6 rad wide, in a class of its own; the added triangle lies inside its range and
            // shares no corner with it: only the window of its class can list it)
            int up = m.AppendVertex(0.5 * m.GetVertex(rim[80]) + new Vector3d(0, 0, 0.01)), side = m.AppendVertex(0.5 * m.GetVertex(rim[40]) + new Vector3d(0, 0, 0.01));
            int wide = m.AppendTriangle(h, side, up);
            Assert.True(wide >= 0);
            MeshRoundingRepair r = Applied(m);
            var near = new Index3i(h, rim[76], rim[79]);
            var list = new List<int>();
            Assert.Equal(MeshRoundingRepair.HubIndexReason.Answered, r.HubIndexQueryForTests(near, Tri(m, near), list));
            Assert.Contains(wide, list);
            var far = new Index3i(h, rim[10], rim[13]);
            list.Clear();
            Assert.Equal(MeshRoundingRepair.HubIndexReason.Answered, r.HubIndexQueryForTests(far, Tri(m, far), list));
            Assert.DoesNotContain(wide, list);
        }

        // a wedge that shares a second corner with the added triangle is listed even where the edit moves that corner far away
        // in azimuth (the wedge's range, at the corner's current position, then lies outside the window of the added triangle's)
        [Fact]
        public void AWedgeSharingAMovedCorner_IsListed()
        {
            var m = new DMesh3();
            int[] rim;
            int h = Fan(m, 0, 0, 96, out rim);
            MeshRoundingRepair r = Applied(m);
            // rim[10] moved to 0.9 of rim[40]'s position: the proposed triangle (h, rim[10], rim[41]) spans azimuths 40..41
            Vector3d to = 0.9 * m.GetVertex(rim[40]);
            var t = new Index3i(h, rim[10], rim[41]);
            var T = new Triangle3d(m.GetVertex(h), to, m.GetVertex(rim[41]));
            var list = new List<int>();
            Assert.Equal(MeshRoundingRepair.HubIndexReason.Answered, r.HubIndexQueryForTests(t, T, list, rim[10], to));
            Assert.Contains(m.FindTriangle(h, rim[9], rim[10]), list);
            Assert.Contains(m.FindTriangle(h, rim[10], rim[11]), list);
        }

        // the same, the moved corner the third one of t (the second corner loop covers all of t's corners)
        [Fact]
        public void AWedgeSharingAMovedThirdCorner_IsListed()
        {
            var m = new DMesh3();
            int[] rim;
            int h = Fan(m, 0, 0, 96, out rim);
            MeshRoundingRepair r = Applied(m);
            Vector3d to = 0.9 * m.GetVertex(rim[40]);
            var t = new Index3i(h, rim[41], rim[10]);
            var T = new Triangle3d(m.GetVertex(h), m.GetVertex(rim[41]), to);
            var list = new List<int>();
            Assert.Equal(MeshRoundingRepair.HubIndexReason.Answered, r.HubIndexQueryForTests(t, T, list, rim[10], to));
            Assert.Contains(m.FindTriangle(h, rim[9], rim[10]), list);
            Assert.Contains(m.FindTriangle(h, rim[10], rim[11]), list);
        }

        // the hub moved as the second vertex of a joint move is left to near as the first one is
        [Fact]
        public void AnAddedTriangleAtAHubTheJointEditMoves_IsLeftToNear()
        {
            var m = new DMesh3();
            int[] rim;
            int h = Fan(m, 0, 0, 96, out rim);
            MeshRoundingRepair r = Applied(m);
            var t = new Index3i(h, rim[10], rim[13]);
            Assert.Equal(MeshRoundingRepair.HubIndexReason.MovedHub,
                r.HubIndexQueryForTests(t, Tri(m, t), new List<int>(), rim[40], m.GetVertex(rim[40]), h, new Vector3d(0.25, 0, 0)));
            Assert.Equal(MeshRoundingRepair.HubIndexReason.Answered,
                r.HubIndexQueryForTests(t, Tri(m, t), new List<int>(), rim[40], m.GetVertex(rim[40]), h, m.GetVertex(h)));
        }

        [Fact]
        public void AnAddedTriangleAtTwoHubs_IsLeftToNear()
        {
            int h1, h2;
            int[] top;
            DMesh3 m = MeshRoundingRepairHubBatchTests.TwoFansForTests(out h1, out h2, out top);
            MeshRoundingRepair r = Applied(m);
            var t = new Index3i(h1, h2, top[0]);
            Assert.Equal(MeshRoundingRepair.HubIndexReason.TwoHubs, r.HubIndexQueryForTests(t, Tri(m, t), new List<int>()));
        }

        [Fact]
        public void AnAddedTriangleAtAHubTheEditMoves_IsLeftToNear()
        {
            var m = new DMesh3();
            int[] rim;
            int h = Fan(m, 0, 0, 96, out rim);
            MeshRoundingRepair r = Applied(m);
            var t = new Index3i(h, rim[10], rim[13]);
            Assert.Equal(MeshRoundingRepair.HubIndexReason.MovedHub,
                r.HubIndexQueryForTests(t, Tri(m, t), new List<int>(), h, new Vector3d(0.25, 0, 0)));
            // (moved to its own position: one point for t and the star, answered)
            Assert.Equal(MeshRoundingRepair.HubIndexReason.Answered, r.HubIndexQueryForTests(t, Tri(m, t), new List<int>(), h, m.GetVertex(h)));
        }

        [Fact]
        public void AnAddedTriangleAtAHubWithFewerEdgesNow_IsLeftToNear()
        {
            var m = new DMesh3();
            int[] rim;
            int h = Fan(m, 0, 0, 64, out rim);
            MeshRoundingRepair r = Applied(m);
            // (two wedges removed after the Apply: their shared spoke goes, h has 63 edges, below HubDegree 64)
            Assert.Equal(MeshResult.Ok, m.RemoveTriangle(m.FindTriangle(h, rim[0], rim[1])));
            Assert.Equal(MeshResult.Ok, m.RemoveTriangle(m.FindTriangle(h, rim[1], rim[2])));
            Assert.True(m.GetVtxEdgeCount(h) < gs.MeshRepairMetrics.HubDegree);
            var t = new Index3i(h, rim[10], rim[13]);
            Assert.Equal(MeshRoundingRepair.HubIndexReason.FewEdges, r.HubIndexQueryForTests(t, Tri(m, t), new List<int>()));
        }

        [Fact]
        public void AnAddedTriangleWideAroundItsHub_IsLeftToNear()
        {
            var m = new DMesh3();
            int[] rim;
            int h = Fan(m, 0, 0, 96, out rim);
            MeshRoundingRepair r = Applied(m);
            // (a triangle with a corner straight above h, on the axis of the star: its azimuth there is not determined, the range
            // is wide)
            int a = m.AppendVertex(new Vector3d(0, 0, 0.5)), b = m.AppendVertex(new Vector3d(1, 0, 0));
            var t = new Index3i(h, a, b);
            var T = new Triangle3d(m.GetVertex(h), m.GetVertex(a), m.GetVertex(b));
            Assert.Equal(MeshRoundingRepair.HubIndexReason.Wide, r.HubIndexQueryForTests(t, T, new List<int>()));
        }

        // an added triangle whose box overlaps the star of another hub: that star's triangles with a box overlapping its box are
        // listed (the star filter takes none of them: it decides only pairs at the added triangle's hub)
        [Fact]
        public void AnAddedTriangleOverAnotherHubsStar_ListsThatStarsTrianglesInItsBox()
        {
            var m = new DMesh3();
            int[] rim1, rim2;
            int h1 = Fan(m, 0, 0, 96, out rim1);
            int h2 = Fan(m, 1.5, 0, 96, out rim2);
            MeshRoundingRepair r = Applied(m);
            // (a wedge of h1 towards the second fan: its box overlaps the box of that star)
            var t = new Index3i(h1, rim1[0], rim1[2]);
            var list = new List<int>();
            Assert.Equal(MeshRoundingRepair.HubIndexReason.Answered, r.HubIndexQueryForTests(t, Tri(m, t), list));
            var q = new AxisAlignedBox3d(m.GetVertex(t.a));
            q.Contain(m.GetVertex(t.b)); q.Contain(m.GetVertex(t.c));
            foreach (int x in m.VtxTrianglesItr(h2)) {
                bool overlaps = !(m.GetTriBounds(x).Max.x < q.Min.x || m.GetTriBounds(x).Min.x > q.Max.x || m.GetTriBounds(x).Max.y < q.Min.y
                    || m.GetTriBounds(x).Min.y > q.Max.y);
                Assert.Equal(overlaps, list.Contains(x));
            }
            Assert.Contains(list, x => At(m, x, h2));
            // (one towards the other side: none of the second star)
            var u = new Index3i(h1, rim1[48], rim1[50]);
            var listU = new List<int>();
            Assert.Equal(MeshRoundingRepair.HubIndexReason.Answered, r.HubIndexQueryForTests(u, Tri(m, u), listU));
            Assert.DoesNotContain(listU, x => At(m, x, h2));
        }

        // a star's box grows with a change after the index is built: a triangle of the second fan moved over the first is found
        // by a query at the first hub (the box of its star grown)
        [Fact]
        public void AStarsBox_GrowsWithAChange()
        {
            var m = new DMesh3();
            int[] rim1, rim2;
            int h1 = Fan(m, 0, 0, 96, out rim1);
            int h2 = Fan(m, 3, 0, 96, out rim2);
            MeshRoundingRepair r = Applied(m);
            var t = new Index3i(h1, rim1[0], rim1[2]);
            var list = new List<int>();
            Assert.Equal(MeshRoundingRepair.HubIndexReason.Answered, r.HubIndexQueryForTests(t, Tri(m, t), list));
            Assert.DoesNotContain(list, x => At(m, x, h2));
            // rim2[48] (at x = 2) moved to x = 0.95, inside t's box: its two wedges of h2 reach over
            m.SetVertex(rim2[48], new Vector3d(0.95, 0.01, 0));
            foreach (int x in m.VtxTrianglesItr(rim2[48]))
                r.MarkChangedForTests(x);
            list.Clear();
            Assert.Equal(MeshRoundingRepair.HubIndexReason.Answered, r.HubIndexQueryForTests(t, Tri(m, t), list));
            foreach (int x in m.VtxTrianglesItr(rim2[48]))
                Assert.Contains(x, list);
        }

        // a wedge of the star changed after the sort so that its range becomes wide (a corner moved onto the axis): listed
        [Fact]
        public void AWedgeChangedToWide_IsListed()
        {
            var m = new DMesh3();
            int[] rim;
            int h = Fan(m, 0, 0, 96, out rim);
            MeshRoundingRepair r = Applied(m);
            var t = new Index3i(h, rim[10], rim[13]);
            var list = new List<int>();
            Assert.Equal(MeshRoundingRepair.HubIndexReason.Answered, r.HubIndexQueryForTests(t, Tri(m, t), list));
            int w = m.FindTriangle(h, rim[60], rim[61]);
            Assert.DoesNotContain(w, list);
            // rim[60] moved straight above h: the wedge (h, rim[60], rim[61]) is wide around h
            m.SetVertex(rim[60], new Vector3d(0, 0, 0.5));
            foreach (int x in m.VtxTrianglesItr(rim[60]))
                r.MarkChangedForTests(x);
            list.Clear();
            Assert.Equal(MeshRoundingRepair.HubIndexReason.Answered, r.HubIndexQueryForTests(t, Tri(m, t), list));
            Assert.Contains(w, list);
        }

        // a mesh with many hubs (65 fans): answered, the stars of the others out of the way
        [Fact]
        public void AMeshWithManyHubs_IsAnswered()
        {
            var m = new DMesh3();
            int first = -1;
            int[] rim = null;
            for (int k = 0; k < 65; ++k) {
                int[] rk;
                int h = Fan(m, 3 * k, 0, 64, out rk);
                if (k == 0) { first = h; rim = rk; }
            }
            MeshRoundingRepair r = Applied(m);
            var t = new Index3i(first, rim[10], rim[13]);
            var list = new List<int>();
            Assert.Equal(MeshRoundingRepair.HubIndexReason.Answered, r.HubIndexQueryForTests(t, Tri(m, t), list));
            Assert.True(list.Count <= 16, $"{list.Count} listed");
        }

        // the index on or off (NoHubIndexOnThisThread: every hub query by near): the same run, test for test; without the index the
        // effort counts the star triangles near lists and the filter takes too, so it is at least as large at every evaluation. On
        // the fan cylinder and on the cylinder shifted sideways (its caps overlap: the other cap's star is listed by its box)
        [Theory]
        [InlineData("fan", 400)]
        [InlineData("sideways", 240)]
        public void TheIndex_IsTheRunWithoutIt_AndCountsTheSame(string shape, int n)
        {
            DMesh3[] m = shape == "fan" ? MeshRoundingRepairFanCylinderTests.FanCylZ(n) : MeshRoundingRepairPartnerListsTests.ShiftedCylinder(n);
            Run on = Union(m), off;
            MeshRoundingRepair.NoHubIndexOnThisThread = true;
            try { off = Union(m); } finally { MeshRoundingRepair.NoHubIndexOnThisThread = false; }
            Assert.Equal(0, off.IndexQueries);
            Assert.True(on.IndexQueries > (shape == "fan" ? 1000 : 50), $"{on.IndexQueries} answered, {on.IndexFallbacks} left to near [{string.Join(",", on.Reasons)}]");
            Assert.Equal(off.Hash, on.Hash);
            Assert.Equal(off.Tests, on.Tests);
            AssertNoMoreEffort(off, on);
            Assert.True(on.Enumerated < off.Enumerated);
        }

        // the queries left to near count the star triangles it lists and the filter takes, so the budget bounds their work: without
        // the index the stand-in stops at the budget, as before lever 2, and counts several times what the index counts
        [Fact]
        [Trait("Category", "Slow")] // two n = 2000 unions, one run to its budget stop: about 9 s, the stand-in size at which the index shows
        public void WithoutTheIndex_TheBudgetBoundsTheStarQueries()
        {
            DMesh3[] m = MeshRoundingRepairFanCylinderTests.FanCylZ(2000);
            Run on = Union(m, budget: 1000000, logs: false), off;
            MeshRoundingRepair.NoHubIndexOnThisThread = true;
            try { off = Union(m, budget: 1000000, logs: false); } finally { MeshRoundingRepair.NoHubIndexOnThisThread = false; }
            Assert.False(on.LimitReached);
            Assert.True(off.LimitReached);
            Assert.True(off.Enumerated > 20 * on.Enumerated, $"{off.Enumerated} neighbours counted without the index, {on.Enumerated} with it");
        }

        // inputs without hubs, whose evaluations reject edits by their intersections (the new side's early exit, in the order of
        // near): the same run as the reference, test for test (the structures of near rebuilt where the code before rebuilt them,
        // sync_near, so every query finds its neighbours in the same order). Without the blockers (#3384), which refuse most of these
        // edits before a query: the subject here is the order of the queries
        [Theory]
        [InlineData(Ops.Union)]
        [InlineData(Ops.Difference)]
        public void ABlobAndItsShift_TheReferencesRun_TestForTest(Ops operation)
        {
            DMesh3 a = MeshRoundingRepairPartnerListsTests.Blob(Vector3d.Zero, 12), b = MeshRoundingRepairPartnerListsTests.Shifted(a, 2);
            Run reference = Boolean(a, b, operation, legacy: true), run = Boolean(a, b, operation, legacy: false);
            Assert.True(reference.Tests.Count > 1000);
            Assert.Equal(reference.Hash, run.Hash);
            Assert.Equal(reference.Tests, run.Tests);
            AssertNoMoreEffort(reference, run);
            Assert.Equal(reference.DirtyTreeBuilds, run.DirtyTreeBuilds);
            Assert.Equal(reference.DirtyTrees, run.DirtyTrees);
        }

        static Run Boolean(DMesh3 a, DMesh3 b, Ops operation, bool legacy)
        {
            MeshRoundingRepair.LegacyEffortOnThisThread = legacy;
            MeshRoundingRepair.NoFarPairsOnThisThread = true; // (#2764: test for test as the reference, which has no such filter; MeshRoundingRepairFarPairsTests has the runs with it)
            MeshRoundingRepair.NoEarlyDoomedExitOnThisThread = true; // (#2500: the difference's doomed components would end the repair before its tests)
            MeshRoundingRepair.NoBlockersOnThisThread = true;
            var tests = new List<long>();
            var efforts = new List<long>();
            var dirtyTrees = new List<long>();
            MeshRoundingRepair.TestLogOnThisThread = tests;
            MeshRoundingRepair.EffortLogOnThisThread = efforts;
            MeshRoundingRepair.DirtyTreeLogOnThisThread = dirtyTrees;
            try {
                var op = new ExactMeshBoolean(new DMesh3(a), new DMesh3(b), operation);
                Assert.True(op.Compute(), op.Error);
                return new Run { Hash = MeshRoundingRepairPartnerListsTests.Hash(op.Result), Tests = tests, Efforts = efforts, Evaluations = op.Rounding.Evaluations,
                    DirtyTreeBuilds = op.Rounding.DirtyTreeBuilds, DirtyTrees = dirtyTrees };
            } finally {
                MeshRoundingRepair.NoBlockersOnThisThread = false;
                MeshRoundingRepair.NoEarlyDoomedExitOnThisThread = false;
                MeshRoundingRepair.LegacyEffortOnThisThread = false;
                MeshRoundingRepair.NoFarPairsOnThisThread = false;
                MeshRoundingRepair.TestLogOnThisThread = null;
                MeshRoundingRepair.EffortLogOnThisThread = null;
                MeshRoundingRepair.DirtyTreeLogOnThisThread = null;
            }
        }

        // ---- reuse, a stop and a restart, frames, threads ----

        // an instance used for two meshes gives what a fresh one gives for the second
        [Fact]
        public void AReusedInstance_IsAFreshOne()
        {
            DMesh3[] a = MeshRoundingRepairFanCylinderTests.FanCylZ(400), b = MeshRoundingRepairFanCylinderTests.FanCylZ(600);
            DMesh3 ua = Unrounded(a), ub = Unrounded(b), ub2 = new DMesh3(ub);
            var reused = new MeshRoundingRepair(ua);
            reused.Apply();
            Assert.True(reused.HubIndexQueries > 0);
            reused.Mesh = ub;
            reused.Apply();
            var fresh = new MeshRoundingRepair(ub2);
            fresh.Apply();
            Assert.Equal(MeshRoundingRepairPartnerListsTests.Hash(fresh.Mesh), MeshRoundingRepairPartnerListsTests.Hash(reused.Mesh));
            Assert.Equal(fresh.Evaluations, reused.Evaluations);
            Assert.Equal(fresh.PairTests, reused.PairTests);
            Assert.Equal(fresh.HubIndexQueries, reused.HubIndexQueries);
        }

        // the run stopped at a small budget in the middle (the indexes built and changed), then the same instance with a larger one:
        // what a fresh instance gives from the stopped mesh
        [Fact]
        public void AStopThenARestart_IsAFreshRunFromTheStoppedMesh()
        {
            DMesh3 u = Unrounded(MeshRoundingRepairFanCylinderTests.FanCylZ(800));
            var r = new MeshRoundingRepair(u) { MaxPairTests = 20000, PairTestsDefectScale = 0 };
            r.Apply();
            Assert.True(r.EvaluationLimitReached);
            Assert.True(r.HubIndexQueries > 100);
            DMesh3 stopped = new DMesh3(r.Mesh);
            r.MaxPairTests = 5000000;
            r.Apply();
            var fresh = new MeshRoundingRepair(stopped) { MaxPairTests = 5000000, PairTestsDefectScale = 0 };
            fresh.Apply();
            Assert.False(r.EvaluationLimitReached);
            Assert.Equal(MeshRoundingRepairPartnerListsTests.Hash(fresh.Mesh), MeshRoundingRepairPartnerListsTests.Hash(r.Mesh));
            Assert.Equal(fresh.Evaluations, r.Evaluations);
            Assert.Equal(fresh.PairTests, r.PairTests);
            Assert.Equal(0, r.RemainingDegenerate);
        }

        // the union before its rounding (the repair's input)
        static DMesh3 Unrounded(DMesh3[] m)
        {
            var op = new ExactMeshBoolean(m[0], m[1], Ops.Union) { SafeRounding = false };
            Assert.True(op.Compute(), op.Error);
            return op.Result;
        }

        // every frame of Similarity.All: the run is the reference's (where it finishes); the 2^k scales give the identity frame's
        // run bit for bit (scaled)
        [Fact]
        public void SimilarityAll_TheReferencesRun_AndThe2kScalesTheIdentitysBitForBit()
        {
            DMesh3[] m = MeshRoundingRepairFanCylinderTests.FanCylZ(200);
            Run identity = Union(m, logs: false);
            foreach (Similarity s in Similarity.All()) {
                DMesh3[] t = m.Select(x => Invariance.Transformed(x, s)).ToArray();
                Run run = Union(t, logs: false), reference = Union(t, legacy: true, logs: false);
                Assert.Equal(reference.Hash, run.Hash);
                Assert.Equal(reference.Evaluations, run.Evaluations);
                Assert.Equal(reference.ExactTests, run.ExactTests);
                if (s == Similarity.Pow2Small || s == Similarity.Pow2Large) {
                    Assert.Equal(identity.Hash, MeshRoundingRepairPartnerListsTests.Hash(Invariance.MappedBack(run.Result, s)));
                    Assert.Equal(identity.Evaluations, run.Evaluations);
                    Assert.Equal(identity.Effort, run.Effort);
                    Assert.Equal(identity.IndexQueries, run.IndexQueries);
                }
            }
        }

        // serial = parallel = the reverse serial order, and a repeated run
        [Fact]
        public void SerialIsParallel_AndARepeatedRunTheSame()
        {
            DMesh3[] m = MeshRoundingRepairFanCylinderTests.FanCylZ(400);
            Run par = Union(m), again = Union(m), ser, rev;
            gParallel.SerialOnThisThread = true;
            try { ser = Union(m); } finally { gParallel.SerialOnThisThread = false; }
            gParallel.SerialOnThisThread = true;
            gParallel.SerialOrderOnThisThread = -1;
            try { rev = Union(m); } finally { gParallel.SerialOrderOnThisThread = 0; gParallel.SerialOnThisThread = false; }
            foreach (Run x in new[] { again, ser, rev }) {
                Assert.Equal(par.Hash, x.Hash);
                Assert.Equal(par.Tests, x.Tests);
                Assert.Equal(par.Efforts, x.Efforts);
            }
        }
    }
}
