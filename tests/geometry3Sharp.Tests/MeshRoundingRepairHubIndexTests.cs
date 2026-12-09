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
            public long Evaluations, ExactTests, Effort, Enumerated, IndexQueries, IndexFallbacks;
            public bool LimitReached, Clean;
            public int Degenerate;
            public List<long> Tests, Efforts;
            public long[] Reasons;
            public DMesh3 Result;
        }

        static Run Union(DMesh3[] m, bool legacy = false, long budget = 5000000, bool check = false, bool logs = true)
        {
            MeshRoundingRepair.LegacyEffortOnThisThread = legacy;
            MeshRoundingRepair.CheckOnThisThread = check;
            var tests = logs ? new List<long>() : null;
            var efforts = logs ? new List<long>() : null;
            MeshRoundingRepair.TestLogOnThisThread = tests;
            MeshRoundingRepair.EffortLogOnThisThread = efforts;
            try {
                var op = new ExactMeshBoolean(new DMesh3(m[0]), new DMesh3(m[1]), Ops.Union) { RoundingMaxPairTests = budget };
                Assert.True(op.Compute(), op.Error);
                MeshRoundingRepair R = op.Rounding;
                var r = new Run {
                    Hash = MeshRoundingRepairPartnerListsTests.Hash(op.Result), Result = op.Result,
                    Evaluations = R.Evaluations, ExactTests = R.ExactPairTests, Effort = R.PairTests, Enumerated = R.EnumeratedNeighbours,
                    IndexQueries = R.HubIndexQueries, IndexFallbacks = R.HubIndexFallbacks, Reasons = (long[])R.HubIndexFallbackReasons.Clone(),
                    LimitReached = R.EvaluationLimitReached, Clean = op.RoundingClean, Degenerate = R.RemainingDegenerate,
                    Tests = tests, Efforts = efforts
                };
                if (r.LimitReached == false)
                    Assert.Equal("", MeshRobustRepair.NotCleanReason(op.Result));
                return r;
            } finally {
                MeshRoundingRepair.LegacyEffortOnThisThread = false;
                MeshRoundingRepair.CheckOnThisThread = false;
                MeshRoundingRepair.TestLogOnThisThread = null;
                MeshRoundingRepair.EffortLogOnThisThread = null;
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
            // (the window holds 8 median wedge widths beyond t: a dozen of the 96)
            Assert.True(list.Count <= 16, $"{list.Count} listed");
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

        [Fact]
        public void AnAddedTriangleOverAnotherHubsStar_IsLeftToNear()
        {
            var m = new DMesh3();
            int[] rim1, rim2;
            int h1 = Fan(m, 0, 0, 96, out rim1);
            Fan(m, 1.5, 0, 96, out rim2);
            MeshRoundingRepair r = Applied(m);
            // (a wedge of h1 towards the second fan: its box overlaps the box of that star)
            var t = new Index3i(h1, rim1[0], rim1[2]);
            Assert.Equal(MeshRoundingRepair.HubIndexReason.OtherStar, r.HubIndexQueryForTests(t, Tri(m, t), new List<int>()));
            // (one towards the other side: answered)
            var u = new Index3i(h1, rim1[48], rim1[50]);
            Assert.Equal(MeshRoundingRepair.HubIndexReason.Answered, r.HubIndexQueryForTests(u, Tri(m, u), new List<int>()));
        }

        [Fact]
        public void AMeshWithMoreHubsThanTheIndexHolds_IsLeftToNear()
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
            Assert.Equal(MeshRoundingRepair.HubIndexReason.TooManyHubs, r.HubIndexQueryForTests(t, Tri(m, t), new List<int>()));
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
            DMesh3[] m = MeshRoundingRepairFanCylinderTests.FanCylZ(300);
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
