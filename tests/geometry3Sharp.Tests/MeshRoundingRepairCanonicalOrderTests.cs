using System;
using System.Collections.Generic;
using g3;
using gs;
using Xunit;
using Ops = g3.ExactMeshBoolean.Operations;

namespace geometry3Sharp.Tests
{
    // The order of the new side's tests (#1630, owner 2026-12-08, option (A)): an added triangle with a corner at a hub of the
    // Apply tests its box neighbours in ascending triangle id. The effort (exact tests made, #2380 (b2)) then no longer depends
    // on the order the search returns them in: a reversed order gives the same counts, the same stop and the same mesh
    public class MeshRoundingRepairCanonicalOrderTests
    {
        struct Run
        {
            public string Hash;
            public long Evaluations, PairTests, Made, Enumerated, Ordered;
            public bool LimitReached, Clean;
        }

        static Run Union(DMesh3 a, DMesh3 b, bool reverse = false, bool canonical = true, long budget = 5000000, bool batch = true)
        {
            MeshRoundingRepair.NoHubBatchOnThisThread = batch == false;
            MeshRoundingRepair.ReverseHubQueriesOnThisThread = reverse;
            MeshRoundingRepair.NoCanonicalOrderOnThisThread = canonical == false;
            // (the order alone: the hub index of #2478 lever 2 answers only ordered queries, and lists fewer neighbours to reverse;
            // MeshRoundingRepairHubIndexTests show it gives the same run)
            MeshRoundingRepair.NoHubIndexOnThisThread = true;
            try {
                var op = new ExactMeshBoolean(a, b, Ops.Union) { RoundingMaxPairTests = budget };
                Assert.True(op.Compute(), op.Error);
                MeshRoundingRepair r = op.Rounding;
                var run = new Run {
                    Hash = MeshRoundingRepairPartnerListsTests.Hash(op.Result), Evaluations = r.Evaluations, PairTests = r.PairTests,
                    Made = r.ExactPairTests, Enumerated = r.EnumeratedNeighbours, Ordered = r.CanonicalOrderQueries,
                    LimitReached = r.EvaluationLimitReached, Clean = op.RoundingClean
                };
                if (run.LimitReached == false && op.Result.TriangleCount > 0)
                    Assert.Equal("", MeshRobustRepair.NotCleanReason(op.Result));
                return run;
            } finally {
                MeshRoundingRepair.ReverseHubQueriesOnThisThread = false;
                MeshRoundingRepair.NoCanonicalOrderOnThisThread = false;
                MeshRoundingRepair.NoHubIndexOnThisThread = false;
                MeshRoundingRepair.NoHubBatchOnThisThread = false;
            }
        }

        static void AssertIdentical(Run a, Run b)
        {
            Assert.Equal(a.Hash, b.Hash);
            Assert.Equal(a.Evaluations, b.Evaluations);
            Assert.Equal(a.Made, b.Made);
            Assert.Equal(a.Enumerated, b.Enumerated);
            Assert.Equal(a.PairTests, b.PairTests);
            Assert.Equal(a.LimitReached, b.LimitReached);
            Assert.Equal(a.Clean, b.Clean);
        }

        // the #1630 union (hubs at the caps' centres): the neighbours of a hub query reversed before they are ordered give the
        // same exact tests, effort, evaluations and mesh, also where the budget stops the repair
        // (on these inputs no rejected evaluation exits inside a hub query, so this alone does not show the order; the order
        // itself is pinned by ShiftedCylinderUnion_HubQueriesTestInAscendingId; review of #2407, O2)
        [Theory]
        [InlineData(240, 5000000)]
        [InlineData(480, 5000000)]
        [InlineData(240, 24000)]   // (#2478 lever 2: was 30000; the run counts about 28k now, 38k before)
        [InlineData(240, 20000)]
        public void ShiftedCylinderUnion_AReversedSearchOrder_GivesTheSameEffortAndMesh(int n, long budget)
        {
            DMesh3[] m = MeshRoundingRepairPartnerListsTests.ShiftedCylinder(n);
            Run plain = Union(m[0], m[1], budget: budget);
            Run reversed = Union(m[0], m[1], reverse: true, budget: budget);
            Assert.True(plain.Ordered > 0);
            AssertIdentical(plain, reversed);
            if (budget < 1000000)
                Assert.True(plain.LimitReached);
        }

        // where the budget is not reached the order changes no decision: the same mesh, evaluations and neighbours as in the
        // order of the box tree; only the exact tests made before an early exit may differ
        [Theory]
        [InlineData(240)]
        [InlineData(480)]
        public void ShiftedCylinderUnion_TheOrderChangesNoDecision(int n)
        {
            DMesh3[] m = MeshRoundingRepairPartnerListsTests.ShiftedCylinder(n);
            // (#2478 lever 2: both by near, without the hub batch, which needs the order: the batch counts only the neighbours the
            // new side keeps, near also those the star filter takes, as it lists them all)
            Run ordered = Union(m[0], m[1], batch: false);
            Run tree = Union(m[0], m[1], canonical: false, batch: false);
            Assert.Equal(0, tree.Ordered);
            Assert.Equal(ordered.Hash, tree.Hash);
            Assert.Equal(ordered.Evaluations, tree.Evaluations);
            Assert.Equal(ordered.Enumerated, tree.Enumerated);
            Assert.Equal(ordered.Clean, tree.Clean);
            Assert.False(ordered.LimitReached);
        }

        // an input without a hub (the bumpy blob and its 2-ulp shift): no query is ordered, and the run is the one without the
        // canonical order, counts included
        [Fact]
        public void WithoutAHub_NothingIsOrdered()
        {
            DMesh3 a = MeshRoundingRepairPartnerListsTests.Blob(Vector3d.Zero, 12);
            DMesh3 b = MeshRoundingRepairPartnerListsTests.Shifted(a, 2);
            Run ordered = Union(a, b);
            Assert.True(ordered.Evaluations > 0);
            Assert.Equal(0, ordered.Ordered);
            AssertIdentical(ordered, Union(a, b, canonical: false));
            AssertIdentical(ordered, Union(a, b, reverse: true));
        }

        // every frame of Similarity.All: a reversed order gives the same run; the 2^k frames give the same bits after mapping
        // back and order the same queries
        [Theory, MemberData(nameof(Similarity.Names), MemberType = typeof(Similarity))]
        public void ShiftedCylinderUnion_EveryFrame_AReversedOrderGivesTheSameRun(string frame)
        {
            Similarity s = Similarity.ByName(frame);
            DMesh3[] m = MeshRoundingRepairPartnerListsTests.ShiftedCylinder(130);
            DMesh3 a = Invariance.Transformed(m[0], s), b = Invariance.Transformed(m[1], s);
            Run plain = Union(a, b, budget: 15000);
            AssertIdentical(plain, Union(a, b, reverse: true, budget: 15000));
            if (s.IsExact) {
                Run identity = Union(m[0], m[1], budget: 15000);
                Assert.Equal(identity.Ordered, plain.Ordered);
                Assert.Equal(identity.Made, plain.Made);
                var op = new ExactMeshBoolean(a, b, Ops.Union) { RoundingMaxPairTests = 15000 };
                Assert.True(op.Compute(), op.Error);
                Assert.Equal(identity.Hash, MeshRoundingRepairPartnerListsTests.Hash(Invariance.MappedBack(op.Result, s)));
            }
        }

        // Compute twice on one instance: the same result and counts
        [Fact]
        public void ShiftedCylinderUnion_ComputeTwice_SameRun()
        {
            DMesh3[] m = MeshRoundingRepairPartnerListsTests.ShiftedCylinder(130);
            var op = new ExactMeshBoolean(m[0], m[1], Ops.Union) { RoundingMaxPairTests = 15000 };
            Assert.True(op.Compute(), op.Error);
            string first = MeshRoundingRepairPartnerListsTests.Hash(op.Result);
            long made = op.Rounding.ExactPairTests, ordered = op.Rounding.CanonicalOrderQueries;
            Assert.True(op.Compute(), op.Error);
            Assert.Equal(first, MeshRoundingRepairPartnerListsTests.Hash(op.Result));
            Assert.Equal(made, op.Rounding.ExactPairTests);
            Assert.Equal(ordered, op.Rounding.CanonicalOrderQueries);
        }

        // one instance, Apply again on another mesh: the hubs are those of the new mesh (a fan with a hub at vertex 0, then two
        // nearly coincident spheres, whose vertex 0 has 4 to 6 edges), and the count of ordered queries starts at 0
        [Fact]
        public void ApplyAgain_TakesTheHubsOfTheNewMesh()
        {
            var fan = new DMesh3();
            int hub = fan.AppendVertex(Vector3d.Zero);
            var rim = new int[71];
            for (int k = 0; k <= 70; ++k)
                rim[k] = fan.AppendVertex(new Vector3d(Math.Cos(k * 0.08), Math.Sin(k * 0.08), 0));
            for (int k = 0; k < 70; ++k)
                fan.AppendTriangle(hub, rim[k], rim[k + 1]);
            var r = new MeshRoundingRepair(fan);
            r.Apply();
            Assert.True(r.IsHubOfThisApplyForTests(hub));
            Assert.False(r.IsHubOfThisApplyForTests(rim[3]));
            r.CanonicalOrderQueries = 5;
            DMesh3 sa = new Sphere3Generator_NormalizedCube { Radius = 1, EdgeVertices = 6 }.Generate().MakeDMesh(), sb = new DMesh3(sa);
            MeshTransforms.Rotate(sb, Vector3d.Zero, new Quaterniond(new Vector3d(0.6, 0.3, 0.1).Normalized, 1e-10 * MathUtil.Rad2Deg));
            MeshTransforms.Translate(sb, 1e-10 * new Vector3d(0.2, 0.9, 0.5));
            DMesh3 both = new DMesh3(sa);
            new MeshEditor(both).AppendMesh(sb);
            r.Mesh = both;
            r.Apply();
            Assert.True(r.Evaluations > 0);
            Assert.Equal(0, r.CanonicalOrderQueries);
            Assert.False(r.IsHubOfThisApplyForTests(hub));
        }

        static List<Index2i> HubTests(DMesh3[] m, bool reverse, long budget)
        {
            var log = new List<Index2i>();
            MeshRoundingRepair.HubQueryTestsOnThisThread = log;
            MeshRoundingRepair.ReverseHubQueriesOnThisThread = reverse;
            try {
                var op = new ExactMeshBoolean(m[0], m[1], Ops.Union) { RoundingMaxPairTests = budget };
                Assert.True(op.Compute(), op.Error);
            } finally {
                MeshRoundingRepair.HubQueryTestsOnThisThread = null;
                MeshRoundingRepair.ReverseHubQueriesOnThisThread = false;
            }
            return log;
        }

        // the contract itself: within a query with a hub corner the exact tests are made in ascending neighbour id, and a reversed
        // search order makes the same tests in the same order (at the default budget and at one that stops the repair)
        [Theory]
        [InlineData(240, 5000000)]
        [InlineData(240, 20000)]
        public void ShiftedCylinderUnion_HubQueriesTestInAscendingId(int n, long budget)
        {
            DMesh3[] m = MeshRoundingRepairPartnerListsTests.ShiftedCylinder(n);
            List<Index2i> plain = HubTests(m, false, budget), reversed = HubTests(m, true, budget);
            Assert.True(plain.Count > 1000, $"{plain.Count} tests in hub queries");
            for (int k = 1; k < plain.Count; ++k)
                if (plain[k].a == plain[k - 1].a)
                    Assert.True(plain[k].b > plain[k - 1].b, $"query {plain[k].a}: {plain[k - 1].b} before {plain[k].b}");
            Assert.Equal(plain, reversed);
        }

        // a closed fan of k wedges: its centre has k edges
        static DMesh3 ClosedFan(int k, out int hub)
        {
            var m = new DMesh3();
            hub = m.AppendVertex(Vector3d.Zero);
            var rim = new int[k];
            for (int i = 0; i < k; ++i)
                rim[i] = m.AppendVertex(new Vector3d(Math.Cos(2 * Math.PI * i / k), Math.Sin(2 * Math.PI * i / k), 0));
            for (int i = 0; i < k; ++i)
                m.AppendTriangle(hub, rim[i], rim[(i + 1) % k]);
            return m;
        }

        // the hub threshold is inclusive: a vertex with exactly HubDegree edges is a hub, one with HubDegree - 1 is not (review of
        // #2407, N1)
        [Fact]
        public void AVertexWithExactlyHubDegreeEdges_IsAHub()
        {
            int hub;
            DMesh3 m = ClosedFan(MeshRepairMetrics.HubDegree, out hub);
            Assert.Equal(MeshRepairMetrics.HubDegree, m.GetVtxEdgeCount(hub));
            var r = new MeshRoundingRepair(m);
            r.Apply();
            Assert.True(r.IsHubOfThisApplyForTests(hub));
            m = ClosedFan(MeshRepairMetrics.HubDegree - 1, out hub);
            r = new MeshRoundingRepair(m);
            r.Apply();
            Assert.False(r.IsHubOfThisApplyForTests(hub));
        }

        // every vertex a hub of the order (OrderHubDegreeOnThisThread = 2): every query takes the ordered path, and with
        // CheckOnThisThread every evaluation's old side from the partner lists is compared with the old loop. The ordered path must
        // record the intersecting pairs of an accepted edit, or the lists go stale (review of #2407, N2). The result is the one of
        // the box-tree order
        [Theory]
        [InlineData("cylinder 30")]
        [InlineData("blob difference")]
        [InlineData("cluster 12")]
        public void EveryVertexAHub_ThePartnerListsAgreeWithTheOldLoop(string shape)
        {
            DMesh3 a, b;
            Ops op = Ops.Union;
            if (shape == "cylinder 30") {
                DMesh3[] m = MeshRoundingRepairPartnerListsTests.ShiftedCylinder(30);
                a = m[0]; b = m[1];
            } else if (shape == "blob difference") {
                a = MeshRoundingRepairPartnerListsTests.Blob(Vector3d.Zero, 8);
                b = MeshRoundingRepairPartnerListsTests.Shifted(a, 2);
                op = Ops.Difference;
            } else {
                a = DegenerateFamilies.Make(DegenerateFamilies.Family.Cluster, 12, 1, 8);
                b = new DMesh3();
            }
            // (disable #2478 early doomed-component exit so "blob difference" exercises repair_passes and canonical hub order)
            bool prevNoEarly = MeshRoundingRepair.NoEarlyDoomedExitOnThisThread;
            MeshRoundingRepair.NoEarlyDoomedExitOnThisThread = true;
            ExactMeshBoolean plain, ordered;
            try {
                plain = new ExactMeshBoolean(a, b, op);
                Assert.True(plain.Compute(), plain.Error);
                MeshRoundingRepair.OrderHubDegreeOnThisThread = 2;
                MeshRoundingRepair.CheckOnThisThread = true;
                try {
                    ordered = new ExactMeshBoolean(a, b, op);
                    Assert.True(ordered.Compute(), ordered.Error);
                } finally {
                    MeshRoundingRepair.OrderHubDegreeOnThisThread = 0;
                    MeshRoundingRepair.CheckOnThisThread = false;
                }
            } finally {
                MeshRoundingRepair.NoEarlyDoomedExitOnThisThread = prevNoEarly;
            }
            Assert.True(ordered.Rounding.CanonicalOrderQueries > 0);
            Assert.True(ordered.Rounding.PartnerOldSides > 0);
            Assert.False(plain.Rounding.EvaluationLimitReached);
            Assert.Equal(MeshRoundingRepairPartnerListsTests.Hash(plain.Result), MeshRoundingRepairPartnerListsTests.Hash(ordered.Result));
            Assert.Equal(plain.Rounding.Evaluations, ordered.Rounding.Evaluations);
        }

        // the same rule where degrees grow: the difference of a bumpy blob and its 2-ulp shift with the order's threshold at 7 edges.
        // Its contractions raise vertices from 6 to 7 and more during the Apply; every ordered query has a corner that had 7 edges
        // when Apply started, and there are queries at vertices that reached 7 later (review of #2407, N3)
        [Fact]
        public void TheOrderedQueries_AreThoseAtTheHubsOfTheStart()
        {
            DMesh3 a = MeshRoundingRepairPartnerListsTests.Blob(Vector3d.Zero, 8);
            DMesh3 b = MeshRoundingRepairPartnerListsTests.Shifted(a, 2);
            var ordered = new List<Index3i>();
            var all = new List<Index3i>();
            ExactMeshBoolean op;
            // (disable #2478 early doomed-component exit so the 2-ulp blob difference exercises repair_passes and hub degree growth)
            bool prevNoEarly = MeshRoundingRepair.NoEarlyDoomedExitOnThisThread;
            MeshRoundingRepair.NoEarlyDoomedExitOnThisThread = true;
            MeshRoundingRepair.OrderHubDegreeOnThisThread = 7;
            MeshRoundingRepair.OrderedQueriesOnThisThread = ordered;
            try {
                op = new ExactMeshBoolean(a, b, Ops.Difference);
                Assert.True(op.Compute(), op.Error);
            } finally {
                MeshRoundingRepair.OrderHubDegreeOnThisThread = 0;
                MeshRoundingRepair.OrderedQueriesOnThisThread = null;
                MeshRoundingRepair.NoEarlyDoomedExitOnThisThread = prevNoEarly;
            }
            MeshRoundingRepair r = op.Rounding;
            Assert.True(ordered.Count > 0);
            foreach (Index3i t in ordered)
                Assert.True(r.IsHubOfThisApplyForTests(t.a) || r.IsHubOfThisApplyForTests(t.b) || r.IsHubOfThisApplyForTests(t.c), $"ordered query {t} has no hub of the start");
        }
    }
}
