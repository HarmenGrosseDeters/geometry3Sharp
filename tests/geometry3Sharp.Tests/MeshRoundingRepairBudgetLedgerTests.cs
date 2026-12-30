using System;
using g3;
using gs;
using Xunit;
using Ops = g3.ExactMeshBoolean.Operations;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// #2478 lever B: the budget ledger of MeshRoundingRepair. The effort that the pair-test budget limits is the exact pair tests
    /// made, plus 1/16 of the box neighbours the loop keeps, plus 1/ScanWeight of the scan units: the vertex-star size of the hub of
    /// each added triangle that the hub index or the batch answers (a quantity of the mesh, not of the structure that lists the
    /// star). These tests pin the ledger on fixed inputs (class 16 of docs/internal/REVIEW_CHECKLIST.md: the charge does not depend on the
    /// implementation; the total is pinned; an exhausted budget is reported).
    /// </summary>
    public class MeshRoundingRepairBudgetLedgerTests
    {
        sealed class Ledger
        {
            public long Evaluations, Exact, Neighbours, ScanUnits, Effort, Budget, BatchQueries, IndexQueries;
            public bool LimitReached, StoppedByPairTests, Clean;
            public string Hash;
        }

        // weight: ScanWeightOnThisThread (0: the default weight)
        static Ledger Union(DMesh3[] m, long budget = 5000000, long weight = 0, bool noBatch = false, bool check = false, ExactMeshBoolean reuse = null, bool legacy = false)
        {
            MeshRoundingRepair.ScanWeightOnThisThread = weight;
            MeshRoundingRepair.NoHubBatchOnThisThread = noBatch;
            MeshRoundingRepair.CheckOnThisThread = check;
            MeshRoundingRepair.LegacyEffortOnThisThread = legacy;
            try {
                ExactMeshBoolean op = reuse ?? new ExactMeshBoolean(new DMesh3(m[0]), new DMesh3(m[1]), Ops.Union) { RoundingMaxPairTests = budget, RoundingLeftoverCure = false };
                Assert.True(op.Compute(), op.Error);
                MeshRoundingRepair r = op.Rounding;
                return new Ledger {
                    Evaluations = r.Evaluations, Exact = r.ExactPairTests, Neighbours = r.EnumeratedNeighbours, ScanUnits = r.ScanUnits,
                    Effort = r.PairTests, Budget = r.PairBudget, BatchQueries = r.HubBatchQueries, IndexQueries = r.HubIndexQueries,
                    LimitReached = r.EvaluationLimitReached, StoppedByPairTests = r.StoppedByPairTests, Clean = op.RoundingClean,
                    Hash = MeshRoundingRepairPartnerListsTests.Hash(op.Result)
                };
            } finally {
                MeshRoundingRepair.ScanWeightOnThisThread = 0;
                MeshRoundingRepair.NoHubBatchOnThisThread = false;
                MeshRoundingRepair.CheckOnThisThread = false;
                MeshRoundingRepair.LegacyEffortOnThisThread = false;
            }
        }

        static void AssertTheLaw(Ledger l, long weight = MeshRoundingRepair.ScanWeight)
        {
            Assert.Equal(l.Exact + l.Neighbours / MeshRoundingRepair.NeighbourWeight + l.ScanUnits / weight, l.Effort);
        }

        // the ledger of a fixed input, pinned: a regression of any term (a charge dropped, doubled, moved to another quantity) moves one
        // of these numbers. FanCylZ is built with PortableMath, so the numbers hold on every platform. The scan units are structural: a
        // rim collapse adds two triangles at each of the two hubs (4n queries over the n evaluations' two hubs), each charged the hub's
        // n edges
        [Fact]
        public void TheLedger_OfAFixedUnion_IsPinned()
        {
            Ledger l = Union(MeshRoundingRepairFanCylinderTests.FanCylZ(240));
            Assert.False(l.LimitReached);
            Assert.True(l.Clean);
            Assert.Equal(480, l.Evaluations);
            Assert.Equal(10176, l.Exact);     // (11528 with the pairs proven apart, #2764: they are neighbours only)
            Assert.Equal(10539, l.Neighbours);
            Assert.Equal(4L * 240 * 240, l.ScanUnits);
            Assert.Equal(11059, l.Effort);
            AssertTheLaw(l);
        }

        [Theory]
        [InlineData(240)]
        [InlineData(500)]
        public void TheScanUnits_AreTheHubsStarSize_OncePerAnsweredQuery(int n)
        {
            Ledger l = Union(MeshRoundingRepairFanCylinderTests.FanCylZ(n));
            Assert.Equal(4L * n, l.IndexQueries);
            Assert.Equal(4L * n * n, l.ScanUnits);
            AssertTheLaw(l);
        }

        // the charge is of the mesh: the weight scales the scan term only, the units and the run are the same
        [Fact]
        public void TheWeight_ScalesTheScanTerm_AndNothingElse()
        {
            DMesh3[] m = MeshRoundingRepairFanCylinderTests.FanCylZ(240);
            Ledger none = Union(m, weight: long.MaxValue), def = Union(m), heavy = Union(m, weight: 64);
            Assert.Equal(none.ScanUnits, def.ScanUnits);
            Assert.Equal(none.ScanUnits, heavy.ScanUnits);
            Assert.Equal(none.Exact, heavy.Exact);
            Assert.Equal(none.Neighbours, heavy.Neighbours);
            Assert.Equal(none.Hash, heavy.Hash);
            Assert.Equal(none.Exact + none.Neighbours / 16, none.Effort);
            AssertTheLaw(heavy, 64);
            Assert.True(none.Effort < def.Effort && def.Effort < heavy.Effort);
        }

        // the same units whatever lists the star: the batch (an edit with many added triangles at a hub) or the index, and with the
        // cross-check on (which charges nothing)
        [Fact]
        public void TheScanUnits_DoNotDependOnTheListing()
        {
            DMesh3[] m = MeshRoundingRepairPartnerListsTests.ShiftedCylinder(240);
            Ledger batch = Union(m), noBatch = Union(m, noBatch: true), check = Union(m, check: true);
            Assert.True(batch.BatchQueries > 0, "the batch answered no query");
            Assert.Equal(0, noBatch.BatchQueries);
            Assert.True(noBatch.IndexQueries > batch.IndexQueries);
            Assert.True(batch.ScanUnits > 0);
            Assert.Equal(batch.ScanUnits, noBatch.ScanUnits);
            Assert.Equal(batch.ScanUnits, check.ScanUnits);
            Assert.Equal(batch.Effort, noBatch.Effort);
            Assert.Equal(batch.Effort, check.Effort);
            Assert.Equal(batch.Hash, noBatch.Hash);
            AssertTheLaw(batch);
        }

        // a budget that the scan charge alone exhausts stops the repair, and the stop is reported (EvaluationLimitReached,
        // StoppedByPairTests); the same budget without the scan charge finishes clean
        [Fact]
        public void TheScanCharge_CanExhaustTheBudget_AndIsReported()
        {
            DMesh3[] m = MeshRoundingRepairFanCylinderTests.FanCylZ(240);
            Ledger free = Union(m, weight: long.MaxValue);
            Assert.False(free.LimitReached);
            long scan = 64;
            long budget = free.Effort + (4L * 240 * 240 / scan) / 2;
            Ledger without = Union(m, budget, weight: long.MaxValue);
            Assert.False(without.LimitReached);
            Assert.True(without.Clean);
            Ledger with = Union(m, budget, weight: scan);
            Assert.True(with.LimitReached && with.StoppedByPairTests);
            Assert.False(with.Clean);
            Assert.True(with.Evaluations < without.Evaluations);
        }

        // the ledger in the frames of Similarity: the 2^k frames count the same (every term is a count of the mesh); the others obey
        // the law
        [Theory, MemberData(nameof(Similarity.Names), MemberType = typeof(Similarity))]
        public void TheLedger_IsInvariant(string frame)
        {
            Similarity s = Similarity.ByName(frame);
            // (the other frames only obey the law: a smaller input keeps the test under 5 s)
            DMesh3[] m = MeshRoundingRepairPartnerListsTests.ShiftedCylinder(s.IsExact ? 240 : 100);
            Ledger l = Union(new[] { Invariance.Transformed(m[0], s), Invariance.Transformed(m[1], s) });
            AssertTheLaw(l);
            if (s.IsExact) {
                Ledger l0 = Union(m);
                Assert.Equal(l0.Exact, l.Exact);
                Assert.Equal(l0.Neighbours, l.Neighbours);
                Assert.Equal(l0.ScanUnits, l.ScanUnits);
                Assert.Equal(l0.Effort, l.Effort);
            }
        }

        // Compute twice on one instance: the counters are reset, the ledger is the same
        [Fact]
        public void TheLedger_OfASecondCompute_IsTheFirst()
        {
            DMesh3[] m = MeshRoundingRepairFanCylinderTests.FanCylZ(240);
            var op = new ExactMeshBoolean(new DMesh3(m[0]), new DMesh3(m[1]), Ops.Union);
            Ledger a = Union(m, reuse: op), b = Union(m, reuse: op);
            Assert.True(a.ScanUnits > 0);
            Assert.Equal(a.Exact, b.Exact);
            Assert.Equal(a.Neighbours, b.Neighbours);
            Assert.Equal(a.ScanUnits, b.ScanUnits);
            Assert.Equal(a.Effort, b.Effort);
            Assert.Equal(a.Hash, b.Hash);
        }

        // a second Apply on one MeshRoundingRepair resets the counters: its ledger is the fresh instance's on the same mesh
        [Fact]
        public void TheLedger_OfASecondApply_IsAFreshInstances()
        {
            var op = new ExactMeshBoolean(MeshRoundingRepairFanCylinderTests.FanCylZ(240)[0], MeshRoundingRepairFanCylinderTests.FanCylZ(240)[1], Ops.Union) { SafeRounding = false };
            Assert.True(op.Compute(), op.Error);
            var r = new MeshRoundingRepair(new DMesh3(op.Result)) { MaxPairTests = 20000, PairTestsDefectScale = 0 };
            r.Apply();
            Assert.True(r.ScanUnits > 0);
            r.MaxPairTests = 5000000;
            DMesh3 mid = new DMesh3(r.Mesh);
            r.Apply();
            var fresh = new MeshRoundingRepair(mid) { MaxPairTests = 5000000, PairTestsDefectScale = 0 };
            fresh.Apply();
            Assert.Equal(fresh.ScanUnits, r.ScanUnits);
            Assert.Equal(fresh.PairTests, r.PairTests);
        }

        // the ledger with batch queries (240), index queries and two-hub fallbacks to the box tree: the fallback charges no scan units
        // a capped cylinder (radius 0.5, height 1, fan caps) and its copy shifted along x by two ulps of its largest |x|, built with
        // PortableMath (the generator of ShiftedCylinder uses Math.Cos, so its counts differ between platforms)
        static DMesh3[] PortableShiftedCylinder(int n)
        {
            var a = new DMesh3();
            int bc = a.AppendVertex(new Vector3d(0, 0, 0)), tc = a.AppendVertex(new Vector3d(0, 0, 1));
            var lo = new int[n];
            var hi = new int[n];
            double maxAbs = 0;
            for (int i = 0; i < n; ++i) {
                double ang = 2 * Math.PI * i / n;
                double x = (float)(0.5 * PortableMath.Cos(ang)), y = (float)(0.5 * PortableMath.Sin(ang));
                maxAbs = Math.Max(maxAbs, Math.Abs(x));
                lo[i] = a.AppendVertex(new Vector3d(x, y, 0));
                hi[i] = a.AppendVertex(new Vector3d(x, y, 1));
            }
            for (int i = 0; i < n; ++i) {
                int j = (i + 1) % n;
                a.AppendTriangle(bc, lo[j], lo[i]);
                a.AppendTriangle(tc, hi[i], hi[j]);
                a.AppendTriangle(lo[i], lo[j], hi[j]);
                a.AppendTriangle(lo[i], hi[j], hi[i]);
            }
            double up = BitConverter.Int64BitsToDouble(BitConverter.DoubleToInt64Bits(maxAbs) + 1);
            double step = 2 * (up - maxAbs);
            var b = new DMesh3(a);
            foreach (int v in b.VertexIndices()) {
                Vector3d p = b.GetVertex(v);
                p.x += step;
                b.SetVertex(v, p);
            }
            return new[] { a, b };
        }

        // the ledger with batch queries, index queries and fallbacks to the box tree, pinned on a platform-independent input
        [Fact]
        public void TheLedger_OfAShiftedCylinder_WithBatchIndexAndFallbacks_IsPinned()
        {
            Ledger l = Union(PortableShiftedCylinder(240));
            Assert.Equal(20394, l.Exact);     // (24678 with the pairs proven apart, #2764)
            Assert.Equal(23298, l.Neighbours);
            Assert.Equal(45392, l.ScanUnits);
            Assert.Equal(21894, l.Effort);
            Assert.True(l.BatchQueries > 0 && l.IndexQueries > 0);
            AssertTheLaw(l);
        }

        // the old effort path (the reference of the identity) charges no scan units
        [Fact]
        public void TheLegacyEffort_ChargesNoScanUnits()
        {
            Ledger l = Union(MeshRoundingRepairPartnerListsTests.ShiftedCylinder(240), legacy: true);
            Assert.Equal(0, l.ScanUnits);
            Assert.Equal(l.Exact + l.Neighbours / 16, l.Effort);
        }

        // class 16: the ledger does not depend on the numbering of the input's vertices and triangles
        [Theory]
        [InlineData(1)]
        [InlineData(2)]
        [InlineData(3)]
        public void TheLedger_IsTheSameForARenumberedInput(int seed)
        {
            foreach (DMesh3[] m in new[] { MeshRoundingRepairFanCylinderTests.FanCylZ(240), MeshRoundingRepairPartnerListsTests.ShiftedCylinder(240) }) {
                Ledger a = Union(m), b = Union(new[] { Invariance.Permuted(m[0], seed), Invariance.Permuted(m[1], seed) });
                Assert.Equal(a.Exact, b.Exact);
                Assert.Equal(a.Neighbours, b.Neighbours);
                Assert.Equal(a.ScanUnits, b.ScanUnits);
                Assert.Equal(a.Effort, b.Effort);
                Assert.Equal(a.Hash, b.Hash);
            }
        }
    }
}
