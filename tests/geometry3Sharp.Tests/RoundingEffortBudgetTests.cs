using System;
using System.Collections.Generic;
using g3;
using gs;
using Xunit;
using Ops = g3.ExactMeshBoolean.Operations;

namespace geometry3Sharp.Tests
{
    // #2380 (b2), owner 2026-12-07: MeshRoundingRepair's effort budget counts the exact pair tests made plus the box neighbours
    // enumerated divided by 16 (it counted every box neighbour before). The #1630 union of two shifted cylinders (fan caps whose
    // hub contraction adds the hub's whole star) is the case: before, the 5M budget stopped it from n = 2400 slices on
    public class RoundingEffortBudgetTests
    {
        static ExactMeshBoolean Union(DMesh3[] m, long budget = 5000000)
        {
            var op = new ExactMeshBoolean(m[0], m[1], Ops.Union) { RoundingMaxPairTests = budget };
            Assert.True(op.Compute(), op.Error);
            return op;
        }

        static long Defects(MeshRoundingRepair r)
        {
            return r.RemainingIntersections + r.RemainingDegenerate + r.RemainingFalseContacts;
        }

        // the effort is what the evaluations did: the exact tests made (charged once each) plus a sixteenth of the neighbours and the scan units (#2478 lever B, MeshRoundingRepairBudgetLedgerTests)
        static void AssertTheLaw(MeshRoundingRepair r)
        {
            Assert.Equal(r.ExactPairTests + r.EnumeratedNeighbours / 16 + r.ScanUnits / MeshRoundingRepair.ScanWeight, r.PairTests);
            Assert.True(r.ExactPairTestsOld + r.ExactPairTestsAdded <= r.ExactPairTests);
            Assert.True(r.Evaluations == 0 || r.EnumeratedNeighbours > 0);
        }

        // the first size the old count stopped (#2380): clean at the default budget, with no stop (3840 and 7680 slices, 5 s and
        // more: BooleanComparison budget-stops)
        [Fact]
        public void ShiftedCylinderUnion_TheDefaultBudgetFinishesClean()
        {
            ExactMeshBoolean op = Union(MeshRoundingRepairPartnerListsTests.ShiftedCylinder(2400));
            MeshRoundingRepair r = op.Rounding;
            Assert.False(r.EvaluationLimitReached);
            Assert.True(op.RoundingClean);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(op.Result));
            AssertTheLaw(r);
            Assert.True(r.PairTests < r.PairBudget / 2, $"{r.PairTests} of {r.PairBudget}");
        }

        // a later stop is never less clean: the decisions read the count only at the two thresholds (the stop, the end of the
        // joint stage), so a larger budget gives the same edits up to the smaller budget's stop and then only edits that keep
        // or lower the defects (intersecting pairs, degenerate triangles, false contacts). Evaluations and defects in the order of
        // the budgets; a stop at the same evaluation is the same mesh; the largest budget is clean
        [Fact]
        public void ShiftedCylinderUnion_ALargerBudgetStopsNoEarlier_AndIsNoLessClean()
        {
            DMesh3[] m = MeshRoundingRepairPartnerListsTests.ShiftedCylinder(240);
            long[] budgets = { 7000, 14000, 21000, 5000000 };   // (#2478 lever 2: was 10000, 20000, 30000; the run counts about 28k now, 38k before)
            var runs = new List<ExactMeshBoolean>();
            foreach (long b in budgets)
                runs.Add(Union(m, b));
            for (int i = 0; i + 1 < runs.Count; ++i) {
                MeshRoundingRepair a = runs[i].Rounding, b = runs[i + 1].Rounding;
                Assert.True(a.EvaluationLimitReached && a.StoppedByPairTests, $"budget {budgets[i]} does not stop the repair");
                Assert.True(b.Evaluations >= a.Evaluations, $"{budgets[i + 1]}: {b.Evaluations} evaluations, {budgets[i]}: {a.Evaluations}");
                Assert.True(Defects(b) <= Defects(a), $"{budgets[i + 1]}: {Defects(b)} defects left, {budgets[i]}: {Defects(a)}");
                if (b.EvaluationLimitReached && b.Evaluations == a.Evaluations)
                    Assert.Equal(MeshRoundingRepairPartnerListsTests.Hash(runs[i].Result), MeshRoundingRepairPartnerListsTests.Hash(runs[i + 1].Result));
            }
            ExactMeshBoolean last = runs[runs.Count - 1];
            Assert.False(last.Rounding.EvaluationLimitReached);
            Assert.Equal(0, Defects(last.Rounding));
            Assert.Equal("", MeshRobustRepair.NotCleanReason(last.Result));
            // (the budgets do stop at different evaluations: the test sees more than one stop)
            Assert.True(runs[0].Rounding.Evaluations < runs[2].Rounding.Evaluations);
        }

        // a budget-reaching input in every frame: the effort follows the law (the far frames round coarser and may leave nothing
        // to repair); the 2^k frames stop at the same evaluation with the same effort and give the same bits after mapping back
        [Theory, MemberData(nameof(Similarity.Names), MemberType = typeof(Similarity))]
        public void ShiftedCylinderUnion_TheStop_IsInvariant(string frame)
        {
            Similarity s = Similarity.ByName(frame);
            DMesh3[] m = MeshRoundingRepairPartnerListsTests.ShiftedCylinder(240);
            ExactMeshBoolean op = Union(new[] { Invariance.Transformed(m[0], s), Invariance.Transformed(m[1], s) }, 21000);   // (#2478 lever 2: was 30000)
            AssertTheLaw(op.Rounding);
            if (s.IsExact) {
                ExactMeshBoolean op0 = Union(m, 21000);
                Assert.True(op0.Rounding.StoppedByPairTests);
                Assert.Equal(op0.Rounding.Evaluations, op.Rounding.Evaluations);
                Assert.Equal(op0.Rounding.PairTests, op.Rounding.PairTests);
                Assert.Equal(MeshRoundingRepairPartnerListsTests.Hash(op0.Result), MeshRoundingRepairPartnerListsTests.Hash(Invariance.MappedBack(op.Result, s)));
            }
        }

        // Compute twice on one instance, at a budget that stops it: the same result and the same effort (both counters reset)
        [Fact]
        public void ShiftedCylinderUnion_ComputeTwice_SameStop()
        {
            DMesh3[] m = MeshRoundingRepairPartnerListsTests.ShiftedCylinder(240);
            var op = new ExactMeshBoolean(m[0], m[1], Ops.Union) { RoundingMaxPairTests = 21000 };   // (#2478 lever 2: was 30000)
            Assert.True(op.Compute(), op.Error);
            string first = MeshRoundingRepairPartnerListsTests.Hash(op.Result);
            long tests = op.Rounding.PairTests, made = op.Rounding.ExactPairTests, enumerated = op.Rounding.EnumeratedNeighbours;
            Assert.True(op.Rounding.StoppedByPairTests);
            Assert.True(op.Compute(), op.Error);
            Assert.Equal(first, MeshRoundingRepairPartnerListsTests.Hash(op.Result));
            Assert.Equal(tests, op.Rounding.PairTests);
            Assert.Equal(made, op.Rounding.ExactPairTests);
            Assert.Equal(enumerated, op.Rounding.EnumeratedNeighbours);
        }

        // the cross-check of CheckOnThisThread charges nothing: the same effort and the same result as without it
        [Fact]
        public void TheCrossCheck_ChargesNothing()
        {
            DMesh3[] m = MeshRoundingRepairPartnerListsTests.ShiftedCylinder(130);
            ExactMeshBoolean plain = Union(m, 20000);
            ExactMeshBoolean checkedRun;
            MeshRoundingRepair.CheckOnThisThread = true;
            try {
                checkedRun = Union(m, 20000);
            } finally {
                MeshRoundingRepair.CheckOnThisThread = false;
            }
            Assert.Equal(plain.Rounding.PairTests, checkedRun.Rounding.PairTests);
            Assert.Equal(plain.Rounding.ExactPairTests, checkedRun.Rounding.ExactPairTests);
            Assert.Equal(plain.Rounding.Evaluations, checkedRun.Rounding.Evaluations);
            Assert.Equal(MeshRoundingRepairPartnerListsTests.Hash(plain.Result), MeshRoundingRepairPartnerListsTests.Hash(checkedRun.Result));
        }
    }
}
