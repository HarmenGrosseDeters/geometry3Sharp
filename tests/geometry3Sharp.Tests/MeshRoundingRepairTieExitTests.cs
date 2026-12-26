using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;
using Ops = g3.ExactMeshBoolean.Operations;

namespace geometry3Sharp.Tests
{
    // The tie exit with the old partners first (MeshRoundingRepair.improves; H1 + 4a of docs/research/ROUNDING_BUDGET_LEVERS_2026-12.md,
    // owner 2026-12-08). Where a tie cannot be accepted, the new side's count stops at oldI - 1; before the box neighbours, the added
    // triangles are tested against the removed triangles' old partners. Every decision is the same: without a stop the result and the
    // evaluations are those without the lever, bit for bit, and only the exact tests drop. With a stop on the pair-test budget the run
    // makes more evaluations and stops later; that it leaves no more defects is measured here, not proved
    public class MeshRoundingRepairTieExitTests : IDisposable
    {
        struct Run
        {
            public string Hash;
            public long Evaluations, Made, TieExits, WitnessTests, WitnessExits, Remaining;
            public bool Stopped, Clean;
        }

        static void Set(bool tieExit, bool oldPartnersFirst, bool check = false)
        {
            MeshRoundingRepair.NoTieExitOnThisThread = tieExit == false;
            MeshRoundingRepair.NoOldPartnersFirstOnThisThread = oldPartnersFirst == false;
            MeshRoundingRepair.CheckOnThisThread = check;
        }

        static void Reset() => Set(true, true);
        // (every test resets in a finally; this is the guard's view of it, LoopOrderRestoredTests)
        public void Dispose() { MeshRoundingRepair.NoTieExitOnThisThread = MeshRoundingRepair.NoOldPartnersFirstOnThisThread = MeshRoundingRepair.CheckOnThisThread = false; }

        static Run Of(MeshRoundingRepair r, DMesh3 result, bool clean)
        {
            return new Run {
                Hash = MeshRoundingRepairPartnerListsTests.Hash(result), Evaluations = r.Evaluations, Made = r.ExactPairTests,
                TieExits = r.TieExits, WitnessTests = r.WitnessTests, WitnessExits = r.WitnessExits,
                Remaining = r.RemainingIntersections + r.RemainingDegenerate + r.RemainingFalseContacts, Stopped = r.EvaluationLimitReached, Clean = clean
            };
        }

        static Run Boolean(DMesh3 a, DMesh3 b, Ops op, bool tieExit, bool oldPartnersFirst, bool check = false)
        {
            Set(tieExit, oldPartnersFirst, check);
            try {
                var x = new ExactMeshBoolean(a, b, op);
                Assert.True(x.Compute(), x.Error);
                if (x.Result.TriangleCount > 0)
                    Assert.Equal("", MeshRobustRepair.NotCleanReason(x.Result));
                return Of(x.Rounding, x.Result, x.RoundingClean);
            } finally {
                Reset();
            }
        }

        // three near-coplanar sheets crossing along a line (each n x n quads, turned by +-angle about x): dense intersections, oldI > 0,
        // the case of 42327's dense regions that the procedural booleans do not reach
        internal static DMesh3 Sheets(int n, double angle)
        {
            DMesh3 Sheet(double a, double shift)
            {
                var m = new DMesh3();
                for (int j = 0; j <= n; ++j)
                    for (int i = 0; i <= n; ++i) {
                        double x = (double)i / n, y = (double)j / n - 0.5;
                        m.AppendVertex(new Vector3d(x + shift, y * Math.Cos(a), y * Math.Sin(a)));
                    }
                for (int j = 0; j < n; ++j)
                    for (int i = 0; i < n; ++i) {
                        int v = j * (n + 1) + i;
                        m.AppendTriangle(v, v + 1, v + n + 2);
                        m.AppendTriangle(v, v + n + 2, v + n + 1);
                    }
                return m;
            }
            DMesh3 s = Sheet(0, 0);
            MeshEditor.Append(s, Sheet(angle, 0.5 / n));
            MeshEditor.Append(s, Sheet(-angle, 0.25 / n));
            return s;
        }

        static Run Repair(DMesh3 m, long budget, bool tieExit, bool oldPartnersFirst, bool check = false)
        {
            Set(tieExit, oldPartnersFirst, check);
            try {
                var r = new MeshRoundingRepair(new DMesh3(m)) { MaxPairTests = budget };
                r.Apply();
                return Of(r, r.Mesh, r.IsClean);
            } finally {
                Reset();
            }
        }

        static IEnumerable<(string name, DMesh3 a, DMesh3 b, Ops op)> NoStopCases()
        {
            DMesh3[] blob = MeshRoundingRepairCountRejectionTests.ShiftedBlob(16);
            yield return ("2-ulp blob union", blob[0], blob[1], Ops.Union);
            DMesh3 c = MeshRoundingRepairPartnerListsTests.ShiftedCylinder(30)[0], d = new DMesh3(c);
            MeshTransforms.Rotate(d, Vector3d.Zero, new Quaterniond(Vector3d.AxisZ, 1e-9));
            yield return ("turned cylinder difference", c, d, Ops.Difference);
            DMesh3[] fans = MeshRoundingRepairPartnerListsTests.ShiftedCylinder(240);
            yield return ("#1630 fans 240 union", fans[0], fans[1], Ops.Union);
        }

        // without a stop: the same result and evaluations with the lever, with each half of it and without it; the exact tests no more
        [Fact]
        public void WithoutAStop_TheResultAndTheEvaluationsAreThoseWithoutTheLever()
        {
            foreach (var (name, a, b, op) in NoStopCases()) {
                Run off = Boolean(a, b, op, false, false);
                Assert.False(off.Stopped, name);
                foreach (var (tie, first) in new[] { (true, false), (false, true), (true, true) }) {
                    Run on = Boolean(a, b, op, tie, first);
                    Assert.False(on.Stopped, name);
                    Assert.Equal(off.Hash, on.Hash);
                    Assert.Equal(off.Evaluations, on.Evaluations);
                    Assert.Equal(off.Clean, on.Clean);
                    Assert.True(on.Made <= off.Made, $"{name} {tie} {first}: {on.Made} exact tests against {off.Made}");
                }
            }
        }

        // the evaluation cap ends the sheets (a pair-test budget that never stops them): the tie exits are many (thousands), and the result and
        // the evaluations are those without the lever
        [Fact]
        public void AtTheEvaluationCap_TheResultAndTheEvaluationsAreThoseWithoutTheLever()
        {
            DMesh3 m = Sheets(6, 1e-3);
            Run off = Repair(m, long.MaxValue, false, false);
            Run on = Repair(m, long.MaxValue, true, true);
            Assert.Equal(off.Hash, on.Hash);
            Assert.Equal(off.Evaluations, on.Evaluations);
            Assert.Equal(off.Remaining, on.Remaining);
            Assert.True(on.Made < off.Made, $"{on.Made} exact tests against {off.Made}");
            Assert.True(on.TieExits > 1000, $"{on.TieExits} tie exits");
        }

        // the ties that may be accepted with oldI > 0: a neutral contraction of the imprint's final stage and an edit that removes a false
        // contact, both reached by the imprint of a cylinder far from the origin on its copy shifted by -5 ulps (#1489). The tie exit must
        // not take them: in check mode every evaluation recomputes the decision on a tie (Accepts at newI == oldI) against the exit, and
        // the result and the evaluations are those without the lever
        [Fact]
        public void AcceptableTies_NeutralAndContact_AreDecidedAsWithoutTheExit()
        {
            DMesh3 a = Invariance.Transformed(ExactMeshImprintSliverTests.Shape("cylinder"), ExactMeshImprintFarFrameTests.FarFrame("z-only"));
            DMesh3 b = ExactMeshImprintSliverTests.Shifted(a, 0, -5);
            var kinds = new long[2];
            foreach (var (target, cutter) in new[] { (a, b), (b, a) }) {
                Run off = Imprint(target, cutter, false, false);
                MeshRoundingRepair.TieKindsOnThisThread = kinds;
                Run on;
                try {
                    on = Imprint(target, cutter, true, true, check: true);
                } finally {
                    MeshRoundingRepair.TieKindsOnThisThread = null;
                }
                Assert.Equal(off.Hash, on.Hash);
                Assert.Equal(off.Evaluations, on.Evaluations);
                Assert.True(on.Clean && off.Clean);
            }
            Assert.True(kinds[0] > 0 && kinds[1] > 0, $"{kinds[0]} neutral ties, {kinds[1]} contact ties");
        }

        static Run Imprint(DMesh3 target, DMesh3 cutter, bool tieExit, bool oldPartnersFirst, bool check = false)
        {
            Set(tieExit, oldPartnersFirst, check);
            try {
                ExactMeshImprint x = ExactMeshImprintSliverTests.Run(target, cutter);
                Assert.Equal("", MeshRobustRepair.NotCleanReason(x.Result));
                return Of(x.Rounding, x.Result, x.RoundingClean);
            } finally {
                Reset();
            }
        }

        // the decision on the counts, and the condition of the tie exit: improves' rejection of a tie: as many degenerate triangles as before, no contact removed,
        // not a neutral contraction (one degenerate triangle fewer, a contact removed or a neutral contraction accept a tie)
        [Fact]
        public void TheTieExit_IsExactlyWhereImprovesRejectsATie()
        {
            Assert.True(MeshRoundingRepair.TieCannotBeAccepted(2, 2, false, false));
            Assert.False(MeshRoundingRepair.TieCannotBeAccepted(1, 2, false, false));    // (newI + newB < oldI + oldB: better)
            Assert.False(MeshRoundingRepair.TieCannotBeAccepted(2, 2, true, false));     // (a contact removed: the counts may stay)
            Assert.False(MeshRoundingRepair.TieCannotBeAccepted(2, 2, false, true));     // (a neutral contraction of the final stage)
            Assert.False(MeshRoundingRepair.TieCannotBeAccepted(2, 2, true, true));
            // (Accepts: fewer is better; a tie only with a contact removed or a neutral contraction; more never)
            Assert.True(MeshRoundingRepair.Accepts(2, 1, 2, 2, false, false));
            Assert.False(MeshRoundingRepair.Accepts(2, 2, 2, 2, false, false));
            Assert.True(MeshRoundingRepair.Accepts(2, 2, 2, 2, true, false));
            Assert.True(MeshRoundingRepair.Accepts(2, 2, 2, 2, false, true));
            Assert.False(MeshRoundingRepair.Accepts(3, 2, 2, 2, true, true));
            foreach (bool rc in new[] { false, true })
                foreach (bool neutral in new[] { false, true })
                    for (int newB = 0; newB <= 2; ++newB)
                        Assert.Equal(MeshRoundingRepair.TieCannotBeAccepted(newB, 2, rc, neutral), MeshRoundingRepair.Accepts(3, newB, 3, 2, rc, neutral) == false);
        }

        // the sheets at a pair-test budget that stops the run: with the lever the stop comes later and leaves fewer defects (measured
        // on these inputs: the pass can test pairs the old order would not have reached, so it is not a theorem)
        [Theory]
        [InlineData(12, 100000L)]
        [InlineData(16, 200000L)]
        public void Sheets_AtTheBudget_StopLaterAndLeaveNoMoreDefects(int n, long budget)
        {
            DMesh3 m = Sheets(n, 1e-3);
            Run off = Repair(m, budget, false, false);
            Run on = Repair(m, budget, true, true);
            Assert.True(off.Stopped && on.Stopped);
            Assert.True(on.Evaluations > off.Evaluations, $"{on.Evaluations} evaluations against {off.Evaluations}");
            Assert.True(on.Remaining <= off.Remaining, $"{on.Remaining} defects against {off.Remaining}");
            Assert.True(on.TieExits > 0 && on.WitnessExits > 0);
            Assert.Equal(0, off.TieExits + off.WitnessTests);
        }

        // check mode: every pair of the pass is a box neighbour of its added triangle (near), the old loop and the partner lists agree;
        // the run is that without the check
        [Fact]
        public void CheckMode_AgreesAndChangesNothing()
        {
            DMesh3 m = Sheets(12, 1e-3);
            Run plain = Repair(m, 100000, true, true);
            Run check = Repair(m, 100000, true, true, check: true);
            Assert.Equal(plain.Hash, check.Hash);
            Assert.Equal(plain.Evaluations, check.Evaluations);
            Assert.Equal(plain.TieExits, check.TieExits);
            Assert.Equal(plain.WitnessTests, check.WitnessTests);
        }

        // Apply twice on one instance: the counters are reset per Apply, the second run is the first
        [Fact]
        public void Reuse_TheSecondApplyIsTheFirst()
        {
            DMesh3 m = Sheets(12, 1e-3);
            var r = new MeshRoundingRepair(new DMesh3(m)) { MaxPairTests = 100000 };
            r.Apply();
            Run first = Of(r, r.Mesh, r.IsClean);
            r.Mesh = new DMesh3(m);
            r.Apply();
            Run second = Of(r, r.Mesh, r.IsClean);
            Assert.Equal(first.Hash, second.Hash);
            Assert.Equal(first.Evaluations, second.Evaluations);
            Assert.Equal(first.Made, second.Made);
            Assert.Equal(first.TieExits, second.TieExits);
            Assert.Equal(first.WitnessTests, second.WitnessTests);
            Assert.True(first.TieExits > 0);
        }

        // invariance: at the 2^k scales the same evaluations, tests, tie exits and defects; in every frame a finite result
        [Fact]
        public void Invariance_OverSimilarities()
        {
            DMesh3 m = Sheets(12, 1e-3);
            Run reference = Repair(m, 100000, true, true);
            foreach (Similarity s in Similarity.All()) {
                DMesh3 t = Invariance.Transformed(m, s);
                var r = new MeshRoundingRepair(t) { MaxPairTests = 100000 };
                r.Apply();
                Assert.True(Invariance.AllFinite(r.Mesh), s.Name);
                if (s.IsExact) {
                    Assert.Equal(reference.Evaluations, r.Evaluations);
                    Assert.Equal(reference.Made, r.ExactPairTests);
                    Assert.Equal(reference.TieExits, r.TieExits);
                    Assert.Equal(reference.Remaining, r.RemainingIntersections + r.RemainingDegenerate + r.RemainingFalseContacts);
                }
            }
        }
    }
}
