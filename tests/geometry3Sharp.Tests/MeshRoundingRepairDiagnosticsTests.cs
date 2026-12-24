using System;
using System.Collections.Generic;
using System.Linq;
using System.Text;
using g3;
using gs;
using Xunit;
using Family = geometry3Sharp.Tests.SafeRoundingDegenerateInputTests.Family;
using Ops = g3.ExactMeshBoolean.Operations;
using Kind = g3.RepairDiagnostics.DefectKind;
using Cause = g3.RepairDiagnostics.Cause;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// The diagnostics of MeshRoundingRepair (#1047, RepairDiagnostics): read only (the same mesh and the same counters with them on as
    /// off, also inside ExactMeshBoolean), every defect left gets one cause, so the causes add up to the remaining counts, and the
    /// causes of inputs whose reason is known: a bound of 0 (no candidate in the bound, a), a sliver that needs a joint move (b), an
    /// effort limit (d), a fix that a later edit undid (c)
    /// </summary>
    public class MeshRoundingRepairDiagnosticsTests : IDisposable
    {
        // (the JointStage_ tests look at the joint stage's one run: they switch the stages after it off, the measured drift #2641 and the removal of corners #2979)
        static void JointStageAlone() { MeshRoundingRepair.NoMeasuredDriftOnThisThread = MeshRoundingRepair.NoCornerRemovalOnThisThread = true; }
        public void Dispose() { MeshRoundingRepair.NoMeasuredDriftOnThisThread = MeshRoundingRepair.NoCornerRemovalOnThisThread = false; }

        // one round of the position search and a measured drift that runs out of parts: a defect stays (with the parts the measurement needs, none does, #2764)
        static void OneRound(MeshRoundingRepair r) { r.MaxSearchRounds = 1; r.MeasuredPartsPerRound = 1; }

        // the inputs: name, mesh, settings of the repair (all with SharedPositionsTouch)
        static readonly Dictionary<string, Func<(DMesh3 mesh, Action<MeshRoundingRepair> setup)>> Inputs = new Dictionary<string, Func<(DMesh3, Action<MeshRoundingRepair>)>> {
            ["cluster one round"] = () => (Raw(SafeRoundingDegenerateInputTests.Make(Family.Cluster, 20, 3, 8)), r => OneRound(r)),
            ["cluster search only"] = () => (Raw(SafeRoundingDegenerateInputTests.Make(Family.Cluster, 20, 3, 8)), r => r.SearchWithoutPasses = true),
            ["collinear budget"] = () => (SafeRoundingDegenerateInputTests.Make(Family.Collinear, 0, 1, 9), r => { r.SearchWithoutPasses = true; r.MaxPairTests = 300; }),
            ["collinear bound 0"] = () => (SafeRoundingDegenerateInputTests.Make(Family.Collinear, 0, 1, 9), r => { r.MaxDisplacement = 0; r.UlpFactor = 0; }),
            ["poked deep"] = () => (PokedBox(1e-3), null),
            ["poked deep bound 0"] = () => (PokedBox(1e-3), r => { r.SearchWithoutPasses = true; r.MaxDisplacement = 0; r.UlpFactor = 0; }),
        };

        public static IEnumerable<object[]> InputNames() { return Inputs.Keys.Select(k => new object[] { k }); }

        // the raw result of a boolean of a sphere with degenerate pokes (SafeRoundingDegenerateInputTests), not rounded
        static DMesh3 Raw(DMesh3 m)
        {
            var raw = new ExactMeshBoolean(m, new DMesh3(), Ops.Union) { SafeRounding = false };
            Assert.True(raw.Compute(), raw.Error);
            return raw.Result;
        }

        // a tetrahedron that pokes depth into a box (MeshRoundingRepairTestsPositionSearch)
        static DMesh3 PokedBox(double depth)
        {
            var m = new DMesh3();
            int apex = m.AppendVertex(new Vector3d(1 - depth, 0.3, 0.6));
            int a = m.AppendVertex(new Vector3d(2, 0.1, 0.4)), b = m.AppendVertex(new Vector3d(2, 0.5, 0.4)), c = m.AppendVertex(new Vector3d(2, 0.3, 0.9));
            m.AppendTriangle(apex, a, b); m.AppendTriangle(apex, b, c); m.AppendTriangle(apex, c, a); m.AppendTriangle(a, c, b);
            MeshEditor.Append(m, DegenerateFamilies.Box(Vector3d.Zero, Vector3d.One));
            return m;
        }

        static MeshRoundingRepair Repair(string name, bool diag, out DMesh3 mesh, bool check = false, bool serial = false)
        {
            var (input, setup) = Inputs[name]();
            mesh = new DMesh3(input);
            var r = new MeshRoundingRepair(mesh) { SharedPositionsTouch = true, CollectDiagnostics = diag };
            setup?.Invoke(r);
            MeshRoundingRepair.CheckOnThisThread = check;
            gParallel.SerialOnThisThread = serial;
            try {
                r.Apply();
            } finally {
                MeshRoundingRepair.CheckOnThisThread = false;
                gParallel.SerialOnThisThread = false;
            }
            return r;
        }

        static string Print(DMesh3 m)
        {
            var sb = new StringBuilder();
            foreach (int v in m.VertexIndices()) {
                Vector3d p = m.GetVertex(v);
                sb.Append(v).Append(':').Append(BitConverter.DoubleToInt64Bits(p.x)).Append(',')
                    .Append(BitConverter.DoubleToInt64Bits(p.y)).Append(',').Append(BitConverter.DoubleToInt64Bits(p.z)).Append(';');
            }
            foreach (int t in m.TriangleIndices()) {
                Index3i tv = m.GetTriangle(t);
                sb.Append(t).Append(':').Append(tv.a).Append(',').Append(tv.b).Append(',').Append(tv.c).Append(';');
            }
            return sb.ToString();
        }

        // what the repair reports, its effort included (the diagnostics must change none of it)
        static string Counters(MeshRoundingRepair r)
        {
            return string.Join(" ", new object[] {
                r.InitialDegenerate, r.InitialIntersections, r.RemainingDegenerate, r.RemainingIntersections, r.InitialFalseContacts, r.RemainingFalseContacts,
                r.Collapses, r.Flips, r.Moves, r.Zips, r.StripZips, r.PositionSearchMoves, r.JointMoves, r.VertexRemovals,
                r.PositionSearchProposals, r.JointSearchProposals, r.JointProbes, r.Evaluations, r.PairTests, r.ExactPairTests, r.ScanUnits,
                r.CountRejections, r.TieExits, r.EvaluationLimitReached, r.StoppedByPairTests, r.RemovedComponents, r.RemovedTriangles,
                BitConverter.DoubleToInt64Bits(r.MaxDrift), BitConverter.DoubleToInt64Bits(r.SmallestRejectedDrift),
                BitConverter.DoubleToInt64Bits(r.VolumeAfter), r.IsClean,
                r.CachedAccepts, r.ProposalsPastTheLimit, r.PairTestsChecked, r.FilterDecisions, r.JointMovesWithFixedCorner, r.NeutralContractions,
                r.GhostsMade, r.GhostsLost, r.CountRejectionTests });
        }

        static void AssertAddsUp(MeshRoundingRepair r)
        {
            RepairDiagnostics d = r.Diagnostics;
            Assert.NotNull(d);
            Assert.Equal(r.RemainingDegenerate, d.Count(Kind.Degenerate));
            Assert.Equal(r.RemainingIntersections, d.Count(Kind.Intersection));
            Assert.Equal(r.RemainingFalseContacts, d.Count(Kind.FalseContact));
            Assert.Equal(r.RemainingDegenerate + r.RemainingIntersections + r.RemainingFalseContacts, d.Remaining.Count);
            foreach (Kind k in Enum.GetValues(typeof(Kind)))
                Assert.Equal(d.Count(k), Enum.GetValues(typeof(Cause)).Cast<Cause>().Sum(c => d.Count(k, c)));
            foreach (RepairDiagnostics.Entry e in d.Remaining) {
                Assert.Equal(RepairDiagnostics.Classify(e.Record, d.EvaluationLimitReached), e.Cause);
                if (e.Kind != Kind.FalseContact)
                    Assert.True(e.ShortestEdge >= 0 && e.ShortestEdge <= e.LongestEdge && e.Area >= 0, e.Kind.ToString());
            }
            Assert.Equal(d.Remaining.Count, d.Lines().Count());
        }

        [Theory]
        [MemberData(nameof(InputNames))]
        public void On_SameMeshAndCounters_AsOff(string name)
        {
            MeshRoundingRepair off = Repair(name, false, out DMesh3 mOff), on = Repair(name, true, out DMesh3 mOn);
            Assert.Null(off.Diagnostics);
            Assert.Equal(Print(mOff), Print(mOn));
            Assert.Equal(Counters(off), Counters(on));
            Assert.True(on.RemainingDegenerate + on.RemainingIntersections > 0, name + ": a defect is left (else the test shows nothing)");
            AssertAddsUp(on);
        }

        [Fact]
        public void On_InCheckMode_SameMeshAndCounters()
        {
            // the check mode verifies the repair's own invariants on every edit (the partner lists, the drift bounds): the diagnostics break none
            MeshRoundingRepair off = Repair("cluster one round", false, out DMesh3 mOff, check: true), on = Repair("cluster one round", true, out DMesh3 mOn, check: true);
            Assert.Equal(Print(mOff), Print(mOn));
            Assert.Equal(Counters(off), Counters(on));
            AssertAddsUp(on);
        }

        [Fact]
        public void BoundZero_NoCandidateInTheBound()
        {
            // (a) the position search alone with a bound of 0: no corner has room, every pair left is of that cause
            MeshRoundingRepair r = Repair("poked deep bound 0", true, out _);
            Assert.True(r.RemainingIntersections > 0);
            Assert.Equal(r.RemainingIntersections, r.Diagnostics.Count(Kind.Intersection, Cause.NoCandidateInBound));
            // (a bound of 0: no share of it is left, 0, not the 0 / 0 or negative room over 0 of the division)
            Assert.All(r.Diagnostics.Remaining, e => Assert.True(e.Record.NoRoom > 0 && e.Room == 0, $"room {e.Room}"));
            // with the passes, a bound of 0 rejects their proposals by the drift (a) or the candidates add a defect (b): no other cause
            MeshRoundingRepair p = Repair("collinear bound 0", true, out _);
            Assert.True(p.Diagnostics.Count(Kind.Degenerate, Cause.NoCandidateInBound) > 0);
            Assert.True(p.Diagnostics.Remaining.Exists(e => e.Record != null && e.Record.Drift > 0));
            Assert.All(p.Diagnostics.Remaining, e => Assert.Contains(e.Cause, new[] { Cause.NoCandidateInBound, Cause.NewDefect, Cause.NoGain }));
        }

        [Fact]
        public void DeeperThanTheBound_CandidatesThatRemoveNothing()
        {
            // the tetrahedron pokes 1e-3 into the box, the bound is 1e-5 of the diagonal: the candidates are within the bound, none
            // separates the pair, none adds a defect (b, no gain), and the room is the whole bound
            MeshRoundingRepair r = Repair("poked deep", true, out _);
            Assert.True(r.RemainingIntersections > 0);
            Assert.Equal(r.RemainingIntersections, r.Diagnostics.Count(Kind.Intersection, Cause.NoGain));
            Assert.All(r.Diagnostics.Remaining, e => Assert.True(e.Record.NoGain > 0 && e.Record.Accepted == 0 && e.Room > 0));
        }

        [Fact]
        public void EffortLimit_LimitReached()
        {
            // (d) a budget of 300 pair tests: the repair stops, and what it leaves is of that cause
            MeshRoundingRepair r = Repair("collinear budget", true, out _);
            Assert.True(r.EvaluationLimitReached && r.Diagnostics.EvaluationLimitReached && r.Diagnostics.StoppedByPairTests);
            int left = r.RemainingDegenerate + r.RemainingIntersections;
            Assert.True(left > 0);
            Assert.Equal(left, r.Diagnostics.Count(Kind.Degenerate, Cause.LimitReached) + r.Diagnostics.Count(Kind.Intersection, Cause.LimitReached));
            Assert.Contains(r.Diagnostics.Remaining, e => e.Record != null && e.Record.Limit > 0);
        }

        [Fact]
        public void FixLaterUndone_Undone()
        {
            // (c) the position search alone on the cluster: a move separates a pair, a later move of another defect brings it back
            MeshRoundingRepair r = Repair("cluster search only", true, out _);
            Assert.True(r.Diagnostics.Count(Kind.Intersection, Cause.Undone) > 0, r.Diagnostics.Summary());
            Assert.All(r.Diagnostics.Remaining.Where(e => e.Cause == Cause.Undone), e => Assert.True(e.Record.Fixed > 0 && e.Record.Accepted > 0));
        }

        [Fact]
        public void Classify_FirstCauseThatApplies()
        {
            var r = new RepairDiagnostics.DefectRecord();
            Assert.Equal(Cause.NotAttempted, RepairDiagnostics.Classify(null, false));
            Assert.Equal(Cause.LimitReached, RepairDiagnostics.Classify(null, true));
            Assert.Equal(Cause.NotAttempted, RepairDiagnostics.Classify(r, false));
            r.NoRoom = 1;
            Assert.Equal(Cause.NoCandidateInBound, RepairDiagnostics.Classify(r, true));
            r.NoRoom = 0; r.Drift = 1;
            Assert.Equal(Cause.NoCandidateInBound, RepairDiagnostics.Classify(r, false));
            r.ProbeRejected = 1;
            Assert.Equal(Cause.NoGain, RepairDiagnostics.Classify(r, false));
            r.ProbeRejected = 0; r.NoGain = 1;
            Assert.Equal(Cause.NoGain, RepairDiagnostics.Classify(r, false));
            r.NewDefect = 1;
            Assert.Equal(Cause.NewDefect, RepairDiagnostics.Classify(r, false));
            r.UnsearchedRounds = 2;
            Assert.Equal(Cause.LimitReached, RepairDiagnostics.Classify(r, false));
            r.UnsearchedRounds = 0; r.Limit = 1;
            Assert.Equal(Cause.LimitReached, RepairDiagnostics.Classify(r, false));
            r.Fixed = 1;
            Assert.Equal(Cause.Undone, RepairDiagnostics.Classify(r, false));
        }

        // the reproducer of the joint move (MeshRoundingRepairTestsJointMove): a sliver that only a joint move of two corners removes
        static ExactMeshBoolean JointOff(bool diag, Similarity s = null)
        {
            MeshRoundingRepair.DiagnosticsOnThisThread = diag;
            try {
                return MeshRoundingRepairTestsJointMove.Run(joint: false, s: s);
            } finally {
                MeshRoundingRepair.DiagnosticsOnThisThread = false;
            }
        }

        [Fact]
        public void Boolean_TwoVertexSliver_CandidatesRejected_SameResult()
        {
            // (b) through ExactMeshBoolean (the switch of the thread): without the joint search the sliver stays; its single-vertex
            // candidates had room and were evaluated, none was accepted. The result is the same, bit for bit
            ExactMeshBoolean off = JointOff(false), on = JointOff(true);
            Assert.Equal(ExactMeshBoolean.BooleanStatus.Success, on.Status);
            Assert.Null(off.Rounding.Diagnostics);
            Assert.Equal(Print(off.Result), Print(on.Result));
            Assert.Equal(Counters(off.Rounding), Counters(on.Rounding));
            MeshRoundingRepair r = on.Rounding;
            AssertAddsUp(r);
            Assert.Equal(1, r.RemainingDegenerate);
            RepairDiagnostics.Entry e = Assert.Single(r.Diagnostics.Remaining);
            Assert.Contains(e.Cause, new[] { Cause.NewDefect, Cause.NoGain });
            Assert.True(e.Record.NewDefect + e.Record.NoGain > 0 && e.Record.Accepted == 0);
            Assert.True(e.Room > 0.5, $"room {e.Room}");
            Assert.True(e.ShortestEdge > 0 && e.ShortestEdge < 1e-8, $"shortest edge {e.ShortestEdge}");
        }

        // a boolean with the diagnostics on (returned) and off: the same status, result and counters of the repair, bit for bit
        static ExactMeshBoolean OnAndOff(Func<ExactMeshBoolean> run)
        {
            ExactMeshBoolean off = run(), on;
            MeshRoundingRepair.DiagnosticsOnThisThread = true;
            try {
                on = run();
            } finally {
                MeshRoundingRepair.DiagnosticsOnThisThread = false;
            }
            Assert.Null(off.Rounding.Diagnostics);
            Assert.NotNull(on.Rounding.Diagnostics);
            Assert.Equal(off.Status, on.Status);
            Assert.Equal(Print(off.Result), Print(on.Result));
            Assert.Equal(Counters(off.Rounding), Counters(on.Rounding));
            AssertAddsUp(on.Rounding);
            return on;
        }

        [Fact]
        public void JointMove_FixesTheSliver_FixedAndAccepted_ProbesRejected()
        {
            // the reproducer with the joint search: a joint move of two corners removes the sliver (MeshRoundingRepairTestsJointMove). Its
            // record has the accepted move and the fix (counted at the end of the joint step), and the probes that failed before it
            MeshRoundingRepair r = OnAndOff(() => MeshRoundingRepairTestsJointMove.Run(joint: true)).Rounding;
            Assert.Equal(1, r.JointMoves);
            Assert.True(r.IsClean);
            Assert.Equal(0, r.RemainingDegenerate);
            Assert.Empty(r.Diagnostics.Remaining);
            // (the passes fix other degenerate triangles; the sliver is the only one the joint stage worked on: the one with failed probes)
            RepairDiagnostics.DefectRecord rec = Assert.Single(r.Diagnostics.Degenerates.Values, x => x.ProbeRejected > 0);
            Assert.Equal(1, rec.Fixed);
            Assert.Equal(1, rec.Accepted);
            Assert.Equal(0, rec.Limit);
            // (the 2 proposals of the joint search that improves refused before the move it accepted, and those of the stages before)
            Assert.True(rec.NewDefect + rec.NoGain >= 2, $"{rec.NewDefect} {rec.NoGain}");
        }

        [Fact]
        public void JointStage_BudgetEndsTheRound_OnlyTheUnsearchedAreLimit()
        {
            JointStageAlone();
            // cluster k36 with the first rounds of the stage only (skip mask 6: no extension; MeshRoundingRepairTestsJointMove Cluster_...): 9
            // degenerate triangles no pair repairs. The stage's budget (1 024 evaluations per triangle) is spent inside the search of the
            // second: it has the limit, the 7 after it are left unsearched in round 0 (the limit, though their records have no limit and
            // only refusals within the bound), and the first, searched to its end, is not the limit
            MeshRoundingRepair r = OnAndOff(() => MeshRoundingRepairTestsJointMove.RunCluster(36, true, skipRounds: 6)).Rounding;
            RepairDiagnostics d = r.Diagnostics;
            Assert.Equal(9, r.RemainingDegenerate);
            Assert.Equal(0, r.JointMoves);
            Assert.False(r.EvaluationLimitReached);
            Assert.Equal(1, d.JointBudgetStops);
            List<RepairDiagnostics.Entry> deg = d.Remaining.Where(e => e.Kind == Kind.Degenerate).ToList();
            Assert.Equal(9, deg.Count);
            Assert.All(deg, e => Assert.True(e.Record != null && e.Record.Attempts > 0));
            RepairDiagnostics.Entry searched = Assert.Single(deg, e => e.Record.Limit == 0 && e.Record.UnsearchedRounds == 0);
            Assert.Equal(Cause.NewDefect, searched.Cause);
            RepairDiagnostics.Entry stopped = Assert.Single(deg, e => e.Record.Limit > 0);
            Assert.Equal(Cause.LimitReached, stopped.Cause);
            Assert.Equal(0, stopped.Record.UnsearchedRounds);
            List<RepairDiagnostics.Entry> unsearched = deg.Where(e => e.Record.UnsearchedRounds != 0).ToList();
            Assert.Equal(7, unsearched.Count);
            Assert.All(unsearched, e => {
                Assert.Equal(1, e.Record.UnsearchedRounds);
                Assert.Equal(0, e.Record.Limit);
                Assert.True(e.Record.NewDefect > 0);
                Assert.Equal(Cause.LimitReached, e.Cause);
            });
            Assert.Equal(8, d.Count(Kind.Degenerate, Cause.LimitReached));
            // (the intersecting pairs: the joint stage does not work on them, its stop is no cause of theirs)
            Assert.Equal(0, d.Count(Kind.Intersection, Cause.LimitReached));
        }

        [Fact]
        public void JointStage_BudgetEndsAfterMoves_TheTrianglesLeftAreUnsearched()
        {
            JointStageAlone();
            // the state the repair leaves without the stage of a wave plate (MeshRoundingRepairTestsJointMove ExtensionCounts, 4 joint moves),
            // repaired alone with the first round only and 2 evaluations per triangle: the round makes moves, its budget is then spent, and
            // the stage ends before the round 0 that would follow the moves; the triangle left is unsearched there
            DMesh3 left = MeshRoundingRepairTestsJointMove.RunPlates(MeshRoundingRepairTestsJointMove.Surface("wave"), 2, 2, 0.02, 2.1750569290141938E-09, 0.3, 10000.0, false, joint: false).Result;
            MeshRoundingRepair off = null, on = null;
            DMesh3 mOff = null, mOn = null;
            foreach (bool diag in new[] { false, true }) {
                DMesh3 m = new DMesh3(left);
                var r = new MeshRoundingRepair(m) { SharedPositionsTouch = true, JointExtension = false, JointStageEvaluationsPerDefect = 2, CollectDiagnostics = diag };
                r.Apply();
                if (diag) { on = r; mOn = m; } else { off = r; mOff = m; }
            }
            Assert.Equal(Print(mOff), Print(mOn));
            Assert.Equal(Counters(off), Counters(on));
            AssertAddsUp(on);
            Assert.Equal(3, on.JointMoves);
            Assert.Equal(1, on.RemainingDegenerate);
            Assert.Equal(1, on.Diagnostics.JointBudgetStops);
            RepairDiagnostics.Entry e = Assert.Single(on.Diagnostics.Remaining, x => x.Kind == Kind.Degenerate);
            Assert.Equal(1, e.Record.UnsearchedRounds);
            Assert.Equal(Cause.LimitReached, e.Cause);
        }

        [Fact]
        public void JointStage_CapEndsTheExtension_ItsRoundsLeftUnsearched_ProbesRejected()
        {
            JointStageAlone();
            // cluster k36 with the cap of the extension divided to 1 (MeshRoundingRepairTestsJointMove Cap_...): the stage ends after the
            // first search of the extension that made no move, whose probes failed. The triangles after it in that round, and all of them in
            // the next round, are left unsearched there: the limit, also for the one searched in round 0 to its end
            MeshRoundingRepair.WastedProposalsDivisorOnThisThread = 32 * 4096;
            MeshRoundingRepair r;
            try {
                r = OnAndOff(() => MeshRoundingRepairTestsJointMove.RunCluster(36, true)).Rounding;
            } finally {
                MeshRoundingRepair.WastedProposalsDivisorOnThisThread = 0;
            }
            RepairDiagnostics d = r.Diagnostics;
            Assert.Equal(9, r.RemainingDegenerate);
            Assert.Equal(0, r.JointMoves);
            Assert.False(r.EvaluationLimitReached);
            Assert.True(d.JointBudgetStops >= 2, d.Summary());
            List<RepairDiagnostics.Entry> deg = d.Remaining.Where(e => e.Kind == Kind.Degenerate).ToList();
            Assert.All(deg, e => Assert.Equal(Cause.LimitReached, e.Cause));
            // (every one is left in the last round of the extension, round 2)
            Assert.All(deg, e => Assert.True((e.Record.UnsearchedRounds & 4) != 0, $"rounds {e.Record.UnsearchedRounds}"));
            // the one searched in rounds 0 and 1: no limit in its record, its probes in round 1 failed
            RepairDiagnostics.Entry first = Assert.Single(deg, e => e.Record.UnsearchedRounds == 4);
            Assert.Equal(0, first.Record.Limit);
            Assert.True(first.Record.ProbeRejected > 0, $"probes rejected {first.Record.ProbeRejected}");
        }

        [Fact]
        public void Boolean_FalseContactSeparated_ContactRecordFixed()
        {
            // skew edges that the rounding puts onto one position (ExactBooleanContactCountTests): the repair separates the contact. Its
            // record (by position) has the accepted move and the fix
            MeshRoundingRepair r = OnAndOff(() => {
                var b = new ExactMeshBoolean(ExactBooleanRoundingContactsTests.A(), ExactBooleanRoundingContactsTests.SkewB(), Ops.Difference);
                b.Compute();
                return b;
            }).Rounding;
            Assert.True(r.InitialFalseContacts > 0);
            Assert.Equal(0, r.RemainingFalseContacts);
            Assert.NotEmpty(r.Diagnostics.Contacts);
            Assert.All(r.Diagnostics.Contacts.Values, rec => Assert.True(rec.Attempts > 0 && rec.Accepted > 0 && rec.Fixed > 0));
        }

        [Fact]
        public void DeeperThanTheBound_WithoutTieExit_StillNoGain()
        {
            // the poked box without the tie exit of the count (NoTieExitOnThisThread): the candidates reach the final decision (Accepts)
            // and are refused there for removing nothing: no gain, not a new defect
            MeshRoundingRepair.NoTieExitOnThisThread = true;
            MeshRoundingRepair off, on;
            DMesh3 mOff, mOn;
            try {
                off = Repair("poked deep", false, out mOff);
                on = Repair("poked deep", true, out mOn);
            } finally {
                MeshRoundingRepair.NoTieExitOnThisThread = false;
            }
            Assert.Equal(Print(mOff), Print(mOn));
            Assert.Equal(Counters(off), Counters(on));
            AssertAddsUp(on);
            Assert.Equal(0, on.TieExits);
            Assert.True(on.RemainingIntersections > 0);
            Assert.Equal(on.RemainingIntersections, on.Diagnostics.Count(Kind.Intersection, Cause.NoGain));
            Assert.All(on.Diagnostics.Remaining, e => Assert.True(e.Record.NoGain > 0 && e.Record.NewDefect == 0 && e.Record.Accepted == 0));
        }

        public static IEnumerable<object[]> FrameNames() { return Similarity.Names(); }

        [Theory]
        [MemberData(nameof(FrameNames))]
        public void Boolean_Causes_InvariantUnderSimilarities(string frame)
        {
            Similarity s = Similarity.ByName(frame);
            MeshRoundingRepair reference = JointOff(true).Rounding, r = JointOff(true, s).Rounding;
            AssertAddsUp(r);
            if (s.IsExact == false)
                return;
            // a power-of-two scale: the same edits, so the same causes and the same measures (relative to the diagonal), bit for bit
            foreach (Kind k in Enum.GetValues(typeof(Kind)))
                foreach (Cause c in Enum.GetValues(typeof(Cause)))
                    Assert.Equal(reference.Diagnostics.Count(k, c), r.Diagnostics.Count(k, c));
            Assert.Equal(reference.Diagnostics.Lines(), r.Diagnostics.Lines());
            Assert.Equal(reference.Diagnostics.Diagonal * s.Scale, r.Diagnostics.Diagonal);
        }

        [Fact]
        public void ReusedInstance_SameAsFresh()
        {
            // a second Apply on the same instance starts its diagnostics anew: those of a fresh instance on the same mesh
            MeshRoundingRepair r = Repair("cluster one round", true, out DMesh3 m);
            string first = r.Diagnostics.Summary();
            DMesh3 copy = new DMesh3(m);
            r.Apply();
            var fresh = new MeshRoundingRepair(copy) { SharedPositionsTouch = true, CollectDiagnostics = true };
            OneRound(fresh);
            fresh.Apply();
            Assert.Equal(fresh.Diagnostics.Summary(), r.Diagnostics.Summary());
            Assert.Equal(fresh.Diagnostics.Lines(), r.Diagnostics.Lines());
            Assert.Equal(Print(copy), Print(m));
            AssertAddsUp(r);
            // off again: none
            r.CollectDiagnostics = false;
            r.Apply();
            Assert.Null(r.Diagnostics);
            Assert.NotEqual("", first);
        }

        [Fact]
        public void Parallel_SameAsSerial_AndRepeated()
        {
            MeshRoundingRepair serial = Repair("cluster one round", true, out DMesh3 ms, serial: true);
            for (int k = 0; k < 2; ++k) {
                MeshRoundingRepair par = Repair("cluster one round", true, out DMesh3 mp);
                Assert.Equal(Print(ms), Print(mp));
                Assert.Equal(serial.Diagnostics.Summary(), par.Diagnostics.Summary());
                Assert.Equal(serial.Diagnostics.Lines(), par.Diagnostics.Lines());
            }
        }
    }
}
