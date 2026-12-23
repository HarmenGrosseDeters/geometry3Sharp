using System.Diagnostics;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// #2427: the steps before the stages (unused vertices, capped sheets, parts, welded copies, nesting readings, the pass-through split) are
    /// phases of their own, not part of "repair", and the phases of a first attempt that a fallback repeats are kept as "attempt1_" + name, so
    /// every millisecond of Apply() is in one phase.
    /// </summary>
    public class MeshRobustRepairPrePhasesTests
    {
        static readonly string[] Pre = { "pre_input", "pre_cap_sheets", "pre_parts", "pre_reference", "pre_nesting_refs", "pre_pass_through", "pre_core" };

        static DMesh3 TwoCrossingBoxes()
        {
            DMesh3 m = new TrivialBox3Generator() { Box = new Box3d(new Vector3d(1, 1, 1), new Vector3d(1, 1, 1)) }.Generate().MakeDMesh();
            MeshEditor.Append(m, new TrivialBox3Generator() { Box = new Box3d(new Vector3d(2.25, 1, 1), new Vector3d(0.75, 0.5, 0.5)) }.Generate().MakeDMesh());
            return m;
        }

        // these tests assert on wall time: they run while no other test runs (WallClockCollection). The class inside has the
        // name of the outer one, so the name filters of the checks (`+MeshRobustRepairPrePhasesTests.`) still select them
        public class WallClock
        {
            [Collection(geometry3Sharp.Tests.WallClockCollection.Name)]
            public class MeshRobustRepairPrePhasesTests
            {
                [Fact]
                public void TheStepsBeforeTheStagesArePhasesAndTheyAddUpWithTheRest()
                {
                    var repair = new MeshRobustRepair(TwoCrossingBoxes());
                    var sw = Stopwatch.StartNew();
                    Assert.True(repair.Apply());
                    long total = sw.ElapsedMilliseconds;
                    var ph = repair.PhaseMilliseconds;
                    string keys = string.Join(", ", ph.Keys);
                    foreach (string k in Pre)
                        Assert.True(ph.ContainsKey(k), k + " missing: " + keys);
                    Assert.False(ph.Keys.Any(k => k.StartsWith("attempt1_")), keys);
                    MeshRobustRepairFinalPhasesTests.AssertPhasesAddUp(repair, total, () => new MeshRobustRepair(TwoCrossingBoxes()));
                }

                [Fact]
                public void AFallbackKeepsTheTimeOfTheFirstAttempt()
                {
                    // a clean part far from two spheres: the repaired union is not clean by the global degenerate area, so the input is repaired as a whole
                    var repair = new MeshRobustRepair(RobustRepairFarPartTests.Scene(1e3));
                    var sw = Stopwatch.StartNew();
                    Assert.True(repair.Apply());
                    long total = sw.ElapsedMilliseconds;
                    Assert.True(repair.PassThroughFellBack);
                    var ph = repair.PhaseMilliseconds;
                    string keys = string.Join(", ", ph.Keys);
                    Assert.True(ph.ContainsKey("attempt1_repair"), keys);
                    Assert.True(ph.ContainsKey("attempt1_fallback_check"), keys);
                    Assert.True(ph.ContainsKey("repair"), keys);       // (the second attempt)
                    foreach (string k in new[] { "pre_input", "pre_pass_through" })
                        Assert.True(ph.ContainsKey(k), k + " missing: " + keys);
                    MeshRobustRepairFinalPhasesTests.AssertPhasesAddUp(repair, total, () => new MeshRobustRepair(RobustRepairFarPartTests.Scene(1e3)));
                }
            }
        }

        [Fact]
        public void ReuseAfterAFallbackLeavesNoAttemptPhases()
        {
            var repair = new MeshRobustRepair(RobustRepairFarPartTests.Scene(1e3));
            Assert.True(repair.Apply());
            Assert.True(repair.PassThroughFellBack);
            repair.Mesh = TwoCrossingBoxes();
            Assert.True(repair.Apply());
            Assert.False(repair.PhaseMilliseconds.Keys.Any(k => k.StartsWith("attempt1_")), string.Join(", ", repair.PhaseMilliseconds.Keys));
        }
    }
}
