using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// #2432: the work of MeshRobustRepair.Apply() after its stages (the final lost-part check, the nesting check, the result scaled back
    /// from the working frame) is timed in PhaseMilliseconds, so the top-level phases add up to the whole Apply(). Before, 26-63 s of
    /// four Thingi10K repairs were in no phase.
    /// </summary>
    public class MeshRobustRepairFinalPhasesTests
    {
        static DMesh3 Box(Vector3d lo, Vector3d hi)
        {
            return new TrivialBox3Generator() { Box = new Box3d((lo + hi) / 2, (hi - lo) / 2) }.Generate().MakeDMesh();
        }

        // two boxes that cross (the exact path); with nested, a small outward box inside the first (a nested shell: the nesting check) and a
        // box apart from them (a second part: the final lost-part check); scaled by s
        static DMesh3 Scene(double s, bool nested)
        {
            DMesh3 m = Box(Vector3d.Zero, new Vector3d(2, 2, 2));
            MeshEditor.Append(m, Box(new Vector3d(1.5, 0.5, 0.5), new Vector3d(3, 1.5, 1.5)));
            if (nested) {
                MeshEditor.Append(m, Box(new Vector3d(0.2, 0.2, 0.2), new Vector3d(0.6, 0.6, 0.6)));
                MeshEditor.Append(m, Box(new Vector3d(5, 0, 0), new Vector3d(6, 1, 1)));
            }
            MeshTransforms.Scale(m, s);
            return m;
        }

        // the top-level phases: the "exact." ones are parts of "exact", the solidify's own ("solidify." but check and finish) of "solidify"
        // (the phases of a first attempt that a fallback kept, "attempt1_" + name, count by their name without the prefix, #2427; so do those of the pass with the
        // limits of the part and of the scene where both ran, "partlimits_" and "scenelimits_", #3248)
        internal static long TopLevelSum(Dictionary<string, long> phases)
        {
            return phases.Where(kv => {
                string k = kv.Key;
                foreach (string prefix in new[] { "attempt1_", "partlimits_", "scenelimits_" })
                    k = k.StartsWith(prefix) ? k.Substring(prefix.Length) : k;
                return k.StartsWith("exact.") == false && (k.StartsWith("solidify.") == false || k == "solidify.check" || k == "solidify.finish");
            }).Sum(kv => kv.Value);
        }

        /// <summary>
        /// the top-level phases add up to the whole Apply() (each phase truncates its milliseconds: up to one lost per phase; the stopwatch around
        /// Apply() adds the call). Work that no phase times is missing in EVERY run; a stall of the runner or a pause between two phases (46 ms
        /// on a loaded net48 leg, #2668, after the untimed warm-up run) is in one run only. So a run that misses is repeated up to
        /// <paramref name="extraRuns"/> times with a fresh instance; the check passes when one run adds up, and fails with all gaps otherwise.
        /// Rule (owner 2026-12-17, same principle as the allocation checks' least-of-5): the LEAST gap of up to 3 runs (the first plus 2 repeats) must be inside the tolerance <c>Count + 2</c>; the tolerance is unchanged.
        /// </summary>
        internal static void AssertPhasesAddUp(MeshRobustRepair first, long total, Func<MeshRobustRepair> again, int extraRuns = 2)
        {
            var misses = new List<string>();
            MeshRobustRepair run = first;
            for (int k = 0; ; ++k) {
                long sum = TopLevelSum(run.PhaseMilliseconds), lo = total - run.PhaseMilliseconds.Count - 2;
                if (sum >= lo && sum <= total)
                    return;
                misses.Add($"phases {sum} ms of {total} ms (allowed {lo}..{total})");
                if (k == extraRuns)
                    break;
                run = again();
                var sw = Stopwatch.StartNew();
                run.Apply();
                total = sw.ElapsedMilliseconds;
            }
            Assert.Fail("the phases do not add up to the whole in any of " + misses.Count + " runs: " + string.Join("; ", misses));
        }

        // these tests assert on wall time: they run while no other test runs (WallClockCollection). The class inside has the
        // name of the outer one, so the name filters of the checks (`+MeshRobustRepairFinalPhasesTests.`) still select them
        public class WallClock
        {
            [Collection(geometry3Sharp.Tests.WallClockCollection.Name)]
            public class MeshRobustRepairFinalPhasesTests
            {
                [Fact]
                public void TheFinalChecksAndTheFrameArePhasesAndThePhasesAddUpToTheWhole()
                {
                    // (one untimed run first, a hypothesis for #2668: on net48 the first Apply() may jit glue code between the timed phases, which is in
                    // the whole but in no phase; the failing run missed the tolerance by 1 ms. The tolerance below is unchanged; a residual flake from
                    // millisecond truncation or scheduler pauses is possible)
                    Assert.True(new MeshRobustRepair(Scene(3, true)).Apply());
                    var repair = new MeshRobustRepair(Scene(3, true));
                    var sw = Stopwatch.StartNew();
                    bool ok = repair.Apply();
                    long total = sw.ElapsedMilliseconds;
                    var ph = repair.PhaseMilliseconds;
                    string keys = string.Join(", ", ph.Keys) + "; " + repair.ResultReason;
                    Assert.True(ok, keys);
                    Assert.Equal("", MeshRobustRepair.NotCleanReason(repair.Mesh, true));
                    Assert.True(repair.ComponentsFlippedByNesting > 0);
                    foreach (string k in new[] { "rest", "lost_parts", "nesting", "frame" })     // (frame: an extent of 18, scaled into [1, 2))
                        Assert.True(ph.ContainsKey(k), k + " missing: " + keys);
                    AssertPhasesAddUp(repair, total, () => new MeshRobustRepair(Scene(3, true)));
                }

                // #2668: a run that misses by a stall is repeated; one that misses and is not repeated fails
                [Fact]
                public void AssertPhasesAddUp_RepeatsAMissingRun_AndFailsWhenNoRunAddsUp()
                {
                    var stalled = new MeshRobustRepair(Scene(3, true));
                    Assert.True(stalled.Apply());
                    long sum = TopLevelSum(stalled.PhaseMilliseconds);
                    long total = sum + 100 + stalled.PhaseMilliseconds.Count;           // 100 ms in no phase, as in a stalled run
                    AssertPhasesAddUp(stalled, total, () => new MeshRobustRepair(Scene(3, true)));       // the repeat adds up
                    Assert.ThrowsAny<Xunit.Sdk.XunitException>(() => AssertPhasesAddUp(stalled, total, () => new MeshRobustRepair(Scene(3, true)), 0));
                }
            }
        }

        [Fact]
        public void WithoutNestedShellsThereIsNoNestingPhaseAndInTheFrameNoFramePhase()
        {
            // (an extent of 3 scaled by 0.5: 1.5, inside [1, 2), so Apply() needs no working frame)
            var repair = new MeshRobustRepair(Scene(0.5, false));
            Assert.True(repair.Apply());
            Assert.Equal("", MeshRobustRepair.NotCleanReason(repair.Mesh, true));
            var ph = repair.PhaseMilliseconds;
            Assert.Equal(0, repair.ComponentsFlippedByNesting);
            Assert.False(ph.ContainsKey("nesting"), string.Join(", ", ph.Keys));
            Assert.False(ph.ContainsKey("frame"), string.Join(", ", ph.Keys));
            Assert.True(ph.ContainsKey("rest"));
        }

        [Fact]
        public void ReuseGivesTheSamePhaseNamesAndTheSameResult()
        {
            var repair = new MeshRobustRepair(Scene(3, true));
            bool ok1 = repair.Apply();
            var keys1 = repair.PhaseMilliseconds.Keys.OrderBy(k => k).ToList();
            int tris1 = repair.Mesh.TriangleCount;
            repair.Mesh = Scene(3, true);
            bool ok2 = repair.Apply();
            Assert.Equal(ok1, ok2);
            Assert.Equal(tris1, repair.Mesh.TriangleCount);
            Assert.Equal(keys1, repair.PhaseMilliseconds.Keys.OrderBy(k => k).ToList());
        }
    }
}
