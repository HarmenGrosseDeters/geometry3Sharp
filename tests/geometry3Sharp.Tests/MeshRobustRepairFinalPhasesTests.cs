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
        // (the phases of a first attempt that a fallback kept, "attempt1_" + name, count by their name without the prefix, #2427)
        internal static long TopLevelSum(Dictionary<string, long> phases)
        {
            return phases.Where(kv => {
                string k = kv.Key.StartsWith("attempt1_") ? kv.Key.Substring("attempt1_".Length) : kv.Key;
                return k.StartsWith("exact.") == false && (k.StartsWith("solidify.") == false || k == "solidify.check" || k == "solidify.finish");
            }).Sum(kv => kv.Value);
        }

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
            long sum = TopLevelSum(ph);
            // (each phase truncates its milliseconds: up to one lost per phase; the stopwatch around Apply() adds the call)
            Assert.InRange(sum, total - ph.Count - 2, total);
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
