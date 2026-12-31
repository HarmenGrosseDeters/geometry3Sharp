using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// MeshAlphaWrap.PhaseMilliseconds "&lt;phase&gt;/&lt;part&gt;": the parts of each refinement phase (wrap, wrap.pinches,
    /// wrap.quality, wrap.pinches2) in that phase only, where wrap.intersection / .touch / .insert are the totals over all
    /// four (Alpha Wrap 3.0 phase 1: the earlier split overlapped). Timing only: the result does not change.
    /// </summary>
    public class AlphaWrapPhaseSplitTests
    {
        static readonly string[] Phases = { "wrap", "wrap.pinches", "wrap.quality", "wrap.pinches2" };
        static readonly string[] Parts = { "intersection", "touch", "insert", "carve", "trial" };

        static long Get(MeshAlphaWrap w, string key) => w.PhaseMilliseconds.TryGetValue(key, out long v) ? v : 0;

        // the parts of the phases are not negative and add up to the totals (each truncated to ms: at most 1 ms lost per phase)
        static void AssertPartsAddUp(MeshAlphaWrap w, List<string> ran)
        {
            foreach (var kv in w.PhaseMilliseconds)
                Assert.True(kv.Value >= 0, $"{kv.Key} = {kv.Value}");
            foreach (var (total, part) in new[] { ("wrap.intersection", "intersection"), ("wrap.touch", "touch"), ("wrap.insert", "insert") }) {
                long sum = ran.Sum(p => Get(w, p + "/" + part));
                Assert.True(sum <= Get(w, total) && sum >= Get(w, total) - ran.Count, $"{part}: {sum} vs {Get(w, total)}");
            }
        }

        [Fact]
        public void PhaseParts_AddUpToTheTotals_AndExplainThePhases()
        {
            // (a soup with pinches and quality points: all four refinement phases run). The shares below compare wall-clock parts of
            // a phase. On net48 a pinch pass once spent most of its time outside its timed parts ("pinch passes 111: trials 46,
            // carving 0"; not reproduced here, where net48 does not run): a first call's JIT if this test ran before the other wrap
            // tests, or a GC pause or a loaded runner. So a warm-up wrap first, and the pinch share is judged on the least noisy of
            // three wraps (noise only adds time outside the timed parts)
            var warm = new MeshAlphaWrap(AlphaWrapTests.RandomSoup(42)) { SkipNearFacets = false, RelativeAlpha = 60, RelativeOffset = 600 };
            Assert.True(warm.Compute(), warm.Error);
            var w = new MeshAlphaWrap(AlphaWrapTests.RandomSoup(42)) { SkipNearFacets = false, RelativeAlpha = 60, RelativeOffset = 600 };
            Assert.True(w.Compute(), w.Error);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(w.Result));
            var ran = Phases.Where(p => w.PhaseMilliseconds.ContainsKey(p)).ToList();
            Assert.Equal(Phases, ran);
            Assert.True(w.Counts["pinch_rounds"] > 0 && w.Counts["quality_points"] > 0);
            // every part of every phase that ran, and none of a phase that did not
            foreach (string p in ran)
                foreach (string part in Parts)
                    Assert.True(w.PhaseMilliseconds.ContainsKey(p + "/" + part), p + "/" + part);
            Assert.DoesNotContain(w.PhaseMilliseconds.Keys, k => k.StartsWith("setup/") || k.StartsWith("extract/") || k.StartsWith("manifold/"));
            AssertPartsAddUp(w, ran);
            foreach (string p in ran) {
                long carve = Get(w, p + "/carve"), tests = Get(w, p + "/intersection") + Get(w, p + "/touch");
                // (the carving loop holds the tests; the phase holds the carving and the trials)
                Assert.True(tests <= carve + 3, $"{p}: tests {tests} > carve {carve}");
                Assert.True(carve + Get(w, p + "/trial") <= Get(w, p) + 2, $"{p}: carve + trial > phase {Get(w, p)}");
                Assert.True(Get(w, p + "/trial") == 0 || p.StartsWith("wrap.pinches"), $"{p}: trials outside the pinch passes");
            }
            // the carving explains the carving phase, the trials the pinch passes (both are most of their phase)
            Assert.True(Get(w, "wrap/carve") >= 0.8 * Get(w, "wrap") - 2, $"carve {Get(w, "wrap/carve")} of wrap {Get(w, "wrap")}");
            // (the rest of a pinch pass, the pinch points and their insertion outside the carving loop, is small on this
            // input: few pinch points against a full trial of the manifold step per pass)
            long bestRest = long.MaxValue, bestPinch = 0, maxTrial = 0;
            string runs = "";
            for (int k = 0; k < 3; ++k) {
                if (k > 0) Assert.True(w.Compute(), w.Error);      // (reuse: the same wrap again)
                long pinch = Get(w, "wrap.pinches") + Get(w, "wrap.pinches2");
                long trial = Get(w, "wrap.pinches/trial") + Get(w, "wrap.pinches2/trial");
                long pinchCarve = Get(w, "wrap.pinches/carve") + Get(w, "wrap.pinches2/carve");
                maxTrial = Math.Max(maxTrial, trial);
                runs += $" [pinch {pinch}: trials {trial}, carving {pinchCarve}]";
                long rest = pinch - trial - pinchCarve;
                if (rest < bestRest) { bestRest = rest; bestPinch = pinch; }
            }
            // the trials are timed at all (whole ms: in at least one of the three runs)
            Assert.True(maxTrial > 0, "no trial time:" + runs);
            Assert.True(bestRest <= 0.5 * bestPinch + 4, "pinch passes, least noisy of three:" + runs);
        }

        static bool Same(DMesh3 a, DMesh3 b)
        {
            if (a.VertexCount != b.VertexCount || a.TriangleCount != b.TriangleCount) return false;
            var va = a.VertexIndices().ToArray(); var vb = b.VertexIndices().ToArray();
            for (int k = 0; k < va.Length; ++k) if (va[k] != vb[k] || a.GetVertex(va[k]) != b.GetVertex(vb[k])) return false;
            var ta = a.TriangleIndices().ToArray(); var tb = b.TriangleIndices().ToArray();
            for (int k = 0; k < ta.Length; ++k) if (ta[k] != tb[k] || a.GetTriangle(ta[k]) != b.GetTriangle(tb[k])) return false;
            return true;
        }

        // the wrap simplification's reduction parts (benchmarks): setup, the parallel rounds and the serial last pass, within the reduction
        [Fact]
        public void SimplifyWithin_ReportsTheReductionParts()
        {
            var w = new MeshAlphaWrap(AlphaWrapTests.RandomSoup(7)) { RelativeAlpha = 20, RelativeOffset = 200 };
            Assert.True(w.Compute(), w.Error);
            var phases = new Dictionary<string, long>();
            DMesh3 s = MeshRobustRepair.SimplifyWithin(w.Result, 0.5 * w.UsedOffset, 0.5 * w.UsedOffset, true, () => false, out int subdivisions, phases);
            Assert.NotNull(s);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(s, true));
            foreach (string k in new[] { "reduce", "reduce/setup", "reduce/rounds", "reduce/last", "check", "certify" })
                Assert.True(phases.ContainsKey(k), k);
            Assert.True(phases["reduce/setup"] + phases["reduce/rounds"] + phases["reduce/last"] <= phases["reduce"] + 1);
            // (one serial Reducer run has no partition: no parts)
            var serial = new Dictionary<string, long>();
            Assert.NotNull(MeshRobustRepair.SimplifyWithin(w.Result, 0.5 * w.UsedOffset, 0.5 * w.UsedOffset, true, () => false, out subdivisions,
                MeshRobustRepair.WrapSimplifyMinQuality, true, 0, 0, serial));
            Assert.False(serial.ContainsKey("reduce/rounds"));
        }

        // the split is timing only: the same result, keys and consistent parts when computed twice on one instance (the
        // second run's parts start from its own zero, not from the first run's totals)
        [Fact]
        public void PhaseSplit_Reuse_SameResultAndKeys()
        {
            var w = new MeshAlphaWrap(AlphaWrapTests.RandomSoup(42)) { RelativeAlpha = 60, RelativeOffset = 600 };
            Assert.True(w.Compute(), w.Error);
            DMesh3 first = new DMesh3(w.Result);
            var keys = new HashSet<string>(w.PhaseMilliseconds.Keys);
            Assert.True(w.Compute(), w.Error);
            Assert.True(Same(first, w.Result));
            Assert.Equal(keys, new HashSet<string>(w.PhaseMilliseconds.Keys));
            AssertPartsAddUp(w, Phases.Where(p => w.PhaseMilliseconds.ContainsKey(p)).ToList());
        }
    }
}
