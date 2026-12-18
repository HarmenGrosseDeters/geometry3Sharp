using System;
using g3;
using LigniteDesktop;
using Xunit;
using Xunit.Abstractions;
namespace geometry3Sharp.Tests
{
    public class ScratchSeamProbe
    {
        readonly ITestOutputHelper _out;
        public ScratchSeamProbe(ITestOutputHelper o) { _out = o; }
        [Fact]
        public void Sweep()
        {
            var cnt = new System.Collections.Generic.Dictionary<string, int>();
            var sw = new System.IO.StringWriter(); var oldOut = Console.Out; Console.SetOut(sw);
            try {
            foreach (ulong seed in new ulong[] { 20261001, 20261002, 20261003, 20261217, 20261218, 20261219 }) {
                var w = LigniteCutFuzzTests.World();
                int idx = -1;
                foreach (var c in LigniteCutFuzz.Sequence(CutClass.Seam, seed, 24, w)) {
                    ++idx;
                    var verdict = LigniteCutOracle.Run(w.Store, w.FA.Apply(c));
                    var r = verdict.Record;
                    string k = r == null ? "norecord" : r.Refused ? "refused" : !r.FellBack ? "exact" : (r.Reason.StartsWith("seam mismatch") ? "seam mismatch" : r.Reason.Contains("crossing pairs") ? "crossing pairs after the rounding" : "other: " + r.Reason);
                    if (r != null && r.FellBack) k += $" (crossings={r.RoundingCrossings}, edits={r.RepairEdits})";
                    cnt[k] = cnt.TryGetValue(k, out int n) ? n + 1 : 1;
                    foreach (var ln in sw.ToString().Split('\n')) if (ln.StartsWith("PK ")) _out.WriteLine($"seed={seed} index={idx} " + ln.Trim());
                    sw.GetStringBuilder().Clear();
                    if (r != null && r.FellBack) _out.WriteLine($"cutline: seed={seed} index={idx} kind={(r.Reason.StartsWith("seam mismatch") ? "seam-mismatch" : "crossing-pairs")} crossings={r.RoundingCrossings} edits={r.RepairEdits} seamMismatches={r.SeamMismatches} reason='{r.Reason}' cut={c}");
                }
            }
            } finally { Console.SetOut(oldOut); }
            foreach (var kv in cnt) _out.WriteLine("sweep: " + kv.Value + " x " + kv.Key);
        }
        [Fact]
        public void Probe()
        {
            var w = LigniteCutFuzzTests.World();
            double v = 22 * 16 + 0.5;
            foreach (double dx in new[] { 0.0, 1e-9, 1e-6, 1e-3 }) {
                var w2 = LigniteCutFuzzTests.World();
                var c = w2.FA.Apply(new LigniteCut("seam-face", 20 * 16 + 0.75 + dx, v, Math.PI / 2, Math.PI / 2, Math.PI / 2, 3, 20, LigniteCutFuzz.GroundAt(w2, 20 * 16 + 0.75, v) - 4, 10, 1.0));
                var verdict = LigniteCutOracle.Run(w2.Store, c);
                var r = verdict.Record;
                _out.WriteLine($"dx={dx}: mode={r?.UsedMode} fellBack={r?.FellBack} reason='{r?.Reason}' seamMismatches={r?.SeamMismatches} chunksChanged={r?.ChunksChanged} crossings={r?.RoundingCrossings} edits={r?.RepairEdits} seamSnaps={r?.SeamSnaps} seamSplits={r?.SeamSplits}");
            }
        }
    }
}
