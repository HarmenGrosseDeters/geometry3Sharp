using System;
using System.Collections.Generic;
using System.Linq;
using System.Text;
using g3;
using gs;

namespace LigniteDesktop
{
    /// <summary> One exact boolean call of the demo. </summary>
    public sealed class BooleanHealthEntry
    {
        /// <summary> where the call came from, e.g. "seam-block" </summary>
        public string Source = "";
        /// <summary> the shape of the cut, e.g. "pit-void" (seam block), "sector", "batter", "ramp" (excavator cuts) </summary>
        public string CutType = "";
        public string Operation = "";
        public string Status = "";
        public bool Succeeded;
        public bool RoundingClean;
        /// <summary> MeshRobustRepair.NotCleanReason of the result; empty when clean </summary>
        public string NotCleanReason = "";
        public double Ms;
        public int TrianglesA, TrianglesB, TrianglesResult;
        public double VolumeA, VolumeResult;
        /// <summary> volume of A that the cut took away (A - result) </summary>
        public double RemovedVolumeM3 => VolumeA - VolumeResult;
        /// <summary> the volume the cut should have removed, when the caller knows it independently; otherwise NaN </summary>
        public double ExpectedRemovedM3 = double.NaN;
        public double ExpectedErrorRelative => double.IsNaN(ExpectedRemovedM3) || Math.Abs(ExpectedRemovedM3) < 1e-9 ? double.NaN : (RemovedVolumeM3 - ExpectedRemovedM3) / ExpectedRemovedM3;
        public bool Clean => Succeeded && RoundingClean && NotCleanReason.Length == 0;
    }

    /// <summary>
    /// Health record of the exact booleans in a demo run: clean, refused or not clean (with the reason), time per call,
    /// triangle counts, removed against expected volume, and which cut types were seen. A recorder is attached with <see cref="Current"/>
    /// (null = nothing is recorded and nothing is measured); the seam block model feeds it, and any other boolean path calls <see cref="Record"/> the same way.
    /// </summary>
    public sealed class BooleanHealthLog
    {
        readonly List<BooleanHealthEntry> _entries = new List<BooleanHealthEntry>();
        readonly object _lock = new object();

        [ThreadStatic] static BooleanHealthLog _current;
        /// <summary> The recorder of the calling thread, or null. </summary>
        public static BooleanHealthLog Current { get => _current; set => _current = value; }

        public IReadOnlyList<BooleanHealthEntry> Entries { get { lock (_lock) return _entries.ToArray(); } }

        public void Record(BooleanHealthEntry e)
        {
            if (e == null) throw new ArgumentNullException(nameof(e));
            lock (_lock) _entries.Add(e);
        }

        /// <summary>
        /// Runs the boolean and records it. The caller keeps the result; <paramref name="expectedRemovedM3"/> is the volume of A that the cut should remove, if known.
        /// </summary>
        public static DMesh3 Run(BooleanHealthLog log, string source, string cutType, DMesh3 a, DMesh3 b, ExactMeshBoolean.Operations op, double expectedRemovedM3,
            out ExactMeshBoolean boolean, out BooleanHealthEntry entry)
        {
            var sw = System.Diagnostics.Stopwatch.StartNew();
            boolean = new ExactMeshBoolean(a, b, op) { SafeRounding = true };
            bool ok = boolean.Compute();
            sw.Stop();
            entry = null;
            if (log != null) {
                entry = new BooleanHealthEntry {
                    Source = source, CutType = cutType, Operation = op.ToString(), Status = boolean.Status.ToString(),
                    Succeeded = ok && boolean.Result != null, RoundingClean = boolean.RoundingClean, Ms = sw.Elapsed.TotalMilliseconds,
                    TrianglesA = a.TriangleCount, TrianglesB = b.TriangleCount, ExpectedRemovedM3 = expectedRemovedM3
                };
                if (entry.Succeeded) {
                    entry.TrianglesResult = boolean.Result.TriangleCount;
                    entry.NotCleanReason = MeshRobustRepair.NotCleanReason(boolean.Result, true) ?? "";
                    entry.VolumeA = SignedVolume(a); entry.VolumeResult = SignedVolume(boolean.Result);
                }
                log.Record(entry);
            }
            return ok ? boolean.Result : null;
        }

        public static double SignedVolume(DMesh3 mesh)
        {
            double v = 0.0;
            foreach (int tid in mesh.TriangleIndices()) {
                Index3i t = mesh.GetTriangle(tid);
                v += mesh.GetVertex(t.a).Cross(mesh.GetVertex(t.b)).Dot(mesh.GetVertex(t.c)) / 6.0;
            }
            return Math.Abs(v);
        }

        public sealed class Summary
        {
            public int Calls, Clean, Refused, NotClean;
            public double MedianMs, P95Ms, MaxMs;
            public int MaxTrianglesResult;
            public double MedianTrianglesResult;
            public int ExpectedChecked;
            public double MaxAbsExpectedErrorRelative;
            public List<(string cutType, int calls)> CutTypes = new List<(string, int)>();
            public List<(string reason, int count)> NotCleanReasons = new List<(string, int)>();
            public override string ToString()
            {
                var sb = new StringBuilder();
                sb.Append($"{Calls} calls: {Clean} clean, {Refused} refused, {NotClean} not clean; ms median {MedianMs:F1} p95 {P95Ms:F1} max {MaxMs:F1}; result triangles median {MedianTrianglesResult:F0} max {MaxTrianglesResult}");
                if (ExpectedChecked > 0) sb.Append($"; removed vs expected volume: {ExpectedChecked} checked, max relative error {MaxAbsExpectedErrorRelative:E2}");
                sb.Append("; cut types: ").Append(CutTypes.Count == 0 ? "none" : string.Join(", ", CutTypes.Select(c => $"{c.cutType} x{c.calls}")));
                if (NotCleanReasons.Count > 0) sb.Append("; not clean reasons: ").Append(string.Join(" | ", NotCleanReasons.Select(r => $"{r.reason} x{r.count}")));
                return sb.ToString();
            }
        }

        public Summary Summarize()
        {
            var es = Entries;
            var s = new Summary { Calls = es.Count };
            if (es.Count == 0) return s;
            s.Refused = es.Count(e => !e.Succeeded);
            s.Clean = es.Count(e => e.Clean);
            s.NotClean = es.Count - s.Refused - s.Clean;
            var ms = es.Select(e => e.Ms).OrderBy(x => x).ToArray();
            s.MedianMs = Percentile(ms, 0.5); s.P95Ms = Percentile(ms, 0.95); s.MaxMs = ms[ms.Length - 1];
            var tr = es.Where(e => e.Succeeded).Select(e => (double)e.TrianglesResult).OrderBy(x => x).ToArray();
            if (tr.Length > 0) { s.MedianTrianglesResult = Percentile(tr, 0.5); s.MaxTrianglesResult = (int)tr[tr.Length - 1]; }
            foreach (var e in es) {
                double r = e.ExpectedErrorRelative;
                if (!double.IsNaN(r) && e.Succeeded) { ++s.ExpectedChecked; s.MaxAbsExpectedErrorRelative = Math.Max(s.MaxAbsExpectedErrorRelative, Math.Abs(r)); }
            }
            s.CutTypes = es.GroupBy(e => e.CutType, StringComparer.Ordinal).OrderBy(g => g.Key, StringComparer.Ordinal).Select(g => (g.Key, g.Count())).ToList();
            s.NotCleanReasons = es.Where(e => e.Succeeded && e.NotCleanReason.Length > 0).GroupBy(e => e.NotCleanReason, StringComparer.Ordinal)
                .OrderByDescending(g => g.Count()).ThenBy(g => g.Key, StringComparer.Ordinal).Select(g => (g.Key, g.Count())).ToList();
            return s;
        }

        /// <summary> Nearest-rank percentile of an ascending array. </summary>
        static double Percentile(double[] sorted, double p)
        {
            int i = (int)Math.Ceiling(p * sorted.Length) - 1;
            return sorted[Math.Clamp(i, 0, sorted.Length - 1)];
        }
    }
}
