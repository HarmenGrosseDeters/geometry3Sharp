using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Globalization;
using System.Linq;
using System.Text;

namespace LigniteDesktop
{
    /// <summary>
    /// Lightweight, zero-overhead-when-disabled per-job timing census for the simulation thread.
    /// Set <see cref="Active"/> to an instance before a benchmark or live trace run to record every
    /// simulation sub-job's frequency and duration (with focus on jobs exceeding 16 ms).
    /// </summary>
    public sealed class SimPerfCensus
    {
        public static SimPerfCensus Active { get; set; }

        readonly object _lock = new object();
        readonly Dictionary<string, List<double>> _samples = new Dictionary<string, List<double>>(StringComparer.Ordinal);
        public double ThresholdMs { get; set; } = 16.0;

        public readonly struct Scope : IDisposable
        {
            readonly SimPerfCensus _census;
            readonly string _name;
            readonly long _startTicks;

            internal Scope(SimPerfCensus census, string name)
            {
                _census = census;
                _name = name;
                _startTicks = Stopwatch.GetTimestamp();
            }

            public void Dispose()
            {
                if (_census == null) return;
                double ms = (Stopwatch.GetTimestamp() - _startTicks) * 1000.0 / Stopwatch.Frequency;
                _census.Record(_name, ms);
            }
        }

        public static Scope Measure(string name)
        {
            var c = Active;
            return c != null ? new Scope(c, name) : default;
        }

        public void Record(string name, double ms)
        {
            lock (_lock) {
                if (!_samples.TryGetValue(name, out var list))
                    _samples[name] = list = new List<double>();
                list.Add(ms);
            }
        }

        public readonly struct JobStats
        {
            public string Name { get; }
            public int Calls { get; }
            public int Over16Ms { get; }
            public int Over50Ms { get; }
            public double P50Ms { get; }
            public double P95Ms { get; }
            public double MaxMs { get; }
            public double TotalMs { get; }

            public JobStats(string name, int calls, int over16, int over50, double p50, double p95, double max, double total)
            {
                Name = name; Calls = calls; Over16Ms = over16; Over50Ms = over50;
                P50Ms = p50; P95Ms = p95; MaxMs = max; TotalMs = total;
            }
        }

        public List<JobStats> Summarize()
        {
            var result = new List<JobStats>();
            lock (_lock) {
                foreach (var kv in _samples) {
                    var arr = kv.Value.ToArray();
                    if (arr.Length == 0) continue;
                    Array.Sort(arr);
                    int over16 = 0, over50 = 0;
                    double total = 0;
                    for (int i = 0; i < arr.Length; ++i) {
                        double v = arr[i];
                        total += v;
                        if (v >= ThresholdMs) over16++;
                        if (v >= 50.0) over50++;
                    }
                    double p50 = arr[arr.Length / 2];
                    double p95 = arr[Math.Min(arr.Length - 1, (int)(arr.Length * 0.95))];
                    double max = arr[arr.Length - 1];
                    result.Add(new JobStats(kv.Key, arr.Length, over16, over50, p50, p95, max, total));
                }
            }
            return result.OrderByDescending(s => s.MaxMs).ThenByDescending(s => s.TotalMs).ToList();
        }

        public string FormatMarkdown(double simHours, double wallSeconds)
        {
            var stats = Summarize();
            var sb = new StringBuilder();
            var inv = CultureInfo.InvariantCulture;
            sb.AppendLine(string.Format(inv, "## Sim-Thread Perf Census ({0:F2} h sim, {1:F1} s wall)", simHours, wallSeconds));
            sb.AppendLine();
            sb.AppendLine("| Job | Calls | >= 16 ms | >= 50 ms | Freq (>=16ms / sim h) | p50 (ms) | p95 (ms) | max (ms) | total (ms) |");
            sb.AppendLine("|---|---:|---:|---:|---:|---:|---:|---:|---:|");
            foreach (var s in stats) {
                double freqH = simHours > 1e-6 ? s.Over16Ms / simHours : 0.0;
                sb.AppendLine(string.Format(inv,
                    "| `{0}` | {1} | {2} | {3} | {4:F1} | {5:F2} | {6:F2} | {7:F2} | {8:F1} |",
                    s.Name, s.Calls, s.Over16Ms, s.Over50Ms, freqH, s.P50Ms, s.P95Ms, s.MaxMs, s.TotalMs));
            }
            return sb.ToString();
        }
    }
}
