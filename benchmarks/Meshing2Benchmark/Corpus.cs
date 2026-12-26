using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Globalization;
using System.IO;
using System.Linq;

namespace Meshing2Acceptance
{
    /// <summary>
    /// The corpus run: public test inputs of other projects (fetched by corpus/fetch.py at run time, never committed; sources
    /// and licenses in docs/internal/design/MESHING2D_PROVENANCE.md), each meshed by the milestones' candidates and judged by the
    /// oracle. Only statistics are printed. Polygons (earcut, poly2tri) run through M2 and M3, point sets (delaunator)
    /// through M1 and M3; M3 at each angle of --angles; --mode constrained runs M3 in the constrained quality mode.
    /// </summary>
    static class Corpus
    {
        sealed class Item
        {
            public string Name;
            public List<List<double[]>> Rings;   // polygon: first ring outer, the others holes; null for a point set
            public List<double[]> Points;        // point set
        }

        /// <summary> --snapped-area: report the mesh area against the snapped domain (OracleExpect.ReportSnappedArea) </summary>
        static bool SnappedArea;

        public static int Run(string[] args, Func<string[], string, string> arg)
        {
            SnappedArea = args.Contains("--snapped-area");
            string dir = arg(args, "--dir") ?? Path.Combine(RepositoryRoot(), "benchmarks", "Meshing2Benchmark", "corpus", "data");
            if (!Directory.Exists(dir)) {
                Console.WriteLine("no corpus at " + dir + ": run python3 benchmarks/Meshing2Benchmark/corpus/fetch.py first");
                return 2;
            }
            var angles = (arg(args, "--angles") ?? "0,20,25,30").Split(',').Select(s => double.Parse(s, CultureInfo.InvariantCulture)).ToArray();
            string filter = arg(args, "--filter");
            // coarsening of M3 (as in the angles command): --coarsen N rounds, --coarsen-local, --coarsen-threads N (1: serial; default: the library's)
            QualityMesh2Candidate.CoarseningRoundsForBenchmarks = int.Parse(arg(args, "--coarsen") ?? "0", CultureInfo.InvariantCulture);
            QualityMesh2Candidate.CoarseningLocalForBenchmarks = args.Contains("--coarsen-local");
            QualityMesh2Candidate.CoarseningMaxThreadsForBenchmarks = int.Parse(arg(args, "--coarsen-threads") ?? "0", CultureInfo.InvariantCulture);
            // --mode constrained: the M3 runs in the constrained quality mode (lenses, judged as constrained Delaunay)
            string modeArg = arg(args, "--mode");
            if (modeArg != null && modeArg != "constrained") throw new ArgumentException("--mode: only \"constrained\" is known");
            bool constrained = modeArg == "constrained";
            int seconds = int.Parse(arg(args, "--seconds") ?? "120", CultureInfo.InvariantCulture);
            int judgeLimit = int.Parse(arg(args, "--judge-limit") ?? "60000", CultureInfo.InvariantCulture);
            // a filter is a part of the name, or with a trailing $ the end of it (earcut/water-huge$ is not water-huge2)
            bool Matches(string name) => filter == null || (filter.EndsWith("$")
                ? name.EndsWith(filter.Substring(0, filter.Length - 1), StringComparison.OrdinalIgnoreCase)
                : name.IndexOf(filter, StringComparison.OrdinalIgnoreCase) >= 0);
            // --gc: per M3 run, the garbage collector's counters over the coarsening rounds and over the whole run (allocated bytes,
            // collections of generation 0/1/2, pause time and its share of the wall time); measurement only, no library API
            bool gc = args.Contains("--gc");
            if (gc) GcProbe.Install();
            var items = Load(dir).Where(i => Matches(i.Name)).ToList();
            var tally = new SortedDictionary<string, int>(StringComparer.Ordinal);
            void Count(string key) { tally.TryGetValue(key, out int n); tally[key] = n + 1; }
            int bad = 0;
            foreach (var item in items) {
                var runs = new List<(string mode, Milestone m, Mesh2Input input)>();
                var plain = Build(item);
                runs.Add((item.Rings != null ? "M2" : "M1", item.Rings != null ? Milestone.M2 : Milestone.M1, plain));
                foreach (double a in angles) {
                    var q = Build(item);
                    q.MinAngleDeg = a;
                    q.ConstrainedQuality = constrained;
                    runs.Add(("M3@" + a.ToString(CultureInfo.InvariantCulture), Milestone.M3, q));
                }
                foreach (var (mode, m, input) in runs) {
                    if (gc) GcProbe.Reset();
                    string verdict = Judge(CandidateRegistry.For(m), m, input, seconds, judgeLimit, out string detail);
                    if (gc && m == Milestone.M3) Console.WriteLine("GC " + item.Name + " " + mode + " " + GcProbe.Report());
                    Count(mode.Substring(0, 2) + " " + verdict);
                    if (verdict != "ok" && verdict != "unjudged") ++bad;
                    Console.WriteLine(item.Name + " " + mode + ": " + verdict + " | " + detail);
                }
            }
            Console.WriteLine();
            Console.WriteLine("corpus: " + items.Count + " inputs");
            foreach (var pair in tally) Console.WriteLine("  " + pair.Key + ": " + pair.Value);
            return bad == 0 ? 0 : 1;
        }

        /// <summary> every corpus input as an unrefined mesher input (polygons as rings, point sets as points) </summary>
        internal static IEnumerable<(string name, Mesh2Input input)> Inputs(string dir) => Load(dir).Select(i => (i.Name, Build(i)));

        internal static string DefaultDir() => Path.Combine(RepositoryRoot(), "benchmarks", "Meshing2Benchmark", "corpus", "data");

        /// <summary> the polygon inputs as segment sets (ring edges), for the snap-rounding cost measurement (SnapCost) </summary>
        internal static IEnumerable<(string name, List<(double, double, double, double)> segments)> SegmentSets(string dir)
        {
            foreach (var item in Load(dir)) {
                if (item.Rings == null) continue;
                var segs = new List<(double, double, double, double)>();
                foreach (var ring in item.Rings)
                    for (int i = 0; i < ring.Count; ++i) {
                        var a = ring[i]; var b = ring[(i + 1) % ring.Count];
                        if (a[0] != b[0] || a[1] != b[1]) segs.Add((a[0], a[1], b[0], b[1]));
                    }
                if (segs.Count > 0) yield return (item.Name, segs);
            }
        }

        /// <summary> the GC counters at the start and end of the coarsening rounds of a run (<c>--gc</c>) </summary>
        static class GcProbe
        {
            static long wall0, alloc0, pause0, wallSum, allocSum, pauseSum; static int c00, c10, c20, g0, g1, g2;
            static long runWall0, runAlloc0, runPause0; static int r0, r1, r2;
            static readonly Stopwatch clock = Stopwatch.StartNew();
            static bool seen;

            static long AllocatedBytes()
            {
#if NET
                return GC.GetTotalAllocatedBytes(true);
#else
                return 0;
#endif
            }

            static long PauseTicks()
            {
#if NET7_0_OR_GREATER
                return GC.GetTotalPauseDuration().Ticks;
#else
                return 0;
#endif
            }

            internal static void Install()
            {
                g3.QualityMesh2.Refiner.CoarseningBoundaryForBenchmarks = begin => {
                    if (begin) {
                        wall0 = clock.ElapsedTicks; alloc0 = AllocatedBytes(); pause0 = PauseTicks();
                        c00 = GC.CollectionCount(0); c10 = GC.CollectionCount(1); c20 = GC.CollectionCount(2); seen = true;
                    } else {
                        wallSum += clock.ElapsedTicks - wall0; allocSum += AllocatedBytes() - alloc0; pauseSum += PauseTicks() - pause0;
                        g0 += GC.CollectionCount(0) - c00; g1 += GC.CollectionCount(1) - c10; g2 += GC.CollectionCount(2) - c20;
                    }
                };
            }

            internal static void Reset()
            {
                wallSum = allocSum = pauseSum = 0; g0 = g1 = g2 = 0; seen = false;
                runWall0 = clock.ElapsedTicks; runAlloc0 = AllocatedBytes(); runPause0 = PauseTicks();
                r0 = GC.CollectionCount(0); r1 = GC.CollectionCount(1); r2 = GC.CollectionCount(2);
            }

            static double Ms(long ticks) => ticks * 1000.0 / Stopwatch.Frequency;

            internal static string Report()
            {
                double runWall = Ms(clock.ElapsedTicks - runWall0), runPause = new TimeSpan(PauseTicks() - runPause0).TotalMilliseconds;
                string F(double d) => d.ToString("F1", CultureInfo.InvariantCulture);
                string coarsen = seen
                    ? "coarsening: wall " + F(Ms(wallSum)) + " ms, allocated " + F(allocSum / 1048576.0) + " MiB, gc " + g0 + "/" + g1 + "/" + g2
                        + ", pause " + F(new TimeSpan(pauseSum).TotalMilliseconds) + " ms (" + F(100.0 * new TimeSpan(pauseSum).TotalMilliseconds / Math.Max(1e-9, Ms(wallSum))) + " % of wall)"
                    : "coarsening: none";
                return coarsen + " | whole run (with oracle): wall " + F(runWall) + " ms, allocated " + F((AllocatedBytes() - runAlloc0) / 1048576.0) + " MiB, gc "
                    + (GC.CollectionCount(0) - r0) + "/" + (GC.CollectionCount(1) - r1) + "/" + (GC.CollectionCount(2) - r2) + ", pause " + F(runPause) + " ms ("
                    + F(100.0 * runPause / Math.Max(1e-9, runWall)) + " % of wall); gc mode: " + (System.Runtime.GCSettings.IsServerGC ? "server" : "workstation") + (System.Runtime.GCSettings.LatencyMode.ToString() != "" ? ", " + System.Runtime.GCSettings.LatencyMode : "");
            }
        }

        static string Judge(IMeshing2Candidate candidate, Milestone m, Mesh2Input input, int seconds, int judgeLimit, out string detail)
        {
            Mesh2Output output = null; Exception error = null;
            var sw = Stopwatch.StartNew();
            var thread = new System.Threading.Thread(() => { try { MeshCommand.ApplyRefinementVariant(); output = candidate.Run(input); } catch (Exception e) { error = e; } }, 256 << 20);
            thread.IsBackground = true;
            thread.Start();
            if (!thread.Join(seconds * 1000)) { detail = "after " + seconds + " s"; return "TIMEOUT"; }
            double ms = sw.Elapsed.TotalMilliseconds;
            if (error != null) { detail = error.GetType().Name + ": " + error.Message; return error is ArgumentException ? "rejected" : "THREW"; }
            string size = input.Count + " points, " + output.VX.Length + " vertices, " + output.Triangles.Length + " triangles, "
                + ms.ToString("F0", CultureInfo.InvariantCulture) + " ms" + (output.SteinerLimitReached ? ", Steiner limit" : "");
            if (output.Status == Mesh2Status.Failed) { detail = output.FailureKind + "; " + size; return "FAILED"; }
            if (output.VX.Length > judgeLimit) { detail = size + " (above --judge-limit)"; return "unjudged"; }
            var report = Oracle.Check(input, output, new OracleExpect { Milestone = m, ReportSnappedArea = SnappedArea });
            string text = report.ToString();
            if (report.ExcusedSummary() != "") size += ", " + report.ExcusedSummary();
            detail = size + (report.Ok ? "" : "; " + (text.Length > 300 ? text.Substring(0, 300) : text));
            return report.Ok ? "ok" : "VIOLATION " + string.Join(",", report.Violations.Select(v => v.Kind.ToString()).Distinct());
        }

        static Mesh2Input Build(Item item)
        {
            var x = new List<double>(); var y = new List<double>();
            var input = new Mesh2Input();
            if (item.Rings == null) {
                foreach (var p in item.Points) { x.Add(p[0]); y.Add(p[1]); }
            } else {
                for (int r = 0; r < item.Rings.Count; ++r) {
                    var ids = new List<int>();
                    foreach (var p in item.Rings[r]) { ids.Add(x.Count); x.Add(p[0]); y.Add(p[1]); }
                    if (ids.Count >= 3) input.Rings.Add(new RingInput(ids.ToArray(), r > 0));
                }
            }
            input.X = x.ToArray(); input.Y = y.ToArray();
            return input;
        }

        static IEnumerable<Item> Load(string dir)
        {
            foreach (var f in Files(dir, "earcut", "*.json")) {
                var rings = ((List<object>)Parse(File.ReadAllText(f))).Select(r => ((List<object>)r).Select(Pair).ToList()).ToList();
                yield return new Item { Name = "earcut/" + Path.GetFileNameWithoutExtension(f), Rings = rings };
            }
            foreach (var f in Files(dir, "delaunator", "*.json")) {
                var points = ((List<object>)Parse(File.ReadAllText(f))).Select(Pair).ToList();
                yield return new Item { Name = "delaunator/" + Path.GetFileNameWithoutExtension(f), Points = points };
            }
            foreach (var f in Files(dir, "poly2tri", "*.dat")) {
                var ring = File.ReadAllLines(f).Select(l => l.Split(new[] { ' ', '\t', ',' }, StringSplitOptions.RemoveEmptyEntries))
                    .Where(t => t.Length >= 2).Select(t => new[] { double.Parse(t[0], CultureInfo.InvariantCulture), double.Parse(t[1], CultureInfo.InvariantCulture) }).ToList();
                yield return new Item { Name = "poly2tri/" + Path.GetFileNameWithoutExtension(f), Rings = new List<List<double[]>> { ring } };
            }
        }

        static IEnumerable<string> Files(string dir, string sub, string pattern)
        {
            string d = Path.Combine(dir, sub);
            return Directory.Exists(d) ? Directory.GetFiles(d, pattern).OrderBy(s => s, StringComparer.Ordinal) : Enumerable.Empty<string>();
        }

        static double[] Pair(object o)
        {
            var l = (List<object>)o;
            return new[] { (double)l[0], (double)l[1] };
        }

        /// <summary> nested JSON arrays of numbers (the fixtures' only content), doubles parsed correctly rounded </summary>
        static object Parse(string s)
        {
            int i = 0;
            var v = Value(s, ref i);
            Skip(s, ref i);
            if (i != s.Length) throw new FormatException("trailing text at " + i);
            return v;
        }

        static void Skip(string s, ref int i) { while (i < s.Length && char.IsWhiteSpace(s[i])) ++i; }

        static object Value(string s, ref int i)
        {
            Skip(s, ref i);
            if (s[i] == '[') {
                var list = new List<object>();
                ++i; Skip(s, ref i);
                if (s[i] == ']') { ++i; return list; }
                while (true) {
                    list.Add(Value(s, ref i));
                    Skip(s, ref i);
                    if (s[i] == ',') { ++i; continue; }
                    if (s[i] == ']') { ++i; return list; }
                    throw new FormatException("expected , or ] at " + i);
                }
            }
            int start = i;
            while (i < s.Length && "+-.0123456789eE".IndexOf(s[i]) >= 0) ++i;
            if (start == i) throw new FormatException("unexpected character at " + i);
            return double.Parse(s.Substring(start, i - start), NumberStyles.Float, CultureInfo.InvariantCulture);
        }

        static string RepositoryRoot()
        {
            for (var dir = new DirectoryInfo(Directory.GetCurrentDirectory()); dir != null; dir = dir.Parent)
                if (File.Exists(Path.Combine(dir.FullName, "geometry3Sharp_netstandard.csproj"))) return dir.FullName;
            throw new InvalidOperationException("run this inside the repository");
        }
    }
}
