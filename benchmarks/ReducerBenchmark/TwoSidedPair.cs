// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
// Reducer.MaxDeviationTwoSided as a default (#4493): each model is reduced to 50 % and 10 % with MaxDeviation at 0.1, 0.5 and 2 % of
// its bounding-box diagonal (PreventSelfIntersections on), one-sided (A) and two-sided (B). Both directions are measured with
// MeshHausdorffDistance, in units of the limit. Time is the median of 3 runs (1 above 2 s); peak is the growth of the peak
// resident set during one reduction (Linux only, else -1). One "ROW," line per model and setting.
//
//   dotnet run -c Release --project benchmarks/ReducerBenchmark -- pair <folder of mesh files>   (and pair-large <n>: a rough block)
using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Globalization;
using System.IO;
using System.Linq;
using g3;
using gs;

static class TwoSidedPair
{
    const double BudgetSeconds = 24 * 60;

    static long Status(string key)
    {
        if (!OperatingSystem.IsLinux()) return -1;
        string line = File.ReadLines("/proc/self/status").First(l => l.StartsWith(key, StringComparison.Ordinal));
        return long.Parse(line.Split(' ', StringSplitOptions.RemoveEmptyEntries)[1], CultureInfo.InvariantCulture);
    }

    static (DMesh3 mesh, double seconds, double peakMB) Reduce(DMesh3 input, int target, double limit, bool two)
    {
        var times = new List<double>(); DMesh3 result = null; double peak = -1;
        for (int k = 0; k < 3; ++k) {
            var m = new DMesh3(input, true);
            long before = -1;
            if (k == 0 && OperatingSystem.IsLinux()) {
                GC.Collect(2, GCCollectionMode.Aggressive, true, true);
                File.WriteAllText("/proc/self/clear_refs", "5");      // resets VmHWM to the current VmRSS
                before = Status("VmRSS:");
            }
            var sw = Stopwatch.StartNew();
            new Reducer(m) { PreventSelfIntersections = true, MaxDeviation = limit, MaxDeviationTwoSided = two }.ReduceToTriangleCount(target);
            times.Add(sw.Elapsed.TotalSeconds);
            if (before >= 0) peak = Math.Max(0, Status("VmHWM:") - before) / 1024.0;
            result = m;
            if (times[0] > 2) break;
        }
        times.Sort();
        return (result, times[times.Count / 2], peak);
    }

    static (double lower, double upper) Distance(DMesh3 from, DMesh3 to, double limit)
    {
        var h = new MeshHausdorffDistance(from, to) { Symmetric = false, Tolerance = 0.01 * limit, MaxSubdivisions = 2000000 };
        h.Compute();
        return (h.LowerBound / limit, h.UpperBound / limit);
    }

    static string F(double v) => v.ToString("0.####", CultureInfo.InvariantCulture);

    // prints the rows of one model; returns the worst (lower bound of A input->result, lower bound of B in either direction)
    static (double a, double b) Model(string name, DMesh3 input, double[] limits, int[] divisors)
    {
        double diag = input.CachedBounds.DiagonalLength, worstA = 0, worstB = 0;
        foreach (double rel in limits)
            foreach (int div in divisors) {
                int target = Math.Max(4, input.TriangleCount / div);
                string row = $"ROW,{name},{input.TriangleCount},{F(rel)},{div}";
                foreach (bool two in new[] { false, true }) {
                    var (m, s, peak) = Reduce(input, target, rel * diag, two);
                    var back = Distance(input, m, rel * diag);      // input -> result: the direction the option adds
                    var forth = Distance(m, input, rel * diag);
                    row += $",{m.TriangleCount},{F(s)},{F(peak)},{F(back.lower)},{F(back.upper)},{F(forth.lower)},{F(forth.upper)}";
                    if (two) worstB = Math.Max(worstB, Math.Max(back.lower, forth.lower));
                    else worstA = Math.Max(worstA, back.lower);
                }
                Console.WriteLine(row);
            }
        return (worstA, worstB);
    }

    static void Header() => Console.WriteLine("ROW,model,triangles,limit/diag,divisor,"
        + string.Join(",", new[] { "A", "B" }.Select(a => $"{a}_tris,{a}_s,{a}_peakMB,{a}_inLo,{a}_inUp,{a}_outLo,{a}_outUp")));

    static void Canary(DMesh3 terrain)
    {
        // the terrain of the "twosided" table, reduced as far as the checks allow: one side only leaves it farther than the limit (1.17)
        var (a, b) = Model("canary", terrain, new[] { 0.001 }, new[] { int.MaxValue });
        Console.WriteLine($"{(a > 1.05 && b <= 1.001 ? "CANARY PASS" : "CANARY FAIL")} one-sided {F(a)}, two-sided {F(b)} limits away");
    }

    internal static void Run(DMesh3 canary, string folder)
    {
        var clock = Stopwatch.StartNew();
        Console.WriteLine($"processors: {Environment.ProcessorCount}");
        Header();
        Canary(canary);
        string[] files = Directory.GetFiles(folder).OrderBy(f => f, StringComparer.Ordinal).ToArray();
        int passed = 0, late = 0;
        foreach (string f in files) {
            if (clock.Elapsed.TotalSeconds > BudgetSeconds) { late++; continue; }
            try {
                DMesh3 input = StandardMeshReader.ReadMergedMesh(f);
                Model(Path.GetFileNameWithoutExtension(f), input, new[] { 0.001, 0.005, 0.02 }, new[] { 2, 10 });
                passed++;
            } catch (Exception e) {
                Console.WriteLine($"FAILED {Path.GetFileNameWithoutExtension(f)}: {e.GetType().Name} {e.Message}");
            }
        }
        Console.WriteLine($"not run for time: {late}");
        Console.WriteLine($"REAL-DATA SUMMARY: cases={files.Length} passed={passed}");
    }

    // rough ground with walls, procedural: n = 352 gives 252,032 triangles, n = 443 about 398,000 (the folder argument is not read)
    internal static void RunLarge(DMesh3 canary, int n)
    {
        Console.WriteLine($"processors: {Environment.ProcessorCount}");
        Header();
        Canary(canary);
        Model($"rough_block_{n}", TwoSided.RoughBlock(n, 1), new[] { 0.001, 0.005, 0.02 }, new[] { 2, 10 });
        Console.WriteLine("REAL-DATA SUMMARY: cases=1 passed=1 (one procedural block; the fetched sample is not used)");
    }
}
