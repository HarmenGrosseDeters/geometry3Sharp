using System;
using System.Collections.Generic;
using System.Linq;
using g3;

// The old side of the rounding's evaluations from the maintained partner lists (#1630) against the old loop
// (MeshRoundingRepair.NoPartnerListsOnThisThread), in one process, alternating, on the capped cylinder with its 2-ulp shift
// (the fan caps of #1630) and on non-fan cases: a bumpy blob and its 2-ulp shift, and two bumpy blobs that cross. The mode
// fails if the results, the evaluations or the pair tests differ.
//   dotnet run --project benchmarks/BooleanComparison -c Release -- rounding-ab [slices,...] [reps]
// With --single [slices,...] [reps]: the default path only (each case once untimed, then reps timed runs), one line per case
// ("CASE <name>|<rounding ms, min>|<hash>|<evaluations>|<pair tests>"), to be compared across builds run in turn (eg the PR
// against its base, by a script that alternates the two processes)
static class RoundingAB
{
    // the next double above a positive x, by its bits (Math.BitIncrement is not in net48)
    static double NextUp(double x) => BitConverter.Int64BitsToDouble(BitConverter.DoubleToInt64Bits(x) + 1);

    static DMesh3 Blob(Vector3d c, int edgeVertices)
    {
        DMesh3 m = new Sphere3Generator_NormalizedCube() { EdgeVertices = edgeVertices, Radius = 1 }.Generate().MakeDMesh();
        foreach (int v in m.VertexIndices()) {
            Vector3d p = m.GetVertex(v).Normalized;
            double s = 1 + 0.2 * Math.Sin(5 * p.x + 0.3) * Math.Sin(6 * p.y + 0.7) * Math.Sin(7 * p.z + 1.1);
            m.SetVertex(v, c + p * s);
        }
        return m;
    }

    static DMesh3 ShiftX(DMesh3 a, Func<double, double> step)
    {
        var b = new DMesh3(a);
        foreach (int vid in b.VertexIndices()) {
            Vector3d v = b.GetVertex(vid);
            v.x += step(v.x);
            b.SetVertex(vid, v);
        }
        return b;
    }

    static DMesh3[] Cylinder(int slices)
    {
        var a = new CappedCylinderGenerator { BaseRadius = 0.5f, TopRadius = 0.5f, Height = 1, Slices = slices }.Generate().MakeDMesh();
        double maxAbs = a.Vertices().Max(v => Math.Abs(v.x));
        double step = 2 * (NextUp(maxAbs) - maxAbs);
        return new[] { a, ShiftX(a, x => step) };
    }

    static string Hash(DMesh3 m)
    {
        ulong h = 1469598103934665603UL;
        void Mix(long v) { h = (h ^ (ulong)v) * 1099511628211UL; }
        foreach (int v in m.VertexIndices()) {
            Vector3d p = m.GetVertex(v);
            Mix(v); Mix(BitConverter.DoubleToInt64Bits(p.x)); Mix(BitConverter.DoubleToInt64Bits(p.y)); Mix(BitConverter.DoubleToInt64Bits(p.z));
        }
        foreach (int t in m.TriangleIndices()) {
            Index3i x = m.GetTriangle(t);
            Mix(t); Mix(x.a); Mix(x.b); Mix(x.c);
        }
        return h.ToString("X16");
    }

    static List<(string name, DMesh3 a, DMesh3 b)> Cases(int[] slices)
    {
        var cases = new List<(string name, DMesh3 a, DMesh3 b)>();
        foreach (int n in slices) {
            DMesh3[] c = Cylinder(n);
            cases.Add(($"cylinder {n}, 2-ulp shift", c[0], c[1]));
        }
        DMesh3 blob = Blob(Vector3d.Zero, 48);
        cases.Add(("blob 48, 2-ulp shift", blob, ShiftX(blob, x => 2 * (NextUp(Math.Abs(x) + 1) - (Math.Abs(x) + 1)))));
        cases.Add(("two blobs 64 that cross", Blob(Vector3d.Zero, 64), Blob(new Vector3d(0.7, 0.1, 0.05), 64)));
        return cases;
    }

    static int Single(string[] args)
    {
        int[] slices = args.Length > 0 ? args[0].Split(',').Select(int.Parse).ToArray() : new[] { 240, 480, 960, 1920 };
        int reps = args.Length > 1 ? int.Parse(args[1]) : 1;
        foreach (var (name, a, b) in Cases(slices)) {
            long best = long.MaxValue;
            string hash = null;
            long evals = 0, tests = 0;
            for (int r = -1; r < reps; ++r) {
                var op = new ExactMeshBoolean(a, b, ExactMeshBoolean.Operations.Union);
                if (op.Compute() == false) { Console.WriteLine($"{name}: failed: {op.Error}"); return 1; }
                long ms;
                op.PhaseMilliseconds.TryGetValue("rounding", out ms);
                if (r >= 0)
                    best = Math.Min(best, ms);
                hash = Hash(op.Result); evals = op.Rounding.Evaluations; tests = op.Rounding.PairTests;
            }
            Console.WriteLine($"CASE {name}|{best}|{hash}|{evals}|{tests}");
        }
        return 0;
    }

    public static int Run(string[] args)
    {
        if (args.Length > 0 && args[0] == "--single")
            return Single(args.Skip(1).ToArray());
        int[] slices = args.Length > 0 ? args[0].Split(',').Select(int.Parse).ToArray() : new[] { 240, 480, 960, 1920 };
        int reps = args.Length > 1 ? int.Parse(args[1]) : 5;
        var cases = Cases(slices);
        Console.WriteLine($"| case | result triangles | evaluations | pair tests | old loop: rounding ms (min of {reps}) | partner lists: rounding ms (min of {reps}) | total ms (old / lists) |");
        Console.WriteLine("|---|---:|---:|---:|---:|---:|---:|");
        int failed = 0;
        foreach (var (name, a, b) in cases) {
            long[] best = { long.MaxValue, long.MaxValue }, bestTotal = { long.MaxValue, long.MaxValue };
            string[] hash = new string[2];
            long[] evals = new long[2], tests = new long[2];
            int tris = 0;
            for (int r = 0; r < reps; ++r)
                for (int k = 0; k < 2; ++k) {
                    MeshRoundingRepair.NoPartnerListsOnThisThread = k == 0;
                    var op = new ExactMeshBoolean(a, b, ExactMeshBoolean.Operations.Union);
                    var sw = System.Diagnostics.Stopwatch.StartNew();
                    bool ok = op.Compute();
                    long total = sw.ElapsedMilliseconds;
                    MeshRoundingRepair.NoPartnerListsOnThisThread = false;
                    if (ok == false) { Console.WriteLine($"{name}: failed: {op.Error}"); return 1; }
                    long ms;
                    op.PhaseMilliseconds.TryGetValue("rounding", out ms);
                    best[k] = Math.Min(best[k], ms);
                    bestTotal[k] = Math.Min(bestTotal[k], total);
                    hash[k] = Hash(op.Result); evals[k] = op.Rounding.Evaluations; tests[k] = op.Rounding.PairTests;
                    tris = op.Result.TriangleCount;
                }
            if (hash[0] != hash[1] || evals[0] != evals[1] || tests[0] != tests[1]) {
                Console.WriteLine($"{name}: DIFFERENT (hash {hash[0]} / {hash[1]}, evaluations {evals[0]} / {evals[1]}, pair tests {tests[0]} / {tests[1]})");
                failed++;
            }
            Console.WriteLine($"| {name} | {tris} | {evals[1]} | {tests[1]} | {best[0]} | {best[1]} | {bestTotal[0]} / {bestTotal[1]} |");
        }
        return failed == 0 ? 0 : 1;
    }
}
