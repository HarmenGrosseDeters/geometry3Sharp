// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
// Mode "targetcount": before/after benchmark for MeshTetrahedralization.TargetTetCount (P3-C)
// across procedural shapes and targets (default 5000, 20000, 80000), warmed up with median of 3 runs.
//
//   dotnet run -c Release --project benchmarks/TetMeshBenchmark -- targetcount [target ...]
using System;
using System.Diagnostics;
using System.Globalization;
using System.Linq;
using g3;
using gs;

static class TargetCountProbe
{
    static readonly CultureInfo Inv = CultureInfo.InvariantCulture;

    static DMesh3 Torus(int major, int minor, double R, double r)
    {
        var m = new DMesh3();
        for (int i = 0; i < major; ++i)
            for (int j = 0; j < minor; ++j) {
                double u = 2 * Math.PI * i / major, v = 2 * Math.PI * j / minor;
                m.AppendVertex(new Vector3d((R + r * Math.Cos(v)) * Math.Cos(u), (R + r * Math.Cos(v)) * Math.Sin(u), r * Math.Sin(v)));
            }
        for (int i = 0; i < major; ++i)
            for (int j = 0; j < minor; ++j) {
                int a = i * minor + j, b = ((i + 1) % major) * minor + j, c = ((i + 1) % major) * minor + (j + 1) % minor, d = i * minor + (j + 1) % minor;
                m.AppendTriangle(a, b, c); m.AppendTriangle(a, c, d);
            }
        return m;
    }

    static (double medianMs, MeshTetrahedralization last) Median3(Func<MeshTetrahedralization> make)
    {
        MeshTetrahedralization warm = make();
        warm.Compute();
        var times = new double[3];
        MeshTetrahedralization last = null;
        for (int i = 0; i < 3; ++i) {
            last = make();
            var sw = Stopwatch.StartNew();
            last.Compute();
            sw.Stop();
            times[i] = sw.Elapsed.TotalMilliseconds;
        }
        Array.Sort(times);
        return (times[1], last);
    }

    public static int Run(string[] args)
    {
        int[] targets = args.Length > 1
            ? args.Skip(1).Select(s => int.Parse(s, Inv)).ToArray()
            : new[] { 5000, 20000, 80000 };
        var shapes = new (string name, DMesh3 mesh)[] {
            ("box", new TrivialBox3Generator() { Box = new Box3d(new Vector3d(0.5, 0.25, 0.125), new Vector3d(0.5, 0.25, 0.125)) }.Generate().MakeDMesh()),
            ("sphere", new Sphere3Generator_NormalizedCube() { Radius = 1, EdgeVertices = 16 }.Generate().MakeDMesh()),
            ("cylinder", new CappedCylinderGenerator() { BaseRadius = 0.5f, TopRadius = 0.5f, Height = 1.5f, Slices = 32 }.Generate().MakeDMesh()),
            ("torus", Torus(48, 24, 1, 0.35))
        };

        Console.WriteLine("shape,target,default_tets,default_ms,target_tets,ratio,target_ms,min_dih,retried,status");
        foreach (var (name, mesh) in shapes) {
            var (defMs, defTm) = Median3(() => new MeshTetrahedralization(mesh) { RelativeAlpha = 40, RelativeOffset = 600 });
            int defTets = defTm.Result.Tets.Count;
            foreach (int target in targets) {
                var (tMs, tm) = Median3(() => new MeshTetrahedralization(mesh) { RelativeOffset = 600, TargetTetCount = target });
                int n = tm.Result != null ? tm.Result.Tets.Count : 0;
                double ratio = (double)n / target;
                long retried = tm.Counts.TryGetValue("target_tet_count_retry", out long r) ? r : 0;
                Console.WriteLine(string.Join(",",
                    name,
                    target,
                    defTets,
                    defMs.ToString("F1", Inv),
                    n,
                    ratio.ToString("F2", Inv),
                    tMs.ToString("F1", Inv),
                    tm.Targets != null ? tm.Targets.WorstMinDihedral.ToString("F2", Inv) : "",
                    retried,
                    tm.Status));
            }
        }
        return 0;
    }
}
