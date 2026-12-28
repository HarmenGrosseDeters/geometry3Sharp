// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
// Mode "rescuecompound": interleaved before/after probe for RescueCompoundPasses (0 vs default 4, RescueCompoundMaxBadTets = 4)
// on procedural controls (box, sphere, torus_22) and optional STL/OBJ/OFF mesh files at RelativeAlpha = 40, RelativeOffset = 600.
//
//   dotnet run -c Release --project benchmarks/TetMeshBenchmark -- rescuecompound [file1.stl file2.stl ...]
using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Globalization;
using System.IO;
using g3;
using gs;

static class RescueCompoundProbe
{
    static readonly CultureInfo Inv = CultureInfo.InvariantCulture;

    static DMesh3 Torus(int majorSegs, int minorSegs, double R, double r)
    {
        var m = new DMesh3();
        int[,] v = new int[majorSegs, minorSegs];
        for (int i = 0; i < majorSegs; ++i) {
            double u = 2 * Math.PI * i / majorSegs;
            double cu = Math.Cos(u), su = Math.Sin(u);
            for (int j = 0; j < minorSegs; ++j) {
                double w = 2 * Math.PI * j / minorSegs;
                double cw = Math.Cos(w), sw = Math.Sin(w);
                v[i, j] = m.AppendVertex(new Vector3d((R + r * cw) * cu, (R + r * cw) * su, r * sw));
            }
        }
        for (int i = 0; i < majorSegs; ++i) {
            int i1 = (i + 1) % majorSegs;
            for (int j = 0; j < minorSegs; ++j) {
                int j1 = (j + 1) % minorSegs;
                m.AppendTriangle(v[i, j], v[i1, j], v[i1, j1]);
                m.AppendTriangle(v[i, j], v[i1, j1], v[i, j1]);
            }
        }
        return m;
    }

    static bool BitIdentical(TetMesh3 a, TetMesh3 b)
    {
        if (a == null || b == null) return false;
        if (a.Vertices.Count != b.Vertices.Count || a.Tets.Count != b.Tets.Count || a.BoundaryTriangles.Count != b.BoundaryTriangles.Count) return false;
        for (int i = 0; i < a.Vertices.Count; ++i) if (a.Vertices[i] != b.Vertices[i]) return false;
        for (int i = 0; i < a.Tets.Count; ++i) if (a.Tets[i] != b.Tets[i]) return false;
        for (int i = 0; i < a.BoundaryTriangles.Count; ++i) if (a.BoundaryTriangles[i] != b.BoundaryTriangles[i]) return false;
        return true;
    }

    static void Measure(string name, DMesh3 mesh, double ra, double ro, double floorDeg, int improvePasses, int rescuePasses, int compPasses)
    {
        MeshTetrahedralization Run(int cp)
        {
            var tm = new MeshTetrahedralization(mesh) { MaxVolumeError = 0, RequireSameTopology = false,
                RelativeAlpha = ra,
                RelativeOffset = ro,
                SliverDihedralDegrees = floorDeg,
                ImprovePasses = improvePasses,
                RescuePasses = rescuePasses,
                RescueCompoundPasses = cp,
                MaxThreads = 1
            };
            tm.Compute();
            return tm;
        }

        // Warmup
        Run(0);
        Run(compPasses);

        var offMs = new double[3];
        var onMs = new double[3];
        MeshTetrahedralization lastOff = null, lastOn = null;
        for (int i = 0; i < 3; ++i) {
            if ((i & 1) == 0) {
                var sw = Stopwatch.StartNew(); lastOff = Run(0); sw.Stop(); offMs[i] = sw.Elapsed.TotalMilliseconds;
                sw.Restart(); lastOn = Run(compPasses); sw.Stop(); onMs[i] = sw.Elapsed.TotalMilliseconds;
            } else {
                var sw = Stopwatch.StartNew(); lastOn = Run(compPasses); sw.Stop(); onMs[i] = sw.Elapsed.TotalMilliseconds;
                sw.Restart(); lastOff = Run(0); sw.Stop(); offMs[i] = sw.Elapsed.TotalMilliseconds;
            }
        }
        Array.Sort(offMs);
        Array.Sort(onMs);
        double offMed = offMs[1], onMed = onMs[1];
        double offMin = TetMeshQuality.Measure(lastOff.Result).MinDihedral.Worst;
        double onMin = TetMeshQuality.Measure(lastOn.Result).MinDihedral.Worst;
        bool same = BitIdentical(lastOff.Result, lastOn.Result);
        bool valid = TetMeshQuality.NotValidReason(lastOn.Result) == null;
        lastOn.Counts.TryGetValue("improve_rescue_compound_passes", out long cpRan);
        lastOn.Counts.TryGetValue("improve_rescue_compound_attempts", out long cpAtt);
        lastOn.Counts.TryGetValue("improve_rescue_compound_accepted", out long cpAcc);
        double pct = offMed > 0 ? 100.0 * (onMed - offMed) / offMed : 0;
        Console.WriteLine(string.Format(Inv,
            "{0,-18} {1,7:F4} -> {2,7:F4}  tets {3,6} -> {4,6}  ms {5,7:F1} -> {6,7:F1} ({7:+0.0;-0.0}%)  same={8,-3} valid={9,-3}  p/a/k={10}/{11}/{12}",
            name, offMin, onMin, lastOff.Result.Tets.Count, lastOn.Result.Tets.Count,
            offMed, onMed, pct, same ? "yes" : "no", valid ? "yes" : "no", cpRan, cpAtt, cpAcc));
    }

    public static int Run(string[] args, IEnumerable<KeyValuePair<string, DMesh3>> procedural)
    {
        Console.WriteLine("RescueCompoundPasses A/B (0 vs default 4, RescueCompoundMaxBadTets=4, MaxThreads=1, warmed up, interleaved median of 3):");
        var procMap = new Dictionary<string, DMesh3>();
        foreach (var kv in procedural) procMap[kv.Key] = kv.Value;

        if (args.Length <= 1) {
            if (procMap.TryGetValue("box 1x0.5x0.25", out var box)) Measure("box(a40,f10)", box, 40, 600, 10, 50, 150, 4);
            if (procMap.TryGetValue("sphere n=6", out var sph)) Measure("sphere(a40,f10)", sph, 40, 600, 10, 50, 150, 4);
            Measure("torus(a12,f22)", Torus(24, 10, 1.0, 0.18), 12, 200, 22, 5, 5, 4);
            return 0;
        }

        for (int i = 1; i < args.Length; ++i) {
            string path = args[i];
            DMesh3 mesh = StandardMeshReader.ReadMergedMesh(path);
            Measure(Path.GetFileName(path), mesh, 40, 600, 10, 50, 150, 4);
        }
        return 0;
    }
}
