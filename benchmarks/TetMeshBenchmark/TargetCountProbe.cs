// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
// Mode "targetcount": interleaved before/after benchmark for MeshTetrahedralization.TargetTetCount (P3-C)
// across the §17.12 fit-set shapes (box, sphere, cylinder, torus) and out-of-sample / retry cases
// (thin_plate, thin_torus, sparse_soup, filleted_box + CurvatureSizingFactor), reporting first-run and
// post-retry miss ratios max(N/Nt, Nt/N), warmed up with median of 3 runs.
//
//   dotnet run -c Release --project benchmarks/TetMeshBenchmark -- targetcount [target ...]
using System;
using System.Collections.Generic;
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

    static DMesh3 FilletedBox(double r = 0.08, int arcSegs = 8)
    {
        var pts = new List<Vector2d> { new Vector2d(0, 0), new Vector2d(1, 0), new Vector2d(1, 1 - r) };
        for (int k = 1; k < arcSegs; ++k) {
            double a = (Math.PI * 0.5) * k / arcSegs;
            pts.Add(new Vector2d(1 - r + r * Math.Cos(a), 1 - r + r * Math.Sin(a)));
        }
        pts.Add(new Vector2d(1 - r, 1));
        pts.Add(new Vector2d(0, 1));
        int n = pts.Count;
        var m = new DMesh3();
        int cBot = m.AppendVertex(new Vector3d(0.5, 0.5, 0));
        int cTop = m.AppendVertex(new Vector3d(0.5, 0.5, 1));
        int[] bot = new int[n], top = new int[n];
        for (int i = 0; i < n; ++i) {
            bot[i] = m.AppendVertex(new Vector3d(pts[i].x, pts[i].y, 0));
            top[i] = m.AppendVertex(new Vector3d(pts[i].x, pts[i].y, 1));
        }
        for (int i = 0; i < n; ++i) {
            int j = (i + 1) % n;
            m.AppendTriangle(cBot, bot[j], bot[i]);
            m.AppendTriangle(cTop, top[i], top[j]);
            m.AppendTriangle(bot[i], bot[j], top[j]);
            m.AppendTriangle(bot[i], top[j], top[i]);
        }
        return m;
    }

    static DMesh3 SparseSoup()
    {
        DMesh3 MakeSmallSphere(Vector3d center)
        {
            DMesh3 s = new Sphere3Generator_NormalizedCube() { Radius = 0.15, EdgeVertices = 10 }.Generate().MakeDMesh();
            foreach (int v in s.VertexIndices()) s.SetVertex(v, s.GetVertex(v) + center);
            return s;
        }
        DMesh3 a = MakeSmallSphere(new Vector3d(0.15, 0.15, 0.15));
        new MeshEditor(a).AppendMesh(MakeSmallSphere(new Vector3d(0.85, 0.85, 0.85)));
        int iv0 = a.AppendVertex(new Vector3d(0.14, 0.14, 0.15));
        int iv1 = a.AppendVertex(new Vector3d(0.16, 0.14, 0.15));
        int iv2 = a.AppendVertex(new Vector3d(0.15, 0.16, 0.15));
        a.AppendTriangle(iv0, iv1, iv2);
        return a;
    }

    static double MissRatio(int actual, int target)
    {
        if (actual <= 0) return double.PositiveInfinity;
        double a = actual, t = target;
        return a >= t ? a / t : t / a;
    }

    static (double defMedianMs, double tgtMedianMs, MeshTetrahedralization lastDef, MeshTetrahedralization lastTgt)
        InterleavedMedian3(DMesh3 mesh, int target, double curvFactor, double minSizeFactor)
    {
        MeshTetrahedralization RunDef()
        {
            var tm = new MeshTetrahedralization(mesh) { MaxVolumeError = 0, RequireSameTopology = false, RelativeAlpha = 40, RelativeOffset = 600, CurvatureSizingFactor = curvFactor, MinSizeFactor = minSizeFactor };
            tm.Compute();
            return tm;
        }
        MeshTetrahedralization RunTgt()
        {
            var tm = new MeshTetrahedralization(mesh) { MaxVolumeError = 0, RequireSameTopology = false, RelativeOffset = 600, TargetTetCount = target, CurvatureSizingFactor = curvFactor, MinSizeFactor = minSizeFactor };
            tm.Compute();
            return tm;
        }
        RunDef();
        RunTgt();
        var defTimes = new double[3];
        var tgtTimes = new double[3];
        MeshTetrahedralization lastDef = null, lastTgt = null;
        for (int i = 0; i < 3; ++i) {
            if ((i & 1) == 0) {
                var sw = Stopwatch.StartNew(); lastDef = RunDef(); sw.Stop(); defTimes[i] = sw.Elapsed.TotalMilliseconds;
                sw.Restart(); lastTgt = RunTgt(); sw.Stop(); tgtTimes[i] = sw.Elapsed.TotalMilliseconds;
            } else {
                var sw = Stopwatch.StartNew(); lastTgt = RunTgt(); sw.Stop(); tgtTimes[i] = sw.Elapsed.TotalMilliseconds;
                sw.Restart(); lastDef = RunDef(); sw.Stop(); defTimes[i] = sw.Elapsed.TotalMilliseconds;
            }
        }
        Array.Sort(defTimes);
        Array.Sort(tgtTimes);
        return (defTimes[1], tgtTimes[1], lastDef, lastTgt);
    }

    public static int Run(string[] args)
    {
        int[] targets = args.Length > 1
            ? args.Skip(1).Select(s => int.Parse(s, Inv)).ToArray()
            : new[] { 5000, 20000, 80000 };
        if (targets.Any(t => t <= 0)) {
            Console.Error.WriteLine("targetcount targets must be positive integers");
            return 1;
        }
        var cases = new (string name, string group, DMesh3 mesh, double curvFactor, double minSizeFactor, int[] caseTargets)[] {
            ("box", "fit", new TrivialBox3Generator() { Box = new Box3d(new Vector3d(0.5, 0.25, 0.125), new Vector3d(0.5, 0.25, 0.125)) }.Generate().MakeDMesh(), 0, 0.25, targets),
            ("sphere", "fit", new Sphere3Generator_NormalizedCube() { Radius = 1, EdgeVertices = 16 }.Generate().MakeDMesh(), 0, 0.25, targets),
            ("cylinder", "fit", new CappedCylinderGenerator() { BaseRadius = 0.5f, TopRadius = 0.5f, Height = 1.5f, Slices = 32 }.Generate().MakeDMesh(), 0, 0.25, targets),
            ("torus", "fit", Torus(48, 24, 1, 0.35), 0, 0.25, targets),
            ("thin_plate", "out", new TrivialBox3Generator() { Box = new Box3d(new Vector3d(5, 5, 0.05), new Vector3d(5, 5, 0.05)) }.Generate().MakeDMesh(), 0, 0.25, new[] { 5000, 20000 }),
            ("thin_torus", "out", Torus(64, 16, 1, 0.1), 0, 0.25, new[] { 5000, 20000 }),
            ("sparse_soup", "out", SparseSoup(), 0, 0.25, new[] { 4000, 15000 }),
            ("torus_curv", "out", Torus(48, 24, 1, 0.35), 0.15, 0.25, new[] { 4000, 15000 }),
            ("filleted_box_curv", "out", FilletedBox(), 0.05, 0.1, new[] { 4000, 15000 })
        };

        Console.WriteLine("group,shape,target,default_tets,default_ms,first_tets,first_miss,final_tets,final_miss,target_ms,min_dih,retried,kept,status");
        int totalRows = 0, firstMissGt2 = 0, finalMissGt2 = 0, retriedRows = 0;
        foreach (var (name, group, mesh, curvFactor, minSizeFactor, caseTargets) in cases) {
            foreach (int target in caseTargets) {
                var (defMs, tMs, defTm, tm) = InterleavedMedian3(mesh, target, curvFactor, minSizeFactor);
                int defTets = defTm.Result != null ? defTm.Result.Tets.Count : 0;
                int firstTets = tm.TargetTetCountFirstRun;
                int finalTets = tm.Result != null ? tm.Result.Tets.Count : 0;
                double firstMiss = MissRatio(firstTets, target);
                double finalMiss = MissRatio(finalTets, target);
                long retried = tm.Counts.TryGetValue("target_tet_count_retry", out long r) ? r : 0;
                long kept = tm.Counts.TryGetValue("target_tet_count_retry_kept", out long k) ? k : 0;
                totalRows++;
                if (firstMiss > 2.0) firstMissGt2++;
                if (finalMiss > 2.0) finalMissGt2++;
                if (retried > 0) retriedRows++;
                Console.WriteLine(string.Join(",",
                    group,
                    name,
                    target,
                    defTets,
                    defMs.ToString("F1", Inv),
                    firstTets,
                    firstMiss.ToString("F2", Inv),
                    finalTets,
                    finalMiss.ToString("F2", Inv),
                    tMs.ToString("F1", Inv),
                    tm.Targets != null ? tm.Targets.WorstMinDihedral.ToString("F2", Inv) : "",
                    retried,
                    kept,
                    tm.Status));
            }
        }
        Console.WriteLine($"summary,rows={totalRows},first_miss_gt2={firstMissGt2} ({(100.0 * firstMissGt2 / totalRows).ToString("F1", Inv)}%),final_miss_gt2={finalMissGt2} ({(100.0 * finalMissGt2 / totalRows).ToString("F1", Inv)}%),retried={retriedRows}");
        return 0;
    }
}
