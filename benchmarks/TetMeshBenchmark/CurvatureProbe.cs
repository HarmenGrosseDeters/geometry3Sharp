// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
// Mode "curvature": before/after benchmark for MeshTetrahedralization.CurvatureSizingFactor (P3-B)
// plus the isolated cost of MeshPrincipalCurvature + AlphaSizeField construction on the wrap surface.
// Uses warm-up, alternating Off/On order, and median of 5 runs for comparable timings.
//
//   dotnet run -c Release --project benchmarks/TetMeshBenchmark -- curvature [relativeAlpha] [factor]
using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Globalization;
using g3;
using gs;

static class CurvatureProbe
{
    static readonly CultureInfo Inv = CultureInfo.InvariantCulture;

    // Mirrors TetMeshSizeControlTests.FilletedBox for standalone benchmark execution.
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

    static double Median5(Action body)
    {
        body();
        var times = new double[5];
        for (int i = 0; i < 5; ++i) {
            var sw = Stopwatch.StartNew();
            body();
            sw.Stop();
            times[i] = sw.Elapsed.TotalMilliseconds;
        }
        Array.Sort(times);
        return times[2];
    }

    static (double offMedianMs, double onMedianMs, MeshTetrahedralization lastOff, MeshTetrahedralization lastOn)
        InterleavedMedian5(DMesh3 mesh, double ra, double cf)
    {
        MeshTetrahedralization RunOne(double factor)
        {
            var tm = new MeshTetrahedralization(mesh) { MaxVolumeError = 0, RequireSameTopology = false, RelativeAlpha = ra, RelativeOffset = 600, CurvatureSizingFactor = factor };
            tm.Compute();
            return tm;
        }
        // Warm up both paths so neither column pays JIT compilation.
        RunOne(0);
        RunOne(cf);
        var offTimes = new double[5];
        var onTimes = new double[5];
        MeshTetrahedralization lastOff = null, lastOn = null;
        for (int i = 0; i < 5; ++i) {
            if ((i & 1) == 0) {
                var sw = Stopwatch.StartNew(); lastOff = RunOne(0); sw.Stop(); offTimes[i] = sw.Elapsed.TotalMilliseconds;
                sw.Restart(); lastOn = RunOne(cf); sw.Stop(); onTimes[i] = sw.Elapsed.TotalMilliseconds;
            } else {
                var sw = Stopwatch.StartNew(); lastOn = RunOne(cf); sw.Stop(); onTimes[i] = sw.Elapsed.TotalMilliseconds;
                sw.Restart(); lastOff = RunOne(0); sw.Stop(); offTimes[i] = sw.Elapsed.TotalMilliseconds;
            }
        }
        Array.Sort(offTimes);
        Array.Sort(onTimes);
        return (offTimes[2], onTimes[2], lastOff, lastOn);
    }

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

    public static int Run(string[] args)
    {
        double ra = args.Length > 1 ? double.Parse(args[1], Inv) : 12;
        double cf = args.Length > 2 ? double.Parse(args[2], Inv) : 0.25;
        var shapes = new (string name, DMesh3 mesh)[] {
            ("sphere", new Sphere3Generator_NormalizedCube() { EdgeVertices = 16 }.Generate().MakeDMesh()),
            ("cylinder", new CappedCylinderGenerator() { BaseRadius = 0.5f, TopRadius = 0.5f, Height = 1.5f, Slices = 32 }.Generate().MakeDMesh()),
            ("torus", Torus(48, 24, 1, 0.35)),
            ("filleted_box", FilletedBox())
        };

        Console.WriteLine("shape,factor,off_tets,off_ms,off_mindih,on_tets,on_ms,on_mindih,curv_bvh_ms,wrap_verts");
        foreach (var (name, mesh) in shapes) {
            var (offMs, onMs, off, on) = InterleavedMedian5(mesh, ra, cf);

            DMesh3 wrapSurf = on.Wrap.Result;
            double minSize = 0.25 * on.UsedAlpha;
            // Mirrors MeshTetrahedralization.BuildSizeField (lines 695-714) to time the curvature + BVH phase alone.
            double curvBvhMs = Median5(() => {
                MeshPrincipalCurvature pc = MeshPrincipalCurvature.Compute(wrapSurf, MeshTetrahedralization.CurvatureSmoothingRounds);
                var posList = new List<Vector3d>(wrapSurf.VertexCount);
                var sizeList = new List<double>(wrapSurf.VertexCount);
                foreach (int v in wrapSurf.VertexIndices()) {
                    if (!pc.Valid[v]) continue;
                    double k1 = pc.K1[v], k2 = pc.K2[v];
                    if (double.IsNaN(k1) || double.IsInfinity(k1) || double.IsNaN(k2) || double.IsInfinity(k2)) continue;
                    double kmax = Math.Max(Math.Abs(k1), Math.Abs(k2));
                    if (!(kmax > 0)) continue;
                    double hv = cf / kmax;
                    if (double.IsNaN(hv) || double.IsInfinity(hv)) continue;
                    posList.Add(wrapSurf.GetVertex(v));
                    sizeList.Add(Math.Max(minSize, hv));
                }
                if (posList.Count > 0)
                    _ = new AlphaSizeField(posList.ToArray(), sizeList.ToArray(), 1048576.0 * on.UsedAlpha, minSize, MeshTetrahedralization.DefaultCurvatureGrading);
            });

            Console.WriteLine(string.Join(",",
                name,
                cf.ToString("G4", Inv),
                off.Result.Tets.Count,
                offMs.ToString("F1", Inv),
                off.Targets.WorstMinDihedral.ToString("F2", Inv),
                on.Result.Tets.Count,
                onMs.ToString("F1", Inv),
                on.Targets.WorstMinDihedral.ToString("F2", Inv),
                curvBvhMs.ToString("F2", Inv),
                wrapSurf.VertexCount));
        }
        return 0;
    }
}
