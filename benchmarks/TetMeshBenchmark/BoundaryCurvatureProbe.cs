// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
// Mode "boundarycurv": interleaved before/after probe for P3-A (BoundaryFollowsSize extended to
// CurvatureSizingFactor and custom MinSizeFactor) on 3 mixed-curvature shapes (filleted_box, boxhole,
// cylinder), using the radius-edge metric of docs/internal/research/TET_RADIUS_EDGE_AT_SURFACE_2026-11.md
// alongside curved-vs-flat boundary triangle edge sizes and warmed-up median-of-3 timing.
//
//   dotnet run -c Release --project benchmarks/TetMeshBenchmark -- boundarycurv [relativeAlpha]
using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Globalization;
using g3;
using gs;

static class BoundaryCurvatureProbe
{
    static readonly CultureInfo Inv = CultureInfo.InvariantCulture;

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

    static double MeanBoundaryEdge(TetMesh3 t, Func<Vector3d, bool> where)
    {
        double sum = 0; int n = 0;
        foreach (Index3i f in t.BoundaryTriangles) {
            Vector3d a = t.Vertices[f.a], b = t.Vertices[f.b], c = t.Vertices[f.c];
            if (!where((a + b + c) / 3.0)) continue;
            sum += a.Distance(b) + b.Distance(c) + c.Distance(a);
            n += 3;
        }
        return n == 0 ? 0 : sum / n;
    }

    static (double offMs, double onMs, MeshTetrahedralization offTm, MeshTetrahedralization onTm)
        InterleavedMedian3(DMesh3 mesh, double ra, double curvFactor, double minSizeFactor, double relH)
    {
        double diag = mesh.GetBounds().DiagonalLength;
        MeshTetrahedralization Run(bool follow)
        {
            var tm = new MeshTetrahedralization(mesh) { MaxVolumeError = 0, RequireSameTopology = false,
                RelativeAlpha = ra,
                RelativeOffset = 600,
                Improve = true,
                BoundaryFollowsSize = follow,
                CurvatureSizingFactor = curvFactor,
                MinSizeFactor = minSizeFactor,
                TargetEdgeLength = relH > 0 ? diag / relH : 0,
                MaxThreads = 1
            };
            tm.Compute();
            return tm;
        }
        Run(false);
        Run(true);
        var offTimes = new double[3];
        var onTimes = new double[3];
        MeshTetrahedralization lastOff = null, lastOn = null;
        for (int i = 0; i < 3; ++i) {
            if ((i & 1) == 0) {
                var sw = Stopwatch.StartNew(); lastOff = Run(false); sw.Stop(); offTimes[i] = sw.Elapsed.TotalMilliseconds;
                sw.Restart(); lastOn = Run(true); sw.Stop(); onTimes[i] = sw.Elapsed.TotalMilliseconds;
            } else {
                var sw = Stopwatch.StartNew(); lastOn = Run(true); sw.Stop(); onTimes[i] = sw.Elapsed.TotalMilliseconds;
                sw.Restart(); lastOff = Run(false); sw.Stop(); offTimes[i] = sw.Elapsed.TotalMilliseconds;
            }
        }
        Array.Sort(offTimes);
        Array.Sort(onTimes);
        return (offTimes[1], onTimes[1], lastOff, lastOn);
    }

    public static int Run(string[] args)
    {
        double ra = args.Length > 1 ? double.Parse(args[1], Inv) : 16;
        DMesh3 fbox = FilletedBox(0.08);
        DMesh3 boxhole = SurfaceProbe.Input("boxhole");
        DMesh3 cyl = new CappedCylinderGenerator() { BaseRadius = 0.5f, TopRadius = 0.5f, Height = 1.5f, Slices = 32 }.Generate().MakeDMesh();

        var shapes = new (string name, DMesh3 mesh, Func<Vector3d, bool> curved, Func<Vector3d, bool> flat)[] {
            ("filleted_box", fbox,
                p => Math.Sqrt((p.x - 1) * (p.x - 1) + (p.y - 1) * (p.y - 1)) < 0.24,
                p => p.x < 0.4 && p.y < 0.4),
            ("boxhole", boxhole,
                p => Math.Sqrt(p.x * p.x + p.y * p.y) < 0.65 && Math.Abs(p.z) < 0.35,
                p => Math.Abs(p.x) > 0.85 || Math.Abs(p.y) > 0.85),
            ("cylinder", cyl,
                p => Math.Sqrt(p.x * p.x + p.z * p.z) > 0.35 && Math.Abs(p.y - 0.75) < 0.5,
                p => Math.Sqrt(p.x * p.x + p.z * p.z) < 0.35)
        };

        var configs = new (string label, double curv, double minFactor, double relH)[] {
            ("curv=0.15,min=0.25", 0.15, 0.25, 0),
            ("curv=0.08,min=0.12", 0.08, 0.12, 0),
            ("h=diag/48,min=0.12", 0, 0.12, 48)
        };

        Console.WriteLine("config,shape,off_tets,on_tets,off_bad,on_bad,off_worst_re,on_worst_re,off_min_dih,on_min_dih,off_bnd_curv,on_bnd_curv,off_bnd_flat,on_bnd_flat,off_ms,on_ms,time_ratio,fine_samples,loc_retry,off_status,on_status");
        foreach (var (label, curv, minFactor, relH) in configs) {
            foreach (var (name, mesh, isCurved, isFlat) in shapes) {
                var (offMs, onMs, offTm, onTm) = InterleavedMedian3(mesh, ra, curv, minFactor, relH);
                double offCurvE = MeanBoundaryEdge(offTm.Result, isCurved);
                double onCurvE = MeanBoundaryEdge(onTm.Result, isCurved);
                double offFlatE = MeanBoundaryEdge(offTm.Result, isFlat);
                double onFlatE = MeanBoundaryEdge(onTm.Result, isFlat);
                long fineSamples = onTm.Counts.TryGetValue("boundary_size_fine_samples", out long fs) ? fs : 0;
                long locRetry = onTm.Counts.TryGetValue("local_alpha_retry", out long lr) ? lr : 0;
                Console.WriteLine(string.Join(",",
                    label, name,
                    offTm.Result.Tets.Count, onTm.Result.Tets.Count,
                    offTm.Targets.TetsAboveRadiusEdge, onTm.Targets.TetsAboveRadiusEdge,
                    offTm.Targets.WorstRadiusEdge.ToString("F2", Inv), onTm.Targets.WorstRadiusEdge.ToString("F2", Inv),
                    offTm.Targets.WorstMinDihedral.ToString("F2", Inv), onTm.Targets.WorstMinDihedral.ToString("F2", Inv),
                    offCurvE.ToString("F4", Inv), onCurvE.ToString("F4", Inv),
                    offFlatE.ToString("F4", Inv), onFlatE.ToString("F4", Inv),
                    offMs.ToString("F1", Inv), onMs.ToString("F1", Inv),
                    (onMs / Math.Max(0.1, offMs)).ToString("F2", Inv),
                    fineSamples,
                    locRetry,
                    offTm.Status,
                    onTm.Status));
            }
        }
        return 0;
    }
}
