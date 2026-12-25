// Terrain benchmark on open geodata of the Hambach open-pit mine: runs one case and prints one JSON line.
// Usage: TerrainBenchmark <case> key=value ...
//   common keys: win=x0,y0,x1,y1 (UTM window), coords=utm|local (local: everything shifted to the window corner)
//   volume   before=<grid> after=<grid> [simplify=<m>] [heightcheck=1]
//   repair   grid=<grid> variant=clean|tiles|overlap|holes mode=auto|cleanup|robust|tdc
//   tdc      grid=<grid> [points=<cloud>] [cell=1] [tol=0]
//   gtin     grid=<grid> [maxerr=0.1] [remove=0|1] [fidelity=0|1]   (TerrainGreedyTIN; fidelity: MeshFidelityMetrics
//            of the TIN against the full grid TIN, fm_* fields: F-score, normals, sharp edges, curvature)
//   offset   grid=<grid> d=<m> [cell=1]
//   safety   grid=<grid> d=<m> mode=horizontal|surface|guaranteed|guaranteed [terrain=grid|tdc] [tol=0.05] [angle=20]
//   geodesic grid=<grid> [src=center|crest] [tf=1]
//   csf      points=<cloud> grid=<dgm grid> [res=1] [threshold=0.5] [rigidness=2]
//   slope    [toe=ngon|lshape|wavy] [n=24] [r=200] [h=60] [ratio=1] [tol=0.01] [coords=utm|local]
//            [terrain=none|wave] [amp=0.2h] [tgrid=5] [composite=1|2 (only the replacement)]   (TerrainSlopeDesign,
//            procedural toes, no data needed; timings per phase, kernel counters, the oracle time per triangle)
// Grids and clouds are names in data/ (see fetch_data.py).
using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Globalization;
using System.Linq;
using System.Text.Json;
using g3;
using gs;
using TerrainBenchmark;

class Program
{
    static Dictionary<string, string> A = new Dictionary<string, string>();
    static Dictionary<string, object> R = new Dictionary<string, object>();
    static string dataDir = "data";
    static Vector3d origin = Vector3d.Zero;

    static string Arg(string k, string def = null) { string v; return A.TryGetValue(k, out v) ? v : def; }
    static double ArgD(string k, double def) { string v = Arg(k); return v == null ? def : double.Parse(v, CultureInfo.InvariantCulture); }

    static int Main(string[] args)
    {
        var total = Stopwatch.StartNew();
        string kase = args[0];
        R["case"] = kase;
        foreach (string a in args.Skip(1)) {
            int k = a.IndexOf('=');
            A[a.Substring(0, k)] = a.Substring(k + 1);
            R[a.Substring(0, k)] = a.Substring(k + 1);
        }
        dataDir = Environment.GetEnvironmentVariable("TERRAIN_DATA") ?? System.IO.Path.Combine(AppContext.BaseDirectory, "../../../data");
        string stage = "setup";
        try {
            double[] w = (Arg("win") ?? "").Split(',', StringSplitOptions.RemoveEmptyEntries).Select(s => double.Parse(s, CultureInfo.InvariantCulture)).ToArray();
            if (w.Length == 4 && Arg("coords", "utm") == "local")
                origin = new Vector3d(Math.Floor(w[0]), Math.Floor(w[1]), 0);
            R["status"] = "ok";
            switch (kase) {
                case "volume": stage = kase; Volume(w); break;
                case "repair": stage = kase; Repair(w); break;
                case "tdc": stage = kase; Tdc(w); break;
                case "gtin": stage = kase; GreedyTin(w); break;
                case "tinspike": stage = kase; TinSpikeCase(); break;
                case "tinspikec": stage = kase; TinSpikeCCase(); break;
                case "offset": stage = kase; Offset(w); break;
                case "safety": stage = kase; Safety(w); break;
                case "geodesic": stage = kase; Geodesic(w); break;
                case "csf": stage = kase; Csf(w); break;
                case "slope": stage = kase; SlopeCase(); break;
                default: throw new Exception("unknown case " + kase);
            }
        } catch (Exception e) {
            R["status"] = "exception";
            R["stage"] = stage;
            R["error"] = e.GetType().Name + ": " + e.Message;
            R["trace"] = e.StackTrace?.Split('\n').FirstOrDefault()?.Trim();
        }
        R["total_s"] = total.Elapsed.TotalSeconds;
        R["peak_mb"] = Process.GetCurrentProcess().PeakWorkingSet64 / 1048576.0;
        Console.WriteLine(JsonSerializer.Serialize(R, new JsonSerializerOptions() { NumberHandling = System.Text.Json.Serialization.JsonNumberHandling.AllowNamedFloatingPointLiterals }));
        return 0;
    }

    static Grid LoadGrid(string name, double[] w)
    {
        Grid g = Grid.Load(System.IO.Path.Combine(dataDir, name));
        return (w.Length == 4) ? g.Window(w[0], w[1], w[2], w[3]) : g;
    }

    static double Secs(Stopwatch sw) { double s = sw.Elapsed.TotalSeconds; sw.Restart(); return s; }

    static int NaNVertices(DMesh3 m)
    {
        int n = 0;
        foreach (int v in m.VertexIndices()) { Vector3d p = m.GetVertex(v); if (!(p.x + p.y + p.z).IsFinite()) n++; }
        return n;
    }


    // ---------------------------------------------------------------- volume
    static void Volume(double[] w)
    {
        var sw = Stopwatch.StartNew();
        Grid gb = LoadGrid(Arg("before"), w), ga = LoadGrid(Arg("after"), w);
        DMesh3 before = gb.BuildMesh(origin), after = ga.BuildMesh(origin);
        R["build_s"] = Secs(sw);
        double simplify = ArgD("simplify", 0);
        if (simplify > 0) {
            before = Simplify(before, gb.Dx, simplify);
            after = Simplify(after, ga.Dx, simplify);
            R["simplify_s"] = Secs(sw);
        }
        R["before_tris"] = before.TriangleCount; R["after_tris"] = after.TriangleCount;
        var vd = new TerrainVolumeDifference(before, after) { RequireHeightField = Arg("heightcheck", "1") == "1" };
        bool ok = vd.Compute();
        R["volume_s"] = Secs(sw);
        R["ok"] = ok;
        R["cut"] = vd.CutVolume; R["fill"] = vd.FillVolume; R["net"] = vd.NetVolume;
        R["overlap_area"] = vd.OverlapArea; R["cut_area"] = vd.CutArea; R["fill_area"] = vd.FillArea;
        R["before_overlaps"] = vd.BeforeOverlaps; R["after_overlaps"] = vd.AfterOverlaps;
    }

    static DMesh3 Simplify(DMesh3 mesh, double cell, double tol)
    {
        var tdc = new TerrainDualContouring(mesh) { CellSize = cell, Tolerance = tol };
        if (tdc.Compute() == false) throw new Exception("TerrainDualContouring failed");
        return tdc.Result;
    }


    // ---------------------------------------------------------------- repair
    static void Repair(double[] w)
    {
        var sw = Stopwatch.StartNew();
        Grid g = LoadGrid(Arg("grid"), w);
        string variant = Arg("variant", "clean");
        DMesh3 mesh = BuildVariant(g, variant);
        R["build_s"] = Secs(sw);
        TerrainMetrics(mesh, g, "before");
        R["metrics_before_s"] = Secs(sw);
        string mode = Arg("mode", "auto");
        DMesh3 result;
        if (mode == "tdc") {
            // the terrain way: rebuild the top surface from vertical rays (soups, overlaps, seams do not matter)
            var tdc = new TerrainDualContouring(mesh) { CellSize = g.Dx, Tolerance = 0.01 };
            R["ok"] = tdc.Compute();
            result = tdc.Result;
        } else if (mode == "robust") {
            var rr = new MeshRobustRepair(mesh) { ConfigureRepair = (ar) => { ar.MinEdgeLengthTol = 1e-4; } };
            R["ok"] = rr.Apply();
            R["used_solidify"] = rr.UsedSolidify;
            R["fallback_reason"] = rr.FallbackReason;
            result = rr.Mesh;
        } else {
            var ar = new MeshAutoRepair(mesh) { PostRepairCleanup = (mode == "cleanup") };
            R["ok"] = ar.Apply();
            result = ar.Mesh;
        }
        R["repair_s"] = Secs(sw);
        TerrainMetrics(result, g, "after");
    }

    // the grid TIN, as the defects of real survey data: tiles not welded, overlapping tiles, holes
    static DMesh3 BuildVariant(Grid g, string variant)
    {
        int cx = g.NX - 1, cy = g.NY - 1;
        if (variant == "clean")
            return g.BuildMesh(origin);
        if (variant == "tiles" || variant == "overlap") {
            // 2 x 2 tiles, each with its own vertices; "overlap": each extends 2 cells into its neighbours
            int ov = (variant == "overlap") ? 2 : 0;
            DMesh3 mesh = new DMesh3(MeshComponents.None);
            for (int a = 0; a < 2; ++a)
                for (int b = 0; b < 2; ++b) {
                    int i0 = a * cx / 2, i1 = (a + 1) * cx / 2, j0 = b * cy / 2, j1 = (b + 1) * cy / 2;
                    i0 = Math.Max(0, i0 - ov); j0 = Math.Max(0, j0 - ov);
                    i1 = Math.Min(cx, i1 + ov); j1 = Math.Min(cy, j1 + ov);
                    MeshEditor.Append(mesh, g.BuildMesh(origin, i0, j0, i1, j1));
                }
            return mesh;
        }
        if (variant == "holes") {
            // 16 no-data holes (radius 2..17 m) at fixed places, like gaps in a survey (water, shadows)
            DMesh3 mesh = g.BuildMesh(origin);
            var holes = new List<Vector3d>();
            for (int k = 0; k < 16; ++k)
                holes.Add(new Vector3d(g.X0 + g.Dx * cx * (0.1 + 0.8 * ((k * 7) % 16) / 15.0), g.Y0 + g.Dx * cy * (0.1 + 0.8 * ((k * 11) % 16) / 15.0), 2 + k));
            var remove = new List<int>();
            foreach (int tid in mesh.TriangleIndices()) {
                Vector3d c = mesh.GetTriCentroid(tid) + origin;
                if (holes.Any(h => c.xy.Distance(h.xy) < h.z)) remove.Add(tid);
            }
            foreach (int tid in remove) mesh.RemoveTriangle(tid, true, false);
            return new DMesh3(mesh, true);
        }
        throw new Exception("unknown variant " + variant);
    }

    // properties that matter for a terrain: still a height field over the same footprint, same heights
    static void TerrainMetrics(DMesh3 mesh, Grid g, string p)
    {
        R[p + "_tris"] = mesh.TriangleCount;
        R[p + "_verts"] = mesh.VertexCount;
        R[p + "_nan_verts"] = NaNVertices(mesh);
        int bdry = 0;
        foreach (int eid in mesh.BoundaryEdgeIndices()) bdry++;
        R[p + "_boundary_edges"] = bdry;
        R[p + "_closed"] = mesh.IsClosed();
        R[p + "_bowties"] = MeshIterators.BowtieVertices(mesh).Count();
        double up = 0, down = 0, vert = 0;
        foreach (int tid in mesh.TriangleIndices()) {
            Vector3d nrm = mesh.GetTriNormal(tid);
            double a = mesh.GetTriArea(tid);
            if (Math.Abs(nrm.z) < 0.05) vert += a; else if (nrm.z > 0) up += a * nrm.z; else down += -a * nrm.z;
        }
        R[p + "_footprint_up"] = up;      // XY area of the triangles facing up
        R[p + "_footprint_down"] = down;
        R[p + "_area_vertical"] = vert;
        R[p + "_xy_overlaps"] = mesh.TriangleCount <= 30000000 ? TerrainVolumeDifference.XYOverlaps(mesh) : -1;
        // top surface along vertical rays on a 200 x 200 sample grid (1 cell inside the window) vs the grid TIN
        var tree = new DMeshAABBTree3(mesh, true);
        double top = mesh.CachedBounds.Max.z + 10, depth = mesh.CachedBounds.Depth + 20;
        var dev = new List<double>();
        int miss = 0, n = 200;
        for (int j = 0; j < n; ++j)
            for (int i = 0; i < n; ++i) {
                double x = g.X0 + g.Dx + (g.X1 - g.X0 - 2 * g.Dx) * (i + 0.5) / n, y = g.Y0 + g.Dx + (g.Y1 - g.Y0 - 2 * g.Dx) * (j + 0.5) / n;
                double zr = g.Height(x, y);
                var ray = new Ray3d(new Vector3d(x, y, top) - origin, -Vector3d.AxisZ);
                int tid = tree.FindNearestHitTriangle(ray, depth);
                if (tid < 0) { miss++; continue; }
                var intr = MeshQueries.TriangleIntersection(mesh, tid, ray);
                if (intr.Find() == false) { miss++; continue; }
                dev.Add(Math.Abs(ray.PointAt(intr.RayParameter).z + origin.z - zr));
            }
        R[p + "_samples_missed"] = miss;
        Checks.Stats(dev, p + "_dz", R);
        int big = dev.Count(d => d > 0.01);
        R[p + "_samples_dz_gt_1cm"] = big;
    }


    // ---------------------------------------------------------------- tdc
    static void Tdc(double[] w)
    {
        var sw = Stopwatch.StartNew();
        Grid g = LoadGrid(Arg("grid"), w);
        TerrainDualContouring tdc;
        string points = Arg("points");
        if (points != null) {
            PointCloud pc = PointCloud.Load(System.IO.Path.Combine(dataDir, points));
            if (w.Length == 4) pc = pc.Window(w[0], w[1], w[2], w[3]);
            var ground = new List<Vector3d>();
            for (int k = 0; k < pc.P.Length; ++k)
                if (pc.Class[k] == 2) ground.Add(pc.P[k] - origin);
            R["points"] = ground.Count;
            tdc = new TerrainDualContouring(ground);
        } else {
            DMesh3 mesh = g.BuildMesh(origin);
            R["input_tris"] = mesh.TriangleCount;
            tdc = new TerrainDualContouring(mesh);
        }
        R["load_s"] = Secs(sw);
        tdc.CellSize = ArgD("cell", 1);
        tdc.Tolerance = ArgD("tol", 0);
        bool ok = tdc.Compute();
        R["tdc_s"] = Secs(sw);
        R["ok"] = ok;
        if (!ok) return;
        DMesh3 res = tdc.Result;
        R["result_tris"] = res.TriangleCount;
        R["leaf_cells"] = tdc.LeafCells; R["finest_cells"] = tdc.FinestCells; R["skipped_tris"] = tdc.SkippedTriangles;
        R["split_leaves"] = tdc.SplitLeaves; R["removed_tris"] = tdc.RemovedTriangles;
        R["nan_verts"] = NaNVertices(res);
        R["xy_overlaps"] = TerrainVolumeDifference.XYOverlaps(res);
        // vertical error at the grid nodes (2 m inside the window)
        var tree = new DMeshAABBTree3(res, true);
        double top = res.CachedBounds.Max.z + 10, depth = res.CachedBounds.Depth + 20;
        var err = new List<double>();
        int miss = 0, stride = Math.Max(1, (int)Math.Sqrt(g.NX * (double)g.NY / 250000));
        for (int j = 2; j < g.NY - 2; j += stride)
            for (int i = 2; i < g.NX - 2; i += stride) {
                var ray = new Ray3d(new Vector3d(g.X(i), g.Y(j), top) - origin, -Vector3d.AxisZ);
                int tid = tree.FindNearestHitTriangle(ray, depth);
                IntrRay3Triangle3 intr = (tid < 0) ? null : MeshQueries.TriangleIntersection(res, tid, ray);
                if (intr == null || intr.Find() == false) { miss++; continue; }
                err.Add(Math.Abs(ray.PointAt(intr.RayParameter).z - g[i, j]));
            }
        R["missed"] = miss;
        Checks.Stats(err, "dz", R);
        R["check_s"] = Secs(sw);
        AddClosest(g, res);
    }


    // ---------------------------------------------------------------- greedy insertion TIN
    // docs/internal/design/TERRAIN_DGM_TO_TIN.md, method B2 vs TerrainGreedyTIN on the same (procedural) grid: n=, eps=, amp=
    static void TinSpikeCase()
    {
        int n = (int)ArgD("n", 257);
        double eps = ArgD("eps", 0.1), amp = ArgD("amp", 30);
        HeightGrid g = TinSpike.Pit(n, amp, 1);
        R["nodes"] = g.Z.Length;
        var sw = Stopwatch.StartNew();
        var gt = new TerrainGreedyTIN((double[])g.Z.Clone(), n, n, 0, 0, 1) { MaxError = eps };
        gt.Compute();
        R["greedy_vertices"] = gt.Result.VertexCount; R["greedy_s"] = Secs(sw);
        TinSpikeC.ErrorsOfMesh(g, gt.Result, out double gne, out double gse);
        R["greedy_node_error"] = gne; R["greedy_surface_error"] = gse;
        sw.Restart();
        var gr = new TerrainGreedyTIN((double[])g.Z.Clone(), n, n, 0, 0, 1) { MaxError = eps, RemoveVertices = true };
        gr.Compute();
        R["greedy_remove_vertices"] = gr.Result.VertexCount; R["greedy_remove_s"] = Secs(sw);
        TinSpikeC.ErrorsOfMesh(g, gr.Result, out double rne, out double rse);
        R["greedy_remove_node_error"] = rne; R["greedy_remove_surface_error"] = rse;
        foreach (bool surface in new[] { false, true }) {
            TinSpike.Result r = TinSpike.Run(g, eps, surface, ArgD("frac", 0.5));
            string k = surface ? "surface" : "node";
            R[k + "_ok"] = r.Ok; R[k + "_note"] = r.Note;
            R[k + "_vertices"] = r.Vertices; R[k + "_triangles"] = r.Triangles; R[k + "_rounds"] = r.Rounds;
            R[k + "_s"] = r.Seconds; R[k + "_mesh_s"] = r.MeshSeconds; R[k + "_scan_s"] = r.ScanSeconds;
            R[k + "_node_error"] = r.NodeError; R[k + "_surface_error"] = r.SurfaceError; R[k + "_locked_diagonals"] = r.LockedDiagonals;
        }
    }

    // variant (c): greedy selects, QualityMesh2 triangulates with locked breaklines / a hole, a correction pass enforces the surface error
    // n=, eps=, remove=0|1, breaklines=0|1, gaps=0|1, spacing= (breakline vertex spacing in cells)
    static void TinSpikeCCase()
    {
        int n = (int)ArgD("n", 257);
        double eps = ArgD("eps", 0.1), amp = ArgD("amp", 30);
        HeightGrid g = TinSpike.Pit(n, amp, 1);
        int[] hole = null;
        if (Arg("gaps", "0") == "1") {
            hole = new[] { 31, 31, 69, 59 };   // no-data nodes; the hole polygon is one node larger on every side
            for (int j = hole[1]; j <= hole[3]; ++j) for (int i = hole[0]; i <= hole[2]; ++i) g[i, j] = double.NaN;
        }
        var bl = Arg("breaklines", "0") == "1" ? TinSpikeC.Circles(n, ArgD("spacing", 2)) : null;
        R["nodes"] = g.Z.Length; R["valid_nodes"] = g.ValidNodeCount();
        TinSpikeC.Result r = TinSpikeC.Run(g, eps, Arg("remove", "1") == "1", bl, hole, Arg("select", "greedy") == "greedy");
        R["ok"] = r.Ok; R["note"] = r.Note; R["selected_by_greedy"] = r.Selected;
        R["vertices"] = r.Vertices; R["triangles"] = r.Triangles; R["rounds"] = r.Rounds;
        R["round0_surface_error"] = r.Round0Surface; R["round0_node_error"] = r.Round0Node;
        R["surface_error"] = r.SurfaceError; R["node_error"] = r.NodeError;
        R["locked_diagonals"] = r.LockedDiagonals; R["skipped_locks"] = r.SkippedLocks; R["segments"] = r.BreaklineSegments; R["splits"] = r.SplitsDone;
        R["greedy_s"] = r.GreedySeconds; R["mesh_s"] = r.MeshSeconds; R["scan_s"] = r.ScanSeconds; R["spike_s"] = r.TotalSeconds;
    }

    static void GreedyTin(double[] w)
    {
        var sw = Stopwatch.StartNew();
        Grid g = LoadGrid(Arg("grid"), w);
        var z = new double[g.NX * g.NY];
        for (int k = 0; k < z.Length; ++k) z[k] = g.Z[k];
        R["nodes"] = z.Length;
        var gt = new TerrainGreedyTIN(z, g.NX, g.NY, g.X0 - origin.x, g.Y0 - origin.y, g.Dx) { MaxError = ArgD("maxerr", 0.1), RemoveVertices = Arg("remove", "0") == "1" };
        bool ok = gt.Compute();
        R["gtin_s"] = Secs(sw);
        R["ok"] = ok;
        if (!ok) return;
        DMesh3 res = gt.Result;
        R["result_tris"] = res.TriangleCount;
        R["achieved_error"] = gt.AchievedError;
        R["removed_vertices"] = gt.RemovedVertices;
        R["xy_overlaps"] = TerrainVolumeDifference.XYOverlaps(res);
        // vertical error at every DGM node (independent: rays against the result)
        var tree = new DMeshAABBTree3(res, true);
        double top = res.CachedBounds.Max.z + 10, depth = res.CachedBounds.Depth + 20;
        var err = new List<double>();
        int miss = 0;
        for (int j = 0; j < g.NY; ++j)
            for (int i = 0; i < g.NX; ++i) {
                var ray = new Ray3d(new Vector3d(g.X(i), g.Y(j), top) - origin, -Vector3d.AxisZ);
                int tid = tree.FindNearestHitTriangle(ray, depth);
                IntrRay3Triangle3 intr = (tid < 0) ? null : MeshQueries.TriangleIntersection(res, tid, ray);
                if (intr == null || intr.Find() == false) { miss++; continue; }
                err.Add(Math.Abs(ray.PointAt(intr.RayParameter).z - g[i, j]));
            }
        R["missed"] = miss;
        Checks.Stats(err, "dz", R);
        R["check_s"] = Secs(sw);
        AddClosest(g, res);
        sw.Restart();
        if (Arg("fidelity", "0") == "1") {
            // against the TIN of all grid nodes (open: no volume IoU); relative to the window's size (1 km: 1.4e3)
            FidelityFields.Add(g.BuildMesh(origin), res, R, false, 50000, 0);
            R["fidelity_s"] = Secs(sw);
        }
    }


    static void AddClosest(Grid grid, DMesh3 result)
    {
        var sw = Stopwatch.StartNew();
        DMesh3 reference = grid.BuildMesh(origin);
        R["closest_reference_s"] = sw.Elapsed.TotalSeconds;
        R["closest_missing_grid_triangles"] = 2L * (grid.NX - 1) * (grid.NY - 1) - reference.TriangleCount;
        ClosestFields.Add(reference, result, R, int.Parse(Arg("closest_samples", "10000"), CultureInfo.InvariantCulture));
        if ((long)R["closest_missing_grid_triangles"] > 0 && (string)R["closest_status"] == "ok")
            R["closest_status"] = "partial";
    }

    // ---------------------------------------------------------------- offset
    static void Offset(double[] w)
    {
        var sw = Stopwatch.StartNew();
        Grid g = LoadGrid(Arg("grid"), w);
        DMesh3 mesh = g.BuildMesh(origin);
        double d = ArgD("d", 5);
        var off = new TerrainOffset(mesh, d) { CellSize = ArgD("cell", 1) };
        bool ok = off.Compute();
        R["offset_s"] = Secs(sw);
        R["ok"] = ok;
        if (!ok) return;
        DMesh3 res = off.Result;
        R["result_tris"] = res.TriangleCount;
        R["nan_verts"] = NaNVertices(res);
        // distance of the result vertices to the terrain should be |d| (away from the window border,
        // where the offset of the cut-off terrain is not defined)
        var err = new List<double>();
        int wrongSide = 0, n = 0;
        var verts = res.VertexIndices().ToList();
        int stride = Math.Max(1, verts.Count / 20000);
        for (int k = 0; k < verts.Count; k += stride) {
            Vector3d p = res.GetVertex(verts[k]) + origin;
            if (p.x < g.X0 + 2 * Math.Abs(d) || p.x > g.X1 - 2 * Math.Abs(d) || p.y < g.Y0 + 2 * Math.Abs(d) || p.y > g.Y1 - 2 * Math.Abs(d)) continue;
            n++;
            double dist = Checks.DistanceToTIN(g, p, Math.Abs(d) + 2 * g.Dx);
            err.Add(double.IsInfinity(dist) ? double.MaxValue : dist - Math.Abs(d));
            if (Math.Sign(p.z - g.Height(p.x, p.y)) != Math.Sign(d)) wrongSide++;
        }
        R["checked_verts"] = n;
        R["wrong_side"] = wrongSide;
        Checks.Stats(err, "dist_err", R);
        R["check_s"] = Secs(sw);
    }


    // ---------------------------------------------------------------- safety lines
    // ---------------------------------------------------------------- slope
    static void SlopeCase()
    {
        string kind = Arg("toe", "ngon");
        int n = (int)ArgD("n", 24);
        double r = ArgD("r", 200), h = ArgD("h", 60), tol = ArgD("tol", 0.01), ratio = ArgD("ratio", 1);
        Vector3d c = Arg("coords", "utm") == "utm" ? new Vector3d(327000.25, 5642000.5, 80) : new Vector3d(0, 0, 80);
        // (cx, cy, cz: the toe's centre and height, eg on the Hambach DGM with terrain=dgm)
        c = new Vector3d(ArgD("cx", c.x), ArgD("cy", c.y), ArgD("cz", c.z));
        var pts = new List<Vector3d>();
        if (kind == "edge") {
            // one open toe edge of length 2 r along x, the slope on its left (+y)
            pts.Add(c + new Vector3d(-r, 0, 0)); pts.Add(c + new Vector3d(r, 0, 0));
        } else if (kind == "lshape") {
            foreach (var p in new[] { (0.0, 0.0), (2.0, 0.0), (2.0, 0.6), (0.6, 0.6), (0.6, 2.0), (0.0, 2.0) }) pts.Add(c + new Vector3d(r * p.Item1, r * p.Item2, 0));
        } else {
            for (int i = 0; i < n; ++i) {
                double a = 2 * Math.PI * i / n, rr = (kind == "wavy") ? r * (1 + 0.15 * Math.Sin(5 * a)) : r;
                double z = (kind == "wavy") ? 4 * Math.Sin(3 * a) : 0;
                pts.Add(c + new Vector3d(rr * Math.Cos(a), rr * Math.Sin(a), z));
            }
        }
        var toe = kind == "edge" ? SlopeToe.Constant(pts, false, SlopeToe.Sides.Left, SlopeSpec.Ratio(ratio))
                                 : SlopeToe.Constant(pts, true, SlopeToe.Sides.Outside, SlopeSpec.Ratio(ratio));
        var d = new TerrainSlopeDesign() { Toes = new List<SlopeToe> { toe }, HeightLimit = c.z + h, Tolerance = tol, SlopeMargin = double.Parse(Arg("margin", "1e-6"), CultureInfo.InvariantCulture) };
        // ramp=1 (TERRAIN_RAMPS.md, R1; ngon or wavy toe): a ramp from toe vertex 0 around the pit (rampsegs path segments, one
        // per toe vertex, counter-clockwise: each bend turns away from the road), grade % rampgrade, width rampwidth, leaving
        // the toe at rampleave x the grade over the slope; the road on the right, outside the pit
        if (ArgD("ramp", 0) != 0 && kind != "edge" && kind != "lshape") {
            double g = ArgD("rampgrade", 8) / 100, leave = ArgD("rampleave", 1.5), s = 1 / ratio;
            int segs = (int)ArgD("rampsegs", n / 3);
            var path = new List<Vector2d>() { pts[0].xy };
            double arc = 0;
            for (int k = 1; k <= segs; ++k) {
                Vector2d prev = path[path.Count - 1], dir = (pts[k % n].xy - c.xy).Normalized;
                // (the radius grows so that the path stays leave x the grade's reach outside the toe)
                Vector2d toeK = pts[k % n].xy;
                Vector2d q = toeK + dir * (leave * g * (arc + toeK.Distance(prev)) / s);
                arc += q.Distance(prev);
                path.Add(q);
            }
            d.Ramps.Add(new SlopeRamp() { Toe = 0, Path = path, Grade = SlopeSpec.Percent(100 * g), Width = ArgD("rampwidth", 10), Side = SlopeToe.Sides.Right });
            R["ramp_segments"] = segs; R["ramp_length"] = arc;
        }
        // terrain=wave (phase 1b): a grid terrain around the pit, h above the toe with a wave of amp, spacing tgrid;
        // the catch lines and (composite=1) the composite terrain
        if (Arg("terrain", "none") == "dgm") {
            // terrain=dgm (Hambach, fetch_data.py): the grid 'grid' (default dgm2022) around the toe, out to 'reach'
            // metres, every 'tstride'-th node
            var sw0 = Stopwatch.StartNew();
            Grid g = Grid.Load(System.IO.Path.Combine(dataDir, Arg("grid", "dgm2022")));
            double reach = ArgD("reach", 400);
            int st = (int)ArgD("tstride", 2);
            var box = new AxisAlignedBox2d(pts[0].xy, pts[0].xy);
            foreach (var p in pts) box.Contain(p.xy);
            box.Expand(reach);
            int i0 = Math.Max(0, (int)Math.Ceiling((box.Min.x - g.X0) / g.Dx)), i1 = Math.Min(g.NX - 1, (int)Math.Floor((box.Max.x - g.X0) / g.Dx));
            int j0 = Math.Max(0, (int)Math.Ceiling((box.Min.y - g.Y0) / g.Dx)), j1 = Math.Min(g.NY - 1, (int)Math.Floor((box.Max.y - g.Y0) / g.Dx));
            int nx = (i1 - i0) / st, ny = (j1 - j0) / st;
            var terrain = new DMesh3();
            for (int j = 0; j <= ny; ++j)
                for (int i = 0; i <= nx; ++i)
                    terrain.AppendVertex(new Vector3d(g.X(i0 + i * st), g.Y(j0 + j * st), g[i0 + i * st, j0 + j * st]));
            for (int j = 0; j < ny; ++j)
                for (int i = 0; i < nx; ++i) {
                    int v = j * (nx + 1) + i;
                    terrain.AppendTriangle(v, v + 1, v + nx + 2); terrain.AppendTriangle(v, v + nx + 2, v + nx + 1);
                }
            d.Terrain = terrain; d.HeightLimit = double.NaN;
            d.BuildComposite = ArgD("composite", 1) != 0;
            if (ArgD("composite", 1) == 2) d.CompositeKind = TerrainSlopeDesign.CompositeKinds.Replacement;
            R["terrain_tris"] = terrain.TriangleCount; R["terrain_load_s"] = Secs(sw0);
            if (ArgD("time_terrain_check", 0) != 0) { TerrainVolumeDifference.XYOverlaps(terrain); R["terrain_xyoverlaps_s"] = Secs(sw0); }
            R["terrain_zmin"] = terrain.Vertices().Min(v => v.z); R["terrain_zmax"] = terrain.Vertices().Max(v => v.z);
        }
        if (Arg("terrain", "none") == "wave") {
            double amp = ArgD("amp", 0.2 * h), spacing = ArgD("tgrid", 5), reach = (h + amp) * ratio * 1.2 + 2 * spacing;
            var box = new AxisAlignedBox2d(pts[0].xy, pts[0].xy);
            foreach (var p in pts) box.Contain(p.xy);
            box.Expand(reach);
            int nx = (int)Math.Ceiling(box.Width / spacing), ny = (int)Math.Ceiling(box.Height / spacing);
            var terrain = new DMesh3();
            for (int j = 0; j <= ny; ++j)
                for (int i = 0; i <= nx; ++i) {
                    double x = box.Min.x + box.Width * i / nx, y = box.Min.y + box.Height * j / ny;
                    double z = c.z + h + amp * Math.Sin(0.7 * (x - c.x) / r) * Math.Cos(0.9 * (y - c.y) / r);
                    terrain.AppendVertex(new Vector3d(x, y, z));
                }
            for (int j = 0; j < ny; ++j)
                for (int i = 0; i < nx; ++i) {
                    int v = j * (nx + 1) + i;
                    terrain.AppendTriangle(v, v + 1, v + nx + 2); terrain.AppendTriangle(v, v + nx + 2, v + nx + 1);
                }
            d.Terrain = terrain; d.HeightLimit = double.NaN;
            d.BuildComposite = ArgD("composite", 1) != 0;
            if (ArgD("composite", 1) == 2) d.CompositeKind = TerrainSlopeDesign.CompositeKinds.Replacement;
            R["terrain_tris"] = terrain.TriangleCount;
        }
        // repeat=N: N runs on the same instance (the first includes the JIT); slope_s is the last, slope_first_s the first
        int repeat = Math.Max(1, (int)ArgD("repeat", 1));
        // localframe=1: TerrainSlopeDesign.LocalFrame (docs/internal/design/TERRAIN.md 5.8.1)
        d.LocalFrame = ArgD("localframe", 0) != 0;
        // (allocations and collections of the design: the cost probe of LocalFrame, TERRAIN.md 5.8.1)
        int gc0 = GC.CollectionCount(0), gc1 = GC.CollectionCount(1), gc2 = GC.CollectionCount(2);
        long alloc = GC.GetTotalAllocatedBytes(false);
        var sw = Stopwatch.StartNew();
        bool ok = d.Compute();
        R["slope_s"] = Secs(sw);
        R["alloc_mb"] = (GC.GetTotalAllocatedBytes(false) - alloc) / 1048576.0;
        R["gc0"] = GC.CollectionCount(0) - gc0; R["gc1"] = GC.CollectionCount(1) - gc1; R["gc2"] = GC.CollectionCount(2) - gc2;
        if (repeat > 1) {
            R["slope_first_s"] = R["slope_s"];
            var times = new List<double>();
            for (int i = 1; i < repeat; ++i) { sw.Restart(); ok = d.Compute(); times.Add(Secs(sw)); }
            times.Sort();
            R["slope_s"] = times[times.Count / 2]; R["slope_warm_min_s"] = times[0];
        }
        R["ok"] = ok; R["slope_status"] = d.Status.ToString(); R["message"] = d.Message;
        if (d.Ramps.Count > 0 && ok) {
            R["road_tris"] = d.SlopeSurface.TriangleIndices().Count(t => d.Pieces[d.SlopeSurface.GetTriangleGroup(t)].Kind == SlopePiece.Kinds.Road);
            R["ramp_wall_tris"] = d.SlopeSurface.TriangleIndices().Count(t => d.Pieces[d.SlopeSurface.GetTriangleGroup(t)].Kind == SlopePiece.Kinds.RampWall);
        }
        R["toe_points"] = pts.Count; R["attempts"] = d.Attempts; R["realizations"] = d.Realizations;
        foreach (var kv in d.PhaseSeconds) R["phase_" + kv.Key + "_s"] = kv.Value;
        R["predicates"] = d.PredicateCalls; R["exact_predicates"] = d.ExactFallbacks; R["exact_constructions"] = d.ExactConstructions;
        // (diagnostics of the band repair, TERRAIN.md 5.4: internal fields, read by reflection)
        foreach (string f in new[] { "BandMerges", "MaxMergeDistance", "MergedPositions", "NeedleFlips", "CapRounds" }) {
            var fi = typeof(TerrainSlopeDesign).GetField(f, System.Reflection.BindingFlags.Instance | System.Reflection.BindingFlags.NonPublic);
            if (fi != null) R[f] = fi.GetValue(d);
        }
        // (FNV-1a over the vertices' bits and the triangles: equal hashes, equal outputs bit for bit)
        Func<DMesh3, string> hash = (m) => {
            if (m == null) return "null";
            ulong h = 14695981039346656037UL;
            Action<long> mix = (x) => { for (int i = 0; i < 8; ++i) { h ^= (ulong)((x >> (8 * i)) & 0xff); h *= 1099511628211UL; } };
            foreach (int v in m.VertexIndices()) { var p = m.GetVertex(v); mix(v); mix(BitConverter.DoubleToInt64Bits(p.x)); mix(BitConverter.DoubleToInt64Bits(p.y)); mix(BitConverter.DoubleToInt64Bits(p.z)); }
            foreach (int t in m.TriangleIndices()) { var tv = m.GetTriangle(t); mix(t); mix(tv.a); mix(tv.b); mix(tv.c); mix(m.GetTriangleGroup(t)); }
            return h.ToString("x16");
        };
        R["hash_surface"] = hash(d.SlopeSurface); R["hash_region"] = hash(d.SlopeRegion); R["hash_composite"] = hash(d.Composite ?? d.Replacement);
        R["min_feature"] = d.UsedMinFeatureSize;
        if (d.LocalFrame) {
            R["local_origin_x"] = d.UsedOrigin.x; R["local_origin_y"] = d.UsedOrigin.y; R["local_fallback"] = d.LocalFrameFallback;
        }
        R["toe_lowering"] = d.UsedToeLowering; R["slope_margin"] = d.UsedSlopeMargin; R["facet_angle"] = d.FacetAngle; R["max_slope_ratio"] = d.MaxSlopeRatio;
        if (d.Terrain != null) {
            R["catch_lines"] = d.CatchLines.Count; R["catch_points"] = d.CatchLines.Sum(l => l.Points.Count);
            R["catch_closed"] = d.CatchLines.Count(l => l.Closed);
            // (Replacement: checked as the full composite, joined with the terrain triangles not replaced, outside the timing)
            DMesh3 joined = d.Composite;
            if (d.Replacement != null) {
                R["replacement_tris"] = d.Replacement.TriangleCount; R["replaced_terrain_tris"] = d.ReplacedTerrainTriangles.Count;
                joined = new DMesh3(d.Replacement);
                var replaced = new HashSet<int>(d.ReplacedTerrainTriangles);
                var at = new Dictionary<int, int>();
                Func<int, int> jv = (tv) => {
                    int o = d.TerrainCompositeVertices[tv];
                    if (o >= 0) return o;
                    if (at.TryGetValue(tv, out o) == false) { o = joined.AppendVertex(d.Terrain.GetVertex(tv)); at[tv] = o; }
                    return o;
                };
                foreach (int t in d.Terrain.TriangleIndices()) {
                    if (replaced.Contains(t)) continue;
                    Index3i tv = d.Terrain.GetTriangle(t);
                    if (joined.AppendTriangle(jv(tv.a), jv(tv.b), jv(tv.c)) < 0) R["join_failures"] = 1;
                }
            }
            if (joined != null) {
                R["composite_tris"] = joined.TriangleCount; R["region_tris"] = d.SlopeRegion.TriangleCount;
                var swc = Stopwatch.StartNew();
                R["composite_overlaps"] = TerrainVolumeDifference.XYOverlaps(joined);
                int rp = 0;
                foreach (int t in d.SlopeRegion.TriangleIndices()) {
                    Vector3d a = Vector3d.Zero, b = Vector3d.Zero, q = Vector3d.Zero;
                    d.SlopeRegion.GetTriVertices(t, ref a, ref b, ref q);
                    SlopePiece p = d.Pieces[d.SlopeRegion.GetTriangleGroup(t)];
                    if (p.Kind == SlopePiece.Kinds.Slope ? Slope.IsSupportedBy(a, b, q, p.P0, p.P1, p.Spec) : Slope.IsNotSteeper(a, b, q, p.Spec)) rp++;
                }
                R["region_oracle_pass"] = rp; R["composite_check_s"] = Secs(swc);
                // RoundToGrid's upper bound (ROADMAP): the slope region's and the slope surface's coordinates rounded to
                // grids (round=w1,w2,...), the exact checks again: how many triangles flip, degenerate, get steeper or
                // lose their support
                foreach (string ws in (Arg("round") ?? "").Split(',', StringSplitOptions.RemoveEmptyEntries)) {
                    double gw = double.Parse(ws, CultureInfo.InvariantCulture);
                    // (z to nearest, or down: a cut surface's plane only lowers, which keeps the support)
                    bool zdown = Arg("zround", "nearest") == "down";
                    Func<Vector3d, Vector3d> rnd = (v) => new Vector3d(Math.Round(v.x / gw) * gw, Math.Round(v.y / gw) * gw, (zdown ? Math.Floor(v.z / gw) : Math.Round(v.z / gw)) * gw);
                    foreach (var kv in new[] { new KeyValuePair<string, DMesh3>("region", d.SlopeRegion), new KeyValuePair<string, DMesh3>("surface", d.SlopeSurface) }) {
                        int flipped = 0, steeper = 0, unsupported = 0, nt = 0;
                        foreach (int t in kv.Value.TriangleIndices()) {
                            Vector3d a = Vector3d.Zero, b = Vector3d.Zero, q = Vector3d.Zero;
                            kv.Value.GetTriVertices(t, ref a, ref b, ref q);
                            SlopePiece p = d.Pieces[kv.Value.GetTriangleGroup(t)];
                            if (p.Direction == TerrainSlopeDesign.Directions.Fill) continue;
                            nt++;
                            int o0 = ExactPredicates.Orient2d(a.xy, b.xy, q.xy);
                            Vector3d ra = rnd(a), rb = rnd(b), rq = rnd(q);
                            int o1 = ExactPredicates.Orient2d(ra.xy, rb.xy, rq.xy);
                            if (o1 == 0 || o1 != o0) { flipped++; continue; }
                            if (Slope.IsNotSteeper(ra, rb, rq, p.Spec) == false) steeper++;
                            else if (Slope.IsPlaneOnOrBelow(ra, rb, rq, p.P0) == false || Slope.IsPlaneOnOrBelow(ra, rb, rq, p.P1) == false) unsupported++;
                        }
                        R[$"round_{ws}_{kv.Key}"] = $"{nt} tris: {flipped} flipped or degenerate, {steeper} steeper, {unsupported} unsupported";
                    }
                }
            }
        }
        if (!ok) return;
        DMesh3 m = d.SlopeSurface;
        R["triangles"] = m.TriangleCount; R["vertices"] = m.VertexCount;
        // the oracle on every triangle, timed separately (O1 of TERRAIN.md 7; a ramp's road and wall triangles: not steeper
        // than their spec, their support is the library's check against the road polygon)
        sw.Restart();
        int pass = 0;
        foreach (int t in m.TriangleIndices()) {
            Vector3d a = Vector3d.Zero, b = Vector3d.Zero, q = Vector3d.Zero;
            m.GetTriVertices(t, ref a, ref b, ref q);
            SlopePiece p = d.Pieces[m.GetTriangleGroup(t)];
            if (p.Kind == SlopePiece.Kinds.Slope ? Slope.IsSupportedBy(a, b, q, p.P0, p.P1, p.Spec) : Slope.IsNotSteeper(a, b, q, p.Spec)) pass++;
        }
        double os = Secs(sw);
        R["oracle_s"] = os; R["oracle_us_per_triangle"] = 1e6 * os / Math.Max(1, m.TriangleCount); R["oracle_pass"] = pass;
        R["height_field_overlaps"] = TerrainVolumeDifference.XYOverlaps(m);
    }

    static void Safety(double[] w)
    {
        var sw = Stopwatch.StartNew();
        Grid g = LoadGrid(Arg("grid"), w);
        DMesh3 terrain = g.BuildMesh(origin);
        if (Arg("terrain", "grid") == "tdc")
            terrain = Simplify(terrain, g.Dx, ArgD("tol", 0.05));
        R["terrain_tris"] = terrain.TriangleCount;
        R["terrain_s"] = Secs(sw);
        var bl = new TerrainBreakLines(terrain) { MinAngle = ArgD("angle", 20) };
        bl.Compute();
        R["breaklines_s"] = Secs(sw);
        R["crests"] = bl.Crests.Count; R["toes"] = bl.Toes.Count;
        R["crest_length"] = bl.Crests.Sum(l => Length(l));
        R["toe_length"] = bl.Toes.Sum(l => Length(l));
        double d = ArgD("d", 5);
        string mode = Arg("mode", "horizontal");
        var sl = new TerrainSafetyLines(terrain, bl.Crests, d) {
            Mode = (mode == "surface") ? TerrainSafetyLines.Modes.AlongSurface : (mode == "guaranteed") ? TerrainSafetyLines.Modes.Guaranteed : TerrainSafetyLines.Modes.Horizontal
        };
        bool ok = sl.Compute();
        R["safety_s"] = Secs(sw);
        R["ok"] = ok;
        R["lines"] = sl.Lines.Count;
        R["line_length"] = sl.Lines.Sum(l => Length(l));
        int nanPts = sl.Lines.Sum(l => l.Count(p => !(p.x + p.y + p.z).IsFinite()));
        R["nan_points"] = nanPts;
        R["remeshed_tris"] = sl.RemeshedTerrain?.TriangleCount ?? -1;
        R["geodesic_ok"] = sl.Geodesic?.Distance != null;
        if (mode == "guaranteed") {
            R["certified"] = sl.Certified; R["uncertified_segments"] = sl.UncertifiedSegments; R["min_line_distance"] = sl.MinLineDistance; R["steiner_points"] = sl.UsedSteinerPoints; R["max_excess"] = sl.MaxExcess;
            var ex = new List<double>();
            for (int li = 0; li < sl.Lines.Count; ++li)
                for (int k = 0; k < sl.Lines[li].Count; ++k) ex.Add(sl.Excess[li][k]);
            Checks.Stats(ex, "excess", R);
            R["excess_gt_tol"] = ex.Count(e => !(e <= 0.2));
        }

        // checks in world coordinates, away from the window border (2 d)
        var sources = bl.Crests.Select(l => l.Select(p => p + origin).ToList()).ToList();
        var lines = sl.Lines.Select(l => l.Select(p => p + origin).ToList()).ToList();
        Func<Vector3d, bool> inside = (p) => p.x > g.X0 + 2 * d && p.x < g.X1 - 2 * d && p.y > g.Y0 + 2 * d && p.y < g.Y1 - 2 * d;
        var hd = new Checks.HorizontalDistance(sources, 2 * d);
        var hErr = new List<double>();
        var onTerrain = new List<double>();
        var linePts = lines.SelectMany(l => l).Where(inside).ToList();
        foreach (Vector3d p in linePts) {
            hErr.Add(hd.Distance(p.xy, 4 * d) - d);
            if (Arg("terrain", "grid") == "grid") onTerrain.Add(Math.Abs(p.z - g.Height(p.x, p.y)));
        }
        Checks.Stats(hErr, "hdist_err", R);
        Checks.Stats(onTerrain, "line_dz", R);
        // coverage: source points (every 1 m) without a line point within d + 1 m horizontally
        var lineHd = new Checks.HorizontalDistance(lines, 2 * d);
        int srcN = 0, uncovered = 0;
        foreach (var l in sources)
            foreach (Vector3d p in Densify(l, 1.0)) {
                if (!inside(p)) continue;
                srcN++;
                if (double.IsInfinity(lineHd.Distance(p.xy, d + 1))) uncovered++;
            }
        R["source_pts"] = srcN; R["source_pts_uncovered"] = uncovered;
        R["check_h_s"] = Secs(sw);

        if ((mode == "surface" || mode == "guaranteed") && Arg("terrain", "grid") == "grid") {
            // shortest surface paths on the grid TIN from the densified crests: an upper bound (up to
            // about 1%) of the distance along the surface; line points with dijkstra < d are too close
            var srcPts = sources.SelectMany(l => Densify(l, 0.25 * g.Dx)).ToList();
            Grid dij = Checks.SurfaceDijkstra(g, srcPts);
            R["dijkstra_s"] = Secs(sw);
            var gErr = new List<double>();
            var eErr = new List<double>();
            var srcHash = new PointHashGrid3d<int>(d, -1);
            for (int k = 0; k < srcPts.Count; ++k) srcHash.InsertPointUnsafe(k, srcPts[k]);
            int tooClose = 0;
            foreach (Vector3d p in linePts) {
                double gd = Checks.SurfaceBound(g, dij, p.x, p.y);
                if (double.IsNaN(gd)) continue;
                gErr.Add(gd - d);
                if (gd < d) tooClose++;
                var near = srcHash.FindNearestInRadius(p, 4 * d, (k) => srcPts[k].Distance(p));
                eErr.Add(near.Key >= 0 ? near.Value - d : double.MaxValue);
            }
            R["surface_too_close"] = tooClose;
            Checks.Stats(gErr, "surface_err", R);       // dijkstra distance - d
            Checks.Stats(eErr, "euclid_err", R);        // straight 3D distance - d (a lower bound)
            R["check_s_s"] = Secs(sw);
        }
    }

    static double Length(List<Vector3d> l) { double s = 0; for (int i = 1; i < l.Count; ++i) s += l[i].Distance(l[i - 1]); return s; }

    static IEnumerable<Vector3d> Densify(List<Vector3d> l, double step)
    {
        if (l.Count == 1) yield return l[0];
        for (int i = 0; i + 1 < l.Count; ++i) {
            int n = Math.Max(1, (int)Math.Ceiling(l[i].Distance(l[i + 1]) / step));
            for (int k = 0; k < n; ++k) yield return Vector3d.Lerp(l[i], l[i + 1], (double)k / n);
        }
        if (l.Count > 1) yield return l[l.Count - 1];
    }


    // ---------------------------------------------------------------- geodesic
    static void Geodesic(double[] w)
    {
        var sw = Stopwatch.StartNew();
        Grid g = LoadGrid(Arg("grid"), w);
        DMesh3 mesh = g.BuildMesh(origin);       // vertex i + NX j (no no-data in the data used)
        if (mesh.VertexCount != g.NX * g.NY) throw new Exception("grid with no data");
        R["verts"] = mesh.VertexCount;
        var src = new List<int>();
        if (Arg("src", "center") == "center") {
            src.Add(g.NX / 2 + g.NX * (g.NY / 2));
        } else {
            var bl = new TerrainBreakLines(mesh);
            bl.Compute();
            foreach (var l in bl.CrestVertices) src.AddRange(l);
        }
        R["sources"] = src.Count;
        var geo = new MeshGeodesicDistance(mesh) { TimeFactor = ArgD("tf", 1) };
        bool ok = geo.Compute(src);
        R["geodesic_s"] = Secs(sw);
        R["ok"] = ok;
        if (!ok) return;
        var srcPts = src.Select(v => mesh.GetVertex(v) + origin).ToList();
        Grid dij = Checks.SurfaceDijkstra(g, srcPts);
        R["dijkstra_s"] = Secs(sw);
        var rel = new List<double>();
        int nan = 0, belowEuclid = 0, n = 0;
        var srcHash = new PointHashGrid3d<int>(10, -1);
        for (int k = 0; k < srcPts.Count; ++k) srcHash.InsertPointUnsafe(k, srcPts[k]);
        for (int v = 0; v < mesh.VertexCount; ++v) {
            double h = geo.Distance[v], r = dij.Z[v];
            if (double.IsNaN(h)) { nan++; continue; }
            if (!(r > 10)) continue;
            n++;
            rel.Add((h - r) / r);
            // the straight 3D distance is a lower bound of the geodesic distance; the documented accuracy
            // of the heat method is about 2% plus half an edge length
            if (srcPts.Count == 1) {
                double e = (mesh.GetVertex(v) + origin).Distance(srcPts[0]);
                if (h < 0.98 * e - 0.5 * g.Dx * 1.2) belowEuclid++;
            }
        }
        R["nan"] = nan;
        R["below_euclid_beyond_accuracy"] = belowEuclid;
        Checks.Stats(rel, "rel_err", R);
        R["check_s"] = Secs(sw);
    }


    // ---------------------------------------------------------------- ground filter
    static void Csf(double[] w)
    {
        var sw = Stopwatch.StartNew();
        PointCloud pc = PointCloud.Load(System.IO.Path.Combine(dataDir, Arg("points")));
        if (w.Length == 4) pc = pc.Window(w[0], w[1], w[2], w[3]);
        Grid dgm = Grid.Load(System.IO.Path.Combine(dataDir, Arg("grid")));
        if (Arg("coords", "utm") == "local" && w.Length != 4)
            origin = new Vector3d(Math.Floor(dgm.X0), Math.Floor(dgm.Y0), 0);
        var pts = pc.P.Select(p => p - origin).ToArray();
        R["points"] = pts.Length;
        R["load_s"] = Secs(sw);
        var csf = new ClothSimulationFilter(pts) {
            ClothResolution = ArgD("res", 1), ClassThreshold = ArgD("threshold", 0.5), Rigidness = (int)ArgD("rigidness", 2)
        };
        bool ok = csf.Compute();
        R["csf_s"] = Secs(sw);
        R["ok"] = ok;
        R["iterations"] = csf.Iterations;
        if (!ok) return;
        // confusion against the LAS classes: ground = 2, non-ground = 1 (unclassified: vegetation, buildings,
        // vehicles); class 20 is reported separately (mostly near the ground), 26 (synthetic) and 18 (noise) too
        var perClass = new Dictionary<int, int[]>();
        for (int k = 0; k < pts.Length; ++k) {
            int c = pc.Class[k];
            if (!perClass.ContainsKey(c)) perClass[c] = new int[2];
            perClass[c][csf.IsGround[k] ? 1 : 0]++;
        }
        foreach (var kv in perClass) { R["class" + kv.Key + "_n"] = kv.Value[0] + kv.Value[1]; R["class" + kv.Key + "_as_ground"] = kv.Value[1]; }
        long tp = perClass.ContainsKey(2) ? perClass[2][1] : 0, fn = perClass.ContainsKey(2) ? perClass[2][0] : 0;
        long fp = perClass.ContainsKey(1) ? perClass[1][1] : 0, tn = perClass.ContainsKey(1) ? perClass[1][0] : 0;
        double nn = tp + fn + fp + tn;
        R["type1"] = fn / (double)Math.Max(1, tp + fn);        // ground rejected
        R["type2"] = fp / (double)Math.Max(1, fp + tn);        // non-ground accepted
        R["total_error"] = (fn + fp) / Math.Max(1, nn);
        double po = (tp + tn) / nn, pe = ((tp + fn) * (double)(tp + fp) + (fp + tn) * (double)(fn + tn)) / (nn * nn);
        R["kappa"] = (po - pe) / (1 - pe);
        // against the DGM (independent of the classes): accepted points more than 0.5 m above the terrain,
        // rejected points within 0.15 m of it
        int acceptedHigh = 0, rejectedOnGround = 0, accepted = 0, rejected = 0;
        for (int k = 0; k < pts.Length; ++k) {
            double h = pc.P[k].z - dgm.Height(pc.P[k].x, pc.P[k].y);
            if (double.IsNaN(h)) continue;
            if (csf.IsGround[k]) { accepted++; if (h > 0.5) acceptedHigh++; } else { rejected++; if (Math.Abs(h) < 0.15) rejectedOnGround++; }
        }
        R["accepted"] = accepted; R["accepted_above_dgm_0_5"] = acceptedHigh;
        R["rejected"] = rejected; R["rejected_on_dgm_0_15"] = rejectedOnGround;
        R["check_s"] = Secs(sw);
    }
}

static class Ext
{
    public static bool IsFinite(this double v) { return !double.IsNaN(v) && !double.IsInfinity(v); }
}
