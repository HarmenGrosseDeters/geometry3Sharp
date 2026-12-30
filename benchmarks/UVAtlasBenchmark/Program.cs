// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.IO;
using System.Linq;
using System.Text.Json;
using g3;

/// <summary>
/// UVAtlasGenerator on one mesh (Thingi10K, see fetch_data.py), one JSON line: status, time, components flattened
/// with cones against chart segmentation, charts per method, coverage, seam length, overlaps, distortion.
/// Usage: dotnet UVAtlasBenchmark.dll mesh [auto|charts|cones|single]
///        dotnet UVAtlasBenchmark.dll to-obj mesh out.obj      input for an external atlas tool
///        dotnet UVAtlasBenchmark.dll atlas mesh out.obj       UVAtlasGenerator (Auto, defaults), atlas as OBJ + time
///        dotnet UVAtlasBenchmark.dll evaluate mesh uv.obj|- --tool name --ms ms --status s   (same metrics for every tool)
///        dotnet UVAtlasBenchmark.dll chart-ab mesh     per atlas chart: LSCM against SpectralConformalParameterization
/// </summary>
static class Program
{
    static int Main(string[] args)
    {
        if (args.Length > 0 && args[0] == "to-obj") return ToObj(args);
        if (args.Length > 0 && args[0] == "atlas") return Atlas(args);
        if (args.Length > 0 && args[0] == "evaluate") return Evaluate(args);
        if (args.Length > 0 && args[0] == "chart-ab") return ChartAB(args);
        if (args.Length > 0 && args[0] == "web-to-obj") return WebToObj(args);
        if (args.Length > 0 && args[0] == "web-diagnose") return WebDiagnose(args);
        var r = new Dictionary<string, object>();
        r["file"] = Path.GetFileName(args[0]);
        string method = args.Length > 1 ? args[1] : "auto";
        r["method"] = method;
        try {
            DMesh3 mesh = LoadMesh(args[0], out string loadError);
            if (mesh == null) {
                r["status"] = "load_failed"; r["error"] = loadError;
                Emit(r); return 0;
            }
            r["faces"] = mesh.TriangleCount;
            r["verts"] = mesh.VertexCount;
            double area = 0;
            foreach (int tid in mesh.TriangleIndices())
                area += mesh.GetTriArea(tid);
            r["area"] = area;

            var gen = new UVAtlasGenerator(mesh);
            gen.Method = method == "charts" ? UVAtlasGenerator.Methods.Charts : method == "cones" ? UVAtlasGenerator.Methods.Cones
                : method == "single" ? UVAtlasGenerator.Methods.SingleChart : UVAtlasGenerator.Methods.Auto;
            var sw = Stopwatch.StartNew();
            gen.Compute();
            r["ms"] = sw.Elapsed.TotalMilliseconds;
            r["status"] = gen.Status.ToString();
            // Error can keep the message of a path that a fallback then replaced: only reported on failure
            if (gen.Status != UVAtlasStatus.Success)
                r["error"] = gen.Error;
            r["components"] = gen.ComponentCount;
            r["cone_components"] = gen.ConeComponents;
            r["cones"] = gen.ConeCount;
            AddConeAttempts(r, gen);
            r["charts"] = gen.ChartCount;
            r["charts_over_limit"] = gen.ChartsOverLimit;
            var byMethod = new Dictionary<string, int>();
            var trisByMethod = new Dictionary<string, int>();
            foreach (var c in gen.Charts) {
                string m = c.Method ?? "none";
                byMethod[m] = byMethod.TryGetValue(m, out int n) ? n + 1 : 1;
                trisByMethod[m] = trisByMethod.TryGetValue(m, out int t) ? t + c.Triangles : c.Triangles;
            }
            r["chart_methods"] = byMethod;
            r["chart_method_triangles"] = trisByMethod;
            r["coverage"] = gen.Coverage;
            r["seam_rel"] = area > 0 ? gen.SeamLength / Math.Sqrt(area) : 0;
            if (gen.Overlap != null) {
                r["overlap_pairs"] = gen.Overlap.OverlappingPairs;
                r["inverted"] = gen.Overlap.InvertedTriangles;
                r["degenerate_uv"] = gen.Overlap.DegenerateTriangles;
            }
            r["collapsed"] = gen.CollapsedTriangleCount;
            r["float_defects"] = gen.FloatRoundingDefects;
            var d = gen.Distortion;
            if (d != null) {
                r["mean_conformal"] = d.MeanConformal;
                r["max_conformal"] = d.MaxConformal;
                r["mean_area"] = d.MeanAreaDistortion;
                r["max_area"] = d.MaxAreaDistortion;
                r["mean_angle_deg"] = d.MeanAngleError * 180 / Math.PI;
            }
            if (gen.AtlasMesh != null && gen.UV != null) {
                // triangle quality (Verdict metrics) in 3D and of the UV triangles, and the topology of the atlas
                // mesh: every chart should be a disc (genus 0, one boundary loop)
                gen.AtlasMesh.Let(m => r["q3d"] = FidelityFields.Quality(gs.TriangleQualityStatistics.Compute(m)));
                var flat = new DMesh3(gen.AtlasMesh, false, MeshComponents.None);
                foreach (int vid in flat.VertexIndices())
                    flat.SetVertex(vid, new Vector3d(gen.UV[vid].x, gen.UV[vid].y, 0));
                r["quv"] = FidelityFields.Quality(gs.TriangleQualityStatistics.Compute(flat));
                r["atlas_topo"] = FidelityFields.Topology(gs.MeshTopologySummary.Compute(gen.AtlasMesh));
            }
        } catch (Exception e) {
            r["status"] = "exception";
            r["error"] = e.GetType().Name + ": " + e.Message;
        }
        Emit(r);
        return 0;
    }

    static void Let<T>(this T t, Action<T> f) => f(t);

    /// <summary> the mesh of a file (all its meshes appended), or null with the reader's message </summary>
    static DMesh3 LoadMesh(string path, out string error)
    {
        error = null;
        DMesh3Builder builder = new DMesh3Builder();
        IOReadResult rr = StandardMeshReader.ReadFile(path, new ReadOptions(), builder);
        if (rr.code != IOCode.Ok || builder.Meshes.Count == 0) {
            error = rr.message;
            return null;
        }
        DMesh3 mesh = builder.Meshes[0];
        for (int i = 1; i < builder.Meshes.Count; ++i)
            MeshEditor.Append(mesh, builder.Meshes[i]);
        return mesh;
    }

    /// <summary>
    /// to-obj mesh out.obj: the input as OBJ (vertices in id order, faces in triangle id order), the input of xatlas
    /// and the reference of evaluate.
    /// </summary>
    static int ToObj(string[] args)
    {
        DMesh3 mesh = LoadMesh(args[1], out string error);
        if (mesh == null) {
            Console.Error.WriteLine("load failed: " + error);
            return 1;
        }
        UvEvaluation.WriteInput(args[2], mesh);
        return 0;
    }

    // cone attempts (also the discarded ones): the trace is [cones, max |log scale factor|] per solve of the cone placement
    static void AddConeAttempts(Dictionary<string, object> r, UVAtlasGenerator gen)
    {
        r["cone_attempts"] = gen.ConeAttempts.ConvertAll(a => new Dictionary<string, object> {
            ["triangles"] = a.Triangles, ["cones"] = a.Cones, ["accepted"] = a.Accepted, ["injective"] = a.Injective,
            ["within_limits"] = a.WithinLimits, ["ms"] = a.Milliseconds,
            ["trace"] = a.Trace == null ? new List<double[]>() : a.Trace.ConvertAll(kv => new[] { (double)kv.Key, kv.Value }) });
    }

    /// <summary>
    /// atlas mesh out.obj: UVAtlasGenerator (Method = Auto, defaults) on the mesh, the atlas as OBJ in the layout of
    /// UvEvaluation (face i = input triangle i), one JSON line with the status and the time of Compute.
    /// </summary>
    static int Atlas(string[] args)
    {
        var r = new Dictionary<string, object>();
        r["file"] = Path.GetFileName(args[1]);
        r["tool"] = "UVAtlasGenerator";
        try {
            DMesh3 mesh = LoadMesh(args[1], out string error);
            if (mesh == null) {
                r["status"] = "load_failed"; r["error"] = error;
                Emit(r); return 0;
            }
            var gen = new UVAtlasGenerator(mesh);
            var sw = Stopwatch.StartNew();
            gen.Compute();
            r["ms"] = sw.Elapsed.TotalMilliseconds;
            r["status"] = gen.Status.ToString();
            if (gen.Status != UVAtlasStatus.Success)
                r["error"] = gen.Error;
            AddConeAttempts(r, gen);
            if (gen.AtlasMesh != null && gen.UV != null && gen.AtlasToInputTriangle != null) {
                UvEvaluation.WriteAtlas(args[2], UvEvaluation.FromUVAtlas(mesh, gen));
                r["written"] = gen.AtlasToInputTriangle.Length;
            }
        } catch (Exception e) {
            r["status"] = "exception";
            r["error"] = e.GetType().Name + ": " + e.Message;
        }
        Emit(r);
        return 0;
    }

    /// <summary>
    /// evaluate mesh uv.obj|- --tool name --ms ms --status producer_status: the evaluation of an atlas (UvEvaluation),
    /// the same code for every tool. "-" (no atlas written) gives status no_output. One JSON line.
    /// </summary>
    static int Evaluate(string[] args)
    {
        var r = new Dictionary<string, object>();
        r["file"] = Path.GetFileName(args[1]);
        string uvPath = args[2];
        for (int i = 3; i + 1 < args.Length; i += 2) {
            switch (args[i]) {
                case "--tool": r["tool"] = args[i + 1]; break;
                case "--ms": r["ms"] = double.Parse(args[i + 1], System.Globalization.CultureInfo.InvariantCulture); break;
                case "--status": r["producer_status"] = args[i + 1]; break;
            }
        }
        try {
            if (uvPath == "-" || !File.Exists(uvPath)) {
                r["status"] = "no_output";
            } else {
                DMesh3 mesh = LoadMesh(args[1], out string error);
                if (mesh == null) {
                    r["status"] = "load_failed"; r["error"] = error;
                } else {
                    UvEvaluation.Atlas atlas;
                    try {
                        atlas = UvEvaluation.ReadObj(uvPath);
                    } catch (FormatException e) {
                        r["status"] = "bad_output"; r["error"] = e.Message;
                        Emit(r); return 0;
                    }
                    foreach (var kv in UvEvaluation.Evaluate(mesh, atlas))
                        r[kv.Key] = kv.Value;
                }
            }
        } catch (Exception e) {
            r["status"] = "exception";
            r["error"] = e.GetType().Name + ": " + e.Message;
        }
        Emit(r);
        return 0;
    }

    /// <summary>
    /// chart-ab mesh: the atlas (Auto, defaults), then on each of its charts (a disc, as the atlas cut it) LSCM (the
    /// default) and SpectralConformalParameterization (the opt-in), one JSON line per chart: status, time, flipped plus
    /// degenerate UV triangles, mean / max conformal and mean area distortion, exact injectivity, and the spectral
    /// iterations and eigenvalues. Summary: spectral_ab.py.
    /// </summary>
    static int ChartAB(string[] args)
    {
        string file = Path.GetFileName(args[1]);
        DMesh3 mesh = LoadMesh(args[1], out string error);
        if (mesh == null) {
            Emit(new Dictionary<string, object> { ["file"] = file, ["status"] = "load_failed", ["error"] = error });
            return 0;
        }
        var gen = new UVAtlasGenerator(mesh);
        gen.Compute();
        if (gen.AtlasMesh == null) {
            Emit(new Dictionary<string, object> { ["file"] = file, ["atlas"] = gen.Status.ToString() });
            return 0;
        }
        var byChart = new SortedDictionary<int, List<int>>();
        foreach (int t in gen.AtlasMesh.TriangleIndices()) {
            int c = gen.TriangleChart[t];
            if (!byChart.TryGetValue(c, out var l)) byChart[c] = l = new List<int>();
            l.Add(t);
        }
        Func<DMesh3, ParameterizationResult, double, Dictionary<string, object>> describe = (cm, r, ms) => {
            var d = new Dictionary<string, object> { ["status"] = r.Status.ToString(), ["ms"] = ms };
            if (r.Distortion != null) {
                d["fold"] = r.Distortion.FlippedTriangles + r.Distortion.DegenerateUVTriangles;
                d["meanK"] = Num(r.Distortion.MeanConformal);
                d["maxK"] = Num(r.Distortion.MaxConformal);
                d["meanA"] = Num(r.Distortion.MeanAreaDistortion);
                d["inj"] = UVOverlap.Compute(cm, r.UV).IsInjective;
            }
            return d;
        };
        foreach (var kv in byChart) {
            DMesh3 cm = new DSubmesh3(gen.AtlasMesh, kv.Value).SubMesh;
            // the order alternates per chart, so that neither method gets the warm caches of the chart mesh
            ParameterizationResult l = null, s = null;
            double lms = 0, sms = 0;
            var sc = new SpectralConformalParameterization(cm);
            for (int k = 0; k < 2; ++k) {
                var sw = Stopwatch.StartNew();
                if ((k == 0) == (kv.Key % 2 == 0)) { l = new LSCMParameterization(cm).Compute(); lms = sw.Elapsed.TotalMilliseconds; }
                else { s = sc.Compute(); sms = sw.Elapsed.TotalMilliseconds; }
            }
            var spec = describe(cm, s, sms);
            spec["it"] = sc.Iterations; spec["it2"] = sc.NextIterations;
            spec["lam"] = Num(sc.Eigenvalue); spec["next"] = Num(sc.NextEigenvalue); spec["double"] = sc.NearlyDoubleEigenvalue;
            Emit(new Dictionary<string, object> {
                ["file"] = file, ["chart"] = kv.Key, ["tris"] = cm.TriangleCount,
                ["method"] = kv.Key < gen.Charts.Count ? gen.Charts[kv.Key].Method : "?",
                ["lscm"] = describe(cm, l, lms), ["spec"] = spec });
        }
        return 0;
    }

    static DMesh3 LoadAndWeldGlb(string path, out int srcTris, out int rawVerts, out int nonManifoldSkipped, out string error)
    {
        srcTris = 0; rawVerts = 0; nonManifoldSkipped = 0; error = null;
        var builder = new DMesh3Builder();
        var reader = new GLTFReader();
        using (var fs = File.OpenRead(path)) {
            IOReadResult rr = reader.Read(fs, new ReadOptions(), builder);
            if (rr.code != IOCode.Ok || builder.Meshes.Count == 0) {
                error = rr.message;
                return null;
            }
        }
        var w = new DMesh3(false, false, false, false);
        foreach (var m in builder.Meshes) {
            var vmap = new int[m.MaxVertexID];
            Array.Fill(vmap, -1);
            foreach (int vid in m.VertexIndices()) {
                vmap[vid] = w.AppendVertex(m.GetVertex(vid));
                rawVerts++;
            }
            foreach (int tid in m.TriangleIndices()) {
                Index3i tr = m.GetTriangle(tid);
                int r = w.AppendTriangle(vmap[tr.a], vmap[tr.b], vmap[tr.c]);
                if (r == DMesh3.NonManifoldID) nonManifoldSkipped++;
                else if (r >= 0) srcTris++;
            }
        }
        var merge = new gs.MergeCoincidentEdges(w) { MergeDistance = 0.0 };
        merge.Apply();
        return w;
    }

    static int EdgeDir(DMesh3 mesh, int tid, int a, int b)
    {
        Index3i t = mesh.GetTriangle(tid);
        if ((t.a == a && t.b == b) || (t.b == a && t.c == b) || (t.c == a && t.a == b)) return 1;
        return -1;
    }

    static void AddTopologyStats(Dictionary<string, object> r, DMesh3 mesh, int srcTris, int rawVerts, int nonManifoldSkipped)
    {
        r["src_tris"] = srcTris;
        r["raw_verts"] = rawVerts;
        r["welded_tris"] = mesh.TriangleCount;
        r["welded_verts"] = mesh.VertexCount;
        r["nonmanifold_skipped"] = nonManifoldSkipped;
        var cc = new MeshConnectedComponents(mesh);
        cc.FindConnectedT();
        r["components"] = cc.Count;
        int openEdges = 0;
        foreach (int _ in mesh.BoundaryEdgeIndices()) openEdges++;
        r["open_edges"] = openEdges;
        int bowtieVerts = 0;
        foreach (int vid in mesh.VertexIndices())
            if (mesh.IsBowtieVertex(vid)) bowtieVerts++;
        r["bowtie_verts"] = bowtieVerts;
        int badWindEdges = 0;
        var badWindTris = new HashSet<int>();
        foreach (int eid in mesh.EdgeIndices()) {
            Index2i et = mesh.GetEdgeT(eid);
            if (et.b == DMesh3.InvalidID) continue;
            Index2i ev = mesh.GetEdgeV(eid);
            if (EdgeDir(mesh, et.a, ev.a, ev.b) == EdgeDir(mesh, et.b, ev.a, ev.b)) {
                badWindEdges++;
                badWindTris.Add(et.a);
                badWindTris.Add(et.b);
            }
        }
        r["inconsistent_winding_edges"] = badWindEdges;
        r["inconsistent_winding_faces"] = badWindTris.Count;
        int degen = 0;
        foreach (int tid in mesh.TriangleIndices()) {
            double a = mesh.GetTriArea(tid);
            if (a == 0.0 || !double.IsFinite(a)) degen++;
        }
        r["degenerate_tris"] = degen;
    }

    static string ClassifyFailingStep(string status, string error, bool timedOut, double coverage)
    {
        if (timedOut) return "timeout";
        string e = error ?? "";
        if (status == "Success")
            return coverage < 0.10 ? "LowCoverage" : "None";
        if (e.IndexOf("cutting a chart into a disc", StringComparison.OrdinalIgnoreCase) >= 0 ||
            e.IndexOf("bowtie", StringComparison.OrdinalIgnoreCase) >= 0)
            return "MeshDiscCut";
        if (e.IndexOf("Tutte", StringComparison.OrdinalIgnoreCase) >= 0 ||
            e.IndexOf("no injective", StringComparison.OrdinalIgnoreCase) >= 0)
            return "Flattening/Tutte";
        if (e.IndexOf("MaxCharts", StringComparison.OrdinalIgnoreCase) >= 0 ||
            e.IndexOf("exceed the distortion limits", StringComparison.OrdinalIgnoreCase) >= 0)
            return "MaxCharts/Distortion";
        if (e.IndexOf("overlap", StringComparison.OrdinalIgnoreCase) >= 0 ||
            e.IndexOf("inverted", StringComparison.OrdinalIgnoreCase) >= 0 ||
            e.IndexOf("zero area", StringComparison.OrdinalIgnoreCase) >= 0 ||
            e.IndexOf("packer", StringComparison.OrdinalIgnoreCase) >= 0)
            return "UVPacker/Checks";
        return "Other";
    }

    static int ReadOptionalIntField(object obj, string name)
    {
        var t = obj.GetType();
        var f = t.GetField(name, System.Reflection.BindingFlags.Instance | System.Reflection.BindingFlags.Public);
        if (f != null && f.FieldType == typeof(int)) return (int)f.GetValue(obj);
        var p = t.GetProperty(name, System.Reflection.BindingFlags.Instance | System.Reflection.BindingFlags.Public);
        if (p != null && p.PropertyType == typeof(int)) return (int)p.GetValue(obj);
        return -1;
    }

    static int WebToObj(string[] args)
    {
        if (args.Length < 3) { Console.Error.WriteLine("usage: web-to-obj in.glb out.obj"); return 2; }
        var r = new Dictionary<string, object> { ["file"] = Path.GetFileName(args[1]) };
        try {
            DMesh3 w = LoadAndWeldGlb(args[1], out int srcTris, out int rawVerts, out int nmSkip, out string error);
            if (w == null) {
                r["status"] = "load_failed"; r["error"] = error;
                Emit(r); return 1;
            }
            AddTopologyStats(r, w, srcTris, rawVerts, nmSkip);
            UvEvaluation.WriteInput(args[2], w);
            r["status"] = "ok";
            Emit(r);
            return 0;
        } catch (Exception e) {
            r["status"] = "exception"; r["error"] = e.GetType().Name + ": " + e.Message;
            Emit(r); return 1;
        }
    }

    static int WebDiagnose(string[] args)
    {
        if (args.Length < 3) { Console.Error.WriteLine("usage: web-diagnose in.glb out_atlas.obj|- [--timeout sec] [--out-json path]"); return 2; }
        string glb = args[1];
        string outAtlas = args[2];
        string outJsonPath = null;
        int timeoutSec = 120;
        bool diagGrow = false, progress = false;
        for (int i = 3; i < args.Length; ++i) {
            if (args[i] == "--timeout" && i + 1 < args.Length) timeoutSec = int.Parse(args[++i]);
            else if (args[i] == "--out-json" && i + 1 < args.Length) outJsonPath = args[++i];
            else if (args[i] == "--diag-grow") diagGrow = true;
            else if (args[i] == "--progress") progress = true;
        }
        static double ReadPeakRssMb()
        {
            try {
                foreach (string line in File.ReadLines("/proc/self/status")) {
                    if (line.StartsWith("VmHWM:", StringComparison.Ordinal)) {
                        var parts = line.Split(new[] { ' ', '\t' }, StringSplitOptions.RemoveEmptyEntries);
                        if (parts.Length >= 2 && double.TryParse(parts[1], out double kb)) return Math.Round(kb / 1024.0, 1);
                    }
                }
            } catch { }
            return -1;
        }
        object SummarizeSeg(MeshChartSegmentation.GrowDiagStats s) => new {
            tag = s.Tag, pass_id = s.PassId, n = s.ComponentTris, local_from = s.LocalFrom, max_charts = s.MaxCharts,
            from_saved = s.FromSaved, result_charts = s.ResultCharts, elapsed_ms = Math.Round(s.ElapsedMs, 1),
            abandoned = s.AbandonedEarly, used_buckets = s.UsedBuckets,
            full_grow_calls = s.FullGrowCalls, full_initial = s.FullInitial, full_before_local_charts = s.FullBeforeLocalCharts,
            full_local_disabled = s.FullLocalDisabled, full_periodic_25pct = s.FullPeriodic25Pct,
            full_around_over_half = s.FullAroundOverHalf, full_flat_or_final = s.FullFlatOrFinal,
            local_regrow_calls = s.LocalRegrowCalls,
            tris_visited_full = s.TrianglesVisitedFull, tris_visited_local = s.TrianglesVisitedLocal,
            queue_push_calls = s.QueuePushCalls, push_rejected_better = s.PushRejectedBetter,
            queue_pop_calls = s.QueuePopCalls, queue_pop_stale = s.QueuePopStale,
            buckets_word_scans = s.BucketsWordScans, buckets_sift_steps = s.BucketsSiftSteps,
            buckets_max_heap_size = s.BucketsMaxHeapSize, buckets_distinct_touched = s.BucketsDistinctTouched,
            ms_setup = Math.Round(s.MsSetup, 1), ms_full_grow = Math.Round(s.MsFullGrow, 1),
            ms_full_proxy_seed = Math.Round(s.MsFullProxySeed, 1), ms_full_worst = Math.Round(s.MsFullWorst, 1),
            ms_local_around = Math.Round(s.MsLocalAround, 1), ms_local_flood = Math.Round(s.MsLocalFlood, 1),
            ms_local_proxy_scan = Math.Round(s.MsLocalProxyScan, 1)
        };
        object DumpTrace()
        {
            var tr = UVAtlasGenerator.ActiveTrace;
            if (tr == null) return null;
            var passes = new List<object>();
            foreach (var p in tr.Passes) {
                p.DrainSegments();
                var segs = p.Segments;
                var top = segs.OrderByDescending(s => s.ElapsedMs).Take(10).Select(SummarizeSeg).ToList();
                var totals = new {
                    segment_calls = segs.Count,
                    total_elapsed_ms = Math.Round(segs.Sum(s => s.ElapsedMs), 1),
                    full_grow_calls = segs.Sum(s => s.FullGrowCalls),
                    full_initial = segs.Sum(s => s.FullInitial),
                    full_before_local_charts = segs.Sum(s => s.FullBeforeLocalCharts),
                    full_local_disabled = segs.Sum(s => s.FullLocalDisabled),
                    full_periodic_25pct = segs.Sum(s => s.FullPeriodic25Pct),
                    full_around_over_half = segs.Sum(s => s.FullAroundOverHalf),
                    full_flat_or_final = segs.Sum(s => s.FullFlatOrFinal),
                    local_regrow_calls = segs.Sum(s => s.LocalRegrowCalls),
                    tris_visited_full = segs.Sum(s => s.TrianglesVisitedFull),
                    tris_visited_local = segs.Sum(s => s.TrianglesVisitedLocal),
                    queue_push_calls = segs.Sum(s => s.QueuePushCalls),
                    push_rejected_better = segs.Sum(s => s.PushRejectedBetter),
                    queue_pop_calls = segs.Sum(s => s.QueuePopCalls),
                    queue_pop_stale = segs.Sum(s => s.QueuePopStale),
                    buckets_word_scans = segs.Sum(s => s.BucketsWordScans),
                    buckets_sift_steps = segs.Sum(s => s.BucketsSiftSteps),
                    buckets_max_heap_size = segs.Count > 0 ? segs.Max(s => s.BucketsMaxHeapSize) : 0,
                    buckets_distinct_touched_max = segs.Count > 0 ? segs.Max(s => s.BucketsDistinctTouched) : 0,
                    ms_setup = Math.Round(segs.Sum(s => s.MsSetup), 1),
                    ms_full_grow = Math.Round(segs.Sum(s => s.MsFullGrow), 1),
                    ms_full_proxy_seed = Math.Round(segs.Sum(s => s.MsFullProxySeed), 1),
                    ms_full_worst = Math.Round(segs.Sum(s => s.MsFullWorst), 1),
                    ms_local_around = Math.Round(segs.Sum(s => s.MsLocalAround), 1),
                    ms_local_flood = Math.Round(segs.Sum(s => s.MsLocalFlood), 1),
                    ms_local_proxy_scan = Math.Round(segs.Sum(s => s.MsLocalProxyScan), 1)
                };
                passes.Add(new {
                    pass_id = p.PassId, pass_tag = p.PassTag, max_charts = p.MaxCharts, local_from = p.LocalFrom,
                    kept = p.Kept, status = p.Status, charts = p.Charts, charts_over_limit = p.ChartsOverLimit,
                    limit_stopped = p.LimitStopped, elapsed_ms = Math.Round(p.ElapsedMs, 1), peak_rss_mb = Math.Round(p.PeakRssMb, 1),
                    prep_ms = Math.Round(p.PrepMs, 1), cones_ms = Math.Round(p.ConesMs, 1),
                    cone_accepted = p.ConeAccepted, cone_rejected = p.ConeRejected,
                    ahead_abandoned_count = p.AheadAbandonedCount, ahead_abandoned_ms = Math.Round(p.AheadAbandonedMs, 1),
                    first_seg_wall_ms = Math.Round(p.FirstSegWallMs, 1), first_seg_cpu_ms = Math.Round(p.FirstSegCpuMs, 1),
                    first_split_ms = Math.Round(p.FirstSplitMs, 1), first_flatten_all_ms = Math.Round(p.FirstFlattenAllMs, 1),
                    first_split_in_two_calls = p.FirstSplitInTwoCalls, first_split_in_two_ms = Math.Round(p.FirstSplitInTwoMs, 1),
                    first_distance_splits = p.FirstDistanceSplits, first_make_injective_ms = Math.Round(p.FirstMakeInjectiveMs, 1),
                    second_pass_runs = p.SecondPassRuns, second_pass_kept = p.SecondPassKept,
                    second_pass_thrown_away = p.SecondPassThrownAway,
                    second_pass_seg_ms = Math.Round(p.SecondPassSegMs, 1), second_pass_split_ms = Math.Round(p.SecondPassSplitMs, 1),
                    assemble_ms = Math.Round(p.AssembleMs, 1), pack_ms = Math.Round(p.PackMs, 1),
                    overlap_ms = Math.Round(p.OverlapMs, 1), distortion_ms = Math.Round(p.DistortionMs, 1),
                    seg_totals = totals, top_segments = top
                });
            }
            return new { passes };
        }
        void WriteDiag(object o)
        {
            string line = JsonSerializer.Serialize(o, new JsonSerializerOptions {
                NumberHandling = System.Text.Json.Serialization.JsonNumberHandling.AllowNamedFloatingPointLiterals });
            if (!string.IsNullOrEmpty(outJsonPath)) {
                string dir = Path.GetDirectoryName(Path.GetFullPath(outJsonPath));
                if (!string.IsNullOrEmpty(dir)) Directory.CreateDirectory(dir);
                File.WriteAllText(outJsonPath, line + "\n");
            }
            Console.WriteLine(line);
            Console.Out.Flush();
        }
        var r = new Dictionary<string, object> { ["file"] = Path.GetFileName(glb), ["timeout_s"] = timeoutSec };
        try {
            var swLoad = Stopwatch.StartNew();
            DMesh3 w = LoadAndWeldGlb(glb, out int srcTris, out int rawVerts, out int nmSkip, out string loadErr);
            r["load_ms"] = swLoad.Elapsed.TotalMilliseconds;
            if (w == null) {
                r["status"] = "load_failed"; r["failing_step"] = "load_failed"; r["error"] = loadErr;
                WriteDiag(r); return 0;
            }
            AddTopologyStats(r, w, srcTris, rawVerts, nmSkip);

            UVAtlasGenerator.EnableDiag = diagGrow;
            UVAtlasGenerator.EnableProgress = progress;
            var gen = new UVAtlasGenerator(w) { Pack = true, Padding = 0.005, Method = UVAtlasGenerator.Methods.Auto };
            var sw = Stopwatch.StartNew();
            bool timedOut = false;
            Exception runEx = null;
            var task = System.Threading.Tasks.Task.Run(() => {
                try { gen.Compute(); }
                catch (Exception e) { runEx = e; }
            });
            if (!task.Wait(TimeSpan.FromSeconds(timeoutSec))) {
                timedOut = true;
            }
            sw.Stop();
            r["ms"] = sw.Elapsed.TotalMilliseconds;
            r["peak_rss_mb"] = ReadPeakRssMb();
            if (diagGrow) r["diag_trace"] = DumpTrace();

            if (timedOut) {
                r["status"] = "Timeout";
                r["failing_step"] = "timeout";
                r["error"] = $"timeout_{timeoutSec}s";
                r["usable"] = false;
                WriteDiag(r);
                Environment.Exit(0);
            }
            if (runEx != null) {
                r["status"] = "exception";
                r["failing_step"] = "exception";
                r["error"] = runEx.GetType().Name + ": " + runEx.Message;
                r["usable"] = false;
                WriteDiag(r);
                Environment.Exit(0);
            }

            string status = gen.Status.ToString();
            string err = gen.Status != UVAtlasStatus.Success ? gen.Error : "";
            r["status"] = status;
            r["error"] = err;
            r["failing_step"] = ClassifyFailingStep(status, err, false, gen.Coverage);
            r["charts"] = gen.ChartCount;
            r["charts_over_limit"] = gen.ChartsOverLimit;
            r["coverage"] = gen.Coverage;
            r["achieved_padding"] = gen.AchievedPadding;
            r["padding_lowered"] = gen.PaddingLowered;
            r["cone_components"] = gen.ConeComponents;
            r["cones"] = gen.ConeCount;
            r["float_defects"] = gen.FloatRoundingDefects;
            r["collapsed"] = gen.CollapsedTriangleCount;
            r["inconsistent_winding_reported"] = ReadOptionalIntField(gen, "InconsistentWindingEdges");
            r["zero_area_input_tris"] = ReadOptionalIntField(gen, "ZeroAreaInputTriangles");
            AddConeAttempts(r, gen);

            int ovPairs = -1, invTris = -1, degUv = -1;
            if (gen.Overlap != null) {
                ovPairs = gen.Overlap.OverlappingPairs;
                invTris = gen.Overlap.InvertedTriangles;
                degUv = gen.Overlap.DegenerateTriangles;
            }
            r["overlap_pairs"] = ovPairs;
            r["inverted"] = invTris;
            r["degenerate_uv"] = degUv;
            if (gen.Distortion != null) {
                r["mean_conformal"] = Num(gen.Distortion.MeanConformal);
                r["max_conformal"] = Num(gen.Distortion.MaxConformal);
                r["mean_area"] = Num(gen.Distortion.MeanAreaDistortion);
            }
            r["usable"] = status == "Success" && gen.Coverage >= 0.10 && ovPairs == 0 && invTris == 0;
            if (outAtlas != "-" && gen.AtlasMesh != null && gen.UV != null && gen.AtlasToInputTriangle != null) {
                UvEvaluation.WriteAtlas(outAtlas, UvEvaluation.FromUVAtlas(w, gen));
            }
        } catch (Exception e) {
            r["status"] = "exception";
            r["failing_step"] = "exception";
            r["error"] = e.GetType().Name + ": " + e.Message;
            r["usable"] = false;
        }
        WriteDiag(r);
        Environment.Exit(0);
        return 0;
    }

    // infinity and NaN as strings ("Infinity", "NaN"; float() in Python reads them)
    static object Num(double x) => double.IsFinite(x) ? x : x.ToString(System.Globalization.CultureInfo.InvariantCulture);

    static void Emit(object o) => Console.WriteLine(JsonSerializer.Serialize(o, new JsonSerializerOptions {
        NumberHandling = System.Text.Json.Serialization.JsonNumberHandling.AllowNamedFloatingPointLiterals }));
}
