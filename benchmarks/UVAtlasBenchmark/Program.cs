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
        if (args.Length > 0 && args[0] == "crossings") return Crossings(args);
        if (args.Length > 0 && args[0] == "atlas") return Atlas(args);
        if (args.Length > 0 && args[0] == "evaluate") return Evaluate(args);
        if (args.Length > 0 && args[0] == "measures") return Measures(args);
        if (args.Length > 0 && args[0] == "bake-sanity") return BakeSanity();
        if (args.Length > 0 && args[0] == "canary") return Canary();
        if (args.Length > 0 && args[0] == "geom-stats") return GeomStats(args);
        if (args.Length > 0 && args[0] == "chart-ab") return ChartAB(args);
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

    // crossings mesh: does a connected part cross itself, or do only different parts cross
    static int Crossings(string[] args)
    {
        var r = new Dictionary<string, object>(); DMesh3 mesh = LoadMesh(args[1], out string error);
        if (mesh == null) { r["crossings"] = "load_failed"; Emit(r); return 0; }
        var parts = new MeshConnectedComponents(mesh); parts.FindConnectedT(); r["parts"] = parts.Count; string c = "none";
        if (gs.MeshRepairMetrics.SelfIntersectionsAtMost(mesh, 0) > 0) {
            c = "parts";
            foreach (var p in parts) if (p.Indices.Length > 1 && gs.MeshRepairMetrics.SelfIntersectionsAtMost(new DSubmesh3(mesh, p.Indices).SubMesh, 0) > 0) { c = "self"; break; }
        }
        r["crossings"] = c; Emit(r); return 0;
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
    /// atlas mesh out.obj [--padding P] [--no-merge]: UVAtlasGenerator (Method = Auto, defaults) on the mesh,
    /// the atlas as OBJ in the layout of UvEvaluation (face i = input triangle i), one JSON line.
    /// </summary>
    static int Atlas(string[] args)
    {
        var r = new Dictionary<string, object>();
        r["file"] = Path.GetFileName(args[1]);
        r["tool"] = "UVAtlasGenerator";
        double? pad = null;
        bool noMerge = false;
        for (int i = 3; i < args.Length; ++i) {
            if (args[i] == "--padding" && i + 1 < args.Length)
                pad = double.Parse(args[++i], System.Globalization.CultureInfo.InvariantCulture);
            else if (args[i] == "--no-merge")
                noMerge = true;
        }
        try {
            DMesh3 mesh = LoadMesh(args[1], out string error);
            if (mesh == null) {
                r["status"] = "load_failed"; r["error"] = error;
                Emit(r); return 0;
            }
            var gen = new UVAtlasGenerator(mesh);
            if (pad.HasValue) gen.Padding = pad.Value;
            if (noMerge) {
                var f = typeof(UVAtlasGenerator).GetField("UseChartMerge",
                    System.Reflection.BindingFlags.Instance | System.Reflection.BindingFlags.Public | System.Reflection.BindingFlags.NonPublic);
                if (f != null) f.SetValue(gen, false);
            }
            var sw = Stopwatch.StartNew();
            gen.Compute();
            r["ms"] = sw.Elapsed.TotalMilliseconds;
            if (Environment.GetEnvironmentVariable("UVB_WARM") is string wn) {   // the same map again in the warm process: median of the clock and of the processor time
                var wt = new List<double>(); var ct = new List<double>(); var all = Stopwatch.StartNew(); int want = int.Parse(wn);
                for (int k = 0; k < want + 2 && all.Elapsed.TotalSeconds < 12; ++k) {
                    var g2 = new UVAtlasGenerator(mesh); g2.Padding = gen.Padding; var c0 = Process.GetCurrentProcess().TotalProcessorTime; sw.Restart(); g2.Compute(); double t = sw.Elapsed.TotalMilliseconds; if (k < 2 && sw.Elapsed.TotalSeconds < 3) continue;
                    wt.Add(t); ct.Add((Process.GetCurrentProcess().TotalProcessorTime - c0).TotalMilliseconds);
                }
                wt.Sort(); ct.Sort(); if (wt.Count > 0) { r["ms_warm"] = wt[wt.Count / 2]; r["cpu_warm"] = ct[ct.Count / 2]; }
            }
            r["status"] = gen.Status.ToString();
            r["ct"] = UVAtlasGenerator.CT; r["maperr"] = gen.Error;
            r["float_defects"] = gen.FloatRoundingDefects;
            r["padding"] = gen.Padding;
            var rule = new Dictionary<string, object>();   // what the joining limits did, where the library has them
            foreach (string n in new[] { "AutoStart2Rule3Checked", "AutoStart2StoppedEarly", "AutoGlueRefitLimitHit", "AutoGlueMaxLimitHit", "AutoGlueWork", "AutoStart1GlueWork", "AutoStart2GlueWork" }) {
                var f = typeof(UVAtlasGenerator).GetField(n, System.Reflection.BindingFlags.Instance | System.Reflection.BindingFlags.NonPublic);
                if (f != null) rule[n.Substring(4)] = f.GetValue(gen);
            }
            r["rule"] = rule;
            r["charts"] = gen.ChartCount;
            r["components"] = gen.ComponentCount;
            r["padding_lowered"] = gen.PaddingLowered;
            var flags = System.Reflection.BindingFlags.Instance | System.Reflection.BindingFlags.Public | System.Reflection.BindingFlags.NonPublic;
            foreach (var pair in new[] {
                ("MergedChartCount", "merged_charts"),
                ("SelectedCandidate", "selected_candidate"),
                ("UnfoldedChartCount", "unfolded_charts"),
                ("ChartLimit", "chart_limit"),
                ("RepairPasses", "repair_passes")
            }) {
                var f = typeof(UVAtlasGenerator).GetField(pair.Item1, flags);
                if (f != null) r[pair.Item2] = f.GetValue(gen);
            }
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
    /// measures mesh uv.obj|- --tool name --ms ms --status producer_status [--res 1024] [--samples 100000]:
    /// UvEvaluation plus the five task-level UV quality measures (UvQualityMeasures).
    /// </summary>
    static int Measures(string[] args)
    {
        var r = new Dictionary<string, object>();
        r["file"] = Path.GetFileName(args[1]);
        string uvPath = args[2];
        int res = UvQualityMeasures.DefaultResolution;
        int samples = UvQualityMeasures.DefaultSampleCount;
        for (int i = 3; i + 1 < args.Length; i += 2) {
            switch (args[i]) {
                case "--tool": r["tool"] = args[i + 1]; break;
                case "--ms": r["ms"] = double.Parse(args[i + 1], System.Globalization.CultureInfo.InvariantCulture); break;
                case "--status": r["producer_status"] = args[i + 1]; break;
                case "--res": res = int.Parse(args[i + 1], System.Globalization.CultureInfo.InvariantCulture); break;
                case "--samples": samples = int.Parse(args[i + 1], System.Globalization.CultureInfo.InvariantCulture); break;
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
                    if (r.TryGetValue("status", out object st) && (string)st == "ok") {
                        foreach (var kv in UvQualityMeasures.InputGeometryStats(mesh))
                            r[kv.Key] = kv.Value;
                        foreach (var kv in UvQualityMeasures.Compute(mesh, atlas, res, samples))
                            r[kv.Key] = kv.Value;
                    }
                }
            }
        } catch (Exception e) {
            r["status"] = "exception";
            r["error"] = e.GetType().Name + ": " + e.Message;
        }
        Emit(r);
        return 0;
    }

    static int BakeSanity()
    {
        var r = UvQualityMeasures.RunBakeSanity();
        Emit(r);
        return (bool)r["pass"] ? 0 : 1;
    }

    static int Canary()
    {
        var bake = UvQualityMeasures.RunBakeSanity();
        bool bakeOk = (bool)bake["pass"];
        DMesh3 cube = new TrivialBox3Generator().Generate().MakeDMesh();
        var gen = new UVAtlasGenerator(cube);
        gen.Padding = 4.0 / 1024.0;
        gen.Compute();
        bool cubeOk = gen.Status == UVAtlasStatus.Success
            && gen.Coverage > 0.5
            && gen.Overlap != null
            && gen.Overlap.OverlappingPairs == 0
            && gen.Overlap.InvertedTriangles == 0
            && gen.FloatRoundingDefects == 0;
        bool pass = bakeOk && cubeOk;
        Emit(new Dictionary<string, object> {
            ["canary"] = pass ? "CANARY PASS" : "CANARY FAIL",
            ["pass"] = pass,
            ["bake_ok"] = bakeOk,
            ["cube_status"] = gen.Status.ToString(),
            ["cube_charts"] = gen.ChartCount,
            ["cube_coverage"] = gen.Coverage,
            ["cube_frd"] = gen.FloatRoundingDefects,
            ["cube_overlaps"] = gen.Overlap != null ? gen.Overlap.OverlappingPairs : -1,
            ["cube_inverted"] = gen.Overlap != null ? gen.Overlap.InvertedTriangles : -1
        });
        Console.WriteLine(pass ? "CANARY PASS" : "CANARY FAIL");
        return pass ? 0 : 1;
    }

    static int GeomStats(string[] args)
    {
        var r = new Dictionary<string, object>();
        r["file"] = Path.GetFileName(args[1]);
        DMesh3 mesh = LoadMesh(args[1], out string error);
        if (mesh == null) {
            r["status"] = "load_failed"; r["error"] = error;
            Emit(r); return 0;
        }
        r["status"] = "ok";
        r["faces"] = mesh.TriangleCount;
        foreach (var kv in UvQualityMeasures.InputGeometryStats(mesh))
            r[kv.Key] = kv.Value;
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

    // infinity and NaN as strings ("Infinity", "NaN"; float() in Python reads them)
    static object Num(double x) => double.IsFinite(x) ? x : x.ToString(System.Globalization.CultureInfo.InvariantCulture);

    static void Emit(object o) => Console.WriteLine(JsonSerializer.Serialize(o, new JsonSerializerOptions {
        NumberHandling = System.Text.Json.Serialization.JsonNumberHandling.AllowNamedFloatingPointLiterals }));
}
