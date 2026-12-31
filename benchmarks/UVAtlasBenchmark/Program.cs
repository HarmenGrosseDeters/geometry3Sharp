// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.IO;
using System.Linq;
using System.Security.Cryptography;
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
///        dotnet UVAtlasBenchmark.dll web-ab in.glb [--timeout sec] [--min-tris n] [--max-tris n] [--out-json path]
/// </summary>
static class Program
{
    static int Main(string[] args)
    {
        if (args.Length > 0 && args[0] == "to-obj") return ToObj(args);
        if (args.Length > 0 && args[0] == "atlas") return Atlas(args);
        if (args.Length > 0 && args[0] == "evaluate") return Evaluate(args);
        if (args.Length > 0 && args[0] == "chart-ab") return ChartAB(args);
        if (args.Length > 0 && args[0] == "web-ab") return WebAB(args);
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

    static double ReadPeakRssMb()
    {
        try {
            foreach (string line in File.ReadLines("/proc/self/status")) {
                if (line.StartsWith("VmHWM:", StringComparison.Ordinal)) {
                    var parts = line.Split(new[] { ' ', '\t' }, StringSplitOptions.RemoveEmptyEntries);
                    if (parts.Length >= 2 && double.TryParse(parts[1], out double kb))
                        return Math.Round(kb / 1024.0, 1);
                }
            }
        } catch { }
        return -1;
    }

    static string ComputeAtlasHash(UVAtlasGenerator gen)
    {
        using var sha = IncrementalHash.CreateHash(HashAlgorithmName.SHA256);
        var buf = new byte[16];
        void AddInt(int v)
        {
            BitConverter.TryWriteBytes(buf, v);
            sha.AppendData(buf, 0, 4);
        }
        void AddLong(long v)
        {
            BitConverter.TryWriteBytes(buf, v);
            sha.AppendData(buf, 0, 8);
        }
        void AddIntArray(int[] arr)
        {
            if (arr == null) { AddInt(-1); return; }
            AddInt(arr.Length);
            for (int i = 0; i < arr.Length; ++i) AddInt(arr[i]);
        }
        AddInt((int)gen.Status);
        AddInt(gen.ChartCount);
        AddInt(gen.ChartsOverLimit);
        AddLong(BitConverter.DoubleToInt64Bits(gen.Coverage));
        AddLong(BitConverter.DoubleToInt64Bits(gen.AchievedPadding));
        AddIntArray(gen.TriangleChart);
        AddIntArray(gen.AtlasToInputVertex);
        AddIntArray(gen.AtlasToInputTriangle);
        if (gen.UV == null) {
            AddInt(-1);
        } else {
            AddInt(gen.UV.Length);
            for (int i = 0; i < gen.UV.Length; ++i) {
                AddLong(BitConverter.DoubleToInt64Bits(gen.UV[i].x));
                AddLong(BitConverter.DoubleToInt64Bits(gen.UV[i].y));
            }
        }
        return Convert.ToHexString(sha.GetHashAndReset()).ToLowerInvariant();
    }

    static int WebAB(string[] args)
    {
        if (args.Length < 2) {
            Console.Error.WriteLine("usage: web-ab in.glb [--timeout sec] [--min-tris n] [--max-tris n] [--out-json path]");
            return 2;
        }
        string glb = args[1];
        string outJsonPath = null;
        int timeoutSec = 600, minTris = 0, maxTris = int.MaxValue;
        for (int i = 2; i < args.Length; ++i) {
            if (args[i] == "--timeout" && i + 1 < args.Length) timeoutSec = int.Parse(args[++i]);
            else if (args[i] == "--min-tris" && i + 1 < args.Length) minTris = int.Parse(args[++i]);
            else if (args[i] == "--max-tris" && i + 1 < args.Length) maxTris = int.Parse(args[++i]);
            else if (args[i] == "--out-json" && i + 1 < args.Length) outJsonPath = args[++i];
        }
        void WriteOut(object o)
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
            r["load_ms"] = Math.Round(swLoad.Elapsed.TotalMilliseconds, 1);
            if (w == null) {
                r["status"] = "load_failed"; r["error"] = loadErr;
                WriteOut(r); Environment.Exit(0);
            }
            r["src_tris"] = srcTris;
            r["raw_verts"] = rawVerts;
            r["welded_tris"] = w.TriangleCount;
            r["welded_verts"] = w.VertexCount;
            r["nonmanifold_skipped"] = nmSkip;
            if (w.TriangleCount < minTris || w.TriangleCount > maxTris) {
                r["status"] = "size_skip";
                WriteOut(r); Environment.Exit(0);
            }
            var cc = new MeshConnectedComponents(w);
            cc.FindConnectedT();
            r["components"] = cc.Count;

            var gen = new UVAtlasGenerator(w) { Pack = true, Padding = 0.005, Method = UVAtlasGenerator.Methods.Auto };
            var sw = Stopwatch.StartNew();
            bool timedOut = false;
            Exception runEx = null;
            var task = System.Threading.Tasks.Task.Run(() => {
                try { gen.Compute(); }
                catch (Exception e) { runEx = e; }
            });
            if (!task.Wait(TimeSpan.FromSeconds(timeoutSec)))
                timedOut = true;
            sw.Stop();
            r["ms"] = Math.Round(sw.Elapsed.TotalMilliseconds, 1);
            r["peak_rss_mb"] = ReadPeakRssMb();
            if (timedOut) {
                r["status"] = "Timeout";
                r["error"] = $"timeout_{timeoutSec}s";
                WriteOut(r); Environment.Exit(0);
            }
            if (runEx != null) {
                r["status"] = "exception";
                r["error"] = runEx.GetType().Name + ": " + runEx.Message;
                WriteOut(r); Environment.Exit(0);
            }
            r["status"] = gen.Status.ToString();
            r["error"] = gen.Status != UVAtlasStatus.Success ? gen.Error : "";
            r["charts"] = gen.ChartCount;
            r["charts_over_limit"] = gen.ChartsOverLimit;
            r["coverage"] = Num(gen.Coverage);
            r["achieved_padding"] = Num(gen.AchievedPadding);
            r["overlap_pairs"] = gen.Overlap != null ? gen.Overlap.OverlappingPairs : -1;
            r["inverted"] = gen.Overlap != null ? gen.Overlap.InvertedTriangles : -1;
            r["degenerate_uv"] = gen.Overlap != null ? gen.Overlap.DegenerateTriangles : -1;
            r["atlas_hash"] = ComputeAtlasHash(gen);
        } catch (Exception e) {
            r["status"] = "exception";
            r["error"] = e.GetType().Name + ": " + e.Message;
        }
        WriteOut(r);
        Environment.Exit(0);
        return 0;
    }

    // infinity and NaN as strings ("Infinity", "NaN"; float() in Python reads them)
    static object Num(double x) => double.IsFinite(x) ? x : x.ToString(System.Globalization.CultureInfo.InvariantCulture);

    static void Emit(object o) => Console.WriteLine(JsonSerializer.Serialize(o, new JsonSerializerOptions {
        NumberHandling = System.Text.Json.Serialization.JsonNumberHandling.AllowNamedFloatingPointLiterals }));
}
