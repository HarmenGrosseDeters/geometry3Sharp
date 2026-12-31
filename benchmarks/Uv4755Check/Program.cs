using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Globalization;
using System.IO;
using System.Linq;
using System.Text.Json;
using g3;

class Program
{
    static DMesh3 LoadMesh(string path)
    {
        var builder = new DMesh3Builder();
        IOReadResult rr = StandardMeshReader.ReadFile(path, new ReadOptions(), builder);
        if (rr.code != IOCode.Ok || builder.Meshes.Count == 0)
            return null;
        DMesh3 mesh = builder.Meshes[0];
        for (int i = 1; i < builder.Meshes.Count; ++i)
            MeshEditor.Append(mesh, builder.Meshes[i]);
        new gs.MergeCoincidentEdges(mesh) { MergeDistance = 0 }.Apply();
        return mesh;
    }

    static int Main(string[] args)
    {
        if (args.Length < 1) { Console.Error.WriteLine("usage: canary | run <label> <meshPath>"); return 2; }
        if (args[0] == "canary") {
            var cube = new TrivialBox3Generator().Generate().MakeDMesh();
            var g = new UVAtlasGenerator(cube);
            g.Compute();
            bool ok = g.Status == UVAtlasStatus.Success && g.ChartCount == 3 && g.Coverage > 0.6 && g.Overlap.OverlappingPairs == 0 && g.Overlap.InvertedTriangles == 0;
            Console.WriteLine(ok ? "CANARY PASS" : $"CANARY FAIL status={g.Status} ch={g.ChartCount} cov={g.Coverage:F4}");
            return ok ? 0 : 1;
        }
        if (args[0] == "stats" && args.Length >= 2) {
            DMesh3 m = LoadMesh(args[1]);
            if (m == null || m.TriangleCount == 0) { Console.WriteLine("{\"ok\":false}"); return 0; }
            Console.WriteLine(JsonSerializer.Serialize(new { ok = true, verts = m.VertexCount, tris = m.TriangleCount }));
            return 0;
        }
        if (args[0] == "run" && args.Length >= 3) {
            string label = args[1];
            string path = args[2];
            DMesh3 m = LoadMesh(path);
            if (m == null || m.TriangleCount == 0) {
                Console.WriteLine(JsonSerializer.Serialize(new { label, read_ok = false }));
                return 0;
            }
            var sw = Stopwatch.StartNew();
            var g = new UVAtlasGenerator(m);
            g.Compute();
            sw.Stop();

            int unfolded = 0;
            int slimCount = 0, tutteCount = 0;
            double maxLastResortConf = 0;
            if (g.Charts != null) {
                foreach (var c in g.Charts) {
                    if (c.Method == "unfold") unfolded++;
                    if (c.Method == "slim" || c.Method == "tutte") {
                        if (c.Method == "slim") slimCount++; else tutteCount++;
                        double mc = c.Distortion != null ? c.Distortion.MeanConformal : 0;
                        if (double.IsNaN(mc) || double.IsInfinity(mc)) maxLastResortConf = double.PositiveInfinity;
                        else if (mc > maxLastResortConf) maxLastResortConf = mc;
                    }
                }
            }
            var dict = new Dictionary<string, object> {
                ["label"] = label,
                ["read_ok"] = true,
                ["tris"] = m.TriangleCount,
                ["verts"] = m.VertexCount,
                ["status"] = g.Status.ToString(),
                ["charts"] = g.ChartCount,
                ["chart_limit"] = g.ChartLimit,
                ["max_charts"] = g.MaxCharts,
                ["components"] = g.ComponentCount,
                ["charts_over_limit"] = g.ChartsOverLimit,
                ["unfolded"] = unfolded,
                ["slim"] = slimCount,
                ["tutte"] = tutteCount,
                ["max_last_resort_conf"] = double.IsInfinity(maxLastResortConf) ? "Inf" : Math.Round(maxLastResortConf, 2).ToString(CultureInfo.InvariantCulture),
                ["coverage"] = Math.Round(g.Coverage, 6),
                ["achieved_padding"] = Math.Round(g.AchievedPadding, 6),
                ["padding_lowered"] = g.PaddingLowered,
                ["ov"] = g.Overlap != null ? g.Overlap.OverlappingPairs : -1,
                ["inv"] = g.Overlap != null ? g.Overlap.InvertedTriangles : -1,
                ["col"] = g.CollapsedTriangleCount,
                ["sov"] = g.StoredOverlap != null ? g.StoredOverlap.OverlappingPairs : -1,
                ["sinv"] = g.StoredOverlap != null ? g.StoredOverlap.InvertedTriangles : -1,
                ["frd"] = g.FloatRoundingDefects,
                ["error"] = g.Error,
                ["time_s"] = Math.Round(sw.Elapsed.TotalSeconds, 3),
                ["exceeded_budget_as_success"] = g.Status == UVAtlasStatus.Success && g.ChartCount > Math.Max(g.ChartLimit, g.ComponentCount),
                ["missing_frd_in_error"] = g.FloatRoundingDefects > 0 && (g.Error == null || !g.Error.Contains(g.FloatRoundingDefects.ToString(CultureInfo.InvariantCulture))),
            };
            Console.WriteLine(JsonSerializer.Serialize(dict));
            return 0;
        }
        return 2;
    }
}
