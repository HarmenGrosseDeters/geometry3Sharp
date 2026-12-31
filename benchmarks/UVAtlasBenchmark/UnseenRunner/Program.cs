using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.IO;
using System.Text.Json;
using g3;

static class Program
{
    static readonly JsonSerializerOptions JsonOpts = new JsonSerializerOptions {
        NumberHandling = System.Text.Json.Serialization.JsonNumberHandling.AllowNamedFloatingPointLiterals
    };

    static DMesh3 LoadAndWeld(string path)
    {
        var b = new DMesh3Builder();
        StandardMeshReader.ReadFile(path, new ReadOptions(), b);
        DMesh3 m = b.Meshes[0];
        for (int i = 1; i < b.Meshes.Count; ++i) MeshEditor.Append(m, b.Meshes[i]);
        new gs.MergeCoincidentEdges(m) { MergeDistance = 0 }.Apply();
        return m;
    }

    static int CountComponents(DMesh3 m)
    {
        int n = m.MaxTriangleID;
        var parent = new int[n];
        for (int i = 0; i < n; ++i) parent[i] = i;
        int Find(int x) { while (parent[x] != x) { parent[x] = parent[parent[x]]; x = parent[x]; } return x; }
        foreach (int eid in m.EdgeIndices()) {
            Index2i et = m.GetEdgeT(eid);
            if (et.a >= 0 && et.b >= 0) {
                int ra = Find(et.a), rb = Find(et.b);
                if (ra != rb) parent[ra] = rb;
            }
        }
        var roots = new HashSet<int>();
        foreach (int t in m.TriangleIndices()) roots.Add(Find(t));
        return roots.Count;
    }

    static int CountOpenEdges(DMesh3 m)
    {
        int c = 0;
        foreach (int eid in m.EdgeIndices())
            if (m.IsBoundaryEdge(eid)) c++;
        return c;
    }

    static void Main(string[] args)
    {
        if (args.Length < 2)
            throw new ArgumentException("usage: unseen <glb> | prep-obj <glb> <out_obj> | eval-xa <glb> <xa_obj> <xa_ms>");

        string mode = args[0];
        if (mode == "unseen") {
            string glbPath = args[1];
            var swLoad = Stopwatch.StartNew();
            DMesh3 m = LoadAndWeld(glbPath);
            double loadMs = swLoad.Elapsed.TotalMilliseconds;
            int tris = m.TriangleCount;
            int comps = CountComponents(m);
            int openEdges = CountOpenEdges(m);

            var gen = new UVAtlasGenerator(m);
            var sw = Stopwatch.StartNew();
            bool ok = gen.Compute();
            double ms = sw.Elapsed.TotalMilliseconds;

            bool hasMap = gen.AtlasMesh != null && gen.UV != null && gen.AtlasMesh.TriangleCount > 0;
            bool finiteUvs = false;
            if (hasMap) {
                finiteUvs = true;
                foreach (int vid in gen.AtlasMesh.VertexIndices()) {
                    Vector2d u = gen.UV[vid];
                    Vector2f f = (Vector2f)u;
                    if (!MathUtil.IsFinite(u.x) || !MathUtil.IsFinite(u.y) || !MathUtil.IsFinite(f.x) || !MathUtil.IsFinite(f.y)) {
                        finiteUvs = false;
                        break;
                    }
                }
            }
            bool isDiscs = hasMap && MeshDiscCut.IsDiscs(gen.AtlasMesh, out _);
            var methods = new Dictionary<string, int>();
            if (gen.Charts != null) {
                foreach (var c in gen.Charts) {
                    string key = c.Method ?? "null";
                    methods[key] = methods.TryGetValue(key, out int prev) ? prev + 1 : 1;
                }
            }
            var d = gen.Distortion;
            var row = new Dictionary<string, object> {
                ["file"] = Path.GetFileName(glbPath),
                ["tris"] = tris,
                ["comps"] = comps,
                ["open_edges"] = openEdges,
                ["load_ms"] = loadMs,
                ["has_map"] = hasMap,
                ["ok"] = ok,
                ["status"] = gen.Status.ToString(),
                ["error"] = gen.Error ?? "",
                ["ms"] = ms,
                ["charts"] = gen.ChartCount,
                ["unfolded"] = gen.UnfoldedChartCount,
                ["charts_over_limit"] = gen.ChartsOverLimit,
                ["cov"] = gen.Coverage,
                ["pad"] = gen.AchievedPadding,
                ["pad_lowered"] = gen.PaddingLowered,
                ["mean_conf"] = d?.MeanConformal ?? double.NaN,
                ["max_conf"] = d?.MaxConformal ?? double.NaN,
                ["mean_area"] = d?.MeanAreaDistortion ?? double.NaN,
                ["max_area"] = d?.MaxAreaDistortion ?? double.NaN,
                ["ov"] = gen.Overlap?.OverlappingPairs ?? -1,
                ["inv"] = gen.Overlap?.InvertedTriangles ?? -1,
                ["col"] = gen.CollapsedTriangleCount,
                ["sov"] = gen.StoredOverlap?.OverlappingPairs ?? -1,
                ["sinv"] = gen.StoredOverlap?.InvertedTriangles ?? -1,
                ["frd"] = gen.FloatRoundingDefects,
                ["is_discs"] = isDiscs,
                ["finite_uvs"] = finiteUvs,
                ["methods"] = methods
            };
            Console.WriteLine(JsonSerializer.Serialize(row, JsonOpts));
        } else if (mode == "prep-obj") {
            string glbPath = args[1];
            string outObj = args[2];
            DMesh3 m = LoadAndWeld(glbPath);
            UvEvaluation.WriteInput(outObj, m);
        } else if (mode == "eval-xa") {
            string glbPath = args[1];
            string xaObj = args[2];
            double ms = double.Parse(args[3], System.Globalization.CultureInfo.InvariantCulture);
            DMesh3 input = LoadAndWeld(glbPath);
            var atlas = UvEvaluation.ReadObj(xaObj);
            var qm = UvQualityMeasures.Compute(input, atlas, 1024, 100000);
            var stored = new Vector2d[atlas.UV.Length];
            for (int i = 0; i < stored.Length; ++i) stored[i] = (Vector2d)(Vector2f)atlas.UV[i];
            var ov = UVOverlap.Compute(atlas.Mesh, stored);
            double cov = 0;
            foreach (int t in atlas.Mesh.TriangleIndices()) {
                Index3i f = atlas.Mesh.GetTriangle(t);
                cov += 0.5 * Math.Abs((stored[f.b] - stored[f.a]).Cross(stored[f.c] - stored[f.a]));
            }
            var row = new Dictionary<string, object> {
                ["file"] = Path.GetFileName(glbPath),
                ["tris"] = input.TriangleCount,
                ["xa_ms"] = ms,
                ["xa_charts"] = atlas.Mesh.TriangleCount > 0 ? CountComponents(atlas.Mesh) : 0,
                ["xa_cov"] = cov,
                ["xa_tex_rms"] = qm.GetValueOrDefault("tex_rms", double.NaN),
                ["xa_tex_p95"] = qm.GetValueOrDefault("tex_p95", double.NaN),
                ["xa_ov"] = ov.OverlappingPairs,
                ["xa_inv"] = ov.InvertedTriangles,
                ["xa_deg"] = ov.DegenerateTriangles
            };
            Console.WriteLine(JsonSerializer.Serialize(row, JsonOpts));
        } else {
            throw new ArgumentException("unknown mode: " + mode);
        }
    }
}
