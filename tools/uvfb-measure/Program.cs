// Measurement only (#4727): one mesh, one variant (0 = P1 on, 1 = P1 off), one JSON line.
// Usage: prog <mesh> <variant 0|1>
using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Reflection;
using System.Security.Cryptography;
using System.Text.Json;
using g3;
using gs;

static class Program
{
    static int Main(string[] args)
    {
        string path = args[0];
        int variant = int.Parse(args[1]);
        var r = new Dictionary<string, object> { ["file"] = System.IO.Path.GetFileName(path), ["variant"] = variant };
        var builder = new DMesh3Builder();
        IOReadResult rr = StandardMeshReader.ReadFile(path, new ReadOptions(), builder);
        if (rr.code != IOCode.Ok || builder.Meshes.Count == 0) {
            r["status"] = "ReadFailed"; r["error"] = rr.message; Console.WriteLine(JsonSerializer.Serialize(r)); return 0;
        }
        DMesh3 mesh = builder.Meshes[0];
        for (int i = 1; i < builder.Meshes.Count; ++i) MeshEditor.Append(mesh, builder.Meshes[i]);
        new MergeCoincidentEdges(mesh) { MergeDistance = 0 }.Apply();
        double area = 0;
        foreach (int tid in mesh.TriangleIndices()) area += mesh.GetTriArea(tid);
        r["tris"] = mesh.TriangleCount; r["area"] = area;

        UVAtlasGenerator.DisableP1 = variant == 1;
        var gen = new UVAtlasGenerator(mesh);
        var sw = Stopwatch.StartNew();
        gen.Compute();
        r["ms"] = sw.Elapsed.TotalMilliseconds;
        r["status"] = gen.Status.ToString();
        r["components"] = gen.ComponentCount;
        r["charts"] = gen.ChartCount;
        r["coverage"] = gen.Coverage;
        r["seam_rel"] = area > 0 ? gen.SeamLength / Math.Sqrt(area) : 0;
        r["p1_runs"] = UVAtlasGenerator.P1Runs;
        var retries = typeof(UVAtlasGenerator).GetField("Retries", BindingFlags.NonPublic | BindingFlags.Instance).GetValue(gen);
        r["retries"] = retries;
        if (gen.Overlap != null) {
            r["overlap_pairs"] = gen.Overlap.OverlappingPairs;
            r["inverted"] = gen.Overlap.InvertedTriangles;
            r["degenerate_uv"] = gen.Overlap.DegenerateTriangles;
        }
        r["float_defects"] = gen.FloatRoundingDefects;
        var d = gen.Distortion;
        if (d != null) {
            r["mean_conformal"] = d.MeanConformal; r["max_conformal"] = d.MaxConformal;
            r["mean_area"] = d.MeanAreaDistortion; r["max_area"] = d.MaxAreaDistortion;
        }
        if (gen.UV != null) {
            var bytes = new byte[gen.UV.Length * 16];
            for (int i = 0; i < gen.UV.Length; ++i) {
                BitConverter.GetBytes(gen.UV[i].x).CopyTo(bytes, i * 16);
                BitConverter.GetBytes(gen.UV[i].y).CopyTo(bytes, i * 16 + 8);
            }
            r["uv_sha256"] = Convert.ToHexString(SHA256.HashData(bytes)).Substring(0, 16);
        }
        Console.WriteLine(JsonSerializer.Serialize(r));
        return 0;
    }
}
