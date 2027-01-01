// THROWAWAY (#4727 speed measurement): UVProfile runs warmups out.jsonl label model.obj...
using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.IO;
using System.Linq;
using System.Reflection;
using System.Text.Json;
using g3;

int runs = int.Parse(args[0]);
string outPath = args[1], label = args[2];
var flags = BindingFlags.Instance | BindingFlags.NonPublic | BindingFlags.Public;
Type prof = typeof(UVAtlasGenerator).Assembly.GetType("g3.UVProf");
bool serial = Environment.GetEnvironmentVariable("UVS") == "1";

foreach (string path in args.Skip(3)) {
    DMesh3 mesh;
    if (path.StartsWith("bumpy")) mesh = Bumpy(int.Parse(path.Substring(5)), 0.15);   // review of PR 4817, finding 5
    else {
        var builder = new DMesh3Builder();
        if (StandardMeshReader.ReadFile(path, new ReadOptions(), builder).code != IOCode.Ok) { Console.WriteLine("load failed " + path); continue; }
        mesh = builder.Meshes[0];
        for (int i = 1; i < builder.Meshes.Count; ++i) MeshEditor.Append(mesh, builder.Meshes[i]);
    }

    var results = new List<Dictionary<string, object>>();
    for (int run = -1; run < runs; ++run) {
        var gen = new UVAtlasGenerator(mesh) { Padding = 0.00390625 };
        if (serial)
            foreach (string f in new[] { "AutoSerialStarts", "AutoSerialGlue", "AutoSerialCut" })
                typeof(UVAtlasGenerator).GetField(f, flags).SetValue(gen, true);
        GC.Collect(); GC.WaitForPendingFinalizers(); GC.Collect();
        prof?.GetMethod("Reset").Invoke(null, null);
        var p = Process.GetCurrentProcess();
        TimeSpan cpu0 = p.TotalProcessorTime, pause0 = GC.GetTotalPauseDuration();
        long alloc0 = GC.GetTotalAllocatedBytes(true);
        int g0 = GC.CollectionCount(0), g2 = GC.CollectionCount(2);
        var sw = Stopwatch.StartNew();
        gen.Compute();
        sw.Stop();
        p.Refresh();
        if (run < 0) continue;
        var r = new Dictionary<string, object> {
            ["m"] = Path.GetFileNameWithoutExtension(path), ["label"] = label, ["faces"] = mesh.TriangleCount,
            ["st"] = gen.Status.ToString(), ["charts"] = gen.ChartCount, ["cov"] = gen.Coverage, ["ms"] = sw.Elapsed.TotalMilliseconds,
            ["cpu"] = (p.TotalProcessorTime - cpu0).TotalMilliseconds, ["gcPause"] = (GC.GetTotalPauseDuration() - pause0).TotalMilliseconds,
            ["allocMB"] = (GC.GetTotalAllocatedBytes(true) - alloc0) / 1e6, ["gc0"] = GC.CollectionCount(0) - g0, ["gc2"] = GC.CollectionCount(2) - g2,
            ["hash"] = Hash(gen), ["cores"] = Environment.ProcessorCount
        };
        if (prof != null) {
            double f = 1000.0 / Stopwatch.Frequency;
            var ticks = (System.Collections.Concurrent.ConcurrentDictionary<string, long>)prof.GetField("Ticks").GetValue(null);
            var calls = (System.Collections.Concurrent.ConcurrentDictionary<string, long>)prof.GetField("Calls").GetValue(null);
            r["t"] = ticks.ToDictionary(kv => kv.Key, kv => Math.Round(kv.Value * f, 3));
            r["n"] = calls.ToDictionary(kv => kv.Key, kv => kv.Value);
            r["tickms"] = f;
        }
        results.Add(r);
    }
    if (results.Count == 0) continue;
    if (results.Select(x => (string)x["hash"]).Distinct().Count() != 1) Console.WriteLine("HASHES DIFFER BETWEEN RUNS " + path);
    var med = results.OrderBy(x => (double)x["ms"]).ElementAt(results.Count / 2);
    med["allms"] = results.Select(x => Math.Round((double)x["ms"], 1)).ToArray();
    string line = JsonSerializer.Serialize(med);
    File.AppendAllText(outPath, line + "\n");
    Console.WriteLine("ROW " + line);
}

static DMesh3 Bumpy(int ev, double amp)
{
    var m = new Sphere3Generator_NormalizedCube { EdgeVertices = ev, Radius = 1 }.Generate().MakeDMesh();
    foreach (int v in m.VertexIndices().ToList()) { var p = m.GetVertex(v); m.SetVertex(v, p * (1 + amp * Math.Sin(6 * p.x + 1) * Math.Cos(5 * p.y) * Math.Sin(7 * p.z + 2))); }
    return m;
}

static string Hash(UVAtlasGenerator g)
{
    var ms = new MemoryStream();
    var w = new BinaryWriter(ms);
    if (g.AtlasMesh != null && g.UV != null) {
        foreach (int t in g.AtlasMesh.TriangleIndices()) { Index3i f = g.AtlasMesh.GetTriangle(t); w.Write(f.a); w.Write(f.b); w.Write(f.c); w.Write(g.TriangleChart[t]); w.Write(g.AtlasToInputTriangle[t]); }
        foreach (var u in g.UV) { w.Write(BitConverter.DoubleToInt64Bits(u.x)); w.Write(BitConverter.DoubleToInt64Bits(u.y)); }
    }
    return Convert.ToHexString(System.Security.Cryptography.SHA256.HashData(ms.ToArray()))[..16];
}
