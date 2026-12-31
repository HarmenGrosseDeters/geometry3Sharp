// A/B timing of UVAtlasGenerator (plain defaults). args: <canary-cube | canary-grid | file.glb> <warm runs> <measured runs>
using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.IO;
using System.Security.Cryptography;
using g3;
using gs;

static class P
{
    static int Main(string[] args)
    {
        DMesh3 m = args[0] == "canary-cube" ? Cube() : args[0] == "canary-grid" ? Grid(320) : Load(args[0]);
        int warm = int.Parse(args[1]), runs = int.Parse(args[2]);
        var times = new List<double>();
        string hash = null, info = null;
        for (int k = 0; k < warm + runs; ++k) {
            var g = new UVAtlasGenerator(m);
            var cpu0 = Process.GetCurrentProcess().TotalProcessorTime;
            var sw = Stopwatch.StartNew();
            g.Compute();
            double s = sw.Elapsed.TotalSeconds, cpu = (Process.GetCurrentProcess().TotalProcessorTime - cpu0).TotalSeconds;
            string h = Hash(g);
            if (hash != null && h != hash) { Console.WriteLine("NOT REPEATABLE " + h + " " + hash); return 2; }
            hash = h;
            info = $"status={g.Status} charts={g.ChartCount} coverage={g.Coverage:F4} cpu={cpu:F2}";
            if (k >= warm) times.Add(s);
        }
        times.Sort();
        Console.WriteLine($"RESULT median_s={times[times.Count / 2]:F4} min_s={times[0]:F4} hash={hash} tris={m.TriangleCount} cores={Environment.ProcessorCount} {info}");
        return 0;
    }

    static string Hash(UVAtlasGenerator g)
    {
        var ms = new MemoryStream();
        var w = new BinaryWriter(ms);
        w.Write(g.Status.ToString()); w.Write(g.Error ?? ""); w.Write(g.ChartCount); w.Write(g.ChartsOverLimit); w.Write(g.Coverage);
        if (g.UV != null) foreach (var u in g.UV) { w.Write(u.x); w.Write(u.y); }
        if (g.AtlasMesh != null) {
            foreach (int v in g.AtlasMesh.VertexIndices()) { var p = g.AtlasMesh.GetVertex(v); w.Write(p.x); w.Write(p.y); w.Write(p.z); }
            foreach (int t in g.AtlasMesh.TriangleIndices()) { var x = g.AtlasMesh.GetTriangle(t); w.Write(x.a); w.Write(x.b); w.Write(x.c); }
        }
        foreach (var a in new[] { g.TriangleChart, g.AtlasToInputVertex, g.AtlasToInputTriangle })
            if (a != null) foreach (int i in a) w.Write(i);
        w.Flush();
        return Convert.ToHexString(SHA256.HashData(ms.ToArray())).Substring(0, 16);
    }

    static DMesh3 Load(string f)
    {
        var b = new DMesh3Builder();
        var rd = new StandardMeshReader { MeshBuilder = b };
        var res = rd.Read(f, ReadOptions.Defaults);
        if (res.code != IOCode.Ok) throw new Exception(res.message);
        var m = new DMesh3();
        foreach (var part in b.Meshes) MeshEditor.Append(m, part);
        new MergeCoincidentEdges(m) { MergeDistance = 0 }.Apply();
        return new DMesh3(m, true);
    }

    static DMesh3 Cube()
    {
        var box = new TrivialBox3Generator { Box = new Box3d(Vector3d.Zero, Vector3d.One), NoSharedVertices = false };
        box.Generate();
        return box.MakeDMesh();
    }

    // one bumpy disc of 2 n^2 triangles: reaches the parallel paths
    static DMesh3 Grid(int n)
    {
        var m = new DMesh3();
        for (int j = 0; j <= n; ++j)
            for (int i = 0; i <= n; ++i) {
                double x = (double)i / n - 0.5, y = (double)j / n - 0.5;
                m.AppendVertex(new Vector3d(x, y, 0.12 * Math.Sin(9 * x) * Math.Cos(7 * y)));
            }
        for (int j = 0; j < n; ++j)
            for (int i = 0; i < n; ++i) {
                int a = j * (n + 1) + i;
                m.AppendTriangle(a, a + 1, a + n + 2);
                m.AppendTriangle(a, a + n + 2, a + n + 1);
            }
        return m;
    }
}
