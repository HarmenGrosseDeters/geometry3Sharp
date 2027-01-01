// Temporary (not for merge): hashes and times of the alpha wrap at its defaults per file, on 1, 2 and 4 threads
using System;
using System.Diagnostics;
using System.IO;
using System.Linq;
using System.Security.Cryptography;
using g3;
using gs;

static class Program
{
    static string Hash(MeshAlphaWrap x)
    {
        var s = new MemoryStream();
        var w = new BinaryWriter(s);
        w.Write((int)x.Status);
        w.Write(x.ResultDistanceBound);
        DMesh3 m = x.Result;
        if (m != null) {
            foreach (int v in m.VertexIndices()) { Vector3d p = m.GetVertex(v); w.Write(v); w.Write(p.x); w.Write(p.y); w.Write(p.z); }
            foreach (int t in m.TriangleIndices()) { Index3i q = m.GetTriangle(t); w.Write(q.a); w.Write(q.b); w.Write(q.c); }
        }
        return Convert.ToHexString(SHA256.HashData(s.ToArray()))[..16];
    }

    static bool Run(string name, DMesh3 m)
    {
        var line = name + " in=" + m.TriangleCount;
        string first = null;
        bool same = true;
        foreach (int threads in new[] { 1, 2, 4 }) {
            var w = new MeshAlphaWrap(m) { MaxThreads = threads };
            var sw = Stopwatch.StartNew();
            w.Compute();
            line += $" t{threads}={sw.Elapsed.TotalSeconds:F2}";
            string h = Hash(w);
            if (first == null) { first = h; line += $" out={w.Result?.TriangleCount} {w.Status} hash={h}"; }
            same &= h == first;
        }
        Console.WriteLine(line + (same ? " threads-same" : " THREADS-DIFFER"));
        return same;
    }

    static int Main(string[] args)
    {
        var box = new TrivialBox3Generator { Box = new Box3d(Vector3d.Zero, 0.5 * Vector3d.One) }.Generate().MakeDMesh();
        var c = new MeshAlphaWrap(box);
        bool canary = c.Compute() && MeshRobustRepair.NotCleanReason(c.Result) == "" && new DMeshAABBTree3(c.Result, true).FastWindingNumber(Vector3d.Zero) > 0.5;
        Console.WriteLine(canary ? "CANARY PASS" : "CANARY FAIL");
        var files = Directory.GetFiles(args[^1]).OrderBy(f => f, StringComparer.Ordinal).ToArray();
        int passed = 0;
        foreach (string f in files) {
            var b = new DMesh3Builder();
            if (StandardMeshReader.ReadFile(f, ReadOptions.Defaults, b).code != IOCode.Ok) { Console.WriteLine(Path.GetFileName(f) + " unreadable"); continue; }
            var m = new DMesh3();
            foreach (DMesh3 part in b.Meshes) MeshEditor.Append(m, part);
            if (Run(Path.GetFileName(f), m)) passed++;
        }
        Console.WriteLine($"REAL-DATA SUMMARY: cases={files.Length} passed={passed}");
        return 0;
    }
}
