// Temporary (not for merge): times of the alpha wrap at its defaults, the library of this commit against the one with the two
// files in old/ (master 55d4ffc2), alternating on one machine. Each version runs in its own process over all files.
using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.IO;
using System.Linq;
using System.Security.Cryptography;
using g3;
using gs;

static class Program
{
    static DMesh3 Read(string f)
    {
        var b = new DMesh3Builder();
        if (StandardMeshReader.ReadFile(f, ReadOptions.Defaults, b).code != IOCode.Ok) return null;
        var m = new DMesh3();
        foreach (DMesh3 part in b.Meshes) MeshEditor.Append(m, part);
        return m;
    }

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

    // child <threads> <folder>: one line "name seconds hash" per file
    static void Child(int threads, string folder)
    {
        var files = Directory.GetFiles(folder).OrderBy(f => f, StringComparer.Ordinal).ToArray();
        var warm = Read(files[0]);
        for (int i = 0; i < 3; i++) new MeshAlphaWrap(warm) { MaxThreads = threads }.Compute();
        foreach (string f in files) {
            var m = Read(f);
            if (m == null) continue;
            var w = new MeshAlphaWrap(m) { MaxThreads = threads };
            var sw = Stopwatch.StartNew();
            w.Compute();
            Console.WriteLine($"{Path.GetFileName(f)} {sw.Elapsed.TotalSeconds:F3} {Hash(w)}");
        }
    }

    static string Sh(string exe, params string[] args)
    {
        var p = new ProcessStartInfo(exe) { RedirectStandardOutput = true };
        foreach (string a in args) p.ArgumentList.Add(a);
        using var proc = Process.Start(p);
        string o = proc.StandardOutput.ReadToEnd();
        proc.WaitForExit();
        if (proc.ExitCode != 0) throw new Exception(exe + " failed: " + o);
        return o;
    }

    static void Copy(string from, string to)
    {
        Directory.CreateDirectory(to);
        foreach (string f in Directory.GetFiles(from)) File.Copy(f, Path.Combine(to, Path.GetFileName(f)));
        foreach (string d in Directory.GetDirectories(from)) {
            string n = Path.GetFileName(d);
            if (n is ".git" or "bin" or "obj" or "tests") continue;
            Copy(d, Path.Combine(to, n));
        }
    }

    static int Main(string[] args)
    {
        if (args[0] == "child") { Child(int.Parse(args[1]), args[2]); return 0; }
        string data = args[^1], root = Directory.GetCurrentDirectory();
        string old = Path.Combine(Path.GetTempPath(), "g3old" + Environment.ProcessId);
        Copy(root, old);
        string here = Path.Combine(root, "benchmarks", "AlphaWrapBits", "old");
        File.Copy(Path.Combine(here, "oracle.txt"), Path.Combine(old, "mesh_ops", "AlphaWrapOracle.NearFacets.cs"), true);
        File.Copy(Path.Combine(here, "skip.txt"), Path.Combine(old, "mesh_ops", "MeshAlphaWrap.SkipNearFacets.cs"), true);
        string project = Path.Combine(old, "benchmarks", "AlphaWrapBits");
        Sh("dotnet", "build", project, "-c", "Release", "-o", Path.Combine(old, "out"));
        string[] dlls = { Path.Combine(old, "out", "AlphaWrapBits.dll"), typeof(Program).Assembly.Location };

        var box = new TrivialBox3Generator { Box = new Box3d(Vector3d.Zero, 0.5 * Vector3d.One) }.Generate().MakeDMesh();
        var c = new MeshAlphaWrap(box);
        bool canary = c.Compute() && MeshRobustRepair.NotCleanReason(c.Result) == "" && new DMeshAABBTree3(c.Result, true).FastWindingNumber(Vector3d.Zero) > 0.5;
        Console.WriteLine(canary ? "CANARY PASS" : "CANARY FAIL");

        int cases = Directory.GetFiles(data).Length;
        var bad = new HashSet<string>();
        var read = new HashSet<string>();
        foreach (int threads in new[] { 1, 4 }) {
            var best = new[] { new Dictionary<string, double>(), new Dictionary<string, double>() };
            var hash = new Dictionary<string, string>();
            for (int round = 0; round < 2; round++)
                foreach (int v in round == 0 ? new[] { 0, 1 } : new[] { 1, 0 })
                    foreach (string line in Sh("dotnet", dlls[v], "child", threads.ToString(), data).Split('\n', StringSplitOptions.RemoveEmptyEntries)) {
                        var q = line.Trim().Split(' ');
                        double t = double.Parse(q[1]);
                        best[v][q[0]] = best[v].TryGetValue(q[0], out double b) ? Math.Min(b, t) : t;
                        read.Add(q[0]);
                        if (!hash.TryAdd(q[0], q[2]) && hash[q[0]] != q[2]) bad.Add(q[0]);
                    }
            var ratios = best[0].Keys.Select(k => best[0][k] / best[1][k]).OrderBy(x => x).ToArray();
            foreach (string k in best[0].Keys) Console.WriteLine($"file threads={threads} {k} old={best[0][k]:F3} new={best[1][k]:F3}");
            double a = best[0].Values.Sum(), n = best[1].Values.Sum();
            Console.WriteLine($"TIMES threads={threads} files={ratios.Length} old={a:F2} new={n:F2} sum-factor={a / n:F2} median-factor={ratios[ratios.Length / 2]:F2} min={ratios[0]:F2} max={ratios[^1]:F2}");
        }
        Console.WriteLine($"different results: {bad.Count}");
        Console.WriteLine($"REAL-DATA SUMMARY: cases={cases} passed={read.Count - bad.Count}");
        return 0;
    }
}
