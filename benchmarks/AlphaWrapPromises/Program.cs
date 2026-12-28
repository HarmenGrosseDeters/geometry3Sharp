// Search for silent faults of MeshAlphaWrap (#3494): wraps every input with the defaults and with the settings of the repair's
// fallback and gives input and result to judge_wrap.cpp, which shares no code with the library. Prints counts and names only.
//   dotnet run -c Release -- <folder with thingi_* files> | <nothing: canary and made inputs only>
using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Globalization;
using System.IO;
using System.Linq;
using System.Text.Json;
using g3;
using gs;

static class Program
{
    static string judge, temp;

    static int Main(string[] args)
    {
        temp = Directory.CreateTempSubdirectory("g3aw_").FullName;
        string root = AppContext.BaseDirectory;
        while (!File.Exists(Path.Combine(root, "geometry3Sharp_netstandard.csproj"))) root = Path.GetDirectoryName(root.TrimEnd(Path.DirectorySeparatorChar));
        judge = Path.Combine(temp, "judge_wrap");
        var gpp = Process.Start("g++", new[] { "-O3", "-std=c++17", "-pthread", Path.Combine(root, "benchmarks", "AlphaWrapPromises", "judge_wrap.cpp"), "-o", judge });
        gpp.WaitForExit();
        if (gpp.ExitCode != 0) return 1;

        if (!Canary()) { Console.WriteLine("CANARY FAIL"); return 1; }
        Console.WriteLine("CANARY PASS");

        foreach (var (name, mesh) in Made())
            foreach (var (arm, alpha, offset) in Arms)
                Run(name, arm, mesh, alpha, offset);

        int cases = 0, passed = 0;
        if (args.Length > 0 && Directory.Exists(args[^1])) {
            foreach (string file in Directory.GetFiles(args[^1]).Where(f => Path.GetFileName(f).StartsWith("thingi_")).OrderBy(f => f, StringComparer.Ordinal)) {
                cases++;
                string name = Path.GetFileNameWithoutExtension(file);
                DMesh3 mesh = null;
                try { mesh = StandardMeshReader.ReadMergedMesh(file); } catch (Exception e) { Console.WriteLine($"row| {{\"case\":\"{name}\",\"read\":\"{e.GetType().Name}\"}}"); }
                if (mesh == null || mesh.TriangleCount == 0) continue;
                bool all = true;
                foreach (var (arm, alpha, offset) in Arms)
                    all &= Run(name, arm, mesh, alpha, offset);
                if (all) passed++;
            }
        }
        // ("passed" = read, wrapped or refused, and judged: the faults are in the rows)
        Console.WriteLine($"REAL-DATA SUMMARY: cases={cases} passed={passed}");
        Directory.Delete(temp, true);
        return 0;
    }

    static readonly (string, double, double)[] Arms = { ("default", 20, 600), ("repair", 300, 3000) };

    static bool Run(string name, string arm, DMesh3 mesh, double relAlpha, double relOffset)
    {
        var sw = Stopwatch.StartNew();
        var wrap = new MeshAlphaWrap(new DMesh3(mesh, true)) { RelativeAlpha = relAlpha, RelativeOffset = relOffset };
        wrap.CancelF = () => sw.Elapsed.TotalSeconds > 120;
        bool ok;
        try { ok = wrap.Compute(); }
        catch (Exception e) { Console.WriteLine($"row| {{\"case\":\"{name}\",\"arm\":\"{arm}\",\"status\":\"Exception\",\"faults\":[\"exception {e.GetType().Name}\"]}}"); return true; }
        long ms = sw.ElapsedMilliseconds;
        string head = $"row| {{\"case\":\"{name}\",\"arm\":\"{arm}\",\"status\":\"{wrap.Status}\",\"ok\":{(ok ? "true" : "false")},\"ms\":{ms}";
        if (!ok || wrap.Result == null) { Console.WriteLine(head + "}"); return true; }
        head += $",\"manifold_flips\":{(wrap.Counts.TryGetValue("manifold_flips", out long f) ? f : 0)}";
        string verdict = Judge(mesh, wrap.Result, wrap.UsedAlpha, wrap.UsedOffset, out var faults);
        if (verdict == null) { Console.WriteLine(head + ",\"judge\":\"failed\"}"); return false; }
        Console.WriteLine(head + $",\"faults\":[{string.Join(",", faults.Select(f => "\"" + f + "\""))}],{verdict.Substring(1)}");
        return true;
    }

    static string Judge(DMesh3 input, DMesh3 output, double alpha, double offset, out List<string> faults)
    {
        faults = new List<string>();
        string a = Path.Combine(temp, "in.g3ar"), b = Path.Combine(temp, "out.g3ar");
        Write(a, input);
        Write(b, output);
        var psi = new ProcessStartInfo(judge) { RedirectStandardOutput = true };
        foreach (string s in new[] { a, b, alpha.ToString("R", CultureInfo.InvariantCulture), offset.ToString("R", CultureInfo.InvariantCulture) }) psi.ArgumentList.Add(s);
        using var p = Process.Start(psi);
        var text = p.StandardOutput.ReadToEndAsync();
        if (!p.WaitForExit(300_000)) { p.Kill(); return null; }
        if (p.ExitCode != 0) return null;
        string json = text.Result.Trim();
        var j = JsonDocument.Parse(json).RootElement;
        double N(string k) => j.GetProperty(k).GetDouble();
        if (!j.GetProperty("finite").GetBoolean()) faults.Add("not finite");
        foreach (string k in new[] { "boundary", "nonmanifold", "bowtie", "inconsistent", "inverted", "cavities", "dup_vertex_tris" })
            if (N(k) > 0) faults.Add(k);
        if (N("si_pairs") > 0) faults.Add("self-intersection");
        if (N("volume") <= 0) faults.Add("volume not positive");
        if (N("touching") > 0) faults.Add("touches input");
        if (N("parts_outside") > 0) faults.Add("input outside");
        if (N("min_offset_ratio") < 0.99) faults.Add("vertex closer than offset");
        if (N("max_offset_ratio") > 1.01) faults.Add("vertex off the offset surface");
        if (N("far_ratio") > 1.1) faults.Add("too far from input");
        bool clean = N("in_boundary") == 0 && N("in_nonmanifold") == 0 && N("in_inconsistent") == 0 && N("in_si") == 0;
        if (clean && N("lost_points") > 0) faults.Add("solid lost");
        return json;
    }

    // triangle soup as G3AR: int32 version, vertex and triangle count, doubles, int32 triples
    static void Write(string path, DMesh3 m)
    {
        using var w = new BinaryWriter(File.Create(path));
        var map = new Dictionary<int, int>();
        w.Write(new[] { (byte)'G', (byte)'3', (byte)'A', (byte)'R' });
        w.Write(1);
        w.Write(m.VertexCount);
        w.Write(m.TriangleCount);
        foreach (int v in m.VertexIndices()) {
            map[v] = map.Count;
            Vector3d q = m.GetVertex(v);
            w.Write(q.x); w.Write(q.y); w.Write(q.z);
        }
        foreach (int t in m.TriangleIndices()) {
            Index3i tv = m.GetTriangle(t);
            w.Write(map[tv.a]); w.Write(map[tv.b]); w.Write(map[tv.c]);
        }
    }

    // -- canary: a good wrap passes, planted faults are found

    static DMesh3 Box(double s, Vector3d at, bool inward = false)
    {
        var m = new DMesh3();
        for (int k = 0; k < 8; ++k) m.AppendVertex(at + s * new Vector3d((k & 1) - 0.5, ((k >> 1) & 1) - 0.5, ((k >> 2) & 1) - 0.5));
        int[][] q = { new[] { 0, 2, 3, 1 }, new[] { 4, 5, 7, 6 }, new[] { 0, 1, 5, 4 }, new[] { 2, 6, 7, 3 }, new[] { 0, 4, 6, 2 }, new[] { 1, 3, 7, 5 } };
        foreach (var f in q) {
            var t = new[] { new Index3i(f[0], f[1], f[2]), new Index3i(f[0], f[2], f[3]) };
            foreach (var x in t) m.AppendTriangle(inward ? new Index3i(x.a, x.c, x.b) : x);
        }
        return m;
    }

    static void Append(DMesh3 to, DMesh3 from)
    {
        var map = new Dictionary<int, int>();
        foreach (int v in from.VertexIndices()) map[v] = to.AppendVertex(from.GetVertex(v));
        foreach (int t in from.TriangleIndices()) {
            Index3i tv = from.GetTriangle(t);
            to.AppendTriangle(map[tv.a], map[tv.b], map[tv.c]);
        }
    }

    static bool Canary()
    {
        DMesh3 cube = Box(1, Vector3d.Zero);
        var wrap = new MeshAlphaWrap(cube);
        if (!wrap.Compute()) return false;
        bool Check(string name, DMesh3 result, string expected)
        {
            if (Judge(cube, result, wrap.UsedAlpha, wrap.UsedOffset, out var faults) == null) return false;
            bool ok = expected == null ? faults.Count == 0 : faults.Contains(expected);
            Console.WriteLine($"canary {name}: {string.Join(", ", faults)} -> {(ok ? "as expected" : "WRONG")}");
            return ok;
        }
        var shrunk = new DMesh3(wrap.Result, true);
        foreach (int v in shrunk.VertexIndices()) shrunk.SetVertex(v, 0.9 * shrunk.GetVertex(v));
        var open = new DMesh3(wrap.Result, true);
        open.RemoveTriangle(open.TriangleIndices().First());
        var hollow = new DMesh3(wrap.Result, true);
        Append(hollow, Box(0.5, Vector3d.Zero, true));
        var crossing = new DMesh3(wrap.Result, true);
        Append(crossing, Box(0.3, new Vector3d(0.5, 0.1, 0.1)));
        var spike = new DMesh3(wrap.Result, true);
        int sv = spike.VertexIndices().First();
        spike.SetVertex(sv, 1.05 * spike.GetVertex(sv));
        return Check("cube", wrap.Result, null)
            & Check("spike", spike, "vertex off the offset surface")
            & Check("shrunk", shrunk, "input outside")
            & Check("open", open, "boundary")
            & Check("hollow", hollow, "solid lost")
            & Check("crossing", crossing, "self-intersection");
    }

    // -- made inputs

    static IEnumerable<(string, DMesh3)> Made()
    {
        var rng = new Random(20261228);
        Vector3d P() => new Vector3d(rng.NextDouble(), rng.NextDouble(), rng.NextDouble());
        var soup = new DMesh3();
        for (int i = 0; i < 300; ++i) {
            Vector3d c = P();
            soup.AppendTriangle(soup.AppendVertex(c), soup.AppendVertex(c + 0.1 * (P() - 0.5 * Vector3d.One)), soup.AppendVertex(c + 0.1 * (P() - 0.5 * Vector3d.One)));
        }
        yield return ("soup", soup);
        var sheets = new DMesh3();
        for (int k = 0; k < 3; ++k) {
            int a = sheets.AppendVertex(new Vector3d(0, 0, 0.001 * k)), b = sheets.AppendVertex(new Vector3d(1, 0, 0.001 * k));
            int c = sheets.AppendVertex(new Vector3d(1, 1, 0.001 * k)), d = sheets.AppendVertex(new Vector3d(0, 1, 0.001 * k));
            sheets.AppendTriangle(a, b, c);
            sheets.AppendTriangle(a, c, d);
        }
        yield return ("thin sheets", sheets);
        var sliver = new DMesh3();
        sliver.AppendTriangle(sliver.AppendVertex(new Vector3d(0, 0, 0)), sliver.AppendVertex(new Vector3d(1, 0, 0)), sliver.AppendVertex(new Vector3d(0.5, 1e-9, 0)));
        Append(sliver, Box(0.2, new Vector3d(0.5, 0.5, 0.5)));
        yield return ("sliver and box", sliver);
        yield return ("box far from the origin", Box(1, new Vector3d(500000, 5712043.5, 0)));
        yield return ("tiny box", Box(1e-6, Vector3d.Zero));
        yield return ("huge box", Box(1e9, Vector3d.Zero));
        var mixed = Box(1, Vector3d.Zero);
        Append(mixed, Box(0.001, new Vector3d(3, 0, 0)));
        yield return ("box and far speck", mixed);
        var touching = Box(1, Vector3d.Zero);
        Append(touching, Box(1, new Vector3d(1, 1, 0)));
        yield return ("boxes touching along an edge", touching);
        var nested = Box(1, Vector3d.Zero);
        Append(nested, Box(0.6, Vector3d.Zero, true));
        yield return ("hollow box", nested);
        var open = Box(1, Vector3d.Zero);
        open.RemoveTriangle(0);
        open.RemoveTriangle(1);
        yield return ("box without one face", open);
    }
}
