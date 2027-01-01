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

        if (!Canary() || !HollowCanary()) { Console.WriteLine("CANARY FAIL"); return 1; }
        // (rerun of 1 January on the finer default: "i/n" takes every n-th file from the i-th)
        int part = 0, parts = 1;
        if (args.Length > 1) { var p = args[0].Split('/'); part = int.Parse(p[0]); parts = int.Parse(p[1]); }
        Console.WriteLine("CANARY PASS");

        if (part == 0)
            foreach (var (name, mesh) in Made())
                All(name, mesh);

        int cases = 0, passed = 0;
        if (args.Length > 0 && Directory.Exists(args[^1])) {
            foreach (string file in Directory.GetFiles(args[^1]).Where(f => Path.GetFileName(f).StartsWith("thingi_")).OrderBy(f => f, StringComparer.Ordinal).Where((f, i) => i % parts == part)) {
                cases++;
                string name = Path.GetFileNameWithoutExtension(file);
                DMesh3 mesh = null;
                try { mesh = StandardMeshReader.ReadMergedMesh(file); } catch (Exception e) { Console.WriteLine($"row| {{\"case\":\"{name}\",\"read\":\"{e.GetType().Name}\"}}"); }
                if (mesh == null || mesh.TriangleCount == 0) continue;
                if (All(name, mesh)) passed++;
            }
        }
        // ("passed" = read, wrapped or refused, and judged: the faults are in the rows)
        Console.WriteLine($"REAL-DATA SUMMARY: cases={cases} passed={passed}");
        Directory.Delete(temp, true);
        return 0;
    }

    // "default": nothing set (1/100, 1/3000); "repair": the alpha and offset of the repair's fallback, all else default;
    // "old": the default before #4708 (1/20, 1/600, every facet refined), for the time and for the hollow share of "default"
    static readonly (string, double, double)[] Arms = { ("old", 20, 600), ("default", 0, 0), ("repair", 300, 3000) };

    static readonly Dictionary<string, DMesh3> results = new Dictionary<string, DMesh3>();

    static bool All(string name, DMesh3 mesh)
    {
        results.Clear();
        bool all = true;
        foreach (var (arm, alpha, offset) in Arms)
            all &= Run(name, arm, mesh, alpha, offset);
        if (results.TryGetValue("old", out DMesh3 a) && results.TryGetValue("default", out DMesh3 b)) {
            int gone = HollowCount(mesh, a, b, out int inside, out int enclosed);
            int deepGone = HollowCount(mesh, a, b, out _, out int deep, true);
            Console.WriteLine($"deep| {{\"case\":\"{name}\",\"enclosed\":{deep},\"share\":{(deep < 40 ? -1 : deepGone / (double)deep).ToString("F3", CultureInfo.InvariantCulture)}}}");
            Console.WriteLine($"hollow| {{\"case\":\"{name}\",\"points\":{inside},\"enclosed\":{enclosed},\"share\":{(enclosed < 40 ? -1 : gone / (double)enclosed).ToString("F3", CultureInfo.InvariantCulture)}}}");
        }
        return all;
    }

    // (as RealDataModulesThingi/Program.WrapHollow.cs: random points inside the old wrap that the input surrounds, at least 58 of 64 directions
    // hit it; counted are those outside the new wrap)
    static int HollowCount(DMesh3 mesh, DMesh3 old, DMesh3 now, out int inside, out int enclosed, bool deep = false)
    {
        // deep: only points farther than twice the old offset from the input, so that the thinner walls of the new wrap around single
        // sheets do not count
        var t0 = new DMeshAABBTree3(old, true);
        var t1 = new DMeshAABBTree3(now, true);
        var tree = new DMeshAABBTree3(mesh, true);
        var box = old.CachedBounds;
        var rng = new Random(1);
        inside = enclosed = 0;
        int gone = 0;
        for (int k = 0; k < 80000 && inside < 2000; ++k) {
            var p = new Vector3d(box.Min.x + rng.NextDouble() * box.Width, box.Min.y + rng.NextDouble() * box.Height, box.Min.z + rng.NextDouble() * box.Depth);
            if (Math.Abs(t0.FastWindingNumber(p)) < 0.5) continue;
            inside++;
            int miss = 0;
            for (int i = 0; i < 64 && miss <= 6; ++i) {
                double z = 1 - (2 * i + 1) / 64.0, r = Math.Sqrt(1 - z * z), a = i * Math.PI * (3 - Math.Sqrt(5));
                if (tree.FindNearestHitTriangle(new Ray3d(p, new Vector3d(r * Math.Cos(a), r * Math.Sin(a), z), true)) == DMesh3.InvalidID) miss++;
            }
            if (miss > 6) continue;
            if (deep) {
                int t = tree.FindNearestTriangle(p);
                var q = new DistPoint3Triangle3(p, new Triangle3d(mesh.GetVertex(mesh.GetTriangle(t).a), mesh.GetVertex(mesh.GetTriangle(t).b), mesh.GetVertex(mesh.GetTriangle(t).c)));
                if (Math.Sqrt(q.GetSquared()) < 2 * mesh.CachedBounds.DiagonalLength / 600) continue;
            }
            enclosed++;
            if (Math.Abs(t1.FastWindingNumber(p)) < 0.5) gone++;
        }
        return gone;
    }

    // a closed box stays filled under the finer default; a box of single sheets with a window 0.04 diagonals wide is filled
    // by the old wrap and hollow under the default (ball 0.02 wide)
    static bool HollowCanary()
    {
        foreach (bool window in new[] { false, true }) {
            double w = window ? 0.04 * 6 * Math.Sqrt(3) : 0, lo = 3 - w / 2, hi = 3 + w / 2;
            var m = new DMesh3();
            Action<Vector3d, Vector3d, Vector3d, Vector3d> quad = (a, b, c, d) => {
                int i = m.AppendVertex(a), j = m.AppendVertex(b), k = m.AppendVertex(c), l = m.AppendVertex(d);
                m.AppendTriangle(i, j, k); m.AppendTriangle(i, k, l);
            };
            quad(new Vector3d(0, 0, 0), new Vector3d(0, 6, 0), new Vector3d(6, 6, 0), new Vector3d(6, 0, 0));
            quad(new Vector3d(0, 0, 0), new Vector3d(6, 0, 0), new Vector3d(6, 0, 6), new Vector3d(0, 0, 6));
            quad(new Vector3d(6, 0, 0), new Vector3d(6, 6, 0), new Vector3d(6, 6, 6), new Vector3d(6, 0, 6));
            quad(new Vector3d(6, 6, 0), new Vector3d(0, 6, 0), new Vector3d(0, 6, 6), new Vector3d(6, 6, 6));
            quad(new Vector3d(0, 6, 0), new Vector3d(0, 0, 0), new Vector3d(0, 0, 6), new Vector3d(0, 6, 6));
            Action<double, double, double, double> lid = (x0, y0, x1, y1) => { if (x1 > x0 && y1 > y0) quad(new Vector3d(x0, y0, 6), new Vector3d(x1, y0, 6), new Vector3d(x1, y1, 6), new Vector3d(x0, y1, 6)); };
            lid(0, 0, 6, lo); lid(0, hi, 6, 6); lid(0, lo, lo, hi); lid(hi, lo, 6, hi);
            var old = Wrapper(m, 20, 600);
            var now = Wrapper(m, 0, 0);
            if (!old.Compute() || !now.Compute()) return false;
            int gone = HollowCount(m, old.Result, now.Result, out _, out int enclosed);
            Console.WriteLine($"canary hollow window={window}: {gone} of {enclosed}");
            int deepGone = HollowCount(m, old.Result, now.Result, out _, out int deep, true);
            Console.WriteLine($"canary deep window={window}: {deepGone} of {deep}");
            if (deep < 1000 || (window ? deepGone < 0.8 * deep : deepGone > 0.1 * deep)) return false;
            if (enclosed < 1000 || (window ? gone < 0.8 * enclosed : gone > 0.1 * enclosed)) return false;
        }
        return true;
    }

    static MeshAlphaWrap Wrapper(DMesh3 mesh, double relAlpha, double relOffset)
    {
        var wrap = new MeshAlphaWrap(new DMesh3(mesh, true));
        if (relAlpha > 0) { wrap.RelativeAlpha = relAlpha; wrap.RelativeOffset = relOffset; }
        if (relAlpha == 20) {
            var f = typeof(MeshAlphaWrap).GetField("SkipNearFacets", System.Reflection.BindingFlags.NonPublic | System.Reflection.BindingFlags.Instance);
            f.SetValue(wrap, false);
        }
        return wrap;
    }

    static bool Run(string name, string arm, DMesh3 mesh, double relAlpha, double relOffset)
    {
        var sw = Stopwatch.StartNew();
        var wrap = Wrapper(mesh, relAlpha, relOffset);
        wrap.CancelF = () => sw.Elapsed.TotalSeconds > 300;
        bool ok;
        try { ok = wrap.Compute(); }
        catch (Exception e) { Console.WriteLine($"row| {{\"case\":\"{name}\",\"arm\":\"{arm}\",\"status\":\"Exception\",\"faults\":[\"exception {e.GetType().Name}\"]}}"); return true; }
        long ms = sw.ElapsedMilliseconds;
        string head = $"row| {{\"case\":\"{name}\",\"arm\":\"{arm}\",\"status\":\"{wrap.Status}\",\"ok\":{(ok ? "true" : "false")},\"ms\":{ms}";
        if (!ok || wrap.Result == null) { Console.WriteLine(head + "}"); return true; }
        results[arm] = wrap.Result;
        head += $",\"tris\":{wrap.Result.TriangleCount},\"alpha\":{(wrap.UsedAlpha / mesh.CachedBounds.DiagonalLength).ToString("G4", CultureInfo.InvariantCulture)},\"offset\":{(wrap.UsedOffset / mesh.CachedBounds.DiagonalLength).ToString("G4", CultureInfo.InvariantCulture)}";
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
