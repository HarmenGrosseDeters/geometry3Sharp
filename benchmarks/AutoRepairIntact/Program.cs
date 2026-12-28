// Does the cleanup, on by default since #3423, make an intact file worse? MeshAutoRepair without and with it, judged by
// judge_intact.cpp, which shares no code with the library. Prints counts and names only.
//   dotnet run -c Release -- <folder with thingi_* and part_* files> | <nothing: canary and made parts only>
using System;
using System.Collections.Generic;
using System.Diagnostics;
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
        temp = Directory.CreateTempSubdirectory("g3ai_").FullName;
        string root = AppContext.BaseDirectory;
        while (!File.Exists(Path.Combine(root, "geometry3Sharp_netstandard.csproj"))) root = Path.GetDirectoryName(root.TrimEnd(Path.DirectorySeparatorChar));
        judge = Path.Combine(temp, "judge_intact");
        var gpp = Process.Start("g++", new[] { "-O3", "-std=c++17", "-pthread", Path.Combine(root, "benchmarks", "AutoRepairIntact", "judge_intact.cpp"), "-o", judge });
        gpp.WaitForExit();
        if (gpp.ExitCode != 0) return 1;

        if (!Canary()) { Console.WriteLine("CANARY FAIL"); return 1; }
        Console.WriteLine("CANARY PASS");

        foreach (var (name, mesh) in Made())
            Run(name, mesh);

        int cases = 0, passed = 0;
        var files = new List<string>();
        if (args.Length > 0 && Directory.Exists(args[^1]))
            files.AddRange(Directory.GetFiles(args[^1]).Where(f => Path.GetFileName(f).StartsWith("thingi_")).OrderBy(f => f, StringComparer.Ordinal));
        foreach (string a in args)
            if (a.StartsWith("parts="))
                files.AddRange(Parts(Path.Combine(root, "benchmarks", "AutoRepairIntact", "parts_library.py"), int.Parse(a.Substring(6))));
        if (files.Count > 0) {
            foreach (string file in files) {
                // (the summary counts the sample of the workflow; CAD parts come on top)
                bool sample = Path.GetFileName(file).StartsWith("thingi_");
                if (sample) cases++;
                string name = Path.GetFileNameWithoutExtension(file);
                DMesh3 mesh = null;
                try {
                    mesh = StandardMeshReader.ReadMergedMesh(file);
                    // (STL: corners at the same place are one vertex)
                    if (mesh != null && Path.GetExtension(file).ToLowerInvariant() == ".stl") mesh = Welded(mesh);
                } catch (Exception e) { Console.WriteLine($"row| {{\"case\":\"{name}\",\"read\":\"{e.GetType().Name}\"}}"); }
                if (mesh == null || mesh.TriangleCount == 0) continue;
                if (Run(name, mesh) && sample) passed++;
            }
        }
        // ("passed" = read and judged, whatever the verdict: the verdicts are in the rows)
        Console.WriteLine($"REAL-DATA SUMMARY: cases={cases} passed={passed}");
        Directory.Delete(temp, true);
        return 0;
    }

    // CAD parts of the FreeCAD parts library (CC BY 3.0), one random file of each family; fetched, used and deleted
    static IEnumerable<string> Parts(string script, int count)
    {
        string clone = Path.Combine(temp, "parts"), list = Path.Combine(temp, "chosen.txt");
        Sh("git", "clone", "-q", "--filter=blob:none", "--depth", "1", "--no-checkout", "https://github.com/FreeCAD/FreeCAD-library.git", clone);
        Sh("git", "-C", clone, "log", "-1", "--format=parts library commit %H");
        Sh("python3", "-I", script, "select", clone, list);
        var files = new List<string>();
        foreach (string line in File.ReadAllLines(list).Take(count)) {
            string[] p = line.Split('\t');
            string file = Path.Combine(temp, "part_" + p[0] + ".stl");
            var psi = new ProcessStartInfo("git") { RedirectStandardOutput = true };
            foreach (string s in new[] { "-C", clone, "show", "HEAD:" + p[1] }) psi.ArgumentList.Add(s);
            using var git = Process.Start(psi);
            using (var to = File.Create(file))
                git.StandardOutput.BaseStream.CopyTo(to);
            git.WaitForExit();
            if (git.ExitCode == 0) files.Add(file);
        }
        return files;
    }

    static void Sh(string exe, params string[] args)
    {
        using var p = Process.Start(exe, args);
        p.WaitForExit();
        if (p.ExitCode != 0) throw new InvalidOperationException(exe + " failed");
    }

    static DMesh3 Welded(DMesh3 m)
    {
        var r = new DMesh3();
        var at = new Dictionary<Vector3d, int>();
        foreach (int t in m.TriangleIndices()) {
            Index3i tv = m.GetTriangle(t), n = Index3i.Zero;
            for (int j = 0; j < 3; ++j) {
                Vector3d v = m.GetVertex(tv[j]);
                if (!at.TryGetValue(v, out int id)) at[v] = id = r.AppendVertex(v);
                n[j] = id;
            }
            // (an edge of three triangles: that triangle keeps its own corners, the judge then calls the file not intact)
            if (n.a != n.b && n.b != n.c && n.c != n.a && r.AppendTriangle(n) < 0)
                r.AppendTriangle(r.AppendVertex(m.GetVertex(tv.a)), r.AppendVertex(m.GetVertex(tv.b)), r.AppendVertex(m.GetVertex(tv.c)));
        }
        return r;
    }

    static (DMesh3, long, bool?) Repair(DMesh3 m, bool cleanup)
    {
        var sw = Stopwatch.StartNew();
        var r = new MeshAutoRepair(new DMesh3(m, true)) { PostRepairCleanup = cleanup, CheckSelfIntersections = cleanup };
        r.Apply();
        return (r.Mesh, sw.ElapsedMilliseconds, r.ResultSelfIntersects);
    }

    static JsonElement? Judge(DMesh3 input, DMesh3 off, DMesh3 on)
    {
        string a = Path.Combine(temp, "in.g3ar"), b = Path.Combine(temp, "off.g3ar"), c = Path.Combine(temp, "on.g3ar");
        Write(a, input); Write(b, off); Write(c, on);
        var psi = new ProcessStartInfo(judge) { RedirectStandardOutput = true };
        foreach (string s in new[] { a, b, c }) psi.ArgumentList.Add(s);
        using var p = Process.Start(psi);
        var text = p.StandardOutput.ReadToEndAsync();
        if (!p.WaitForExit(300_000)) { p.Kill(); return null; }
        return p.ExitCode == 0 ? JsonDocument.Parse(text.Result.Trim()).RootElement.Clone() : null;
    }

    static double N(JsonElement j, string mesh, string k) => j.GetProperty(mesh).GetProperty(k).GetDouble();

    static readonly string[] Defects = { "boundary", "nonmanifold", "inconsistent", "bowtie", "inverted", "si" };

    static bool Intact(JsonElement j) => Defects.All(k => N(j, "in", k) == 0) && j.GetProperty("in").GetProperty("finite").GetBoolean();

    // what the registration on #3423 calls worse
    static List<string> Worse(JsonElement j, bool? flag)
    {
        var w = new List<string>();
        foreach (string k in Defects)
            if (N(j, "on", k) > N(j, "off", k)) w.Add("more " + k);
        if (!j.GetProperty("on").GetProperty("finite").GetBoolean()) w.Add("not finite");
        if (N(j, "on", "parts") != N(j, "off", "parts")) w.Add("parts differ");
        if (j.GetProperty("off_to_on").GetDouble() > 1e-4 || j.GetProperty("on_to_off").GetDouble() > 1e-4) w.Add("surface moved");
        if (Math.Abs(N(j, "on", "volume") - N(j, "off", "volume")) > 1e-4 * Math.Abs(N(j, "off", "volume"))) w.Add("volume");
        if (flag == true && N(j, "on", "si") == 0) w.Add("flag without crossing");
        return w;
    }

    static bool Run(string name, DMesh3 mesh)
    {
        DMesh3 off, on; long msOff, msOn; bool? flag;
        try {
            (off, msOff, _) = Repair(mesh, false);
            (on, msOn, flag) = Repair(mesh, true);
        } catch (Exception e) { Console.WriteLine($"row| {{\"case\":\"{name}\",\"exception\":\"{e.GetType().Name}\"}}"); return true; }
        var j = Judge(mesh, off, on);
        if (j == null) { Console.WriteLine($"row| {{\"case\":\"{name}\",\"judge\":\"failed\"}}"); return false; }
        bool intact = Intact(j.Value);
        bool changed = N(j.Value, "on", "tris") != N(j.Value, "off", "tris") || j.Value.GetProperty("off_to_on").GetDouble() > 0 || j.Value.GetProperty("on_to_off").GetDouble() > 0;
        string worse = string.Join(",", Worse(j.Value, flag).Select(s => "\"" + s + "\""));
        Console.WriteLine($"row| {{\"case\":\"{name}\",\"intact\":{(intact ? "true" : "false")},\"changed\":{(changed ? "true" : "false")},\"worse\":[{worse}],\"ms_off\":{msOff},\"ms_on\":{msOn},\"flag\":\"{flag}\",\"judged\":{j.Value.GetRawText()}}}");
        return true;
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

    // -- canary: the same mesh twice is not worse, planted damage is found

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
        DMesh3 two = Box(1, Vector3d.Zero);
        Append(two, Box(0.01, new Vector3d(2, 0, 0)));
        bool Check(string name, DMesh3 on, string expected)
        {
            var j = Judge(two, two, on);
            if (j == null) return false;
            var w = Worse(j.Value, null);
            bool ok = Intact(j.Value) && (expected == null ? w.Count == 0 : w.Contains(expected));
            Console.WriteLine($"canary {name}: {string.Join(", ", w)} -> {(ok ? "as expected" : "WRONG")}");
            return ok;
        }
        var moved = new DMesh3(two, true);
        moved.SetVertex(0, moved.GetVertex(0) - new Vector3d(0.001, 0, 0));
        var open = new DMesh3(two, true);
        open.RemoveTriangle(0);
        return Check("same", two, null) & Check("small body gone", Box(1, Vector3d.Zero), "parts differ") & Check("corner moved", moved, "surface moved")
            & Check("open", open, "more boundary");
    }

    // -- made parts

    static DMesh3 Slab(Vector3d size, Vector3d at, int n = 1)
    {
        DMesh3 m = new GridBox3Generator { Box = new Box3d(at, 0.5 * size), EdgeVertices = n + 1 }.Generate().MakeDMesh();
        new MergeCoincidentEdges(m).Apply();
        return new DMesh3(m, false, MeshComponents.None);
    }

    static IEnumerable<(string, DMesh3)> Made()
    {
        foreach (double t in new[] { 2e-3, 1e-4, 1e-5 })
            yield return ($"plate {t:G1} thick", Slab(new Vector3d(12, t, 6), Vector3d.Zero, 8));
        foreach (double s in new[] { 1e-3, 1e-5, 2e-7 }) {
            var m = Slab(Vector3d.One, Vector3d.Zero, 4);
            MeshEditor.Append(m, Slab(s * Vector3d.One, new Vector3d(1.5, 0, 0)));
            yield return ($"body of {s:G1} beside a box", m);
        }
        foreach (double s in new[] { 1e-3, 1e-5 })
            yield return ($"pin {s:G1} wide", Slab(new Vector3d(s, 1, s), Vector3d.Zero, 8));
        foreach (double w in new[] { 1e-4, 1e-5, 2e-6 })
            yield return ($"box with faces {w:G1} narrow", Slab(new Vector3d(1, 1, w), Vector3d.Zero, 1));
        var fine = new Sphere3Generator_NormalizedCube { EdgeVertices = 200, Radius = 1e-3 }.Generate().MakeDMesh();
        new MergeCoincidentEdges(fine).Apply();
        var f = new DMesh3(fine, false, MeshComponents.None);
        MeshEditor.Append(f, Slab(Vector3d.One, new Vector3d(1.5, 0, 0)));
        yield return ("finely meshed ball beside a box", f);
    }
}
