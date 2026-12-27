// C# driver for MeshAutoRepair real-data benchmark (#3423, G2).
// ONLY loads meshes to raw IEEE-754 float64/int32 binary ("G3AR"), optionally applies a
// deterministic coordinate/scale transform (utm or tiny), invokes gs.MeshAutoRepair in the
// requested mode on a fresh DMesh3 copy, and exports the raw output mesh + status/timing.
// Zero judging or oracle logic lives here; all topology, exact self-intersection, and shape
// checks run in the independent C++17/Python judge.
using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Globalization;
using System.IO;
using System.Linq;
using System.Reflection;
using System.Text;
using System.Text.RegularExpressions;
using g3;
using gs;

static class Program
{
    static readonly HashSet<string> ValidModes = new HashSet<string>
    {
        "default", "cleanup", "cleanup_liepa", "robust", "robust_zip", "robust_fills", "robust_full", "robust_all"
    };

    static readonly HashSet<string> ValidTransforms = new HashSet<string>
    {
        "none", "utm", "tiny"
    };

    static readonly string[] Shares = { "LostSurfaceShare", "LostOpenSurfaceShare", "GoneSurfaceShare", "ThickenedSurfaceShare" };

    static int Main(string[] args)
    {
        CultureInfo.DefaultThreadCurrentCulture = CultureInfo.InvariantCulture;
        CultureInfo.CurrentCulture = CultureInfo.InvariantCulture;
        CultureInfo.CurrentUICulture = CultureInfo.InvariantCulture;

        if (args.Length < 1) {
            Console.Error.WriteLine("usage: load <meshPath> <transform> <out.g3ar> | repair <in.g3ar> <mode> <out.g3ar> | damage <in.g3ar>");
            return 2;
        }
        try {
            switch (args[0]) {
                case "load":
                    return RunLoad(args);
                case "repair":
                    return RunRepair(args);
                case "plant":
                    return RunPlant(args);
                case "damage":
                    return RunDamage(args);
                default:
                    Console.Error.WriteLine("unknown command: " + args[0]);
                    return 2;
            }
        } catch (Exception e) {
            Console.WriteLine(JsonObj(new (string, string)[] {
                ("crash", JsonStr(e.GetType().Name + ": " + Sanitize(e.Message)))
            }));
            return 1;
        }
    }

    // the damage of a file before any repair (#4098), on corners taken as one where their positions are equal, so that a file without shared corners does not read as open everywhere
    static int RunDamage(string[] args)
    {
        if (args.Length != 2) {
            Console.Error.WriteLine("usage: damage <in.g3ar>");
            return 2;
        }
        DMesh3 mesh = ReadG3ar(args[1], out int _);
        var ids = new Dictionary<Vector3d, int>();
        var tris = new List<Index3i>();
        var at = new List<Vector3d>();
        double area = 0;
        int degenerate = 0, copies = 0;
        var known = new HashSet<(int, int, int)>();
        foreach (int tid in mesh.TriangleIndices()) {
            Index3i t = mesh.GetTriangle(tid);
            var w = new Index3i();
            for (int j = 0; j < 3; ++j) {
                Vector3d p = mesh.GetVertex(t[j]) + Vector3d.Zero;       // (-0 is 0)
                if (ids.TryGetValue(p, out int id) == false) {
                    ids[p] = id = at.Count;
                    at.Add(p);
                }
                w[j] = id;
            }
            double a = 0.5 * (at[w.b] - at[w.a]).Cross(at[w.c] - at[w.a]).Length;
            if (w.a == w.b || w.b == w.c || w.c == w.a || !(a > 0)) {
                degenerate++;
                if (w.a == w.b || w.b == w.c || w.c == w.a)
                    continue;
            }
            int lo = Math.Min(w.a, Math.Min(w.b, w.c)), hi = Math.Max(w.a, Math.Max(w.b, w.c));
            if (known.Add((lo, w.a + w.b + w.c - lo - hi, hi)) == false) {
                copies++;
                continue;
            }
            area += a;
            tris.Add(w);
        }
        // (count, and count of one direction less the other)
        var edges = new Dictionary<(int, int), (int n, int turn)>();
        int[] part = Enumerable.Range(0, at.Count).ToArray(), rim = Enumerable.Range(0, at.Count).ToArray();
        int root(int[] of, int v) { while (of[v] != v) v = of[v] = of[of[v]]; return v; }
        foreach (Index3i t in tris)
            for (int j = 0; j < 3; ++j) {
                int a = t[j], b = t[(j + 1) % 3];
                var key = a < b ? (a, b) : (b, a);
                edges.TryGetValue(key, out var e);
                edges[key] = (e.n + 1, e.turn + (a < b ? 1 : -1));
                part[root(part, a)] = root(part, b);
            }
        int open = 0, many = 0, turned = 0;
        double openLength = 0;
        foreach (var kv in edges) {
            if (kv.Value.n == 1) {
                open++;
                openLength += at[kv.Key.Item1].Distance(at[kv.Key.Item2]);
                rim[root(rim, kv.Key.Item1)] = root(rim, kv.Key.Item2);
            } else if (kv.Value.n > 2)
                many++;
            else if (kv.Value.turn != 0)
                turned++;
        }
        // (the flat lid over each connected set of open edges: half the sum of the cross products along it. 0 for a slit, and a loose sheet counts with its own size)
        var lids = new Dictionary<int, Vector3d>();
        foreach (var kv in edges)
            if (kv.Value.n == 1) {
                int r = root(rim, kv.Key.Item1);
                Vector3d a = at[kv.Key.Item1] - at[r], b = at[kv.Key.Item2] - at[r];
                lids.TryGetValue(r, out Vector3d sum);
                lids[r] = sum + 0.5 * kv.Value.turn * a.Cross(b);
            }
        double lid = lids.Values.Sum(v => v.Length), largest = lids.Count == 0 ? 0 : lids.Values.Max(v => v.Length);
        int parts = tris.Select(t => root(part, t.a)).Distinct().Count();
        // (crossings: the number of triangle pairs that meet beyond their common corners, up to a limit)
        const int Limit = 200000;
        object pairs = typeof(MeshRepairMetrics).GetMethod("SelfIntersectionsByPosition", BindingFlags.Static | BindingFlags.NonPublic)?.Invoke(null, new object[] { mesh, Limit, System.Threading.CancellationToken.None });
        string share(double k, double n) => FmtDouble(n > 0 ? k / n : 0);
        Console.WriteLine(JsonObj(new (string, string)[] {
            ("dmg_open_edges", share(open, edges.Count)),
            ("dmg_open_length", share(openLength, Math.Sqrt(area))),
            ("dmg_rims", lids.Count.ToString(CultureInfo.InvariantCulture)),
            ("dmg_lid_area", share(lid, area)),
            ("dmg_largest_lid", share(largest, area)),
            ("dmg_many_edges", share(many, edges.Count)),
            ("dmg_turned_edges", share(turned, edges.Count)),
            ("dmg_copies", share(copies, mesh.TriangleCount)),
            ("dmg_no_area", share(degenerate, mesh.TriangleCount)),
            ("dmg_parts", parts.ToString(CultureInfo.InvariantCulture)),
            ("dmg_crossing_pairs", pairs == null ? "null" : Convert.ToString(pairs, CultureInfo.InvariantCulture)),
            ("dmg_crossings", pairs == null ? "null" : share(Convert.ToDouble(pairs), mesh.TriangleCount)) }));
        return 0;
    }

    // copies that DropMistakes leaves and Drop would take
    static int MixedCopies(DMesh3 mesh)
    {
        Type t = typeof(MeshRobustRepair).Assembly.GetType("gs.MeshRobustRepairRepeats", true);
        int call(string name) => (int)t.GetMethod(name, BindingFlags.Static | BindingFlags.Public | BindingFlags.NonPublic).Invoke(null, new object[] { new DMesh3(mesh) });
        return call("DropMistakes") > 0 ? 0 : call("Drop");
    }

    // for each triangle of the input the size of the part it belongs to (parts joined at corners of equal position)
    static Dictionary<int, double> PartSizes(DMesh3 mesh)
    {
        var ids = new Dictionary<Vector3d, int>();
        var of = new List<int>();
        int root(int v) { while (of[v] != v) v = of[v] = of[of[v]]; return v; }
        int id(int vid) {
            Vector3d p = mesh.GetVertex(vid) + Vector3d.Zero;
            if (ids.TryGetValue(p, out int i) == false) { ids[p] = i = of.Count; of.Add(i); }
            return i;
        }
        var first = new Dictionary<int, int>();
        foreach (int tid in mesh.TriangleIndices()) {
            Index3i t = mesh.GetTriangle(tid);
            int a = id(t.a), b = id(t.b), c = id(t.c);
            of[root(b)] = root(a);
            of[root(c)] = root(a);
            first[tid] = a;
        }
        var boxes = new Dictionary<int, AxisAlignedBox3d>();
        foreach (var kv in first) {
            int r = root(kv.Value);
            if (boxes.TryGetValue(r, out AxisAlignedBox3d box) == false) box = AxisAlignedBox3d.Empty;
            for (int j = 0; j < 3; ++j) box.Contain(mesh.GetVertex(mesh.GetTriangle(kv.Key)[j]));
            boxes[r] = box;
        }
        return first.ToDictionary(kv => kv.Key, kv => boxes[root(kv.Value)].DiagonalLength);
    }

    // the closed parts of a result: outward and inward ones, and specks: parts, outward or inward, that are less than half as large as every part of the input near them (by their boxes), so no body or hollow of the file
    static IEnumerable<(string, string)> Bodies(DMesh3 input, DMesh3 result)
    {
        var parts = new MeshConnectedComponents(result);
        parts.FindConnectedT();
        double diagonal = input.CachedBounds.DiagonalLength, all = 0, islandArea = 0, islandSize = 0, islandVolume = 0, volumes = 0;
        int outward = 0, inward = 0, islands = 0, hollows = 0;
        Dictionary<int, double> sizes = PartSizes(input);
        var tree = new DMeshAABBTree3(input, true);
        foreach (var part in parts) {
            double volume = 0, area = 0;
            AxisAlignedBox3d box = AxisAlignedBox3d.Empty;
            foreach (int tid in part.Indices) {
                Vector3d a = Vector3d.Zero, b = a, c = a;
                result.GetTriVertices(tid, ref a, ref b, ref c);
                Vector3d n = (b - a).Cross(c - a), o = result.GetVertex(result.GetTriangle(part.Indices[0]).a);
                area += 0.5 * n.Length;
                volume += (a - o).Dot(n) / 6;
                box.Contain(a); box.Contain(b); box.Contain(c);
            }
            all += area;
            volumes += Math.Abs(volume);
            if (volume < 0) ++inward; else ++outward;
            if (parts.Count == 1)
                continue;
            double least = double.PositiveInfinity;
            int step = Math.Max(1, part.Indices.Length / 60);
            for (int i = 0; i < part.Indices.Length && least > 2 * box.DiagonalLength; i += step)
                least = Math.Min(least, sizes[tree.FindNearestTriangle(result.GetTriCentroid(part.Indices[i]))]);
            if (least > 2 * box.DiagonalLength) {
                if (volume < 0) ++hollows; else ++islands;
                islandArea += area;
                islandVolume += Math.Abs(volume);
                islandSize = Math.Max(islandSize, box.DiagonalLength);
            }
        }
        yield return ("out_bodies", outward.ToString(CultureInfo.InvariantCulture));
        yield return ("out_inward", inward.ToString(CultureInfo.InvariantCulture));
        yield return ("specks", islands.ToString(CultureInfo.InvariantCulture));
        yield return ("speck_hollows", hollows.ToString(CultureInfo.InvariantCulture));
        yield return ("specks_volume", FmtDouble(volumes > 0 ? islandVolume / volumes : 0));
        yield return ("specks_area", FmtDouble(all > 0 ? islandArea / all : 0));
        yield return ("specks_size", FmtDouble(diagonal > 0 ? islandSize / diagonal : 0));
    }

    // damage put into a clean solid on purpose, to see whether the count finds it: plant <in> <tjunctions|copies|patch> <share of the triangles> <seed> <out>
    static int RunPlant(string[] args)
    {
        DMesh3 m = ReadG3ar(args[1], out int _);
        double share = double.Parse(args[3], CultureInfo.InvariantCulture);
        var random = new Random(int.Parse(args[4], CultureInfo.InvariantCulture));
        var to = new DMesh3();
        foreach (int v in m.VertexIndices()) to.AppendVertex(m.GetVertex(v));
        int[] tris = m.TriangleIndices().ToArray();
        var chosen = new HashSet<int>();
        if (args[2] == "patch") {
            var next = new Queue<int>(); int first = tris[random.Next(tris.Length)]; next.Enqueue(first); chosen.Add(first);
            while (next.Count > 0 && chosen.Count < share * tris.Length) {
                Index3i n = m.GetTriNeighbourTris(next.Dequeue());
                for (int j = 0; j < 3; ++j) if (n[j] >= 0 && chosen.Add(n[j])) next.Enqueue(n[j]);
            }
        } else
            while (chosen.Count < share * tris.Length) chosen.Add(tris[random.Next(tris.Length)]);
        int half(Vector3d a, Vector3d b) { Vector3f p = (Vector3f)((a + b) * 0.5); return to.AppendVertex(new Vector3d(p.x, p.y, p.z)); }
        foreach (int tid in tris) {
            Index3i t = m.GetTriangle(tid);
            if (chosen.Contains(tid) == false) { to.AppendTriangle(t); continue; }
            if (args[2] == "patch") continue;
            if (args[2] == "copies") {
                to.AppendTriangle(t);
                Index3i c = new Index3i(to.AppendVertex(m.GetVertex(t.a)), to.AppendVertex(m.GetVertex(t.b)), to.AppendVertex(m.GetVertex(t.c)));
                to.AppendTriangle(random.Next(2) == 0 ? c : new Index3i(c.a, c.c, c.b));
                continue;
            }
            Vector3d A = m.GetVertex(t.a), B = m.GetVertex(t.b), C = m.GetVertex(t.c);
            int ab = half(A, B), bc = half(B, C), ca = half(C, A);
            to.AppendTriangle(t.a, ab, ca); to.AppendTriangle(ab, t.b, bc); to.AppendTriangle(ca, bc, t.c); to.AppendTriangle(ab, bc, ca);
        }
        WriteG3ar(args[5], to);
        Console.WriteLine("{}");
        return 0;
    }

    static int RunLoad(string[] args)
    {
        if (args.Length != 4) {
            Console.Error.WriteLine("usage: load <meshPath> <transform> <out.g3ar>");
            return 2;
        }
        string inputPath = args[1];
        string transformName = args[2];
        string outPath = args[3];
        if (!ValidTransforms.Contains(transformName)) {
            Console.Error.WriteLine("invalid transform: " + transformName);
            return 2;
        }

        var sw = Stopwatch.StartNew();
        DMesh3 mesh;
        try {
            mesh = StandardMeshReader.ReadMergedMesh(inputPath);
        } catch (Exception e) {
            Console.WriteLine(JsonObj(new (string, string)[] {
                ("load_ok", "false"),
                ("load_error", JsonStr(e.GetType().Name + ": " + Sanitize(e.Message))),
                ("load_ms", FmtDouble(sw.Elapsed.TotalMilliseconds))
            }));
            return 0;
        }
        sw.Stop();
        if (mesh == null) {
            Console.WriteLine(JsonObj(new (string, string)[] {
                ("load_ok", "false"),
                ("load_error", JsonStr("ReadMergedMesh returned null")),
                ("load_ms", FmtDouble(sw.Elapsed.TotalMilliseconds))
            }));
            return 0;
        }

        if (transformName == "utm") {
            Vector3d shift = new Vector3d(500000.0, 5712043.5, 0.0);
            foreach (int vid in mesh.VertexIndices())
                mesh.SetVertex(vid, mesh.GetVertex(vid) + shift);
        } else if (transformName == "tiny") {
            foreach (int vid in mesh.VertexIndices())
                mesh.SetVertex(vid, mesh.GetVertex(vid) * 1e-4);
        }

        WriteG3ar(outPath, mesh);
        Console.WriteLine(JsonObj(new (string, string)[] {
            ("load_ok", "true"),
            ("load_ms", FmtDouble(sw.Elapsed.TotalMilliseconds)),
            ("transform", JsonStr(transformName)),
            ("verts", mesh.VertexCount.ToString(CultureInfo.InvariantCulture)),
            ("tris", mesh.TriangleCount.ToString(CultureInfo.InvariantCulture))
        }));
        return 0;
    }

    static int RunRepair(string[] args)
    {
        if (args.Length != 4) {
            Console.Error.WriteLine("usage: repair <in.g3ar> <mode> <out.g3ar>");
            return 2;
        }
        string inPath = args[1];
        string modeName = args[2];
        string outPath = args[3];
        if (!ValidModes.Contains(modeName)) {
            Console.Error.WriteLine("invalid mode: " + modeName);
            return 2;
        }

        int rejectedTris;
        DMesh3 mesh = ReadG3ar(inPath, out rejectedTris);
        int inVerts = mesh.VertexCount;
        int inTris = mesh.TriangleCount;

        bool applyOk = false;
        string exceptionStr = null;
        string path = null, marks = null, reason = null;   // (robust only)
        var shares = new List<(string, string)>();
        double effRepairTol = 0.0;
        double effMinEdge = 0.0;
        bool outIsClosed = false;

        var sw = Stopwatch.StartNew();
        try {
            if (modeName.StartsWith("robust")) {
                var given = new DMesh3(mesh);
                RepairProbe.On = true;
                RepairProbe.Zip = modeName == "robust_zip" || modeName == "robust_all";
                RepairProbe.Fills = modeName == "robust_fills" || modeName == "robust_all";
                var robust = new MeshRobustRepair(mesh);   // (else library defaults)
                if (modeName == "robust_full" || modeName == "robust_all") {
                    const BindingFlags any = BindingFlags.Instance | BindingFlags.Public | BindingFlags.NonPublic;
                    if (typeof(MeshRobustRepair).GetProperty("FullReading", any) is PropertyInfo full) full.SetValue(robust, true);
                    else typeof(MeshRobustRepair).GetField("FullReading", any).SetValue(robust, true);
                }
                applyOk = robust.Apply();
                mesh = robust.Mesh;
                // (this driver is also built against older versions of the library, which lack some of these)
                Func<string, object> get = name => typeof(MeshRobustRepair).GetProperty(name)?.GetValue(robust) ?? typeof(MeshRobustRepair).GetField(name)?.GetValue(robust);
                path = get("ResultPath")?.ToString();
                marks = get("ResultLosses")?.ToString();
                foreach (string name in Shares)
                    shares.Add((name, get(name) is double d ? FmtDouble(d) : "null"));
                reason = Sanitize(robust.ResultReason);
                if (mesh != null)
                    outIsClosed = mesh.IsClosed();
                sw.Stop();
                shares.Add(("cause_overlaps", RepairProbe.Overlaps.ToString(CultureInfo.InvariantCulture)));
                shares.Add(("cause_open_edges", RepairProbe.OpenEdges.ToString(CultureInfo.InvariantCulture)));
                shares.Add(("cause_cutting_fills", RepairProbe.CuttingFills.ToString(CultureInfo.InvariantCulture)));
                shares.Add(("cause_mixed_copies", MixedCopies(given).ToString(CultureInfo.InvariantCulture)));
                shares.Add(("copies_dropped", robust.RepeatedTrianglesDropped.ToString(CultureInfo.InvariantCulture)));
                if (mesh != null)
                    shares.AddRange(Bodies(given, mesh));
            } else {
                var repair = new MeshAutoRepair(mesh);
                if (modeName == "default") {
                    // Library defaults: ToleranceMode = Relative, PostRepairCleanup = false,
                    // HoleFillMode = Minimal, CutOrientationSeams = true, ErosionIterations = 5, RemoveMode = None.
                } else if (modeName == "cleanup") {
                    repair.PostRepairCleanup = true;
                    repair.HoleFillMode = MeshAutoRepair.HoleFillModes.Minimal;
                } else if (modeName == "cleanup_liepa") {
                    repair.PostRepairCleanup = true;
                    repair.HoleFillMode = MeshAutoRepair.HoleFillModes.Liepa;
                }
                applyOk = repair.Apply();
                effRepairTol = repair.EffectiveRepairTolerance;
                effMinEdge = repair.EffectiveMinEdgeLength;
                mesh = repair.Mesh;
                if (mesh != null)
                    outIsClosed = mesh.IsClosed();
            }
        } catch (Exception e) {
            exceptionStr = e.GetType().Name + ": " + Sanitize(e.Message);
        }
        sw.Stop();

        if (mesh != null)
            WriteG3ar(outPath, mesh);

        Console.WriteLine(JsonObj(shares.Concat(new (string, string)[] {
            ("mode", JsonStr(modeName)),
            ("library", JsonStr(typeof(DMesh3).Assembly.GetCustomAttribute<AssemblyInformationalVersionAttribute>()?.InformationalVersion)),
            ("apply_ok", applyOk ? "true" : "false"),
            ("elapsed_ms", FmtDouble(sw.Elapsed.TotalMilliseconds)),
            ("in_verts", inVerts.ToString(CultureInfo.InvariantCulture)),
            ("in_tris", inTris.ToString(CultureInfo.InvariantCulture)),
            ("rejected_in_tris", rejectedTris.ToString(CultureInfo.InvariantCulture)),
            ("out_verts", (mesh != null ? mesh.VertexCount : 0).ToString(CultureInfo.InvariantCulture)),
            ("out_tris", (mesh != null ? mesh.TriangleCount : 0).ToString(CultureInfo.InvariantCulture)),
            ("out_is_closed", outIsClosed ? "true" : "false"),
            ("eff_repair_tol", FmtDouble(effRepairTol)),
            ("eff_min_edge", FmtDouble(effMinEdge)),
            ("path", JsonStr(path)),
            ("marks", JsonStr(marks)),
            ("reason", JsonStr(reason)),
            ("exception", exceptionStr == null ? "null" : JsonStr(exceptionStr))
        }).ToArray()));
        return exceptionStr == null ? 0 : 1;
    }

    static void WriteG3ar(string path, DMesh3 mesh)
    {
        var vMap = new Dictionary<int, int>(mesh.VertexCount);
        var verts = new List<Vector3d>(mesh.VertexCount);
        foreach (int vid in mesh.VertexIndices()) {
            vMap[vid] = verts.Count;
            verts.Add(mesh.GetVertex(vid));
        }
        var tris = new List<Index3i>(mesh.TriangleCount);
        foreach (int tid in mesh.TriangleIndices()) {
            Index3i t = mesh.GetTriangle(tid);
            tris.Add(new Index3i(vMap[t.a], vMap[t.b], vMap[t.c]));
        }

        using (var fs = new FileStream(path, FileMode.Create, FileAccess.Write))
        using (var bw = new BinaryWriter(fs)) {
            bw.Write((byte)'G');
            bw.Write((byte)'3');
            bw.Write((byte)'A');
            bw.Write((byte)'R');
            bw.Write(1); // format version
            bw.Write(verts.Count);
            bw.Write(tris.Count);
            foreach (var v in verts) {
                bw.Write(v.x);
                bw.Write(v.y);
                bw.Write(v.z);
            }
            foreach (var t in tris) {
                bw.Write(t.a);
                bw.Write(t.b);
                bw.Write(t.c);
            }
        }
    }

    static DMesh3 ReadG3ar(string path, out int rejectedTris)
    {
        rejectedTris = 0;
        using (var fs = new FileStream(path, FileMode.Open, FileAccess.Read))
        using (var br = new BinaryReader(fs)) {
            byte[] magic = br.ReadBytes(4);
            if (magic.Length != 4 || magic[0] != 'G' || magic[1] != '3' || magic[2] != 'A' || magic[3] != 'R')
                throw new InvalidDataException("Invalid G3AR magic");
            int version = br.ReadInt32();
            if (version != 1)
                throw new InvalidDataException("Unsupported G3AR version: " + version);
            int nv = br.ReadInt32();
            int nt = br.ReadInt32();
            if (nv < 0 || nt < 0)
                throw new InvalidDataException($"Negative G3AR counts: nv={nv}, nt={nt}");
            var mesh = new DMesh3();
            for (int i = 0; i < nv; ++i) {
                double x = br.ReadDouble();
                double y = br.ReadDouble();
                double z = br.ReadDouble();
                mesh.AppendVertex(new Vector3d(x, y, z));
            }
            for (int i = 0; i < nt; ++i) {
                int a = br.ReadInt32();
                int b = br.ReadInt32();
                int c = br.ReadInt32();
                int res = mesh.AppendTriangle(a, b, c);
                if (res < 0)
                    rejectedTris++;
            }
            return mesh;
        }
    }

    static string FmtDouble(double v)
    {
        if (double.IsNaN(v) || double.IsInfinity(v))
            return "null";
        return v.ToString("R", CultureInfo.InvariantCulture);
    }

    static string Sanitize(string s)
    {
        if (string.IsNullOrEmpty(s)) return "";
        s = Regex.Replace(s, @"/home/[^\s""']+", "<path>");
        s = Regex.Replace(s, @"[A-Za-z]:\\[^\s""']+", "<path>");
        return s.Replace("\r", " ").Replace("\n", " ");
    }

    static string JsonStr(string s)
    {
        if (s == null) return "null";
        var sb = new StringBuilder(s.Length + 2);
        sb.Append('"');
        foreach (char c in s) {
            switch (c) {
                case '"': sb.Append("\\\""); break;
                case '\\': sb.Append("\\\\"); break;
                case '\b': sb.Append("\\b"); break;
                case '\f': sb.Append("\\f"); break;
                case '\n': sb.Append("\\n"); break;
                case '\r': sb.Append("\\r"); break;
                case '\t': sb.Append("\\t"); break;
                default:
                    if (c < 0x20) sb.AppendFormat(CultureInfo.InvariantCulture, "\\u{0:x4}", (int)c);
                    else sb.Append(c);
                    break;
            }
        }
        sb.Append('"');
        return sb.ToString();
    }

    static string JsonObj((string k, string v)[] fields)
    {
        var sb = new StringBuilder();
        sb.Append('{');
        for (int i = 0; i < fields.Length; ++i) {
            if (i > 0) sb.Append(',');
            sb.Append(JsonStr(fields[i].k));
            sb.Append(':');
            sb.Append(fields[i].v);
        }
        sb.Append('}');
        return sb.ToString();
    }
}
