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
        "default", "cleanup", "cleanup_liepa", "robust", "two", "two_look", "robust_option"
    };

    static readonly HashSet<string> ValidTransforms = new HashSet<string>
    {
        "none", "utm", "tiny"
    };

    static int Main(string[] args)
    {
        CultureInfo.DefaultThreadCurrentCulture = CultureInfo.InvariantCulture;
        CultureInfo.CurrentCulture = CultureInfo.InvariantCulture;
        CultureInfo.CurrentUICulture = CultureInfo.InvariantCulture;

        if (args.Length < 1) {
            Console.Error.WriteLine("usage: load <meshPath> <transform> <out.g3ar> | repair <in.g3ar> <mode> <out.g3ar>");
            return 2;
        }
        try {
            switch (args[0]) {
                case "load":
                    return RunLoad(args);
                case "repair":
                    return RunRepair(args);
                case "wrapfield":
                    return RunWrapField(args);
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

    // wrapfield <in.g3ar> <out.g3ar> <f>: the wrap of the file as given as the repair makes it (alpha 1/300, offset 1/3000 of the diagonal), with an alpha of 1/f of the diagonal of the connected part beside it (f = 0: without).
    // Only to measure what finer wraps of small parts would cost (#3248); the simplification of the repair is not in it
    static int RunWrapField(string[] args)
    {
        DMesh3 mesh = ReadG3ar(args[1], out int _);
        double f = double.Parse(args[3], CultureInfo.InvariantCulture), diagonal = MeshRepairMetrics.TriangleBounds(mesh).DiagonalLength;
        var wrap = new MeshAlphaWrap(mesh) { Alpha = diagonal / 300, Offset = diagonal / 3000 };
        if (f > 0) {
            var ids = new Dictionary<Vector3d, int>();
            var at = new List<Vector3d>();
            var part = new List<int>();
            Func<int, int> root = null;
            root = i => { while (part[i] != i) { part[i] = part[part[i]]; i = part[i]; } return i; };
            Func<int, int> id = v => {
                Vector3d q = mesh.GetVertex(v);
                if (ids.TryGetValue(q, out int k) == false) { ids[q] = k = at.Count; at.Add(q); part.Add(k); }
                return k;
            };
            foreach (int t in mesh.TriangleIndices()) {
                Index3i v = mesh.GetTriangle(t);
                int a = id(v.a), b = id(v.b), c = id(v.c);
                part[root(b)] = root(a);
                part[root(c)] = root(a);
            }
            var box = new Dictionary<int, AxisAlignedBox3d>();
            for (int i = 0; i < at.Count; ++i) {
                AxisAlignedBox3d b = box.TryGetValue(root(i), out AxisAlignedBox3d known) ? known : AxisAlignedBox3d.Empty;
                b.Contain(at[i]);
                box[root(i)] = b;
            }
            var size = new double[mesh.MaxTriangleID];
            foreach (int t in mesh.TriangleIndices())
                size[t] = box[root(id(mesh.GetTriangle(t).a))].DiagonalLength;
            var tree = new DMeshAABBTree3(mesh, true);
            wrap.AlphaField = p => size[tree.FindNearestTriangle(p)] / f;
        }
        var sw = Stopwatch.StartNew();
        wrap.Compute();
        sw.Stop();
        if (wrap.Result != null)
            WriteG3ar(args[2], wrap.Result);
        Console.WriteLine("status " + wrap.Status + " triangles " + (wrap.Result == null ? 0 : wrap.Result.TriangleCount) + " s " + sw.Elapsed.TotalSeconds.ToString("F1", CultureInfo.InvariantCulture)
            + " MB " + Process.GetCurrentProcess().PeakWorkingSet64 / 1048576);
        return 0;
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
        // (run branch: the size of the largest hole by the diagonal as well. Width: of a round hole with the area of the lid. Rim: the box around the open edges, which shows a long slit too)
        AxisAlignedBox3d whole = AxisAlignedBox3d.Empty;
        foreach (Index3i t in tris)
            for (int j = 0; j < 3; ++j)
                whole.Contain(at[t[j]]);
        var rims = new Dictionary<int, AxisAlignedBox3d>();
        foreach (var kv in edges)
            if (kv.Value.n == 1) {
                int r = root(rim, kv.Key.Item1);
                if (!rims.TryGetValue(r, out AxisAlignedBox3d b))
                    b = AxisAlignedBox3d.Empty;
                b.Contain(at[kv.Key.Item1]);
                b.Contain(at[kv.Key.Item2]);
                rims[r] = b;
            }
        double longestRim = rims.Count == 0 ? 0 : rims.Values.Max(b => b.DiagonalLength);
        double lid = lids.Values.Sum(v => v.Length), largest = lids.Count == 0 ? 0 : lids.Values.Max(v => v.Length);
        int parts = tris.Select(t => root(part, t.a)).Distinct().Count();
        // (run branch: parts that enclose a negative volume, and parts thinner than 1 % of the diagonal: twice the volume by the area. Closed parts only)
        var solid = new Dictionary<int, (double volume, double area, bool open)>();
        foreach (Index3i t in tris) {
            int r = root(part, t.a);
            solid.TryGetValue(r, out var sum);
            Vector3d a = at[t.a] - at[r], b = at[t.b] - at[r], c = at[t.c] - at[r];
            bool rimHere = false;
            for (int j = 0; j < 3; ++j)
                rimHere |= edges[t[j] < t[(j + 1) % 3] ? (t[j], t[(j + 1) % 3]) : (t[(j + 1) % 3], t[j])].n == 1;
            solid[r] = (sum.volume + a.Dot(b.Cross(c)) / 6, sum.area + 0.5 * (b - a).Cross(c - a).Length, sum.open || rimHere);
        }
        int inward = solid.Values.Count(v => !v.open && v.volume < -1e-6 * v.area * whole.DiagonalLength);
        int thin = solid.Values.Count(v => !v.open && 2 * Math.Abs(v.volume) < 0.01 * v.area * whole.DiagonalLength);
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
            ("dmg_hole_width", share(2 * Math.Sqrt(largest / Math.PI), whole.DiagonalLength)),
            ("dmg_longest_rim", share(longestRim, whole.DiagonalLength)),
            ("dmg_many_edges", share(many, edges.Count)),
            ("dmg_turned_edges", share(turned, edges.Count)),
            ("dmg_copies", share(copies, mesh.TriangleCount)),
            ("dmg_no_area", share(degenerate, mesh.TriangleCount)),
            ("dmg_parts", parts.ToString(CultureInfo.InvariantCulture)),
            ("dmg_inward", inward.ToString(CultureInfo.InvariantCulture)),
            ("dmg_thin", thin.ToString(CultureInfo.InvariantCulture)),
            ("dmg_crossing_pairs", pairs == null ? "null" : Convert.ToString(pairs, CultureInfo.InvariantCulture)),
            ("dmg_crossings", pairs == null ? "null" : share(Convert.ToDouble(pairs), mesh.TriangleCount)) }));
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
        bool twoAnswers = false, keptExact = false;       // (read back from the instance that ran, so that a row shows which version it was)
        double emptied = double.NaN, withLids = double.NaN, hidden = double.NaN;
        int lids = 0;
        string phases = null;
        double effRepairTol = 0.0;
        double effMinEdge = 0.0;
        bool outIsClosed = false;

        var sw = Stopwatch.StartNew();
        try {
            if (modeName.StartsWith("robust") || modeName.StartsWith("two")) {
                var robust = new MeshRobustRepair(mesh) { TwoAnswers = modeName.StartsWith("two"), KeepEmptiedForTests = modeName == "two_look" };
                if (modeName == "robust_option") robust.WrapInput = MeshRobustRepair.InputWraps.SurfaceFilesAndFailures;
                applyOk = robust.Apply();
                mesh = robust.Mesh;
                path = robust.ResultPath.ToString();
                marks = robust.ResultLosses.ToString();
                reason = Sanitize(robust.ResultReason);
                twoAnswers = robust.TwoAnswers;
                keptExact = robust.ExactKeptOnLoss;
                emptied = robust.SecondAnswerEmptied;
                (lids, withLids, hidden) = (robust.SecondAnswerLids, robust.SecondAnswerEmptiedWithLids, robust.SecondAnswerHidden);
                phases = string.Join(" ", robust.PhaseMilliseconds.Select(k => k.Key + "=" + k.Value));
                Console.Error.WriteLine("phases|" + string.Join(" ", robust.PhaseMilliseconds.Select(k => k.Key + "=" + k.Value)) + "|kept=" + robust.ExactKeptOnLoss + "|emptied=" + robust.SecondAnswerEmptied + "|wrapreason=" + robust.InputWrapReason);
                if (mesh != null)
                    outIsClosed = mesh.IsClosed();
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
        double added = double.NaN, thin = double.NaN;
        var addedClock = Stopwatch.StartNew();
        if (applyOk && mesh != null && modeName == "robust" && Environment.GetEnvironmentVariable("G3_ADDED") == "1") {
            (added, thin) = NewSurface(ReadG3ar(inPath, out _), mesh);
        }

        Console.WriteLine(JsonObj(new (string, string)[] {
            ("mode", JsonStr(modeName)),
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
            ("peak_mb", FmtDouble(Math.Round(Process.GetCurrentProcess().PeakWorkingSet64 / 1048576.0))),
            ("added", FmtDouble(added)),
            ("thin", FmtDouble(thin)),
            ("added_ms", FmtDouble(addedClock.Elapsed.TotalMilliseconds)),
            ("two_answers", twoAnswers ? "true" : "false"),
            ("kept_exact", keptExact ? "true" : "false"),
            ("emptied", FmtDouble(emptied)),
            ("lids", lids.ToString(CultureInfo.InvariantCulture)),
            ("emptied_with_lids", FmtDouble(withLids)),
            ("front_hidden", FmtDouble(hidden)),
            ("phases", JsonStr(phases)),
            ("path", JsonStr(path)),
            ("marks", JsonStr(marks)),
            ("reason", JsonStr(reason)),
            ("exception", exceptionStr == null ? "null" : JsonStr(exceptionStr))
        }));
        return exceptionStr == null ? 0 : 1;
    }

    // shares of the result's area, from 40,000 places: farther than 0.5 % of the diagonal from the file; and of these the ones with the other side of the result nearer than that behind them
    static (double Added, double Thin) NewSurface(DMesh3 given, DMesh3 result)
    {
        double diagonal = MeshRepairMetrics.TriangleBounds(given).DiagonalLength, tol = 0.005 * diagonal, sum = 0;
        var givenTree = new DMeshAABBTree3(given, true);
        var tree = new DMeshAABBTree3(result, true);
        var random = new Random(1);
        int[] ids = result.TriangleIndices().ToArray();
        double[] areas = Array.ConvertAll(ids, result.GetTriArea);
        const int Places = 40000;
        double step = areas.Sum() / Places, next = 0.5 * step;
        int all = 0, added = 0, thin = 0;
        var hits = new List<int>();
        for (int i = 0; i < ids.Length && step > 0; ++i) {
            sum += areas[i];
            for (; next < sum; next += step) {
                double u = random.NextDouble(), v = random.NextDouble();
                if (u + v > 1)
                    (u, v) = (1 - u, 1 - v);
                Vector3d a = result.GetTriVertex(ids[i], 0), p = a + u * (result.GetTriVertex(ids[i], 1) - a) + v * (result.GetTriVertex(ids[i], 2) - a);
                ++all;
                if (givenTree.FindNearestTriangle(p, tol) != DMesh3.InvalidID)
                    continue;
                ++added;
                var ray = new Ray3d(p, -result.GetTriNormal(ids[i]));
                hits.Clear();
                tree.FindAllHitTriangles(ray, hits, tol);
                foreach (int t in hits)
                    if (t != ids[i]) {
                        ++thin;
                        break;
                    }
            }
        }
        return all == 0 ? (double.NaN, double.NaN) : (added / (double)all, thin / (double)all);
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
