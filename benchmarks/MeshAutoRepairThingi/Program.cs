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
        "default", "cleanup", "cleanup_liepa", "robust"
    };

    static readonly HashSet<string> ValidTransforms = new HashSet<string>
    {
        "none", "utm", "tiny"
    };

    static readonly string[] Shares = { "LostSurfaceShare", "LostOpenSurfaceShare", "GoneSurfaceShare", "ThickenedSurfaceShare", "LostPieceLength", "FilledPieceLength", "LostSolidLength", "PartsChanged" };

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
                case "damage":
                    return RunDamage(args);
                case "lost":
                    return RunLost(args);
                case "places":
                    return RunPlaces(args);
                case "rays":
                    return RunRays(args);
                case "shells":
                    return RunShells(args);
                case "differ":
                    return RunDiffer(args);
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

    static AxisAlignedBox3d BoundsOf(DMesh3 mesh, int[] tris)
    {
        AxisAlignedBox3d b = AxisAlignedBox3d.Empty;
        foreach (int t in tris)
            b.Contain(mesh.GetTriBounds(t));
        return b;
    }

    /// <summary>(run branch) The parts of the file that run the other way round in the result, or are not in it with as many triangles at their place. For each: triangles, size, signed volume in the file and in
    /// the result, open edges, and the winding number of the other parts around it (least, mean, largest of up to 200 of its triangles) in the file and in the result</summary>
    static int RunShells(string[] args)
    {
        DMesh3 file = ReadG3ar(args[1], out _), result = ReadG3ar(args[2], out _);
        double diagonal = file.GetBounds().DiagonalLength;
        List<(int count, Vector3d center, double size, double volume, int open, string around)> read(DMesh3 mesh)
        {
            var all = new DMeshAABBTree3(mesh, true);
            all.FastWindingNumber(Vector3d.Zero);
            return PartsByPosition(mesh).Select(p => {
                DMesh3 m = new DSubmesh3(mesh, p).SubMesh;
                var own = new DMeshAABBTree3(m, true);
                own.FastWindingNumber(Vector3d.Zero);
                Vector3d c = m.GetBounds().Center;
                double volume = 0;
                var open = new Dictionary<(Vector3d, Vector3d), int>();
                foreach (int i in m.TriangleIndices()) {
                    Vector3d a = m.GetTriVertex(i, 0), b = m.GetTriVertex(i, 1), d = m.GetTriVertex(i, 2);
                    volume += (a - c).Dot((b - c).Cross(d - c)) / 6;
                    foreach ((Vector3d x, Vector3d y) in new[] { (a, b), (b, d), (d, a) }) {
                        open[(x, y)] = open.GetValueOrDefault((x, y)) + 1;
                        open[(y, x)] = open.GetValueOrDefault((y, x)) - 1;
                    }
                }
                List<double> w = Enumerable.Range(0, Math.Min(200, p.Count)).Select(i => mesh.GetTriCentroid(p[(int)((long)i * p.Count / Math.Min(200, p.Count))]))
                    .Select(q => all.FastWindingNumber(q) - own.FastWindingNumber(q)).ToList();
                return (p.Count, c, SizeOf(mesh, p), volume, open.Values.Where(v => v > 0).Sum(), $"[{FmtDouble(Math.Round(w.Min(), 3))}, {FmtDouble(Math.Round(w.Average(), 3))}, {FmtDouble(Math.Round(w.Max(), 3))}]");
            }).ToList();
        }
        var before = read(file);
        var after = read(result);
        var turned = new List<string>();
        int inward = before.Count(p => p.volume < 0), inwardAfter = after.Count(p => p.volume < 0);
        foreach (var p in before) {
            var there = after.Where(q => q.count == p.count && (q.center - p.center).Length < 0.01 * p.size).OrderBy(q => (q.center - p.center).Length).ToList();
            if (there.Count > 0 && (there[0].volume < 0) == (p.volume < 0))
                continue;
            turned.Add($"[{p.count}, {FmtDouble(p.size / diagonal)}, {FmtDouble(p.volume / Math.Pow(diagonal, 3))}, {(there.Count > 0 ? FmtDouble(there[0].volume / Math.Pow(diagonal, 3)) : "null")}, {p.open}, {p.around}, {(there.Count > 0 ? there[0].around : "null")}]");
        }
        Console.WriteLine(JsonObj(new (string, string)[] {
            ("sh_parts", before.Count.ToString(CultureInfo.InvariantCulture)), ("sh_parts_result", after.Count.ToString(CultureInfo.InvariantCulture)),
            ("sh_inward", inward.ToString(CultureInfo.InvariantCulture)), ("sh_inward_result", inwardAfter.ToString(CultureInfo.InvariantCulture)),
            ("sh_changed", "[" + string.Join(", ", turned.Take(20)) + "]") }));
        return 0;
    }

    /// <summary>(run branch) Where the surface lies that the finer measure of the judge calls lost (one side seen from outside, farther than 0.2 % of the diagonal from the result): on its seen side,
    /// inside another part of the file (the winding number of the file without the part itself is above 0.5: it is seen only through an opening of that part), or free. lo_free is the share of the seen
    /// surface that is lost and free</summary>
    static int RunLost(string[] args)
    {
        DMesh3 file = ReadG3ar(args[1], out _), result = ReadG3ar(args[2], out _);
        double diagonal = file.GetBounds().DiagonalLength, far = 0.002 * diagonal, eps = 1e-6 * diagonal;
        var partOf = new Dictionary<int, int>();
        var parts = PartsByPosition(file);
        for (int k = 0; k < parts.Count; ++k)
            foreach (int t in parts[k])
                partOf[t] = k;
        var ofFile = new DMeshAABBTree3(file, true);
        var ofResult = new DMeshAABBTree3(result, true);
        ofFile.FastWindingNumber(Vector3d.Zero);
        var own = new Dictionary<int, DMeshAABBTree3>();
        int[] tris = file.TriangleIndices().ToArray();
        var sums = new double[tris.Length];
        double sum = 0;
        for (int i = 0; i < tris.Length; ++i)
            sums[i] = sum += file.GetTriArea(tris[i]);
        var dirs = Enumerable.Range(0, 64).Select(i => {
            double z = 1 - 2 * (i + 0.5) / 64, r = Math.Sqrt(1 - z * z), f = 2.39996322972865332 * i;
            return new Vector3d(r * Math.Cos(f), r * Math.Sin(f), z);
        }).ToArray();
        bool seen_from(Vector3d p, Vector3d n) => dirs.Any(d => d.Dot(n) > 0 && ofFile.FindNearestHitTriangle(new Ray3d(p + eps * n, d)) == DMesh3.InvalidID);
        const int N = 20000;
        var random = new Random(4098);
        int visible = 0, asked = 0, lost = 0, free = 0;
        double farthest = 0;
        var where = new Dictionary<int, int>();
        for (int i = 0; i < N; ++i) {
            int k = Array.BinarySearch(sums, random.NextDouble() * sum);
            int t = tris[Math.Min(tris.Length - 1, k < 0 ? ~k : k)];
            double u = Math.Sqrt(random.NextDouble()), v = random.NextDouble();
            Vector3d p = (1 - u) * file.GetTriVertex(t, 0) + u * (1 - v) * file.GetTriVertex(t, 1) + u * v * file.GetTriVertex(t, 2), n = file.GetTriNormal(t);
            if (n.LengthSquared < 0.5)
                continue;
            double distance = MeshQueries.TriangleDistance(result, ofResult.FindNearestTriangle(p), p).DistanceSquared;
            bool isFar = distance > far * far;
            if (!isFar && i % 5 != 0)       // (the share of the seen surface from every fifth sample)
                continue;
            bool front = seen_from(p, n), back = seen_from(p, -n);
            if (i % 5 == 0) {
                asked++;
                if (front || back)
                    visible++;
            }
            if (!isFar || front == back)
                continue;
            lost++;
            int part = partOf[t];
            if (!own.TryGetValue(part, out var tree)) {
                own[part] = tree = new DMeshAABBTree3(new DSubmesh3(file, parts[part]).SubMesh, true);
                tree.FastWindingNumber(Vector3d.Zero);
            }
            Vector3d q = p + (front ? eps : -eps) * n;
            if (ofFile.FastWindingNumber(q) - tree.FastWindingNumber(q) > 0.5)
                continue;
            free++;
            where[part] = where.GetValueOrDefault(part) + 1;
            farthest = Math.Max(farthest, Math.Sqrt(distance));
        }
        double share = Math.Max(1, visible) / (double)Math.Max(1, asked) * N;
        Console.WriteLine(JsonObj(new (string, string)[] {
            ("lo_lost", FmtDouble(lost / share)), ("lo_free", FmtDouble(free / share)), ("lo_free_far", FmtDouble(farthest / diagonal)), ("lo_free_parts", where.Count.ToString(CultureInfo.InvariantCulture)) }));
        return 0;
    }

    /// <summary>(run branch) What the file has where the result is solid and the file is not: the largest such place where its winding number is near 0 (added) and where it is not (unclear), each with the
    /// winding number of the file there and that of every part alone. A body stored inside out has -1 of its own in both; a hollow space has -1 inside a body only</summary>
    // where the solids of file and result differ: is the place inside by the number of times a ray crosses the file's surface? That does not depend on the direction of its triangles, so it can say
    // which of the two is right where some of them run the wrong way. (Bodies that overlap count twice: a place in two of them is outside by it)
    static int RunRays(string[] args)
    {
        DMesh3 file = ReadG3ar(args[1], out _), result = ReadG3ar(args[2], out _);
        var ofFile = new DMeshAABBTree3(file, true);
        var ofResult = new DMeshAABBTree3(result, true);
        ofFile.FastWindingNumber(Vector3d.Zero);
        ofResult.FastWindingNumber(Vector3d.Zero);
        AxisAlignedBox3d box = file.GetBounds();
        const int Tries = 60000, Most = 1500, Rays = 15;
        var at = new List<Vector3d>();
        var rnd = new Random(5);
        for (int i = 0; i < Tries && at.Count < Most; ++i) {
            Vector3d p = box.Min + new Vector3d(rnd.NextDouble() * box.Width, rnd.NextDouble() * box.Height, rnd.NextDouble() * box.Depth);
            if ((ofFile.FastWindingNumber(p) > 0.5) != (ofResult.FastWindingNumber(p) > 0.5))
                at.Add(p);
        }
        int result_right = 0, file_right = 0, unsure = 0;
        foreach (Vector3d p in at) {
            int odd = 0;
            for (int i = 0; i < Rays; ++i) {
                Vector3d d;
                do
                    d = new Vector3d(2 * rnd.NextDouble() - 1, 2 * rnd.NextDouble() - 1, 2 * rnd.NextDouble() - 1);
                while (d.LengthSquared > 1 || d.LengthSquared < 0.01);
                odd += ofFile.FindAllHitTriangles(new Ray3d(p, d.Normalized)) & 1;
            }
            if (odd > 3 && odd < 12) ++unsure;
            else if ((odd >= 12) == (ofResult.FastWindingNumber(p) > 0.5)) ++result_right;
            else ++file_right;
        }
        Console.WriteLine(JsonObj(new (string, string)[] { ("ry_points", at.Count.ToString(CultureInfo.InvariantCulture)), ("ry_result", result_right.ToString(CultureInfo.InvariantCulture)),
            ("ry_file", file_right.ToString(CultureInfo.InvariantCulture)), ("ry_unsure", unsure.ToString(CultureInfo.InvariantCulture)) }));
        return 0;
    }

    static int RunPlaces(string[] args)
    {
        DMesh3 file = ReadG3ar(args[1], out _), result = ReadG3ar(args[2], out _);
        var parts = PartsByPosition(file);
        var trees = new List<DMeshAABBTree3>();
        var about = new List<string>();
        double diagonal = file.GetBounds().DiagonalLength;
        foreach (List<int> p in parts) {
            DMesh3 m = new DSubmesh3(file, p).SubMesh;
            var t = new DMeshAABBTree3(m, true);
            t.FastWindingNumber(Vector3d.Zero);
            trees.Add(t);
            Vector3d c = m.GetBounds().Center;
            double volume = 0;
            var open = new Dictionary<(Vector3d, Vector3d), int>();
            foreach (int i in m.TriangleIndices()) {
                Vector3d a = m.GetTriVertex(i, 0), b = m.GetTriVertex(i, 1), d = m.GetTriVertex(i, 2);
                volume += (a - c).Dot((b - c).Cross(d - c)) / 6;
                foreach ((Vector3d x, Vector3d y) in new[] { (a, b), (b, d), (d, a) }) {
                    open[(x, y)] = open.GetValueOrDefault((x, y)) + 1;
                    open[(y, x)] = open.GetValueOrDefault((y, x)) - 1;
                }
            }
            about.Add($"[{m.TriangleCount}, {FmtDouble(SizeOf(file, p) / diagonal)}, {FmtDouble(volume / Math.Pow(diagonal, 3))}, {open.Values.Where(v => v > 0).Sum()}]");
        }
        var ofFile = new DMeshAABBTree3(file, true);
        var ofResult = new DMeshAABBTree3(result, true);
        ofFile.FastWindingNumber(Vector3d.Zero);
        ofResult.FastWindingNumber(Vector3d.Zero);
        AxisAlignedBox3d box = file.GetBounds();
        double h = Math.Max(box.Width, Math.Max(box.Height, box.Depth)) / 90;
        var differ = new Dictionary<Vector3i, int>();
        Vector3d at(Vector3i q) => box.Min + h * new Vector3d(q.x + 0.503, q.y + 0.507, q.z + 0.499);
        for (int x = 0; x * h < box.Width; ++x)
            for (int y = 0; y * h < box.Height; ++y)
                for (int z = 0; z * h < box.Depth; ++z) {
                    var q = new Vector3i(x, y, z);
                    double w = ofFile.FastWindingNumber(at(q));
                    if (w <= 0.5 && ofResult.FastWindingNumber(at(q)) > 0.5)
                        differ[q] = Math.Abs(w) <= 0.25 ? 0 : 1;
                }
        var row = new List<(string, string)> { ("pl_parts", "[" + string.Join(", ", about) + "]") };
        foreach (int kind in new[] { 0, 1 }) {
            var largest = new List<Vector3i>();
            var seen = new HashSet<Vector3i>();
            foreach (Vector3i c in differ.Keys.Where(q => differ[q] == kind)) {
                if (!seen.Add(c))
                    continue;
                var place = new List<Vector3i> { c };
                for (int i = 0; i < place.Count; ++i)
                    for (int k = 0; k < 27; ++k) {
                        var next = new Vector3i(place[i].x + k % 3 - 1, place[i].y + k / 3 % 3 - 1, place[i].z + k / 9 - 1);
                        if (differ.TryGetValue(next, out int other) && other == kind && seen.Add(next))
                            place.Add(next);
                    }
                if (place.Count > largest.Count)
                    largest = place;
            }
            string name = kind == 0 ? "pl_added" : "pl_unclear";
            row.Add((name + "_cells", largest.Count.ToString(CultureInfo.InvariantCulture)));
            if (largest.Count == 0)
                continue;
            var some = Enumerable.Range(0, 200).Select(i => at(largest[(int)((long)i * largest.Count / 200)])).ToList();
            row.Add((name + "_file", FmtDouble(some.Average(p => ofFile.FastWindingNumber(p)))));
            row.Add((name + "_by_part", "[" + string.Join(", ", trees.Select(t => FmtDouble(Math.Round(some.Average(p => t.FastWindingNumber(p)), 3)))) + "]"));
        }
        Console.WriteLine(JsonObj(row.ToArray()));
        return 0;
    }

    /// <summary>Where the solid of the file and the solid of the result differ (run branch): numbers only. Lengths are shares of the file's diagonal, amounts of solid are shares of the common solid.</summary>
    static int RunDiffer(string[] args)
    {
        DMesh3 file = ReadG3ar(args[1], out int rejected), result = ReadG3ar(args[2], out _);
        AxisAlignedBox3d box = file.GetBounds();
        double diagonal = box.DiagonalLength;
        var ofFile = new DMeshAABBTree3(file, true);
        var ofResult = new DMeshAABBTree3(result, true);
        ofFile.FastWindingNumber(Vector3d.Zero);
        ofResult.FastWindingNumber(Vector3d.Zero);
        var lost = new List<string>();
        var added = new List<string>();
        var unclear = new List<string>();
        foreach (Vector3d shift in new[] { new Vector3d(0.503, 0.507, 0.499), new Vector3d(0.253, 0.751, 0.103), new Vector3d(0.903, 0.301, 0.607), new Vector3d(0.701, 0.103, 0.853) }) {
            (double lost, double added, double unclear) d = LargestPlaces(ofFile, ofResult, box, shift);
            lost.Add(FmtDouble(d.lost));
            added.Add(FmtDouble(d.added));
            unclear.Add(FmtDouble(d.unclear));
        }

        // (the file's surface that lies outside the result: of the whole file, and of each part by the part's own size)
        int[] ids = file.TriangleIndices().ToArray();
        var parts = PartsByPosition(file);
        double[] far = Outside(file, ids, 100000, ofResult, 2);
        int gone = 0;
        double goneSize = 0, goneShare = 0;
        foreach ((List<int> part, double size) in parts.Where(p => p.Count < ids.Length).Select(p => (p, size: SizeOf(file, p))).Where(p => p.size >= 0.01 * diagonal).OrderByDescending(p => p.size).Take(5000)) {
            double share = Outside(file, part.ToArray(), 200, ofResult, 3).Count(d => d > 0.02 * size) / 200.0;
            if (share <= 0.1)
                continue;
            gone++;
            if (size / diagonal > goneSize)
                (goneSize, goneShare) = (size / diagonal, share);
        }
        string list(List<string> l) => "[" + string.Join(", ", l) + "]";
        Console.WriteLine(JsonObj(new (string, string)[] {
            ("df_rejected", rejected.ToString(CultureInfo.InvariantCulture)),
            ("df_lost", list(lost)),
            ("df_added", list(added)),
            ("df_unclear", list(unclear)),
            ("df_outside", FmtDouble(far.Count(d => d > 0.01 * diagonal) / (double)far.Length)),
            ("df_outside_near", FmtDouble(far.Count(d => d > 0.0015 * diagonal) / (double)far.Length)),
            ("df_outside_far", FmtDouble(far.Max() / diagonal)),
            ("df_parts", parts.Count.ToString(CultureInfo.InvariantCulture)),
            ("df_parts_gone", gone.ToString(CultureInfo.InvariantCulture)),
            ("df_parts_gone_size", FmtDouble(goneSize)),
            ("df_parts_gone_share", FmtDouble(goneShare)) }));
        return 0;
    }

    /// <summary>The largest connected place where one of the two is solid and the other is not, on cells of 1/90 of the longest side, as a share of the common solid (or of the file's, if they have
    /// none in common). Lost: the file is clearly solid there (winding number 0.75 and more). Added: it is clearly empty there (-0.25 to 0.25). Unclear: between, or turned inside out.</summary>
    static (double lost, double added, double unclear) LargestPlaces(DMeshAABBTree3 ofFile, DMeshAABBTree3 ofResult, AxisAlignedBox3d box, Vector3d shift)
    {
        double h = Math.Max(box.Width, Math.Max(box.Height, box.Depth)) / 90;
        int nx = (int)(box.Width / h) + 1, ny = (int)(box.Height / h) + 1, nz = (int)(box.Depth / h) + 1;
        var differ = new System.Collections.Concurrent.ConcurrentDictionary<Vector3i, int>();
        long solid = 0, common = 0;
        System.Threading.Tasks.Parallel.For(0, nx, x => {
            for (int y = 0; y < ny; ++y)
                for (int z = 0; z < nz; ++z) {
                    Vector3d p = box.Min + h * new Vector3d(x + shift.x, y + shift.y, z + shift.z);
                    double w = ofFile.FastWindingNumber(p);
                    bool a = w > 0.5, b = ofResult.FastWindingNumber(p) > 0.5;
                    if (a)
                        System.Threading.Interlocked.Increment(ref solid);
                    if (a && b)
                        System.Threading.Interlocked.Increment(ref common);
                    if (a != b)
                        differ[new Vector3i(x, y, z)] = a && w >= 0.75 ? 0 : b && Math.Abs(w) <= 0.25 ? 1 : 2;
                }
        });
        var largest = new int[3];
        var seen = new HashSet<Vector3i>();
        foreach (Vector3i c in differ.Keys) {
            if (!seen.Add(c))
                continue;
            int kind = differ[c], n = 0;
            var stack = new Stack<Vector3i>();
            stack.Push(c);
            while (stack.Count > 0) {
                Vector3i q = stack.Pop();
                n++;
                for (int k = 0; k < 27; ++k) {
                    var next = new Vector3i(q.x + k % 3 - 1, q.y + k / 3 % 3 - 1, q.z + k / 9 - 1);
                    if (differ.TryGetValue(next, out int other) && other == kind && seen.Add(next))
                        stack.Push(next);
                }
            }
            largest[kind] = Math.Max(largest[kind], n);
        }
        double all = Math.Max(1, common > 0 ? common : solid);
        return (largest[0] / all, largest[1] / all, largest[2] / all);
    }

    /// <summary>How far N random points of these triangles lie outside the result; 0 for a point on it or in its solid</summary>
    static double[] Outside(DMesh3 mesh, int[] triangles, int n, DMeshAABBTree3 result, int seed)
    {
        var sum = new double[triangles.Length];
        double area = 0;
        for (int i = 0; i < sum.Length; ++i)
            sum[i] = area += mesh.GetTriArea(triangles[i]);
        var r = new Random(seed);
        var points = new Vector3d[n];
        for (int i = 0; i < n; ++i) {
            int j = Array.BinarySearch(sum, r.NextDouble() * area);
            double u = r.NextDouble(), v = r.NextDouble();
            if (u + v > 1) {
                u = 1 - u;
                v = 1 - v;
            }
            points[i] = mesh.GetTriBaryPoint(triangles[Math.Min(j < 0 ? ~j : j, sum.Length - 1)], 1 - u - v, u, v);
        }
        var far = new double[n];
        System.Threading.Tasks.Parallel.For(0, n, i => {
            result.FindNearestTriangle(points[i], out double d);
            far[i] = result.FastWindingNumber(points[i]) < 0.5 ? Math.Sqrt(d) : 0;
        });
        return far;
    }

    static double SizeOf(DMesh3 mesh, List<int> triangles)
    {
        AxisAlignedBox3d box = AxisAlignedBox3d.Empty;
        foreach (int t in triangles)
            for (int j = 0; j < 3; ++j)
                box.Contain(mesh.GetTriVertex(t, j));
        return box.DiagonalLength;
    }

    /// <summary>The connected parts, with corners at the same place taken as one</summary>
    static List<List<int>> PartsByPosition(DMesh3 mesh)
    {
        var first = new Dictionary<Vector3d, int>();
        var up = new int[mesh.MaxVertexID];
        foreach (int v in mesh.VertexIndices()) {
            Vector3d p = mesh.GetVertex(v) + Vector3d.Zero;     // (-0 is 0)
            if (!first.TryGetValue(p, out up[v]))
                first[p] = up[v] = v;
        }
        int root(int v) { while (up[v] != v) v = up[v] = up[up[v]]; return v; }
        foreach (int t in mesh.TriangleIndices()) {
            Index3i c = mesh.GetTriangle(t);
            up[root(c.a)] = root(c.b);
            up[root(c.b)] = root(c.c);
        }
        var parts = new Dictionary<int, List<int>>();
        foreach (int t in mesh.TriangleIndices()) {
            int r = root(mesh.GetTriangle(t).a);
            if (!parts.TryGetValue(r, out var l))
                parts[r] = l = new List<int>();
            l.Add(t);
        }
        return parts.Values.ToList();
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
        bool touching = false;
        string warned = null;                              // (laptop run: what MeshAutoRepair itself reports about its result)
        string phases = "";                                // (run branch: the steps above half a second)
        var shares = new List<(string, string)>();
        double effRepairTol = 0.0;
        double effMinEdge = 0.0;
        bool outIsClosed = false;

        var sw = Stopwatch.StartNew();
        try {
            if (modeName == "robust") {
                var robust = new MeshRobustRepair(mesh);   // (library defaults)
                applyOk = robust.Apply();
                mesh = robust.Mesh;
                // (this driver is also built against older versions of the library, which lack some of these)
                Func<string, object> get = name => typeof(MeshRobustRepair).GetProperty(name)?.GetValue(robust) ?? typeof(MeshRobustRepair).GetField(name)?.GetValue(robust);
                path = get("ResultPath")?.ToString();
                marks = get("ResultLosses")?.ToString();
                touching = typeof(MeshRobustRepair).GetField("givenHollows", System.Reflection.BindingFlags.Instance | System.Reflection.BindingFlags.NonPublic)?.GetValue(robust) != null;      // (run branch)
                foreach (string name in Shares)
                    shares.Add((name, get(name) is double d ? FmtDouble(d) : get(name) is int n ? n.ToString(CultureInfo.InvariantCulture) : "null"));
                reason = Sanitize(robust.ResultReason);
                phases = string.Join(", ", robust.PhaseMilliseconds.Where(p => p.Value >= 500).OrderByDescending(p => p.Value).Select(p => p.Key + " " + (p.Value / 1000.0).ToString("0.0", CultureInfo.InvariantCulture)));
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
                var says = new List<string>();
                if (repair.ResultSelfIntersects == true) says.Add("self_intersects");
                if (repair.ResultSelfIntersects == null) says.Add("not_checked");
                if (repair.DoubtfulHollowSpaces > 0) says.Add("doubtful_hollow");
                if (repair.UnclearHollowSpaces > 0) says.Add("unclear_hollow");
                if (repair.Errors.Count > 0) says.Add("errors");
                warned = says.Count > 0 ? string.Join(", ", says) : "None";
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
            ("touching", touching ? "true" : "false"),
            ("warned", JsonStr(warned)),
            ("reason", JsonStr(reason)),
            ("phases", JsonStr(phases)),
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
