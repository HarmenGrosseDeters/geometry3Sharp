// Multi-material partitions of real solids that share space (#3982). README.md. The judge (Judge.cs) does not use the library.
//   PartitionRealData scene <kind> <seed> <budget_s> [plant] <mesh>...     one JSON row; the first meshes that are usable solids make the scene
//   PartitionRealData canary                                                scenes with known answers and planted faults; exit 1 if the judge or a partition is wrong
using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Linq;
using System.Text.Json;
using g3;
using gs;

static class PartitionRealData
{
    static readonly PartitionMaterialRule[] OtherRules = { PartitionMaterialRule.LowestIndexWins, PartitionMaterialRule.HighestIndexWins, PartitionMaterialRule.Custom };
    const double Size = 10;      // of a turned model
    const int MaxParts = 24;

    static int Main(string[] args)
    {
        if (args.Length > 0 && args[0] == "canary") return Canary();
        if (args.Length < 5 || args[0] != "scene") { Console.Error.WriteLine("usage: PartitionRealData scene <kind> <seed> <budget_s> [plant] <mesh>... | canary"); return 1; }
        bool plant = args[4] == "plant";
        stages = true;
        Console.WriteLine(JsonSerializer.Serialize(Scene(args[1], int.Parse(args[2]), double.Parse(args[3]), plant, args.Skip(plant ? 5 : 4).ToArray())));
        return 0;
    }

    // ---- scenes ----

    static Dictionary<string, object> Scene(string kind, int seed, double budget, bool plant, string[] files)
    {
        var row = new Dictionary<string, object> { ["verdict"] = "ok", ["kind"] = kind };
        var random = new Random(seed);
        int need = kind == "overlap" ? 3 : kind == "touch" ? 2 : 1;
        var solids = new List<DMesh3>();
        var used = new List<int>();
        int noSolid = 0, noSolidClosed = 0, noSolidAccepted = 0, noSolidNamed = 0, noSolidFailed = 0, unreadable = 0;
        List<DMesh3> inputs = null;
        for (int i = 0; i < files.Length && inputs == null; ++i) {
            Stage("judge of a file");
            DMesh3 m = Load(files[i]);
            if (m == null) { ++unreadable; continue; }
            var alone = new Judge(new[] { Copy(m) }, 100);
            if (!alone.Usable) {      // the right answer is to refuse it
                ++noSolid;
                if (alone.Closed) ++noSolidClosed;      // (inside out as a whole)
                using var cancel = new System.Threading.CancellationTokenSource(TimeSpan.FromSeconds(30));
                try {
                    var p = new ExactMeshPartition(new[] { m }) { Cancellation = cancel.Token };
                    if (p.Compute()) { ++noSolidAccepted; if (p.InsideOutVolumes.Count > 0) ++noSolidNamed; } else if (p.Status == PartitionStatus.Cancelled) ++noSolidFailed;
                } catch (Exception) { ++noSolidFailed; }
                continue;
            }
            solids.Add(m); used.Add(i);
            if (solids.Count < need) continue;
            Stage("scene");
            inputs = Build(kind, solids, random);
            if (inputs == null) { solids.RemoveAt(solids.Count - 1); used.RemoveAt(used.Count - 1); }
        }
        if (stages) Console.WriteLine("files " + JsonSerializer.Serialize(used));      // (before the partitions: a scene without an answer names them too)
        row["files_used"] = used; row["no_solid"] = noSolid; row["no_solid_closed"] = noSolidClosed; row["no_solid_accepted"] = noSolidAccepted; row["no_solid_named"] = noSolidNamed; row["no_solid_failed"] = noSolidFailed; row["unreadable"] = unreadable;
        if (inputs == null) { row["verdict"] = "no scene"; return row; }
        // (the first partition of a process also compiles the code)
        for (int i = 0; i < 2; ++i) Partition(new List<DMesh3> { Box(Vector3d.Zero, Vector3d.One), Box(0.5 * Vector3d.One, 1.7 * Vector3d.One) }, PartitionMaterialRule.LowestIndexWins).Compute();
        Measure(row, inputs, OtherRules[(seed / 5) % 3], budget, plant);
        return row;
    }

    // the last one says where a scene stopped that gives no answer
    static void Stage(string name) { if (stages) Console.WriteLine("stage " + name); }
    static bool stages;

    static DMesh3 Load(string path)
    {
        DMesh3 m;
        // (a glb holds a mesh for each material and part; ReadMesh gives the first one only)
        try { m = path.EndsWith(".glb") ? StandardMeshReader.ReadMergedMesh(path) : StandardMeshReader.ReadMesh(path); } catch (Exception) { return null; }
        if (m == null || m.TriangleCount == 0) return null;
        if (!m.IsClosed()) new MergeCoincidentEdges(m).Apply();      // (STL: a triangle soup)
        return new DMesh3(m, true);
    }

    static List<DMesh3> Build(string kind, List<DMesh3> solids, Random random)
    {
        double U(double a, double b) => a + (b - a) * random.NextDouble();
        DMesh3 a = solids[0];
        switch (kind) {
            case "overlap": {
                var list = new List<DMesh3>();
                foreach (DMesh3 s in solids) {
                    AxisAlignedBox3d b = s.CachedBounds;
                    double scale = Size / b.MaxDim * U(0.7, 1.3);
                    var axis = new Vector3d(U(-1, 1), U(-1, 1), U(-1, 1));
                    var turn = new Quaterniond(axis.Normalized, U(0, 360));
                    Vector3d c = b.Center, to = list.Count == 0 ? Vector3d.Zero : new Vector3d(U(-1, 1), U(-1, 1), U(-1, 1)) * (0.35 * Size);
                    list.Add(Map(s, v => turn * (scale * (v - c)) + to));
                }
                return list;
            }
            case "touch": {
                AxisAlignedBox3d A = a.CachedBounds, B = solids[1].CachedBounds;
                double scale = Math.Pow(2, Math.Round(Math.Log2(A.MaxDim / B.MaxDim)));      // (a power of 2 keeps the coordinates exact)
                var shift = new Vector3d(A.Center.x - scale * B.Center.x + U(-0.25, 0.25) * A.Width, A.Center.y - scale * B.Center.y + U(-0.25, 0.25) * A.Height, 0);
                double low = scale * B.Min.z;
                DMesh3 b = Map(solids[1], v => new Vector3d(scale * v.x + shift.x, scale * v.y + shift.y, A.Max.z + (scale * v.z - low)));
                double w = 0.1 * A.MaxDim;
                return new List<DMesh3> { a, b, Box(new Vector3d(A.Min.x - w, A.Min.y - w, A.Min.z - 2 * w), new Vector3d(A.Max.x + w, A.Max.y + w, A.Min.z)) };
            }
            case "nested": {
                AxisAlignedBox3d A = a.CachedBounds;
                Vector3d inner = Inner(a, random);
                double w = 0.1 * A.MaxDim, scale = U(0.5, 0.9);
                return new List<DMesh3> { Map(a, v => inner + scale * (v - inner)), a, Box(A.Min - new Vector3d(w, w, w), A.Max + new Vector3d(w, w, w)) };
            }
            case "parts": return Parts(a);
            case "pieces": {
                AxisAlignedBox3d A = a.CachedBounds;
                var list = new List<DMesh3>();
                DMesh3 rest = a;
                for (int i = 0; i < 2; ++i) {
                    var n = new Vector3d(U(-1, 1), U(-1, 1), U(-1, 1)).Normalized;
                    var cut = new SolidPlaneCut(rest, A.Center + 0.5 * new Vector3d(U(-0.5, 0.5) * A.Width, U(-0.5, 0.5) * A.Height, U(-0.5, 0.5) * A.Depth), n);
                    if (!cut.Compute()) return null;
                    if (cut.Kept.TriangleCount > 0) list.Add(new DMesh3(cut.Kept, true));
                    rest = new DMesh3(cut.Removed, true);
                    if (rest.TriangleCount == 0) break;
                }
                if (rest.TriangleCount > 0) list.Add(rest);
                return list.Count < 2 ? null : list;
            }
            default: throw new ArgumentException(kind);
        }
    }

    // the middle of the longest piece inside the solid on some lines through it
    static Vector3d Inner(DMesh3 m, Random random)
    {
        Surface s = Copy(m);
        var tree = new Tree(s);
        var hits = new List<(double t, int tri, int sign)>();
        double best = 0;
        Vector3d at = m.CachedBounds.Center;
        for (int i = 0; i < 40; ++i) {
            int t = random.Next(s.Count);
            P3 o = (1 / 3.0) * (s.At(t, 0) + s.At(t, 1) + s.At(t, 2)), d = new P3(random.NextDouble() - 0.5, random.NextDouble() - 0.5, random.NextDouble() - 0.5);
            d = (1 / d.Length) * d;
            if (!tree.Line(o, d, hits)) continue;
            hits.Sort();
            int w = 0;
            for (int k = 0; k + 1 < hits.Count; ++k) {
                w -= hits[k].sign;
                double l = hits[k + 1].t - hits[k].t;
                if (w > 0 && l > best) { best = l; P3 p = o + (0.5 * (hits[k].t + hits[k + 1].t)) * d; at = new Vector3d(p.X, p.Y, p.Z); }
            }
        }
        return at;
    }

    // the closed parts of a file as separate solids; an inner shell stays with the smallest part around it. null: fewer than two
    static List<DMesh3> Parts(DMesh3 m)
    {
        var components = new MeshConnectedComponents(m);
        components.FindConnectedT();
        if (components.Count < 2) return null;
        var solid = new List<(DMesh3 mesh, double volume)>();
        var hollow = new List<DMesh3>();
        foreach (var c in components.Components) {
            DMesh3 part = new DSubmesh3(m, c.Indices).SubMesh;
            Surface s = Copy(part);
            if (!s.Closed()) return null;
            double v = s.Volume(s.V[0]);
            if (v > 0) solid.Add((part, v)); else if (v < 0) hollow.Add(part);
        }
        solid.Sort((x, y) => x.volume.CompareTo(y.volume));
        foreach (DMesh3 h in hollow) {
            int k = solid.FindIndex(s => Inside(s.mesh, h));
            if (k < 0) return null;
            MeshEditor.Append(solid[k].mesh, h);
        }
        return solid.Count < 2 ? null : solid.Skip(Math.Max(0, solid.Count - MaxParts)).Select(s => s.mesh).ToList();
    }

    // whether the hollow is inside: from its first corner that is on no edge of the solid (every line through a corner on an edge meets the edge)
    static bool Inside(DMesh3 m, DMesh3 hollow)
    {
        var tree = new Tree(Copy(m));
        var hits = new List<(double t, int tri, int sign)>();
        var random = new Random(1);
        foreach (Vector3d p in hollow.Vertices())
            for (int tries = 0; tries < 20; ++tries) {
                var d = new P3(random.NextDouble() - 0.5, random.NextDouble() - 0.5, random.NextDouble() - 0.5);
                if (tree.Line(new P3(p.x, p.y, p.z), (1 / d.Length) * d, hits)) return hits.Where(h => h.t < 0).Sum(h => -h.sign) > 0;
            }
        return false;
    }

    static DMesh3 Map(DMesh3 m, Func<Vector3d, Vector3d> f)
    {
        var r = new DMesh3(m);
        foreach (int v in r.VertexIndices()) r.SetVertex(v, f(r.GetVertex(v)));
        return r;
    }

    static DMesh3 Box(Vector3d lo, Vector3d hi)
    {
        // the corners exactly as given (a generator computes them from center and extent)
        var m = new DMesh3();
        for (int i = 0; i < 8; ++i) m.AppendVertex(new Vector3d((i & 1) != 0 ? hi.x : lo.x, (i & 2) != 0 ? hi.y : lo.y, (i & 4) != 0 ? hi.z : lo.z));
        int[] q = { 0, 2, 3, 1, 4, 5, 7, 6, 0, 1, 5, 4, 2, 6, 7, 3, 0, 4, 6, 2, 1, 3, 7, 5 };
        for (int i = 0; i < 24; i += 4) { m.AppendTriangle(q[i], q[i + 1], q[i + 2]); m.AppendTriangle(q[i], q[i + 2], q[i + 3]); }
        return m;
    }

    // the box turned, with a corner on one edge of every triangle, as near to it as doubles are, and a needle between
    static DMesh3 Needles(DMesh3 box, double degrees = 40)
    {
        if (degrees != 0) MeshTransforms.Rotate(box, Vector3d.Zero, new Quaterniond(Vector3d.One.Normalized, degrees));
        foreach (int t in box.TriangleIndices().ToArray()) {
            Index3i tri = box.GetTriangle(t);
            int a = tri[t % 3], b = tri[(t + 1) % 3], c = tri[(t + 2) % 3], p = box.AppendVertex(Vector3d.Lerp(box.GetVertex(a), box.GetVertex(b), 0.3 + 0.02 * t));
            box.RemoveTriangle(t, false);
            foreach (Index3i part in new[] { new Index3i(a, p, c), new Index3i(p, b, c), new Index3i(a, b, p) })
                if (box.AppendTriangle(part) < 0) throw new InvalidOperationException("no needle");
        }
        return box;
    }

    // ---- the partition and its judge ----

    static int CustomRule(int[] w) => w.Count(x => x > 0);      // how many solids are there

    static Surface Copy(DMesh3 m)
    {
        var map = new Dictionary<int, int>();
        var v = new List<P3>(); var t = new List<int>();
        foreach (int id in m.TriangleIndices()) {
            Index3i tri = m.GetTriangle(id);
            for (int k = 0; k < 3; ++k) {
                if (!map.TryGetValue(tri[k], out int n)) { map[tri[k]] = n = v.Count; Vector3d p = m.GetVertex(tri[k]); v.Add(new P3(p.x, p.y, p.z)); }
                t.Add(n);
            }
        }
        return new Surface { V = v.ToArray(), T = t.ToArray() };
    }

    static ExactMeshPartition Partition(List<DMesh3> inputs, PartitionMaterialRule rule)
    {
        var p = new ExactMeshPartition(inputs) { Rule = rule };
        if (rule == PartitionMaterialRule.Custom) p.MaterialOf = CustomRule;
        return p;
    }

    static Result Copy(ExactMeshPartition p)
    {
        var r = new Result();
        var v = new List<P3>(); var t = new List<int>(); var back = new List<int>(); var front = new List<int>();
        if (p.Complex != null) {
            var map = new Dictionary<int, int>();
            foreach (int id in p.Complex.TriangleIndices()) {
                Index3i tri = p.Complex.GetTriangle(id);
                for (int k = 0; k < 3; ++k) {
                    if (!map.TryGetValue(tri[k], out int n)) { map[tri[k]] = n = v.Count; Vector3d x = p.Complex.GetVertex(tri[k]); v.Add(new P3(x.x, x.y, x.z)); }
                    t.Add(n);
                }
                back.Add(p.InterfaceMaterials[id].a); front.Add(p.InterfaceMaterials[id].b);
            }
        }
        r.Walls = new Surface { V = v.ToArray(), T = t.ToArray() };
        r.Back = back.ToArray(); r.Front = front.ToArray();
        foreach (int m in p.MaterialIds) r.Materials[m] = Copy(p.ExtractMaterial(m));
        foreach (var x in p.ExactMaterialVolumes) r.Volumes[x.Key] = (x.Value.Lo, x.Value.Hi);
        switch (p.Rule) {
            case PartitionMaterialRule.LowestIndexWins: r.Rule = w => Array.FindIndex(w, x => x > 0) + 1; break;
            case PartitionMaterialRule.HighestIndexWins: r.Rule = w => Array.FindLastIndex(w, x => x > 0) + 1; break;
            case PartitionMaterialRule.Custom: r.Rule = CustomRule; break;
            default:
                var name = p.OccupancyMaskOfMaterial.ToDictionary(m => string.Concat(m.Value.Select(x => x ? '1' : '0')), m => m.Key);
                r.Rule = w => w.All(x => x <= 0) ? 0 : name.TryGetValue(string.Concat(w.Select(x => x > 0 ? '1' : '0')), out int id) ? id : -1;
                break;
        }
        return r;
    }

    static void Measure(Dictionary<string, object> row, List<DMesh3> inputs, PartitionMaterialRule other, double budget, bool plant)
    {
        Stage("judge of the inputs");
        var judge = new Judge(inputs.Select(Copy));
        int tris = inputs.Sum(m => m.TriangleCount);
        row["inputs"] = inputs.Count; row["tris"] = tris; row["usable"] = judge.Usable; row["crossings"] = judge.InputCrossings; row["winding"] = new[] { judge.MinWinding, judge.MaxWinding };
        row["pairs_between"] = judge.PairsBetween; row["pairs_first_two"] = judge.PairsFirstTwo; row["lines"] = judge.Lines; row["lines_lost"] = judge.LinesLost;
        // a region that an input goes round the wrong way is not in the result: a part that is inside out, or a hollow that sticks out. (Shorter pieces: rounding)
        int[] insideOut = Enumerable.Range(0, inputs.Count).Where(i => judge.InsideOut[i] > 1e-6).ToArray();
        row["inside_out"] = insideOut; row["inside_out_length"] = judge.InsideOut.Max();
        if (stages) Console.WriteLine("facts " + JsonSerializer.Serialize(new Dictionary<string, object> { ["tris"] = tris, ["usable"] = judge.Usable, ["crossings"] = judge.InputCrossings }));      // (for a scene without an answer)
        var runs = new List<Dictionary<string, object>>();
        row["runs"] = runs;
        Result regions = null; Dictionary<int, bool[]> masks = null;
        foreach (var (rule, old) in new[] { (PartitionMaterialRule.ExactOccupancyMask, true), (PartitionMaterialRule.ExactOccupancyMask, false), (other, true), (other, false) }) {
            ExactMeshPartition.OldSpotLimit = old;
            var run = new Dictionary<string, object> { ["rule"] = rule.ToString(), ["limit"] = old ? "old" : "new" };
            runs.Add(run);
            Stage("partition " + rule);
            var clock = Stopwatch.StartNew();
            ExactMeshPartition p = Partition(inputs, rule);
            bool ok;
            using (var cancel = new System.Threading.CancellationTokenSource(TimeSpan.FromSeconds(budget / 2))) {
                p.Cancellation = cancel.Token;
                try { ok = p.Compute(); } catch (Exception e) { run["verdict"] = "exception"; run["why"] = e.GetType().Name; continue; }
            }
            run["s"] = Math.Round(clock.Elapsed.TotalSeconds, 3);
            foreach (string k in new[] { "spot_pairs_1", "spot_pairs_2", "spot_limit" }) if (p.Counts.TryGetValue(k, out long pairs)) run[k] = pairs;
            run["phases"] = p.PhaseMilliseconds.Where(x => x.Value >= 200 && !x.Key.EndsWith("_us")).ToDictionary(x => x.Key, x => x.Value);
            if (!ok) { run["verdict"] = p.Status == PartitionStatus.Cancelled ? "timeout" : "refused"; run["why"] = p.Status.ToString(); continue; }
            Stage("judge of " + rule);
            Result r;
            try { r = Copy(p); } catch (Exception e) { run["verdict"] = "exception"; run["why"] = "reading the result: " + e.GetType().Name; continue; }
            run["materials"] = r.Materials.Count; run["walls"] = r.Walls.Count; run["absorbed"] = p.AbsorbedCells.Count;
            run["sides_of_4"] = SidesOfFour(r);
            string bad = Join(judge.Check(r), insideOut.All(p.InsideOutVolumes.ContainsKey) ? "" : "an input that is partly inside out is not named");
            if (p.InsideOutVolumes.Count > 0) run["inside_out"] = p.InsideOutVolumes.OrderBy(x => x.Key).Select(x => new[] { x.Key, x.Value.Hi / Math.Pow(judge.Diagonal, 3) }).ToArray();
            if (rule == PartitionMaterialRule.ExactOccupancyMask) {
                regions = r; masks = p.OccupancyMaskOfMaterial;
                bad = Join(bad, judge.CheckSums(r.Volumes, (m, i) => masks[m][i], judge.Tolerance(p.AbsorbedCells.Count > 0)));
            } else if (regions != null) bad = Join(bad, judge.CheckRules(regions, m => masks[m], r, judge.Tolerance(p.AbsorbedCells.Count + (int)runs[0]["absorbed"] > 0)));
            run["drift"] = judge.WorstDrift; run["place"] = judge.WorstPlace; run["volume_off"] = judge.WorstVolume; run["sum_off"] = judge.WorstSum;
            run["verdict"] = !judge.Usable ? "accepted" : !p.RoundingClean ? "marked" : bad == "" ? "right" : "wrong";
            if (!p.RoundingClean) { run["why"] = p.Error ?? ""; run["counts"] = p.Counts.Where(x => x.Key.StartsWith("partition_") && x.Value != 0).ToDictionary(x => x.Key, x => x.Value); }
            if (bad != "") run["bad"] = bad;
            if (plant && bad == "" && p.RoundingClean) run["planted_missed"] = Planted(judge, r, rule == PartitionMaterialRule.ExactOccupancyMask ? x => judge.CheckSums(x.Volumes, (m, i) => masks[m][i]) : null).Where(f => f.verdict == "").Select(f => f.name).ToArray();
        }
        // the same materials one by one, by the exact boolean: a yardstick for the time
        {
            Stage("booleans");
            var clock = Stopwatch.StartNew();
            using var cancel = new System.Threading.CancellationTokenSource(TimeSpan.FromSeconds(budget / 2));
            int refused = 0;
            int i = 0;
            for (; i < inputs.Count && clock.Elapsed.TotalSeconds < budget / 2; ++i) {
                var list = new List<DMesh3> { inputs[i] };
                list.AddRange(inputs.Take(i));
                var b = new ExactMeshBoolean(list, i == 0 ? ExactMeshBoolean.Operations.Union : ExactMeshBoolean.Operations.Difference) { Cancellation = cancel.Token };
                try { if (!b.Compute()) { if (cancel.IsCancellationRequested) break; ++refused; } } catch (Exception) { ++refused; }
            }
            if (i == inputs.Count) row["booleans_s"] = Math.Round(clock.Elapsed.TotalSeconds, 3);
            if (refused > 0) row["booleans_refused"] = refused;
        }
        static string Join(string a, string b) => a == "" ? b : b == "" ? a : a + "; " + b;
    }

    // the sides at which one material has more than two walls: there it touches itself. Whether the exact result does so too is not known here
    static int SidesOfFour(Result r)
    {
        var walls = new Dictionary<(int, int, int), int>();
        for (int t = 0; t < r.Back.Length; ++t)
            for (int k = 0; k < 3; ++k) {
                int a = r.Walls.T[3 * t + k], b = r.Walls.T[3 * t + (k + 1) % 3];
                foreach (int m in new[] { r.Back[t], r.Front[t] }) {
                    if (m == 0) continue;
                    var key = (m, Math.Min(a, b), Math.Max(a, b));
                    walls[key] = walls.GetValueOrDefault(key) + 1;
                }
            }
        return walls.Count(x => x.Value > 2);
    }

    // ---- planted faults ----

    static List<(string name, string verdict)> Planted(Judge judge, Result right, Func<Result, string> sums)
    {
        var list = new List<(string, string)>();
        var random = new Random(9);
        // (a sliver between two walls that meet within the rounding is no region that anybody could miss)
        int[] order = right.Materials.Keys.Where(m => right.Volumes[m].lo > 1e-9 * Math.Pow(judge.Diagonal, 3)).OrderBy(m => right.Volumes[m].lo).ToArray();
        if (order.Length == 0) return list;
        void Try(string name, Func<Result, bool> change)
        {
            Result r = right.Copy();
            if (change(r)) list.Add((name, judge.Check(r) + (sums == null ? "" : sums(r))));
        }
        void Rebuild(Result r)      // the extracted meshes from the walls, so that a fault is not found by comparing the two
        {
            r.Materials.Clear();
            foreach (int m in r.Back.Concat(r.Front).Where(x => x > 0).Distinct()) {
                var t = new List<int>();
                for (int i = 0; i < r.Walls.Count; ++i) {
                    int a = r.Walls.T[3 * i], b = r.Walls.T[3 * i + 1], c = r.Walls.T[3 * i + 2];
                    if (r.Back[i] == m) t.AddRange(new[] { a, b, c }); else if (r.Front[i] == m) t.AddRange(new[] { a, c, b });
                }
                r.Materials[m] = new Surface { V = r.Walls.V, T = t.ToArray() };
            }
        }
        void Keep(Result r, Func<int, bool> keep)
        {
            int[] k = Enumerable.Range(0, r.Walls.Count).Where(keep).ToArray();
            r.Walls.T = k.SelectMany(t => new[] { r.Walls.T[3 * t], r.Walls.T[3 * t + 1], r.Walls.T[3 * t + 2] }).ToArray();
            r.Back = k.Select(t => r.Back[t]).ToArray(); r.Front = k.Select(t => r.Front[t]).ToArray();
        }
        void Rename(Result r, int from, int to)      // the region from becomes a part of to (0: it is lost)
        {
            for (int t = 0; t < r.Walls.Count; ++t) {
                if (r.Back[t] == from) r.Back[t] = to;
                if (r.Front[t] == from) r.Front[t] = to;
                if (r.Back[t] < r.Front[t]) { (r.Back[t], r.Front[t]) = (r.Front[t], r.Back[t]); (r.Walls.T[3 * t + 1], r.Walls.T[3 * t + 2]) = (r.Walls.T[3 * t + 2], r.Walls.T[3 * t + 1]); }
            }
            Keep(r, t => r.Back[t] != r.Front[t]);
        }
        if (right.Walls.Count == 0) return list;
        int any = random.Next(right.Walls.Count);
        Try("a wall triangle is missing", r => { Keep(r, t => t != any); Rebuild(r); return true; });
        Try("a wall triangle is turned", r => { (r.Walls.T[3 * any], r.Walls.T[3 * any + 1]) = (r.Walls.T[3 * any + 1], r.Walls.T[3 * any]); Rebuild(r); return true; });
        Try("a wall is stored twice", r => {
            r.Walls.T = r.Walls.T.Concat(r.Walls.T.Skip(3 * any).Take(3)).ToArray(); r.Back = r.Back.Append(r.Back[any]).ToArray(); r.Front = r.Front.Append(r.Front[any]).ToArray();
            return true;
        });
        Try("an extracted mesh misses a triangle", r => { Surface s = r.Materials[order[0]]; s.T = s.T.Skip(3).ToArray(); return true; });
        Try("an extracted mesh lies elsewhere", r => { Surface s = r.Materials[order[0]]; s.V = s.V.Select(p => p + new P3(judge.Diagonal, 0, 0)).ToArray(); return true; });
        Try("an extracted mesh has another diagonal", r => Flip(r.Materials[order[^1]]));
        Try("the smallest material is lost", r => { int m = order[0]; Rename(r, m, 0); Rebuild(r); r.Volumes.Remove(m); return true; });
        if (order.Length > 1) {
            Try("two materials are swapped", r => { Swap(r, order[^1], order[^2]); Rebuild(r); return true; });
            Try("the smallest material goes to a neighbour", r => {
                int m = order[0], to = Enumerable.Range(0, r.Walls.Count).Where(t => r.Back[t] == m || r.Front[t] == m).Select(t => r.Back[t] == m ? r.Front[t] : r.Back[t]).DefaultIfEmpty(0).Max();
                if (to == 0) return false;
                Rename(r, m, to); Rebuild(r);
                var a = r.Volumes[m]; var b = r.Volumes[to]; r.Volumes[to] = (a.lo + b.lo, a.hi + b.hi); r.Volumes.Remove(m);
                return true;
            });
        }
        Try("a corner is moved by 1e-3 diagonals", r => { int v = r.Walls.T[3 * any]; r.Walls.V[v] = r.Walls.V[v] + judge.Diagonal * 1e-3 * new P3(0.6, 0.48, 0.64); Rebuild(r); return true; });
        Try("the largest material is moved by 1e-4 diagonals", r => {
            var mine = new HashSet<int>(Enumerable.Range(0, r.Walls.Count).Where(t => r.Back[t] == order[^1] || r.Front[t] == order[^1]).SelectMany(t => new[] { r.Walls.T[3 * t], r.Walls.T[3 * t + 1], r.Walls.T[3 * t + 2] }));
            foreach (int v in mine) r.Walls.V[v] = r.Walls.V[v] + judge.Diagonal * 1e-4 * new P3(0.6, 0.48, 0.64);
            Rebuild(r);
            return true;
        });
        void Swap(Result r, int a, int b)
        {
            Rename(r, a, 1 << 20); Rename(r, b, a); Rename(r, 1 << 20, b);
            (r.Volumes[a], r.Volumes[b]) = (r.Volumes[b], r.Volumes[a]);
        }
        return list;
    }

    // the other diagonal of two triangles in one plane
    static bool Flip(Surface s)
    {
        var next = new Dictionary<(int, int), int>();
        for (int i = 0; i < s.T.Length; ++i) next[(s.T[i], s.T[i / 3 * 3 + (i + 1) % 3])] = i;
        for (int i = 0; i < s.T.Length; ++i) {
            int a = s.T[i], b = s.T[i / 3 * 3 + (i + 1) % 3], c = s.T[i / 3 * 3 + (i + 2) % 3];
            if (!next.TryGetValue((b, a), out int o)) continue;
            int d = s.T[o / 3 * 3 + (o + 2) % 3];
            P3 n = (s.V[b] - s.V[a]).Cross(s.V[c] - s.V[a]), m = (s.V[a] - s.V[b]).Cross(s.V[d] - s.V[b]);
            P3 x = (s.V[d] - s.V[c]).Cross(s.V[b] - s.V[c]), y = (s.V[a] - s.V[c]).Cross(s.V[d] - s.V[c]);      // (c, d, b) and (c, a, d)
            if (n.Dot(m) < (1 - 1e-12) * n.Length * m.Length || x.Dot(n) <= 0 || y.Dot(n) <= 0) continue;
            (s.T[i / 3 * 3], s.T[i / 3 * 3 + 1], s.T[i / 3 * 3 + 2]) = (c, d, b);
            (s.T[o / 3 * 3], s.T[o / 3 * 3 + 1], s.T[o / 3 * 3 + 2]) = (c, a, d);
            return true;
        }
        return false;
    }

    // the outside of some cells of a grid
    static DMesh3 Cells(Vector3d at, double h, params (int x, int y, int z)[] cells)
    {
        var m = new DMesh3();
        var id = new Dictionary<Vector3i, int>();
        int Corner(int x, int y, int z) { var k = new Vector3i(x, y, z); return id.TryGetValue(k, out int v) ? v : id[k] = m.AppendVertex(at + h * new Vector3d(x, y, z)); }
        foreach (var (x, y, z) in cells)
            for (int axis = 0; axis < 3; ++axis)
                for (int side = 0; side < 2; ++side) {
                    var n = new int[3]; n[axis] = 2 * side - 1;
                    if (cells.Contains((x + n[0], y + n[1], z + n[2]))) continue;
                    int[] V(int u, int v) { var c = new[] { x, y, z }; c[axis] += side; c[(axis + 1) % 3] += u; c[(axis + 2) % 3] += v; return c; }
                    int[] q = new[] { V(0, 0), V(1, 0), V(1, 1), V(0, 1) }.Select(c => Corner(c[0], c[1], c[2])).ToArray();
                    if (side == 0) Array.Reverse(q);
                    m.AppendTriangle(q[0], q[1], q[2]); m.AppendTriangle(q[0], q[2], q[3]);
                }
        return m;
    }

    // ---- canary ----

    static int Canary()
    {
        int failures = 0;
        void Check(string name, bool ok) { Console.WriteLine((ok ? "ok      " : "FAILED  ") + name); if (!ok) ++failures; }
        DMesh3 Cube(double a, double b) => Box(new Vector3d(a, a, a), new Vector3d(b, b, b));
        // two overlapping cubes, a cube touching the first with a whole face, a small one inside the first
        var known = new List<DMesh3> { Cube(0, 2), Cube(1, 3), Box(new Vector3d(-2, 0, 0), new Vector3d(0, 2, 2)), Cube(0.25, 0.75) };
        var first = Partition(known, PartitionMaterialRule.LowestIndexWins);
        Check("volumes 8, 7, 8 and nothing for the cube inside the first", first.Compute() && first.RoundingClean && first.ExactMaterialVolumes.Count == 3
            && Has(first, 1, 8) && Has(first, 2, 7) && Has(first, 3, 8));
        var last = Partition(known, PartitionMaterialRule.HighestIndexWins);
        Check("volumes 6.875, 8, 8 and 0.125", last.Compute() && last.RoundingClean && Has(last, 1, 6.875) && Has(last, 2, 8) && Has(last, 3, 8) && Has(last, 4, 0.125));
        Check("no side with four walls of one material", SidesOfFour(Copy(first)) == 0 && SidesOfFour(Copy(last)) == 0);
        static bool Has(ExactMeshPartition p, int m, double v) => p.ExactMaterialVolumes.TryGetValue(m, out MaterialVolumeInterval i) && i.Lo <= v && v <= i.Hi && i.Hi - i.Lo < 1e-12;

        var ball = new Sphere3Generator_NormalizedCube { Radius = 1, EdgeVertices = 8 }.Generate().MakeDMesh();
        var turn = new Quaterniond(new Vector3d(1, 2, 3).Normalized, 31);
        var scenes = new List<(string name, List<DMesh3> inputs)> {
            ("cubes", known),
            ("turned balls and a cube", new List<DMesh3> { Map(ball, v => turn * v), Map(ball, v => v + new Vector3d(0.7, 0.2, 0.1)), Map(Cube(-0.5, 0.6), v => turn * v) }),
        };
        foreach (string kind in new[] { "overlap", "touch", "nested", "pieces" })
            scenes.Add((kind, Build(kind, new List<DMesh3> { Map(Cube(0, 3), v => turn * v), ball, Cube(1, 2) }, new Random(4))));
        foreach (var (name, inputs) in scenes) {
            var row = new Dictionary<string, object>();
            Measure(row, inputs, PartitionMaterialRule.LowestIndexWins, 60, true);
            foreach (var run in (List<Dictionary<string, object>>)row["runs"]) {
                Check(name + ", " + run["rule"] + ": right " + run.GetValueOrDefault("bad"), (string)run["verdict"] == "right");
                string[] missed = run.TryGetValue("planted_missed", out object m) ? (string[])m : new[] { "nothing planted" };
                Check(name + ", " + run["rule"] + ": every planted fault is found " + string.Join(", ", missed), missed.Length == 0);
            }
        }
        // a material that touches itself along an edge and is split there by the extraction, down to a size where rounding shows
        foreach (double h in new[] { 1, 1e-2, 1e-4 })
            for (int k = 0; k < 4; ++k) {
                var at = new Vector3d(0.1 + 0.0137 * k, 0.2 + 0.0071 * k, 0.3 + 0.0113 * k);
                var solids = new List<DMesh3> { Cells(at, h, (0, 0, 0), (0, 0, -1), (1, 0, -1), (1, 1, -1), (0, 0, 1), (1, 0, 1), (1, 1, 1)), Cells(at, h, (1, 1, 0)), Box(new Vector3d(3, 3, 3), new Vector3d(4.3, 4.7, 5.1)) };
                var p = Partition(solids, PartitionMaterialRule.Custom);
                bool ok = p.Compute() && p.RoundingClean;
                var pinch = new Judge(solids.Select(Copy));
                Result r = Copy(p);
                int more = r.Materials[1].Count - r.Walls.Count;
                Check("a contact along an edge, size " + h + ", " + k + ": right, and split " + pinch.Check(r), ok && more > 0 && pinch.Check(r) == "");
                Check("  the side of the contact is counted", SidesOfFour(r) > 0);
                if (k > 0) continue;
                Result turnedBack = r.Copy();
                Check("another diagonal beside it is found", Flip(turnedBack.Materials[1]) && pinch.Check(turnedBack) != "");
            }
        // one part twice, the other not at all
        var two = new List<DMesh3> { Box(Vector3d.Zero, Vector3d.One), Box(new Vector3d(6, 6, 6), new Vector3d(7, 7, 7)) };
        MeshEditor.Append(two[0], Box(new Vector3d(3, 0, 0), new Vector3d(4, 1, 1)));
        var pair = Partition(two, PartitionMaterialRule.LowestIndexWins);
        pair.Compute();
        Result twice = Copy(pair);
        Surface part = Copy(Box(Vector3d.Zero, Vector3d.One)), same = new Surface { V = part.V, T = (int[])part.T.Clone() };
        Flip(same);
        twice.Materials[1] = Surface.Join(new[] { part, same });
        Check("one part twice for two parts is found", new Judge(two.Select(Copy)).Check(twice) != "");
        // a wrong volume in the inputs' sums, an open input, an inside-out one
        var judge = new Judge(known.Select(Copy));
        var regions = Partition(known, PartitionMaterialRule.ExactOccupancyMask);
        regions.Compute();
        var volumes = Copy(regions).Volumes;
        Check("the regions add up to the inputs", judge.CheckSums(volumes, (m, i) => regions.OccupancyMaskOfMaterial[m][i]) == "");
        volumes[1] = (volumes[1].lo + 1e-6, volumes[1].hi + 1e-6);
        Check("a region 1e-6 too large is found", judge.CheckSums(volumes, (m, i) => regions.OccupancyMaskOfMaterial[m][i]) != "");
        // many triangles without area must not hide a crossing; a triangle in one point must not stop the lines
        DMesh3 crossed = Cube(0, 2);
        MeshEditor.Append(crossed, Cube(1, 3));
        for (int i = 0; i < 20; ++i) { int a = crossed.AppendVertex(new Vector3d(i, 9, 9)), b = crossed.AppendVertex(new Vector3d(i, 9, 10)), c = crossed.AppendVertex(new Vector3d(i, 9, 11)); crossed.AppendTriangle(a, b, c); crossed.AppendTriangle(c, b, crossed.AppendVertex(crossed.GetVertex(a))); }
        for (int k = 0; k < 2; ++k) { Vector3d at = new Vector3d(1.5, 1.5, 1.5); crossed.AppendTriangle(crossed.AppendVertex(at), crossed.AppendVertex(at), crossed.AppendVertex(at)); }
        var many = new Judge(new[] { Copy(crossed) });
        Check("a crossing beside 40 triangles without area is seen", many.Closed && many.InputCrossings > 0 && many.MaxWinding == 2 && many.LinesLost < many.Lines / 100);
        // triangles thinner than the rounding, as real files have them: a line through one still meets the surface there
        var thin = new List<DMesh3> { Needles(Box(new Vector3d(-0.7, -0.5, -0.6), new Vector3d(0.6, 0.8, 0.5))), Needles(Box(new Vector3d(0.1, -0.3, -0.2), new Vector3d(1.3, 1.1, 0.9))) };
        var needles = Partition(thin, PartitionMaterialRule.ExactOccupancyMask);
        string off = needles.Compute() && needles.RoundingClean ? new Judge(thin.Select(Copy)).Check(Copy(needles)) : needles.Status.ToString();
        Check("inputs with needles: right " + off, off == "");
        // the same without the turn: triangles without area on straight edges, and places on them that no line gets through
        var flat = new List<DMesh3> { Needles(Box(new Vector3d(-0.7, -0.5, -0.6), new Vector3d(0.6, 0.8, 0.5)), 0), Needles(Box(new Vector3d(0.1, -0.3, -0.2), new Vector3d(1.3, 1.1, 0.9)), 0) };
        var straight = Partition(flat, PartitionMaterialRule.ExactOccupancyMask);
        var flatJudge = new Judge(flat.Select(Copy));
        off = straight.Compute() && straight.RoundingClean ? flatJudge.Check(Copy(straight)) : straight.Status.ToString();
        Check("inputs with triangles without area on straight edges: right, no line lost " + off, off == "" && flatJudge.LinesLost == 0);
        // a hollow that touches another solid with its first corner still finds the solid that it is in
        DMesh3 touching = Cube(0, 3), hole = Cube(1, 2);
        hole.ReverseOrientation();
        MeshEditor.Append(touching, hole);
        MeshEditor.Append(touching, Box(new Vector3d(0.5, 2, 0.5), new Vector3d(1, 2.5, 1)));      // (Parts takes the corner (1, 2, 1) of the hollow first)
        List<DMesh3> split = Parts(touching);
        Check("a hollow at a corner of another solid", split != null && split.Count == 2 && split[0].TriangleCount == 12 && split[1].TriangleCount == 24);
        var again = new Judge(known.Select(Copy));
        Check("the same lines every time", again.Lines == judge.Lines && again.PairsBetween == judge.PairsBetween && again.PairsBetween > 0);
        DMesh3 open = Cube(0, 1), turned = Cube(0, 1);
        open.RemoveTriangle(0);
        turned.ReverseOrientation();
        Check("an open input is no solid and refused", !new Judge(new[] { Copy(open) }).Usable && !Partition(new List<DMesh3> { open }, PartitionMaterialRule.LowestIndexWins).Compute());
        Check("an inside-out input is no solid", !new Judge(new[] { Copy(turned) }).Usable);
        // a part that is inside out beside others, and a hollow that sticks out: seen by the judge and named by the partition; a hollow inside is no fault
        foreach (var (what, at, share) in new[] { ("a part beside its solid", 5.0, 1.0), ("a hollow that sticks out", 1.5, 0.5), ("a hollow", 0.5, 0.0) }) {
            DMesh3 mixed = Cube(0, 2), extra = Box(new Vector3d(at, 0.5, 0.5), new Vector3d(at + 1, 1.5, 1.5));
            extra.ReverseOrientation();
            MeshEditor.Append(mixed, extra);
            var solids = new List<DMesh3> { Cube(1, 3), mixed };
            var found = new Judge(solids.Select(Copy));
            var p = Partition(solids, PartitionMaterialRule.LowestIndexWins);
            bool named = p.Compute() && (share == 0 ? p.InsideOutVolumes.Count == 0 : p.InsideOutVolumes.Count == 1 && Math.Abs(p.InsideOutVolumes[1].Mid - share) < 1e-9);
            Check(what + ": seen " + (share > 0) + " and named", found.InsideOut[0] == 0 && found.InsideOut[1] > 0.1 == share > 0 && named);
        }
        return failures > 0 ? 1 : 0;
    }
}
