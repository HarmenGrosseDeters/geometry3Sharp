// FastWindingNumber against the exact WindingNumber on real meshes (Thingi10K). One process = one model; it prints exactly one JSON row with counts
// (no coordinate, no mesh). The driver is thingi_winding.py (README.md).
//
//   WindingAgreementThingi <mesh> [points_per_class] [budget_s]
//
// Query points (seeded by the model id, so a run repeats):
//   uniform  points of the bounding box grown by 10 %
//   near     surface points (random triangle, random barycentric) moved along the triangle normal by +-d, d in {1e-5, 1e-4, 1e-3, 1e-2, 5e-2} x diagonal
//   grid     nodes of the lattice that MeshWindingNumberSolidify samples (cell = diagonal / 128, the origin shifted by an odd fraction of a cell),
//            the nodes nearest to such surface points: the points whose sign decides the solidified surface
// Each point gets the exact winding number wE (DMeshAABBTree3.WindingNumber) and the fast one (FastWindingNumber) with the Solidify beta (1.5) and
// with the default beta (2.0). A mismatch is (wF > 0.5) != (wE > 0.5), the decision of Solidify, repair and contouring. A clear mismatch has
// |wE - 0.5| >= 0.25 (an open or self-intersecting mesh can have wE near 0.5, where either answer is defensible). Bins: the distance of the point
// to the surface over the bounding box diagonal, by decade: <1e-5, <1e-4, <1e-3, <1e-2, <1e-1, >=1e-1.
using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Globalization;
using System.IO;
using System.Text.Json;
using g3;

static class Program
{
    static readonly CultureInfo ci = CultureInfo.InvariantCulture;
    static readonly double[] BinEdges = { 1e-5, 1e-4, 1e-3, 1e-2, 1e-1 };
    static readonly double[] NearD = { 1e-5, 1e-4, 1e-3, 1e-2, 5e-2 };
    static readonly double[] Betas = { 1.5, 2.0 };
    static readonly string[] Classes = { "uniform", "near", "grid" };

    class Stat { public long N, Mismatch, Clear; public double MaxErr; }

    static int Main(string[] args)
    {
        CultureInfo.DefaultThreadCurrentCulture = ci;
        CultureInfo.CurrentCulture = ci;
        if (args.Length < 1) { Console.Error.WriteLine("usage: WindingAgreementThingi <mesh> [points_per_class] [budget_s]"); return 1; }
        string id = Path.GetFileNameWithoutExtension(args[0]);
        int per = args.Length > 1 ? int.Parse(args[1], ci) : 600;
        double budget = args.Length > 2 ? double.Parse(args[2], ci) : 240;
        var row = new Dictionary<string, object> { ["id"] = id };
        DMesh3 mesh = Load(args[0]);
        if (mesh == null || mesh.TriangleCount == 0) { Emit(row, "load-failed"); return 0; }
        row["tris"] = mesh.TriangleCount;
        try {
            row["closed"] = mesh.IsClosed();
            AxisAlignedBox3d bb = mesh.CachedBounds;
            double diag = bb.DiagonalLength;
            if (!(diag > 0) || double.IsInfinity(diag)) { Emit(row, "degenerate"); return 0; }
            var tree = new DMeshAABBTree3(mesh, true);
            tree.WindingNumber(Vector3d.Zero);          // the caches are built before the clock
            tree.FastWindingNumber(Vector3d.Zero);
            var st = new Dictionary<(string cls, int beta, int bin), Stat>();
            var worst = new List<(double score, string cls, double dist, double wE, double wF, double beta)>();
            var rng = new Random(int.TryParse(id, NumberStyles.None, ci, out int idNum) ? unchecked(idNum * 31 + 20261211) : 20261211);   // (string.GetHashCode is randomized per process)
            double exactMs = 0, fastMs = 0;
            var sw = Stopwatch.StartNew();
            bool truncated = false;
            double cell = diag / 128;
            Vector3d lattice = bb.Min - cell * new Vector3d(0.1371, 0.2713, 0.3891) - 2 * cell * Vector3d.One;

            Vector3d Surface(out Vector3d normal)
            {
                int tid;
                do { tid = rng.Next(mesh.MaxTriangleID); } while (!mesh.IsTriangle(tid));
                Vector3d a = Vector3d.Zero, b = Vector3d.Zero, c = Vector3d.Zero;
                mesh.GetTriVertices(tid, ref a, ref b, ref c);
                double u = rng.NextDouble(), v = rng.NextDouble();
                if (u + v > 1) { u = 1 - u; v = 1 - v; }
                normal = (b - a).Cross(c - a);
                double len = normal.Length;
                normal = len > 0 ? normal / len : Vector3d.AxisZ;
                return a + u * (b - a) + v * (c - a);
            }

            for (int cls = 0; cls < 3 && !truncated; cls++) {
                for (int i = 0; i < per; i++) {
                    if (sw.Elapsed.TotalSeconds > budget) { truncated = true; break; }
                    Vector3d p;
                    if (cls == 0) {
                        p = new Vector3d(bb.Min.x + (rng.NextDouble() * 1.2 - 0.1) * bb.Width,
                                         bb.Min.y + (rng.NextDouble() * 1.2 - 0.1) * bb.Height,
                                         bb.Min.z + (rng.NextDouble() * 1.2 - 0.1) * bb.Depth);
                    } else if (cls == 1) {
                        Vector3d s = Surface(out Vector3d n);
                        double d = NearD[i % NearD.Length] * diag * (rng.Next(2) == 0 ? 1 : -1);
                        p = s + d * n;
                    } else {
                        Vector3d s = Surface(out Vector3d _) + cell * new Vector3d(rng.NextDouble() - 0.5, rng.NextDouble() - 0.5, rng.NextDouble() - 0.5);
                        p = lattice + cell * new Vector3d(Math.Round((s.x - lattice.x) / cell), Math.Round((s.y - lattice.y) / cell), Math.Round((s.z - lattice.z) / cell));
                    }
                    long t0 = Stopwatch.GetTimestamp();
                    double wE = tree.WindingNumber(p);
                    long t1 = Stopwatch.GetTimestamp();
                    exactMs += (t1 - t0) * 1000.0 / Stopwatch.Frequency;
                    tree.FindNearestTriangle(p, out double d2);
                    double rel = Math.Sqrt(d2) / diag;
                    int bin = 0; while (bin < BinEdges.Length && rel >= BinEdges[bin]) bin++;
                    for (int b = 0; b < Betas.Length; b++) {
                        tree.FWNBeta = Betas[b];
                        long t2 = Stopwatch.GetTimestamp();
                        double wF = tree.FastWindingNumber(p);
                        fastMs += (Stopwatch.GetTimestamp() - t2) * 1000.0 / Stopwatch.Frequency;
                        var key = (Classes[cls], b, bin);
                        if (!st.TryGetValue(key, out Stat s)) st[key] = s = new Stat();
                        s.N++;
                        double err = Math.Abs(wF - wE);
                        if (double.IsNaN(err)) err = double.PositiveInfinity;
                        if (err > s.MaxErr) s.MaxErr = err;
                        bool mis = (wF > 0.5) != (wE > 0.5);
                        if (mis) {
                            s.Mismatch++;
                            double clear = Math.Abs(wE - 0.5);
                            if (clear >= 0.25) {
                                s.Clear++;
                                worst.Add((clear, Classes[cls], rel, wE, wF, Betas[b]));
                            }
                        }
                    }
                }
            }
            tree.FWNBeta = 2.0;
            worst.Sort((x, y) => y.score.CompareTo(x.score));
            var rows = new List<object>();
            foreach (var kv in st)
                rows.Add(new Dictionary<string, object> {
                    ["cls"] = kv.Key.cls, ["beta"] = Betas[kv.Key.beta], ["bin"] = kv.Key.bin, ["n"] = kv.Value.N,
                    ["mis"] = kv.Value.Mismatch, ["clear"] = kv.Value.Clear, ["max_err"] = kv.Value.MaxErr });
            row["bins"] = rows;
            var w = new List<object>();
            for (int i = 0; i < Math.Min(3, worst.Count); i++)
                w.Add(new Dictionary<string, object> { ["cls"] = worst[i].cls, ["dist"] = worst[i].dist, ["exact"] = worst[i].wE, ["fast"] = worst[i].wF, ["beta"] = worst[i].beta });
            row["worst"] = w;
            row["exact_ms"] = Math.Round(exactMs, 1);
            row["fast_ms"] = Math.Round(fastMs, 1);
            row["truncated"] = truncated;
            Emit(row, "ok");
        }
        catch (Exception e) {
            row["error"] = Head(e.GetType().Name + ": " + e.Message);
            Emit(row, "error");
        }
        return 0;
    }

    static string Head(string s)
    {
        if (string.IsNullOrEmpty(s)) return "";
        int nl = s.IndexOfAny(new[] { '\r', '\n' });
        if (nl >= 0) s = s.Substring(0, nl);
        return s.Length > 160 ? s.Substring(0, 160) : s;
    }

    static void Emit(Dictionary<string, object> row, string verdict)
    {
        row["verdict"] = verdict;
        Console.WriteLine(JsonSerializer.Serialize(row));
        Console.Out.Flush();
    }

    static DMesh3 Load(string file)
    {
        var builder = new DMesh3Builder();
        IOReadResult rr = StandardMeshReader.ReadFile(file, ReadOptions.Defaults, builder);
        if (rr.code != IOCode.Ok || builder.Meshes.Count == 0) return null;
        DMesh3 a = builder.Meshes[0];
        for (int i = 1; i < builder.Meshes.Count; ++i) MeshEditor.Append(a, builder.Meshes[i]);
        return a;
    }
}
