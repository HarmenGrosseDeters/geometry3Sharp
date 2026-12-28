// Measurement branch only: MeshOffset with its default settings (here with LargerCells) on models nobody used for it, judged by code that shares nothing with the library's proofs
// (Own.cs: own nearest-triangle search, own winding number, own samples of the offset surface). One process per case, one JSON row, no coordinates.
//   MeshOffsetRobust <mesh> <Outward|Inward> <fraction of the diagonal>
// "false_claim" lists what the library states and the judge contradicts. Two faults are planted in every certified result, to see that the judge would notice.
using System; using System.Collections.Generic; using System.Diagnostics; using System.Globalization; using System.Linq; using System.Text.Json; using System.Threading.Tasks; using g3; using gs;
static class JudgeRun {
    static M Flat(DMesh3 d) {
        var map = new Dictionary<int, int>(); var v = new List<V>(); var t = new List<int>();
        foreach (int i in d.VertexIndices()) { map[i] = v.Count; var p = d.GetVertex(i); v.Add(new V(p.x, p.y, p.z)); }
        foreach (int k in d.TriangleIndices()) { var q = d.GetTriangle(k); t.Add(map[q.a]); t.Add(map[q.b]); t.Add(map[q.c]); }
        return new M { v = v.ToArray(), t = t.ToArray() };
    }
    // points of the result against the input, and points of the true offset surface against the result
    static (int off, double worstOff, int side, int gap, double worstGap, int samples, List<(V p, int kind)> surface) Judge(M inp, Tree it, M res, double d, double tol, int n, bool sides) {
        double ad = Math.Abs(d), fp = 1e-12 * (Math.Abs(inp.v[0].x) + Math.Abs(inp.v[0].y) + Math.Abs(inp.v[0].z) + inp.Diag()), lim = tol * (1 + 1e-9) + 4 * fp;
        var r = new Random(5); var pts = Smp.ByArea(res, n, r); int step = Math.Max(1, res.NT / n);
        for (int k = 0; k < res.NT; k += step) pts.Add((k, (1 / 3.0) * (res.P(k, 0) + res.P(k, 1) + res.P(k, 2))));
        var seen = new bool[res.v.Length]; for (int k = 0; k < res.NT; k++) for (int c = 0; c < 3; c++) { int v = res.t[3 * k + c]; if (!seen[v]) { seen[v] = true; pts.Add((k, res.v[v])); } }   // (every vertex)
        var e = new double[pts.Count]; Parallel.For(0, e.Length, i => e[i] = Math.Abs(it.D(pts[i].p) - ad));
        var worst = Enumerable.Range(0, e.Length).OrderByDescending(i => e[i]).Take(200).Select(i => pts[i].k).Distinct().ToArray(); int n0 = pts.Count;
        foreach (int k in worst) for (int a = 0; a <= 10; a++) for (int b = 0; a + b <= 10; b++) pts.Add((k, Smp.Bary(res, k, a / 10.0, b / 10.0)));
        Array.Resize(ref e, pts.Count); var f = e; Parallel.For(n0, f.Length, i => f[i] = Math.Abs(it.D(pts[i].p) - ad));
        int side = 0; if (sides) { int q = Math.Min(n0, 1500); var s = new int[q]; Parallel.For(0, q, i => { double w = inp.Wind(pts[(int)((long)i * n0 / q)].p); s[i] = (d > 0 ? Math.Abs(w) < 0.5 : w > 0.5) ? 0 : 1; }); side = s.Sum(); }
        var o = Smp.Offset(inp, it, d, n, n / 2, n / 2, new Random(7), false); var rt = new Tree(res); var g = new double[o.Count]; Parallel.For(0, g.Length, i => g[i] = rt.D(o[i].p));
        return (f.Count(x => x > lim), f.Max() / tol, side, g.Count(x => x > lim), g.Length > 0 ? g.Max() / tol : 0, pts.Count + o.Count, o);
    }
    public static void Go(string[] a) {
        var row = new Dictionary<string, object>();
        DMesh3 m = StandardMeshReader.ReadMesh(a[0]);
        if (!m.IsClosed()) new MergeCoincidentEdges(m).Apply();
        double d = double.Parse(a[2], CultureInfo.InvariantCulture) * m.CachedBounds.DiagonalLength * (a[1] == "Outward" ? 1 : -1);
        var op = Program.Make(new DMesh3(m), d, a); var w = Stopwatch.StartNew(); op.Compute(); long ms = w.ElapsedMilliseconds;
        row["arm"] = "judge"; row["hash"] = Program.Hash(op.Result, 1);
        { var big = new DMesh3(m); MeshTransforms.Scale(big, 1024); var o2 = Program.Make(big, 1024 * d, a); o2.Compute(); row["scaled_same"] = Program.Hash(o2.Result, 1.0 / 1024) == Program.Hash(op.Result, 1) && o2.BandCertified == op.BandCertified; }
        row["status"] = op.ResultStatus.ToString(); row["ms"] = ms; row["tris"] = m.TriangleCount; row["cell"] = op.UsedCellSize / Math.Abs(d); row["steps"] = op.PhaseMilliseconds; row["peak_mb"] = Process.GetCurrentProcess().PeakWorkingSet64 >> 20;
        var inp = Flat(m); var it = new Tree(inp); var no = new List<string>(); w.Restart();
        if (op.Result != null && op.Result.TriangleCount > 0) {
            var res = Flat(op.Result); double tol = op.BandTolerance > 0 ? op.BandTolerance : 0.5 * op.UsedCellSize;
            bool cert = op.BandCertified, comp = op.SurfaceComplete;
            row["result_tris"] = res.NT; row["certified"] = cert; row["complete"] = comp; row["free"] = op.SelfIntersectionFree; row["uncertified"] = op.UncertifiedTriangles;
            row["missing"] = op.MissingPoints; row["thin"] = op.MissingThinPoints; row["reject"] = op.RefineRejectReason ?? "";
            var j = Judge(inp, it, res, d, tol, Math.Max(60000, res.NT / 5), true);   // (about one sample per two cells of surface: a hole of two cells is seen)
            row["off"] = j.off; row["worst_off"] = j.worstOff; row["side"] = j.side; row["gap"] = j.gap; row["worst_gap"] = j.worstGap; row["samples"] = j.samples;
            // topology by own count of directed edges; crossings by the library's separate mesh check
            var ed = new HashSet<(int, int)>(res.t.Length); bool twice = false; for (int k = 0; k < res.NT; k++) for (int i = 0; i < 3; i++) twice |= !ed.Add((res.t[3 * k + i], res.t[3 * k + (i + 1) % 3]));
            bool closed = !twice && ed.All(x => ed.Contains((x.Item2, x.Item1))); bool finite = res.v.All(p => double.IsFinite(p.x) && double.IsFinite(p.y) && double.IsFinite(p.z));
            bool bow = op.Result.VertexIndices().Any(v => op.Result.IsBowtieVertex(v)); row["closed"] = closed; row["bowtie"] = bow;
            bool cross = res.NT <= 3000000 && MeshRepairMetrics.HasSelfIntersections(op.Result); row["cross"] = res.NT <= 3000000 ? cross : null;
            if (!closed || bow || !finite) no.Add("not a closed manifold"); if (op.SelfIntersectionFree && cross) no.Add("crossing"); if (j.side > 0) no.Add("wrong side");
            if (cert && j.off > 0) no.Add("certified, but outside the band"); if ((cert || comp) && j.gap > 0) no.Add(op.MissingThinPoints > 0 ? "complete, thin part named" : "complete, but surface missing");
            if (cert && res.NT > 300) { // planted faults: a hole of two cells, a vertex moved by 2.5 tolerances
                var rn = new Random(11); V ce = res.P(rn.Next(res.NT), 0); double rad = tol + 2 * op.UsedCellSize; var t = new List<int>(); for (int k = 0; k < res.NT; k++) if ((res.P(k, 0) - ce).L > rad) for (int q = 0; q < 3; q++) t.Add(res.t[3 * k + q]);
                var cut = new Tree(new M { v = res.v, t = t.ToArray() }); var hit = new bool[j.surface.Count]; Parallel.For(0, hit.Length, i => { V p = j.surface[i].p; hit[i] = (p - ce).L <= rad + tol && cut.D(p) > tol; });
                row["hole_seen"] = hit.Any(x => x); int vi = rn.Next(res.v.Length); it.D(res.v[vi], out _, out _, out V at); V mv = res.v[vi] + (2.5 * tol) * (res.v[vi] - at).U; row["move_seen"] = Math.Abs(it.D(mv) - Math.Abs(d)) > tol; row["move_side"] = Math.Abs(it.D(mv) - Math.Abs(d)) / tol;
            }
        } else if (op.ResultStatus == MeshOffset.Status.Empty) { // is an inside point farther than |d| from the surface? pattern search from many starts
            var b = m.CachedBounds; double deep = 0; object lk = new object();
            Parallel.For(0, 3000, i => { var r = new Random(i); V p = default; bool ok = false; for (int k = 0; k < 60 && !ok; k++) { p = new V(b.Min.x + r.NextDouble() * b.Width, b.Min.y + r.NextDouble() * b.Height, b.Min.z + r.NextDouble() * b.Depth); ok = inp.Wind(p) > 0.5; } if (!ok) return;
                double v = it.D(p), s = v; while (s > 1e-9 * Math.Abs(d)) { bool up = false; for (int q = 0; q < 24 && !up; q++) { V x = p + s * Smp.Dir(r); double y = it.D(x); if (y > v && (x - p).L < v) { p = x; v = y; up = true; } } if (!up) s *= 0.5; } lock (lk) deep = Math.Max(deep, v); });
            row["deepest_over_d"] = deep / Math.Abs(d); if (deep > Math.Abs(d) * (1 + 1e-9)) no.Add("empty, but something is left");
        }
        row["false_claim"] = string.Join("; ", no); row["judge_ms"] = w.ElapsedMilliseconds; Console.WriteLine(JsonSerializer.Serialize(row));
    }
}
