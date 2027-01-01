// throw-away prototype for #4727, never for merging
using System;
using System.Collections.Generic;
using System.IO;
namespace g3 {
public partial class UVAtlasGenerator {
    internal static string CMode = Environment.GetEnvironmentVariable("UVC");      // null: off
    internal static string CArg = Environment.GetEnvironmentVariable("UVC_ARG");
    static bool copt(string s) { return ("," + CMode + ",").Contains("," + s + ","); }
    public static Dictionary<string, double> CT = new Dictionary<string, double>();
    internal static void tick(string k, System.Diagnostics.Stopwatch w) { lock (CT) { double d; CT.TryGetValue(k, out d); CT[k] = d + w.Elapsed.TotalMilliseconds; } }
    static void cnt(string k) { lock (CT) { double d; CT.TryGetValue(k, out d); CT[k] = d + 1; } }

    bool runConcept(List<List<int>> comps, double totalArea) {
        var sw = System.Diagnostics.Stopwatch.StartNew();
        resetCandidateState();
        // the limit counts splits, not loose parts or whole flat faces: 4 * MaxCharts splits, as the existing second try allows
        if (FREE) MaxCharts = 4 * MaxCharts;
        if (copt("join")) joinWork();
        if (copt("labels")) { conceptFromLabels(); if (copt("glue")) { List<FlatRegion> fl; List<InteriorWorkEdge> ie; precomputeWorkGeometry(totalArea, out cArea, out cN, out fl, out ie); markFaces(fl, totalArea); cFlatT = new bool[work.MaxTriangleID]; foreach (var f in fl) foreach (int t in f.Tris) cFlatT[t] = true; charts = glueAll(charts, totalArea); } }
        else if (copt("uv")) conceptFromUV();
        else {
            if (env("UVC_NA", 0) > 0) MaxNormalAngle = env("UVC_NA", 0);
            string st = BEST2 > 0 ? Environment.GetEnvironmentVariable("UVC_STARTS") ?? "20" : null;
            useCone = env("UVC_C1", 0);
            if (st == null) conceptBuild(totalArea);
            else { // smooth parts are started in two ways, on two cores; the shorter seams stay
                var other = (UVAtlasGenerator)MemberwiseClone(); other.charts = new List<Chart>(); other.second = true; other.useCone = 0; if (env("UVC_S2B", 0) > 0) other.MaxCharts = (int)env("UVC_S2B", 0); if (st[0] == 'k') other.useCone = double.Parse(st.Substring(1), System.Globalization.CultureInfo.InvariantCulture); else if (st != "dc") other.MaxNormalAngle = double.Parse(st, System.Globalization.CultureInfo.InvariantCulture); else other.useDC = true;
                var both = new[] { this, other }; System.Threading.Tasks.Parallel.For(0, 2, k => both[k].conceptBuild(totalArea));
                if (hadRest && other.charts.Count > 0) { double s0 = seamScore(charts), s1 = seamScore(other.charts); if (s1 < s0 * (1 - BEST2) && overArea(other.charts) <= overArea(charts)) { charts = other.charts; cnt("second start kept"); } MaxCharts = Math.Max(MaxCharts, other.MaxCharts); }
            }
        }
        if (copt("cut2")) { tick("before cut", sw); sw.Restart(); int n0 = charts.Count; charts = cutLong(charts, totalArea); lock (CT) { CT["cut2"] = charts.Count - n0; } tick("cutlong", sw); }
        tick("charts", sw); sw.Restart();
        bool ovf; string err;
        if (copt("repair")) { assemble(totalArea, false, copt("longsplit")); ovf = false; err = Status == UVAtlasStatus.Failed ? Error : null; if (copt("peel")) for (int pass = 0; pass < 6 && err == null && !ovf && FloatRoundingDefects > 0; ++pass) { cnt("peelpass"); packAndEvaluate(peel(), true, false, out ovf, out err); } }
        else {
            packAndEvaluate(charts, true, copt("longsplit"), out ovf, out err);
            if (copt("peel")) for (int pass = 0; pass < 4 && err == null && !ovf && FloatRoundingDefects > 0; ++pass) { cnt("peelpass"); packAndEvaluate(peel(), true, false, out ovf, out err); }
        }
        tick("pack", sw);
        foreach (var c in charts) if (!c.Info.WithinLimits) lock (CT) { CT["over " + c.Info.Method + " tris " + c.Info.Triangles + " conf " + (c.Info.Distortion == null ? -1 : c.Info.Distortion.MeanConformal).ToString("F3") + " area " + (c.Info.Distortion == null ? -1 : c.Info.Distortion.MeanAreaDistortion).ToString("F3")] = 1; }
        lock (CT) { CT["outline"] = UsedOutlinePacking ? 1 : 0; } lock (CT) { CT["pad"] = AchievedPadding; }
        SelectedCandidate = CMode;
        applyScaleExp();
        return Status == UVAtlasStatus.Success;
    }

    // triangles that turn or overlap once the map is rounded to float leave their piece; the rest keeps its map
    List<Chart> peel() {
        var ov = UVOverlap.Compute(AtlasMesh, storedUV(), 1000000); var bad = new HashSet<int>(ov.InvertedTriangleIds);
        foreach (int t in ov.DegenerateTriangleIds) if (AtlasMesh.GetTriArea(t) > 0) bad.Add(t);
        foreach (var p in ov.Pairs) if (!bad.Contains(p.a) && !bad.Contains(p.b)) bad.Add(uvA(p.a) < uvA(p.b) || (uvA(p.a) == uvA(p.b) && p.a < p.b) ? p.a : p.b);
        lock (CT) { CT["peeled"] = bad.Count + (CT.ContainsKey("peeled") ? CT["peeled"] : 0); }
        var res = new List<Chart>();
        for (int ci = 0; ci < charts.Count; ++ci) {
            Chart c = charts[ci]; int[] d = discToAtlasT[ci]; bool any = false; for (int i = 0; i < d.Length; ++i) any |= bad.Contains(d[i]);
            if (!any || c.Disc.TriangleCount < 2) { res.Add(c); continue; }
            var seen = new bool[c.Disc.MaxTriangleID];
            foreach (int s0 in c.Disc.TriangleIndices()) { if (seen[s0]) continue; var L = new List<int>(); var st = new Stack<int>(); st.Push(s0); seen[s0] = true; bool b0 = bad.Contains(d[s0]);
                while (st.Count > 0) { int t = st.Pop(); L.Add(t); if (b0) break; Index3i nb = c.Disc.GetTriNeighbourTris(t); for (int j = 0; j < 3; ++j) if (nb[j] >= 0 && !seen[nb[j]] && !bad.Contains(d[nb[j]])) { seen[nb[j]] = true; st.Push(nb[j]); } }
                L.Sort(); if (b0) { var w1 = new List<int> { c.ToWorkT[s0] }; Chart q = planar(w1); if (q != null) res.Add(q); else res.AddRange(splitToSingleTriangleCharts(w1)); continue; }
                var m = new DMesh3(); var map = new Dictionary<int, int>(); var uv = new List<Vector2d>(); var wv = new List<int>(); var wt = new List<int>();
                foreach (int t in L) { Index3i q = c.Disc.GetTriangle(t); for (int j = 0; j < 3; ++j) { int id; if (!map.TryGetValue(q[j], out id)) { map[q[j]] = id = m.AppendVertex(c.Disc.GetVertex(q[j])); uv.Add(c.UV[q[j]]); wv.Add(c.ToWorkV[q[j]]); } q[j] = id; } m.AppendTriangle(q); wt.Add(c.ToWorkT[t]); }
                var N = new Chart { Disc = m, ToWorkV = wv.ToArray(), ToWorkT = wt.ToArray() }; N.Info.Triangles = wt.Count; var U = uv.ToArray(); evaluate(N, new ParameterizationResult { UV = U, Distortion = ParameterizationDistortion.Compute(m, U) }, "peeled"); if (!N.Info.WithinLimits && c.Info.WithinLimits) { cnt("peel_single"); res.AddRange(splitToSingleTriangleCharts(wt)); } else res.Add(N); }
        }
        return res;
    }
    Vector2d[] storedUV() { var u = new Vector2d[UV.Length]; for (int i = 0; i < u.Length; ++i) u[i] = new Vector2d((float)UV[i].x, (float)UV[i].y); return u; }
    double uvA(int t) { Index3i q = AtlasMesh.GetTriangle(t); return AtlasMesh.GetTriArea(t); }

    // the mesh that is divided: corners at exactly the same position are one vertex; where more than two triangles meet at an edge,
    // the flattest pair of opposite direction goes together first, what is left over is open. Input ids stay in workToV / workToT.
    void joinWork() {
        var at = new Dictionary<Vector3d, int>(); var P = new List<Vector3d>(); int nT = work.MaxTriangleID; var cor = new int[3 * nT]; var nrm = new Vector3d[nT];
        foreach (int t in work.TriangleIndices()) { nrm[t] = work.GetTriNormal(t); Index3i q = work.GetTriangle(t); for (int j = 0; j < 3; ++j) { Vector3d x = work.GetVertex(q[j]); x = new Vector3d(x.x + 0.0, x.y + 0.0, x.z + 0.0); int id; if (!at.TryGetValue(x, out id)) { at[x] = id = P.Count; P.Add(x); } cor[3 * t + j] = id; } }
        var par = new int[3 * nT]; for (int i = 0; i < par.Length; ++i) par[i] = i; Func<int, int> F = x => { while (par[x] != x) x = par[x] = par[par[x]]; return x; };
        var ed = new Dictionary<(int, int), List<int>>(); var order = new List<(int, int)>();
        foreach (int t in work.TriangleIndices()) { int a = cor[3 * t], b = cor[3 * t + 1], c = cor[3 * t + 2]; if (a == b || b == c || c == a) continue; for (int j = 0; j < 3; ++j) { int u = cor[3 * t + j], v = cor[3 * t + (j + 1) % 3]; var k = (Math.Min(u, v), Math.Max(u, v)); List<int> L; if (!ed.TryGetValue(k, out L)) { ed[k] = L = new List<int>(); order.Add(k); } L.Add(3 * t + j); } }
        foreach (var k in order) { var L = ed[k]; var cand = new List<(double, int, int)>();
            for (int i = 0; i < L.Count; ++i) for (int j = i + 1; j < L.Count; ++j) if (cor[L[i]] != cor[L[j]]) cand.Add((L.Count == 2 ? 0 : -nrm[L[i] / 3].Dot(nrm[L[j] / 3]), L[i], L[j]));
            cand.Sort(); var used = new HashSet<int>();
            foreach (var q in cand) { if (used.Contains(q.Item2) || used.Contains(q.Item3)) continue; used.Add(q.Item2); used.Add(q.Item3); int t = q.Item2 / 3, i = q.Item2 % 3, s = q.Item3 / 3, j = q.Item3 % 3;
                par[F(3 * t + i)] = F(3 * s + (j + 1) % 3); par[F(3 * t + (i + 1) % 3)] = F(3 * s + j); } }
        var m = new DMesh3(); var id2 = new Dictionary<int, int>(); var tv = new List<int>(); var tt = new List<int>(); int extra = 0;
        foreach (int t in work.TriangleIndices()) { Index3i q = work.GetTriangle(t), r = new Index3i(); for (int j = 0; j < 3; ++j) { int f = F(3 * t + j), v; if (!id2.TryGetValue(f, out v)) { id2[f] = v = m.AppendVertex(work.GetVertex(q[j])); tv.Add(workToV[q[j]]); } r[j] = v; }
            if (m.AppendTriangle(r) < 0) { ++extra; for (int j = 0; j < 3; ++j) { r[j] = m.AppendVertex(work.GetVertex(q[j])); tv.Add(workToV[q[j]]); } m.AppendTriangle(r); }
            tt.Add(workToT[t]); }
        lock (CT) { CT["join_extra"] = extra; } work = m; workToV = tv.ToArray(); workToT = tt.ToArray(); ComponentCount = triangleComponents(work).Count;
    }

    // ---- pieces that hold back the scale of the whole map are cut in two along the shortest cut (minimum cut of the triangle graph; holes are no obstacle) ----
    static double CUTN = env("UVC_CUTN", 16), CUTS = env("UVC_CUTS", 1.0), CUTW = env("UVC_CUTW", .05), CUTG = env("UVC_CUTG", .1), CUTB = env("UVC_CUTB", .3), CUTT = env("UVC_CUTT", 1.25);
    List<Chart> cutLong(List<Chart> input, double totalArea) {
        double sq = Math.Sqrt(totalArea); var met = new Dictionary<Chart, (double score, Vector2d ax, double mn, double mx)>();
        Func<Chart, double> score = c => { double ls, mn, mx; Vector2d ax; if (!measureChartLongSide(c, sq, out ls, out ax, out mn, out mx)) return 0; double a = 0; foreach (int t in c.ToWorkT) a += cArea[t]; double w = (boxArea(c) - a) / totalArea;
            double r = Math.Max(ls > CUTS ? ls * ls : 0, w > CUTW && input.Count <= 500 ? w : 0); met[c] = (r, ax, mn, mx); return r; };
        var cur = new List<Chart>(input); double best0 = -1, best = -1; List<Chart> res = input; int since = 0; bool many = input.Count > 500; // many pieces: steps judged by the fast packer, the end result by the real one
        foreach (var c in cur) score(c);
        if (AHEAD > 0) {
            int P = Math.Max(1, Math.Min(AHEAD, many ? 3 : 8)), made = 0; bool more = true, stop = false;
            Func<bool> cutNext = () => { while (true) { int bi = -1; double bs = 0; for (int i = 0; i < cur.Count; ++i) { (double score, Vector2d ax, double mn, double mx) m; if (met.TryGetValue(cur[i], out m) && m.score > bs) { bs = m.score; bi = i; } } if (bi < 0) return false;
                var q = met[cur[bi]]; var sq2 = System.Diagnostics.Stopwatch.StartNew(); var parts = minCut(cur[bi], q.ax, q.mn, q.mx); tick("cut: mincut", sq2); if (parts != null && cur[bi].Info.WithinLimits && parts.Exists(z => !z.Info.WithinLimits)) parts = null; if (parts == null) { met[cur[bi]] = (0, q.ax, q.mn, q.mx); continue; }
                cur.RemoveAt(bi); cur.InsertRange(bi, parts); foreach (var c in parts) score(c); return true; } };
            double max = (1 - 2 * Padding) * (1 - 2 * Padding);
            while (!stop && more && made < CUTN) {
                var lists = new List<List<Chart>>(); while (lists.Count < P && made + lists.Count < CUTN && (more = cutNext())) lists.Add(new List<Chart>(cur)); if (lists.Count == 0) break;
                if (best0 < 0) { best = best0 = quickPack(input, !many); if (best0 <= 0) break; if (!many && best0 * CUTT > max) { cnt("cut: no room"); return input; } }
                var cov = new double[lists.Count]; double useful = best * (1 + CUTG); Action<int> go = k => cov[k] = quickPack(lists[k], !many, useful, lists.Count > 1); if (lists.Count == 1) go(0); else System.Threading.Tasks.Parallel.For(0, lists.Count, go);
                for (int k = 0; k < cov.Length && !stop; ++k) { ++made; if (cov[k] > best * (1 + CUTG)) { best = cov[k]; res = lists[k]; since = 0; } else ++since; if (since >= (many ? 3 : 8)) stop = true; }
            }
        } else
        for (int step = 0; step < CUTN && since < (many ? 3 : 8); ++step) {
            int bi = -1; double bs = 0; for (int i = 0; i < cur.Count; ++i) { (double score, Vector2d ax, double mn, double mx) m; if (met.TryGetValue(cur[i], out m) && m.score > bs) { bs = m.score; bi = i; } }
            if (bi < 0) break; if (best0 < 0) best = best0 = quickPack(cur, !many); if (best0 <= 0) break;
            var q = met[cur[bi]]; var sq2 = System.Diagnostics.Stopwatch.StartNew(); var parts = minCut(cur[bi], q.ax, q.mn, q.mx); tick("cut: mincut", sq2); if (parts != null && cur[bi].Info.WithinLimits && parts.Exists(z => !z.Info.WithinLimits)) parts = null; if (parts == null) { met[cur[bi]] = (0, q.ax, q.mn, q.mx); --step; continue; }
            cur.RemoveAt(bi); cur.InsertRange(bi, parts); foreach (var c in parts) score(c);
            double cov = quickPack(cur, !many); if (cov > best * (1 + CUTG)) { best = cov; res = new List<Chart>(cur); since = 0; } else ++since;
        }
        if (res != input && (many ? quickPack(res) / quickPack(input) : best / best0) < CUTT) return input; // a cut costs a seam: only for much more area
        return res;
    }
    double quickPack(List<Chart> L, bool outline = true, double useful = 0, bool serial = false) { var sq0 = System.Diagnostics.Stopwatch.StartNew(); try { return quickPack0(L, outline, useful, serial); } finally { tick("cut: pack", sq0); cnt("cut: packs"); } }
    double quickPack0(List<Chart> L, bool outline, double useful, bool serial) {
        DMesh3 a; Vector2d[] uv; int[] x1, x2, x3; List<int[]> x4; List<ChartInfo> x5; int x6; buildAtlas(L, out a, out uv, out x1, out x2, out x3, out x4, out x5, out x6);
        var p = new UVPacker(a) { UV = uv, Padding = Padding, ScaleChartsToSurfaceArea = true, Serial = serial }; var sq1 = System.Diagnostics.Stopwatch.StartNew(); var r = p.Compute(); tick("cut: simple packer", sq1); if (!r.Succeeded) return 0; if (!outline) return p.Coverage; var o = new UVOutlinePacker(a) { UV = uv, Padding = Padding, ScaleChartsToSurfaceArea = true, Serial = serial, UsefulCoverage = useful }; o.ComputeWithBaseline(p, r, false); return Math.Max(p.Coverage, o.Coverage);
    }
    List<Chart> minCut(Chart c, Vector2d ax, double mn, double mx) {
        DMesh3 m = c.Disc; int n = m.TriangleCount; if (n < 2 || m.MaxTriangleID != n) return null; double cos30 = Math.Cos(30 * MathUtil.Deg2Rad);
        double peri = 0; foreach (int e in m.EdgeIndices()) peri += edgeLen(m, e); if (!(peri > 0)) return null;
        List<Chart> best = null; double bestCost = double.PositiveInfinity;
        foreach (double band in new[] { .5 * (1 - CUTB), .4, .47 }) {
            double lo = mn + band * (mx - mn), hi = mx - band * (mx - mn); var side = new int[n]; bool any0 = false, any1 = false;
            for (int t = 0; t < n; ++t) { Index3i f = m.GetTriangle(t); double p = (c.UV[f.a] + c.UV[f.b] + c.UV[f.c]).Dot(ax) / 3; side[t] = p < lo ? 0 : p > hi ? 1 : -1; any0 |= side[t] == 0; any1 |= side[t] == 1; }
            if (!any0 || !any1) continue;
            var head = new List<int>[n + 2]; for (int i = 0; i < n + 2; ++i) head[i] = new List<int>(); var to = new List<int>(); var cap = new List<long>();
            Action<int, int, long, long> add = (a, b, x, y) => { head[a].Add(to.Count); to.Add(b); cap.Add(x); head[b].Add(to.Count); to.Add(a); cap.Add(y); };
            for (int t = 0; t < n; ++t) if (side[t] == 0) add(n, t, long.MaxValue / 4, 0); else if (side[t] == 1) add(t, n + 1, long.MaxValue / 4, 0);
            foreach (int e in m.EdgeIndices()) { Index2i et = m.GetEdgeT(e); if (et.b < 0) continue; int wa = c.ToWorkT[et.a], wb = c.ToWorkT[et.b]; bool hid = cArea[wa] > 0 && cArea[wb] > 0 && cN[wa].Dot(cN[wb]) < cos30; long w = 1 + (long)Math.Round(edgeLen(m, e) / peri * (hid ? .2 : 1) * (1L << 40)); add(et.a, et.b, w, w); }
            var lev = new int[n + 2]; var it = new int[n + 2]; double flow = 0;
            while (true) {
                for (int i = 0; i < n + 2; ++i) { lev[i] = -1; it[i] = 0; } var qu = new Queue<int>(); qu.Enqueue(n); lev[n] = 0;
                while (qu.Count > 0) { int u = qu.Dequeue(); foreach (int k in head[u]) if (cap[k] > 0 && lev[to[k]] < 0) { lev[to[k]] = lev[u] + 1; qu.Enqueue(to[k]); } }
                if (lev[n + 1] < 0) break;
                var path = new List<int>(); int v = n; // iterative search for augmenting paths
                while (true) {
                    if (v == n + 1) { long f = long.MaxValue; foreach (int k in path) f = Math.Min(f, cap[k]); flow += f; int first = -1; for (int i = 0; i < path.Count; ++i) { cap[path[i]] -= f; cap[path[i] ^ 1] += f; if (first < 0 && cap[path[i]] == 0) first = i; } v = to[path[first] ^ 1]; path.RemoveRange(first, path.Count - first); continue; }
                    bool adv = false; for (; it[v] < head[v].Count; ++it[v]) { int k = head[v][it[v]]; if (cap[k] > 0 && lev[to[k]] == lev[v] + 1) { path.Add(k); v = to[k]; adv = true; break; } }
                    if (adv) continue; if (v == n) break; lev[v] = -2; int back = path[path.Count - 1]; path.RemoveAt(path.Count - 1); v = to[back ^ 1]; ++it[v];
                }
            }
            if (!(flow < bestCost)) continue;
            var inS = new bool[n]; for (int t = 0; t < n; ++t) inS[t] = lev[t] >= 0; // reached from the source in the last search
            var seen = new bool[n]; var parts = new List<Chart>();
            for (int s0 = 0; s0 < n; ++s0) { if (seen[s0]) continue; var L = new List<int>(); var st = new Stack<int>(); st.Push(s0); seen[s0] = true; while (st.Count > 0) { int t = st.Pop(); L.Add(t); Index3i nb = m.GetTriNeighbourTris(t); for (int j = 0; j < 3; ++j) if (nb[j] >= 0 && !seen[nb[j]] && inS[nb[j]] == inS[t]) { seen[nb[j]] = true; st.Push(nb[j]); } } L.Sort(); parts.Add(subChart(c, L)); }
            if (parts.Count > 1 && parts.TrueForAll(q => q.Injective)) { best = parts; bestCost = flow; }
        }
        return best;
    }
    static double edgeLen(DMesh3 m, int e) { Index2i ev = m.GetEdgeV(e); return m.GetVertex(ev.a).Distance(m.GetVertex(ev.b)); }
    Chart subChart(Chart c, List<int> L) {
        var m = new DMesh3(); var map = new Dictionary<int, int>(); var uv = new List<Vector2d>(); var wv = new List<int>(); var wt = new List<int>();
        foreach (int t in L) { Index3i q = c.Disc.GetTriangle(t); for (int j = 0; j < 3; ++j) { int id; if (!map.TryGetValue(q[j], out id)) { map[q[j]] = id = m.AppendVertex(c.Disc.GetVertex(q[j])); uv.Add(c.UV[q[j]]); wv.Add(c.ToWorkV[q[j]]); } q[j] = id; } m.AppendTriangle(q); wt.Add(c.ToWorkT[t]); }
        var N = new Chart { Disc = m, ToWorkV = wv.ToArray(), ToWorkT = wt.ToArray() }; N.Info.Triangles = wt.Count; var U = uv.ToArray(); evaluate(N, new ParameterizationResult { UV = U, Distortion = ParameterizationDistortion.Compute(m, U) }, "cut"); return N;
    }

    // ---- swaps ----
    void conceptFromLabels() {
        var lab = File.ReadAllLines(CArg); var regs = new SortedDictionary<int, List<int>>();
        foreach (int t in work.TriangleIndices()) { int l = int.Parse(lab[workToT[t]]); List<int> r; if (!regs.TryGetValue(l, out r)) regs[l] = r = new List<int>(); r.Add(t); }
        foreach (var r in regs.Values) foreach (var part in connectedParts(r)) {
            Chart c = copt("holes") ? flattenHoles(part) : null; string e;
            if (c == null) { c = flattenDisc(part, out e); if (c == null || !c.Injective) c = makeInjective(part, c); }
            charts.Add(c);
        }
    }
    List<List<int>> connectedParts(List<int> r) {
        var set = new HashSet<int>(r); var res = new List<List<int>>(); var st = new Stack<int>();
        foreach (int s in r) { if (!set.Remove(s)) continue; var p = new List<int>(); st.Push(s);
            while (st.Count > 0) { int t = st.Pop(); p.Add(t); Index3i nb = work.GetTriNeighbourTris(t); for (int j = 0; j < 3; ++j) if (nb[j] >= 0 && set.Remove(nb[j])) st.Push(nb[j]); }
            p.Sort(); res.Add(p); }
        return res;
    }
    void conceptFromUV() {
        var vt = new List<Vector2d>(); var ft = new List<Index3i>(); var fp = new List<Vector3d[]>(); var vs = new List<Vector3d>(); var ci = System.Globalization.CultureInfo.InvariantCulture;
        foreach (var l in File.ReadLines(CArg)) { var p = l.Split(' ', StringSplitOptions.RemoveEmptyEntries); if (p.Length == 0) continue;
            if (p[0] == "vt") vt.Add(new Vector2d(double.Parse(p[1], ci), double.Parse(p[2], ci)));
            else if (p[0] == "v") vs.Add(new Vector3d(double.Parse(p[1], ci), double.Parse(p[2], ci), double.Parse(p[3], ci)));
            else if (p[0] == "f") { var a = new Index3i(); var q = new Vector3d[3]; for (int j = 0; j < 3; ++j) { var s = p[j + 1].Split('/'); q[j] = vs[int.Parse(s[0]) - 1]; a[j] = int.Parse(s[1]) - 1; } ft.Add(a); fp.Add(q); } }
        // charts: triangles joined by shared uv ids
        var par = new int[vt.Count]; for (int i = 0; i < par.Length; ++i) par[i] = i;
        Func<int, int> F = null; F = x => { while (par[x] != x) { par[x] = par[par[x]]; x = par[x]; } return x; };
        foreach (var f in ft) { par[F(f.b)] = F(f.a); par[F(f.c)] = F(f.a); }
        var by = new SortedDictionary<int, List<int>>(); foreach (int t in work.TriangleIndices()) { int r = F(ft[workToT[t]].a); List<int> L; if (!by.TryGetValue(r, out L)) by[r] = L = new List<int>(); L.Add(t); }
        foreach (var L in by.Values) {
            var m = new DMesh3(); var map = new Dictionary<(int, int), int>(); var uv = new List<Vector2d>(); var wv = new List<int>(); var wt = new List<int>();
            foreach (int t in L) { Index3i w = work.GetTriangle(t); Index3i u = ft[workToT[t]]; var q = fp[workToT[t]]; Index3i n = new Index3i();
                for (int j = 0; j < 3; ++j) { // corner of the file nearest to this vertex
                    Vector3d x = Mesh.GetVertex(workToV[w[j]]); int k = 0; double bd = 1e300; for (int i = 0; i < 3; ++i) { double d = x.DistanceSquared(q[i]); if (d < bd) { bd = d; k = i; } }
                    int id; if (!map.TryGetValue((w[j], u[k]), out id)) { id = m.AppendVertex(work.GetVertex(w[j])); map[(w[j], u[k])] = id; uv.Add(vt[u[k]]); wv.Add(w[j]); } n[j] = id; }
                if (m.AppendTriangle(n) >= 0) wt.Add(t); else cnt("uv_nonman"); }
            var c = new Chart { Disc = m, ToWorkV = wv.ToArray(), ToWorkT = wt.ToArray() }; c.Info.Triangles = wt.Count;
            var U = uv.ToArray(); double sa = 0; foreach (var t in m.TriangleIndices()) { var a = m.GetTriangle(t); sa += (U[a.b] - U[a.a]).Cross(U[a.c] - U[a.a]); }
            if (sa < 0) for (int i = 0; i < U.Length; ++i) U[i].x = -U[i].x;
            evaluate(c, new ParameterizationResult { UV = U, Distortion = ParameterizationDistortion.Compute(m, U) }, "import"); charts.Add(c);
        }
    }

    // ---- flattening with holes kept: holes are filled by fans around their centroid, flattened as a disc, the fill dropped ----
    Chart flattenHoles(List<int> tris) {
        var swX = System.Diagnostics.Stopwatch.StartNew(); int[] sv, st; DMesh3 sub = extract(tris, out sv, out st); string why; tick("e extract", swX);
        if (MeshDiscCut.IsDiscs(sub, out why)) return null;
        MeshBoundaryLoops bl; try { bl = new MeshBoundaryLoops(sub); } catch (Exception) { return null; }
        if (bl.Count < 2) return null;
        int outer = 0; double best = -1; for (int i = 0; i < bl.Count; ++i) { double L = 0; var q = bl[i].Vertices; for (int k = 0; k < q.Length; ++k) L += sub.GetVertex(q[k]).Distance(sub.GetVertex(q[(k + 1) % q.Length])); if (L > best) { best = L; outer = i; } }
        var full = new DMesh3(sub, true); // compact copy keeps ids for fresh meshes
        for (int i = 0; i < bl.Count; ++i) if (i != outer) { var q = bl[i].Vertices; Vector3d c = Vector3d.Zero; foreach (int v in q) c += sub.GetVertex(v); c /= q.Length; int nv = full.AppendVertex(c);
            for (int k = 0; k < q.Length; ++k) if (full.AppendTriangle(q[(k + 1) % q.Length], q[k], nv) < 0) return null; }
        if (!MeshDiscCut.IsDiscs(full, out why)) return null;
        var swB = System.Diagnostics.Stopwatch.StartNew(); var r = new BoundaryFirstFlattening(full) { ScaleToSurfaceArea = true }.Compute(); tick("e bff", swB); if (!hasMap(r)) return null;
        var uv = new Vector2d[sub.MaxVertexID]; Array.Copy(r.UV, uv, uv.Length);
        var ch = new Chart { Disc = sub, ToWorkV = sv, ToWorkT = st }; ch.Info.Triangles = sub.TriangleCount;
        evaluate(ch, new ParameterizationResult { UV = uv, Distortion = ParameterizationDistortion.Compute(sub, uv) }, "bffholes");
        return ch.Injective && ch.Info.WithinLimits ? ch : null;
    }

    // ---- the concept ----
    double[] cArea; Vector3d[] cN; bool[] cFlatT;
    bool[] cRigid;
    // a flat face that must stay rigid: over 1 % of the surface, or sharp edges (30 degrees or open) on half of its outline;
    // the facets of a coarse round surface are not such faces
    void markFaces(List<FlatRegion> flat, double total) {
        cRigid = new bool[work.MaxTriangleID]; double c30 = Math.Cos(30 * MathUtil.Deg2Rad);
        foreach (var fr in flat) { var set = new HashSet<int>(fr.Tris); double sharp = 0, all = 0;
            foreach (int t in fr.Tris) { Index3i te = work.GetTriEdges(t); for (int j = 0; j < 3; ++j) { Index2i et = work.GetEdgeT(te[j]); int o = et.a == t ? et.b : et.a; if (o >= 0 && set.Contains(o)) continue; Index2i ev = work.GetEdgeV(te[j]); double l = work.GetVertex(ev.a).Distance(work.GetVertex(ev.b)); all += l; if (o < 0 || cN[t].Dot(cN[o]) < c30) sharp += l; } }
            if (Environment.GetEnvironmentVariable("UVC_RALL") != null || fr.Area > .01 * total || (fr.Tris.Count > 1 && sharp >= .5 * all)) foreach (int t in fr.Tris) cRigid[t] = true; }
    }
    // neighbours within 0.1 degrees can add up to a round surface: every normal must also be within 1 degree of the region's
    bool onePlane(List<int> tris) {
        Vector3d n = Vector3d.Zero; foreach (int t in tris) n += cArea[t] * cN[t]; if (!(n.Length > 0)) return false; n.Normalize(); double c1 = Math.Cos(MathUtil.Deg2Rad);
        foreach (int t in tris) if (cArea[t] > 0 && cN[t].Dot(n) < c1) return false; return true;
    }
    Chart planar(List<int> tris) {
        int[] sv, st; DMesh3 sub = extract(tris, out sv, out st);
        Vector3d n = Vector3d.Zero; foreach (int t in tris) n += cArea[t] * cN[t]; if (!(n.Length > 0)) return null; n.Normalize();
        Vector3d ux = Vector3d.Zero; double bl = 0; foreach (int t in tris) { Index3i f = work.GetTriangle(t); for (int e = 0; e < 3; ++e) { Vector3d d = work.GetVertex(f[(e + 1) % 3]) - work.GetVertex(f[e]); d -= n * d.Dot(n); if (d.LengthSquared > bl) { bl = d.LengthSquared; ux = d; } } }
        ux.Normalize(); Vector3d vy = n.Cross(ux); Vector3d o = sub.GetVertex(0); var uv = new Vector2d[sub.MaxVertexID];
        foreach (int v in sub.VertexIndices()) { Vector3d d = sub.GetVertex(v) - o; uv[v] = new Vector2d(d.Dot(ux), d.Dot(vy)); }
        var c = new Chart { Disc = sub, ToWorkV = sv, ToWorkT = st }; c.Info.Triangles = tris.Count;
        evaluate(c, new ParameterizationResult { UV = uv, Distortion = ParameterizationDistortion.Compute(sub, uv) }, "flat");
        return c.Injective ? c : null;
    }

    // ---- D-Charts (Julius, Kraevoy, Sheffer 2005) in place of the splits by normals: pieces grow round an axis with a constant angle to the normals ----
    static double DC = env("UVC_DC", 0), DCF = env("UVC_DCF", .2), DCB = env("UVC_DCB", .7), DCG = env("UVC_DCG", .5), DCM = env("UVC_DCM", 1);
    bool dcProxy(List<int> tris, out Vector3d N, out double c) {
        Vector3d m = Vector3d.Zero; double w = 0; foreach (int t in tris) { m += cArea[t] * cN[t]; w += cArea[t]; } N = Vector3d.AxisZ; c = 1; if (!(w > 0)) return false; m /= w; if (m.Length > .9999) { N = m.Normalized; c = 1; return true; }
        double xx = 0, xy = 0, xz = 0, yy = 0, yz = 0, zz = 0; foreach (int t in tris) { Vector3d d = cN[t] - m; double a = cArea[t] / w; xx += a * d.x * d.x; xy += a * d.x * d.y; xz += a * d.x * d.z; yy += a * d.y * d.y; yz += a * d.y * d.z; zz += a * d.z * d.z; }
        var es = new SymmetricEigenSolver(3, 100); es.Solve(new[] { xx, xy, xz, xy, yy, yz, xz, yz, zz }, SymmetricEigenSolver.SortType.Increasing); var ev = es.GetEigenvector(0); N = new Vector3d(ev[0], ev[1], ev[2]); if (!(N.Length > 0)) { N = m.Normalized; c = m.Length; return true; } N.Normalize(); c = m.Dot(N); return true;
    }
    static double BEST2 = env("UVC_BEST2", 0), BW = env("UVC_BW", .2); bool hadRest, second, useDC;
    double seamScore(List<Chart> L) { double c30 = Math.Cos(30 * MathUtil.Deg2Rad), s = 0; foreach (var c in L) foreach (int e in c.Disc.BoundaryEdgeIndices()) { Index2i ev = c.Disc.GetEdgeV(e); int w = work.FindEdge(c.ToWorkV[ev.a], c.ToWorkV[ev.b]); if (w < 0) continue; Index2i et = work.GetEdgeT(w); if (et.b < 0) continue; bool hid = cArea[et.a] > 0 && cArea[et.b] > 0 && cN[et.a].Dot(cN[et.b]) < c30; s += .5 * edgeLen(work, w) * (hid ? BW : 1); } return s; }
    double overArea(List<Chart> L) { double a = 0; foreach (var c in L) if (!c.Info.WithinLimits) foreach (int t in c.ToWorkT) a += cArea[t]; return a; }
    double useCone; static double CK = env("UVC_CK", .1);
    // neighbouring triangles joined pair by pair while all normals stay within a cone: the narrowest cone and the roundest outline first
    int coneCharts(List<int> comp, double angle, double totalArea) {
        var sw = System.Diagnostics.Stopwatch.StartNew(); int n = comp.Count; var ix = new Dictionary<int, int>(n); for (int i = 0; i < n; ++i) ix[comp[i]] = i; double lim = angle * MathUtil.Deg2Rad;
        var par = new int[n]; var ver = new int[n]; var ax = new Vector3d[n]; var half = new double[n]; var ar = new double[n]; var pe = new double[n]; var nb = new Dictionary<int, double>[n]; Func<int, int> F = x => { while (par[x] != x) x = par[x] = par[par[x]]; return x; };
        for (int i = 0; i < n; ++i) { par[i] = i; int t = comp[i]; ax[i] = cN[t]; half[i] = cArea[t] > 0 ? 0 : -1; ar[i] = cArea[t]; nb[i] = new Dictionary<int, double>(); Index3i te = work.GetTriEdges(t), tn = work.GetTriNeighbourTris(t); for (int j = 0; j < 3; ++j) { double l = edgeLen(work, te[j]); pe[i] += l; int o; if (tn[j] >= 0 && ix.TryGetValue(tn[j], out o)) { double q; nb[i].TryGetValue(o, out q); nb[i][o] = q + l; } } }
        Action<Vector3d, double, Vector3d, double, Action<Vector3d, double>> cone = (a, x, b, y, r) => { if (x < 0) { r(b, y); return; } if (y < 0) { r(a, x); return; } double d = Math.Atan2(a.Cross(b).Length, a.Dot(b)); if (d + y <= x) { r(a, x); return; } if (d + x <= y) { r(b, y); return; } double h = .5 * (d + x + y); if (!(h < Math.PI / 2) || !(d > 0)) { r(a, Math.PI); return; } double w = (h - x) / d; Vector3d c = Math.Sin((1 - w) * d) * a + Math.Sin(w * d) * b; c.Normalize(); r(c, h); };
        var Q = new SortedSet<(double, int, int, int, int)>(); Action<int, int> push = (i, j) => { if (i > j) { int z = i; i = j; j = z; } double h = 0; cone(ax[i], half[i], ax[j], half[j], (c, x) => h = x); if (h > lim) return; double A = ar[i] + ar[j], P = pe[i] + pe[j] - 2 * nb[i][j]; Q.Add((Math.Max(h, 0) / lim + CK * (A > 0 ? Math.Min(50, P * P / (4 * Math.PI * A)) : 0), i, j, ver[i], ver[j])); };
        for (int i = 0; i < n; ++i) foreach (int j in nb[i].Keys) if (j > i) push(i, j);
        while (Q.Count > 0) { var q = Q.Min; Q.Remove(q); int i = q.Item2, j = q.Item3; if (par[i] != i || par[j] != j || ver[i] != q.Item4 || ver[j] != q.Item5) continue; if (nb[i].Count < nb[j].Count) { int z = i; i = j; j = z; }
            cone(ax[i], half[i], ax[j], half[j], (c, x) => { ax[i] = c; half[i] = x; }); pe[i] += pe[j] - 2 * nb[i][j]; ar[i] += ar[j]; par[j] = i; ++ver[i]; nb[i].Remove(j); foreach (var k in nb[j]) if (k.Key != i) { double l; nb[i].TryGetValue(k.Key, out l); nb[i][k.Key] = l + k.Value; nb[k.Key].Remove(j); nb[k.Key][i] = nb[i][k.Key]; } nb[j] = null; var K = new List<int>(nb[i].Keys); K.Sort(); foreach (int k in K) push(i, k); }
        var reg = new SortedDictionary<int, List<int>>(); for (int i = 0; i < n; ++i) { List<int> L; int r = F(i); if (!reg.TryGetValue(r, out L)) reg[r] = L = new List<int>(); L.Add(comp[i]); } tick("divide cone", sw); int n0 = charts.Count; string err; var parts = new List<List<int>>(reg.Values); var res = new Chart[parts.Count]; System.Threading.Tasks.Parallel.For(0, parts.Count, i => res[i] = flattenHoles(parts[i]) ?? flattenDisc(parts[i], out _));
        for (int i = 0; i < res.Length; ++i) { if (res[i] != null && res[i].Injective && res[i].Info.WithinLimits) { charts.Add(res[i]); continue; } int used; if (!flattenCharts(parts[i], MaxCharts, LocalFrom, null, totalArea, out used, false)) charts.AddRange(unfoldToCharts(parts[i], ref globalUnfoldSteps)); } return charts.Count - n0 - 1;
    }
    int dcharts(List<int> comp, double totalArea) {
        string err; Chart one = flattenHoles(comp) ?? flattenDisc(comp, out err); if (one != null && one.Injective && one.Info.WithinLimits) { charts.Add(one); return 0; }
        var cen = new Dictionary<int, Vector3d>(); foreach (int t in comp) cen[t] = work.GetTriCentroid(t); var lab = new Dictionary<int, int>(); List<Chart> best = null; int cap = Math.Max(2, Math.Min(comp.Count, 256));
        for (int k = 2; ; k = Math.Min(cap, k * 2)) {
            // seeds as far apart as possible, along the surface
            var dist = new Dictionary<int, double>(); foreach (int t in comp) dist[t] = double.PositiveInfinity; var seeds = new List<int>(); int cur = comp[0]; for (int i = 0; i < k + 1; ++i) { if (i > 0) seeds.Add(cur); dcDist(cur, cen, dist); if (i == 0) foreach (int t in comp) if (double.IsInfinity(dist[t])) dist[t] = 0; double bd = -1; int b = cur; foreach (int t in comp) if (dist[t] > bd) { bd = dist[t]; b = t; } if (i == 0) foreach (int t in comp) dist[t] = double.PositiveInfinity; cur = b; }
            var ax = new Vector3d[k]; var co = new double[k]; for (int i = 0; i < k; ++i) { double be = double.PositiveInfinity; Index3i q = work.GetTriangle(seeds[i]); for (int j = 0; j < 3; ++j) { var L = new List<int>(); foreach (int t in work.VtxTrianglesItr(q[j])) if (cen.ContainsKey(t)) L.Add(t); Vector3d N; double c; if (!dcProxy(L, out N, out c)) continue; double e = N.Dot(cN[seeds[i]]) - c; if (e * e < be) { be = e * e; ax[i] = N; co[i] = c; } } if (double.IsInfinity(be)) { ax[i] = cN[seeds[i]]; co[i] = 1; } }
            Dictionary<int, int> old = null; var reg = new List<int>[k];
            for (int iter = 0; iter < 12; ++iter) {
                lab = dcGrow(seeds, ax, co, cen, DCF); for (int i = 0; i < k; ++i) reg[i] = new List<int>(); foreach (int t in comp) { int l; if (lab.TryGetValue(t, out l)) reg[l].Add(t); }
                int ch = 0; if (old != null) foreach (int t in comp) { int x, y; if (!old.TryGetValue(t, out x)) x = -1; if (!lab.TryGetValue(t, out y)) y = -1; if (x != y) ++ch; } if (old != null && ch < .05 * comp.Count) break; old = lab;
                for (int i = 0; i < k; ++i) { dcProxy(reg[i], out ax[i], out co[i]); Vector3d m = Vector3d.Zero; double w = 0; foreach (int t in reg[i]) { m += cArea[t] * cen[t]; w += cArea[t]; } if (w > 0) m /= w; var O = new List<(double, int)>(); foreach (int t in reg[i]) { double e = ax[i].Dot(cN[t]) - co[i]; O.Add((e * e, t)); } O.Sort(); int bt = seeds[i]; double bd = double.PositiveInfinity; for (int j = 0; j < Math.Min(10, O.Count); ++j) { double d = cen[O[j].Item2].DistanceSquared(m); if (d < bd) { bd = d; bt = O[j].Item2; } } seeds[i] = bt; }
            }
            // what fits nowhere goes to its neighbours
            var all = new Dictionary<int, int>(lab); var rest = new Queue<int>(comp); int idle = 0; while (rest.Count > 0 && idle <= rest.Count) { int t = rest.Dequeue(); if (all.ContainsKey(t)) { idle = 0; continue; } Index3i nb = work.GetTriNeighbourTris(t); int bl = -1; double be = double.PositiveInfinity; for (int j = 0; j < 3; ++j) { int l; if (nb[j] >= 0 && all.TryGetValue(nb[j], out l)) { double e = ax[l].Dot(cN[t]) - co[l]; if (e * e < be) { be = e * e; bl = l; } } } if (bl >= 0) { all[t] = bl; idle = 0; } else { rest.Enqueue(t); ++idle; } }
            for (int i = 0; i < k; ++i) reg[i] = new List<int>(); foreach (int t in comp) { int l; if (all.TryGetValue(t, out l)) reg[l].Add(t); else reg[0].Add(t); }
            var res = new List<Chart>(); var bad = new List<List<int>>(); double badA = 0; foreach (var r in reg) { if (r.Count == 0) continue; foreach (var part in connectedParts(r)) { Chart c = flattenHoles(part) ?? flattenDisc(part, out err); if (c != null && c.Injective && c.Info.WithinLimits) res.Add(c); else { bad.Add(part); foreach (int t in part) badA += cArea[t]; } } }
            double ca = 0; foreach (int t in comp) ca += cArea[t];
            if (badA > .1 * ca && k < cap && k < 64) continue; // more pieces
            int n0 = charts.Count; charts.AddRange(res); foreach (var part in bad) { int used; if (!flattenCharts(part, MaxCharts, LocalFrom, null, totalArea, out used, false)) charts.AddRange(unfoldToCharts(part, ref globalUnfoldSteps)); } cnt("dc parts"); return charts.Count - n0 - 1;
        }
    }
    void dcDist(int from, Dictionary<int, Vector3d> cen, Dictionary<int, double> dist) { var q = new SortedSet<(double, int)>(); dist[from] = 0; q.Add((0, from)); while (q.Count > 0) { var x = q.Min; q.Remove(x); if (x.Item1 > dist[x.Item2]) continue; Index3i nb = work.GetTriNeighbourTris(x.Item2); for (int j = 0; j < 3; ++j) { int o = nb[j]; double d0; if (o < 0 || !dist.TryGetValue(o, out d0)) continue; double d = x.Item1 + cen[o].Distance(cen[x.Item2]); if (d < d0) { dist[o] = d; q.Add((d, o)); } } } }
    Dictionary<int, int> dcGrow(List<int> seeds, Vector3d[] ax, double[] co, Dictionary<int, Vector3d> cen, double fmax) {
        var lab = new Dictionary<int, int>(); var area = new double[seeds.Count]; var D = new Dictionary<int, double>(); var q = new SortedSet<(double, int, int, int)>(); // cost, triangle, piece, from
        Action<int, int> push = (t, l) => { Index3i nb = work.GetTriNeighbourTris(t); for (int j = 0; j < 3; ++j) { int o = nb[j]; if (o < 0 || !cen.ContainsKey(o) || lab.ContainsKey(o)) continue; double e = ax[l].Dot(cN[o]) - co[l], F = e * e; if (cArea[o] > 0 && F >= fmax) continue; double d = D[t] + cen[o].Distance(cen[t]); double inn = 0, ou = 0; Index3i no = work.GetTriNeighbourTris(o), te = work.GetTriEdges(o); for (int i = 0; i < 3; ++i) { int z; double el = edgeLen(work, te[i]); if (no[i] >= 0 && lab.TryGetValue(no[i], out z) && z == l) inn += el; else ou += el; }
            double C = area[l] > 0 ? Math.PI * d * d / area[l] : 1; q.Add(((F + 1e-6) * Math.Pow(Math.Max(C, 1e-9), DCB) * Math.Pow(inn > 0 ? ou / inn + 1e-3 : 1, DCG), o, l, t)); } };
        for (int i = 0; i < seeds.Count; ++i) if (!lab.ContainsKey(seeds[i])) { lab[seeds[i]] = i; area[i] = cArea[seeds[i]]; D[seeds[i]] = 0; } for (int i = 0; i < seeds.Count; ++i) if (lab[seeds[i]] == i) push(seeds[i], i);
        while (q.Count > 0) { var x = q.Min; q.Remove(x); if (lab.ContainsKey(x.Item2)) continue; int l = x.Item3; lab[x.Item2] = l; area[l] += cArea[x.Item2]; D[x.Item2] = D[x.Item4] + cen[x.Item2].Distance(cen[x.Item4]); push(x.Item2, l); }
        return lab;
    }

    void conceptBuild(double totalArea) {
        var sw = System.Diagnostics.Stopwatch.StartNew();
        List<FlatRegion> flat; List<InteriorWorkEdge> ie; precomputeWorkGeometry(totalArea, out cArea, out cN, out flat, out ie);
        if (env("UVC_F2", 0) > 1) { markFaces(flat, totalArea); flat.RemoveAll(f => !(f.Area > .001 * totalArea) && !cRigid[f.Tris[0]]); }
        cFlatT = new bool[work.MaxTriangleID]; var isAtom = new bool[work.MaxTriangleID];
        foreach (var fr in flat) { Chart c = onePlane(fr.Tris) ? planar(fr.Tris) : null; if (c == null) { cnt("flat_refused"); continue; } charts.Add(c); foreach (int t in fr.Tris) isAtom[t] = cFlatT[t] = true; }
        markFaces(flat, totalArea); tick("flat", sw); sw.Restart();
        var rest = new List<int>(); foreach (int t in work.TriangleIndices()) if (!isAtom[t]) rest.Add(t);
        int splits = 0; hadRest = rest.Count > 0; if (second && !hadRest) return; foreach (var comp in connectedParts(rest)) {
            int used; int before = charts.Count;
            if (useCone > 0) { splits += coneCharts(comp, useCone, totalArea); continue; }
            if (DC > 0 || useDC) { splits += dcharts(comp, totalArea); continue; }
            if (!flattenCharts(comp, Math.Max(1, FREE ? MaxCharts - splits : MaxCharts - charts.Count), LocalFrom, null, totalArea, out used, false)) charts.AddRange(unfoldToCharts(comp, ref globalUnfoldSteps));
            // a part over the limits only because the limit on splits is used up: laid out whole if that is within the limits
            if (FREE && charts.GetRange(before, charts.Count - before).Exists(c => !c.Info.WithinLimits)) { Chart w = flattenCones(comp, new ConeAttempt { Triangles = comp.Count }); if (w != null && w.Injective && w.Info.WithinLimits) { charts.RemoveRange(before, charts.Count - before); charts.Add(w); cnt("whole"); } }
            splits += Math.Max(0, charts.Count - before - 1);
        }
        tick("segment+flatten rest", sw); sw.Restart(); lock (CT) { CT["atoms"] = charts.Count; }
        if (!copt("noglue")) charts = glueAll(charts, totalArea);
        tick("glue", sw);
        if (FREE) MaxCharts = Math.Max(MaxCharts, charts.Count + 4096); // room for the repair
    }

    sealed class G { public Chart C; public int Id; }
    [ThreadStatic] static Func<Chart, bool> early; static bool early0(Chart c) { return !c.Injective && lastWhy != "ok"; }
    static string LOGJ = Environment.GetEnvironmentVariable("UVC_LOGJ"); static bool lastTried; double[] workK; bool[] workB;
    void workCurv() { if (workK != null) return; var k = new double[work.MaxVertexID]; foreach (int v in work.VertexIndices()) k[v] = 2 * Math.PI; foreach (int t in work.TriangleIndices()) { Index3i q = work.GetTriangle(t); for (int j = 0; j < 3; ++j) { Vector3d x = work.GetVertex(q[(j + 1) % 3]) - work.GetVertex(q[j]), y = work.GetVertex(q[(j + 2) % 3]) - work.GetVertex(q[j]); k[q[j]] -= Math.Atan2(x.Cross(y).Length, x.Dot(y)); } } workK = k; }
    // the best rigid placement of B along the whole border: mean miss, and the outline of both together
    void place(Chart A, Chart B, List<int> bord, out double miss, out double worst, out double L, out Vector2d[] all) {
        var ia = wtIndex(A); var ib = wtIndex(B); int n = bord.Count; Vector2d ca = Vector2d.Zero, cb = Vector2d.Zero; double w = 0; var P = new List<(Vector2d, Vector2d, double)>();
        foreach (int e in bord) { var x = onEdge(A, ia, e); var y = onEdge(B, ib, e); double l = A.UV[x.a].Distance(A.UV[x.b]); P.Add((A.UV[x.a], B.UV[y.a], l)); P.Add((A.UV[x.b], B.UV[y.b], l)); }
        foreach (var q in P) { ca += q.Item3 * q.Item1; cb += q.Item3 * q.Item2; w += q.Item3; } if (w > 0) { ca /= w; cb /= w; } double c = 0, s = 0; foreach (var q in P) { c += q.Item3 * (q.Item2 - cb).Dot(q.Item1 - ca); s += q.Item3 * (q.Item2 - cb).Cross(q.Item1 - ca); }
        double r = Math.Sqrt(c * c + s * s); if (r > 0) { c /= r; s /= r; } else { c = 1; s = 0; } Func<Vector2d, Vector2d> f = v => { Vector2d d = v - cb; return new Vector2d(c * d.x - s * d.y, s * d.x + c * d.y) + ca; };
        miss = 0; worst = 0; L = w / 2; foreach (var q in P) { double d = f(q.Item2).Distance(q.Item1); miss += q.Item3 * d; worst = Math.Max(worst, d); } if (w > 0) miss /= w;
        all = new Vector2d[A.UV.Length + B.UV.Length]; Array.Copy(A.UV, all, A.UV.Length); for (int i = 0; i < B.UV.Length; ++i) all[A.UV.Length + i] = f(B.UV[i]);
    }
    static void boxOf(Vector2d[] p, out double longSide, out double area) { Box2d b = new ContMinBox2(p, 1e-10, QueryNumberType.QT_DOUBLE, false).MinBox; longSide = 2 * Math.Max(b.Extent.x, b.Extent.y); area = 4 * b.Extent.x * b.Extent.y; }
    void logJoin(Chart A, Chart B, List<int> bord, Chart M, string wh, Func<int, double> len, double sq) {
        workCurv(); double sh = 0; foreach (int e in bord) sh += len(e); var set = new HashSet<int>(A.ToWorkT); set.UnionWith(B.ToWorkT); double ar = 0, arS = double.MaxValue; foreach (int t in set) ar += cArea[t]; { double q = 0; foreach (int t in B.ToWorkT) q += cArea[t]; arS = Math.Min(q, ar - q); }
        var inA = new HashSet<int>(A.ToWorkT); var inB = new HashSet<int>(B.ToWorkT); double kn = 0, knMax = 0, kAll = 0, kPos = 0; int nn = 0; var vs = new HashSet<int>(); foreach (int t in set) { Index3i q = work.GetTriangle(t); for (int j = 0; j < 3; ++j) vs.Add(q[j]); }
        foreach (int v in vs) { if (work.IsBoundaryVertex(v)) continue; bool a = false, b = false, o = false; foreach (int t in work.VtxTrianglesItr(v)) { if (inA.Contains(t)) a = true; else if (inB.Contains(t)) b = true; else { o = true; break; } } if (o) continue; double k = workK[v]; kAll += Math.Abs(k); kPos += k; if (a && b) { ++nn; kn += Math.Abs(k); knMax = Math.Max(knMax, Math.Abs(k)); } }
        double miss, worst, L; Vector2d[] all; place(A, B, bord, out miss, out worst, out L, out all); double pl, pa; boxOf(all, out pl, out pa); double la, ba, lb, bb; boxOf(A.UV, out la, out ba); boxOf(B.UV, out lb, out bb); double lm = -1, bm = -1; if (M != null) boxOf(M.UV, out lm, out bm);
        var inv = System.Globalization.CultureInfo.InvariantCulture; Func<double, string> F = x => x.ToString("G5", inv); double ca = A.Info.Distortion == null ? 1 : A.Info.Distortion.MeanConformal, cb = B.Info.Distortion == null ? 1 : B.Info.Distortion.MeanConformal, sa = p99(A), sb = p99(B);
        lock (CT) File.AppendAllText(LOGJ, string.Join("\t", new[] { wh, set.Count.ToString(), F(sh / sq), F(ar / (sq * sq)), F(arS / (sq * sq)), nn.ToString(), F(kn), F(knMax), F(kAll), F(kPos), F(miss / sq), F(worst / sq), F(ca), F(cb), F(sa), F(sb), F(pl / sq), F(pa / sq / sq), F(la / sq), F(ba / sq / sq), F(lb / sq), F(bb / sq / sq), F(lm / sq), F(bm / sq / sq), M == null ? "0" : F(p99(M)), M == null ? "0" : F(M.Info.Distortion.MeanConformal), F(work.TriangleCount) }) + "\n");
    }
    static double VA = env("UVC_VA", 30), VH = env("UVC_VH", 180), VR = env("UVC_VR", 0);
    static double W1 = env("UVC_W1", 0), W2 = env("UVC_W2", 0), HW = env("UVC_HW", 0), BXH = env("UVC_BXH", .2);
    static double EM = env("UVC_EM", 0), EM2 = env("UVC_EM2", 1.2), PF = env("UVC_PF", 0); double areaSum; double sumArea() { if (areaSum > 0) return areaSum; double a = 0; foreach (double x in cArea) a += x; return areaSum = a; }
    static double ATT = env("UVC_ATT", 0);
    // a small piece is laid onto the border of a much larger one, which stays as it is; only the small one is flattened
    Chart attach(Chart A, Chart B, List<int> bord) {
        if (A.ToWorkT.Length < B.ToWorkT.Length) { var x = A; A = B; B = x; } if (B.ToWorkT.Length > ATT * A.ToWorkT.Length) return null;
        var ia = wtIndex(A); var ib = wtIndex(B); var weld = new Dictionary<int, int>(); foreach (int e in bord) { var x = onEdge(A, ia, e); var y = onEdge(B, ib, e); foreach (var q in new[] { (y.a, x.a), (y.b, x.b) }) { int o; if (weld.TryGetValue(q.Item1, out o)) { if (o != q.Item2) return null; } else weld[q.Item1] = q.Item2; } }
        var bu = new Vector2d[B.UV.Length]; if (weld.Count < B.Disc.VertexCount) { var L = new LSCMParameterization(B.Disc) { ScaleToSurfaceArea = false, PinnedVertices = new Dictionary<int, Vector2d>() }; foreach (var q in weld) L.PinnedVertices[q.Key] = A.UV[q.Value]; var r = L.Compute(); if (!r.Succeeded) return null; bu = r.UV; } else foreach (var q in weld) bu[q.Key] = A.UV[q.Value];
        early = c => limits(c) != null; Chart M; try { M = join(A, B, bu, weld); } finally { early = null; } if (M != null) M.Info.Method = "attached"; return M;
    }
    string limits(Chart c) { var q = c.Info.Distortion; if (q == null || !(q.MeanConformal <= CM) || !(q.MeanAreaDistortion <= AM)) return "mean"; if (p99(c) > PX) return "max"; double f0 = 0, b0 = 0; for (int i = 0; i < c.ToWorkT.Length; ++i) { int w = c.ToWorkT[i]; if (!cRigid[w]) continue; f0 += cArea[w]; if (stretch(c, i) > 1.02) b0 += cArea[w]; } return b0 > .02 * f0 ? "bent" : null; }
    // pieces that grew this way are flattened once as a whole at the end, where that is better
    void polish(List<Chart> L, double sq) { System.Threading.Tasks.Parallel.For(0, L.Count, i => { Chart c = L[i]; if (c.Info.Method != "attached") return; var t = new List<int>(c.ToWorkT); t.Sort(); string err; Chart q = flattenHoles(t) ?? flattenDisc(t, out err); if (q == null || !q.Injective || limits(q) != null || q.Info.Distortion.MeanConformal + q.Info.Distortion.MeanAreaDistortion >= c.Info.Distortion.MeanConformal + c.Info.Distortion.MeanAreaDistortion || boxArea(q) > 1.05 * boxArea(c) || seamScore(new List<Chart> { q }) > seamScore(new List<Chart> { c }) * 1.0001) { cnt("polish no"); return; } cnt("polish yes"); L[i] = q; }); }
    static int BATCH = (int)env("UVC_BATCH", 0);
    // several joins are carried out on paper, then each piece that came out is flattened once; one that is refused sends all back, and fewer are tried
    class Plan { public List<Chart> Parts = new List<Chart>(); public double Gain, Sh; }
    void glueBatches(SortedDictionary<int, Chart> act, int[] tc, Dictionary<int, int> lin, Dictionary<(int, int), List<int>> pair, Dictionary<int, HashSet<int>> nbr, SortedSet<(double, int, int)> queue, HashSet<(int, int)> rejBig, ref int next, Func<int, bool> visible, Func<int, double> len, Func<List<int>, double> gain, Func<List<int>, double> gainH, double tol, double sq, double maxSide) {
        Func<int, int> li = i => { int r; return lin.TryGetValue(i, out r) ? r : i; }; int k = 1, good = 0; var plan = new Dictionary<int, Plan>(); var known = new Dictionary<string, (Chart, string)>();
        Func<Chart, Plan, bool, bool> shapeOk = (M, p, count) => { double ls, mn, mx; Vector2d ax; if (measureChartLongSide(M, sq, out ls, out ax, out mn, out mx) && ls > maxSide) { double l0 = 0; foreach (var c in p.Parts) { double l; if (measureChartLongSide(c, sq, out l, out ax, out mn, out mx)) l0 = Math.Max(l0, l); } if (ls > LG * l0) return false; }
            double b = boxArea(M); foreach (var c in p.Parts) b -= boxArea(c); return !(b > BX * p.Gain * sq); };
        while (queue.Count > 0) {
            Dictionary<int, Chart> sAct = null; Dictionary<(int, int), List<int>> sPair = null; Dictionary<int, HashSet<int>> sNbr = null; SortedSet<(double, int, int)> sQ = null; int sNext = 0; Dictionary<int, int> sLin = null; (double, int, int) sTop = (0, 0, 0);
            plan.Clear(); int made = 0; (int, int) lastKey = (0, 0); 
            while (queue.Count > 0 && made < k) {
                var top = queue.Min; queue.Remove(top); int a = top.Item2, b = top.Item3; Chart A, B; if (!act.TryGetValue(a, out A) || !act.TryGetValue(b, out B)) continue; List<int> bord = pair[(a, b)]; Plan pa, pb; plan.TryGetValue(a, out pa); plan.TryGetValue(b, out pb);
                if ((pa == null && (!A.Injective || A.UV == null)) || (pb == null && (!B.Injective || B.UV == null))) continue; Chart M = null; Plan P = null;
                if (pa == null && pb == null) { M = rigid(A, B, bord, tol, visible); if (M != null) { cnt("n_rigid"); if (!shapeOk(M, new Plan { Parts = { A, B }, Gain = gain(bord) }, true)) continue; } }
                if (M == null) {
                    if (rejBig.Contains(lineageKey(li(a), li(b)))) continue;
                    if (made == 0) { sAct = new Dictionary<int, Chart>(act); sPair = new Dictionary<(int, int), List<int>>(pair); sNbr = new Dictionary<int, HashSet<int>>(); foreach (var q in nbr) sNbr[q.Key] = new HashSet<int>(q.Value); sQ = new SortedSet<(double, int, int)>(queue); sNext = next; sLin = new Dictionary<int, int>(lin); sTop = top; }
                    P = new Plan(); foreach (var q in new[] { (A, pa), (B, pb) }) if (q.Item2 == null) P.Parts.Add(q.Item1); else { P.Parts.AddRange(q.Item2.Parts); P.Gain += q.Item2.Gain; P.Sh += q.Item2.Sh; } P.Gain += gain(bord); P.Sh += gainH(bord);
                    var L = new List<int>(A.ToWorkT); L.AddRange(B.ToWorkT); L.Sort(); M = new Chart { ToWorkT = L.ToArray() }; ++made; lastKey = lineageKey(li(a), li(b));
                }
                int id = next++; act.Remove(a); act.Remove(b); plan.Remove(a); plan.Remove(b); act[id] = M; if (P != null) plan[id] = P; lin[id] = A.ToWorkT.Length >= B.ToWorkT.Length ? li(a) : li(b);
                var h = new HashSet<int>(nbr[a]); h.UnionWith(nbr[b]); h.Remove(a); h.Remove(b); nbr[id] = h; pair.Remove((a, b));
                foreach (int o in h) { var L = new List<int>(); List<int> q; if (pair.TryGetValue(lineageKey(a, o), out q)) { L.AddRange(q); pair.Remove(lineageKey(a, o)); } if (pair.TryGetValue(lineageKey(b, o), out q)) { L.AddRange(q); pair.Remove(lineageKey(b, o)); }
                    pair[lineageKey(o, id)] = L; nbr[o].Remove(a); nbr[o].Remove(b); nbr[o].Add(id); double x = gain(L); if (x > 1e-6 * sq) queue.Add((-x, Math.Min(o, id), Math.Max(o, id))); }
                nbr.Remove(a); nbr.Remove(b);
            }
            if (made == 0) break; // only rigid joins were left
            var ids = new List<int>(plan.Keys); ids.Sort(); var got = new Chart[ids.Count]; var why0 = new string[ids.Count]; bool shapeOnly = false; var sB = System.Diagnostics.Stopwatch.StartNew();
            Action<int> go = i => { var P = plan[ids[i]]; string key = string.Join(",", act[ids[i]].ToWorkT) + "|" + P.Parts.Count; (Chart, string) hit; lock (known) if (known.TryGetValue(key, out hit)) { got[i] = hit.Item1; why0[i] = hit.Item2; return; } lastWhy = "ok"; Chart M = refitParts(P.Parts, P.Sh, len); why0[i] = lastWhy; if (M != null && !shapeOk(M, P, true)) { M = null; why0[i] = "shape"; } got[i] = M; lock (known) known[key] = (M, why0[i]); cnt("flattened"); cnt("batch " + why0[i]); };
            if (ids.Count == 1) go(0); else System.Threading.Tasks.Parallel.For(0, ids.Count, go); tick("refit", sB); cnt("batches");
            bool all = true; for (int i = 0; i < got.Length; ++i) { if (got[i] == null) { all = false; shapeOnly |= why0[i] == "shape"; } }
            if (all) { for (int i = 0; i < got.Length; ++i) act[ids[i]] = got[i]; good += made; if (good >= 3 && made >= k) k = Math.Min(BATCH, 2 * k); continue; }
            // back
            act.Clear(); foreach (var q in sAct) act[q.Key] = q.Value; pair.Clear(); foreach (var q in sPair) pair[q.Key] = q.Value; nbr.Clear(); foreach (var q in sNbr) nbr[q.Key] = q.Value; queue.Clear(); queue.UnionWith(sQ); lin.Clear(); foreach (var q in sLin) lin[q.Key] = q.Value; next = sNext;
            if (made == 1) { // this very pair is refused
                if (!shapeOnly) rejBig.Add(lastKey);
            } else queue.Add(sTop);
            good = 0; k = Math.Max(1, made / 2);
        }
    }
    class Ahead { public Chart M; public bool Rigid; public string Why; public double Ms; }
    static int AHEAD = (int)env("UVC_AHEAD", 0) > 0 ? Math.Max(1, Environment.ProcessorCount) : 0;
    List<Chart> glueAll(List<Chart> input, double totalArea) {
        double sq = Math.Sqrt(totalArea), tol = 0.1 * sq / 1024, cosVis = Math.Cos(VA * MathUtil.Deg2Rad);
        double maxSide = 1.0; { double x; var s = Environment.GetEnvironmentVariable("UVC_SIDE"); if (s != null && double.TryParse(s, System.Globalization.NumberStyles.Float, System.Globalization.CultureInfo.InvariantCulture, out x)) maxSide = x; }
        var act = new SortedDictionary<int, Chart>(); var tc = new int[work.MaxTriangleID]; var side = new Dictionary<int, double>(); int next = 0;
        foreach (var c in input) { foreach (int t in c.ToWorkT) tc[t] = next; act[next++] = c; }
        // border edges per pair of charts
        var pair = new Dictionary<(int, int), List<int>>(); var nbr = new Dictionary<int, HashSet<int>>();
        Func<int, bool> visible = e => { Index2i et = work.GetEdgeT(e); return !(cArea[et.a] > 0 && cArea[et.b] > 0 && cN[et.a].Dot(cN[et.b]) < cosVis); };
        Func<int, double> len = e => { Index2i ev = work.GetEdgeV(e); return work.GetVertex(ev.a).Distance(work.GetVertex(ev.b)); };
        foreach (int e in work.EdgeIndices()) { Index2i et = work.GetEdgeT(e); if (et.b < 0) continue; int a = tc[et.a], b = tc[et.b]; if (a == b) continue; var k = lineageKey(a, b); List<int> L; if (!pair.TryGetValue(k, out L)) pair[k] = L = new List<int>(); L.Add(e); }
        foreach (var k in pair.Keys) foreach (var q in new[] { (k.Item1, k.Item2), (k.Item2, k.Item1) }) { HashSet<int> h; if (!nbr.TryGetValue(q.Item1, out h)) nbr[q.Item1] = h = new HashSet<int>(); h.Add(q.Item2); }
        bool alsoHidden = copt("hidden");
        Func<List<int>, double> gain = L => { double s = 0; foreach (int e in L) if (visible(e)) s += len(e); else s += HW * len(e); return s; };
        Func<List<int>, double> gainH = L => { double s = 0; foreach (int e in L) s += len(e); return s; };
        for (int phase = 0; phase < (alsoHidden ? 2 : 1); ++phase) {
            if (phase == 1 && VH < 180) { double cv = Math.Cos(VH * MathUtil.Deg2Rad); visible = e => { Index2i et = work.GetEdgeT(e); return !(cArea[et.a] > 0 && cArea[et.b] > 0 && cN[et.a].Dot(cN[et.b]) < cv); }; } var g = phase == 0 || VH < 180 ? gain : gainH; var queue = new SortedSet<(double, int, int)>();
            foreach (var kv in pair) { double x = g(kv.Value); if (x > 1e-6 * sq) queue.Add((-x, kv.Key.Item1, kv.Key.Item2)); }
            var ahead = new Dictionary<(int, int), Ahead>(); var rejBig = new HashSet<(int, int)>(); var lin = new Dictionary<int, int>();
            Func<int, int> li = i => { int r; return lin.TryGetValue(i, out r) ? r : i; };
            Func<Chart, Chart, List<int>, double> prio = (P, Q, L) => { double x = g(L); if (HW > 0 && phase == 0) x += 0; if ((W1 > 0 || W2 > 0) && P.UV != null && Q.UV != null) { double miss, worst, l0, pl, pa; Vector2d[] all; place(P, Q, L, out miss, out worst, out l0, out all); boxOf(all, out pl, out pa); double grow = Math.Max(0, pa - boxArea(P) - boxArea(Q)); x -= W1 * grow / sq + W2 * miss; } return x; };
            if (W1 > 0 || W2 > 0) { queue.Clear(); foreach (var kv in pair) { double x = g(kv.Value); if (x > 1e-6 * sq) queue.Add((-prio(act[kv.Key.Item1], act[kv.Key.Item2], kv.Value), kv.Key.Item1, kv.Key.Item2)); } }
            if (ORD > 0) { queue.Clear(); foreach (var kv in pair) { double x = g(kv.Value); if (x > 1e-6 * sq) queue.Add((-benefit(act[kv.Key.Item1], act[kv.Key.Item2], gainH(kv.Value)), kv.Key.Item1, kv.Key.Item2)); } }
            if (BATCH > 1 && phase == 0) { glueBatches(act, tc, lin, pair, nbr, queue, rejBig, ref next, visible, len, gain, gainH, tol, sq, maxSide); continue; }
            while (queue.Count > 0) {
                var top = queue.Min; queue.Remove(top); int a = top.Item2, b = top.Item3; Chart A, B; if (!act.TryGetValue(a, out A) || !act.TryGetValue(b, out B)) continue;
                List<int> bord = pair[(a, b)];
                if (!A.Injective || !B.Injective || A.UV == null || B.UV == null) continue;
                Chart M = null; lastRefit = 0; Ahead got = null; lastTried = false;
                if (AHEAD > 0 && phase == 0) {
                    if (!ahead.TryGetValue((a, b), out got)) {
                        // this pair and the next ones in the queue that share no piece with an earlier one are tried at once; each result is used only when its turn comes
                        var todo = new List<(int, int)> { (a, b) }; var busy = new HashSet<int> { a, b }; int look = 0;
                        foreach (var t in queue) { if (todo.Count >= AHEAD || ++look > 16 * AHEAD) break; int x = t.Item2, y = t.Item3; if (!act.ContainsKey(x) || !act.ContainsKey(y)) continue; Ahead h0; if (ahead.TryGetValue((x, y), out h0)) { if (h0.M != null) { busy.Add(x); busy.Add(y); } continue; }
                            if (busy.Contains(x) || busy.Contains(y)) { busy.Add(x); busy.Add(y); continue; } busy.Add(x); busy.Add(y); if (!act[x].Injective || !act[y].Injective || act[x].UV == null || act[y].UV == null) continue; todo.Add((x, y)); }
                        var res = new Ahead[todo.Count]; Action<int> go = k => { var pq = todo[k]; Chart P = act[pq.Item1], Q = act[pq.Item2]; var bd = pair[pq]; var r = new Ahead(); r.M = rigid(P, Q, bd, tol, e => HW > 0 || visible(e)); r.Rigid = r.M != null;
                            if (!r.Rigid && (HW == 0 || bd.Exists(e => visible(e))) && !rejBig.Contains(lineageKey(li(pq.Item1), li(pq.Item2)))) { lastWhy = "ok"; var s1 = System.Diagnostics.Stopwatch.StartNew(); r.M = refit(P, Q, bd, len); r.Why = lastWhy; r.Ms = s1.Elapsed.TotalMilliseconds; } res[k] = r; };
                        var sA = System.Diagnostics.Stopwatch.StartNew(); if (todo.Count == 1) go(0); else System.Threading.Tasks.Parallel.For(0, todo.Count, go); tick("refit", sA); cnt("ahead rounds");
                        for (int k = 0; k < res.Length; ++k) { ahead[todo[k]] = res[k]; cnt("ahead tried"); } got = res[0];
                    }
                    ahead.Remove((a, b)); cnt("ahead used");
                }
                if (got != null) { if (got.Rigid) { M = got.M; cnt("n_rigid"); } }
                else { var s1 = System.Diagnostics.Stopwatch.StartNew(); M = rigid(A, B, bord, tol, e => (phase == 1 && VH >= 180) || HW > 0 || visible(e)); tick("rigid", s1); if (M != null) cnt("n_rigid"); }
                if (M == null && (phase == 0 || VR > 0) && (HW == 0 || bord.Exists(e => visible(e))) && !copt("norefit") && !rejBig.Contains(lineageKey(li(a), li(b)))) {
                    var s1 = System.Diagnostics.Stopwatch.StartNew(); lastWhy = "ok"; lastTried = true; if (got != null) { M = got.M; lastWhy = got.Why; } else { M = refit(A, B, bord, len); tick("refit", s1); tick("refit t " + lastWhy, s1); } cnt("refit n " + lastWhy); cnt(M != null ? "n_refit_ok" : "n_refit_no"); if (M != null) lastRefit = s1.Elapsed.TotalMilliseconds; else lastRefit = 0;
                    if (M == null) rejBig.Add(lineageKey(li(a), li(b)));
                }
                if (LOGJ != null && lastTried) logJoin(A, B, bord, M, lastWhy, len, sq);
                if (M == null) continue;
                double ls, mn, mx; Vector2d ax; if (measureChartLongSide(M, sq, out ls, out ax, out mn, out mx) && ls > maxSide) { double la = 0, lb = 0; measureChartLongSide(A, sq, out la, out ax, out mn, out mx); measureChartLongSide(B, sq, out lb, out ax, out mn, out mx); if (ls > LG * Math.Max(la, lb)) { why("long", gainH(bord)); continue; } }
                if (SHARE > 0 && gainH(bord) < SHARE * Math.Min(perim(A), perim(B))) { why("share", gainH(bord)); continue; }
                if (GAM > 0 && gam(M) > GAM * Math.Max(1, Math.Max(gam(A), gam(B)))) { why("gam", gainH(bord)); continue; }
                if ((phase == 1 ? BXH : BX) < 1e8 && boxArea(M) - boxArea(A) - boxArea(B) > (phase == 1 ? BXH : BX) * g(bord) * sq) { why("box", g(bord)); continue; }
                int id = next++; act.Remove(a); act.Remove(b); act[id] = M; foreach (int t in M.ToWorkT) tc[t] = id; lin[id] = A.ToWorkT.Length >= B.ToWorkT.Length ? li(a) : li(b);
                var h = new HashSet<int>(nbr[a]); h.UnionWith(nbr[b]); h.Remove(a); h.Remove(b); nbr[id] = h; pair.Remove((a, b));
                foreach (int o in h) { var L = new List<int>(); List<int> q; if (pair.TryGetValue(lineageKey(a, o), out q)) { L.AddRange(q); pair.Remove(lineageKey(a, o)); } if (pair.TryGetValue(lineageKey(b, o), out q)) { L.AddRange(q); pair.Remove(lineageKey(b, o)); }
                    pair[lineageKey(o, id)] = L; nbr[o].Remove(a); nbr[o].Remove(b); nbr[o].Add(id); double x = g(L); if (x > 1e-6 * sq) queue.Add((ORD > 0 ? -benefit(act[o], M, gainH(L)) : W1 > 0 || W2 > 0 ? -prio(act[o], M, L) : -x, Math.Min(o, id), Math.Max(o, id))); }
                nbr.Remove(a); nbr.Remove(b);
            }
        }
        var fin = new List<Chart>(act.Values); if (ATT > 0) { var sP = System.Diagnostics.Stopwatch.StartNew(); polish(fin, sq); tick("polish", sP); } return fin;
    }

    // corners of a chart's triangle on a work edge: disc vertex ids of the edge's two work vertices
    static Dictionary<int, int> wtIndex(Chart c) { var d = new Dictionary<int, int>(c.ToWorkT.Length); for (int i = 0; i < c.ToWorkT.Length; ++i) d[c.ToWorkT[i]] = i; return d; }
    Index2i onEdge(Chart c, Dictionary<int, int> ix, int e) {
        Index2i et = work.GetEdgeT(e), ev = work.GetEdgeV(e); int t; if (!ix.TryGetValue(et.a, out t)) t = ix[et.b]; Index3i q = c.Disc.GetTriangle(t); var r = new Index2i(-1, -1);
        for (int j = 0; j < 3; ++j) { if (c.ToWorkV[q[j]] == ev.a) r.a = q[j]; if (c.ToWorkV[q[j]] == ev.b) r.b = q[j]; } return r;
    }
    Chart rigid(Chart A, Chart B, List<int> bord, double tol, Func<int, bool> want) {
        if (A.ToWorkT.Length < B.ToWorkT.Length) { var x = A; A = B; B = x; }
        var ia = wtIndex(A); var ib = wtIndex(B); int n = bord.Count; var ea = new Index2i[n]; var eb = new Index2i[n];
        for (int i = 0; i < n; ++i) { ea[i] = onEdge(A, ia, bord[i]); eb[i] = onEdge(B, ib, bord[i]); }
        // chains: border edges joined at a vertex in both charts
        var par = new int[n]; for (int i = 0; i < n; ++i) par[i] = i; Func<int, int> F = x => { while (par[x] != x) x = par[x] = par[par[x]]; return x; };
        var at = new Dictionary<(int, int), int>();
        for (int i = 0; i < n; ++i) foreach (var k in new[] { (ea[i].a, eb[i].a), (ea[i].b, eb[i].b) }) { int o; if (at.TryGetValue(k, out o)) par[F(i)] = F(o); else at[k] = i; }
        var ch = new Dictionary<int, List<int>>(); for (int i = 0; i < n; ++i) { if (!want(bord[i])) continue; List<int> L; if (!ch.TryGetValue(F(i), out L)) ch[F(i)] = L = new List<int>(); L.Add(i); }
        var chains = new List<(double, List<int>)>(); foreach (var L in ch.Values) { double s = 0; foreach (int i in L) s += A.UV[ea[i].a].Distance(A.UV[ea[i].b]); chains.Add((-s, L)); }
        chains.Sort((p, q) => p.Item1 != q.Item1 ? p.Item1.CompareTo(q.Item1) : p.Item2[0].CompareTo(q.Item2[0]));
        for (int ci = 0; ci < Math.Min(3, chains.Count); ++ci) {
            Vector2d ca = Vector2d.Zero, cb = Vector2d.Zero; double w = 0; foreach (int i in chains[ci].Item2) { double l = A.UV[ea[i].a].Distance(A.UV[ea[i].b]); ca += l * (A.UV[ea[i].a] + A.UV[ea[i].b]); cb += l * (B.UV[eb[i].a] + B.UV[eb[i].b]); w += 2 * l; }
            if (!(w > 0)) continue; ca /= w; cb /= w; double c = 0, s = 0; foreach (int i in chains[ci].Item2) { double l = A.UV[ea[i].a].Distance(A.UV[ea[i].b]); foreach (var pq in new[] { (A.UV[ea[i].a] - ca, B.UV[eb[i].a] - cb), (A.UV[ea[i].b] - ca, B.UV[eb[i].b] - cb) }) { c += l * pq.Item2.Dot(pq.Item1); s += l * pq.Item2.Cross(pq.Item1); } }
            double r = Math.Sqrt(c * c + s * s); if (!(r > 0)) continue; c /= r; s /= r;
            var bu = new Vector2d[B.UV.Length]; for (int v = 0; v < bu.Length; ++v) { Vector2d d = B.UV[v] - cb; bu[v] = new Vector2d(c * d.x - s * d.y, s * d.x + c * d.y) + ca; }
            var weld = new Dictionary<int, int>(); bool bad = false; double got = 0; // B vertex -> A vertex
            for (int i = 0; i < n; ++i) { if (A.UV[ea[i].a].Distance(bu[eb[i].a]) > tol || A.UV[ea[i].b].Distance(bu[eb[i].b]) > tol) continue; int o;
                if ((weld.TryGetValue(eb[i].a, out o) && o != ea[i].a) || (weld.TryGetValue(eb[i].b, out o) && o != ea[i].b)) continue; weld[eb[i].a] = ea[i].a; weld[eb[i].b] = ea[i].b; got += 1; }
            if (bad || got == 0) continue;
            Chart M = join(A, B, bu, weld); if (M != null) return M;
        }
        return null;
    }
    Chart join(Chart A, Chart B, Vector2d[] bu, Dictionary<int, int> weld) {
        var m = new DMesh3(A.Disc, true); if (m.MaxVertexID != A.Disc.VertexCount || m.MaxVertexID != A.ToWorkV.Length || m.MaxTriangleID != A.ToWorkT.Length) { cnt("n_notcompact"); return null; }
        var uv = new List<Vector2d>(A.UV); var wv = new List<int>(A.ToWorkV); var wt = new List<int>(A.ToWorkT); var map = new int[B.Disc.MaxVertexID];
        foreach (int v in B.Disc.VertexIndices()) { int o; if (weld.TryGetValue(v, out o)) map[v] = o; else { map[v] = m.AppendVertex(B.Disc.GetVertex(v)); uv.Add(bu[v]); wv.Add(B.ToWorkV[v]); } }
        foreach (int t in B.Disc.TriangleIndices()) { Index3i q = B.Disc.GetTriangle(t); if (m.AppendTriangle(map[q.a], map[q.b], map[q.c]) < 0) { cnt("n_joinfail"); return null; } wt.Add(B.ToWorkT[t]); }
        var M = new Chart { Disc = m, ToWorkV = wv.ToArray(), ToWorkT = wt.ToArray() }; M.Info.Triangles = wt.Count; var U = uv.ToArray();
        evaluate(M, new ParameterizationResult { UV = U, Distortion = ParameterizationDistortion.Compute(m, U) }, "glued"); return M.Injective ? M : null;
    }
    double cutInside(Chart c, HashSet<int> set, Func<int, double> len) { double s = 0; foreach (int e in c.Disc.BoundaryEdgeIndices()) { Index2i ev = c.Disc.GetEdgeV(e); int w = work.FindEdge(c.ToWorkV[ev.a], c.ToWorkV[ev.b]); if (w < 0) continue; Index2i et = work.GetEdgeT(w); if (et.b >= 0 && set.Contains(et.a) && set.Contains(et.b)) s += .5 * len(w); } return s; }
    // curved pieces flattened together; refused where a flat part is no longer rigid
    Chart refit(Chart A, Chart B, List<int> bord, Func<int, double> len) {
        double sh = 0; foreach (int e in bord) sh += len(e);
        var L = new List<int>(A.ToWorkT); L.AddRange(B.ToWorkT); L.Sort(); string err; Chart M; err = null;
        if (EM > 0) { double miss, worst, l0, pl, pa, la, ba, lb, bb; Vector2d[] all; place(A, B, bord, out miss, out worst, out l0, out all); boxOf(all, out pl, out pa); boxOf(A.UV, out la, out ba); boxOf(B.UV, out lb, out bb); double sqT = Math.Sqrt(sumArea()); if (pa - ba - bb > EM * BX * sh * sqT || (pl > EM2 * sqT && pl > EM2 * LG * Math.Max(la, lb))) { why("outline", sh); return null; } }
        if (ATT > 0) { Chart q = attach(A, B, bord); if (q != null) { cnt("attached"); return q; } cnt("not attached"); }
        if (PF > 0) { Chart q = planar(L); if (q != null && q.Injective && q.Info.WithinLimits && p99(q) <= PF && q.Info.Distortion.MeanConformal <= CM && q.Info.Distortion.MeanAreaDistortion <= AM) { cnt("projected"); double b0 = 0, f0 = 0; for (int k = 0; k < q.ToWorkT.Length; ++k) { int w = q.ToWorkT[k]; if (!cRigid[w]) continue; f0 += cArea[w]; if (stretch(q, k) > 1.02) b0 += cArea[w]; } if (!(b0 > .02 * f0)) return q; } }
        if (AHEAD > 0) { // what refuses the joined map anyway is asked before the exact overlap test
            try {
                early = c => { var q = c.Info.Distortion; return q == null || !(q.MeanConformal <= MaxConformalDistortion) || !(q.MeanAreaDistortion <= MaxAreaDistortion); };
                M = flattenHoles(L); if (M == null) { early = c => { var q = c.Info.Distortion; if (q == null || !(q.MeanConformal <= CM) || !(q.MeanAreaDistortion <= AM)) { why("mean", sh); return true; } if (p99(c) > PX) { why("max", sh); return true; }
                    double f0 = 0, b0 = 0; for (int i = 0; i < c.ToWorkT.Length; ++i) { int w = c.ToWorkT[i]; if (!cRigid[w]) continue; f0 += cArea[w]; if (stretch(c, i) > 1.02) b0 += cArea[w]; } if (b0 > .02 * f0) { why("bent", sh); return true; } return false; };
                    M = flattenDisc(L, out err); }
            } finally { early = null; }
            if (M != null && early0(M)) return null;
        } else M = flattenHoles(L) ?? flattenDisc(L, out err);
        if (M == null || !M.Injective || M.UV == null) { why("overlap", sh); return null; } var d = M.Info.Distortion;
        if (d == null || !(d.MeanConformal <= CM) || !(d.MeanAreaDistortion <= AM)) { why("mean", sh); return null; }
        if (p99(M) > PX) { why("max", sh); return null; }
        var sa = new HashSet<int>(A.ToWorkT); var sb = new HashSet<int>(B.ToWorkT); var sm = new HashSet<int>(L); if (cutInside(M, sm, len) > cutInside(A, sa, len) + cutInside(B, sb, len) + .99 * sh) { why("cut", sh); return null; }
        double fa = 0, bent = 0; for (int i = 0; i < M.ToWorkT.Length; ++i) { int w = M.ToWorkT[i]; if (!cRigid[w]) continue; fa += cArea[w]; if (stretch(M, i) > 1.02) bent += cArea[w]; }
        if (bent > .02 * fa) { why("bent", sh); return null; } return M;
    }
    Chart refitParts(List<Chart> parts, double sh, Func<int, double> len) {
        var L = new List<int>(); foreach (var c in parts) L.AddRange(c.ToWorkT); L.Sort(); string err; Chart M; err = null;
        { // what refuses the joined map anyway is asked before the exact overlap test
            try {
                early = c => { var q = c.Info.Distortion; return q == null || !(q.MeanConformal <= MaxConformalDistortion) || !(q.MeanAreaDistortion <= MaxAreaDistortion); };
                M = flattenHoles(L); if (M == null) { early = c => { var q = c.Info.Distortion; if (q == null || !(q.MeanConformal <= CM) || !(q.MeanAreaDistortion <= AM)) { why("mean", sh); return true; } if (p99(c) > PX) { why("max", sh); return true; }
                    double f0 = 0, b0 = 0; for (int i = 0; i < c.ToWorkT.Length; ++i) { int w = c.ToWorkT[i]; if (!cRigid[w]) continue; f0 += cArea[w]; if (stretch(c, i) > 1.02) b0 += cArea[w]; } if (b0 > .02 * f0) { why("bent", sh); return true; } return false; };
                    M = flattenDisc(L, out err); }
            } finally { early = null; }
            if (M != null && early0(M)) return null;
        }
        if (M == null || !M.Injective || M.UV == null) { why("overlap", sh); return null; } var d = M.Info.Distortion;
        if (d == null || !(d.MeanConformal <= CM) || !(d.MeanAreaDistortion <= AM)) { why("mean", sh); return null; }
        if (p99(M) > PX) { why("max", sh); return null; }
        double cp = 0; foreach (var c in parts) cp += cutInside(c, new HashSet<int>(c.ToWorkT), len); var sm = new HashSet<int>(L); if (cutInside(M, sm, len) > cp + .99 * sh) { why("cut", sh); return null; }
        double fa = 0, bent = 0; for (int i = 0; i < M.ToWorkT.Length; ++i) { int w = M.ToWorkT[i]; if (!cRigid[w]) continue; fa += cArea[w]; if (stretch(M, i) > 1.02) bent += cArea[w]; }
        if (bent > .02 * fa) { why("bent", sh); return null; } return M;
    }
    static double env(string k, double d) { var s = Environment.GetEnvironmentVariable(k); return s == null ? d : double.Parse(s, System.Globalization.CultureInfo.InvariantCulture); }
    static bool FMIN2 = env("UVC_F2", 0) > 0, FREE = env("UVC_FREE", 0) > 0;
    static double SHARE = env("UVC_SHARE", 0), GAM = env("UVC_GAM", 0), ORD = env("UVC_ORD", 0);
    static System.Runtime.CompilerServices.ConditionalWeakTable<Chart, double[]> PM = new System.Runtime.CompilerServices.ConditionalWeakTable<Chart, double[]>();
    static double perim(Chart c) { return PM.GetValue(c, q => { double s = 0; foreach (int e in q.Disc.BoundaryEdgeIndices()) { Index2i ev = q.Disc.GetEdgeV(e); s += q.UV[ev.a].Distance(q.UV[ev.b]); } double a = 0; foreach (int t in q.Disc.TriangleIndices()) { Index3i f = q.Disc.GetTriangle(t); a += .5 * Math.Abs((q.UV[f.b] - q.UV[f.a]).Cross(q.UV[f.c] - q.UV[f.a])); } return new[] { s, a }; })[0]; }
    static double gam(Chart c) { double p = perim(c); double[] d; PM.TryGetValue(c, out d); return d[1] > 0 ? p * p / (4 * Math.PI * d[1]) : 1; }
    static double benefit(Chart a, Chart b, double L) { double p = Math.Min(perim(a), perim(b)); return p > 0 ? Math.Min(1, L / p) : 0; }
    static double BX = env("UVC_BX", .2), LG = env("UVC_LG", 1.1);
    static double boxArea(Chart c) { var p = new List<Vector2d>(); foreach (int v in c.Disc.VertexIndices()) p.Add(c.UV[v]); if (p.Count < 3) return 0; Box2d b = new ContMinBox2(p.ToArray(), 1e-10, QueryNumberType.QT_DOUBLE, false).MinBox; return 4 * b.Extent.x * b.Extent.y; }
    static double CM = env("UVC_CM", 1.05), AM = env("UVC_AM", .1), PX = env("UVC_PX", 1.5), PQ = env("UVC_PQ", 1);
    [ThreadStatic] static string lastWhy; static double lastRefit;
    static void why(string k, double l) { lastWhy = k; cnt("n no " + k); if (k == "long" || k == "box") lock (CT) { double q; CT.TryGetValue("refit t shape", out q); lock (CT) { CT["refit t shape"] = q + lastRefit; } if (lastRefit > 0) { CT.TryGetValue("refit n shape", out q); lock (CT) { CT["refit n shape"] = q + 1; } } } lock (CT) { double d; CT.TryGetValue("no " + k, out d); lock (CT) { CT["no " + k] = d + l; } } }
    // the stretch (either way) that a share 1 - PQ of the piece's surface stays below; PQ = 1: the largest
    double p99(Chart M) {
        var L = new List<(double, double)>(); double A = 0; for (int i = 0; i < M.ToWorkT.Length; ++i) { double a = cArea[M.ToWorkT[i]]; if (!(a > 0)) continue; L.Add((stretch(M, i), a)); A += a; }
        L.Sort((x, y) => x.Item1.CompareTo(y.Item1)); double s = 0; foreach (var q in L) { s += q.Item2; if (s >= PQ * A * (1 - 1e-12)) return q.Item1; } return L.Count > 0 ? L[L.Count - 1].Item1 : 1;
    }
    double stretch(Chart M, int t) {
        Index3i q = M.Disc.GetTriangle(t); Vector3d p0 = M.Disc.GetVertex(q.a), e1 = M.Disc.GetVertex(q.b) - p0, e2 = M.Disc.GetVertex(q.c) - p0; double l = e1.Length; if (!(l > 0)) return 1; Vector3d x = e1 / l; double bx = e2.Dot(x), by = (e2 - bx * x).Length; if (!(by > 0)) return 1;
        Vector2d u1 = M.UV[q.b] - M.UV[q.a], u2 = M.UV[q.c] - M.UV[q.a]; Vector2d c1 = u1 / l, c2 = (u2 - bx * c1) / by; double E = c1.LengthSquared, G = c2.LengthSquared, Fq = c1.Dot(c2), r = Math.Sqrt((E - G) * (E - G) + 4 * Fq * Fq); double hi = Math.Sqrt((E + G + r) / 2), lo = Math.Sqrt(Math.Max(0, (E + G - r) / 2)); return lo > 0 ? Math.Max(hi / lo, Math.Max(hi, 1 / lo)) : 1e9;
    }
}}
