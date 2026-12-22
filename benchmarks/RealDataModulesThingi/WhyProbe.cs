using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;

// Probe #2749 (never merged): why the unconstrained smoothed fill loses volume. Pre-registration: comment 7933058993. All volumes over the cube of the hole diameter
static class WhyProbe
{
    public static double Vol(DMesh3 m) => MeshMeasurements.VolumeArea(m, m.TriangleIndices(), m.GetVertex).x;

    public static DMesh3 Split4(DMesh3 m)
    {
        var r = new DMesh3(); var vm = new Dictionary<int, int>(); var em = new Dictionary<int, int>();
        foreach (int v in m.VertexIndices()) vm[v] = r.AppendVertex(m.GetVertex(v));
        foreach (int e in m.EdgeIndices()) { Index2i ev = m.GetEdgeV(e); em[e] = r.AppendVertex(0.5 * (m.GetVertex(ev.a) + m.GetVertex(ev.b))); }
        foreach (int t in m.TriangleIndices()) {
            Index3i v = m.GetTriangle(t), e = m.GetTriEdges(t);
            int a = vm[v.a], b = vm[v.b], c = vm[v.c], ab = em[e.a], bc = em[e.b], ca = em[e.c];
            r.AppendTriangle(a, ab, ca); r.AppendTriangle(ab, b, bc); r.AppendTriangle(ca, bc, c); r.AppendTriangle(ab, bc, ca);
        }
        return r;
    }

    static double? Change(DMesh3 punched, double v0, double edge, double d3, out DMesh3 filled)
    {
        filled = new DMesh3(punched);
        var loops = new MeshBoundaryLoops(filled).Loops;
        // (procedural sheets have an outer border: the loop of the hole is the one with the smaller box)
        EdgeLoop l = loops.OrderBy(x => x.GetBounds().DiagonalLength).First();
        var f = new SmoothedHoleFill(filled, l) { TargetEdgeLength = edge, VolumeGuard = 0, FallBackToConstrained = false };
        if (!f.Apply()) return null;
        return (Vol(filled) - v0) / d3;
    }

    static (int, int, int) Key(Index3i t) { int a = Math.Min(t.a, Math.Min(t.b, t.c)), c = Math.Max(t.a, Math.Max(t.b, t.c)); return (a, t.a + t.b + t.c - a - c, c); }

    public static void Run(DMesh3 mesh, DMesh3 punched, List<int> removed, double holeDiam, double edge, string key, IDictionary<string, object> row)
    {
        double d3 = holeDiam * holeDiam * holeDiam, v0 = Vol(mesh);
        double? change = Change(punched, v0, edge, d3, out DMesh3 m);
        row[key + "_w_change"] = change;
        if (change != null) {
            // R: the removed patch and every old triangle that was replaced or moved
            var now = new Dictionary<(int, int, int), int>(); foreach (int t in m.TriangleIndices()) now[Key(m.GetTriangle(t))] = t;
            var R = new HashSet<int>(removed);
            foreach (int t in punched.TriangleIndices()) {
                Index3i tv = punched.GetTriangle(t);
                bool same = now.ContainsKey(Key(tv));
                for (int j = 0; j < 3 && same; ++j) same = m.GetVertex(tv[j]) == punched.GetVertex(tv[j]);
                if (!same) R.Add(t);
            }
            row[key + "_w_region_tris"] = R.Count;
            row[key + "_w_region_area_over_diam2"] = R.Sum(t => mesh.GetTriArea(t)) / (holeDiam * holeDiam);
            // sharp edges in it, by length over the hole diameter (convex and concave)
            double convex = 0, concave = 0, turn = 0;
            var seen = new HashSet<int>();
            foreach (int t in R) {
                Index3i te = mesh.GetTriEdges(t);
                for (int j = 0; j < 3; ++j) {
                    if (!seen.Add(te[j])) continue;
                    Index2i et = mesh.GetEdgeT(te[j]); if (et.b < 0) continue;
                    Index2i ev = mesh.GetEdgeV(te[j]);
                    Vector3d na = mesh.GetTriNormal(et.a), nb = mesh.GetTriNormal(et.b);
                    double ang = Vector3d.AngleD(na, nb), len = mesh.GetVertex(ev.a).Distance(mesh.GetVertex(ev.b)) / holeDiam;
                    Index2i ov = mesh.GetEdgeOpposingV(te[j]);
                    bool cvx = (mesh.GetVertex(ov.b) - mesh.GetVertex(ev.a)).Dot(na) < 0;
                    turn += (cvx ? 1 : -1) * ang * Math.PI / 180 * len / 2;
                    if (ang > 30) { if (cvx) convex += len; else concave += len; }
                }
            }
            row[key + "_w_convex_len"] = convex; row[key + "_w_concave_len"] = concave; row[key + "_w_mean_curv"] = turn;
            var cut = new DMesh3(mesh);
            foreach (int t in R) cut.RemoveTriangle(t, true, false);
            try {
                var loops = new MeshBoundaryLoops(cut);
                var ls = loops.Loops.ToList();
                double outer = mesh.IsClosed() ? double.MaxValue : new MeshBoundaryLoops(mesh).Loops.Max(l => l.GetBounds().DiagonalLength);
                row[key + "_w_region_loops"] = ls.Count;
                bool ok = !loops.SawOpenSpans && ls.Count > 0;
                foreach (EdgeLoop l in ls) if (ok && l.GetBounds().DiagonalLength < outer) ok = new MinimalHoleFill(cut, l) { CheckFill = false }.Apply();
                if (ok) row[key + "_w_vregion"] = (Vol(cut) - v0) / d3; else row[key + "_w_vregion_failed"] = true;
            } catch (Exception e) { row[key + "_w_vregion_failed"] = e.GetType().Name; }
        }
        DMesh3 s = Split4(punched);
        row[key + "_w_split4"] = Change(s, v0, edge, d3, out _);
        if (s.TriangleCount < 400000) row[key + "_w_split16"] = Change(Split4(s), v0, edge, d3, out _);
    }

    static double Flat(Vector3d a, Vector3d b, Vector3d c)
    {
        double l = Math.Max(a.Distance(b), Math.Max(b.Distance(c), c.Distance(a)));
        return l > 0 ? (b - a).Cross(c - a).Length / (l * l) : 0;
    }

    // every flat triangle that is left: which edge is the longest one, whose vertex lies on it, and what stands in the way (no coordinates)
    public static List<string> Left(DMesh3 m, int[] fillTris, DMesh3 punched)
    {
        var res = new List<string>(); var fill = new HashSet<int>(fillTris);
        foreach (int t in fillTris.OrderBy(x => x)) {
            Index3i v = m.GetTriangle(t);
            Vector3d[] p = { m.GetVertex(v.a), m.GetVertex(v.b), m.GetVertex(v.c) };
            double f = Flat(p[0], p[1], p[2]); if (f >= 1e-5) continue;
            int j = 0; for (int k = 1; k < 3; ++k) if (p[k].Distance(p[(k + 1) % 3]) > p[j].Distance(p[(j + 1) % 3])) j = k;
            int va = v[j], vc = v[(j + 1) % 3], vb = v[(j + 2) % 3], e = m.GetTriEdge(t, j);
            Index2i et = m.GetEdgeT(e); int o = et.a == t ? et.b : et.a;
            bool inner(int x) => m.VtxTrianglesItr(x).All(fill.Contains);
            double pos = m.GetVertex(va).Distance(m.GetVertex(vb)) / m.GetVertex(va).Distance(m.GetVertex(vc));
            string s = $"f={f:G2} longest={(o >= 0 && fill.Contains(o) ? "fill" : "input")} b={(inner(vb) ? "inner" : "loop")} a={(inner(va) ? "inner" : "loop")} c={(inner(vc) ? "inner" : "loop")} pos={pos:F2} valb={m.GetVtxEdgeCount(vb)}";
            if (o >= 0 && fill.Contains(o)) {
                Index3i ov = m.GetTriangle(o); int vd = ov.a != va && ov.a != vc ? ov.a : ov.b != va && ov.b != vc ? ov.b : ov.c;
                Vector3d a = m.GetVertex(va), b = m.GetVertex(vb), c = m.GetVertex(vc), d = m.GetVertex(vd);
                s += $" fd={Flat(a, c, d):G2} f1={Flat(a, d, b):G2} f2={Flat(d, c, b):G2} d={(inner(vd) ? "inner" : "loop")} bd={(m.FindEdge(vb, vd) >= 0 ? (punched.IsVertex(vb) && punched.IsVertex(vd) && punched.FindEdge(vb, vd) >= 0 ? "input" : "fill") : "free")}";
            } else if (inner(vb)) {
                var nb = m.VtxVerticesItr(vb).Where(x => x != va && x != vc).ToList(); Vector3d q = Vector3d.Zero; foreach (int x in nb) q += m.GetVertex(x) / nb.Count;
                s += $" meanoff={Flat(m.GetVertex(va), m.GetVertex(vc), q):G2} flatsAtB={m.VtxTrianglesItr(vb).Count(x => { Index3i y = m.GetTriangle(x); return Flat(m.GetVertex(y.a), m.GetVertex(y.b), m.GetVertex(y.c)) < 1e-6; })}";
            }
            res.Add(s);
        }
        return res;
    }

    // the same triangles and vertices, id for id and bit for bit
    public static bool Same(DMesh3 a, DMesh3 b)
        => a.TriangleIndices().SequenceEqual(b.TriangleIndices()) && a.VertexIndices().SequenceEqual(b.VertexIndices())
           && a.TriangleIndices().All(t => a.GetTriangle(t) == b.GetTriangle(t)) && a.VertexIndices().All(v => a.GetVertex(v) == b.GetVertex(v));
}

// why an attempt of the inner fill is refused (#2749): counts and angles only, no coordinates
static class RefusalProbe
{
    public static string Reason(DMesh3 m, int[] fill)
    {
        var f = new HashSet<int>(fill.Where(m.IsTriangle)); double seam = 0, input = 0, inner = 0;
        double Ang(int a, int b) => LiepaHoleFill.NormalAngleR(LiepaHoleFill.UnitTriNormal(m, a), LiepaHoleFill.UnitTriNormal(m, b)) * MathUtil.Rad2Deg;
        var old = new HashSet<int>();
        foreach (int t in f) foreach (int n in m.TriTrianglesItr(t)) if (n >= 0) { if (f.Contains(n)) inner = Math.Max(inner, Ang(t, n)); else { seam = Math.Max(seam, Ang(t, n)); old.Add(n); } }
        foreach (int t in old) foreach (int n in m.TriTrianglesItr(t)) if (n >= 0 && !f.Contains(n)) input = Math.Max(input, Ang(t, n));
        int ff = 0, fi = 0, ii = 0;
        foreach (var p in MeshRepairMetrics.SelfIntersectionPairs(m)) { int k = (f.Contains(p.a) ? 1 : 0) + (f.Contains(p.b) ? 1 : 0); if (k == 2) ff++; else if (k == 1) fi++; else ii++; }
        double limit = Math.Min(Math.Max(170, input + 3), 178.5);
        return $"tris={f.Count} seam={seam:F1}/{limit:F1}{(seam > limit ? " FOLD" : "")} inner={inner:F1} fillfill={ff} fillinput={fi} slivers={SmoothedHoleFill.CountSlivers(m, fill)}";
    }

    public static SmoothedHoleFill Fill(DMesh3 punched, double edge, bool constrained, bool start, bool keep, out DMesh3 c, out bool ok, List<string> log)
    {
        c = new DMesh3(punched);
        var fill = new SmoothedHoleFill(c, new MeshBoundaryLoops(c).Loops[0]) { TargetEdgeLength = edge, ConstrainToHoleInterior = constrained, startFromLiepa = start, keepLiepa = keep && start };
        if (log != null) SmoothedHoleFill.ProbeAttempt = (i, n, sound, m, tris) => log.Add($"{(i >= 2 * n ? "liepa kept" : i >= n ? "liepa start " + (i - n) : "fan start " + i)}: {(sound ? "sound" : "refused")} {Reason(m, tris)}");
        try { ok = fill.Apply(); } finally { SmoothedHoleFill.ProbeAttempt = null; }
        return fill;
    }

    public static void Run(DMesh3 mesh, DMesh3 punched, double d3, double edge, string key, IDictionary<string, object> row)
    {
        double v0 = WhyProbe.Vol(mesh);
        foreach (var (name, constrained, start, keep) in new[] { ("inner_old", true, false, false), ("inner_new", true, true, false), ("inner_new_keep", true, true, true), ("default_old", false, false, false), ("default_new", false, true, true) }) {
            var log = new List<string>(); string k = key + "_" + name;
            var sw = System.Diagnostics.Stopwatch.StartNew();
            Fill(punched, edge, constrained, start, keep, out _, out _, null); double ms = sw.Elapsed.TotalMilliseconds;
            var f = Fill(punched, edge, constrained, start, keep, out DMesh3 c, out bool ok, log);
            row[k + "_ok"] = ok; row[k + "_attempts"] = f.AttemptCount; row[k + "_ms"] = ms; row[k + "_log"] = log;
            if (!ok) continue;
            row[k + "_dvol"] = (WhyProbe.Vol(c) - v0) / d3; row[k + "_flat"] = f.FlatTriangleCount; row[k + "_notclean"] = MeshRobustRepair.NotCleanReason(c, true);
            row[k + "_retried"] = f.VolumeGuardRetried; row[k + "_fallback"] = f.ConstrainedFallbackUsed;
        }
    }
}
