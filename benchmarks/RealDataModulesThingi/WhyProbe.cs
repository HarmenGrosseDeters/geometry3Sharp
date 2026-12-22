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
}
