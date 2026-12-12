// Output-sensitivity upper bound of a pair (spike "output-sensitive exact boolean"): how many triangles lie near the
// other mesh's surface. Triangles that truly intersect a triangle of the other mesh (floating-point test, coplanar
// contacts not counted) are dilated by k rings of edge neighbours; the fraction of all triangles inside the dilation is
// the share a pipeline that treats only the neighbourhood of the intersection curve would have to process, and the
// far remainder splits into connected patches (each needs one inside/outside decision). Statistics only, no geometry.
using System;
using System.Collections.Generic;
using g3;

static class NearStats
{
    public static Dictionary<string, object> Compute(DMesh3 a, DMesh3 b)
    {
        var res = new Dictionary<string, object> { ["trisA"] = a.TriangleCount, ["trisB"] = b.TriangleCount };
        try {
            var ta = new DMeshAABBTree3(a, true);
            var tb = new DMeshAABBTree3(b, true);
            var q = ta.FindAllIntersections(tb);
            var sa = new HashSet<int>(); var sb = new HashSet<int>();
            foreach (var s in q.Segments) { sa.Add(s.t0); sb.Add(s.t1); }
            foreach (var p in q.Points) { sa.Add(p.t0); sb.Add(p.t1); }
            res["hitA"] = sa.Count; res["hitB"] = sb.Count;
            foreach (int rings in new[] { 1, 3, 10 }) {
                int na, pa, nb, pb;
                dilate(a, sa, rings, out na, out pa);
                dilate(b, sb, rings, out nb, out pb);
                res["rings" + rings] = new Dictionary<string, object> {
                    ["nearA"] = na, ["nearB"] = nb, ["farPatchesA"] = pa, ["farPatchesB"] = pb,
                    ["nearFrac"] = Math.Round((na + nb) / (double)(a.TriangleCount + b.TriangleCount), 4) };
            }
        } catch (Exception e) { res["error"] = e.GetType().Name; }
        return res;
    }

    public static bool[] NearSet(DMesh3 m, HashSet<int> seed, int rings)
    {
        var inNear = new bool[m.MaxTriangleID];
        var frontier = new List<int>();
        foreach (int t in seed) { inNear[t] = true; frontier.Add(t); }
        for (int r = 0; r < rings; ++r) {
            var next = new List<int>();
            foreach (int t in frontier) {
                Index3i nb = m.GetTriNeighbourTris(t);
                for (int k = 0; k < 3; ++k) {
                    int n = nb[k];
                    if (n >= 0 && inNear[n] == false) { inNear[n] = true; next.Add(n); }
                }
            }
            frontier = next;
        }
        return inNear;
    }

    static void dilate(DMesh3 m, HashSet<int> seed, int rings, out int near, out int farPatches)
    {
        int max = m.MaxTriangleID;
        var inNear = new bool[max];
        var frontier = new List<int>();
        foreach (int t in seed) { inNear[t] = true; frontier.Add(t); }
        for (int r = 0; r < rings; ++r) {
            var next = new List<int>();
            foreach (int t in frontier) {
                Index3i nb = m.GetTriNeighbourTris(t);
                for (int k = 0; k < 3; ++k) {
                    int n = nb[k];
                    if (n >= 0 && inNear[n] == false) { inNear[n] = true; next.Add(n); }
                }
            }
            frontier = next;
        }
        near = 0; farPatches = 0;
        var seen = new bool[max];
        var stack = new Stack<int>();
        foreach (int t in m.TriangleIndices()) {
            if (inNear[t]) { ++near; continue; }
            if (seen[t]) continue;
            ++farPatches; seen[t] = true; stack.Push(t);
            while (stack.Count > 0) {
                int c = stack.Pop();
                Index3i nb = m.GetTriNeighbourTris(c);
                for (int k = 0; k < 3; ++k) {
                    int n = nb[k];
                    if (n >= 0 && inNear[n] == false && seen[n] == false) { seen[n] = true; stack.Push(n); }
                }
            }
        }
    }
}
