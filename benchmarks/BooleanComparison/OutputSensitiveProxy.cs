// Timing proxy of an output-sensitive boolean (spike). NOT a correct algorithm: it times the work such a pipeline would do.
//   1. trees of both inputs and the floating-point intersection test (seeds), dilation by `rings` edge rings (the near part)
//   2. near sub-mesh of each input, closed by a centroid fan on every boundary loop (a lid; may intersect the other mesh, so the
//      sub-result is only a timing proxy, and only counted when the sub-boolean succeeds)
//   3. ExactMeshBoolean on the two closed near parts (SafeRounding as given)
//   4. one winding query per far patch (vertex of the patch against the other tree) and the copy of the far triangles into one output mesh
// Reports the times of the steps; the caller compares the sum with the time of the full boolean on the same pair.
using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Linq;
using g3;
using gs;

static class OutputSensitiveProxy
{
    public static Dictionary<string, object> Run(DMesh3 a, DMesh3 b, ExactMeshBoolean.Operations op, bool safe, int rings, int repeat, bool lids = true)
    {
        var res = new Dictionary<string, object> { ["rings"] = rings, ["lids"] = lids };
        try {
            var times = new List<double[]>(); bool anyOk = false; string status = null; Dictionary<string, long> phases = null; object counts = null; int subResult = -1; int subTris = 0, farTris = 0, patches = 0;
            for (int r = 0; r < repeat; ++r) {
                var sw = Stopwatch.StartNew();
                var ta = new DMeshAABBTree3(a, true); var tb = new DMeshAABBTree3(b, true);
                var q = ta.FindAllIntersections(tb);
                var sa = new HashSet<int>(); var sb = new HashSet<int>();
                foreach (var s in q.Segments) { sa.Add(s.t0); sb.Add(s.t1); }
                foreach (var p in q.Points) { sa.Add(p.t0); sb.Add(p.t1); }
                double tSeed = sw.Elapsed.TotalMilliseconds; sw.Restart();
                bool[] nearA = NearStats.NearSet(a, sa, rings), nearB = NearStats.NearSet(b, sb, rings);
                DMesh3 subA = closed_part(a, nearA, lids), subB = closed_part(b, nearB, lids);
                double tPart = sw.Elapsed.TotalMilliseconds; sw.Restart();
                var bool3 = new ExactMeshBoolean(subA, subB, op) { AllowOpenMeshes = true, SafeRounding = safe };
                bool ok = false;
                try { ok = bool3.Compute(); } catch (Exception) { }
                status = bool3.Status.ToString(); phases = new Dictionary<string, long>(bool3.PhaseMilliseconds); counts = bool3.Counts; subResult = ok ? bool3.Result.TriangleCount : -1;
                double tBool = sw.Elapsed.TotalMilliseconds; sw.Restart();
                int pa, pb;
                var outMesh = new DMesh3(ok ? bool3.Result : new DMesh3());
                far_copy(a, nearA, tb, outMesh, out pa);
                far_copy(b, nearB, ta, outMesh, out pb);
                double tFar = sw.Elapsed.TotalMilliseconds;
                times.Add(new[] { tSeed, tPart, tBool, tFar });
                anyOk |= ok; subTris = subA.TriangleCount + subB.TriangleCount; patches = pa + pb;
                farTris = a.TriangleCount + b.TriangleCount - nearA.Count(x => x) - nearB.Count(x => x);
            }
            var med = times.OrderBy(t => t.Sum()).ElementAt(times.Count / 2);
            res["ok"] = anyOk; res["phases_ms"] = phases; res["counts"] = counts; res["subResultTris"] = subResult; res["status"] = status; res["subTris"] = subTris; res["farTris"] = farTris; res["farPatches"] = patches;
            res["ms_seed"] = Math.Round(med[0], 1); res["ms_part"] = Math.Round(med[1], 1);
            res["ms_subboolean"] = Math.Round(med[2], 1); res["ms_far"] = Math.Round(med[3], 1); res["ms_total"] = Math.Round(med.Sum(), 1);
        } catch (Exception e) { res["error"] = e.GetType().Name + ": " + e.Message; }
        return res;
    }

    static DMesh3 closed_part(DMesh3 m, bool[] near, bool lids = true)
    {
        var sub = new DMesh3();
        var map = new Dictionary<int, int>();
        foreach (int t in m.TriangleIndices()) {
            if (near[t] == false) continue;
            Index3i tri = m.GetTriangle(t);
            for (int k = 0; k < 3; ++k)
                if (map.ContainsKey(tri[k]) == false) map[tri[k]] = sub.AppendVertex(m.GetVertex(tri[k]));
            sub.AppendTriangle(map[tri.a], map[tri.b], map[tri.c]);
        }
        if (lids == false) return sub;
        // lids: centroid fan on every boundary loop
        var next = new Dictionary<int, List<int>>();
        foreach (int e in sub.BoundaryEdgeIndices()) {
            Index2i ab = sub.GetOrientedBoundaryEdgeV(e);
            if (next.TryGetValue(ab.a, out var l) == false) next[ab.a] = l = new List<int>();
            l.Add(ab.b);
        }
        var seen = new HashSet<int>();
        foreach (int start in next.Keys.ToList()) {
            if (seen.Contains(start)) continue;
            var loop = new List<int>(); int v = start;
            while (seen.Contains(v) == false && next.TryGetValue(v, out var outs)) {
                seen.Add(v); loop.Add(v); v = outs[0];
            }
            if (loop.Count < 3) continue;
            Vector3d c = Vector3d.Zero;
            foreach (int x in loop) c += sub.GetVertex(x);
            c /= loop.Count;
            int cv = sub.AppendVertex(c);
            for (int i = 0; i < loop.Count; ++i)
                sub.AppendTriangle(loop[(i + 1) % loop.Count], loop[i], cv);   // reversed boundary edge closes the part
        }
        return sub;
    }

    // one winding query per far patch and the copy of its triangles (kept or dropped by the query; the copy is timed regardless)
    static void far_copy(DMesh3 m, bool[] near, DMeshAABBTree3 other, DMesh3 outMesh, out int patches)
    {
        patches = 0;
        var seen = new bool[m.MaxTriangleID];
        var map = new Dictionary<int, int>();
        var stack = new Stack<int>();
        foreach (int t0 in m.TriangleIndices()) {
            if (near[t0] || seen[t0]) continue;
            ++patches; seen[t0] = true; stack.Push(t0);
            bool inside = other.IsInside(m.GetVertex(m.GetTriangle(t0).a));
            while (stack.Count > 0) {
                int c = stack.Pop();
                if (inside == false) {
                    Index3i tri = m.GetTriangle(c);
                    for (int k = 0; k < 3; ++k)
                        if (map.ContainsKey(tri[k]) == false) map[tri[k]] = outMesh.AppendVertex(m.GetVertex(tri[k]));
                    outMesh.AppendTriangle(map[tri.a], map[tri.b], map[tri.c]);
                }
                Index3i nb = m.GetTriNeighbourTris(c);
                for (int k = 0; k < 3; ++k) {
                    int n = nb[k];
                    if (n >= 0 && near[n] == false && seen[n] == false) { seen[n] = true; stack.Push(n); }
                }
            }
        }
    }
}
