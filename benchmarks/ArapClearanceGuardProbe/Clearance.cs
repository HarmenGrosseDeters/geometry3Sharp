using System;
using System.Collections.Generic;
using System.Diagnostics;
using g3;

// The displacement lemma of docs/internal/research/INTERSECTION_FREE_DEFORMATION_2026-12: if every vertex x moves by at most
// b_x = gamma * min(d_s over the stencils s containing x), gamma < 1/2, no two non-adjacent features meet.
// Stencils: vertex y against triangle (a,b,c) with y not near a, b, c; edge (a,b) against edge (c,d) with c, d not near a, b.
// "near" = within `hops` edges (hops = 0: only the shared vertex itself, the scope of MeshSweepCollision's self sweep).
sealed class Bounds
{
    public double[] B;
    public Vector3d[] Ref;
    public double Seconds, VfSeconds, EeSeconds;
    public long VfPairs, EePairs;
}

static class Clearance
{
    public static HashSet<int>[] NearSets(int n, int[] tri, int hops)
    {
        var adj = new List<int>[n];
        for (int i = 0; i < n; ++i) adj[i] = new List<int>();
        for (int t = 0; t < tri.Length; t += 3)
            for (int k = 0; k < 3; ++k) { int a = tri[t + k], b = tri[t + (k + 1) % 3]; adj[a].Add(b); adj[b].Add(a); }
        var near = new HashSet<int>[n];
        for (int v = 0; v < n; ++v) {
            var set = new HashSet<int> { v }; var frontier = new List<int> { v };
            for (int h = 0; h < hops; ++h) {
                var next = new List<int>();
                foreach (int u in frontier) foreach (int w in adj[u]) if (set.Add(w)) next.Add(w);
                frontier = next;
            }
            near[v] = set;
        }
        return near;
    }

    static long Key(int ix, int iy, int iz) { return ((long)(ix + (1 << 20)) << 42) ^ ((long)(iy + (1 << 20)) << 21) ^ (long)(iz + (1 << 20)); }

    public static double SegSegDistSq(Vector3d p1, Vector3d q1, Vector3d p2, Vector3d q2, out Vector3d c1, out Vector3d c2)
    {
        // C. Ericson, Real-Time Collision Detection, 5.1.9 (closest points of two segments)
        Vector3d d1 = q1 - p1, d2 = q2 - p2, r = p1 - p2;
        double a = d1.Dot(d1), e = d2.Dot(d2), f = d2.Dot(r), s, t;
        const double eps = 1e-300;
        if (a <= eps && e <= eps) { c1 = p1; c2 = p2; return r.Dot(r); }
        if (a <= eps) { s = 0; t = Math.Min(1, Math.Max(0, f / e)); }
        else {
            double c = d1.Dot(r);
            if (e <= eps) { t = 0; s = Math.Min(1, Math.Max(0, -c / a)); }
            else {
                double b = d1.Dot(d2), denom = a * e - b * b;
                s = denom > 0 ? Math.Min(1, Math.Max(0, (b * f - c * e) / denom)) : 0;
                t = (b * s + f) / e;
                if (t < 0) { t = 0; s = Math.Min(1, Math.Max(0, -c / a)); }
                else if (t > 1) { t = 1; s = Math.Min(1, Math.Max(0, (b - c) / a)); }
            }
        }
        c1 = p1 + d1 * s; c2 = p2 + d2 * t;
        return (c1 - c2).Dot(c1 - c2);
    }

    public static Bounds Compute(Vector3d[] pos, int[] tri, HashSet<int>[] near, double gamma, double radiusEdges)
    {
        var sw = Stopwatch.StartNew();
        int n = pos.Length, nt = tri.Length / 3;
        var c = new double[n];
        for (int i = 0; i < n; ++i) c[i] = double.PositiveInfinity;
        // edges
        var edgeSet = new HashSet<long>(); var ea = new List<int>(); var eb = new List<int>();
        for (int t = 0; t < tri.Length; t += 3)
            for (int k = 0; k < 3; ++k) {
                int a = tri[t + k], b = tri[t + (k + 1) % 3]; if (a > b) { int x = a; a = b; b = x; }
                if (edgeSet.Add(((long)a << 32) | (uint)b)) { ea.Add(a); eb.Add(b); }
            }
        double meanEdge = 0;
        for (int e = 0; e < ea.Count; ++e) meanEdge += (pos[ea[e]] - pos[eb[e]]).Length;
        meanEdge /= Math.Max(1, ea.Count);
        double r = radiusEdges * meanEdge, cap = gamma * r;   // stencils farther than r cannot lower a bound below gamma * r: sound
        for (int i = 0; i < n; ++i) c[i] = r;
        double cs = Math.Max(r, 2 * meanEdge);
        // point grid
        var pgrid = new Dictionary<long, List<int>>();
        for (int v = 0; v < n; ++v) {
            long k = Key((int)Math.Floor(pos[v].x / cs), (int)Math.Floor(pos[v].y / cs), (int)Math.Floor(pos[v].z / cs));
            List<int> l; if (!pgrid.TryGetValue(k, out l)) pgrid[k] = l = new List<int>(); l.Add(v);
        }
        var bd = new Bounds { Ref = (Vector3d[])pos.Clone() }; var swVf = Stopwatch.StartNew();
        for (int t = 0; t < nt; ++t) {
            int a = tri[3 * t], b = tri[3 * t + 1], cc = tri[3 * t + 2];
            Vector3d pa = pos[a], pb = pos[b], pc = pos[cc];
            double minx = Math.Min(pa.x, Math.Min(pb.x, pc.x)) - r, maxx = Math.Max(pa.x, Math.Max(pb.x, pc.x)) + r;
            double miny = Math.Min(pa.y, Math.Min(pb.y, pc.y)) - r, maxy = Math.Max(pa.y, Math.Max(pb.y, pc.y)) + r;
            double minz = Math.Min(pa.z, Math.Min(pb.z, pc.z)) - r, maxz = Math.Max(pa.z, Math.Max(pb.z, pc.z)) + r;
            var tr = new Triangle3d(pa, pb, pc);
            double tminx = minx + r, tmaxx = maxx - r, tminy = miny + r, tmaxy = maxy - r, tminz = minz + r, tmaxz = maxz - r;
            for (int ix = (int)Math.Floor(minx / cs); ix <= (int)Math.Floor(maxx / cs); ++ix)
            for (int iy = (int)Math.Floor(miny / cs); iy <= (int)Math.Floor(maxy / cs); ++iy)
            for (int iz = (int)Math.Floor(minz / cs); iz <= (int)Math.Floor(maxz / cs); ++iz) {
                List<int> l; if (!pgrid.TryGetValue(Key(ix, iy, iz), out l)) continue;
                foreach (int y in l) {
                    Vector3d p = pos[y];
                    if (p.x < minx || p.x > maxx || p.y < miny || p.y > maxy || p.z < minz || p.z > maxz) continue;
                    if (near == null ? (y == a || y == b || y == cc) : (near[a].Contains(y) || near[b].Contains(y) || near[cc].Contains(y))) continue;
                    double lim = Math.Max(Math.Max(c[y], c[a]), Math.Max(c[b], c[cc]));
                    double gx = Math.Max(0, Math.Max(tminx - p.x, p.x - tmaxx)), gy = Math.Max(0, Math.Max(tminy - p.y, p.y - tmaxy)), gz = Math.Max(0, Math.Max(tminz - p.z, p.z - tmaxz));
                    if (gx * gx + gy * gy + gz * gz >= lim * lim) continue;   // the box already lies farther than every bound it could lower
                    ++bd.VfPairs;
                    Vector3d q, bc; double d = Math.Sqrt(DistPoint3Triangle3.DistanceSqr(ref p, ref tr, out q, out bc));
                    if (d < c[y]) c[y] = d; if (d < c[a]) c[a] = d; if (d < c[b]) c[b] = d; if (d < c[cc]) c[cc] = d;
                }
            }
        }
        bd.VfSeconds = swVf.Elapsed.TotalSeconds; var swEe = Stopwatch.StartNew();
        // edge grid
        var egrid = new Dictionary<long, List<int>>(); double h = r / 2;
        for (int e = 0; e < ea.Count; ++e) {
            Vector3d p = pos[ea[e]], q = pos[eb[e]];
            for (int ix = (int)Math.Floor((Math.Min(p.x, q.x) - h) / cs); ix <= (int)Math.Floor((Math.Max(p.x, q.x) + h) / cs); ++ix)
            for (int iy = (int)Math.Floor((Math.Min(p.y, q.y) - h) / cs); iy <= (int)Math.Floor((Math.Max(p.y, q.y) + h) / cs); ++iy)
            for (int iz = (int)Math.Floor((Math.Min(p.z, q.z) - h) / cs); iz <= (int)Math.Floor((Math.Max(p.z, q.z) + h) / cs); ++iz) {
                long k = Key(ix, iy, iz); List<int> l; if (!egrid.TryGetValue(k, out l)) egrid[k] = l = new List<int>(); l.Add(e);
            }
        }
        var stamp = new int[ea.Count]; for (int i = 0; i < stamp.Length; ++i) stamp[i] = -1;
        for (int e = 0; e < ea.Count; ++e) {
            int a = ea[e], b = eb[e]; Vector3d p = pos[a], q = pos[b];
            for (int ix = (int)Math.Floor((Math.Min(p.x, q.x) - h) / cs); ix <= (int)Math.Floor((Math.Max(p.x, q.x) + h) / cs); ++ix)
            for (int iy = (int)Math.Floor((Math.Min(p.y, q.y) - h) / cs); iy <= (int)Math.Floor((Math.Max(p.y, q.y) + h) / cs); ++iy)
            for (int iz = (int)Math.Floor((Math.Min(p.z, q.z) - h) / cs); iz <= (int)Math.Floor((Math.Max(p.z, q.z) + h) / cs); ++iz) {
                List<int> l; if (!egrid.TryGetValue(Key(ix, iy, iz), out l)) continue;
                foreach (int f in l) {
                    if (f <= e || stamp[f] == e) continue; stamp[f] = e;
                    int cI = ea[f], dI = eb[f];
                    if (near == null ? (a == cI || a == dI || b == cI || b == dI) : (near[a].Contains(cI) || near[a].Contains(dI) || near[b].Contains(cI) || near[b].Contains(dI))) continue;
                    double lim = Math.Max(Math.Max(c[a], c[b]), Math.Max(c[cI], c[dI]));
                    Vector3d pc = pos[cI], pd = pos[dI];
                    double gx = Math.Max(0, Math.Max(Math.Min(p.x, q.x) - Math.Max(pc.x, pd.x), Math.Min(pc.x, pd.x) - Math.Max(p.x, q.x)));
                    double gy = Math.Max(0, Math.Max(Math.Min(p.y, q.y) - Math.Max(pc.y, pd.y), Math.Min(pc.y, pd.y) - Math.Max(p.y, q.y)));
                    double gz = Math.Max(0, Math.Max(Math.Min(p.z, q.z) - Math.Max(pc.z, pd.z), Math.Min(pc.z, pd.z) - Math.Max(p.z, q.z)));
                    if (gx * gx + gy * gy + gz * gz >= lim * lim) continue;
                    ++bd.EePairs;
                    Vector3d c1, c2; double d = Math.Sqrt(SegSegDistSq(p, q, pc, pd, out c1, out c2));
                    if (d < c[a]) c[a] = d; if (d < c[b]) c[b] = d; if (d < c[cI]) c[cI] = d; if (d < c[dI]) c[dI] = d;
                }
            }
        }
        bd.EeSeconds = swEe.Elapsed.TotalSeconds;
        double diag = 0; { var lo = pos[0]; var hi = pos[0]; foreach (var p in pos) { lo = new Vector3d(Math.Min(lo.x, p.x), Math.Min(lo.y, p.y), Math.Min(lo.z, p.z)); hi = new Vector3d(Math.Max(hi.x, p.x), Math.Max(hi.y, p.y), Math.Max(hi.z, p.z)); } diag = (hi - lo).Length; }
        bd.B = new double[n];
        for (int i = 0; i < n; ++i) bd.B[i] = c[i] < 1e-12 * diag ? 0 : Math.Min(cap, gamma * c[i]);
        bd.Seconds = sw.Elapsed.TotalSeconds;
        return bd;
    }

    /// <summary> every vertex within its bound of the reference (with a relative margin of 1e-9) </summary>
    public static bool Within(Vector3d[] x, Bounds bd, out int exhausted)
    {
        exhausted = 0;
        for (int i = 0; i < x.Length; ++i) {
            double lim = bd.B[i] * (1 - 1e-9);
            if ((x[i] - bd.Ref[i]).LengthSquared > lim * lim) ++exhausted;
        }
        return exhausted == 0;
    }
}
