// Independent judge: own exact orientation and triangle overlap, own stretch from the Gram matrices. No library geometry code
// (DMesh3 only holds the data).
using System;
using System.Collections.Generic;
using System.Linq;
using System.Numerics;
using g3;

static class Exact {
    static void Dec(double d, out long m, out int e) {
        long b = BitConverter.DoubleToInt64Bits(d); int ex = (int)((b >> 52) & 0x7ff); m = b & 0xfffffffffffffL;
        if (ex == 0) ex = 1; else m |= 1L << 52; e = ex - 1075; if (b < 0) m = -m;
    }
    public static int Orient(Vector2d a, Vector2d b, Vector2d c) {
        double l = (b.x - a.x) * (c.y - a.y), r = (b.y - a.y) * (c.x - a.x), det = l - r;
        double err = 1e-14 * (Math.Abs(l) + Math.Abs(r));
        if (det > err && det > 1e-280) return 1; if (-det > err && det < -1e-280) return -1;
        double[] v = { a.x, a.y, b.x, b.y, c.x, c.y }; var m = new long[6]; var e = new int[6]; int min = int.MaxValue;
        for (int i = 0; i < 6; ++i) { Dec(v[i], out m[i], out e[i]); if (m[i] != 0) min = Math.Min(min, e[i]); }
        var q = new BigInteger[6]; for (int i = 0; i < 6; ++i) q[i] = m[i] == 0 ? 0 : (BigInteger)m[i] << (e[i] - min);
        return ((q[2] - q[0]) * (q[5] - q[1]) - (q[3] - q[1]) * (q[4] - q[0])).Sign;
    }
    static bool Sep(Vector2d p, Vector2d q, Vector2d[] t) => Orient(p, q, t[0]) <= 0 && Orient(p, q, t[1]) <= 0 && Orient(p, q, t[2]) <= 0;
    // a, b counter-clockwise
    public static bool Overlap(Vector2d[] a, Vector2d[] b) {
        for (int i = 0; i < 3; ++i) if (Sep(a[i], a[(i + 1) % 3], b) || Sep(b[i], b[(i + 1) % 3], a)) return false;
        return true;
    }
}
class Layout { public List<(int,int)> Pairs = new(); public List<int> Inverted = new(), Degenerate = new(); public int PairCount;
    public static Layout Of(DMesh3 m, IList<Vector2d> uv, Func<int,int,bool> filter = null, int cap = 100000000) {
        var r = new Layout(); var l = new List<(double x0, double x1, double y0, double y1, int id, Vector2d[] p)>();
        foreach (int t in m.TriangleIndices()) {
            Index3i i = m.GetTriangle(t); var p = new[] { uv[i.a], uv[i.b], uv[i.c] };
            if (p.Any(q => !double.IsFinite(q.x) || !double.IsFinite(q.y))) { r.Degenerate.Add(t); continue; }
            int o = Exact.Orient(p[0], p[1], p[2]);
            if (o == 0) { r.Degenerate.Add(t); continue; }
            if (o < 0) { r.Inverted.Add(t); (p[1], p[2]) = (p[2], p[1]); }
            l.Add((Math.Min(p[0].x, Math.Min(p[1].x, p[2].x)), Math.Max(p[0].x, Math.Max(p[1].x, p[2].x)), Math.Min(p[0].y, Math.Min(p[1].y, p[2].y)), Math.Max(p[0].y, Math.Max(p[1].y, p[2].y)), t, p));
        }
        l.Sort((a, b) => a.x0.CompareTo(b.x0));
        for (int i = 0; i < l.Count; ++i) for (int j = i + 1; j < l.Count && l[j].x0 < l[i].x1; ++j)
            if (l[i].y0 < l[j].y1 && l[j].y0 < l[i].y1 && Exact.Overlap(l[i].p, l[j].p) && (filter == null || filter(l[i].id, l[j].id))) {
                r.PairCount++; if (r.Pairs.Count < cap) r.Pairs.Add((Math.Min(l[i].id, l[j].id), Math.Max(l[i].id, l[j].id))); }
        return r;
    }
}
static class Geo {
    public static double Area3(DMesh3 m, int t) { Index3i i = m.GetTriangle(t); var p = m.GetVertex(i.a); return 0.5 * (m.GetVertex(i.b) - p).Cross(m.GetVertex(i.c) - p).Length; }
    // shape ratio 2A / longest edge squared
    public static double Shape(DMesh3 m, int t) { Index3i i = m.GetTriangle(t); Vector3d a = m.GetVertex(i.a), b = m.GetVertex(i.b), c = m.GetVertex(i.c);
        double L = Math.Max((b - a).LengthSquared, Math.Max((c - a).LengthSquared, (c - b).LengthSquared)); return L > 0 ? 2 * Area3(m, t) / L : 0; }
    public static double ShapeUV(Vector2d a, Vector2d b, Vector2d c) { double L = Math.Max((b - a).LengthSquared, Math.Max((c - a).LengthSquared, (c - b).LengthSquared)); return L > 0 ? (b - a).Cross(c - a) / L : 0; }
    // singular values of the linear map surface triangle -> uv triangle, s2 signed by the uv orientation. The surface
    // triangle is laid in the plane on its longest edge: the Gram form of the trace cancels to zero or below on
    // slivers (shape about 1e-9, the area then NaN or infinite) although the map is fine
    public static (double s1, double s2) Singular(DMesh3 m, int t, IList<Vector2d> uv) {
        Index3i i = m.GetTriangle(t);
        int[] v = { i.a, i.b, i.c };
        int k = 0;
        for (int j = 1; j < 3; ++j)
            if ((m.GetVertex(v[(j + 1) % 3]) - m.GetVertex(v[j])).LengthSquared > (m.GetVertex(v[(k + 1) % 3]) - m.GetVertex(v[k])).LengthSquared)
                k = j;
        int a = v[k], b = v[(k + 1) % 3], c = v[(k + 2) % 3];
        Vector3d e = m.GetVertex(b) - m.GetVertex(a), f = m.GetVertex(c) - m.GetVertex(a);
        Vector2d g = uv[b] - uv[a], h = uv[c] - uv[a];
        double len = e.Length, height = e.Cross(f).Length / len;
        Vector2d du = g / len, dv = (h - g * (f.Dot(e) / e.Dot(e))) / height;
        double tr = du.Dot(du) + dv.Dot(dv), det = g.Cross(h) / (len * height);
        double s1 = Math.Sqrt(0.5 * (tr + Math.Sqrt(Math.Max(0, tr * tr - 4 * det * det))));
        return (s1, s1 > 0 ? det / s1 : 0);
    }
    // area weighted: mean |log(area ratio / chart scale)|, mean conformal, over non-degenerate triangles
    public static (double area, double conf, int n, double minShape) Dist(DMesh3 m, IEnumerable<int> tris, IList<Vector2d> uv) {
        double A = 0, U = 0, ms = double.MaxValue; var l = new List<(double a, double s1, double s2)>();
        foreach (int t in tris) { double sh = Shape(m, t); if (!(sh > 1e-12)) continue; ms = Math.Min(ms, sh); var s = Singular(m, t, uv); double a = Area3(m, t); l.Add((a, s.s1, s.s2)); A += a;
            Index3i i = m.GetTriangle(t); U += 0.5 * (uv[i.b] - uv[i.a]).Cross(uv[i.c] - uv[i.a]); }
        double sc = Math.Abs(U / A), ad = 0, co = 0;
        foreach (var x in l) { double s2 = Math.Abs(x.s2); ad += x.a * Math.Abs(Math.Log(x.s1 * s2 / sc)); co += x.a * (x.s1 / s2); }
        return (ad / A, co / A, l.Count, ms);
    }
}

class UF { int[] p; public UF(int n) { p = new int[n]; for (int i = 0; i < n; ++i) p[i] = i; } public int Find(int x) { while (p[x] != x) x = p[x] = p[p[x]]; return x; } public void Union(int a, int b) { p[Find(a)] = Find(b); } }
