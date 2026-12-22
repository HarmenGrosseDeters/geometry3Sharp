// The clearance of two disjoint or touching meshes along an axis, in exact fractions (BigInteger): the smallest distance that one can move along -axis until it touches the
// other. Every pair of triangles is a candidate; the smallest clearance of a pair is at a corner over a triangle or at a crossing of two edges seen along the axis.
// Shares no code with the library's collision queries.
using System;
using System.Collections.Generic;
using System.Numerics;
using g3;

readonly struct Frac : IComparable<Frac>
{
    public readonly BigInteger N, D;     // D > 0
    public Frac(BigInteger n, BigInteger d) { if (d.Sign < 0) { n = -n; d = -d; } var g = BigInteger.GreatestCommonDivisor(n, d); N = n / g; D = d / g; }
    public static implicit operator Frac(double x)
    {
        long b = BitConverter.DoubleToInt64Bits(x); int e = (int)((b >> 52) & 2047); long m = b & ((1L << 52) - 1); if (e == 0) e = 1; else m |= 1L << 52; if (b < 0) m = -m; e -= 1075;
        return e >= 0 ? new Frac((BigInteger)m << e, 1) : new Frac(m, BigInteger.One << -e);
    }
    public static Frac operator +(Frac a, Frac b) => new Frac(a.N * b.D + b.N * a.D, a.D * b.D);
    public static Frac operator -(Frac a, Frac b) => new Frac(a.N * b.D - b.N * a.D, a.D * b.D);
    public static Frac operator *(Frac a, Frac b) => new Frac(a.N * b.N, a.D * b.D);
    public static Frac operator /(Frac a, Frac b) => new Frac(a.N * b.D, a.D * b.N);
    public int Sign => N.Sign;
    public int CompareTo(Frac o) => (N * o.D).CompareTo(o.N * D);
    /// <summary> the nearest double (checked against both neighbours exactly) </summary>
    public double Nearest()
    {
        int shift = (int)Math.Max(0, D.GetBitLength() - N.GetBitLength() + 70);
        double x = Math.ScaleB((double)((N << shift) / D), -shift);
        foreach (double y in new[] { Math.BitDecrement(x), Math.BitIncrement(x) }) if (Abs(this - y).CompareTo(Abs(this - x)) < 0) x = y;
        return x;
    }
    static Frac Abs(Frac a) => a.N.Sign < 0 ? new Frac(-a.N, a.D) : a;
}

static class ClearanceOracle
{
    /// <summary> the smallest of (mover - ground) along the axis over all lines that meet both; with <paramref name="aheadOnly"/> only the ground in front (clearance 0 or more) counts. False: no line meets both. </summary>
    public static bool Smallest(DMesh3 mover, DMesh3 ground, int axis, bool aheadOnly, out Frac best)
    {
        double[][] M = Read(mover, axis), G = Read(ground, axis); Frac b = default; bool any = false; double stop = double.MaxValue;
        // Doubles only put the candidates in order; only a clearance confirmed in fractions ends the search. A candidate is left out when its clearance is certainly above the best confirmed one: by its double value where that
        // is accurate (a triangle, or two edges, seen at an angle: Clear below; the error is then far below 1e-3 for coordinates below 1e7 and sizes below 1e3), otherwise by the heights of the two triangles, which hold always.
        var cand = new List<(double low, double[] m, double[] g, int kind, int i, int j)>();
        foreach (var m in M) foreach (var g in G) {
            if (Math.Max(m[9], g[9]) > Math.Min(m[10], g[10]) || Math.Max(m[11], g[11]) > Math.Min(m[12], g[12])) continue;
            double floor = Math.Min(m[2], Math.Min(m[5], m[8])) - Math.Max(g[2], Math.Max(g[5], g[8])), roof = Math.Max(m[2], Math.Max(m[5], m[8])) - Math.Min(g[2], Math.Min(g[5], g[8]));
            if (aheadOnly && roof < -1e-6) continue; floor -= 1e-6;      // (the difference of the heights is rounded)
            for (int i = 0; i < 3; ++i) { Point(m, i, g, floor, true); Point(g, i, m, floor, false); for (int j = 0; j < 3; ++j) Edge(m, i, g, j, floor); }
        }
        cand.Sort((x, y) => x.low.CompareTo(y.low));
        foreach (var c in cand) {
            if (any && c.low > stop) break;
            if (!Exact(c.m, c.g, c.kind, c.i, c.j, out Frac f) || (aheadOnly && f.Sign < 0)) continue;
            if (!any || f.CompareTo(b) < 0) { b = f; any = true; stop = b.Nearest() + 1e-6; }
        }
        best = b; return any;

        void Add(double d, double floor, double[] m, double[] g, int kind, int i, int j) { double low = Math.Max(d - 1e-3, floor); if (aheadOnly && d < -1e-3) return; cand.Add((low, m, g, kind, i, j)); }
        void Point(double[] p, int i, double[] t, double floor, bool pIsMover)
        {
            double u = p[3 * i], v = p[3 * i + 1], e0 = Side(t, 0, 1, u, v), e1 = Side(t, 1, 2, u, v), e2 = Side(t, 2, 0, u, v), s = e0 + e1 + e2, tol = 1e-7; double[] mm = pIsMover ? p : t, gg = pIsMover ? t : p; int kind = pIsMover ? 0 : 1;
            if (!((e0 >= -tol && e1 >= -tol && e2 >= -tol) || (e0 <= tol && e1 <= tol && e2 <= tol))) return;
            if (Math.Abs(s) < Clear) { cand.Add((floor, mm, gg, kind, i, 0)); return; }
            double w = (e1 * t[2] + e2 * t[5] + e0 * t[8]) / s; Add(pIsMover ? p[3 * i + 2] - w : w - p[3 * i + 2], floor, mm, gg, kind, i, 0);
        }
        void Edge(double[] m, int i, double[] g, int j, double floor)
        {
            int i1 = (i + 1) % 3, j1 = (j + 1) % 3;
            double au = m[3 * i], av = m[3 * i + 1], bu = m[3 * i1] - au, bv = m[3 * i1 + 1] - av, cu = g[3 * j] - au, cv = g[3 * j + 1] - av, du = g[3 * j1] - g[3 * j], dv = g[3 * j1 + 1] - g[3 * j + 1];
            if (Math.Max(Math.Min(0, bu), Math.Min(cu, cu + du)) > Math.Min(Math.Max(0, bu), Math.Max(cu, cu + du)) + 1e-6 || Math.Max(Math.Min(0, bv), Math.Min(cv, cv + dv)) > Math.Min(Math.Max(0, bv), Math.Max(cv, cv + dv)) + 1e-6) return;
            double den = bu * dv - bv * du; if (bu == 0 && bv == 0 || du == 0 && dv == 0) return;      // (an edge along the axis: its ends are corners, looked at above)
            if (Math.Abs(den) < Clear) { cand.Add((floor, m, g, 2, i, j)); return; }
            double s = (cu * dv - cv * du) / den, t = (cu * bv - cv * bu) / den; if (s < -1e-6 || s > 1 + 1e-6 || t < -1e-6 || t > 1 + 1e-6) return;
            Add(m[3 * i + 2] + s * (m[3 * i1 + 2] - m[3 * i + 2]) - g[3 * j + 2] - t * (g[3 * j1 + 2] - g[3 * j + 2]), floor, m, g, 2, i, j);
        }
    }
    const double Clear = 1e-2;

    /// <summary> the same answer without any double and without leaving anything out (every corner over every triangle, every crossing of two edges); only for small meshes, to check <see cref="Smallest"/> </summary>
    public static bool SmallestSlow(DMesh3 mover, DMesh3 ground, int axis, bool aheadOnly, out Frac best)
    {
        best = default; bool any = false;
        foreach (var m in Read(mover, axis)) foreach (var g in Read(ground, axis)) for (int kind = 0; kind < 3; ++kind) for (int i = 0; i < 3; ++i) for (int j = 0; j < (kind == 2 ? 3 : 1); ++j)
            if (Exact(m, g, kind, i, j, out Frac f) && !(aheadOnly && f.Sign < 0) && (!any || f.CompareTo(best) < 0)) { best = f; any = true; }
        return any;
    }

    static bool Exact(double[] m, double[] g, int kind, int i, int j, out Frac f)
    {
        f = default;
        if (kind < 2) {
            double[] p = kind == 0 ? m : g, t = kind == 0 ? g : m; Frac u = p[3 * i], v = p[3 * i + 1];
            Frac E(int a, int b) => ((Frac)t[3 * a] - u) * ((Frac)t[3 * b + 1] - v) - ((Frac)t[3 * a + 1] - v) * ((Frac)t[3 * b] - u);
            Frac e0 = E(0, 1), e1 = E(1, 2), e2 = E(2, 0), s = e0 + e1 + e2;
            if (s.Sign == 0 || e0.Sign * s.Sign < 0 || e1.Sign * s.Sign < 0 || e2.Sign * s.Sign < 0) return false;
            Frac w = (e1 * t[2] + e2 * t[5] + e0 * t[8]) / s; f = kind == 0 ? (Frac)p[3 * i + 2] - w : w - p[3 * i + 2]; return true;
        }
        int i1 = (i + 1) % 3, j1 = (j + 1) % 3;
        Frac au = m[3 * i], av = m[3 * i + 1], bu = (Frac)m[3 * i1] - au, bv = (Frac)m[3 * i1 + 1] - av, cu = (Frac)g[3 * j] - au, cv = (Frac)g[3 * j + 1] - av, du = (Frac)g[3 * j1] - g[3 * j], dv = (Frac)g[3 * j1 + 1] - g[3 * j + 1];
        Frac den = bu * dv - bv * du; if (den.Sign == 0) return false;
        Frac q = (cu * dv - cv * du) / den, r = (cu * bv - cv * bu) / den, one = 1.0;
        if (q.Sign < 0 || r.Sign < 0 || q.CompareTo(one) > 0 || r.CompareTo(one) > 0) return false;
        f = (Frac)m[3 * i + 2] + q * ((Frac)m[3 * i1 + 2] - m[3 * i + 2]) - g[3 * j + 2] - r * ((Frac)g[3 * j1 + 2] - g[3 * j + 2]); return true;
    }

    static double Side(double[] t, int a, int b, double u, double v) => (t[3 * a] - u) * (t[3 * b + 1] - v) - (t[3 * a + 1] - v) * (t[3 * b] - u);
    static double[][] Read(DMesh3 m, int axis)
    {
        var r = new List<double[]>();
        foreach (int t in m.TriangleIndices()) {
            var a = new double[13]; a[9] = a[11] = double.MaxValue; a[10] = a[12] = double.MinValue; Index3i tv = m.GetTriangle(t);
            for (int k = 0; k < 3; ++k) { var p = m.GetVertex(tv[k]); double u = axis == 2 ? p.x : p.y, v = axis == 2 ? p.y : p.z; a[3 * k] = u; a[3 * k + 1] = v; a[3 * k + 2] = axis == 2 ? p.z : p.x; a[9] = Math.Min(a[9], u); a[10] = Math.Max(a[10], u); a[11] = Math.Min(a[11], v); a[12] = Math.Max(a[12], v); }
            r.Add(a);
        }
        return r.ToArray();
    }

    /// <summary> the distance of two disjoint meshes in doubles: every corner against every triangle, every edge against every edge </summary>
    public static double Distance(DMesh3 a, DMesh3 b)
    {
        double best = double.MaxValue; var gate = new object();
        var ta = Tri(a); var tb = Tri(b);
        System.Threading.Tasks.Parallel.ForEach(ta, x => {
            double d = double.MaxValue;
            foreach (var y in tb) {
                double gx = Gap(x, y); if (gx * gx > d) continue;
                for (int i = 0; i < 3; ++i) { d = Math.Min(d, PointTri(x[i], y)); d = Math.Min(d, PointTri(y[i], x)); for (int j = 0; j < 3; ++j) d = Math.Min(d, SegSeg(x[i], x[(i + 1) % 3], y[j], y[(j + 1) % 3])); }
            }
            lock (gate) best = Math.Min(best, d);
        });
        return Math.Sqrt(best);
    }
    static List<Vector3d[]> Tri(DMesh3 m) { var r = new List<Vector3d[]>(); foreach (int t in m.TriangleIndices()) { var v = m.GetTriangle(t); r.Add(new[] { m.GetVertex(v.a), m.GetVertex(v.b), m.GetVertex(v.c) }); } return r; }
    static double Gap(Vector3d[] x, Vector3d[] y)
    {
        double g = 0;
        for (int k = 0; k < 3; ++k) { double a0 = Math.Min(x[0][k], Math.Min(x[1][k], x[2][k])), a1 = Math.Max(x[0][k], Math.Max(x[1][k], x[2][k])), b0 = Math.Min(y[0][k], Math.Min(y[1][k], y[2][k])), b1 = Math.Max(y[0][k], Math.Max(y[1][k], y[2][k])); g = Math.Max(g, Math.Max(a0 - b1, b0 - a1)); }
        return g;
    }
    static double PointSeg(Vector3d p, Vector3d a, Vector3d b) { Vector3d d = b - a; double t = Math.Clamp((p - a).Dot(d) / Math.Max(d.LengthSquared, 1e-300), 0, 1); return (a + t * d - p).LengthSquared; }
    static double PointTri(Vector3d p, Vector3d[] t)
    {
        double d = Math.Min(PointSeg(p, t[0], t[1]), Math.Min(PointSeg(p, t[1], t[2]), PointSeg(p, t[2], t[0])));
        Vector3d n = (t[1] - t[0]).Cross(t[2] - t[0]); double l = n.LengthSquared; if (l == 0) return d;
        for (int i = 0; i < 3; ++i) if ((t[(i + 1) % 3] - t[i]).Cross(p - t[i]).Dot(n) < 0) return d;
        double h = (p - t[0]).Dot(n); return Math.Min(d, h * h / l);
    }
    static double SegSeg(Vector3d a, Vector3d b, Vector3d c, Vector3d d)
    {
        double r = Math.Min(Math.Min(PointSeg(a, c, d), PointSeg(b, c, d)), Math.Min(PointSeg(c, a, b), PointSeg(d, a, b)));
        Vector3d u = b - a, v = d - c, w = a - c; double A = u.Dot(u), B = u.Dot(v), C = v.Dot(v), D = u.Dot(w), E = v.Dot(w), den = A * C - B * B; if (den <= 1e-12 * A * C) return r;
        double s = (B * E - C * D) / den, t = (A * E - B * D) / den; if (s <= 0 || s >= 1 || t <= 0 || t >= 1) return r;
        return Math.Min(r, (w + s * u - t * v).LengthSquared);
    }
}
