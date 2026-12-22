// Independent oracle of the lignite feature probes (#3204): lines parallel to an axis, in plain doubles, without any library query.
// The expected solid is given as "base solid, united with or cut by convex point sets"; the line crosses a convex set in the interval between its lower and
// upper envelope, found by trying every point, pair and triple of points. The result mesh is crossed triangle by triangle. No tree, no predicate, no boolean.
using System;
using System.Collections.Generic;
using System.Linq;
using g3;

static class ColumnOracle
{
    public sealed class Outcome
    {
        public int Columns, Bad;            // Bad: columns whose intervals differ by more than Tol
        public double WorstM;               // largest difference of an interval end (or a missing / extra interval's length)
        public string WorstAt = "";
        public double ColumnVolume;         // expected measure along the lines, per line (a check that the lines hit something)
        public int Unbalanced;              // lines on which the crossings of the result do not close
        public bool Right => Bad == 0 && Unbalanced == 0 && ColumnVolume > 0;
    }

    // axis 0, 1, 2: the line runs along x, y or z; (u, v) are the other two coordinates in cyclic order
    static (double u, double v, double w) Split(Vector3d p, int axis) => axis == 2 ? (p.x, p.y, p.z) : axis == 0 ? (p.y, p.z, p.x) : (p.z, p.x, p.y);

    sealed class Tris
    {
        public readonly double[] A;          // 9 per triangle: u, v, w of the corners
        readonly List<int>[] _bins; readonly double _u0, _v0, _su, _sv; readonly int _n;
        public Tris(DMesh3 m, int axis, Vector3d origin)
        {
            var a = new List<double>();
            double u0 = double.MaxValue, v0 = double.MaxValue, u1 = double.MinValue, v1 = double.MinValue;
            foreach (int t in m.TriangleIndices()) {
                Index3i tv = m.GetTriangle(t);
                for (int k = 0; k < 3; ++k) {
                    var (u, v, w) = Split(m.GetVertex(tv[k]) - origin, axis);
                    a.Add(u); a.Add(v); a.Add(w);
                    u0 = Math.Min(u0, u); u1 = Math.Max(u1, u); v0 = Math.Min(v0, v); v1 = Math.Max(v1, v);
                }
            }
            A = a.ToArray(); _n = Math.Max(1, (int)Math.Sqrt(A.Length / 9.0)); _u0 = u0; _v0 = v0;
            _su = Math.Max((u1 - u0) / _n, 1e-12); _sv = Math.Max((v1 - v0) / _n, 1e-12);
            _bins = new List<int>[_n * _n];
            for (int t = 0; t * 9 < A.Length; ++t) {
                int o = 9 * t;
                int i0 = Bin((Math.Min(A[o], Math.Min(A[o + 3], A[o + 6])) - _u0) / _su), i1 = Bin((Math.Max(A[o], Math.Max(A[o + 3], A[o + 6])) - _u0) / _su);
                int j0 = Bin((Math.Min(A[o + 1], Math.Min(A[o + 4], A[o + 7])) - _v0) / _sv), j1 = Bin((Math.Max(A[o + 1], Math.Max(A[o + 4], A[o + 7])) - _v0) / _sv);
                for (int j = j0; j <= j1; ++j) for (int i = i0; i <= i1; ++i) (_bins[i + j * _n] ??= new List<int>()).Add(t);
            }
        }
        int Bin(double x) => Math.Clamp((int)Math.Floor(x), 0, _n - 1);
        /// <summary> the parts of the line with winding number above 0 </summary>
        public List<(double lo, double hi)> Cross(double u, double v, out bool balanced)
        {
            var hits = new List<(double w, int s)>();
            var bin = _bins[Bin((u - _u0) / _su) + Bin((v - _v0) / _sv) * _n];
            if (bin != null) foreach (int t in bin) {
                int o = 9 * t;
                double au = A[o] - u, av = A[o + 1] - v, bu = A[o + 3] - u, bv = A[o + 4] - v, cu = A[o + 6] - u, cv = A[o + 7] - v;
                double ab = au * bv - av * bu, bc = bu * cv - bv * cu, ca = cu * av - cv * au;
                bool pos = ab > 0 && bc > 0 && ca > 0, neg = ab < 0 && bc < 0 && ca < 0;
                if (!pos && !neg) continue;
                double s = ab + bc + ca;
                hits.Add(((bc * A[o + 2] + ca * A[o + 5] + ab * A[o + 8]) / s, pos ? -1 : +1));     // facing up = leaving the solid
            }
            hits.Sort((x, y) => x.w.CompareTo(y.w));
            var res = new List<(double, double)>(); int wn = 0; double start = 0;
            foreach (var (w, s) in hits) { int was = wn; wn += s; if (was <= 0 && wn > 0) start = w; if (was > 0 && wn <= 0) res.Add((start, w)); }
            balanced = wn == 0;
            return res;
        }
    }

    /// <summary> is a point inside a closed mesh (winding number above 0), by a vertical line 2e-7 m beside it, so that it does not run along the grid lines of the meshes </summary>
    public sealed class Inside
    {
        readonly Tris _t; readonly Vector3d _c;
        public Inside(DMesh3 m) { if (m.TriangleCount > 0) { _c = m.GetBounds().Center; _t = new Tris(m, 2, _c); } }
        public bool At(Vector3d p, out bool balanced) { balanced = true; if (_t == null) return false; p -= _c; foreach (var (lo, hi) in _t.Cross(p.x + 1.37e-7, p.y + 0.83e-7, out balanced)) if (lo < p.z && p.z < hi) return true; return false; }
    }

    sealed class Hull
    {
        readonly double[] _u, _v, _w; public readonly double U0, U1, V0, V1;
        public Hull(Vector3d[] pts, int axis, Vector3d origin)
        {
            var q = pts.Select(p => Split(p - origin, axis)).Distinct().ToArray();
            _u = q.Select(p => p.u).ToArray(); _v = q.Select(p => p.v).ToArray(); _w = q.Select(p => p.w).ToArray();
            U0 = _u.Min(); U1 = _u.Max(); V0 = _v.Min(); V1 = _v.Max();
        }
        public bool Interval(double u, double v, out double lo, out double hi)
        {
            lo = double.MaxValue; hi = double.MinValue;
            if (u <= U0 || u >= U1 || v <= V0 || v >= V1) return false;
            int n = _u.Length;
            for (int i = 0; i < n; ++i) for (int j = i + 1; j < n; ++j) {
                double au = _u[i] - u, av = _v[i] - v, bu = _u[j] - u, bv = _v[j] - v, ab = au * bv - av * bu;
                for (int k = j + 1; k < n; ++k) {
                    double cu = _u[k] - u, cv = _v[k] - v, bc = bu * cv - bv * cu, ca = cu * av - cv * au;
                    if (!((ab >= 0 && bc >= 0 && ca >= 0) || (ab <= 0 && bc <= 0 && ca <= 0))) continue;
                    double s = ab + bc + ca, l1 = Math.Max(U1 - U0, V1 - V0);
                    if (Math.Abs(s) < 1e-9 * l1 * l1) continue;      // points (nearly) on one line seen along the axis: no usable height
                    double w = (bc * _w[i] + ca * _w[j] + ab * _w[k]) / s;
                    if (w < lo) lo = w; if (w > hi) hi = w;
                }
            }
            return hi > lo;
        }
    }

    static List<(double lo, double hi)> Union(List<(double lo, double hi)> a, double join)
    {
        a.Sort(); var r = new List<(double lo, double hi)>();
        foreach (var x in a) { if (r.Count > 0 && x.lo <= r[^1].hi + join) r[^1] = (r[^1].lo, Math.Max(r[^1].hi, x.hi)); else r.Add(x); }
        return r;
    }
    static List<(double lo, double hi)> Minus(List<(double lo, double hi)> a, List<(double lo, double hi)> b)
    {
        var r = new List<(double lo, double hi)>();
        foreach (var x in a) { double lo = x.lo; foreach (var y in b) { if (y.hi <= lo || y.lo >= x.hi) continue; if (y.lo > lo) r.Add((lo, y.lo)); lo = Math.Max(lo, y.hi); } if (lo < x.hi) r.Add((lo, x.hi)); }
        return r;
    }
    /// <summary> the largest length of a stretch that is in one of the two and not in the other </summary>
    static double Difference(List<(double lo, double hi)> a, List<(double lo, double hi)> b)
        => Math.Max(Minus(a, b).Select(x => x.hi - x.lo).DefaultIfEmpty(0).Max(), Minus(b, a).Select(x => x.hi - x.lo).DefaultIfEmpty(0).Max());

    /// <summary> compares <paramref name="result"/> with base ∪ hulls (or base minus the hulls) on <paramref name="perAxis"/> random lines along each axis </summary>
    public static Outcome Check(DMesh3 result, DMesh3 baseSolid, IReadOnlyList<Vector3d[]> hulls, bool subtract, int perAxis, ulong seed, double tol)
    {
        var o = new Outcome();
        AxisAlignedBox3d box = subtract ? new AxisAlignedBox3d(hulls[0][0], hulls[0][0]) : baseSolid?.GetBounds() ?? new AxisAlignedBox3d(hulls[0][0], hulls[0][0]);
        foreach (var h in hulls) foreach (var p in h) box.Contain(p);
        if (subtract) box = box.Intersect(baseSolid.GetBounds());       // where the cutter meets the base, not the whole block
        Vector3d c = box.Center;
        var rng = new SplitMix(seed);
        for (int axis = 0; axis < 3; ++axis) {
            var rt = new Tris(result, axis, c); var bt = baseSolid != null ? new Tris(baseSolid, axis, c) : null;
            var hs = hulls.Select(h => new Hull(h, axis, c)).ToArray();
            var (hu, hv, _) = Split(box.Extents, axis);
            var us = new double[perAxis]; var vs = new double[perAxis];
            for (int i = 0; i < perAxis; ++i) { us[i] = (2 * rng.Next() - 1) * hu * 1.02; vs[i] = (2 * rng.Next() - 1) * hv * 1.02; }
            var diff = new double[perAxis]; var len = new double[perAxis]; var open = new bool[perAxis];
            System.Threading.Tasks.Parallel.For(0, perAxis, i => {
                double u = us[i], v = vs[i];
                var ex = new List<(double, double)>();
                foreach (var h in hs) if (h.Interval(u, v, out double lo, out double hi)) ex.Add((lo, hi));
                var b = bt != null ? bt.Cross(u, v, out _) : new List<(double, double)>();
                List<(double lo, double hi)> want;
                if (subtract) want = Minus(b, Union(ex, 0)); else { ex.AddRange(b); want = Union(ex, 0); }
                var got = rt.Cross(u, v, out bool bal);
                diff[i] = Difference(want, got); len[i] = want.Sum(x => x.hi - x.lo); open[i] = !bal;
            });
            for (int i = 0; i < perAxis; ++i) {
                ++o.Columns; o.ColumnVolume += len[i]; if (open[i]) ++o.Unbalanced;
                if (diff[i] > tol) ++o.Bad;
                if (diff[i] > o.WorstM) { o.WorstM = diff[i]; o.WorstAt = $"axis {"xyz"[axis]} u {us[i]:R} v {vs[i]:R} about the box centre"; }
            }
        }
        o.ColumnVolume /= Math.Max(1, o.Columns);
        return o;
    }

    /// <summary> compares a plane cut with the base solid on the kept side of the plane, (p - origin).n &lt; 0: each line is clipped at its own crossing with the plane. A line nearly in the plane counts only by its side; <paramref name="onlyAlong"/>: only those (for the canaries) </summary>
    public static Outcome CheckCut(DMesh3 result, DMesh3 baseSolid, Vector3d origin, Vector3d n, int perAxis, ulong seed, double tol, bool onlyAlong = false)
    {
        var o = new Outcome(); AxisAlignedBox3d box = baseSolid.GetBounds(); Vector3d c = box.Center; var rng = new SplitMix(seed); double at0 = n.Dot(origin - c);
        for (int axis = 0; axis < 3; ++axis) {
            var rt = new Tris(result, axis, c); var bt = new Tris(baseSolid, axis, c); var (hu, hv, _) = Split(box.Extents, axis); var (nu, nv, nw) = Split(n, axis);
            for (int i = 0; i < perAxis; ++i) {
                double u = (2 * rng.Next() - 1) * hu, v = (2 * rng.Next() - 1) * hv, left = at0 - nu * u - nv * v; var want = bt.Cross(u, v, out _); double scale = 1;
                if (Math.Abs(nw) < 1e-3) { if (Math.Abs(left) < 0.1) continue; if (left < 0) want.Clear(); }
                else if (onlyAlong) continue; else { double w = left / nw; want = Minus(want, new List<(double lo, double hi)> { nw > 0 ? (w, double.MaxValue) : (-double.MaxValue, w) }); scale = Math.Abs(nw); }
                var got = rt.Cross(u, v, out bool bal); double d = Difference(want, got);
                ++o.Columns; o.ColumnVolume += want.Sum(x => x.hi - x.lo); if (!bal) ++o.Unbalanced; if (d * scale > tol) ++o.Bad;
                if (d > o.WorstM) { o.WorstM = d; o.WorstAt = $"axis {"xyz"[axis]} u {u:R} v {v:R} about the box centre"; }
            }
        }
        o.ColumnVolume /= Math.Max(1, o.Columns);
        return o;
    }

    /// <summary> the longest stretch, on random lines along each axis, that is in the inner solid and in none of the outer ones; each solid is given as meshes and convex point sets that are united </summary>
    public static (double worst, int bad, int unbalanced) Outside(IReadOnlyList<DMesh3> innerMeshes, IReadOnlyList<Vector3d[]> innerHulls, IReadOnlyList<DMesh3> outerMeshes, IReadOnlyList<Vector3d[]> outerHulls, AxisAlignedBox3d box, int perAxis, ulong seed, double tol, bool common = false)
    {
        Vector3d c = box.Center; var rng = new SplitMix(seed); double worst = 0; int bad = 0, open = 0;
        for (int axis = 0; axis < 3; ++axis) {
            Tris[] im = innerMeshes.Select(m => new Tris(m, axis, c)).ToArray(), om = outerMeshes.Select(m => new Tris(m, axis, c)).ToArray();
            Hull[] ih = innerHulls.Select(h => new Hull(h, axis, c)).ToArray(), oh = outerHulls.Select(h => new Hull(h, axis, c)).ToArray();
            var (hu, hv, _) = Split(box.Extents, axis); var us = new double[perAxis]; var vs = new double[perAxis]; var d = new double[perAxis];
            for (int i = 0; i < perAxis; ++i) { us[i] = (2 * rng.Next() - 1) * hu; vs[i] = (2 * rng.Next() - 1) * hv; }
            List<(double lo, double hi)> All(Tris[] ms, Hull[] hs, double u, double v) { var r = new List<(double lo, double hi)>(); foreach (var m in ms) { r.AddRange(m.Cross(u, v, out bool bal)); if (!bal) System.Threading.Interlocked.Increment(ref open); } foreach (var h in hs) if (h.Interval(u, v, out double lo, out double hi)) r.Add((lo, hi)); return Union(r, 0); }
            System.Threading.Tasks.Parallel.For(0, perAxis, i => {
                var a = All(im, ih, us[i], vs[i]); var left = Minus(a, All(om, oh, us[i], vs[i]));
                if (common) left = Minus(a, left);        // the part in both instead of the part outside
                d[i] = left.Select(x => x.hi - x.lo).DefaultIfEmpty(0).Max();
            });
            foreach (double x in d) { worst = Math.Max(worst, x); if (x > tol) ++bad; }
        }
        return (worst, bad, open);
    }
}

struct SplitMix
{
    ulong _s; public SplitMix(ulong s) { _s = s; }
    public double Next() { ulong z = (_s += 0x9E3779B97F4A7C15UL); z = (z ^ (z >> 30)) * 0xBF58476D1CE4E5B9UL; z = (z ^ (z >> 27)) * 0x94D049BB133111EBUL; return ((z ^ (z >> 31)) >> 11) * (1.0 / (1UL << 53)); }
}
