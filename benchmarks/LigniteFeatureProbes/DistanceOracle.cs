// Independent distance oracle of the second round (#3204): sample points of one surface against all triangles of the other near them, in plain doubles. No library query.
using System;
using System.Collections.Generic;
using System.Threading.Tasks;
using g3;

sealed class DistanceOracle
{
    readonly double[] _p; readonly Dictionary<(int, int, int), List<int>> _bins = new(); readonly double _cell; readonly Vector3d _o; readonly int _reach;
    public DistanceOracle(DMesh3 m, double cell)
    {
        bool finite = true; foreach (int v in m.VertexIndices()) { var q = m.GetVertex(v); if (!double.IsFinite(q.x + q.y + q.z)) finite = false; }
        if (!finite || m.TriangleCount == 0) { _p = new double[0]; return; }
        _cell = cell; var b = m.GetBounds(); _o = b.Min - 0.37 * cell * Vector3d.One;       // (shifted, so that points on the grid lines of the meshes do not lie on the borders of the cells)
        _reach = (int)(b.DiagonalLength / cell) + 2; var p = new List<double>(); int t = 0;
        foreach (int id in m.TriangleIndices()) {
            var v = m.GetTriangle(id); Vector3d lo = new Vector3d(double.MaxValue, double.MaxValue, double.MaxValue), hi = -lo;
            for (int k = 0; k < 3; ++k) { var q = m.GetVertex(v[k]); p.Add(q.x); p.Add(q.y); p.Add(q.z); for (int c = 0; c < 3; ++c) { lo[c] = Math.Min(lo[c], q[c]); hi[c] = Math.Max(hi[c], q[c]); } }
            var (i0, j0, k0) = Key(lo); var (i1, j1, k1) = Key(hi);
            for (int i = i0; i <= i1; ++i) for (int j = j0; j <= j1; ++j) for (int k = k0; k <= k1; ++k) { if (!_bins.TryGetValue((i, j, k), out var l)) _bins[(i, j, k)] = l = new List<int>(); l.Add(t); }
            ++t;
        }
        _p = p.ToArray();
    }
    (int, int, int) Key(Vector3d q) => ((int)Math.Floor((q.x - _o.x) / _cell), (int)Math.Floor((q.y - _o.y) / _cell), (int)Math.Floor((q.z - _o.z) / _cell));

    /// <summary> distance to the nearest triangle: cells in growing cubes until nothing nearer can follow </summary>
    public double Distance(Vector3d q)
    {
        if (!double.IsFinite(q.x + q.y + q.z) || _p.Length == 0) return double.PositiveInfinity;      // nothing to measure against counts as infinitely far, never as near
        var (a, b, c) = Key(q); double best = double.MaxValue, rim = _cell;
        for (int k = 0; k < 3; ++k) { double x = (q[k] - _o[k]) / _cell; x -= Math.Floor(x); rim = Math.Min(rim, Math.Min(x, 1 - x) * _cell); }       // to the next cell: everything nearer than rim + (r - 1) cells has been seen before ring r
        rim = Math.Max(0, rim - 1e-9);
        for (int r = 0; r <= 4 * _reach; ++r) {
            if (r > 0 && best <= (rim + (r - 1) * _cell) * (rim + (r - 1) * _cell)) break;
            for (int i = -r; i <= r; ++i) for (int j = -r; j <= r; ++j) for (int k = -r; k <= r; k += (Math.Abs(i) == r || Math.Abs(j) == r) ? 1 : Math.Max(1, 2 * r))
                if (_bins.TryGetValue((a + i, b + j, c + k), out var l)) foreach (int t in l) best = Math.Min(best, Dist2(q, t));
        }
        return Math.Sqrt(best);
    }
    double Dist2(Vector3d q, int t)
    {
        int o = 9 * t; Vector3d a = new(_p[o], _p[o + 1], _p[o + 2]), b = new(_p[o + 3], _p[o + 4], _p[o + 5]), c = new(_p[o + 6], _p[o + 7], _p[o + 8]);
        double best = Math.Min(Seg(q, a, b), Math.Min(Seg(q, b, c), Seg(q, c, a))); Vector3d n = (b - a).Cross(c - a); double nn = n.LengthSquared;
        if (nn > 0 && n.Dot((b - a).Cross(q - a)) > 0 && n.Dot((c - b).Cross(q - b)) > 0 && n.Dot((a - c).Cross(q - c)) > 0) { double d = n.Dot(q - a); best = Math.Min(best, d * d / nn); }
        return best;
    }
    static double Seg(Vector3d q, Vector3d a, Vector3d b) { Vector3d d = b - a; double l = d.LengthSquared, s = l > 0 ? Math.Clamp(d.Dot(q - a) / l, 0, 1) : 0; return (q - a - s * d).LengthSquared; }

    /// <summary> the largest distance of sample points of the surface <paramref name="from"/> (corners and a lattice of the given spacing in every triangle), and where it is </summary>
    public (double max, Vector3d at) Largest(DMesh3 from, double spacing)
    {
        var pts = new List<Vector3d>(); foreach (int v in from.VertexIndices()) if (from.GetVtxEdgeCount(v) > 0) pts.Add(from.GetVertex(v));
        if (pts.Count == 0) return (double.PositiveInfinity, Vector3d.Zero); foreach (var q in pts) if (!double.IsFinite(q.x + q.y + q.z)) return (double.PositiveInfinity, q);
        foreach (int t in from.TriangleIndices()) {
            var v = from.GetTriangle(t); Vector3d a = from.GetVertex(v.a), b = from.GetVertex(v.b), c = from.GetVertex(v.c);
            int n = (int)Math.Ceiling(Math.Max((b - a).Length, Math.Max((c - b).Length, (a - c).Length)) / spacing); if (n < 2) { pts.Add((a + b + c) / 3); continue; }
            for (int i = 0; i <= n; ++i) for (int j = 0; i + j <= n; ++j) pts.Add(a + (b - a) * ((double)i / n) + (c - a) * ((double)j / n));
        }
        double worst = -1; Vector3d at = Vector3d.Zero; object gate = new();
        Parallel.For(0, (pts.Count + 255) / 256, k => { double w = -1; Vector3d x = default; for (int i = 256 * k; i < Math.Min(pts.Count, 256 * k + 256); ++i) { double d = Distance(pts[i]); if (d > w) { w = d; x = pts[i]; } } lock (gate) if (w > worst || (w == worst && x.x < at.x)) { worst = w; at = x; } });
        return (worst, at);
    }
}
