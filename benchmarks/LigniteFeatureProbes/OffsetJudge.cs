// The judge of the mitered offset (#3204, second version after the review of PR 3368): points on both sides of the expected surface, each of which must be inside or must be outside.
// Own code in plain doubles: distances to every triangle, and the crossings of a vertical line for "inside". The same function judges the real results and the planted wrong ones.
using System;
using System.Collections.Generic;
using System.Linq;
using System.Threading.Tasks;
using g3;

static class OffsetJudge
{
    public sealed class Outcome { public int MustIn, MissingIn, MustOut, ExtraOut, Undecided, Open; public bool Right => MissingIn == 0 && ExtraOut == 0 && Open == 0; public double UndecidedShare => (double)Undecided / Math.Max(1, MustIn + MustOut + Undecided); public bool Decides => MustIn > 0 && MustOut > 0; public override string ToString() => $"in {MissingIn}/{MustIn} out {ExtraOut}/{MustOut} undecided {Undecided} open {Open}"; }

    // Why each answer is forced. d: offset, D(t): distance of the point to triangle t, k(t) >= 1: how far a mitred corner of t may reach.
    //   nearer than 0.95 d to the surface (0.95: the library's documented lower limit): in an outward offset it is inside, in an inset outside.
    //   beyond the reach of every face, edge and corner: outside the solid nothing is added there and inside nothing is taken away. The reach of a face is d; of an edge whose faces meet at the angle a of their normals
    //   d / cos(a / 2); of a corner d / cos r, where r is the half angle of a cone around the normals at the corner: if a is the largest angle between two of them, sin r <= 2 / sqrt(3) * sin(a / 2) (Jung), and planes at
    //   distance d with normals in that cone meet within d / cos r (exact for a box: 1.73 d). No reach is longer than 7.27 d, the documented
    //   limit of the library at miter limit 4 (it counts where there is no such cone, r of 90 degrees or more).
    public static Outcome Judge(DMesh3 solid, DMesh3 result, bool outward, double d, int samples, ulong seed)
    {
        const double Tol = 1e-3, Limit = 4 * 1.05 * 1.7320508075688772; var o = new Outcome(); int[] tris = solid.TriangleIndices().ToArray(); int n = tris.Length;
        var a = new Vector3d[n]; var b = new Vector3d[n]; var c = new Vector3d[n]; var nrm = new Vector3d[n]; var at = new Dictionary<int, List<int>>(); var area = new double[n];
        for (int i = 0; i < n; ++i) { var t = solid.GetTriangle(tris[i]); a[i] = solid.GetVertex(t.a); b[i] = solid.GetVertex(t.b); c[i] = solid.GetVertex(t.c); var x = (b[i] - a[i]).Cross(c[i] - a[i]); area[i] = x.Length; nrm[i] = x / x.Length; for (int k = 0; k < 3; ++k) { if (!at.TryGetValue(t[k], out var l)) at[t[k]] = l = new List<int>(); l.Add(i); } }
        double Least(IEnumerable<int> f) { double min = 1; foreach (int i in f) foreach (int j in f) min = Math.Min(min, nrm[i].Dot(nrm[j])); return min; }
        var corner = at.Select(p => { double s2 = 4.0 / 3 * (1 - Least(p.Value)) / 2; return (solid.GetVertex(p.Key), Math.Max(s2 >= 1 ? 0 : Math.Sqrt(1 - s2), 1 / Limit)); }).ToArray();       // place and 1 / reach
        var index = new Dictionary<int, int>(); for (int i = 0; i < n; ++i) index[tris[i]] = i;
        var edge = solid.EdgeIndices().Select(e => { var v = solid.GetEdgeV(e); var t = solid.GetEdgeT(e); double cos = nrm[index[t.a]].Dot(nrm[index[t.b]]); return (solid.GetVertex(v.a), solid.GetVertex(v.b), Math.Max(Math.Sqrt(Math.Max(0, (1 + cos) / 2)), 1 / Limit)); }).ToArray();

        // of 5 points, 3 sit at chosen distances over and under random points of the input surface (one of them on a triangle drawn without regard to its size), 1 close to the surface of the result, just inside or just outside it
        // (so that a small extra piece is met too), 1 anywhere in the box around everything
        int[] rt = result.TriangleIndices().ToArray();
        var rng = new SplitMix(seed); double[] level = { 0.3, 0.9, 0.94, 1.01, 1.03, 1.1, 1.3, 2, 4 }; var pts = new List<Vector3d>(); var box = solid.GetBounds(); box.Expand(5 * d); if (result.TriangleCount > 0) box.Contain(result.GetBounds()); double sum = area.Sum();
        for (int i = 0; i < samples; ++i) {
            if (i % 5 == 4 && rt.Length > 0) {
                var q = result.GetTriangle(rt[(int)(rng.Next() * rt.Length)]); Vector3d x = result.GetVertex(q.a), y = result.GetVertex(q.b), z = result.GetVertex(q.c), m = (y - x).Cross(z - x); double r1 = rng.Next(), r2 = rng.Next(); if (r1 + r2 > 1) { r1 = 1 - r1; r2 = 1 - r2; }
                if (m.Length > 0) pts.Add(x + r1 * (y - x) + r2 * (z - x) + m / m.Length * (rng.Next() < 0.5 ? 0.03 * d : -0.06 * d)); continue;
            }
            if (i % 5 >= 3) { pts.Add(new Vector3d(box.Min.x + rng.Next() * box.Width, box.Min.y + rng.Next() * box.Height, box.Min.z + rng.Next() * box.Depth)); continue; }
            int t = i % 5 == 0 ? (int)(rng.Next() * n) : Pick(area, rng.Next() * sum); double u = rng.Next(), v = rng.Next(); if (u + v > 1) { u = 1 - u; v = 1 - v; }
            pts.Add(a[t] + u * (b[t] - a[t]) + v * (c[t] - a[t]) + nrm[t] * (level[(int)(rng.Next() * level.Length)] * d * (rng.Next() < 0.9 == outward ? 1 : -1)));
        }
        var inSolid = new ColumnOracle.Inside(solid); var inResult = new ColumnOracle.Inside(result); var verdict = new int[pts.Count];
        Parallel.For(0, pts.Count, q => {
            var p = pts[q]; double near = double.MaxValue, rel = double.MaxValue; for (int i = 0; i < n; ++i) near = Math.Min(near, PointTriangle(p, a[i], b[i], c[i]));
            rel = near; { foreach (var (x, y, f) in edge) rel = Math.Min(rel, Math.Sqrt(PointSegment2(p - x, y - x)) * f); foreach (var (x, f) in corner) rel = Math.Min(rel, (p - x).Length * f); }
            bool s = inSolid.At(p, out bool b1), r = inResult.At(p, out bool b2); if (!b1 || !b2) System.Threading.Interlocked.Increment(ref o.Open); int want = near < 0.95 * d ? (outward ? 1 : -1) : outward ? (s ? 1 : rel > d * (1 + Tol) ? -1 : 0) : (!s ? -1 : rel > d * (1 + Tol) ? 1 : 0);
            verdict[q] = want == 0 ? 0 : want > 0 ? (r ? 1 : 2) : (r ? 4 : 3);
        });
        foreach (int v in verdict) { if (v == 0) ++o.Undecided; else if (v < 3) { ++o.MustIn; if (v == 2) ++o.MissingIn; } else { ++o.MustOut; if (v == 4) ++o.ExtraOut; } }
        return o;
    }
    static int Pick(double[] w, double x) { for (int i = 0; i < w.Length; ++i) { x -= w[i]; if (x < 0) return i; } return w.Length - 1; }

    public static double PointTriangle(Vector3d q, Vector3d a, Vector3d b, Vector3d c)
    {
        Vector3d ab = b - a, bc = c - b, ca = a - c, qa = q - a, qb = q - b, qc = q - c, n = ab.Cross(-ca);
        if (n.Dot(ab.Cross(qa)) > 0 && n.Dot(bc.Cross(qb)) > 0 && n.Dot(ca.Cross(qc)) > 0) return Math.Abs(n.Dot(qa)) / n.Length;
        return Math.Sqrt(Math.Min(PointSegment2(qa, ab), Math.Min(PointSegment2(qb, bc), PointSegment2(qc, ca))));
    }
    static double PointSegment2(Vector3d p, Vector3d e) { double l = e.LengthSquared; return (p - e * (l > 0 ? Math.Clamp(e.Dot(p) / l, 0, 1) : 0)).LengthSquared;
    }
}
