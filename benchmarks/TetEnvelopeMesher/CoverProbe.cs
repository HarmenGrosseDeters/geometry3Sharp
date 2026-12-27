using System;
using System.Collections.Generic;
using g3;
namespace TetEnvelopeMesher
{
    // debugging: how much of a triangle its covering faces cover, in the triangle's plane (faces lying on top of each other are counted twice)
    static class CoverProbe
    {
        public static double Covered(TetComplex M, List<int[]> sets, int tri, Vector3d A, Vector3d B, Vector3d C, IEnumerable<int> tets, out int faces)
        {
            Vector3d n = (B - A).Cross(C - A); double area = n.Length / 2; n.Normalize(); Vector3d ex = (B - A).Normalized, ey = n.Cross(ex);
            Vector2d f2(Vector3d p) => new Vector2d(ex.Dot(p - A), ey.Dot(p - A));
            Vector2d[] T = { f2(A), f2(B), f2(C) }; double sum = 0; faces = 0; var seen = new HashSet<(int, int, int)>();
            foreach (int t in tets) for (int f = 0; f < 4; ++f) {
                if (!M.Alive(t)) break;
                if (Array.IndexOf(sets[M.Tag[4 * t + f]], tri) < 0) continue;
                int a = M.V[4 * t + TetComplex.F[3 * f]], b = M.V[4 * t + TetComplex.F[3 * f + 1]], c = M.V[4 * t + TetComplex.F[3 * f + 2]];
                int lo = Math.Min(a, Math.Min(b, c)), hi = Math.Max(a, Math.Max(b, c)); if (!seen.Add((lo, a + b + c - lo - hi, hi))) continue;
                faces++;
                var poly = new List<Vector2d> { f2(M.P[a]), f2(M.P[b]), f2(M.P[c]) };
                double sgn = (poly[1] - poly[0]).x * (poly[2] - poly[0]).y - (poly[1] - poly[0]).y * (poly[2] - poly[0]).x; if (sgn < 0) poly.Reverse();
                for (int e = 0; e < 3 && poly.Count > 0; ++e) {
                    Vector2d p = T[e], q = T[(e + 1) % 3]; var o = new List<Vector2d>();
                    double s(Vector2d x) => (q.x - p.x) * (x.y - p.y) - (q.y - p.y) * (x.x - p.x);
                    for (int i = 0; i < poly.Count; ++i) { Vector2d u = poly[i], v = poly[(i + 1) % poly.Count]; double su = s(u), sv = s(v); if (su >= 0) o.Add(u); if (su * sv < 0) o.Add(u + su / (su - sv) * (v - u)); }
                    poly = o;
                }
                double z = 0; for (int i = 0; i < poly.Count; ++i) { Vector2d u = poly[i], v = poly[(i + 1) % poly.Count]; z += u.x * v.y - u.y * v.x; }
                sum += z / 2;
            }
            return sum / area;
        }
    }
}
