using System;
using System.Collections.Generic;
using g3;

namespace WalkOnStarsProbe
{
    /// <summary> procedural problems with a known solution, as tet meshes </summary>
    static class Shapes
    {
        /// <summary> the unit cube surface as an n x n grid per face, outward: points and triangles </summary>
        static (List<Vector3d>, List<Index3i>) cube(int n)
        {
            var v = new List<Vector3d>(); var t = new List<Index3i>(); var ids = new Dictionary<(int, int, int), int>();
            int Id(int[] c)
            {
                var key = (c[0], c[1], c[2]);
                if (!ids.TryGetValue(key, out int id)) { ids[key] = id = v.Count; v.Add(new Vector3d((double)c[0] / n, (double)c[1] / n, (double)c[2] / n)); }
                return id;
            }
            for (int axis = 0; axis < 3; ++axis)
                for (int side = 0; side <= 1; ++side)
                    for (int i = 0; i < n; ++i)
                        for (int j = 0; j < n; ++j) {
                            int P(int a, int b) { var c = new int[3]; c[axis] = side * n; c[(axis + 1) % 3] = a; c[(axis + 2) % 3] = b; return Id(c); }
                            int p00 = P(i, j), p10 = P(i + 1, j), p11 = P(i + 1, j + 1), p01 = P(i, j + 1);
                            if (side == 1) { t.Add(new Index3i(p00, p10, p11)); t.Add(new Index3i(p00, p11, p01)); }
                            else { t.Add(new Index3i(p00, p11, p10)); t.Add(new Index3i(p00, p01, p11)); }
                        }
            return (v, t);
        }

        /// <summary> three tets for the prism between triangle (a,b,c) and (a+up,b+up,c+up); diagonals follow the vertex ids </summary>
        static void prism(List<Index4i> tets, Index3i t, int below, int above)
        {
            int a = Math.Min(t.a, Math.Min(t.b, t.c)), c = Math.Max(t.a, Math.Max(t.b, t.c)), b = t.a + t.b + t.c - a - c;
            tets.Add(new Index4i(a + below, b + below, c + below, c + above));
            tets.Add(new Index4i(a + below, b + below, b + above, c + above));
            tets.Add(new Index4i(a + below, a + above, b + above, c + above));
        }

        /// <summary> unit cube, value x on the ends x = 0 and x = 1, insulated sides: u = x </summary>
        public static TetProblem Box(int n)
        {
            var p = new TetProblem { V = new List<Vector3d>(), T = new List<Index4i>(), B = new List<Index3i>(), BValue = new List<double>(), Exact = q => q.x };
            int Id(int i, int j, int k) => i + (n + 1) * (j + (n + 1) * k);
            for (int k = 0; k <= n; ++k) for (int j = 0; j <= n; ++j) for (int i = 0; i <= n; ++i) p.V.Add(new Vector3d((double)i / n, (double)j / n, (double)k / n));
            // prisms along x over a triangulated (y,z) grid
            var tri = new List<Index3i>();
            for (int k = 0; k < n; ++k) for (int j = 0; j < n; ++j) {
                tri.Add(new Index3i(Id(0, j, k), Id(0, j + 1, k), Id(0, j + 1, k + 1)));
                tri.Add(new Index3i(Id(0, j, k), Id(0, j + 1, k + 1), Id(0, j, k + 1)));
            }
            for (int i = 0; i < n; ++i) foreach (var t in tri) prism(p.T, t, i, i + 1);
            boundary(p, f => { Vector3d c = (p.V[f.a] + p.V[f.b] + p.V[f.c]) / 3; return c.x < 1e-9 || c.x > 1 - 1e-9 ? c.x : double.NaN; });
            return p;
        }

        /// <summary>
        /// cube [-2,2]^3 minus the unit ball, insulated sphere, value on the cube from the potential flow around a sphere:
        /// u = x (1 + 1/(2 r^3)) has zero flux on r = 1
        /// </summary>
        public static TetProblem SphereInBox(int n, int layers)
        {
            var (v, t) = cube(n);
            var p = new TetProblem { V = new List<Vector3d>(), T = new List<Index4i>(), B = new List<Index3i>(), BValue = new List<double>(),
                Exact = q => { double r = q.Length; return q.x * (1 + 0.5 / (r * r * r)); } };
            for (int k = 0; k <= layers; ++k) {
                double s = (double)k / layers; s *= 0.3 + 0.7 * s;          // (thinner layers at the sphere)
                foreach (var c in v) {
                    Vector3d outer = 4 * c - new Vector3d(2, 2, 2), inner = outer.Normalized;
                    p.V.Add((1 - s) * inner + s * outer);
                }
            }
            for (int k = 0; k < layers; ++k) foreach (var f in t) prism(p.T, f, k * v.Count, (k + 1) * v.Count);
            boundary(p, f => f.a >= layers * v.Count && f.b >= layers * v.Count && f.c >= layers * v.Count ? 0 : double.NaN);
            return p;
        }

        /// <summary> the faces with one tet, turned outward </summary>
        static void boundary(TetProblem p, Func<Index3i, double> label)
        {
            var faces = new Dictionary<(int, int, int), (Index3i f, int count)>();
            foreach (var t in p.T)
                for (int skip = 0; skip < 4; ++skip) {
                    var f = new int[3]; int m = 0;
                    for (int j = 0; j < 4; ++j) if (j != skip) f[m++] = t[j];
                    Vector3d a = p.V[f[0]], n = (p.V[f[1]] - a).Cross(p.V[f[2]] - a);
                    if (n.Dot(p.V[t[skip]] - a) > 0) (f[1], f[2]) = (f[2], f[1]);
                    var s = (int[])f.Clone(); Array.Sort(s);
                    var key = (s[0], s[1], s[2]);
                    faces[key] = faces.TryGetValue(key, out var old) ? (old.f, old.count + 1) : (new Index3i(f[0], f[1], f[2]), 1);
                }
            foreach (var x in faces.Values)
                if (x.count == 1) { p.B.Add(x.f); p.BValue.Add(label(x.f)); }
        }
    }
}
