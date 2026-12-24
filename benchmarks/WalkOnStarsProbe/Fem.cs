using System;
using System.Collections.Generic;
using g3;

namespace WalkOnStarsProbe
{
    /// <summary> a tet mesh with a fixed value (or NaN = insulated) on each boundary triangle </summary>
    public class TetProblem
    {
        public List<Vector3d> V;
        public List<Index4i> T;
        public List<Index3i> B;
        public List<double> BValue;                     // NaN: insulated
        public Func<Vector3d, double> Exact;            // if set, the fixed values are Exact at the boundary

        public DMesh3 Surface()
        {
            var mesh = new DMesh3(); var map = new Dictionary<int, int>();
            foreach (Index3i t in B) {
                Index3i m = Index3i.Zero;
                for (int j = 0; j < 3; ++j) {
                    if (!map.TryGetValue(t[j], out int id)) map[t[j]] = id = mesh.AppendVertex(V[t[j]]);
                    m[j] = id;
                }
                if (mesh.AppendTriangle(m) < 0) throw new Exception("tet boundary is not manifold");
            }
            return mesh;
        }

        /// <summary> every tet into 8 and every boundary triangle into 4: the same domain and boundary values </summary>
        public TetProblem Refine()
        {
            var r = new TetProblem { V = new List<Vector3d>(V), T = new List<Index4i>(), B = new List<Index3i>(), BValue = new List<double>(), Exact = Exact };
            var mid = new Dictionary<(int, int), int>();
            int M(int a, int b)
            {
                var key = a < b ? (a, b) : (b, a);
                if (!mid.TryGetValue(key, out int id)) { mid[key] = id = r.V.Count; r.V.Add(0.5 * (V[key.Item1] + V[key.Item2])); }
                return id;
            }
            foreach (Index4i t in T) {
                int a = t.a, b = t.b, c = t.c, d = t.d, ab = M(a, b), ac = M(a, c), ad = M(a, d), bc = M(b, c), bd = M(b, d), cd = M(c, d);
                r.T.Add(new Index4i(a, ab, ac, ad)); r.T.Add(new Index4i(ab, b, bc, bd));
                r.T.Add(new Index4i(ac, bc, c, cd)); r.T.Add(new Index4i(ad, bd, cd, d));
                // the octahedron, around its diagonal ac-bd
                r.T.Add(new Index4i(ac, bd, ab, ad)); r.T.Add(new Index4i(ac, bd, ad, cd));
                r.T.Add(new Index4i(ac, bd, cd, bc)); r.T.Add(new Index4i(ac, bd, bc, ab));
            }
            for (int i = 0; i < B.Count; ++i) {
                Index3i t = B[i]; int ab = M(t.a, t.b), bc = M(t.b, t.c), ca = M(t.c, t.a);
                r.B.Add(new Index3i(t.a, ab, ca)); r.B.Add(new Index3i(ab, t.b, bc)); r.B.Add(new Index3i(ca, bc, t.c)); r.B.Add(new Index3i(ab, bc, ca));
                for (int k = 0; k < 4; ++k) r.BValue.Add(BValue[i]);
            }
            return r;
        }

        /// <summary> linear finite elements; returns the value at every vertex </summary>
        public double[] Solve()
        {
            var fixedValue = new double[V.Count];
            Array.Fill(fixedValue, double.NaN);
            for (int i = 0; i < B.Count; ++i)
                if (!double.IsNaN(BValue[i]))
                    for (int j = 0; j < 3; ++j) fixedValue[B[i][j]] = Exact != null ? Exact(V[B[i][j]]) : BValue[i];
            var used = new bool[V.Count];
            foreach (Index4i t in T) for (int j = 0; j < 4; ++j) used[t[j]] = true;
            var index = new int[V.Count]; int n = 0;
            for (int i = 0; i < V.Count; ++i) index[i] = used[i] && double.IsNaN(fixedValue[i]) ? n++ : -1;
            var matrix = new SparseCholesky(n);
            var rhs = new double[n];
            var grad = new Vector3d[4];
            foreach (Index4i t in T) {
                Vector3d p0 = V[t.a], e1 = V[t.b] - p0, e2 = V[t.c] - p0, e3 = V[t.d] - p0;
                double det = e1.Dot(e2.Cross(e3));
                if (det == 0) continue;
                grad[1] = e2.Cross(e3) / det; grad[2] = e3.Cross(e1) / det; grad[3] = e1.Cross(e2) / det;
                grad[0] = -(grad[1] + grad[2] + grad[3]);
                double volume = Math.Abs(det) / 6;
                for (int i = 0; i < 4; ++i) {
                    int row = index[t[i]];
                    if (row < 0) continue;
                    for (int j = 0; j < 4; ++j) {
                        double k = volume * grad[i].Dot(grad[j]);
                        int col = index[t[j]];
                        if (col < 0) rhs[row] -= k * fixedValue[t[j]];
                        else if (col <= row) matrix.Add(row, col, k);
                    }
                }
            }
            if (!matrix.Factorize()) throw new Exception("FEM: " + matrix.Error);
            var x = new double[n];
            matrix.Solve(rhs, x);
            var u = new double[V.Count];
            for (int i = 0; i < V.Count; ++i) u[i] = index[i] >= 0 ? x[index[i]] : fixedValue[i];
            return u;
        }

        static double det3(Vector3d a, Vector3d b, Vector3d c) => a.Dot(b.Cross(c));

        /// <summary> u at p, which lies in the tet `coarse` of the mesh that was refined `levels` times into this one </summary>
        public double At(double[] u, Vector3d p, int coarse, int levels)
        {
            int count = 1 << (3 * levels), first = coarse * count;
            double bestMin = double.MinValue, value = 0;
            for (int i = first; i < first + count; ++i) {
                Index4i t = T[i];
                Vector3d a = V[t.a], b = V[t.b], c = V[t.c], d = V[t.d];
                double v = det3(b - a, c - a, d - a);
                if (v == 0) continue;
                double wb = det3(p - a, c - a, d - a) / v, wc = det3(b - a, p - a, d - a) / v, wd = det3(b - a, c - a, p - a) / v, wa = 1 - wb - wc - wd;
                double min = Math.Min(wa, Math.Min(wb, Math.Min(wc, wd)));
                if (min > bestMin) { bestMin = min; value = wa * u[t.a] + wb * u[t.b] + wc * u[t.c] + wd * u[t.d]; }
            }
            if (bestMin < -1e-6) throw new Exception("point not found: " + bestMin);
            return value;
        }

        /// <summary> n points uniform in the volume, with the tet of each </summary>
        public (Vector3d[] points, int[] tets) Sample(int n, ulong seed)
        {
            var sum = new double[T.Count]; double total = 0;
            for (int i = 0; i < T.Count; ++i) {
                Index4i t = T[i];
                total += Math.Abs(det3(V[t.b] - V[t.a], V[t.c] - V[t.a], V[t.d] - V[t.a]));
                sum[i] = total;
            }
            var random = new SplitMix(seed);
            var points = new Vector3d[n]; var tets = new int[n];
            for (int k = 0; k < n; ++k) {
                int i = Array.BinarySearch(sum, random.Next() * total);
                if (i < 0) i = ~i;
                double a = random.Next(), b = random.Next(), c = random.Next();
                if (a + b > 1) { a = 1 - a; b = 1 - b; }
                if (b + c > 1) { double s = c; c = 1 - a - b; b = 1 - s; } else if (a + b + c > 1) { double s = c; c = a + b + c - 1; a = 1 - b - s; }
                Index4i t = T[i];
                points[k] = (1 - a - b - c) * V[t.a] + a * V[t.b] + b * V[t.c] + c * V[t.d];
                tets[k] = i;
            }
            return (points, tets);
        }
    }
}
