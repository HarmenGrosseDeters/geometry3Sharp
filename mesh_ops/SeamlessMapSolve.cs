using System;
using System.Collections.Generic;
using System.Linq;
using g3;

namespace gs
{
    /// <summary>
    /// S3 and S4 of the global rounding spike (#2535): the cut of a closed mesh into a disc along seams through the cones, and the real valued
    /// seamless map (u, v) per corner, in units of the target edge h, whose gradient follows the cross field in the chart frame. SPIKE, internal.
    /// Corners of faces that stay connected across non-seam edges are one chart vertex ("class"); a seam edge between faces t1 and t2 relates
    /// the classes of the two sides by a rotation of rho quarter turns and a translation T of that edge: x2 = R(-rho) x1 + T (hard constraints as heavy penalties).
    /// The energy is the sum over faces of area |grad u - d / h|^2 + |grad v - (n x d) / h|^2, d the field direction of the face turned back by the quarter turns psi
    /// accumulated along the dual tree of the cut mesh.
    /// </summary>
    internal sealed class SeamlessMapSolve
    {
        public readonly DMesh3 Mesh; readonly IntegerFieldMatching im; readonly double h;
        public double Penalty = 1e6;
        /// <summary> (tests) -1 flips the rotation sense of the seam transitions: a hand mutant that must fold the map </summary>
        internal int RotationSenseForTest = 1;
        public string Failure;
        public int Classes, SeamEdgeCount;
        public double[] CornerU, CornerV;       // per corner 3 t + k
        public int FlippedFaces; public double FlippedAreaShare; public double MaxSeamResidual; public double Energy;
        public int[] Psi;                       // per face, quarter turns of the chart frame
        public int[] ClassOfCorner;
        public SeamlessMapSolve(IntegerFieldMatching matching, double targetEdge) { Mesh = matching.Mesh; im = matching; h = targetEdge; }

        static void Rot(int q, double x, double y, out double rx, out double ry)
        {
            q = ((q % 4) + 4) % 4;
            switch (q) { case 0: rx = x; ry = y; break; case 1: rx = -y; ry = x; break; case 2: rx = -x; ry = -y; break; default: rx = y; ry = -x; break; }
        }

        public bool Compute()
        {
            DMesh3 m = Mesh;
            var cones = new List<int>(); foreach (int v in m.VertexIndices()) if (im.Index[v] != 0) cones.Add(v);
            var cut = new MeshDiscCut(m) { RequiredVertices = cones, FeatureWeight = 0 };
            if (!cut.Compute()) { Failure = "cut: " + cut.Error; return false; }
            var seam = new HashSet<int>();
            foreach (Index2i se in cut.SeamEdges) { int e = m.FindEdge(se.a, se.b); if (e >= 0) seam.Add(e); }
            SeamEdgeCount = seam.Count;
            int maxT = m.MaxTriangleID;
            // dual tree over the non-seam edges, the quarter turns psi
            Psi = new int[maxT]; var seen = new bool[maxT];
            foreach (int root in m.TriangleIndices()) {
                if (seen[root]) continue;
                seen[root] = true; var q = new Queue<int>(); q.Enqueue(root);
                while (q.Count > 0) {
                    int t = q.Dequeue(); Index3i te = m.GetTriEdges(t);
                    for (int k = 0; k < 3; ++k) {
                        int e = te[k]; if (seam.Contains(e)) continue;
                        Index2i et = m.GetEdgeT(e); int t2 = et.a == t ? et.b : et.a;
                        if (t2 == DMesh3.InvalidID || seen[t2]) continue;
                        seen[t2] = true; Psi[t2] = Psi[t] + (et.a == t ? im.PLift[e] : -im.PLift[e]); q.Enqueue(t2);
                    }
                }
            }
            // classes: union of corners over non-seam edges
            var parent = new int[3 * maxT]; for (int i = 0; i < parent.Length; ++i) parent[i] = i;
            Func<int, int> find = null; find = x => { while (parent[x] != x) { parent[x] = parent[parent[x]]; x = parent[x]; } return x; };
            Func<int, int, int> cornerOf = (t, v) => { Index3i tv = m.GetTriangle(t); for (int k = 0; k < 3; ++k) if (tv[k] == v) return 3 * t + k; return -1; };
            foreach (int e in m.EdgeIndices()) {
                if (seam.Contains(e)) continue;
                Index2i et = m.GetEdgeT(e); Index2i ev = m.GetEdgeV(e);
                for (int s = 0; s < 2; ++s) { int v = s == 0 ? ev.a : ev.b; int c1 = cornerOf(et.a, v), c2 = cornerOf(et.b, v); int r1 = find(c1), r2 = find(c2); if (r1 != r2) parent[r2] = r1; }
            }
            var classId = new Dictionary<int, int>(); ClassOfCorner = new int[3 * maxT];
            foreach (int t in m.TriangleIndices()) for (int k = 0; k < 3; ++k) { int r = find(3 * t + k); if (!classId.TryGetValue(r, out int c)) { c = classId.Count; classId[r] = c; } ClassOfCorner[3 * t + k] = c; }
            Classes = classId.Count;
            var seamList = seam.OrderBy(x => x).ToList();
            int nVar = 2 * (Classes + seamList.Count);
            var chol = new SparseCholesky(nVar);
            var rhs = new double[nVar];
            Func<int, int> X = c => 2 * c;                       // class c: u at 2c, v at 2c + 1
            Func<int, int> T = i => 2 * (Classes + i);           // seam edge i: translation
            // energy
            foreach (int t in m.TriangleIndices()) {
                Index3i tv = m.GetTriangle(t);
                Vector3d[] p = { m.GetVertex(tv.a) / h, m.GetVertex(tv.b) / h, m.GetVertex(tv.c) / h };
                Vector3d n = im.FaceNormal[t]; double area2 = (p[1] - p[0]).Cross(p[2] - p[0]).Length; double w = area2 / 2;
                if (!(w > 0)) { Failure = "degenerate face"; return false; }
                var g = new Vector3d[3]; for (int k = 0; k < 3; ++k) g[k] = n.Cross(p[(k + 2) % 3] - p[(k + 1) % 3]) / area2;
                double ang = im.Theta[t] - Psi[t] * (Math.PI / 2);
                Vector3d d = Math.Cos(ang) * im.RefDir[t] + Math.Sin(ang) * n.Cross(im.RefDir[t]);
                Vector3d dv = n.Cross(d);
                for (int a = 0; a < 3; ++a) {
                    int ca = ClassOfCorner[3 * t + a];
                    for (int b = a; b < 3; ++b) {
                        int cb = ClassOfCorner[3 * t + b]; double val = w * g[a].Dot(g[b]);
                        for (int c = 0; c < 2; ++c) { int ia = X(ca) + c, ib = X(cb) + c; if (a == b) chol.Add(ia, ia, val); else Madd(chol, ia, ib, val); }
                    }
                    rhs[X(ca)] += w * g[a].Dot(d); rhs[X(ca) + 1] += w * g[a].Dot(dv);
                }
            }
            // seam constraints as penalties: x_{a2} - R x_{a1} - T, same for b
            for (int i = 0; i < seamList.Count; ++i) {
                int e = seamList[i]; Index2i et = m.GetEdgeT(e), ev = m.GetEdgeV(e);
                int t1 = et.a, t2 = et.b;
                int p12 = im.PLift[e];
                int rho = p12 + Psi[t1] - Psi[t2];
                for (int s = 0; s < 2; ++s) {
                    int v = s == 0 ? ev.a : ev.b;
                    int A = X(ClassOfCorner[cornerOf(t2, v)]), B = X(ClassOfCorner[cornerOf(t1, v)]), C = T(i);
                    AddPenalty(chol, A, B, C, -rho * RotationSenseForTest, Penalty);
                }
            }
            // gauge: the first class at the origin
            chol.Add(0, 0, Penalty); chol.Add(1, 1, Penalty);
            if (!chol.Factorize()) { Failure = "factorization: " + chol.Error; return false; }
            var x = new double[nVar]; chol.Solve(rhs, x);
            CornerU = new double[3 * maxT]; CornerV = new double[3 * maxT];
            foreach (int t in m.TriangleIndices()) for (int k = 0; k < 3; ++k) { int c = ClassOfCorner[3 * t + k]; CornerU[3 * t + k] = x[X(c)]; CornerV[3 * t + k] = x[X(c) + 1]; }
            // seam residual
            MaxSeamResidual = 0;
            for (int i = 0; i < seamList.Count; ++i) {
                int e = seamList[i]; Index2i et = m.GetEdgeT(e), ev = m.GetEdgeV(e);
                int rho = im.PLift[e] + Psi[et.a] - Psi[et.b];
                for (int s = 0; s < 2; ++s) {
                    int v = s == 0 ? ev.a : ev.b; int c1 = cornerOf(et.a, v), c2 = cornerOf(et.b, v);
                    Rot(-rho * RotationSenseForTest, CornerU[c1], CornerV[c1], out double rx, out double ry);
                    double ex = CornerU[c2] - rx - x[T(i)], ey = CornerV[c2] - ry - x[T(i) + 1];
                    MaxSeamResidual = Math.Max(MaxSeamResidual, Math.Max(Math.Abs(ex), Math.Abs(ey)));
                }
            }
            // flips (exact orientation would use Orient2d; the spike counts the sign of the double determinant)
            FlippedFaces = 0; double fa = 0, ta = 0; Energy = 0;
            foreach (int t in m.TriangleIndices()) {
                double u0 = CornerU[3 * t], v0 = CornerV[3 * t];
                double det = (CornerU[3 * t + 1] - u0) * (CornerV[3 * t + 2] - v0) - (CornerV[3 * t + 1] - v0) * (CornerU[3 * t + 2] - u0);
                double area = m.GetTriArea(t) / (h * h); ta += area;
                if (!(det > 0)) { ++FlippedFaces; fa += area; }
            }
            FlippedAreaShare = ta > 0 ? fa / ta : 0;
            return true;
        }

        // a symmetric entry pair M[i,j] = M[j,i] = v (on the diagonal the two are one entry, twice v in total)
        static void Madd(SparseCholesky chol, int i, int j, double v) { if (i == j) chol.Add(i, i, 2 * v); else chol.Add(i, j, v); }

        // penalty * |A - R(q) B - C|^2 for two-vectors at variable offsets A, B, C
        static void AddPenalty(SparseCholesky chol, int A, int B, int C, int q, double w)
        {
            Rot(q, 1, 0, out double r00, out double r10); Rot(q, 0, 1, out double r01, out double r11);   // R = [[r00 r01],[r10 r11]]
            for (int c = 0; c < 2; ++c) { chol.Add(A + c, A + c, w); chol.Add(B + c, B + c, w); chol.Add(C + c, C + c, w); Madd(chol, A + c, C + c, -w); }
            // A-B block: -R, B-C block: R^T
            double[,] R = { { r00, r01 }, { r10, r11 } };
            for (int i = 0; i < 2; ++i) for (int j = 0; j < 2; ++j) {
                Madd(chol, A + i, B + j, -w * R[i, j]);
                Madd(chol, B + i, C + j, w * R[j, i]);
            }
        }
    }
}
