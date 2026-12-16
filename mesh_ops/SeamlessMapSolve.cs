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
        sealed class Acc
        {
            public readonly List<int> R = new List<int>(), C = new List<int>(); public readonly List<double> V = new List<double>();
            public void Add(int r, int c, double v) { R.Add(r); C.Add(c); V.Add(v); }
        }
        public double RoundedSeamResidual; public int RoundedSeamBad, RoundedFlipOnBadSeam;
        List<int> seamListF; Func<int, int, int> cornerOfF;
        Acc acc; double[] rhs0; int nVarSaved; int[] coneClassVars; int[] coneCanonVars; int firstTVar;
        public double RoundedFlippedAreaShare; public int RoundedFlippedFaces; public int RoundBatches; public double MaxRoundShift; public bool Rounded;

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
            var cones = new List<int>(); foreach (int v in m.VertexIndices()) if (im.IsCone(v)) cones.Add(v);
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
            Classes = classId.Count; cornerOfF = cornerOf;
            var seamList = seam.OrderBy(x => x).ToList(); seamListF = seamList;
            int nVar = 2 * (Classes + seamList.Count);
            var chol = new Acc();
            var rhs = new double[nVar];
            Func<int, int> X = c => 2 * c;                       // class c: u at 2c, v at 2c + 1
            Func<int, int> T = i => 2 * (Classes + i);           // seam edge i: translation
            // energy
            foreach (int t in m.TriangleIndices()) {
                Index3i tv = m.GetTriangle(t);
                Vector3d[] p = { m.GetVertex(tv.a) / h, m.GetVertex(tv.b) / h, m.GetVertex(tv.c) / h };
                Vector3d n = im.FaceNormal[t]; double area2 = (p[1] - p[0]).Cross(p[2] - p[0]).Length; double w = area2 / 2 * (FaceWeights == null ? 1.0 : FaceWeights[t]);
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
            acc = chol; rhs0 = (double[])rhs.Clone(); nVarSaved = nVar; firstTVar = 2 * Classes;
            var coneVars = new List<int>(); var coneSeen = new HashSet<int>(); var canon = new List<int>();
            foreach (int v in m.VertexIndices()) if (im.IsCone(v)) { int minC = int.MaxValue; foreach (int t in m.VtxTrianglesItr(v)) { int c = ClassOfCorner[cornerOf(t, v)]; minC = Math.Min(minC, c); if (coneSeen.Add(c)) { coneVars.Add(2 * c); coneVars.Add(2 * c + 1); } } canon.Add(2 * minC); }
            coneClassVars = coneVars.ToArray(); coneCanonVars = canon.ToArray();
            var x = SolveWith(null, null);
            if (x != null) { RecordCones(x, ConePosReal); ConePairsCloserReal = CloserPairs(ConePosReal); }
            if (x == null) { Failure = "factorization: " + lastError; return false; }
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
                if (!(det > 0)) { ++FlippedFaces; fa += area; LastRealFlipped.Add(t); }
            }
            FlippedAreaShare = ta > 0 ? fa / ta : 0;
            return true;
        }

        string lastError;
        double[] SolveWith(List<int> pinIdx, List<double> pinVal)
        {
            var sc = new SparseCholesky(nVarSaved);
            for (int i = 0; i < acc.R.Count; ++i) sc.Add(acc.R[i], acc.C[i], acc.V[i]);
            var b = (double[])rhs0.Clone();
            if (pinIdx != null) for (int i = 0; i < pinIdx.Count; ++i) { sc.Add(pinIdx[i], pinIdx[i], PinWeight); b[pinIdx[i]] += PinWeight * pinVal[i]; }
            if (!sc.Factorize()) { lastError = sc.Error; return null; }
            var x = new double[nVarSaved]; sc.Solve(b, x); return x;
        }
        public double PinWeight = 1e7;
        /// <summary> per face multiplier of the energy (null: 1); the stiffening of RoundWithStiffening </summary>
        public double[] FaceWeights;
        public int StiffeningRounds;

        /// <summary>
        /// MIQ-style stiffening: if the rounded map has more than maxFlippedArea of flipped area, the faces that flipped and their neighbours get ten times the
        /// weight (cumulatively) and the whole solve and rounding is run again, at most maxRounds times; returns the run with the least rounded flipped area.
        /// </summary>
        public static SeamlessMapSolve RoundWithStiffening(IntegerFieldMatching im, double h, int maxRounds = 3, double maxFlippedArea = 0.001)
        {
            DMesh3 m = im.Mesh; var w = new double[m.MaxTriangleID]; for (int i = 0; i < w.Length; ++i) w[i] = 1;
            SeamlessMapSolve best = null;
            for (int r = 0; r <= maxRounds; ++r) {
                var sm = new SeamlessMapSolve(im, h) { FaceWeights = (double[])w.Clone(), StiffeningRounds = r };
                if (!sm.Compute() || !sm.Round()) { if (best == null) best = sm; break; }
                if (best == null || !best.Rounded || sm.RoundedFlippedAreaShare < best.RoundedFlippedAreaShare) best = sm;
                if (sm.RoundedFlippedAreaShare <= maxFlippedArea || r == maxRounds) break;
                var bad = sm.LastRoundedFlipped; var up = new HashSet<int>();
                foreach (int t in bad) { up.Add(t); { Index3i nbs = m.GetTriNeighbourTris(t); for (int k = 0; k < 3; ++k) if (nbs[k] != DMesh3.InvalidID) up.Add(nbs[k]); } }
                foreach (int t in up) w[t] *= 10;
            }
            return best;
        }
        public List<int> LastRoundedFlipped = new List<int>();
        public List<int> LastRealFlipped = new List<int>();
        /// <summary> (u, v) of every cone class (a cone at a seam end has one class, in the one plane of the disc) of the real solve and of the rounded one; same order </summary>
        public List<double[]> ConePosReal = new List<double[]>(), ConePosRounded = new List<double[]>();
        /// <summary> the number of pairs of cone classes closer than 1 cell (max norm), in the real and in the rounded solve </summary>
        public int ConePairsCloserReal, ConePairsCloserRounded;
        static int CloserPairs(List<double[]> p) { int n = 0; for (int i = 0; i < p.Count; ++i) for (int j = i + 1; j < p.Count; ++j) if (Math.Max(Math.Abs(p[i][0] - p[j][0]), Math.Abs(p[i][1] - p[j][1])) < 1) ++n; return n; }
        void RecordCones(double[] x, List<double[]> into) { into.Clear(); foreach (int i in coneCanonVars) into.Add(new[] { x[i], x[i + 1] }); }
        public int ConeIdenticalRounded() { var seen = new HashSet<(long, long)>(); int d = 0; foreach (var p in ConePosRounded) if (!seen.Add(((long)Math.Round(p[0]), (long)Math.Round(p[1])))) ++d; return d; }

        /// <summary> stiffening on the REAL map first (flipped faces of the unrounded solve get ten times the weight, at most maxRounds times), then the rounding; the run with the least rounded flipped area of those is returned </summary>
        public static SeamlessMapSolve StiffenThenRound(IntegerFieldMatching im, double h, int maxRounds = 3, double maxFlippedArea = 0.001, int roundBatches = 16)
        {
            DMesh3 m = im.Mesh; var w = new double[m.MaxTriangleID]; for (int i = 0; i < w.Length; ++i) w[i] = 1;
            SeamlessMapSolve last = null;
            for (int r = 0; r <= maxRounds; ++r) {
                var sm = new SeamlessMapSolve(im, h) { FaceWeights = (double[])w.Clone(), StiffeningRounds = r };
                if (!sm.Compute()) return last ?? sm;
                last = sm;
                if (sm.FlippedAreaShare <= maxFlippedArea || r == maxRounds) break;
                var up = new HashSet<int>();
                foreach (int t in sm.LastRealFlipped) { up.Add(t); Index3i nbs = m.GetTriNeighbourTris(t); for (int k = 0; k < 3; ++k) if (nbs[k] != DMesh3.InvalidID) up.Add(nbs[k]); }
                foreach (int t in up) w[t] *= 10;
            }
            last.Round(roundBatches);
            return last;
        }

        /// <summary>
        /// S5 (simplest form): the cone classes' coordinates and then the seam translations are rounded to integers in at most 16 batches, the unknowns with the
        /// smallest rounding error first; after each batch the map is solved again with those unknowns pinned (a heavy penalty). Then the flips are counted again.
        /// </summary>
        public bool Round(int batches = 16)
        {
            if (acc == null) return false;
            var pinIdx = new List<int>(); var pinVal = new List<double>();
            var x = SolveWith(null, null); if (x == null) return false;
            var groups = new List<int[]> { coneClassVars, Enumerable.Range(firstTVar, nVarSaved - firstTVar).ToArray() };
            RoundBatches = 0; MaxRoundShift = 0;
            foreach (var g in groups) {
                var rest = g.Where(i => true).ToList();
                int nb = Math.Max(1, batches / 2);
                for (int b = 0; b < nb && rest.Count > 0; ++b) {
                    rest.Sort((i, j) => Math.Abs(x[i] - Math.Round(x[i])).CompareTo(Math.Abs(x[j] - Math.Round(x[j]))));
                    int take = b == nb - 1 ? rest.Count : (int)Math.Ceiling(rest.Count / (double)(nb - b));
                    for (int k = 0; k < take; ++k) { int i = rest[k]; double val = Math.Round(x[i]); MaxRoundShift = Math.Max(MaxRoundShift, Math.Abs(x[i] - val)); pinIdx.Add(i); pinVal.Add(val); }
                    rest.RemoveRange(0, take);
                    x = SolveWith(pinIdx, pinVal); if (x == null) return false;
                    ++RoundBatches;
                }
            }
            RecordCones(x, ConePosRounded); ConePairsCloserRounded = CloserPairs(ConePosRounded);
            double fa = 0, ta = 0; RoundedFlippedFaces = 0;
            foreach (int t in Mesh.TriangleIndices()) {
                double[] u = new double[3], v = new double[3];
                for (int k = 0; k < 3; ++k) { int c = ClassOfCorner[3 * t + k]; u[k] = x[2 * c]; v[k] = x[2 * c + 1]; }
                double det = (u[1] - u[0]) * (v[2] - v[0]) - (v[1] - v[0]) * (u[2] - u[0]);
                double area = Mesh.GetTriArea(t) / (h * h); ta += area;
                if (!(det > 0)) { ++RoundedFlippedFaces; fa += area; LastRoundedFlipped.Add(t); }
            }
            RoundedFlippedAreaShare = ta > 0 ? fa / ta : 0; Rounded = true;
            // spike: seam residual of the rounded solution (does the penalty hold after pinning?)
            RoundedSeamResidual = 0; RoundedSeamBad = 0; RoundedFlipOnBadSeam = 0; var badTri = new HashSet<int>();
            for (int i = 0; i < seamListF.Count; ++i) {
                int e = seamListF[i]; Index2i et = Mesh.GetEdgeT(e), ev = Mesh.GetEdgeV(e); int rho = im.PLift[e] + Psi[et.a] - Psi[et.b]; double worst = 0;
                for (int s2 = 0; s2 < 2; ++s2) {
                    int v = s2 == 0 ? ev.a : ev.b; int c1 = ClassOfCorner[cornerOfF(et.a, v)], c2 = ClassOfCorner[cornerOfF(et.b, v)];
                    Rot(-rho * RotationSenseForTest, x[2 * c1], x[2 * c1 + 1], out double rx, out double ry);
                    worst = Math.Max(worst, Math.Max(Math.Abs(x[2 * c2] - rx - x[2 * (Classes + i)]), Math.Abs(x[2 * c2 + 1] - ry - x[2 * (Classes + i) + 1])));
                }
                RoundedSeamResidual = Math.Max(RoundedSeamResidual, worst);
                if (worst > 0.05) { ++RoundedSeamBad; badTri.Add(et.a); badTri.Add(et.b); }
            }
            foreach (int t in LastRoundedFlipped) if (badTri.Contains(t)) ++RoundedFlipOnBadSeam;
            return true;
        }

        // a symmetric entry pair M[i,j] = M[j,i] = v (on the diagonal the two are one entry, twice v in total)
        static void Madd(Acc chol, int i, int j, double v) { if (i == j) chol.Add(i, i, 2 * v); else chol.Add(i, j, v); }

        // penalty * |A - R(q) B - C|^2 for two-vectors at variable offsets A, B, C
        static void AddPenalty(Acc chol, int A, int B, int C, int q, double w)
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
