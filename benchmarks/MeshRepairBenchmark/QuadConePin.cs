// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Linq;
using g3;
using gs;

// Cone-pin probe of the quad remesher (#2535, pre-registered in issue comment 7721341300). A throwaway research probe, not library code:
// does a real-valued seamless map with only the cone pins (no integers) exist without folds, and does IndexSum != chi of the
// CrossField come from folded vertex one-rings? Written from the papers (MIQ, Bommes, Zimmer, Kobbelt 2009, sections 4 and 5:
// vertex index from the angle defect and the period jumps, cut graph through the cones, seamless transitions; LSCM, Levy et al.
// 2002: conformal energy E_D - A). No library behaviour is changed.
//
// Steps per mesh:
//   1. CrossField on the input (default options: AlignCreases off, as the default path of QuadRemesher).
//   2. Vertex cones from the face field (MIQ 4.1): I(v) = (K(v) + sum of the period-wrapped field turns across the edges around v) / 2 pi,
//      in quarters; sum I = chi holds by construction (cp_vidx_sum). The face indices of the library (CrossField.FaceIndex) are reported
//      beside it (cp_fidx_*), and chi - IndexSum (cp_chi_minus_idx).
//   3. MeshDiscCut with RequiredVertices = the vertex cones (FeatureWeight 0).
//   4. The field is combed over a dual spanning tree of the cut disc; every seam edge gets the quarter turn k between its two sides.
//      cp_comb_resid counts interior non-tree edges of the disc whose turn is not 0 (0 on a consistent probe).
//   5. Two real solves on the cut mesh, seam constraints as edge vectors: (z_b' - z_a') = i^-k (z_b - z_a) (free translation per seam
//      edge, so no translation unknowns), imposed by a quadratic penalty of weight SeamWeight (not by substitution; cp_*_seam_err is the
//      largest relative violation):
//        lscm: the pre-registered one, LSCM energy (E_D - A) with two pins per component (fixes the similarity);
//        miq:  descriptive only, MIQ's field-aligned Poisson energy sum A_T |grad z - (X_T, Y_T)|^2 with the combed field, one pin per component.
//   6. Flipped triangles (uv signed area < 0), their 3D area share, uv-degenerate triangles; the pre-registered rule per map:
//      exists if flipped area share < 0.1 % AND flipped triangles < 1 % of the triangles (cp_lscm_ok / cp_miq_ok).
//   7. Folded one-rings of the input: a vertex whose projected one-ring (onto the CrossField vertex normal) has a triangle of non-positive
//      area (cp_fold_proj), or whose face normals span more than a hemisphere (cp_fold_hemi; tested with candidate directions: the vertex
//      normal, every face normal and every normalized sum of two: an over-count where the exact LP would find a direction).
//      cp_fold_sing: singular faces of the library field that touch a folded vertex.
//   8. Annihilation arms (pre-registered in issue comment 7722173463), A0 = steps 3-6 on the cones as they are. A1-R1, A1-R2 (rows
//      cp_a1r1_*, cp_a1r2_*): greedy matching of the closest +1/4, -1/4 cone pairs below R target edges (Dijkstra on edge lengths, interior
//      edges), one more period jump across every edge of the pair's path (removes both cones, the index sum stays chi), then the field step
//      with the integers fixed (MIQ 4) on the change only (Correction: a smooth per-face rotation, zero when no pair is annihilated, so such an
//      arm equals A0), the cones are recomputed from the new field (cp_*_cones_after, cp_*_cones_drift) and steps 3-6 run again.
//      Not measured: whether the annihilated pair was real geometry (a rim at a crease); the folded one-rings are the input's in every arm.
internal static class QuadConePin
{
    public static double SeamWeight = 1e4;

    static double Wrap4(double x)
    {
        // into (-pi/4, pi/4]
        double q = Math.PI / 2;
        x = x - q * Math.Floor(x / q + 0.5);
        if (x <= -Math.PI / 4) x += q;
        return x;
    }

    static int Mod4(int k) { return ((k % 4) + 4) % 4; }

    // angle of tangent direction d in the plane of normal n, measured from edge vector e (counterclockwise about n)
    static double EdgeAngle(Vector3d e, Vector3d n, Vector3d d) { return Math.Atan2(e.Cross(d).Dot(n), e.Dot(d)); }

    sealed class Quadratic
    {
        public int N; public int[] Free; public double[] Fixed; public SparseCholesky Chol; public double[] Rhs;
        public Quadratic(int n, Dictionary<int, double> pins)
        {
            N = n; Free = new int[n]; Fixed = new double[n]; int nf = 0;
            for (int i = 0; i < n; ++i) { if (pins.TryGetValue(i, out double v)) { Free[i] = -1; Fixed[i] = v; } else Free[i] = nf++; }
            Chol = new SparseCholesky(nf); Rhs = new double[nf];
        }
        // x^T A x gets v for i == j, 2 v x_i x_j for i != j
        public void Add(int i, int j, double v)
        {
            int fi = Free[i], fj = Free[j];
            if (fi >= 0 && fj >= 0) Chol.Add(fi, fj, v);
            else if (fi >= 0) Rhs[fi] -= v * Fixed[j];
            else if (fj >= 0) Rhs[fj] -= v * Fixed[i];
        }
        public void AddRhs(int i, double v) { if (Free[i] >= 0) Rhs[Free[i]] += v; }
        // w (sum c_k x_k)^2
        public void AddSquare(List<(int, double)> c, double w)
        {
            // merge repeated indices first (a seam tip: both sides are the same cut vertex), else a diagonal cross term is counted once instead of twice
            var mc = new SortedDictionary<int, double>();
            foreach (var (i, v) in c) { mc.TryGetValue(i, out double o); mc[i] = o + v; }
            var cc = mc.ToList();
            for (int a = 0; a < cc.Count; ++a) for (int b = a; b < cc.Count; ++b) Add(cc[a].Key, cc[b].Key, w * cc[a].Value * cc[b].Value);
        }
        public double[] Solve(out string err)
        {
            err = null;
            if (!Chol.Factorize()) { err = Chol.Error; return null; }
            var xf = new double[Rhs.Length]; Chol.Solve(Rhs, xf);
            var x = new double[N];
            for (int i = 0; i < N; ++i) x[i] = Free[i] >= 0 ? xf[Free[i]] : Fixed[i];
            return x;
        }
    }

    // AddSquare: the cross terms of (sum c x)^2 are 2 c_a c_b x_a x_b, which Add(a, b, c_a c_b) gives (x^T A x counts an off-diagonal twice).

    // negative controls (self-test only): deliberately wrong inputs the probe must flag
    internal sealed class Control
    {
        public bool ZeroSeamRotations;   // every seam transition gets k = 0: all cone angles removed (on a sphere no seamless map exists)
        public bool CutWithoutCones;     // the cut ignores the cones (RequiredVertices empty), the seams keep the field's k
        public Vector3d? DipoleA, DipoleB; // rotate the field by (arg(p - A) - arg(p - B)) / 4 in the xy plane: a +1/4, -1/4 cone pair
    }

    // angle of face t's field relative to the input edge (A, B), oriented from the lower id to the higher
    static double Alpha(DMesh3 m, Vector3d[] nrm, Vector3d[] dir, int t, int A, int B)
    {
        int lo = Math.Min(A, B), hi = Math.Max(A, B);
        return EdgeAngle(m.GetVertex(hi) - m.GetVertex(lo), nrm[t], dir[t]);
    }

    // vertex indices in quarters (MIQ 4.1, with the Levi-Civita transport by unfolding across each edge); 0 at boundary and isolated vertices
    static int[] VertexIndex(DMesh3 m, Vector3d[] nrm, Vector3d[] dir, double[] angSum, out double worstRes, out int sum4)
    {
        int MV = m.MaxVertexID; var D = new double[MV];
        foreach (int t in m.TriangleIndices()) {
            Index3i tv = m.GetTriangle(t); Index3i nb = m.GetTriNeighbourTris(t);
            for (int k = 0; k < 3; ++k) {
                int v = tv[k], b = tv[(k + 2) % 3];
                // the counterclockwise next edge around v is (v, b): edge index (k + 2) % 3 of t, (b, v)
                int g = nb[(k + 2) % 3]; if (g < 0) continue;
                D[v] += Wrap4(Alpha(m, nrm, dir, g, b, v) - Alpha(m, nrm, dir, t, b, v));
            }
        }
        var idx = new int[MV]; worstRes = 0; sum4 = 0;
        foreach (int v in m.VertexIndices()) {
            if (m.IsBoundaryVertex(v) || m.GetVtxEdgeCount(v) == 0) continue;
            double i4 = (2 * Math.PI - angSum[v] + D[v]) / (Math.PI / 2);
            int r4 = (int)Math.Round(i4); worstRes = Math.Max(worstRes, Math.Abs(i4 - r4)); sum4 += r4; idx[v] = r4;
        }
        return idx;
    }

    // shortest paths along mesh edges (Dijkstra on edge lengths) from the seeds, only distances below radius; interiorOnly: input boundary edges are not used
    static double[] Dijkstra(DMesh3 m, IEnumerable<int> seeds, double radius, bool interiorOnly, out int[] pred)
    {
        int MV = m.MaxVertexID; var d = new double[MV]; pred = new int[MV];
        for (int i = 0; i < MV; ++i) { d[i] = double.PositiveInfinity; pred[i] = -1; }
        var q = new SortedSet<(double, int)>();
        foreach (int s in seeds) if (d[s] > 0) { if (!double.IsInfinity(d[s])) q.Remove((d[s], s)); d[s] = 0; q.Add((0, s)); }
        while (q.Count > 0) {
            var (du, u) = q.Min; q.Remove(q.Min);
            foreach (int eid in m.VtxEdgesItr(u)) {
                if (interiorOnly && m.IsBoundaryEdge(eid)) continue;
                Index2i ev = m.GetEdgeV(eid); int w = ev.a == u ? ev.b : ev.a;
                double nd = du + m.GetVertex(u).Distance(m.GetVertex(w));
                if (nd < d[w] && nd < radius) { if (!double.IsInfinity(d[w])) q.Remove((d[w], w)); d[w] = nd; pred[w] = u; q.Add((nd, w)); }
            }
        }
        return d;
    }

    // the field step with the integers fixed (MIQ section 4: with the period jumps fixed the smoothest field is a linear least squares), applied to the
    // change only: per face a rotation psi minimising sum over interior edges (psi_b - psi_a - delta_e pi/2)^2, delta_e the added period jumps
    // (GetEdgeT a -> b); faces with a boundary edge are held at psi = 0 (weight 1000, the boundary alignment of the CrossField stays), one face
    // per closed dual component is pinned. delta = 0 gives psi = 0, so an arm without annihilated pairs is A0 bit for bit.
    static double[] Correction(DMesh3 m, Dictionary<int, int> delta)
    {
        int MT = m.MaxTriangleID; var tix = new int[MT]; int nT = 0;
        for (int i = 0; i < MT; ++i) tix[i] = -1;
        foreach (int t in m.TriangleIndices()) tix[t] = nT++;
        var psi = new double[MT];
        if (delta.Count == 0) return psi;
        var comp = new int[MT]; for (int i = 0; i < MT; ++i) comp[i] = -1;
        var pins = new Dictionary<int, double>();
        foreach (int t0 in m.TriangleIndices()) {
            if (comp[t0] >= 0) continue;
            comp[t0] = t0; bool hasBoundary = false; var st = new Stack<int>(); st.Push(t0);
            while (st.Count > 0) {
                int t = st.Pop(); Index3i nb = m.GetTriNeighbourTris(t);
                for (int j = 0; j < 3; ++j) { int g = nb[j]; if (g < 0) { hasBoundary = true; continue; } if (comp[g] < 0) { comp[g] = t0; st.Push(g); } }
            }
            if (!hasBoundary) pins[tix[t0]] = 0;
        }
        var Q = new Quadratic(nT, pins);
        foreach (int eid in m.EdgeIndices()) {
            Index2i et = m.GetEdgeT(eid); if (et.b < 0) continue;
            delta.TryGetValue(eid, out int dl); double d = dl * (Math.PI / 2);
            Q.AddSquare(new List<(int, double)> { (tix[et.b], 1), (tix[et.a], -1) }, 1);
            Q.AddRhs(tix[et.b], d); Q.AddRhs(tix[et.a], -d);
        }
        foreach (int t in m.TriangleIndices()) {
            Index3i nb = m.GetTriNeighbourTris(t);
            if (nb.a < 0 || nb.b < 0 || nb.c < 0) Q.AddSquare(new List<(int, double)> { (tix[t], 1) }, 1000);
        }
        var x = Q.Solve(out string err);
        if (x == null) return null;
        foreach (int t in m.TriangleIndices()) psi[t] = x[tix[t]];
        return psi;
    }

    static double MeanEdge(DMesh3 m)
    {
        double s = 0; int n = 0;
        foreach (int eid in m.EdgeIndices()) { Index2i ev = m.GetEdgeV(eid); s += m.GetVertex(ev.a).Distance(m.GetVertex(ev.b)); n++; }
        return n > 0 ? s / n : 1;
    }

    // annihilation arms (pre-registered in issue comment 7722173463): A1-R1, A1-R2
    public static readonly int[] ArmRadii = { 1, 2 };

    // targetEdge: the quad target edge length (the unit of R); 0: the mean edge length of the input
    public static void Run(DMesh3 input, Dictionary<string, object> r, int seamSign = 1, Control ctl = null, double targetEdge = 0)
    {
        var sw = Stopwatch.StartNew();
        DMesh3 m = new DMesh3(input, true, false, false, false);
        int V = m.VertexCount, E = m.EdgeCount, F = m.TriangleCount; int chi = V - E + F;
        r["cp_V"] = V; r["cp_F"] = F; r["cp_chi"] = chi; r["cp_closed"] = m.IsClosed();
        var cf = new CrossField(m);
        var st = cf.Compute();
        r["cp_field"] = st.ToString();
        if (st != CrossFieldStatus.Success) { r["cp_status"] = "field_failed"; return; }
        r["cp_idx_sum"] = cf.IndexSum; r["cp_chi_minus_idx"] = chi - cf.IndexSum;
        int fp = 0, fn = 0, fo = 0; foreach (int t in cf.SingularFaces) { int ix = cf.FaceIndex(t); if (ix == 1) fp++; else if (ix == -1) fn++; else fo++; }
        r["cp_fidx_pos"] = fp; r["cp_fidx_neg"] = fn; r["cp_fidx_other"] = fo;

        // ---- face normals and field directions (degenerate faces borrow by transport from a neighbour)
        int MT = m.MaxTriangleID;
        var nrm = new Vector3d[MT]; var dir = new Vector3d[MT]; var has = new bool[MT];
        double totalArea = 0; var area = new double[MT];
        foreach (int t in m.TriangleIndices()) {
            Index3i tv = m.GetTriangle(t);
            Vector3d a = m.GetVertex(tv.a), b = m.GetVertex(tv.b), c = m.GetVertex(tv.c);
            Vector3d cr = (b - a).Cross(c - a); double l = cr.Length; area[t] = 0.5 * l; totalArea += area[t];
            Vector3d n = l > 0 ? cr / l : Vector3d.Zero;
            if (!(n.LengthSquared > 0.5)) { n = cf.VertexNormal(tv.a) + cf.VertexNormal(tv.b) + cf.VertexNormal(tv.c); n = n.Length > 0 ? n.Normalized : Vector3d.AxisZ; }
            nrm[t] = n;
            Vector3d d = cf.FaceDirection(t, 0); d = d - d.Dot(n) * n;
            if (d.Length > 1e-12) { dir[t] = d.Normalized; has[t] = true; }
        }
        // fill missing directions by transport across an edge (angle to the shared edge kept)
        for (bool changed = true; changed;) {
            changed = false;
            foreach (int t in m.TriangleIndices()) {
                if (has[t]) continue;
                Index3i nb = m.GetTriNeighbourTris(t); Index3i tv = m.GetTriangle(t);
                for (int j = 0; j < 3; ++j) {
                    int g = nb[j]; if (g < 0 || !has[g]) continue;
                    Vector3d e = (m.GetVertex(tv[(j + 1) % 3]) - m.GetVertex(tv[j])).Normalized;
                    double al = EdgeAngle(e, nrm[g], dir[g]);
                    dir[t] = Math.Cos(al) * e + Math.Sin(al) * nrm[t].Cross(e); has[t] = true; changed = true; break;
                }
            }
        }
        if (ctl != null && ctl.DipoleA.HasValue) {
            Vector3d A = ctl.DipoleA.Value, B = ctl.DipoleB.Value;
            foreach (int t in m.TriangleIndices()) {
                if (!has[t]) continue;
                Vector3d c = m.GetTriCentroid(t);
                double th = (Math.Atan2(c.y - A.y, c.x - A.x) - Math.Atan2(c.y - B.y, c.x - B.x)) / 4;
                dir[t] = (Math.Cos(th) * dir[t] + Math.Sin(th) * nrm[t].Cross(dir[t])).Normalized;
            }
        }
        int noDir = m.TriangleIndices().Count(t => !has[t]);
        r["cp_nodir"] = noDir;
        foreach (int t in m.TriangleIndices()) if (!has[t]) { Index3i tv = m.GetTriangle(t); dir[t] = (m.GetVertex(tv.b) - m.GetVertex(tv.a)).Normalized; }

        // ---- folded one-rings
        int foldProj = 0, foldHemi = 0, folded = 0; var isFolded = new bool[m.MaxVertexID];
        foreach (int v in m.VertexIndices()) {
            if (!cf.HasField(v)) continue;
            Vector3d N = cf.VertexNormal(v);
            var ns = new List<Vector3d>(); bool proj = false;
            foreach (int t in m.VtxTrianglesItr(v)) {
                Index3i tv = m.GetTriangle(t);
                Vector3d cr = (m.GetVertex(tv.b) - m.GetVertex(tv.a)).Cross(m.GetVertex(tv.c) - m.GetVertex(tv.a));
                if (!(cr.Dot(N) > 0)) proj = true;
                if (cr.Length > 0) ns.Add(cr.Normalized);
            }
            bool hemi = true;
            var cands = new List<Vector3d> { N }; cands.AddRange(ns);
            for (int i = 0; i < ns.Count; ++i) for (int j = i + 1; j < ns.Count; ++j) { Vector3d s = ns[i] + ns[j]; if (s.Length > 1e-12) cands.Add(s.Normalized); }
            foreach (Vector3d c in cands) { bool all = true; foreach (Vector3d n in ns) if (!(n.Dot(c) > 1e-12)) { all = false; break; } if (all) { hemi = false; break; } }
            if (ns.Count == 0) hemi = false;
            if (proj) foldProj++; if (hemi) foldHemi++;
            if (proj || hemi) { folded++; isFolded[v] = true; }
        }
        r["cp_fold_proj"] = foldProj; r["cp_fold_hemi"] = foldHemi; r["cp_fold_rings"] = folded;
        { int fs = 0; foreach (int t in cf.SingularFaces) { Index3i tv = m.GetTriangle(t); if (isFolded[tv.a] || isFolded[tv.b] || isFolded[tv.c]) fs++; } r["cp_fold_sing"] = fs; }

        // ---- vertex cones (MIQ 4.1)
        int MV = m.MaxVertexID;
        var angSum = new double[MV];
        foreach (int t in m.TriangleIndices()) {
            Index3i tv = m.GetTriangle(t);
            for (int k = 0; k < 3; ++k) {
                int v = tv[k], a = tv[(k + 1) % 3], b = tv[(k + 2) % 3];
                Vector3d p = m.GetVertex(v);
                Vector3d ea = m.GetVertex(a) - p, eb = m.GetVertex(b) - p;
                angSum[v] += Math.Atan2(ea.Cross(eb).Length, ea.Dot(eb));
            }
        }
        int[] idx0 = VertexIndex(m, nrm, dir, angSum, out double worstRes, out int vsum4);
        var cones = new List<int>(); int cp = 0, cn = 0, co = 0;
        foreach (int v in m.VertexIndices()) { int r4 = idx0[v]; if (r4 == 0) continue; cones.Add(v); if (r4 == 1) cp++; else if (r4 == -1) cn++; else co++; }
        r["cp_cones_pos"] = cp; r["cp_cones_neg"] = cn; r["cp_cones_other"] = co; r["cp_vidx_sum"] = vsum4 / 4.0; r["cp_vidx_res"] = worstRes;

        // ---- arm A0: the cones of the field as they are (pre-registered in comment 7721341300)
        string err0 = MapAndSolve(m, nrm, dir, area, totalArea, cones, "cp_", r, seamSign, ctl);
        if (err0 != null) { r["cp_status"] = err0; return; }

        // ---- arms A1-R: greedy annihilation of the closest opposite-sign (+1/4, -1/4) cone pairs below R target edges along the surface
        double h = targetEdge > 0 ? targetEdge : MeanEdge(m);
        r["cp_arm_h"] = h;
        // distance to the nearest crease (dihedral angle above 30 degrees, the CrossField default CreaseAngleDegrees), all edges
        double creaseCos = Math.Cos(30 * Math.PI / 180); var creaseSeeds = new List<int>();
        foreach (int eid in m.EdgeIndices()) { Index2i et = m.GetEdgeT(eid); if (et.b < 0) continue; if (nrm[et.a].Dot(nrm[et.b]) < creaseCos) { Index2i ev = m.GetEdgeV(eid); creaseSeeds.Add(ev.a); creaseSeeds.Add(ev.b); } }
        double[] creaseDist = Dijkstra(m, creaseSeeds, double.PositiveInfinity, false, out _);
        // candidate pairs within the largest radius, each with its shortest path (interior edges only, so every path edge has a dual edge)
        double rMax = ArmRadii.Max() * h;
        var cand = new List<(double d, int a, int b, List<int> path)>();
        var negSet = new HashSet<int>(cones.Where(v => idx0[v] == -1));
        foreach (int a in cones.Where(v => idx0[v] == 1)) {
            double[] dist = Dijkstra(m, new[] { a }, rMax, true, out int[] pred);
            foreach (int b in negSet) {
                if (!(dist[b] < rMax)) continue;
                var path = new List<int>(); for (int v = b; v >= 0; v = pred[v]) path.Add(v); path.Reverse();
                cand.Add((dist[b], a, b, path));
            }
        }
        cand = cand.OrderBy(c => c.d).ThenBy(c => c.a).ThenBy(c => c.b).ToList();
        foreach (int R in ArmRadii) {
            string P = "cp_a1r" + R + "_";
            var used = new HashSet<int>(); var delta = new Dictionary<int, int>(); var creaseList = new List<double>(); int pairs = 0;
            foreach (var c in cand) {
                if (!(c.d < R * h) || used.Contains(c.a) || used.Contains(c.b)) continue;
                used.Add(c.a); used.Add(c.b); pairs++;
                creaseList.Add(Math.Min(creaseDist[c.a], creaseDist[c.b]) / h);
                // one more period jump across every path edge (x, y): in the face where the edge runs y -> x, the turn to its neighbour loses pi/2,
                // so I(x) drops by one and I(y) rises by one; along the path from the +1/4 cone a to the -1/4 cone b only a and b change
                for (int i = 0; i + 1 < c.path.Count; ++i) {
                    int x = c.path[i], y = c.path[i + 1]; int eid = m.FindEdge(x, y); Index2i et = m.GetEdgeT(eid);
                    Index3i ta = m.GetTriangle(et.a); bool inA = false;
                    for (int j = 0; j < 3; ++j) if (ta[j] == y && ta[(j + 1) % 3] == x) inA = true;
                    delta.TryGetValue(eid, out int o); delta[eid] = o + (inA ? 1 : -1);
                }
            }
            r[P + "pairs"] = pairs; r[P + "cones_before"] = cones.Count;
            r[P + "crease_dist"] = string.Join(",", creaseList.Select(z => double.IsInfinity(z) ? "inf" : z.ToString("G3", System.Globalization.CultureInfo.InvariantCulture)));
            var cl = creaseList.OrderBy(z => z).ToList();
            r[P + "crease_dist_med"] = cl.Count == 0 ? -1 : (double.IsInfinity(cl[cl.Count / 2]) ? -2 : cl[cl.Count / 2]);
            r[P + "fold_rings"] = folded;   // folded one-rings are a property of the input mesh: the same in every arm
            double[] psi = Correction(m, delta);
            if (psi == null) { r[P + "status"] = "field_solve_failed"; continue; }
            var dirA = new Vector3d[MT]; double psiMax = 0;
            foreach (int t in m.TriangleIndices()) { double s = psi[t]; psiMax = Math.Max(psiMax, Math.Abs(s)); dirA[t] = s == 0 ? dir[t] : (Math.Cos(s) * dir[t] + Math.Sin(s) * nrm[t].Cross(dir[t])).Normalized; }
            r[P + "psi_max_deg"] = psiMax * 180 / Math.PI;
            int[] idxA = VertexIndex(m, nrm, dirA, angSum, out double resA, out int sumA);
            var conesA = new List<int>(); int ap = 0, an = 0, ao = 0;
            foreach (int v in m.VertexIndices()) { int r4 = idxA[v]; if (r4 == 0) continue; conesA.Add(v); if (r4 == 1) ap++; else if (r4 == -1) an++; else ao++; }
            r[P + "cones_after"] = conesA.Count; r[P + "cones_pos"] = ap; r[P + "cones_neg"] = an; r[P + "cones_other"] = ao;
            r[P + "cones_drift"] = conesA.Count - (cones.Count - 2 * pairs);   // 0 unless the re-derived field moved or split other cones
            r[P + "chi_minus_vidx"] = chi - sumA / 4.0; r[P + "vidx_res"] = resA;
            string errA = MapAndSolve(m, nrm, dirA, area, totalArea, conesA, P, r, seamSign, ctl);
            r[P + "status"] = errA ?? "ok";
        }
        r["cp_status"] = "ok"; r["cp_ms"] = sw.ElapsedMilliseconds;
    }

    // cut, combing, seams and the two real solves of one arm; row keys with prefix P ("cp_" for A0). Returns null, or the cut failure.
    static string MapAndSolve(DMesh3 m, Vector3d[] nrm, Vector3d[] dir, double[] area, double totalArea, List<int> cones, string P, Dictionary<string, object> r, int seamSign, Control ctl)
    {
        int MT = m.MaxTriangleID;
        Func<int, int, int, double> alpha = (t, A, B) => Alpha(m, nrm, dir, t, A, B);
        // ---- cut
        var cut = new MeshDiscCut(m) { RequiredVertices = ctl != null && ctl.CutWithoutCones ? new List<int>() : cones, FeatureWeight = 0 };
        if (!cut.Compute()) return "cut_failed: " + cut.Error;
        DMesh3 cm = cut.CutMesh; int[] c2v = cut.CutToInputVertex, c2t = cut.CutToInputTriangle;
        r[P + "genus"] = cut.Genus; r[P + "seam_len_rel"] = cut.SeamLength / Math.Max(1e-300, m.GetBounds().DiagonalLength);
        var t2c = new int[MT]; for (int i = 0; i < MT; ++i) t2c[i] = -1;
        foreach (int c in cm.TriangleIndices()) t2c[c2t[c]] = c;

        // ---- combing over a dual spanning tree of the disc
        int CT = cm.MaxTriangleID; var rot = new int[CT]; var seen = new bool[CT]; var treeEdge = new HashSet<long>();
        Func<int, int, int, double> calpha = (c, A, B) => alpha(c2t[c], A, B) + rot[c] * (Math.PI / 2);
        foreach (int c0 in cm.TriangleIndices()) {
            if (seen[c0]) continue;
            seen[c0] = true; var q = new Queue<int>(); q.Enqueue(c0);
            while (q.Count > 0) {
                int c = q.Dequeue(); Index3i nb = cm.GetTriNeighbourTris(c); Index3i tv = cm.GetTriangle(c);
                for (int j = 0; j < 3; ++j) {
                    int g = nb[j]; if (g < 0 || seen[g]) continue;
                    int A = c2v[tv[j]], B = c2v[tv[(j + 1) % 3]];
                    int k = (int)Math.Round((calpha(g, A, B) - calpha(c, A, B)) / (Math.PI / 2));
                    rot[g] = Mod4(-k); seen[g] = true; q.Enqueue(g);
                    treeEdge.Add(Math.Min(c, g) * (long)CT + Math.Max(c, g));
                }
            }
        }
        int combResid = 0;
        foreach (int eid in cm.EdgeIndices()) {
            Index2i et = cm.GetEdgeT(eid); if (et.b < 0) continue;
            if (treeEdge.Contains(Math.Min(et.a, et.b) * (long)CT + Math.Max(et.a, et.b))) continue;
            Index2i ev = cm.GetEdgeV(eid); int A = c2v[ev.a], B = c2v[ev.b];
            int k = Mod4((int)Math.Round((calpha(et.b, A, B) - calpha(et.a, A, B)) / (Math.PI / 2)));
            if (k != 0) combResid++;
        }
        r[P + "comb_resid"] = combResid;

        // ---- seam constraints: (a1, b1) on side c1, (a2, b2) on side c2, same input vertices (A, B)
        var seams = new List<(int a1, int b1, int a2, int b2, int k)>(); var seamHist = new int[4];
        foreach (int c in cm.TriangleIndices()) {
            Index3i nb = cm.GetTriNeighbourTris(c); Index3i tv = cm.GetTriangle(c);
            int t = c2t[c]; Index3i inb = m.GetTriNeighbourTris(t); Index3i itv = m.GetTriangle(t);
            for (int j = 0; j < 3; ++j) {
                if (nb[j] >= 0) continue;
                int a1 = tv[j], b1 = tv[(j + 1) % 3]; int A = c2v[a1], B = c2v[b1];
                // the input edge (A, B) in t and the triangle across it
                int tj = -1; for (int jj = 0; jj < 3; ++jj) if (itv[jj] == A && itv[(jj + 1) % 3] == B) tj = jj;
                if (tj < 0 || inb[tj] < 0) continue;            // an input boundary edge
                int c2 = t2c[inb[tj]]; if (c2 < 0 || c2 <= c) continue;
                Index3i tv2 = cm.GetTriangle(c2); int a2 = -1, b2 = -1;
                for (int jj = 0; jj < 3; ++jj) { if (c2v[tv2[jj]] == A) a2 = tv2[jj]; if (c2v[tv2[jj]] == B) b2 = tv2[jj]; }
                if (a2 < 0 || b2 < 0) continue;
                int k = Mod4((int)Math.Round((calpha(c2, A, B) - calpha(c, A, B)) / (Math.PI / 2)));
                if (ctl != null && ctl.ZeroSeamRotations) k = 0;
                seams.Add((a1, b1, a2, b2, k)); seamHist[k]++;
            }
        }
        r[P + "seam_edges"] = seams.Count; r[P + "seam_rot"] = string.Join(",", seamHist);

        // ---- components of the cut mesh and pins
        int CV = cm.MaxVertexID; var comp = new int[CV]; for (int i = 0; i < CV; ++i) comp[i] = -1; int ncomp = 0;
        foreach (int v0 in cm.VertexIndices()) {
            if (comp[v0] >= 0) continue; var stck = new Stack<int>(); stck.Push(v0); comp[v0] = ncomp;
            while (stck.Count > 0) { int v = stck.Pop(); foreach (int w in cm.VtxVerticesItr(v)) if (comp[w] < 0) { comp[w] = ncomp; stck.Push(w); } }
            ncomp++;
        }
        var pinA = new int[ncomp]; var pinB = new int[ncomp];
        for (int c = 0; c < ncomp; ++c) {
            var vs = cm.VertexIndices().Where(v => comp[v] == c).ToList();
            var inner = vs.Where(v => !cm.IsBoundaryVertex(v)).ToList(); if (inner.Count < 2) inner = vs;
            Func<int, int> far = s => { int best = s; double bd = -1; foreach (int v in inner) { double d = cm.GetVertex(v).DistanceSquared(cm.GetVertex(s)); if (d > bd) { bd = d; best = v; } } return best; };
            int b0 = far(inner[0]); int a0 = far(b0); pinA[c] = a0; pinB[c] = b0;
        }

        // ---- cotangents of the cut mesh
        var cots = new Dictionary<int, Vector3d>();
        foreach (int c in cm.TriangleIndices()) {
            Index3i tv = cm.GetTriangle(c);
            Vector3d p0 = cm.GetVertex(tv.a), p1 = cm.GetVertex(tv.b), p2 = cm.GetVertex(tv.c);
            double a2 = (p1 - p0).Cross(p2 - p0).Length;
            double maxL = Math.Max((p1 - p0).LengthSquared, Math.Max((p2 - p0).LengthSquared, (p2 - p1).LengthSquared));
            Vector3d cot;
            if (a2 > 1e-12 * maxL) cot = new Vector3d((p1 - p0).Dot(p2 - p0) / a2, (p2 - p1).Dot(p0 - p1) / a2, (p0 - p2).Dot(p1 - p2) / a2);
            else if (!ParamMesh.MollifiedCotangents(p0, p1, p2, out cot)) cot = Vector3d.Zero;
            cots[c] = cot;
        }

        foreach (string mode in new[] { "lscm", "miq" }) {
            var pins = new Dictionary<int, double>();
            for (int c = 0; c < ncomp; ++c) {
                pins[2 * pinA[c]] = 0; pins[2 * pinA[c] + 1] = 0;
                if (mode == "lscm") { pins[2 * pinB[c]] = cm.GetVertex(pinA[c]).Distance(cm.GetVertex(pinB[c])); pins[2 * pinB[c] + 1] = 0; }
            }
            var Q = new Quadratic(2 * CV, pins);
            foreach (int c in cm.TriangleIndices()) {
                Index3i tv = cm.GetTriangle(c); Vector3d cot = cots[c];
                for (int j = 0; j < 3; ++j) {
                    int a = tv[(j + 1) % 3], b = tv[(j + 2) % 3]; double w = 0.5 * cot[j];
                    for (int d = 0; d < 2; ++d) Q.AddSquare(new List<(int, double)> { (2 * a + d, 1), (2 * b + d, -1) }, w);
                }
                if (mode == "lscm") {
                    // minus the signed uv area times 2: -(u_a v_b - u_b v_a) per directed edge
                    for (int j = 0; j < 3; ++j) { int a = tv[j], b = tv[(j + 1) % 3]; Q.Add(2 * a, 2 * b + 1, -0.5); Q.Add(2 * b, 2 * a + 1, 0.5); }
                } else {
                    int t = c2t[c]; Vector3d n = nrm[t];
                    Vector3d X = dir[t]; for (int s = 0; s < rot[c]; ++s) X = n.Cross(X);
                    Vector3d Y = n.Cross(X);
                    for (int k = 0; k < 3; ++k) {
                        Vector3d ek = cm.GetVertex(tv[(k + 2) % 3]) - cm.GetVertex(tv[(k + 1) % 3]);
                        Vector3d g = n.Cross(ek);  // = 2 A grad phi_k
                        Q.AddRhs(2 * tv[k], 0.5 * g.Dot(X)); Q.AddRhs(2 * tv[k] + 1, 0.5 * g.Dot(Y));
                    }
                }
            }
            // seams: (z_b2 - z_a2) - i^(-k) (z_b1 - z_a1) = 0 (seamSign = -1: the wrong rotation direction, for the self-test)
            foreach (var s in seams) {
                int mrot = Mod4(-seamSign * s.k);
                // R^mrot applied to (du, dv): coefficient of (du, dv) in the rotated x and y
                double rxu, rxv, ryu, ryv;
                switch (mrot) { case 0: rxu = 1; rxv = 0; ryu = 0; ryv = 1; break; case 1: rxu = 0; rxv = -1; ryu = 1; ryv = 0; break; case 2: rxu = -1; rxv = 0; ryu = 0; ryv = -1; break; default: rxu = 0; rxv = 1; ryu = -1; ryv = 0; break; }
                Q.AddSquare(new List<(int, double)> { (2 * s.b2, 1), (2 * s.a2, -1), (2 * s.b1, -rxu), (2 * s.a1, rxu), (2 * s.b1 + 1, -rxv), (2 * s.a1 + 1, rxv) }, SeamWeight);
                Q.AddSquare(new List<(int, double)> { (2 * s.b2 + 1, 1), (2 * s.a2 + 1, -1), (2 * s.b1, -ryu), (2 * s.a1, ryu), (2 * s.b1 + 1, -ryv), (2 * s.a1 + 1, ryv) }, SeamWeight);
            }
            var x = Q.Solve(out string err);
            string p = P + mode + "_";
            if (x == null) { r[p + "status"] = "solve_failed: " + err; continue; }
            if (x.Any(z => double.IsNaN(z) || double.IsInfinity(z))) { r[p + "status"] = "not_finite"; continue; }
            r[p + "status"] = "ok";
            // flips
            int flipped = 0, degen = 0, total = 0; double flipArea = 0, sumUV = 0, sumAbsUV = 0;
            var uvA = new Dictionary<int, double>();
            foreach (int c in cm.TriangleIndices()) {
                Index3i tv = cm.GetTriangle(c);
                double ua = x[2 * tv.a], va = x[2 * tv.a + 1], ub = x[2 * tv.b], vb = x[2 * tv.b + 1], uc = x[2 * tv.c], vc = x[2 * tv.c + 1];
                double s2 = (ub - ua) * (vc - va) - (uc - ua) * (vb - va);
                uvA[c] = s2; sumUV += s2; sumAbsUV += Math.Abs(s2); total++;
            }
            double tiny = 1e-12 * sumAbsUV / Math.Max(1, total);
            foreach (var kv in uvA) {
                if (kv.Value < 0) { flipped++; flipArea += area[c2t[kv.Key]]; }
                if (Math.Abs(kv.Value) <= tiny) degen++;
            }
            double seamErr = 0;
            foreach (var s in seams) {
                Vector2d d1 = new Vector2d(x[2 * s.b1] - x[2 * s.a1], x[2 * s.b1 + 1] - x[2 * s.a1 + 1]), d2 = new Vector2d(x[2 * s.b2] - x[2 * s.a2], x[2 * s.b2 + 1] - x[2 * s.a2 + 1]);
                for (int q = 0; q < Mod4(-seamSign * s.k); ++q) d1 = new Vector2d(-d1.y, d1.x);
                seamErr = Math.Max(seamErr, (d2 - d1).Length / Math.Max(1e-300, Math.Max(d1.Length, d2.Length)));
            }
            double share = totalArea > 0 ? flipArea / totalArea : 0;
            // area scale spread: log10 of the ratio of the 99th to the 1st percentile of |uv area| / 3D area (conformal distortion near cones)
            var ratios = uvA.Where(kv => area[c2t[kv.Key]] > 0).Select(kv => Math.Abs(kv.Value) / (2 * area[c2t[kv.Key]])).Where(z => z > 0).OrderBy(z => z).ToList();
            double spread = ratios.Count > 0 ? Math.Log10(ratios[(int)(0.99 * (ratios.Count - 1))] / ratios[(int)(0.01 * (ratios.Count - 1))]) : double.PositiveInfinity;
            r[p + "scale_spread"] = spread;
            // a valid seamless map: the pre-registered flip rule AND the seams met AND not collapsed (degenerate < 1 %)
            r[p + "valid"] = share < 0.001 && flipped < 0.01 * total && seamErr < 1e-2 && degen < 0.01 * total;
            r[p + "flipped"] = flipped; r[p + "flip_tri_share"] = total > 0 ? flipped / (double)total : 0; r[p + "flip_area_share"] = share;
            r[p + "degen"] = degen; r[p + "mirrored"] = sumUV < 0; r[p + "seam_err"] = seamErr;
            r[p + "ok"] = share < 0.001 && flipped < 0.01 * total;
        }
        return null;
    }

    // ---------------------------------------------------------------- procedural controls

    // a closed polycube surface of the voxel set, each voxel face split into s x s squares (two triangles each), welded
    internal static DMesh3 Polycube(HashSet<(int, int, int)> vox, int s, Vector3d scale)
    {
        var m = new DMesh3(); var ids = new Dictionary<(int, int, int), int>();
        Func<int, int, int, int> vid = (X, Y, Z) => { if (!ids.TryGetValue((X, Y, Z), out int id)) { id = m.AppendVertex(new Vector3d(X * scale.x, Y * scale.y, Z * scale.z) / s); ids[(X, Y, Z)] = id; } return id; };
        foreach (var (i, j, k) in vox.OrderBy(v => v)) {
            int[] p = { i, j, k };
            for (int axis = 0; axis < 3; ++axis) for (int sg = -1; sg <= 1; sg += 2) {
                int[] q = (int[])p.Clone(); q[axis] += sg;
                if (vox.Contains((q[0], q[1], q[2]))) continue;
                int ua = (axis + 1) % 3, wa = (axis + 2) % 3;   // u x w = +axis
                for (int iu = 0; iu < s; ++iu) for (int iw = 0; iw < s; ++iw) {
                    Func<int, int, int> corner = (du, dw) => { int[] c = new int[3]; c[axis] = (p[axis] + (sg > 0 ? 1 : 0)) * s; c[ua] = p[ua] * s + iu + du; c[wa] = p[wa] * s + iw + dw; return vid(c[0], c[1], c[2]); };
                    int c00 = corner(0, 0), c10 = corner(1, 0), c11 = corner(1, 1), c01 = corner(0, 1);
                    if (sg > 0) { m.AppendTriangle(c00, c10, c11); m.AppendTriangle(c00, c11, c01); }
                    else { m.AppendTriangle(c00, c11, c10); m.AppendTriangle(c00, c01, c11); }
                }
            }
        }
        return m;
    }

    static DMesh3 Torus(double R, double rr, int nu, int nv)
    {
        var m = new DMesh3();
        for (int i = 0; i < nu; ++i) for (int j = 0; j < nv; ++j) {
            double u = 2 * Math.PI * i / nu, v = 2 * Math.PI * j / nv;
            m.AppendVertex(new Vector3d((R + rr * Math.Cos(v)) * Math.Cos(u), (R + rr * Math.Cos(v)) * Math.Sin(u), rr * Math.Sin(v)));
        }
        Func<int, int, int> id = (i, j) => ((i % nu) * nv) + (j % nv);
        for (int i = 0; i < nu; ++i) for (int j = 0; j < nv; ++j) { m.AppendTriangle(id(i, j), id(i + 1, j), id(i + 1, j + 1)); m.AppendTriangle(id(i, j), id(i + 1, j + 1), id(i, j + 1)); }
        return m;
    }

    // a double sheet w x h, thickness t, grid of n cells along w, joined at the rim by one row of triangles (the QuadCensus slab)
    static DMesh3 Slab(double w, double h, double t, int n)
    {
        var m = new DMesh3();
        int nx = n, ny = Math.Max(2, (int)(n * h / w));
        Func<int, int, int, int> vid = (i, j, z) => z * (nx + 1) * (ny + 1) + i * (ny + 1) + j;
        for (int z = 0; z < 2; ++z) for (int i = 0; i <= nx; ++i) for (int j = 0; j <= ny; ++j) m.AppendVertex(new Vector3d(w * i / nx, h * j / ny, z * t));
        for (int i = 0; i < nx; ++i) for (int j = 0; j < ny; ++j) {
            m.AppendTriangle(vid(i, j, 0), vid(i, j + 1, 0), vid(i + 1, j, 0)); m.AppendTriangle(vid(i + 1, j, 0), vid(i, j + 1, 0), vid(i + 1, j + 1, 0));
            m.AppendTriangle(vid(i, j, 1), vid(i + 1, j, 1), vid(i, j + 1, 1)); m.AppendTriangle(vid(i + 1, j, 1), vid(i + 1, j + 1, 1), vid(i, j + 1, 1));
        }
        Action<int, int, int, int> side = (i0, j0, i1, j1) => { m.AppendTriangle(vid(i0, j0, 0), vid(i1, j1, 1), vid(i1, j1, 0)); m.AppendTriangle(vid(i0, j0, 0), vid(i0, j0, 1), vid(i1, j1, 1)); };
        for (int i = 0; i < nx; ++i) { side(i + 1, 0, i, 0); side(i, ny, i + 1, ny); }
        for (int j = 0; j < ny; ++j) { side(0, j, 0, j + 1); side(nx, j + 1, nx, j); }
        return m;
    }

    // an open flat plate w x h in z = 0, n cells along w
    static DMesh3 Plate(double w, double h, int n)
    {
        var m = new DMesh3(); int nx = n, ny = Math.Max(2, (int)(n * h / w));
        Func<int, int, int> vid = (i, j) => i * (ny + 1) + j;
        for (int i = 0; i <= nx; ++i) for (int j = 0; j <= ny; ++j) m.AppendVertex(new Vector3d(w * i / nx, h * j / ny, 0));
        for (int i = 0; i < nx; ++i) for (int j = 0; j < ny; ++j) { m.AppendTriangle(vid(i, j), vid(i + 1, j), vid(i + 1, j + 1)); m.AppendTriangle(vid(i, j), vid(i + 1, j + 1), vid(i, j + 1)); }
        return m;
    }

    // the slab with every vertex moved in the plane of its sheet by up to frac of a grid cell (deterministic), rim vertices along the rim only
    static DMesh3 Jitter(DMesh3 m, double cell, double frac, int seed)
    {
        var rnd = new Random(seed); var b = m.GetBounds(); var o = new DMesh3(m);
        foreach (int v in o.VertexIndices()) {
            Vector3d p = o.GetVertex(v); double dx = (rnd.NextDouble() * 2 - 1) * frac * cell, dy = (rnd.NextDouble() * 2 - 1) * frac * cell;
            if (p.x <= b.Min.x || p.x >= b.Max.x) dx = 0; if (p.y <= b.Min.y || p.y >= b.Max.y) dy = 0;
            o.SetVertex(v, new Vector3d(p.x + dx, p.y + dy, p.z));
        }
        return o;
    }

    static Dictionary<string, object> RunRow(string name, DMesh3 mesh, Control ctl, double targetEdge = 0)
    {
        var row = new Dictionary<string, object> { ["case"] = name };
        Run(mesh, row, 1, ctl, targetEdge);
        Console.WriteLine(string.Join(" ", row.Select(kv => kv.Key + "=" + kv.Value)));
        return row;
    }

    // the arms: A0 (prefix cp_) and the annihilation arms A1-R (cp_a1r1_, cp_a1r2_)
    static readonly string[] Arms = { "cp_", "cp_a1r1_", "cp_a1r2_" };
    static object Get(Dictionary<string, object> row, string key) { return row.TryGetValue(key, out object o) ? o : null; }
    static bool Valid(Dictionary<string, object> row, string mode, string P = "cp_")
    {
        return "ok".Equals(row["cp_status"]) && (P == "cp_" || "ok".Equals(Get(row, P + "status"))) && "ok".Equals(Get(row, P + mode + "_status")) && Get(row, P + mode + "_valid") is bool b && b;
    }
    static string ArmBrief(Dictionary<string, object> row, string P)
    {
        if (P == "cp_") return "A0 " + Brief(row);
        return P + " status " + Get(row, P + "status") + " pairs " + Get(row, P + "pairs") + " cones " + Get(row, P + "cones_before") + " -> " + Get(row, P + "cones_after")
            + " comb resid " + Get(row, P + "comb_resid") + " lscm flipped " + Get(row, P + "lscm_flipped") + " valid " + Valid(row, "lscm", P) + " miq flipped " + Get(row, P + "miq_flipped") + " valid " + Valid(row, "miq", P);
    }
    static string Brief(Dictionary<string, object> row)
    {
        if (!"ok".Equals(row["cp_status"])) return "status " + row["cp_status"];
        Func<string, string> one = md => md + " " + row["cp_" + md + "_status"] + (row.ContainsKey("cp_" + md + "_flipped") ? " flipped " + row["cp_" + md + "_flipped"] + " degen " + row["cp_" + md + "_degen"]
            + " seam err " + Convert.ToDouble(row["cp_" + md + "_seam_err"]).ToString("G3") + " scale spread " + Convert.ToDouble(row["cp_" + md + "_scale_spread"]).ToString("G3") : "");
        return "cones +" + row["cp_cones_pos"] + "/-" + row["cp_cones_neg"] + ", comb resid " + row["cp_comb_resid"] + "; " + one("lscm") + "; " + one("miq");
    }

    // negative controls: inputs for which no fold-free seamless map exists by construction (the probe must not call them valid), each beside
    // its clean twin (which must be valid), so the pair discriminates
    static void NegativeControls(Action<string, bool, string> check)
    {
        var sphere = new Sphere3Generator_NormalizedCube { Radius = 1, EdgeVertices = 16 }.Generate().MakeDMesh();
        var one = new HashSet<(int, int, int)> { (0, 0, 0) };
        var cube = Polycube(one, 8, new Vector3d(1, 1, 1));
        foreach (var (name, mesh) in new[] { ("sphere", sphere), ("cube", cube) }) {
            var clean = RunRow(name + "_clean", mesh, null);
            check("NEG " + name + " clean cones: valid map (lscm and miq)", Valid(clean, "lscm") && Valid(clean, "miq"), Brief(clean));
            MustFold(name, mesh, 0, check);
        }
        // a must-fold control on which the arms act: the sphere with a +1/4, -1/4 field dipole inserted twice (the vertical lines through A and B
        // pierce the top and the bottom), each pair one edge apart; A1 must remove both pairs (12 cones -> 8), and the controls must still flag
        {
            var sd = RunRow("sphere_dipole", sphere, new Control { DipoleA = new Vector3d(0.0665, 0.0665, 0), DipoleB = new Vector3d(0.1957, 0.0652, 0) }, 0.2);
            foreach (string P in Arms) if (P != "cp_")
                check("ARM " + P + " sphere dipole: both inserted pairs annihilated (2 pairs, 4 cones fewer, no drift)", "ok".Equals(sd["cp_status"]) && "ok".Equals(Get(sd, P + "status"))
                    && Convert.ToInt32(sd[P + "pairs"]) == 2 && Convert.ToInt32(sd[P + "cones_after"]) == Convert.ToInt32(sd[P + "cones_before"]) - 4 && Convert.ToInt32(sd[P + "cones_drift"]) == 0, ArmBrief(sd, P));
            MustFold("sphere_dipole", sphere, 0.2, check, new Vector3d(0.0665, 0.0665, 0), new Vector3d(0.1957, 0.0652, 0));
        }
        // (3) field dislocation on a flat open plate: a +1/4, -1/4 cone pair inserted into the field at distant places
        var plate = Plate(2, 1, 40);
        var pc = RunRow("plate_clean", plate, null);
        var pd = RunRow("plate_dipole", plate, new Control { DipoleA = new Vector3d(0.5, 0.5, 0), DipoleB = new Vector3d(1.5, 0.5, 0) });
        check("NEG plate clean: no interior cones, valid map", "ok".Equals(pc["cp_status"]) && Convert.ToInt32(pc["cp_cones_pos"]) + Convert.ToInt32(pc["cp_cones_neg"]) == 0 && Valid(pc, "lscm"), Brief(pc));
        check("NEG plate dipole: the inserted pair is found (+1 and -1 cone)", "ok".Equals(pd["cp_status"]) && Convert.ToInt32(pd["cp_cones_pos"]) == 1 && Convert.ToInt32(pd["cp_cones_neg"]) == 1, Brief(pd));
        if ("ok".Equals(pd["cp_status"]) && "ok".Equals(pc["cp_status"])) {
            double sc = Convert.ToDouble(pc["cp_lscm_scale_spread"]), sd = Convert.ToDouble(pd["cp_lscm_scale_spread"]);
            check("NEG plate dipole: flagged against clean (lscm area scale spread at least 0.3 decades larger, or no valid map)", !Valid(pd, "lscm") || sd > sc + 0.3, "spread clean " + sc.ToString("G3") + " dipole " + sd.ToString("G3") + "; " + Brief(pd));
            Console.WriteLine("INFO plate dipole: lscm valid " + Valid(pd, "lscm") + ", miq valid " + Valid(pd, "miq") + " (a +-1/4 pair on a flat plate admits a fold-free cone metric; flips are not required)");
        }
        // (4) the annihilation arms on the plate (grid cell 0.05, target edge h = 0.15: R1 = 0.15, R2 = 0.3 along the surface): a pair 0.1 apart is
        // annihilated by both arms (cones 2 -> 0), a pair 0.2 apart only by R2, the pair 1.0 apart (plate_dipole above, h = mean edge) by neither
        const double hp = 0.15;
        var close = RunRow("plate_dipole_close", plate, new Control { DipoleA = new Vector3d(0.9, 0.5, 0), DipoleB = new Vector3d(1.0, 0.5, 0) }, hp);
        var mid = RunRow("plate_dipole_mid", plate, new Control { DipoleA = new Vector3d(0.9, 0.5, 0), DipoleB = new Vector3d(1.1, 0.5, 0) }, hp);
        var far = RunRow("plate_dipole_far", plate, new Control { DipoleA = new Vector3d(0.5, 0.5, 0), DipoleB = new Vector3d(1.5, 0.5, 0) }, hp);
        Func<Dictionary<string, object>, string, int, int, bool> arm = (row, P, pairs, after) => "ok".Equals(row["cp_status"]) && "ok".Equals(Get(row, P + "status"))
            && Convert.ToInt32(row["cp_cones_pos"]) == 1 && Convert.ToInt32(row["cp_cones_neg"]) == 1 && Convert.ToInt32(row[P + "pairs"]) == pairs && Convert.ToInt32(row[P + "cones_after"]) == after;
        check("ARM plate pair 0.1 apart (< R1 h): annihilated by A1-R1 (cones 2 -> 0)", arm(close, "cp_a1r1_", 1, 0), ArmBrief(close, "cp_a1r1_"));
        check("ARM plate pair 0.1 apart (< R2 h): annihilated by A1-R2 (cones 2 -> 0)", arm(close, "cp_a1r2_", 1, 0), ArmBrief(close, "cp_a1r2_"));
        check("ARM plate pair 0.2 apart (> R1 h): kept by A1-R1 (cones 2)", arm(mid, "cp_a1r1_", 0, 2), ArmBrief(mid, "cp_a1r1_"));
        check("ARM plate pair 0.2 apart (< R2 h): annihilated by A1-R2 (cones 2 -> 0)", arm(mid, "cp_a1r2_", 1, 0), ArmBrief(mid, "cp_a1r2_"));
        check("ARM plate pair 1.0 apart (> R2 h): kept by A1-R1 and A1-R2 (cones 2)", arm(far, "cp_a1r1_", 0, 2) && arm(far, "cp_a1r2_", 0, 2), ArmBrief(far, "cp_a1r1_") + "; " + ArmBrief(far, "cp_a1r2_"));
        check("ARM plate pair 0.1 apart, annihilated: valid map in both arms (lscm)", Valid(close, "lscm", "cp_a1r1_") && Valid(close, "lscm", "cp_a1r2_"), ArmBrief(close, "cp_a1r1_"));
        // an arm without an annihilated pair is A0 bit for bit (the field correction is zero)
        check("ARM plate pair 1.0 apart: arms without a pair equal A0 (lscm flipped, flipped area share, seam error)", Arms.All(P => Equals(far[P + "lscm_flipped"], far["cp_lscm_flipped"])
            && Equals(far[P + "lscm_flip_area_share"], far["cp_lscm_flip_area_share"]) && Equals(far[P + "lscm_seam_err"], far["cp_lscm_seam_err"])), ArmBrief(far, "cp_a1r1_"));
    }

    // the must-fold controls of the pre-registration (all cones removed: k = 0 on every seam; the cut ignores the cones), in every arm
    static void MustFold(string name, DMesh3 mesh, double h, Action<string, bool, string> check, Vector3d? dipA = null, Vector3d? dipB = null)
    {
        // (1a) all cones removed: k = 0 on every seam; a translational seamless map of a sphere would be a flat metric with cone angles 2 pi n,
        // which Gauss-Bonnet forbids (sum of the defects must be 4 pi > 0)
        var k0 = RunRow(name + "_k0", mesh, new Control { ZeroSeamRotations = true, DipoleA = dipA, DipoleB = dipB }, h);
        // (1b) the cut ignores the cones: the field's cones lie inside the disc, so the combing cannot be consistent and the map not seamless
        var nc = RunRow(name + "_cut_without_cones", mesh, new Control { CutWithoutCones = true, DipoleA = dipA, DipoleB = dipB }, h);
        foreach (string P in Arms) {
            string an = P == "cp_" ? "A0" : P.Substring(3, 4).ToUpperInvariant();
            check("NEG " + name + " all cones removed (k = 0), arm " + an + ": no valid map (lscm and miq)", !Valid(k0, "lscm", P) && !Valid(k0, "miq", P), ArmBrief(k0, P));
            bool flagged = !"ok".Equals(nc["cp_status"]) || !(P == "cp_" || "ok".Equals(Get(nc, P + "status"))) || Convert.ToInt32(Get(nc, P + "comb_resid")) > 0 || (!Valid(nc, "lscm", P) && !Valid(nc, "miq", P));
            check("NEG " + name + " cut without the cones, arm " + an + ": flagged (comb residual or no valid map)", flagged, ArmBrief(nc, P));
        }
    }

    // --quad-conepin-selftest: the procedural controls of the pre-registration; one row per case. Two kinds of lines: CHECK (sanity of the probe:
    // MIQ identity, combing, seams met, wrong sign caught; a failure sets exit code 1) and EXPECT (the pre-registered expectations of the controls:
    // no flips on sphere, torus, box with a hole; flips on a thin crease plate t/h <= 0.3; reported as MET / NOT MET, not part of the exit code)
    // NEG lines (CHECK, part of the exit code) are negative controls by construction: a sphere and a cube with all cones removed (k = 0 on every
    // seam) or a cut that ignores the cones must not give a valid map (they give hundreds of flips), their clean twins must; a +-1/4 field
    // dipole on a flat plate must be found as two cones and raise the area scale spread. The thin-slab "flips expected" controls are not
    // negative controls: a slab is a polycube surface, LSCM unfolds it isometrically (scale spread ~1e-10), so a fold-free map exists.
    public static int SelfTest()
    {
        int bad = 0, expMet = 0, expNot = 0;
        Action<string, bool, string> check = (name, ok, what) => { Console.WriteLine((ok ? "CHECK PASS " : "CHECK FAIL ") + name + ": " + what); if (!ok) bad++; };
        Action<string, bool, string> expect = (name, ok, what) => { Console.WriteLine((ok ? "EXPECT MET " : "EXPECT NOT MET ") + name + ": " + what); if (ok) expMet++; else expNot++; };
        var ring = new HashSet<(int, int, int)>();
        for (int i = 0; i < 4; ++i) for (int j = 0; j < 4; ++j) if (!(i >= 1 && i <= 2 && j >= 1 && j <= 2)) ring.Add((i, j, 0));
        // (h = the grid cell: 0.1 for the slabs, 0.25 for the rings; t/h as named)
        // flips: true = expected, false = not expected, null = informative only
        var cases = new List<(string name, DMesh3 mesh, bool? flips)> {
            ("sphere", new Sphere3Generator_NormalizedCube { Radius = 1, EdgeVertices = 16 }.Generate().MakeDMesh(), false),
            ("torus", Torus(1, 0.35, 48, 20), false),
            ("box_with_hole", Polycube(ring, 4, new Vector3d(1, 1, 1)), false),
            ("thin_crease_plate_t025h", Slab(2, 1, 0.025, 20), true),
            ("thin_crease_plate_t01h", Slab(2, 1, 0.01, 20), true),
            ("thin_crease_plate_t025h_jitter", Jitter(Slab(2, 1, 0.025, 20), 0.1, 0.3, 7), true),
            ("thin_crease_ring_t025h", Polycube(ring, 4, new Vector3d(1, 1, 0.0625)), true),
            ("thick_plate_t1h", Slab(2, 1, 0.1, 20), null),
        };
        foreach (var c in cases) {
            var row = new Dictionary<string, object> { ["case"] = c.name };
            Run(c.mesh, row);
            Console.WriteLine(string.Join(" ", row.Select(kv => kv.Key + "=" + kv.Value)));
            if (!"ok".Equals(row["cp_status"])) { check(c.name + " probe ran", false, row["cp_status"].ToString()); continue; }
            check(c.name + " vertex index sum equals chi (MIQ identity)", Math.Abs(Convert.ToDouble(row["cp_vidx_sum"]) - Convert.ToDouble(row["cp_chi"])) < 1e-9, row["cp_vidx_sum"] + " vs " + row["cp_chi"]);
            check(c.name + " combing is consistent inside the disc", Convert.ToInt32(row["cp_comb_resid"]) == 0, "residual edges " + row["cp_comb_resid"]);
            foreach (string P in Arms) if (P != "cp_") {
                check(c.name + " " + P + " arm ran, index sum of the re-derived field equals chi, combing consistent", "ok".Equals(Get(row, P + "status")) && Convert.ToDouble(Get(row, P + "chi_minus_vidx")) == 0 && Convert.ToInt32(Get(row, P + "comb_resid")) == 0, ArmBrief(row, P));
                Console.WriteLine("INFO " + c.name + " " + ArmBrief(row, P) + " cones drift " + Get(row, P + "cones_drift") + " crease dist " + Get(row, P + "crease_dist"));
            }
            if (!"ok".Equals(row["cp_lscm_status"]) || !"ok".Equals(row["cp_miq_status"])) { check(c.name + " solves ran", false, row["cp_lscm_status"] + " / " + row["cp_miq_status"]); continue; }
            check(c.name + " seams are met (penalty)", Convert.ToDouble(row["cp_lscm_seam_err"]) < 1e-2 && Convert.ToDouble(row["cp_miq_seam_err"]) < 1e-2, "lscm " + row["cp_lscm_seam_err"] + ", miq " + row["cp_miq_seam_err"]);
            bool lok = (bool)row["cp_lscm_ok"];
            string what = "lscm flipped " + row["cp_lscm_flipped"] + " (area share " + row["cp_lscm_flip_area_share"] + "), miq flipped " + row["cp_miq_flipped"] + ", folded rings " + row["cp_fold_rings"] + ", chi - IndexSum " + row["cp_chi_minus_idx"];
            if (c.flips == null) Console.WriteLine("INFO " + c.name + ": lscm map exists " + lok + "; " + what);
            else expect(c.name + (c.flips.Value ? " flips expected (lscm)" : " no flips expected (lscm)"), c.flips.Value ? Convert.ToInt32(row["cp_lscm_flipped"]) > 0 : lok, what);
            // the wrong rotation direction on the seams must be visible (flips or seams far from met) where there are rotated seams
            if (c.flips == false) {
                var row2 = new Dictionary<string, object>(); Run(c.mesh, row2, seamSign: -1);
                bool rotated = !((string)row["cp_seam_rot"]).StartsWith(row["cp_seam_edges"] + ",");
                if (rotated) check(c.name + " wrong seam rotation is caught", !(bool)row2["cp_lscm_ok"] || !(bool)row2["cp_miq_ok"] || Convert.ToDouble(row2["cp_lscm_seam_err"]) > 1e-2,
                    "lscm flipped " + row2["cp_lscm_flipped"] + ", miq flipped " + row2["cp_miq_flipped"] + ", seam err " + row2["cp_lscm_seam_err"]);
                else Console.WriteLine("INFO " + c.name + ": no rotated seam, the sign check does not apply");
            }
        }
        NegativeControls(check);
        Console.WriteLine("SUMMARY probe checks failed " + bad + "; pre-registered control expectations met " + expMet + ", not met " + expNot);
        return bad == 0 ? 0 : 1;
    }
}
