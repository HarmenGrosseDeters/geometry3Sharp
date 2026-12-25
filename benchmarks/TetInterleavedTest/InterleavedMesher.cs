using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Linq;
using g3;
using gs;

namespace TetInterleavedTest
{
    /// <summary> counters and step times of one run (times are measured for the report only; no limit uses the clock) </summary>
    public sealed class MesherStats
    {
        public int InputTris, SimpTris; public bool SimplifiedKept; public string SimplifyNote = "";
        public int BackgroundVerts, BackgroundTets, GridPoints;
        public int Inserted, InsertedOnRetry, Rollbacks, NeverInserted, DegenerateTris, Steiner, Moved;
        public long CutTets, Collapses, Flips23, Flips32, Smooths, Attempts;
        public int FinalRounds; public double MaxAmipsFinal;
        public int Regions, InsideRegions, TetsBeforeExtract, TrackedFaces;
        public double TSimplify, TBackground, TInsert, TImproveBatches, TFinal, TRegions, TTotal;
        // diagnostics (read-only measurements, no decision uses them)
        public int RbPlaneSplit, RbOrientPlane, RbOrientTable, RbVolumePlane, RbVolumeTable;
        public int TetsAfterInsertion, TrackedFar, MixedRegions, ClearInTets, ClearInTetsInMixed, ClearOutTetsInMixed;
        public double LargestMixedVolume, TotalVolume;
        public string NeverInsertedInfo = "";
    }

    readonly struct FaceKey : IEquatable<FaceKey>
    {
        public readonly int A, B, C;
        public FaceKey(int a, int b, int c)
        {
            if (a > b) (a, b) = (b, a);
            if (b > c) (b, c) = (c, b);
            if (a > b) (a, b) = (b, a);
            A = a; B = b; C = c;
        }
        public bool Contains(int v) => A == v || B == v || C == v;
        public bool Equals(FaceKey o) => A == o.A && B == o.B && C == o.C;
        public override bool Equals(object obj) => obj is FaceKey o && Equals(o);
        public override int GetHashCode() => HashCode.Combine(A, B, C);
    }

    /// <summary>
    /// G2 smallest test (#2964, design in comment 8067311374): an ambient tet mesh without the alpha wrap, in which the
    /// triangles of the (simplified) surface S are inserted in batches of 32 and the mesh is improved between batches
    /// (fTW, Hu et al. arXiv 1908.03581, sections 3.3-3.6). Inside and outside are regions bounded by the inserted
    /// (tracked) faces, each decided by the winding number of S. Every change is committed only after exact
    /// Orient3d &gt; 0 (and 6 * volume &gt; eps_zero^3) on all new tets. All limits are counts.
    /// Uses only public library API; the one reused part is TetSubdivisionTable (named in the design comment).
    /// </summary>
    public sealed class InterleavedMesher
    {
        const byte LOCKED = 1, HULL = 2, DEAD = 4;
        public int BatchSize = 32, MaxSnapRounds = 8, MaxRetries = 10, OpsPerTet = 4, MaxFinalRounds = 80;
        public double FinalAmipsTarget = 10, FlipAmipsThreshold = 3;
        public bool Simplify = true;
        /// <summary> extra read-only measurements of the leak (winding at every tet centroid); does not change the result </summary>
        public bool Diagnose = false;
        /// <summary> filter as fTW section 3.6: every tet by the winding number of its own centroid, not one decision per region (here against S) </summary>
        public bool PerTetFilter = false;
        public MesherStats Stats = new MesherStats();
        public DMesh3 Surface => S;
        public double Eps => eps;

        DMesh3 S; DMeshAABBTree3 tree;
        double d, eps, epsZero, epsZero3, ell, tol2d;
        readonly List<Vector3d> P = new List<Vector3d>();
        readonly List<byte> vf = new List<byte>();
        readonly List<Index4i> T = new List<Index4i>();
        readonly List<bool> alive = new List<bool>();
        readonly List<List<int>> VT = new List<List<int>>();
        readonly Dictionary<FaceKey, int> tracked = new Dictionary<FaceKey, int>();
        int[] sv2m, planeClass, retries;
        static readonly int[,] FV = { { 1, 2, 3 }, { 0, 3, 2 }, { 0, 1, 3 }, { 0, 2, 1 } };
        static readonly int[,] EV = { { 0, 1 }, { 0, 2 }, { 0, 3 }, { 1, 2 }, { 1, 3 }, { 2, 3 } };

        // ---------------------------------------------------------------- driver
        public TetMesh3 Compute(DMesh3 input)
        {
            var swTotal = Stopwatch.StartNew();
            TetSubdivisionTable.EnsureInitialized();
            var W = new DMesh3(input, true);
            new MergeCoincidentEdges(W) { MergeDistance = 0 }.Apply();
            W = new DMesh3(W, true);
            d = W.GetBounds().Diagonal.Length;
            eps = 1e-3 * d; epsZero = 1e-8 * d; epsZero3 = epsZero * epsZero * epsZero; ell = d / 20; tol2d = 1e-12 * d;
            Stats.InputTris = W.TriangleCount;

            var sw = Stopwatch.StartNew();
            S = simplify(W);
            Stats.SimpTris = S.TriangleCount;
            Stats.TSimplify = sw.Elapsed.TotalSeconds;
            tree = new DMeshAABBTree3(S, true);
            planeClass = compute_plane_classes(S);

            sw.Restart();
            build_background();
            Stats.TBackground = sw.Elapsed.TotalSeconds;

            sw.Restart();
            insert_all();
            Stats.TInsert = sw.Elapsed.TotalSeconds - Stats.TImproveBatches;

            sw.Restart();
            final_improvement();
            Stats.TFinal = sw.Elapsed.TotalSeconds;

            sw.Restart();
            TetMesh3 res = extract();
            Stats.TRegions = sw.Elapsed.TotalSeconds;
            Stats.TTotal = swTotal.Elapsed.TotalSeconds;
            return res;
        }

        // ---------------------------------------------------------------- step 1: input
        DMesh3 simplify(DMesh3 W)
        {
            if (!Simplify || W.TriangleCount <= 4) { Stats.SimplifyNote = "skipped"; return W; }
            var m = new DMesh3(W, true);
            var red = new Reducer(m) {
                EdgeFlipTolerance = -1, MaxDeviation = 0.8 * eps, MaxDeviationTwoSided = true, PreventSelfIntersections = true
            };
            red.ReduceToTriangleCount(4);
            m = new DMesh3(m, true);
            var (s0, e0) = shells_euler(W); var (s1, e1) = shells_euler(m);
            bool si = MeshRepairMetrics.HasSelfIntersections(m);
            if (s0 == s1 && e0 == e1 && !si) { Stats.SimplifiedKept = true; Stats.SimplifyNote = $"kept ({W.TriangleCount}->{m.TriangleCount})"; return m; }
            Stats.SimplifyNote = $"rejected (shells {s0}->{s1}, euler {e0}->{e1}, selfint {si})";
            return W;
        }

        static (int shells, int euler) shells_euler(DMesh3 m)
        {
            var cc = new MeshConnectedComponents(m); cc.FindConnectedT();
            return (cc.Count, m.VertexCount - m.EdgeCount + m.TriangleCount);
        }

        /// <summary> union of edge-adjacent triangles that are exactly coplanar (exact Orient3d == 0) </summary>
        static int[] compute_plane_classes(DMesh3 m)
        {
            int n = m.MaxTriangleID;
            var parent = new int[n];
            for (int i = 0; i < n; ++i) parent[i] = i;
            int find(int x) { while (parent[x] != x) { parent[x] = parent[parent[x]]; x = parent[x]; } return x; }
            foreach (int eid in m.EdgeIndices()) {
                Index2i et = m.GetEdgeT(eid);
                if (et.b < 0) continue;
                Index3i t0 = m.GetTriangle(et.a), t1 = m.GetTriangle(et.b);
                int opp = t1.a; if (opp == t0.a || opp == t0.b || opp == t0.c) opp = t1.b;
                if (opp == t0.a || opp == t0.b || opp == t0.c) opp = t1.c;
                if (ExactPredicates.Orient3d(m.GetVertex(t0.a), m.GetVertex(t0.b), m.GetVertex(t0.c), m.GetVertex(opp)) == 0) {
                    int ra = find(et.a), rb = find(et.b);
                    if (ra != rb) parent[Math.Max(ra, rb)] = Math.Min(ra, rb);
                }
            }
            var cls = new int[n];
            for (int i = 0; i < n; ++i) cls[i] = find(i);
            return cls;
        }

        // ---------------------------------------------------------------- step 2: background
        void build_background()
        {
            AxisAlignedBox3d box = S.GetBounds();
            box.Expand(2 * eps);
            var dl = new Delaunay3(box);
            var added = new List<int>();
            int hint = 0;
            int insert(Vector3d p)
            {
                added.Clear();
                var r = dl.Insert(p, dl.IsCell(hint) ? hint : 0, 0, out int v, null, added);
                if (r != Delaunay3.InsertResult.Inserted) return -1;
                if (added.Count > 0) hint = added[added.Count - 1];
                return v;
            }
            sv2m = new int[S.MaxVertexID];
            Array.Fill(sv2m, -1);
            AxisAlignedBox3d sb = S.GetBounds();
            var order = S.VertexIndices().OrderBy(v => morton(S.GetVertex(v), sb)).ThenBy(v => v).ToList();
            foreach (int v in order) {
                int mv = insert(S.GetVertex(v));
                if (mv < 0) throw new Exception("background: surface vertex not inserted");
                sv2m[v] = mv;
            }
            double h = ell;
            int nx = Math.Max(1, (int)Math.Floor(box.Width / h)), ny = Math.Max(1, (int)Math.Floor(box.Height / h)), nz = Math.Max(1, (int)Math.Floor(box.Depth / h));
            var grid = new List<Vector3d>();
            for (int k = 0; k < nz; ++k)
                for (int j = 0; j < ny; ++j)
                    for (int i = 0; i < nx; ++i) {
                        var p = new Vector3d(box.Min.x + (i + 0.5) * box.Width / nx, box.Min.y + (j + 0.5) * box.Height / ny, box.Min.z + (k + 0.5) * box.Depth / nz);
                        if (tree.FindNearestTriangle(p, out double dsq, eps) != DMesh3.InvalidID) continue;
                        grid.Add(p);
                    }
            foreach (Vector3d p in grid.OrderBy(p => morton(p, box)))
                if (insert(p) >= 0) Stats.GridPoints++;

            for (int v = 0; v < dl.VertexCount; ++v) { P.Add(dl.GetVertex(v)); vf.Add(0); VT.Add(new List<int>()); }
            for (int v = 0; v < 8; ++v) vf[v] = LOCKED | HULL;
            foreach (int v in order) vf[sv2m[v]] |= LOCKED;
            for (int c = 0; c < dl.MaxCellID; ++c) {
                if (!dl.IsCell(c)) continue;
                Index4i t = dl.GetCell(c);
                if (ExactPredicates.Orient3d(P[t.a], P[t.b], P[t.c], P[t.d]) <= 0) throw new Exception("background: non-positive cell");
                add_tet(t);
            }
            Stats.BackgroundVerts = P.Count; Stats.BackgroundTets = alive_count();
        }

        static ulong morton(Vector3d p, AxisAlignedBox3d b)
        {
            ulong q(double x, double lo, double hi) { double t = hi > lo ? (x - lo) / (hi - lo) : 0; return (ulong)Math.Clamp((long)(t * 2097151.0), 0, 2097151); }
            ulong spread(ulong x)
            {
                x &= 0x1fffff;
                x = (x | x << 32) & 0x1f00000000ffff; x = (x | x << 16) & 0x1f0000ff0000ff; x = (x | x << 8) & 0x100f00f00f00f00f;
                x = (x | x << 4) & 0x10c30c30c30c30c3; x = (x | x << 2) & 0x1249249249249249; return x;
            }
            return spread(q(p.x, b.Min.x, b.Max.x)) | spread(q(p.y, b.Min.y, b.Max.y)) << 1 | spread(q(p.z, b.Min.z, b.Max.z)) << 2;
        }

        // ---------------------------------------------------------------- mesh primitives
        int add_tet(Index4i t)
        {
            int id = T.Count;
            T.Add(t); alive.Add(true);
            VT[t.a].Add(id); VT[t.b].Add(id); VT[t.c].Add(id); VT[t.d].Add(id);
            return id;
        }
        void remove_tet(int id)
        {
            if (!alive[id]) throw new Exception("remove dead tet");
            alive[id] = false;
            Index4i t = T[id];
            VT[t.a].Remove(id); VT[t.b].Remove(id); VT[t.c].Remove(id); VT[t.d].Remove(id);
        }
        int alive_count() { int n = 0; for (int i = 0; i < alive.Count; ++i) if (alive[i]) n++; return n; }
        static bool has(Index4i t, int v) => t.a == v || t.b == v || t.c == v || t.d == v;
        static FaceKey face_key(Index4i t, int f) => new FaceKey(t[FV[f, 0]], t[FV[f, 1]], t[FV[f, 2]]);
        int face_neighbor(int tid, int f)
        {
            Index4i t = T[tid];
            int a = t[FV[f, 0]], b = t[FV[f, 1]], c = t[FV[f, 2]];
            foreach (int o in VT[a]) if (o != tid && has(T[o], b) && has(T[o], c)) return o;
            return -1;
        }
        bool face_exists(FaceKey k)
        {
            foreach (int o in VT[k.A]) if (has(T[o], k.B) && has(T[o], k.C)) return true;
            return false;
        }
        double vol6(Vector3d a, Vector3d b, Vector3d c, Vector3d dd) => (b - a).Cross(c - a).Dot(dd - a);
        bool positive(Vector3d a, Vector3d b, Vector3d c, Vector3d dd) =>
            ExactPredicates.Orient3d(a, b, c, dd) > 0 && vol6(a, b, c, dd) > epsZero3;

        // conformal AMIPS against the regular tet: tr(J^T J) / (3 det(J)^(2/3)), 1 for the regular tet
        static readonly double[] Rinv = make_rinv();
        static double[] make_rinv()
        {
            double[] r = { 1, 0.5, 0.5, 0, Math.Sqrt(3) / 2, Math.Sqrt(3) / 6, 0, 0, Math.Sqrt(2.0 / 3.0) }; // columns r1 r2 r3, row-major
            double det = r[0] * (r[4] * r[8] - r[5] * r[7]) - r[1] * (r[3] * r[8] - r[5] * r[6]) + r[2] * (r[3] * r[7] - r[4] * r[6]);
            var inv = new double[9];
            inv[0] = (r[4] * r[8] - r[5] * r[7]) / det; inv[1] = (r[2] * r[7] - r[1] * r[8]) / det; inv[2] = (r[1] * r[5] - r[2] * r[4]) / det;
            inv[3] = (r[5] * r[6] - r[3] * r[8]) / det; inv[4] = (r[0] * r[8] - r[2] * r[6]) / det; inv[5] = (r[2] * r[3] - r[0] * r[5]) / det;
            inv[6] = (r[3] * r[7] - r[4] * r[6]) / det; inv[7] = (r[1] * r[6] - r[0] * r[7]) / det; inv[8] = (r[0] * r[4] - r[1] * r[3]) / det;
            return inv;
        }
        public static double Amips(Vector3d a, Vector3d b, Vector3d c, Vector3d dd)
        {
            Vector3d e1 = b - a, e2 = c - a, e3 = dd - a;
            double fro = 0, det;
            var J = new double[9];
            for (int i = 0; i < 3; ++i) {
                double x = e1[i], y = e2[i], z = e3[i];
                for (int j = 0; j < 3; ++j) { double v = x * Rinv[j] + y * Rinv[3 + j] + z * Rinv[6 + j]; J[3 * i + j] = v; fro += v * v; }
            }
            det = J[0] * (J[4] * J[8] - J[5] * J[7]) - J[1] * (J[3] * J[8] - J[5] * J[6]) + J[2] * (J[3] * J[7] - J[4] * J[6]);
            if (!(det > 0)) return double.PositiveInfinity;
            return fro / (3 * Math.Cbrt(det * det));
        }
        double amips(int tid) { Index4i t = T[tid]; return Amips(P[t.a], P[t.b], P[t.c], P[t.d]); }

        // ---------------------------------------------------------------- step 3: insertion
        void insert_all()
        {
            int n = S.MaxTriangleID;
            retries = new int[n];
            AxisAlignedBox3d sb = S.GetBounds();
            var order = S.TriangleIndices().OrderBy(t => morton(S.GetTriCentroid(t), sb)).ThenBy(t => t).ToList();
            double deltaFirst = Math.Max(epsZero, 1e-3 * eps);
            var postponed = new List<int>();
            var swImp = new Stopwatch();
            for (int s = 0; s < order.Count; s += BatchSize) {
                var created = new HashSet<int>();
                for (int k = s; k < Math.Min(order.Count, s + BatchSize); ++k) {
                    if (insert_triangle(order[k], deltaFirst, created)) Stats.Inserted++;
                    else postponed.Add(order[k]);
                }
                swImp.Start();
                improve(created, true);
                swImp.Stop();
                if (postponed.Count > 0) postponed = retry(postponed, swImp);
            }
            pendingRetry = postponed;
            Stats.TetsAfterInsertion = alive_count();
            Stats.TImproveBatches = swImp.Elapsed.TotalSeconds;
        }
        List<int> pendingRetry = new List<int>();

        List<int> retry(List<int> postponed, Stopwatch swImp)
        {
            var keep = new List<int>();
            var created = new HashSet<int>();
            foreach (int t in postponed) {
                if (retries[t] >= MaxRetries) { keep.Add(t); continue; }
                retries[t]++;
                if (insert_triangle(t, epsZero, created)) { Stats.Inserted++; Stats.InsertedOnRetry++; }
                else keep.Add(t);
            }
            if (created.Count > 0) { swImp?.Start(); improve(created, true); swImp?.Stop(); }
            return keep;
        }

        // per-insertion state
        int ia, ib, ic, curTri, axDrop;
        Vector3d A, B, C, nrm;
        readonly Dictionary<int, int> sgn = new Dictionary<int, int>();
        readonly List<Vector3d> tent = new List<Vector3d>();
        readonly List<byte> tentFlag = new List<byte>();

        Vector3d pos(int id) => id < P.Count ? P[id] : tent[id - P.Count];
        int sign_of(int v)
        {
            if (v >= P.Count) return 0;              // new cut points lie on the plane
            if (sgn.TryGetValue(v, out int s)) return s;
            s = (v == ia || v == ib || v == ic) ? 0 : Math.Sign(ExactPredicates.Orient3d(A, B, C, P[v]));
            sgn[v] = s;
            return s;
        }
        Vector3d cut_pos(int p, int q)
        {
            if (p > q) (p, q) = (q, p);
            Vector3d pp = P[p], pq = P[q];
            double dp = nrm.Dot(pp - A), dq = nrm.Dot(pq - A);
            double t = (dp - dq) != 0 ? dp / (dp - dq) : 0.5;
            if (!(t >= 0)) t = 0; if (t > 1) t = 1;
            return pp + t * (pq - pp);
        }
        Vector2d proj(Vector3d p) => axDrop == 0 ? new Vector2d(p.y, p.z) : axDrop == 1 ? new Vector2d(p.z, p.x) : new Vector2d(p.x, p.y);

        /// <summary> 2D separating-axis test of a convex point set (1..4 points, in the plane of the triangle) against the triangle; touching counts </summary>
        bool overlaps_tri(List<Vector2d> pts)
        {
            Vector2d a = proj(A), b = proj(B), c = proj(C);
            Vector2d[] tri = { a, b, c };
            bool separated(Vector2d axis)
            {
                double tmin = double.MaxValue, tmax = double.MinValue, pmin = double.MaxValue, pmax = double.MinValue;
                foreach (var x in tri) { double v = axis.Dot(x); tmin = Math.Min(tmin, v); tmax = Math.Max(tmax, v); }
                foreach (var x in pts) { double v = axis.Dot(x); pmin = Math.Min(pmin, v); pmax = Math.Max(pmax, v); }
                double tol = tol2d * axis.Length;
                return pmax < tmin - tol || tmax < pmin - tol;
            }
            for (int i = 0; i < 3; ++i) { Vector2d e = tri[(i + 1) % 3] - tri[i]; if (separated(new Vector2d(-e.y, e.x))) return false; }
            for (int i = 0; i < pts.Count; ++i)
                for (int j = i + 1; j < pts.Count; ++j) {
                    Vector2d e = pts[j] - pts[i];
                    if (e.LengthSquared == 0) continue;
                    if (separated(new Vector2d(-e.y, e.x))) return false;
                }
            return true;
        }

        readonly List<Vector2d> tmpPts = new List<Vector2d>();
        bool intersects(int tid)
        {
            Index4i t = T[tid];
            int np = 0, nm = 0;
            for (int i = 0; i < 4; ++i) { int s = sign_of(t[i]); if (s > 0) np++; else if (s < 0) nm++; }
            if (np == 4 || nm == 4) return false;
            tmpPts.Clear();
            for (int i = 0; i < 4; ++i) if (sign_of(t[i]) == 0) tmpPts.Add(proj(P[t[i]]));
            for (int e = 0; e < 6; ++e) {
                int p = t[EV[e, 0]], q = t[EV[e, 1]];
                if (sign_of(p) * sign_of(q) < 0) tmpPts.Add(proj(cut_pos(p, q)));
            }
            return tmpPts.Count > 0 && overlaps_tri(tmpPts);
        }
        bool face_overlaps(int a, int b, int c)
        {
            tmpPts.Clear(); tmpPts.Add(proj(pos(a))); tmpPts.Add(proj(pos(b))); tmpPts.Add(proj(pos(c)));
            return overlaps_tri(tmpPts);
        }

        List<int> collect_inter()
        {
            var visited = new HashSet<int>();
            var queue = new Queue<int>();
            var res = new List<int>();
            foreach (int v in new[] { ia, ib, ic })
                foreach (int t in VT[v]) if (visited.Add(t)) queue.Enqueue(t);
            while (queue.Count > 0) {
                int t = queue.Dequeue();
                if (!intersects(t)) continue;
                res.Add(t);
                for (int f = 0; f < 4; ++f) { int o = face_neighbor(t, f); if (o >= 0 && visited.Add(o)) queue.Enqueue(o); }
                Index4i tv = T[t];
                for (int i = 0; i < 4; ++i)
                    if (sign_of(tv[i]) == 0) foreach (int o in VT[tv[i]]) if (visited.Add(o)) queue.Enqueue(o);
            }
            res.Sort();
            return res;
        }

        bool move_valid(int v, Vector3d q)
        {
            foreach (int tid in VT[v]) {
                Index4i t = T[tid];
                Vector3d a = t.a == v ? q : P[t.a], b = t.b == v ? q : P[t.b], c = t.c == v ? q : P[t.c], dd = t.d == v ? q : P[t.d];
                if (!positive(a, b, c, dd)) return false;
            }
            return true;
        }

        static long ekey(int p, int q) => p < q ? ((long)p << 32) | (uint)q : ((long)q << 32) | (uint)p;

        bool is_hull_edge(int p, int q)
        {
            if ((vf[p] & HULL) == 0 || (vf[q] & HULL) == 0) return false;
            foreach (int tid in VT[p]) {
                Index4i t = T[tid];
                if (!has(t, q)) continue;
                for (int f = 0; f < 4; ++f) {
                    int a = t[FV[f, 0]], b = t[FV[f, 1]], c = t[FV[f, 2]];
                    bool hp = a == p || b == p || c == p, hq = a == q || b == q || c == q;
                    if (hp && hq && face_neighbor(tid, f) < 0) return true;
                }
            }
            return false;
        }

        bool insert_triangle(int tri, double delta, HashSet<int> created)
        {
            Index3i st = S.GetTriangle(tri);
            ia = sv2m[st.a]; ib = sv2m[st.b]; ic = sv2m[st.c]; curTri = tri;
            A = P[ia]; B = P[ib]; C = P[ic];
            nrm = (B - A).Cross(C - A);
            double nl = nrm.Length;
            if (!(nl > 0) || ExactPredicates.Orient3d(A, B, C, A + nrm) == 0) { Stats.DegenerateTris++; return true; }
            nrm /= nl;
            double ax = Math.Abs(nrm.x), ay = Math.Abs(nrm.y), az = Math.Abs(nrm.z);
            axDrop = (ax >= ay && ax >= az) ? 0 : (ay >= az ? 1 : 2);
            sgn.Clear(); tent.Clear(); tentFlag.Clear();
            var moved = new List<(int v, Vector3d old)>();

            List<int> inter = null;
            for (int round = 0; ; ++round) {
                inter = collect_inter();
                if (round >= MaxSnapRounds) break;
                var vs = new SortedSet<int>();
                foreach (int t in inter) { Index4i tv = T[t]; vs.Add(tv.a); vs.Add(tv.b); vs.Add(tv.c); vs.Add(tv.d); }
                int newly = 0;
                foreach (int v in vs) {
                    if (sign_of(v) == 0) continue;
                    double dist = nrm.Dot(P[v] - A);
                    if (Math.Abs(dist) >= delta) continue;
                    sgn[v] = 0; newly++;
                    if ((vf[v] & (LOCKED | HULL)) == 0) {
                        Vector3d q = P[v] - dist * nrm;
                        if (move_valid(v, q)) { moved.Add((v, P[v])); P[v] = q; }
                    }
                }
                if (newly == 0) break;
            }

            bool rollback()
            {
                for (int i = moved.Count - 1; i >= 0; --i) P[moved[i].v] = moved[i].old;
                tent.Clear(); tentFlag.Clear();
                Stats.Rollbacks++;
                return false;
            }

            var cutTets = new List<int>();
            foreach (int t in inter) {
                Index4i tv = T[t];
                bool hp = false, hm = false;
                for (int i = 0; i < 4; ++i) { int s = sign_of(tv[i]); if (s > 0) hp = true; else if (s < 0) hm = true; }
                if (hp && hm) cutTets.Add(t);
            }
            var cutEdge = new Dictionary<long, int>();
            var cutEdgeList = new List<(int p, int q)>();
            int baseId = P.Count;
            foreach (int t in cutTets) {
                Index4i tv = T[t];
                for (int e = 0; e < 6; ++e) {
                    int p = tv[EV[e, 0]], q = tv[EV[e, 1]];
                    if (sign_of(p) * sign_of(q) >= 0) continue;
                    long k = ekey(p, q);
                    if (cutEdge.ContainsKey(k)) continue;
                    cutEdge[k] = baseId + tent.Count;
                    tent.Add(cut_pos(p, q));
                    tentFlag.Add(is_hull_edge(p, q) ? HULL : (byte)0);
                    cutEdgeList.Add((p, q));
                }
            }

            var newTets = new List<Index4i>();
            var parentOf = new List<int>();
            var caps = new List<Index3i>();
            var affected = new SortedSet<int>(cutTets);
            foreach (var (p, q) in cutEdgeList)
                foreach (int t in VT[p]) if (has(T[t], q)) affected.Add(t);
            var cutSet = new HashSet<int>(cutTets);
            var mids = new int[6];
            foreach (int t in affected) {
                Index4i tv = T[t];
                for (int e = 0; e < 6; ++e) mids[e] = cutEdge.TryGetValue(ekey(tv[EV[e, 0]], tv[EV[e, 1]]), out int m) ? m : -1;
                if (cutSet.Contains(t)) { if (!plane_split(t, mids, newTets, parentOf, caps)) { Stats.RbPlaneSplit++; return rollback(); } }
                else table_split(t, mids, newTets, parentOf);
            }
            for (int i = 0; i < newTets.Count; ++i) {
                Index4i nt = newTets[i];
                Vector3d a = pos(nt.a), b = pos(nt.b), c = pos(nt.c), dd = pos(nt.d);
                if (positive(a, b, c, dd)) continue;
                bool fromPlane = cutSet.Contains(parentOf[i]);
                if (ExactPredicates.Orient3d(a, b, c, dd) <= 0) { if (fromPlane) Stats.RbOrientPlane++; else Stats.RbOrientTable++; }
                else { if (fromPlane) Stats.RbVolumePlane++; else Stats.RbVolumeTable++; }
                return rollback();
            }

            // ---- commit
            Stats.Moved += moved.Count;
            Stats.CutTets += cutTets.Count;
            var parentTracked = new Dictionary<int, List<(FaceKey key, int tag, int[] onFace)>>();
            var staleCandidates = new List<FaceKey>();
            foreach (int t in affected) {
                Index4i tv = T[t];
                for (int f = 0; f < 4; ++f) {
                    FaceKey k = face_key(tv, f);
                    if (!tracked.TryGetValue(k, out int tag)) continue;
                    var on = new List<int> { k.A, k.B, k.C };
                    foreach (var (x, y) in new[] { (k.A, k.B), (k.B, k.C), (k.A, k.C) })
                        if (cutEdge.TryGetValue(ekey(x, y), out int m)) on.Add(m);
                    if (!parentTracked.TryGetValue(t, out var lst)) parentTracked[t] = lst = new List<(FaceKey, int, int[])>();
                    lst.Add((k, tag, on.ToArray()));
                    staleCandidates.Add(k);
                }
            }
            for (int k = 0; k < tent.Count; ++k) { P.Add(tent[k]); vf.Add(tentFlag[k]); VT.Add(new List<int>()); }
            Stats.Steiner += tent.Count - cutEdge.Count;
            tent.Clear(); tentFlag.Clear();
            foreach (int t in affected) remove_tet(t);
            var newIds = new List<int>(newTets.Count);
            for (int i = 0; i < newTets.Count; ++i) { int id = add_tet(newTets[i]); newIds.Add(id); created.Add(id); }
            for (int i = 0; i < newTets.Count; ++i) {
                if (!parentTracked.TryGetValue(parentOf[i], out var lst)) continue;
                Index4i nt = newTets[i];
                for (int f = 0; f < 4; ++f) {
                    FaceKey k = face_key(nt, f);
                    foreach (var rec in lst)
                        if (Array.IndexOf(rec.onFace, k.A) >= 0 && Array.IndexOf(rec.onFace, k.B) >= 0 && Array.IndexOf(rec.onFace, k.C) >= 0)
                            tracked.TryAdd(k, rec.tag);
                }
            }
            foreach (FaceKey k in staleCandidates) if (!face_exists(k)) tracked.Remove(k);
            // faces on the plane of T that overlap T: the caps of the cut tets, and plane faces of touching tets
            foreach (Index3i cf in caps)
                if (face_overlaps(cf.a, cf.b, cf.c)) tracked.TryAdd(new FaceKey(cf.a, cf.b, cf.c), tri);
            foreach (int t in inter) {
                if (!alive[t]) continue;
                Index4i tv = T[t];
                for (int f = 0; f < 4; ++f) {
                    int a = tv[FV[f, 0]], b = tv[FV[f, 1]], c = tv[FV[f, 2]];
                    if (sign_of(a) == 0 && sign_of(b) == 0 && sign_of(c) == 0 && face_overlaps(a, b, c))
                        tracked.TryAdd(new FaceKey(a, b, c), tri);
                }
            }
            return true;
        }

        void table_split(int t, int[] mids, List<Index4i> outTets, List<int> parentOf)
        {
            Index4i tv = T[t];
            int db = TetSubdivisionTable.ComputeDiagBits(tv, mids, out int mask);
            var entry = TetSubdivisionTable.Lookup(mask, db);
            int center = -1;
            if (entry.UsesCenter) {
                center = P.Count + tent.Count;
                tent.Add((P[tv.a] + P[tv.b] + P[tv.c] + P[tv.d]) * 0.25);
                tentFlag.Add(0);
            }
            int map(int li) => li < 4 ? tv[li] : li < 10 ? mids[li - 4] : center;
            foreach (Index4i s in entry.SubTets) { outTets.Add(new Index4i(map(s.a), map(s.b), map(s.c), map(s.d))); parentOf.Add(t); }
        }

        /// <summary>
        /// Split a tet cut by the plane of T into the two convex cells on either side. The faces of the tet are
        /// triangulated exactly as TetSubdivisionTable does (same quad diagonals, so the neighbours conform); the cap
        /// (cut polygon) is shared by both cells; each cell is coned from its best vertex, or from its centroid.
        /// </summary>
        bool plane_split(int t, int[] mids, List<Index4i> outTets, List<int> parentOf, List<Index3i> caps)
        {
            Index4i tv = T[t];
            int db = TetSubdivisionTable.ComputeDiagBits(tv, mids, out int mask);
            var ftris = TetSubdivisionTable.BuildFaceTriangles(mask, db);
            int G(int li) => li < 4 ? tv[li] : mids[li - 4];
            int LS(int li) => li < 4 ? sign_of(tv[li]) : 0;
            var plus = new List<Index3i>(); var minus = new List<Index3i>();
            foreach (Index3i f in ftris) {
                int smax = Math.Max(LS(f.a), Math.Max(LS(f.b), LS(f.c))), smin = Math.Min(LS(f.a), Math.Min(LS(f.b), LS(f.c)));
                if (smax > 0 && smin < 0) return false;
                var g = new Index3i(G(f.a), G(f.b), G(f.c));
                if (smax > 0) plus.Add(g); else if (smin < 0) minus.Add(g); else return false;
            }
            List<int> loop = boundary_loop(plus);
            if (loop == null || (loop.Count != 3 && loop.Count != 4)) return false;
            loop.Reverse();   // the cap of the + cell runs against the open boundary of its face pieces
            var options = new List<List<Index3i>>();
            if (loop.Count == 3) options.Add(new List<Index3i> { new Index3i(loop[0], loop[1], loop[2]) });
            else {
                options.Add(new List<Index3i> { new Index3i(loop[0], loop[1], loop[2]), new Index3i(loop[0], loop[2], loop[3]) });
                options.Add(new List<Index3i> { new Index3i(loop[1], loop[2], loop[3]), new Index3i(loop[1], loop[3], loop[0]) });
            }
            List<Index4i> bestP = null, bestM = null; List<Index3i> bestCap = null; Vector3d spP = default, spM = default;
            int bestSteiner = int.MaxValue; double bestQ = double.MinValue;
            foreach (var cap in options) {
                var cellP = new List<Index3i>(plus); cellP.AddRange(cap);
                var cellM = new List<Index3i>(minus); foreach (Index3i c in cap) cellM.Add(new Index3i(c.a, c.c, c.b));
                var dp = decompose(cellP, out bool stP, out Vector3d cpP, out double qP);
                if (dp == null) continue;
                var dm = decompose(cellM, out bool stM, out Vector3d cpM, out double qM);
                if (dm == null) continue;
                int ns = (stP ? 1 : 0) + (stM ? 1 : 0); double q = Math.Min(qP, qM);
                if (ns < bestSteiner || (ns == bestSteiner && q > bestQ)) {
                    bestSteiner = ns; bestQ = q; bestP = dp; bestM = dm; bestCap = cap; spP = stP ? cpP : default; spM = stM ? cpM : default;
                    if (!stP) spP = new Vector3d(double.NaN, 0, 0);
                    if (!stM) spM = new Vector3d(double.NaN, 0, 0);
                }
            }
            if (bestP == null) return false;
            void emit(List<Index4i> tets, Vector3d sp)
            {
                int sid = -1;
                if (!double.IsNaN(sp.x)) { sid = P.Count + tent.Count; tent.Add(sp); tentFlag.Add(0); }
                foreach (Index4i x in tets) {
                    outTets.Add(new Index4i(x.a == -2 ? sid : x.a, x.b == -2 ? sid : x.b, x.c == -2 ? sid : x.c, x.d == -2 ? sid : x.d));
                    parentOf.Add(t);
                }
            }
            emit(bestP, spP); emit(bestM, spM);
            caps.AddRange(bestCap);
            return true;
        }

        static List<int> boundary_loop(List<Index3i> tris)
        {
            var dir = new HashSet<long>();
            foreach (Index3i f in tris) { dir.Add(dk(f.a, f.b)); dir.Add(dk(f.b, f.c)); dir.Add(dk(f.c, f.a)); }
            var next = new Dictionary<int, int>();
            foreach (Index3i f in tris)
                foreach (var (x, y) in new[] { (f.a, f.b), (f.b, f.c), (f.c, f.a) })
                    if (!dir.Contains(dk(y, x))) { if (next.ContainsKey(x)) return null; next[x] = y; }
            if (next.Count == 0) return null;
            int start = next.Keys.Min();
            var loop = new List<int> { start };
            int cur = next[start];
            while (cur != start) {
                if (loop.Count > next.Count || !next.ContainsKey(cur)) return null;
                loop.Add(cur); cur = next[cur];
            }
            return loop.Count == next.Count ? loop : null;
        }
        static long dk(int a, int b) => ((long)a << 32) | (uint)b;

        /// <summary> cone a closed outward cell from the vertex giving the best worst tet, else from its centroid (vertex id -2) </summary>
        List<Index4i> decompose(List<Index3i> cell, out bool steiner, out Vector3d center, out double minQ)
        {
            steiner = false; center = default; minQ = double.MinValue;
            var verts = new SortedSet<int>();
            foreach (Index3i f in cell) { verts.Add(f.a); verts.Add(f.b); verts.Add(f.c); }
            List<Index4i> best = null;
            foreach (int apex in verts) {
                var tets = new List<Index4i>();
                double q = double.MaxValue; bool ok = true;
                foreach (Index3i f in cell) {
                    if (f.a == apex || f.b == apex || f.c == apex) continue;
                    Vector3d pa = pos(f.a), pc = pos(f.c), pb = pos(f.b), px = pos(apex);
                    if (!positive(pa, pc, pb, px)) { ok = false; break; }
                    q = Math.Min(q, quality(pa, pc, pb, px));
                    tets.Add(new Index4i(f.a, f.c, f.b, apex));
                }
                if (ok && tets.Count > 0 && q > minQ) { minQ = q; best = tets; }
            }
            if (best != null) return best;
            Vector3d c = Vector3d.Zero;
            foreach (int v in verts) c += pos(v);
            c /= verts.Count;
            var ct = new List<Index4i>();
            double qq = double.MaxValue;
            foreach (Index3i f in cell) {
                Vector3d pa = pos(f.a), pc = pos(f.c), pb = pos(f.b);
                if (!positive(pa, pc, pb, c)) return null;
                qq = Math.Min(qq, quality(pa, pc, pb, c));
                ct.Add(new Index4i(f.a, f.c, f.b, -2));
            }
            steiner = true; center = c; minQ = qq;
            return ct;
        }
        static double quality(Vector3d a, Vector3d b, Vector3d c, Vector3d dd)
        {
            double v = (b - a).Cross(c - a).Dot(dd - a);
            double s = (b - a).LengthSquared + (c - a).LengthSquared + (dd - a).LengthSquared + (c - b).LengthSquared + (dd - b).LengthSquared + (dd - c).LengthSquared;
            return v / Math.Pow(s, 1.5);
        }

        // ---------------------------------------------------------------- step 4/5: improvement
        bool removable(int v) => (vf[v] & (LOCKED | HULL | DEAD)) == 0;

        int improve(IEnumerable<int> seeds, bool ring)
        {
            var act = new SortedSet<int>();
            foreach (int t in seeds) {
                if (!alive[t]) continue;
                act.Add(t);
                if (ring) for (int f = 0; f < 4; ++f) { int o = face_neighbor(t, f); if (o >= 0) act.Add(o); }
            }
            int acc = 0;
            foreach (int t in act) if (alive[t]) acc += improve_tet(t);
            return acc;
        }

        int improve_tet(int tid)
        {
            int attempts = 0;
            Index4i t = T[tid];
            double lim = 0.8 * ell;
            var edges = new List<(double len, int p, int q)>();
            for (int e = 0; e < 6; ++e) {
                int p = t[EV[e, 0]], q = t[EV[e, 1]];
                double len = P[p].Distance(P[q]);
                if (len < lim) edges.Add((len, p, q));
            }
            edges.Sort((x, y) => x.len != y.len ? x.len.CompareTo(y.len) : x.p != y.p ? x.p.CompareTo(y.p) : x.q.CompareTo(y.q));
            foreach (var (len, p, q) in edges) {
                if (removable(p)) { if (++attempts > OpsPerTet) return 0; Stats.Attempts++; if (try_collapse(p, q)) { Stats.Collapses++; return 1; } }
                if (removable(q)) { if (++attempts > OpsPerTet) return 0; Stats.Attempts++; if (try_collapse(q, p)) { Stats.Collapses++; return 1; } }
            }
            if (amips(tid) <= FlipAmipsThreshold) return 0;
            // one smoothing attempt (first free vertex), then 3-2 flips, then 2-3 flips, all inside the same budget
            for (int i = 0; i < 4; ++i) {
                if (!removable(t[i])) continue;
                if (++attempts > OpsPerTet) return 0; Stats.Attempts++;
                if (try_smooth(t[i])) { Stats.Smooths++; return 1; }
                break;
            }
            for (int e = 0; e < 6; ++e) {
                int p = t[EV[e, 0]], q = t[EV[e, 1]];
                if (ring_count(p, q) != 3) continue;
                if (++attempts > OpsPerTet) return 0; Stats.Attempts++;
                if (try_flip32(p, q)) { Stats.Flips32++; return 1; }
            }
            for (int f = 0; f < 4; ++f) { if (++attempts > OpsPerTet) return 0; Stats.Attempts++; if (try_flip23(tid, f)) { Stats.Flips23++; return 1; } }
            return 0;
        }

        int ring_count(int p, int q) { int n = 0; foreach (int o in VT[p]) if (has(T[o], q)) n++; return n; }

        HashSet<FaceKey> tracked_at(int u)
        {
            var res = new HashSet<FaceKey>();
            foreach (int tid in VT[u]) {
                Index4i t = T[tid];
                for (int f = 0; f < 4; ++f) {
                    if (t[f] == u) continue;      // the face opposite u does not contain u
                    FaceKey k = face_key(t, f);
                    if (tracked.ContainsKey(k)) res.Add(k);
                }
            }
            return res;
        }

        bool try_collapse(int u, int v)
        {
            if (!removable(u)) return false;
            var star = VT[u].ToArray();
            bool edge = false;
            foreach (int tid in star) if (has(T[tid], v)) { edge = true; break; }
            if (!edge) return false;
            var trU = tracked_at(u);
            if (trU.Count > 0) {
                int cls = -1;
                var cnt = new Dictionary<int, int>();
                foreach (FaceKey k in trU) {
                    int c = planeClass[tracked[k]];
                    if (cls < 0) cls = c; else if (c != cls) return false;
                    foreach (int x in new[] { k.A, k.B, k.C }) if (x != u) cnt[x] = cnt.TryGetValue(x, out int n) ? n + 1 : 1;
                }
                foreach (var kv in cnt) if (kv.Value != 2) return false;
                if (!cnt.ContainsKey(v) || trU.Count != cnt.Count) return false;
                // one cycle around u
                var adj = new Dictionary<int, List<int>>();
                foreach (FaceKey k in trU) {
                    int x = -1, y = -1;
                    foreach (int w in new[] { k.A, k.B, k.C }) if (w != u) { if (x < 0) x = w; else y = w; }
                    if (!adj.TryGetValue(x, out var lx)) adj[x] = lx = new List<int>(); lx.Add(y);
                    if (!adj.TryGetValue(y, out var ly)) adj[y] = ly = new List<int>(); ly.Add(x);
                }
                var seen = new HashSet<int>(); var st = new Stack<int>(); int s0 = adj.Keys.Min(); st.Push(s0); seen.Add(s0);
                while (st.Count > 0) { int x = st.Pop(); foreach (int y in adj[x]) if (seen.Add(y)) st.Push(y); }
                if (seen.Count != adj.Count) return false;
            }
            var newTets = new List<Index4i>();
            double oldMax = 0, newMax = 0;
            foreach (int tid in star) {
                Index4i t = T[tid];
                oldMax = Math.Max(oldMax, amips(tid));
                if (has(t, v)) {
                    // the faces opposite u and opposite v would merge: refuse if both are tracked
                    int iu = idx(t, u), iv = idx(t, v);
                    if (tracked.ContainsKey(face_key(t, iu)) && tracked.ContainsKey(face_key(t, iv))) return false;
                    continue;
                }
                var nt = new Index4i(t.a == u ? v : t.a, t.b == u ? v : t.b, t.c == u ? v : t.c, t.d == u ? v : t.d);
                Vector3d a = P[nt.a], b = P[nt.b], c = P[nt.c], dd = P[nt.d];
                if (!positive(a, b, c, dd)) return false;
                newMax = Math.Max(newMax, Amips(a, b, c, dd));
                newTets.Add(nt);
            }
            if (newMax > oldMax) return false;
            foreach (FaceKey k in trU) {
                int tag = tracked[k];
                tracked.Remove(k);
                if (k.Contains(v)) continue;
                int a = k.A == u ? v : k.A, b = k.B == u ? v : k.B, c = k.C == u ? v : k.C;
                tracked.TryAdd(new FaceKey(a, b, c), tag);
            }
            foreach (int tid in star) remove_tet(tid);
            foreach (Index4i nt in newTets) add_tet(nt);
            vf[u] |= DEAD;
            return true;
        }
        static int idx(Index4i t, int v) => t.a == v ? 0 : t.b == v ? 1 : t.c == v ? 2 : 3;

        bool try_flip23(int tid, int f)
        {
            Index4i t = T[tid];
            FaceKey k = face_key(t, f);
            if (tracked.ContainsKey(k)) return false;
            int o = face_neighbor(tid, f);
            if (o < 0) return false;
            int f0 = t[FV[f, 0]], f1 = t[FV[f, 1]], f2 = t[FV[f, 2]], dv = t[f];
            Index4i to = T[o];
            int ev = -1;
            for (int i = 0; i < 4; ++i) if (to[i] != f0 && to[i] != f1 && to[i] != f2) ev = to[i];
            var n1 = new Index4i(f0, f1, dv, ev); var n2 = new Index4i(f1, f2, dv, ev); var n3 = new Index4i(f2, f0, dv, ev);
            double oldMax = Math.Max(amips(tid), amips(o)), newMax = 0;
            foreach (Index4i n in new[] { n1, n2, n3 }) {
                if (!positive(P[n.a], P[n.b], P[n.c], P[n.d])) return false;
                newMax = Math.Max(newMax, Amips(P[n.a], P[n.b], P[n.c], P[n.d]));
            }
            if (!(newMax < oldMax)) return false;
            remove_tet(tid); remove_tet(o);
            add_tet(n1); add_tet(n2); add_tet(n3);
            return true;
        }

        bool try_flip32(int p, int q)
        {
            var ring = new List<int>();
            foreach (int o in VT[p]) if (has(T[o], q)) ring.Add(o);
            if (ring.Count != 3) return false;
            var others = new SortedSet<int>();
            foreach (int o in ring) { Index4i t = T[o]; for (int i = 0; i < 4; ++i) if (t[i] != p && t[i] != q) others.Add(t[i]); }
            if (others.Count != 3) return false;
            int[] abc = others.ToArray();
            foreach (int x in abc) if (tracked.ContainsKey(new FaceKey(p, q, x))) return false;
            int a = abc[0], b = abc[1], c = abc[2];
            if (ExactPredicates.Orient3d(P[a], P[b], P[c], P[p]) < 0) (b, c) = (c, b);
            var n1 = new Index4i(a, b, c, p); var n2 = new Index4i(a, c, b, q);
            if (!positive(P[n1.a], P[n1.b], P[n1.c], P[n1.d]) || !positive(P[n2.a], P[n2.b], P[n2.c], P[n2.d])) return false;
            double oldMax = 0; foreach (int o in ring) oldMax = Math.Max(oldMax, amips(o));
            double newMax = Math.Max(Amips(P[n1.a], P[n1.b], P[n1.c], P[n1.d]), Amips(P[n2.a], P[n2.b], P[n2.c], P[n2.d]));
            if (!(newMax < oldMax)) return false;
            foreach (int o in ring) remove_tet(o);
            add_tet(n1); add_tet(n2);
            return true;
        }

        bool try_smooth(int v)
        {
            if (!removable(v) || tracked_at(v).Count > 0) return false;
            var star = VT[v];
            var nb = new HashSet<int>();
            foreach (int tid in star) { Index4i t = T[tid]; for (int i = 0; i < 4; ++i) if (t[i] != v) nb.Add(t[i]); }
            Vector3d mean = Vector3d.Zero; foreach (int x in nb) mean += P[x]; mean /= nb.Count;
            double oldMax = 0; foreach (int tid in star) oldMax = Math.Max(oldMax, amips(tid));
            Vector3d old = P[v];
            foreach (double lam in new[] { 1.0, 0.5, 0.25 }) {
                Vector3d q = old + lam * (mean - old);
                if (!move_valid(v, q)) continue;
                P[v] = q;
                double newMax = 0; foreach (int tid in star) newMax = Math.Max(newMax, amips(tid));
                if (newMax < oldMax) return true;
                P[v] = old;
            }
            return false;
        }

        void final_improvement()
        {
            double lim = 0.8 * ell;
            int round;
            for (round = 0; round < MaxFinalRounds; ++round) {
                if (pendingRetry.Count > 0) pendingRetry = retry(pendingRetry, null);
                var act = new List<int>();
                for (int tid = 0; tid < T.Count; ++tid) {
                    if (!alive[tid]) continue;
                    bool want = amips(tid) > FinalAmipsTarget;
                    if (!want) {
                        Index4i t = T[tid];
                        for (int e = 0; e < 6 && !want; ++e) {
                            int p = t[EV[e, 0]], q = t[EV[e, 1]];
                            if ((removable(p) || removable(q)) && P[p].Distance(P[q]) < lim) want = true;
                        }
                    }
                    if (want) act.Add(tid);
                }
                if (act.Count == 0) break;
                int acc = improve(act, false);
                if (acc == 0) break;
            }
            Stats.FinalRounds = round;
            // last retries for anything still postponed
            while (pendingRetry.Count > 0 && pendingRetry.Any(t => retries[t] < MaxRetries)) pendingRetry = retry(pendingRetry, null);
            Stats.NeverInserted = pendingRetry.Count;
            double mx = 0;
            for (int tid = 0; tid < T.Count; ++tid) if (alive[tid]) mx = Math.Max(mx, amips(tid));
            Stats.MaxAmipsFinal = mx;
        }

        // ---------------------------------------------------------------- diagnostics (read-only)
        public List<string> DiagLines = new List<string>();
        void diagnose(List<int> ids, Dictionary<FaceKey, (int t0, int f0, int t1, int f1)> faces, Dictionary<int, int> region, List<List<int>> regionTets)
        {
            var w = new Dictionary<int, double>();
            foreach (int t in ids) { Index4i tv = T[t]; w[t] = tree.FastWindingNumber((P[tv.a] + P[tv.b] + P[tv.c] + P[tv.d]) * 0.25); }
            double vol(int t) { Index4i tv = T[t]; return vol6(P[tv.a], P[tv.b], P[tv.c], P[tv.d]) / 6; }
            double clearIn = 0, clearInMixed = 0;
            int mixed = 0; double largestMixed = 0;
            for (int r = 0; r < regionTets.Count; ++r) {
                double vin = 0, vout = 0;
                foreach (int t in regionTets[r]) { if (w[t] > 0.75) vin += vol(t); else if (w[t] < 0.25) vout += vol(t); }
                clearIn += vin;
                if (vin > 0 && vout > 0) { mixed++; clearInMixed += vin; largestMixed = Math.Max(largestMixed, vin + vout); }
            }
            // untracked faces between a clearly inside and a clearly outside tet: where the inside leaks
            var never = pendingRetry.Select(t => S.GetTriangle(t)).ToList();
            int crossings = 0, nearNever = 0, nearS = 0;
            var hist = new int[4];   // distance of crossing faces to the nearest never-inserted triangle: < 1 l, < 2 l, < 5 l, more
            foreach (var kv in faces) {
                var e = kv.Value;
                if (e.t1 < 0 || tracked.ContainsKey(kv.Key)) continue;
                double w0 = w[e.t0], w1 = w[e.t1];
                if (!((w0 > 0.75 && w1 < 0.25) || (w1 > 0.75 && w0 < 0.25))) continue;
                crossings++;
                Vector3d c = (P[kv.Key.A] + P[kv.Key.B] + P[kv.Key.C]) / 3;
                tree.FindNearestTriangle(c, out double dS2);
                if (Math.Sqrt(dS2) < eps) nearS++;
                double best = double.MaxValue;
                foreach (Index3i nt in never) {
                    var q = new DistPoint3Triangle3(c, new Triangle3d(S.GetVertex(nt.a), S.GetVertex(nt.b), S.GetVertex(nt.c)));
                    best = Math.Min(best, Math.Sqrt(q.GetSquared()));
                }
                if (best < ell) { hist[0]++; nearNever++; } else if (best < 2 * ell) hist[1]++; else if (best < 5 * ell) hist[2]++; else hist[3]++;
            }
            int far = 0;
            foreach (var k in faces.Keys) {
                if (!tracked.ContainsKey(k)) continue;
                tree.FindNearestTriangle((P[k.A] + P[k.B] + P[k.C]) / 3, out double d2);
                if (Math.Sqrt(d2) > eps) far++;
            }
            Stats.MixedRegions = mixed; Stats.TrackedFar = far;
            DiagLines.Add($"  diag: rollbacks by reason: plane_split {Stats.RbPlaneSplit}, orient plane {Stats.RbOrientPlane}, orient table {Stats.RbOrientTable}, volume-floor plane {Stats.RbVolumePlane}, volume-floor table {Stats.RbVolumeTable}");
            DiagLines.Add($"  diag: tets after insertion {Stats.TetsAfterInsertion}; tets with centroid winding > 0.5 at the end: {w.Values.Count(x => x > 0.5)}; tracked faces {Stats.TrackedFaces}, of them centroid > eps from S: {far}");
            DiagLines.Add($"  diag: regions {regionTets.Count}; mixed regions (clearly inside w>0.75 and clearly outside w<0.25 tets) {mixed}; clearly-inside volume {clearIn:G6}, of it in mixed regions {clearInMixed:G6}; largest mixed region volume {largestMixed:G6}");
            DiagLines.Add($"  diag: untracked faces between clearly inside and clearly outside tets: {crossings}; centroid within eps of S: {nearS}; distance to nearest never-inserted triangle (l = d/20): <1l {hist[0]}, 1-2l {hist[1]}, 2-5l {hist[2]}, >5l {hist[3]}");
            foreach (int t in pendingRetry) {
                Index3i st = S.GetTriangle(t);
                Vector3d a = S.GetVertex(st.a), b = S.GetVertex(st.b), c = S.GetVertex(st.c);
                double area = 0.5 * (b - a).Cross(c - a).Length, le = Math.Max((b - a).Length, Math.Max((c - b).Length, (a - c).Length));
                DiagLines.Add($"  diag: never inserted S triangle {t}: longest edge {le / ell:F3} l, area/edge^2 {area / (le * le):E2}, retries {retries[t]}");
            }
        }

        // ---------------------------------------------------------------- step 6: regions
        TetMesh3 extract()
        {
            var ids = new List<int>();
            for (int tid = 0; tid < T.Count; ++tid) if (alive[tid]) ids.Add(tid);
            Stats.TetsBeforeExtract = ids.Count;
            var faces = new Dictionary<FaceKey, (int t0, int f0, int t1, int f1)>();
            foreach (int tid in ids)
                for (int f = 0; f < 4; ++f) {
                    FaceKey k = face_key(T[tid], f);
                    if (faces.TryGetValue(k, out var e)) faces[k] = (e.t0, e.f0, tid, f);
                    else faces[k] = (tid, f, -1, -1);
                }
            int nTracked = 0;
            foreach (var k in faces.Keys) if (tracked.ContainsKey(k)) nTracked++;
            Stats.TrackedFaces = nTracked;
            var region = new Dictionary<int, int>();
            var regionTets = new List<List<int>>();
            foreach (int seed in ids) {
                if (region.ContainsKey(seed)) continue;
                int r = regionTets.Count;
                var lst = new List<int>();
                regionTets.Add(lst);
                var st = new Stack<int>(); st.Push(seed); region[seed] = r;
                while (st.Count > 0) {
                    int t = st.Pop(); lst.Add(t);
                    for (int f = 0; f < 4; ++f) {
                        FaceKey k = face_key(T[t], f);
                        if (tracked.ContainsKey(k)) continue;
                        var e = faces[k];
                        int o = e.t0 == t ? e.t1 : e.t0;
                        if (o >= 0 && !region.ContainsKey(o)) { region[o] = r; st.Push(o); }
                    }
                }
            }
            Stats.Regions = regionTets.Count;
            var inside = new bool[regionTets.Count];
            for (int r = 0; r < regionTets.Count; ++r) {
                int big = -1; double bv = -1;
                foreach (int t in regionTets[r]) {
                    Index4i tv = T[t];
                    double v = vol6(P[tv.a], P[tv.b], P[tv.c], P[tv.d]);
                    if (v > bv || (v == bv && t < big)) { bv = v; big = t; }
                }
                Index4i bt = T[big];
                Vector3d c = (P[bt.a] + P[bt.b] + P[bt.c] + P[bt.d]) * 0.25;
                inside[r] = tree.FastWindingNumber(c) > 0.5;
                if (inside[r]) Stats.InsideRegions++;
            }
            if (Diagnose) diagnose(ids, faces, region, regionTets);
            if (PerTetFilter) {
                // one "region" per tet, so the code below keeps single tets and takes the boundary between kept and dropped ones
                region.Clear();
                inside = new bool[ids.Count];
                for (int i = 0; i < ids.Count; ++i) {
                    Index4i tv = T[ids[i]];
                    region[ids[i]] = i;
                    inside[i] = tree.FastWindingNumber((P[tv.a] + P[tv.b] + P[tv.c] + P[tv.d]) * 0.25) > 0.5;
                }
            }
            var res = new TetMesh3();
            var map = new Dictionary<int, int>();
            int mv(int v) { if (!map.TryGetValue(v, out int m)) { m = res.Vertices.Count; res.Vertices.Add(P[v]); map[v] = m; } return m; }
            foreach (int tid in ids) {
                if (!inside[region[tid]]) continue;
                Index4i t = T[tid];
                res.Tets.Add(new Index4i(mv(t.a), mv(t.b), mv(t.c), mv(t.d)));
                for (int f = 0; f < 4; ++f) {
                    var e = faces[face_key(t, f)];
                    int o = e.t0 == tid ? e.t1 : e.t0;
                    if (o < 0 || !inside[region[o]])
                        res.BoundaryTriangles.Add(new Index3i(mv(t[FV[f, 0]]), mv(t[FV[f, 1]]), mv(t[FV[f, 2]])));
                }
            }
            return res;
        }
    }
}
