// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using g3;

namespace gs
{
    /// <summary>
    /// Tet mesh improvement (docs/algorithms/TET_MESHING.md, stage 2), after B. M. Klingner and J. R. Shewchuk, "Aggressive tetrahedral mesh
    /// improvement", IMR 2007 (paper only): hill climbing on the smallest dihedral angle with
    ///   - edge removal (the m tets around an interior edge replaced by the 2 (m - 2) tets of the best triangulation of the ring,
    ///     found by dynamic programming over the ring polygon; m = 3 is the 3-2 flip),
    ///   - face removal (the 2-3 flip of an interior facet),
    ///   - smoothing of interior vertices (moves towards a better position of the worst tet of the star),
    ///   - with InputTree and BoundarySlideLimit set, moves of boundary vertices, capped cumulatively at BoundarySlideLimit from
    ///     their first position and kept only if the swept region touches no input triangle and the moved boundary triangles
    ///     cut no other boundary triangle (both exact).
    /// An operation is kept only if every new tet is exactly positively oriented (ExactPredicates.Orient3d) and the smallest
    /// dihedral angle of the tets it replaces strictly improves. Edge and face removal never change the boundary facets; boundary
    /// moves change only their positions.
    /// Serial and deterministic; scale-free steps, so scaling by 2^k gives the scaled result bit for bit.
    /// </summary>
    internal sealed class TetMeshImprover
    {
        readonly List<Vector3d> pos;
        readonly List<Index4i> tets = new List<Index4i>();
        readonly List<bool> alive = new List<bool>();
        readonly List<List<int>> vtets;
        readonly HashSet<(int, int, int)> boundaryFaces = new HashSet<(int, int, int)>();
        readonly List<bool> boundaryVertex;
        readonly Stack<int> free = new Stack<int>();
        internal readonly Dictionary<string, long> Counts = new Dictionary<string, long>();
        /// <summary> tets with a smallest dihedral angle below this are worked on </summary>
        internal double TargetDegrees = 10;
        /// <summary>
        /// opt-in objective on both ends (Klingner's thesis ch. 3-5, "op 4"): the quality of a tet is min(smallest dihedral,
        /// TargetDegrees + MaxDihedralDegrees - largest dihedral), so a tet reaches TargetDegrees exactly when its smallest dihedral
        /// is at least TargetDegrees and its largest at most MaxDihedralDegrees. 0, negative, NaN, below 70.6 or from 180 = off: the quality
        /// is the smallest dihedral and nothing here runs (see ObjectiveActive for the values that are off)
        /// </summary>
        internal double MaxDihedralDegrees = 0;
        /// <summary>
        /// with MaxDihedralDegrees: no operation may leave a tet with a smallest dihedral below min(TargetDegrees, the smallest
        /// dihedral of the tets it replaces): trading a tet that is too flat on the max side for one below the floor is refused
        /// </summary>
        internal bool MaxDihedralGuard = true;
        internal int MaxPasses = 20;
        internal int MaxRing = 8;
        internal Func<bool> CancelF = () => false;
        /// <summary>
        /// boundary smoothing: if set, boundary vertices may move (in any direction, or in their tangent plane with TangentOnly), at
        /// most BoundarySlideLimit from their first position, if the swept region touches no input triangle and the moved boundary
        /// triangles cut no other one (exact)
        /// </summary>
        internal DMeshAABBTree3 InputTree;
        internal double BoundarySlideLimit = 0;
        /// <summary> boundary moves only in the tangent plane of the vertex's boundary fan; false: any direction (still within the limit) </summary>
        internal bool TangentOnly = false;
        /// <summary>
        /// if set, a moved boundary triangle has to lie within EnvelopeDistance of this mesh (TriangleDeviationBounds.IsWithin, as Reducer.MaxDeviation); then InputTree
        /// may be null: the boundary is the input surface itself, and may move within the tolerance
        /// </summary>
        internal DMeshAABBTree3 EnvelopeTree;
        internal TriangleDeviationBounds EnvelopeBounds;
        internal double EnvelopeDistance;
        bool slides { get { return (InputTree != null || EnvelopeTree != null) && BoundarySlideLimit > 0; } }
        /// <summary>
        /// (#3297 prototype) without InputTree: a bad tet that nothing else improves gets a point on one of its boundary edges or faces
        /// (in place) or at its barycenter, with a cavity grown while the worst new tet improves
        /// </summary>
        internal bool InPlaneInsertion = false;
        /// <summary>
        /// (#3297 prototype) once at most 1 % of the tets are below this smallest dihedral angle, no more points are added; flips, moves and
        /// contractions, which do not add tets for good, go on. 0 = off
        /// </summary>
        internal double StopAtFirstPercentile = 0;
        /// <summary>
        /// above 0, with StopAtFirstPercentile: as StallStopPasses, but only from the pass on that finds that target reached. A mesh that misses it goes on, so
        /// the stop never costs the target, only small gains above it
        /// </summary>
        internal int StallStopAtTarget = 0;
        /// <summary>
        /// no more points are added once this many more were added than contracted away: a mesh that does not converge otherwise grows without end.
        /// Counted, not timed. 0 = no limit
        /// </summary>
        internal long MaxAddedPoints = 0;
        bool growthOff;
        internal readonly long[] Census = new long[6];   // tried / kept: boundary edge, boundary face, interior

        internal TetMeshImprover(TetMesh3 m)
        {
            pos = new List<Vector3d>(m.Vertices);
            vtets = new List<List<int>>(pos.Count);
            for (int i = 0; i < pos.Count; ++i) vtets.Add(new List<int>());
            boundaryVertex = new List<bool>(new bool[pos.Count]);
            foreach (Index3i f in m.BoundaryTriangles) {
                boundaryFaces.Add(key(f.a, f.b, f.c));
                boundaryVertex[f.a] = boundaryVertex[f.b] = boundaryVertex[f.c] = true;
            }
            foreach (Index4i t in m.Tets) add_tet(t);
            reset_counts();
            orig = new List<Vector3d>(pos);
            bfaces = new List<Index3i>(m.BoundaryTriangles);
            vfaces = new List<List<int>>(pos.Count);
            for (int i = 0; i < pos.Count; ++i) vfaces.Add(new List<int>());
            for (int f = 0; f < bfaces.Count; ++f) for (int j = 0; j < 3; ++j) vfaces[bfaces[f][j]].Add(f);
        }

        readonly List<Vector3d> orig;
        readonly List<Index3i> bfaces;                    // boundary triangles (outward), fixed topology
        readonly List<List<int>> vfaces;
        // a uniform grid of the boundary triangles, for the exact self-intersection test of boundary moves. Static: each triangle
        // is registered once with the box of its ORIGINAL corners grown by BoundarySlideLimit, which contains the triangle at
        // every later time (no corner ever gets farther than the limit from its original position), so the grid is never stale.
        // Triangles that would span more than MaxCellsPerFace cells go to a list that every query checks.
        double cell;
        /// <summary> (tests) the grid's cell size (0 = automatic) and the cell count above which a face goes to the always-checked list </summary>
        internal double GridCell = 0;
        internal int MaxCellsPerFace = 64;
        readonly Dictionary<(long, long, long), List<int>> grid = new Dictionary<(long, long, long), List<int>>();
        readonly List<int> bigFaces = new List<int>();

        void build_grid()
        {
            var lens = new List<double>();
            foreach (Index3i f in bfaces) lens.Add(orig[f.a].Distance(orig[f.b]));
            lens.Sort();
            cell = GridCell > 0 ? GridCell : (lens.Count > 0 ? 2 * lens[lens.Count / 2] : 0) + 2 * BoundarySlideLimit;
            if (!(cell > 0)) cell = 1;
            for (int f = 0; f < bfaces.Count; ++f) {
                AxisAlignedBox3d b = reach_box(f);
                if (cell_count(b) > MaxCellsPerFace) { bigFaces.Add(f); continue; }
                foreach (var k in cells(b)) { if (!grid.TryGetValue(k, out var l)) grid[k] = l = new List<int>(); l.Add(f); }
            }
        }

        // the box that contains face f at any time: its original corners' box grown by the slide limit
        AxisAlignedBox3d reach_box(int f)
        {
            Index3i t = bfaces[f];
            var b = new AxisAlignedBox3d(orig[t.a]); b.Contain(orig[t.b]); b.Contain(orig[t.c]);
            b.Expand(BoundarySlideLimit);
            return b;
        }
        long cell_count(AxisAlignedBox3d b)
        {
            long nx = MathUtil.FloorToLongSaturating(b.Max.x / cell) - MathUtil.FloorToLongSaturating(b.Min.x / cell) + 1, ny = MathUtil.FloorToLongSaturating(b.Max.y / cell) - MathUtil.FloorToLongSaturating(b.Min.y / cell) + 1,
                nz = MathUtil.FloorToLongSaturating(b.Max.z / cell) - MathUtil.FloorToLongSaturating(b.Min.z / cell) + 1;
            return nx * ny * nz;
        }
        IEnumerable<(long, long, long)> cells(AxisAlignedBox3d b)
        {
            long x0 = MathUtil.FloorToLongSaturating(b.Min.x / cell), x1 = MathUtil.FloorToLongSaturating(b.Max.x / cell), y0 = MathUtil.FloorToLongSaturating(b.Min.y / cell),
                y1 = MathUtil.FloorToLongSaturating(b.Max.y / cell), z0 = MathUtil.FloorToLongSaturating(b.Min.z / cell), z1 = MathUtil.FloorToLongSaturating(b.Max.z / cell);
            for (long x = x0; x <= x1; ++x) for (long y = y0; y <= y1; ++y) for (long z = z0; z <= z1; ++z) yield return (x, y, z);
        }

        static (int, int, int) key(int a, int b, int c)
        {
            if (a > b) { int x = a; a = b; b = x; }
            if (b > c) { int x = b; b = c; c = x; }
            if (a > b) { int x = a; a = b; b = x; }
            return (a, b, c);
        }

        // undo journal of a split: tets added (id; fromFree: popped from the free stack, else appended) and removed (id, tet; its
        // id pushed on the free stack). Undone in reverse order, these stack operations restore the stack exactly
        List<(int id, Index4i t, bool added, bool fromFree)> tetLog;
        // undo journal of a split's grid registrations: the lists appended to (each append is at the list's end)
        List<List<int>> gridLog;

        // per vertex: bumped whenever a tet at the vertex is added or removed, or the vertex moves (memo of failed operations)
        readonly List<int> ver = new List<int>();
        int ver_of(int v) { while (ver.Count <= v) ver.Add(0); return ver[v]; }
        void bump(int v) { while (ver.Count <= v) ver.Add(0); ver[v]++; }

        int add_tet(Index4i t)
        {
            int id;
            bool fromFree = free.Count > 0;
            if (compoundJournal != null && tetLog == null) {
                for (int i = 0; i < 4; ++i) compoundJournal.SaveVert(t[i], pos[t[i]], this);
                if (fromFree) {
                    int fid = free.Peek();
                    compoundJournal.SaveTet(fid, this);
                    compoundJournal.freeOps.Add((true, fid));
                }
            }
            if (fromFree) { id = free.Pop(); tets[id] = t; alive[id] = true; }
            else { id = tets.Count; tets.Add(t); alive.Add(true); }
            for (int i = 0; i < 4; ++i) { vtets[t[i]].Add(id); bump(t[i]); }
            tetLog?.Add((id, t, true, fromFree));
            return id;
        }

        void remove_tet(int id)
        {
            Index4i t = tets[id];
            if (compoundJournal != null && tetLog == null) {
                compoundJournal.SaveTet(id, this);
                for (int i = 0; i < 4; ++i) compoundJournal.SaveVert(t[i], pos[t[i]], this);
                compoundJournal.freeOps.Add((false, id));
            }
            for (int i = 0; i < 4; ++i) { vtets[t[i]].Remove(id); bump(t[i]); }
            alive[id] = false;
            free.Push(id);
            tetLog?.Add((id, t, false, false));
        }

        /// <summary> smallest dihedral angle in degrees; -1 if not exactly positively oriented </summary>
        internal static double Quality(Vector3d a, Vector3d b, Vector3d c, Vector3d d)
        {
            if (ExactPredicates.Orient3d(a, b, c, d) <= 0) return -1;
            // outward facet normals; dihedral at the edge of facets i, j is pi - angle(n_i, n_j)
            Vector3d n0 = (c - b).Cross(d - b), n1 = (d - a).Cross(c - a), n2 = (b - a).Cross(d - a), n3 = (c - a).Cross(b - a);
            double y0 = n0.Cross(n1).Length, x0 = n0.Dot(n1), y1 = n0.Cross(n2).Length, x1 = n0.Dot(n2), y2 = n0.Cross(n3).Length, x2 = n0.Dot(n3);
            double y3 = n1.Cross(n2).Length, x3 = n1.Dot(n2), y4 = n1.Cross(n3).Length, x4 = n1.Dot(n3), y5 = n2.Cross(n3).Length, x5 = n2.Dot(n3);
            // the arc tangents take most of the time and only the smallest dihedral, the largest angle (y, x) between two normals, counts:
            // the others are left out if they are clearly behind it (see clearly_behind), so the result is that of all six, bit for bit
            double y = y0, x = x0;
            if (y1 * x > y * x1) { y = y1; x = x1; }
            if (y2 * x > y * x2) { y = y2; x = x2; }
            if (y3 * x > y * x3) { y = y3; x = x3; }
            if (y4 * x > y * x4) { y = y4; x = x4; }
            if (y5 * x > y * x5) { y = y5; x = x5; }
            double mn = 180;
            if (!clearly_behind(y0, x0, y, x)) mn = Math.Min(mn, dih(y0, x0));
            if (!clearly_behind(y1, x1, y, x)) mn = Math.Min(mn, dih(y1, x1));
            if (!clearly_behind(y2, x2, y, x)) mn = Math.Min(mn, dih(y2, x2));
            if (!clearly_behind(y3, x3, y, x)) mn = Math.Min(mn, dih(y3, x3));
            if (!clearly_behind(y4, x4, y, x)) mn = Math.Min(mn, dih(y4, x4));
            if (!clearly_behind(y5, x5, y, x)) mn = Math.Min(mn, dih(y5, x5));
            return mn;
        }

        // the angle of (yi, xi), yi >= 0, is smaller than that of (y, x) by more than 1e-12: y * xi - yi * x is the sine of the difference
        // times both lengths. Math.Atan2 is off by far less than that, so it cannot return the larger value for (yi, xi). False (then
        // the arc tangent decides) also for NaN, overflow and products near the underflow, and for (y, x) itself
        internal static bool clearly_behind(double yi, double xi, double y, double x)
        {
            return y * xi - yi * x > 1e-12 * ((y + Math.Abs(x)) * (yi + Math.Abs(xi))) + 1e-290;
        }

        static double dih(Vector3d ni, Vector3d nj) { return dih(ni.Cross(nj).Length, ni.Dot(nj)); }
        static double dih(double y, double x) { return 180 - Math.Atan2(y, x) * (180 / Math.PI); }

        // an exactly non-positive tet in the objective's scale (valid tets reach below -1 there: TargetDegrees + MaxDihedralDegrees - 180)
        const double InvalidObjective = -1e9;
        bool invalid_q(double q) { return objective_on() ? q <= InvalidObjective : q < 0; }
        /// <summary>
        /// whether a MaxDihedralDegrees value switches the objective on: no tet has a largest dihedral angle below arccos(1/3) = 70.53 degrees
        /// (the regular tet's), so below 70.6 every tet would miss the target on every pass (minutes of work for nothing); from 180 on no tet
        /// can miss it. Those values, zero, negative values and NaN are off
        /// </summary>
        internal static bool ObjectiveActive(double g) { return g >= 70.6 && g < 180; }
        bool objective_on() { return ObjectiveActive(MaxDihedralDegrees); }
        // while not -infinity: tets with a smallest dihedral below it get InvalidObjective (the guard of one operation's candidates)
        double guardFloor = double.NegativeInfinity;
        // evaluations the guard turned invalid (diagnosis): Counts["guard_trips_<operation>"] counts the candidates of that operation with one,
        // so these keys exist only with the objective on
        long guardTrips;
        void note_guard(string op, long before)
        {
            if (guardTrips == before) return;
            string k = "guard_trips_" + op;
            Counts[k] = (Counts.TryGetValue(k, out long x) ? x : 0) + 1;
        }

        /// <summary> smallest dihedral and largest dihedral of an exactly positive tet; false if it is not exactly positive </summary>
        static bool dihedral_range(Vector3d a, Vector3d b, Vector3d c, Vector3d d, out double mn, out double mx)
        {
            mn = 180; mx = 0;
            if (ExactPredicates.Orient3d(a, b, c, d) <= 0) return false;
            Vector3d n0 = (c - b).Cross(d - b), n1 = (d - a).Cross(c - a), n2 = (b - a).Cross(d - a), n3 = (c - a).Cross(b - a);
            double x;
            x = dih(n0, n1); mn = Math.Min(mn, x); mx = Math.Max(mx, x); x = dih(n0, n2); mn = Math.Min(mn, x); mx = Math.Max(mx, x);
            x = dih(n0, n3); mn = Math.Min(mn, x); mx = Math.Max(mx, x); x = dih(n1, n2); mn = Math.Min(mn, x); mx = Math.Max(mx, x);
            x = dih(n1, n3); mn = Math.Min(mn, x); mx = Math.Max(mx, x); x = dih(n2, n3); mn = Math.Min(mn, x); mx = Math.Max(mx, x);
            return true;
        }

        double quality(int id) { Index4i t = tets[id]; return quality(t.a, t.b, t.c, t.d); }
        double quality(int a, int b, int c, int d)
        {
            if (!objective_on()) return Quality(pos[a], pos[b], pos[c], pos[d]);
            if (!dihedral_range(pos[a], pos[b], pos[c], pos[d], out double mn, out double mx)) return InvalidObjective;
            if (mn < guardFloor) { guardTrips++; return InvalidObjective; }
            return Math.Min(mn, TargetDegrees + (MaxDihedralDegrees - mx));
        }

        // the guard's floor for an operation that replaces the tets ids: min(TargetDegrees, their smallest dihedral); -infinity if off
        double guard_floor(IEnumerable<int> ids)
        {
            if (!objective_on() || !MaxDihedralGuard) return double.NegativeInfinity;
            double f = TargetDegrees;
            foreach (int id in ids) { Index4i t = tets[id]; f = Math.Min(f, Quality(pos[t.a], pos[t.b], pos[t.c], pos[t.d])); }
            return f;
        }

        /// <summary>
        /// with MaxDihedralDegrees: first run the improver on the smallest dihedral alone (the objective off) to completion, then the
        /// objective with the guard, which then keeps what the first phase reached on the min side
        /// </summary>
        internal bool MaxDihedralStaged = false;

        // the counts and the visit budget of one Run (a second Run on the same instance counted on top of the first, and after a spent
        // visit cap did nothing, #1786)
        void reset_counts()
        {
            Counts.Clear();
            foreach (string k in new[] { "edge_removals", "face_removals", "smooth_moves", "boundary_moves", "boundary_refused_input", "boundary_refused_self", "passes", "contractions", "insertions", "split_refused_input" })
                Counts[k] = 0;
            visits = 0; visitCapSpent = false; growthOff = false;
        }

        /// <summary> improves the mesh; Counts and the visit budget (MaxVisits) are those of this Run (a second Run continues on the improved mesh) </summary>
        internal void Run()
        {
            reset_counts(); visitFailed = new VisitEntry[0];       // (a setting may have changed since the last Run)
            if (objective_on() && MaxDihedralStaged) {
                double g = MaxDihedralDegrees;
                MaxDihedralDegrees = 0;
                try { run_phase(); }
                finally { MaxDihedralDegrees = g; }
                splitFailed.Clear(); slideFailed.Clear(); visitFailed = new VisitEntry[0];      // a failed split of the first phase says nothing about the objective's
            }
            if (!visitCapSpent) run_phase();
            classify_left();
        }

        void run_phase()
        {
            stallInit = true; stalled = false;
            hill_climb(MaxPasses);
            // rescue phase (TET_MESHING.md): only if tets below the target are left (a mesh without any would stop after one
            // empty pass anyway; the test saves that scan and keeps the counts as before)
            if (RescuePasses > 0 && !CancelF() && !stalled && !visitCapSpent && any_bad()) {
                ActiveSet = true;
                long p = Counts["passes"];
                try { hill_climb(RescuePasses); }
                finally { ActiveSet = false; }
                Counts["rescue_passes"] = (Counts.TryGetValue("rescue_passes", out long rp) ? rp : 0) + Counts["passes"] - p;
            }
            if (RescueCompoundPasses > 0 && !CancelF() && !stalled && !visitCapSpent && within_compound_bad_cap()) {
                ActiveSet = true;
                try { run_compound_rescue(); }
                finally { ActiveSet = false; }
            }
        }

        /// <summary> passes of the rescue phase (active-set smoothing) after the main passes, if tets below the target are left </summary>
        internal int RescuePasses = 0;
        /// <summary>
        /// rescue-only transactional compound passes after standard rescue (Klingner and Shewchuk 2007, sec. 4.2-4.3):
        /// if tets below TargetDegrees remain after main and rescue passes (and at most RescueCompoundMaxBadTets when positive),
        /// each pass tries a seed edge split (interior or in-plane boundary) or interior edge contraction that may dip quality
        /// temporarily, followed by bounded local hill climbing, and commits only if the modified region's worst quality strictly
        /// rises without degrading any tet below it (exact full rollback otherwise). 0 or less = off.
        /// </summary>
        internal int RescueCompoundPasses = 0;
        /// <summary>
        /// maximum number of bad tets remaining after main and rescue passes for which compound rescue runs.
        /// 0 or less = no cap (MeshTetrahedralization defaults this to 4).
        /// </summary>
        internal int RescueCompoundMaxBadTets = 0;
        /// <summary> maximum local hill-climb passes per compound rescue candidate </summary>
        internal int RescueCompoundLocalPasses = 8;
        /// <summary> maximum local bad-tet visits per compound rescue candidate (keeps per-candidate work O(1) even on large bad regions) </summary>
        internal int RescueCompoundMaxLocalVisits = 128;
        const int MaxCompoundLocalVerts = 32;
        bool allowQualityDip;
        bool ignoreSplitFailed;
        CompoundJournal compoundJournal;
        /// <summary> smoothing of interior vertices also along the active-set direction (Freitag, Jones, Plassmann 1995) </summary>
        internal bool ActiveSet = false;
        bool any_bad() { for (int id = 0; id < tets.Count; ++id) if (alive[id] && scan_quality(id) < TargetDegrees) return true; return false; }
        bool within_compound_bad_cap()
        {
            int n = 0, cap = RescueCompoundMaxBadTets;
            for (int id = 0; id < tets.Count; ++id) {
                if (!alive[id] || !(scan_quality(id) < TargetDegrees)) continue;
                if (cap <= 0) return true;
                if (++n > cap) return false;
            }
            return n > 0;
        }

        // ---- rescue-only transactional compound pass (Klingner & Shewchuk 2007, sec. 4.2-4.3) ----
        // O(cavity) copy-on-write undo journal: records only vertices, tets, boundary faces, free-stack ops,
        // and grid appends touched during a single compound trial (zero full-mesh copies or O(V)/O(T) scans).

        struct VertBackup { public Vector3d pos; public int ver; public List<int> vtets, vfaces; }

        sealed class CompoundJournal
        {
            public int posCount0, verCount0, marginCount0, tetCount0, bfaceCount0;
            public int[] extraVer0;
            public double[] extraMargin0;
            public double cell0;
            public long guardTrips0;
            public Dictionary<string, long> counts0;
            public readonly Dictionary<int, VertBackup> savedVerts = new Dictionary<int, VertBackup>();
            public readonly Dictionary<int, (Index4i tet, bool alive)> savedTets = new Dictionary<int, (Index4i, bool)>();
            public readonly Dictionary<int, Index3i> savedBfaces = new Dictionary<int, Index3i>();
            public readonly List<(bool popped, int id)> freeOps = new List<(bool, int)>();
            public readonly List<List<int>> gridAppends = new List<List<int>>();

            public CompoundJournal(TetMeshImprover imp)
            {
                posCount0 = imp.pos.Count; verCount0 = imp.ver.Count; marginCount0 = imp.slideMargin.Count;
                tetCount0 = imp.tets.Count; bfaceCount0 = imp.bfaces.Count;
                extraVer0 = verCount0 > posCount0 ? new int[verCount0 - posCount0] : Array.Empty<int>();
                for (int i = 0; i < extraVer0.Length; ++i) extraVer0[i] = imp.ver[posCount0 + i];
                extraMargin0 = marginCount0 > posCount0 ? new double[marginCount0 - posCount0] : Array.Empty<double>();
                for (int i = 0; i < extraMargin0.Length; ++i) extraMargin0[i] = imp.slideMargin[posCount0 + i];
                cell0 = imp.cell; guardTrips0 = imp.guardTrips;
                counts0 = new Dictionary<string, long>(imp.Counts);
            }

            public void SaveVert(int v, Vector3d oldPos, TetMeshImprover imp)
            {
                if (v >= posCount0 || savedVerts.ContainsKey(v)) return;
                savedVerts[v] = new VertBackup { pos = oldPos, ver = v < imp.ver.Count ? imp.ver[v] : 0, vtets = new List<int>(imp.vtets[v]), vfaces = new List<int>(imp.vfaces[v]) };
            }

            public void SaveTet(int id, TetMeshImprover imp) { if (id < tetCount0 && !savedTets.ContainsKey(id)) savedTets[id] = (imp.tets[id], imp.alive[id]); }

            public void RecordSplit(List<(int, List<int>, int)> vtetsSnap, List<(int, List<int>)> vfacesSnap, List<(int f, Index3i t)> faceLog,
                List<(int id, Index4i t, bool added, bool fromFree)> splitTetLog, List<List<int>> splitGridLog, TetMeshImprover imp)
            {
                foreach (var (x, oldVtets, oldVer) in vtetsSnap) {
                    if (x >= posCount0 || savedVerts.ContainsKey(x)) continue;
                    List<int> oldVf = null;
                    for (int i = 0; i < vfacesSnap.Count; ++i) if (vfacesSnap[i].Item1 == x) { oldVf = vfacesSnap[i].Item2; break; }
                    savedVerts[x] = new VertBackup { pos = imp.pos[x], ver = oldVer, vtets = new List<int>(oldVtets), vfaces = new List<int>(oldVf ?? imp.vfaces[x]) };
                }
                foreach (var (f, oldFace) in faceLog) if (f < bfaceCount0 && !savedBfaces.ContainsKey(f)) savedBfaces[f] = oldFace;
                foreach (var (id, t, added, fromFree) in splitTetLog) {
                    if (!added) { if (id < tetCount0 && !savedTets.ContainsKey(id)) savedTets[id] = (t, true); freeOps.Add((false, id)); }
                    // dead free-list slot: its old Index4i is never read while alive[id] == false
                    else if (fromFree) { if (id < tetCount0 && !savedTets.ContainsKey(id)) savedTets[id] = (default(Index4i), false); freeOps.Add((true, id)); }
                }
                if (cell0 != 0) gridAppends.AddRange(splitGridLog);
            }
        }

        void restore_meta_on_noop(CompoundJournal j)
        {
            if (ver.Count > j.verCount0) ver.RemoveRange(j.verCount0, ver.Count - j.verCount0);
            for (int i = 0; i < j.extraVer0.Length; ++i) ver[j.posCount0 + i] = j.extraVer0[i];
            if (slideMargin.Count > j.marginCount0) slideMargin.RemoveRange(j.marginCount0, slideMargin.Count - j.marginCount0);
            for (int i = 0; i < j.extraMargin0.Length; ++i) slideMargin[j.posCount0 + i] = j.extraMargin0[i];
            Counts.Clear(); foreach (var kv in j.counts0) Counts[kv.Key] = kv.Value;
            if (visitCapSpent) Counts["work_cap_reached"] = 1;
            guardTrips = j.guardTrips0;
            // boundary grid is built lazily from orig on demand, so resetting cell == 0 restores the exact pre-trial state
            if (j.cell0 == 0 && cell != 0) { cell = 0; grid.Clear(); bigFaces.Clear(); }
        }

        void rollback_journal(CompoundJournal j)
        {
            if (pos.Count > j.posCount0) {
                int n = pos.Count - j.posCount0;
                pos.RemoveRange(j.posCount0, n); orig.RemoveRange(j.posCount0, n);
                vtets.RemoveRange(j.posCount0, n); vfaces.RemoveRange(j.posCount0, n); boundaryVertex.RemoveRange(j.posCount0, n);
            }
            restore_meta_on_noop(j);
            foreach (var kv in j.savedVerts) {
                int v = kv.Key; VertBackup sv = kv.Value;
                pos[v] = sv.pos; if (v < j.verCount0) ver[v] = sv.ver;
                vtets[v].Clear(); vtets[v].AddRange(sv.vtets);
                vfaces[v].Clear(); vfaces[v].AddRange(sv.vfaces);
            }
            int prevTetCount = tets.Count;
            if (tets.Count > j.tetCount0) { int n = tets.Count - j.tetCount0; tets.RemoveRange(j.tetCount0, n); alive.RemoveRange(j.tetCount0, n); }
            foreach (var kv in j.savedTets) { tets[kv.Key] = kv.Value.tet; alive[kv.Key] = kv.Value.alive; }
            for (int k = j.freeOps.Count - 1; k >= 0; --k) { var (popped, id) = j.freeOps[k]; if (popped) free.Push(id); else free.Pop(); }
            if (qualityCache.Length > 0) {
                for (int tid = j.tetCount0; tid < prevTetCount && tid < qualityCache.Length; ++tid) qualityCache[tid].Valid = false;
                foreach (int tid in j.savedTets.Keys) if (tid < qualityCache.Length) qualityCache[tid].Valid = false;
                foreach (var kv in j.savedVerts) foreach (int tid in kv.Value.vtets) if (tid < qualityCache.Length) qualityCache[tid].Valid = false;
            }
            if (j.cell0 != 0) for (int k = j.gridAppends.Count - 1; k >= 0; --k) { var l = j.gridAppends[k]; l.RemoveAt(l.Count - 1); }
            for (int f = bfaces.Count - 1; f >= j.bfaceCount0; --f) { Index3i bf = bfaces[f]; boundaryFaces.Remove(key(bf.a, bf.b, bf.c)); }
            if (bfaces.Count > j.bfaceCount0) bfaces.RemoveRange(j.bfaceCount0, bfaces.Count - j.bfaceCount0);
            foreach (var kv in j.savedBfaces) { Index3i cur = bfaces[kv.Key]; boundaryFaces.Remove(key(cur.a, cur.b, cur.c)); }
            foreach (var kv in j.savedBfaces) { Index3i old = kv.Value; bfaces[kv.Key] = old; boundaryFaces.Add(key(old.a, old.b, old.c)); }
        }

        static int ilogb_pos(double x)
        {
            long bits = BitConverter.DoubleToInt64Bits(x);
            int exp = (int)((bits >> 52) & 0x7FF) - 1023;
            if (exp == -1023) { bits = BitConverter.DoubleToInt64Bits(x * 18014398509481984.0); exp = (int)((bits >> 52) & 0x7FF) - 1023 - 54; }
            return exp;
        }

        // Scale edge differences by a common power of two before squaring so seed ordering never overflows or underflows
        // at extreme finite scales and is bit-identical across all 2^k scales.
        static double scaled_dist2(Vector3d a, Vector3d b, int shift)
        {
            double dx = ExactPoint3.ScaleB(a.x - b.x, shift), dy = ExactPoint3.ScaleB(a.y - b.y, shift), dz = ExactPoint3.ScaleB(a.z - b.z, shift);
            return dx * dx + dy * dy + dz * dz;
        }

        long total_ops() { return Counts["edge_removals"] + Counts["face_removals"] + Counts["smooth_moves"] + Counts["boundary_moves"] + ins_count(); }

        double quality_at(Vector3d a, Vector3d b, Vector3d c, Vector3d d)
        {
            if (!objective_on()) return Quality(a, b, c, d);
            if (!dihedral_range(a, b, c, d, out double mn, out double mx)) return InvalidObjective;
            return Math.Min(mn, TargetDegrees + (MaxDihedralDegrees - mx));
        }

        void local_hill_climb(HashSet<int> localVerts, int maxPasses)
        {
            int localVisits = 0;
            for (int pass = 0; pass < maxPasses && localVisits < RescueCompoundMaxLocalVisits && !CancelF() && !visitCapSpent; ++pass) {
                var seen = new HashSet<int>();
                var bad = new List<(double q, int id)>();
                foreach (int v in localVerts) {
                    if (v >= vtets.Count) continue;
                    foreach (int tid in vtets[v]) {
                        if (!alive[tid] || !seen.Add(tid)) continue;
                        double q = scan_quality(tid);
                        if (q < TargetDegrees) bad.Add((q, tid));
                    }
                }
                if (bad.Count == 0) break;
                bad.Sort();
                long before = total_ops();
                foreach (var (_, tid) in bad) {
                    if (CancelF() || localVisits >= RescueCompoundMaxLocalVisits) break;
                    if (!alive[tid] || quality(tid) >= TargetDegrees) continue;
                    if (MaxVisits > 0 && visits >= MaxVisits) { Counts["work_cap_reached"] = 1; visitCapSpent = true; break; }
                    visits++; localVisits++;
                    Index4i cur = tets[tid]; int v0 = pos.Count; long op0 = total_ops();
                    improve(tid);
                    if (total_ops() > op0 && localVerts.Count < MaxCompoundLocalVerts) {
                        for (int i = 0; i < 4 && localVerts.Count < MaxCompoundLocalVerts; ++i) {
                            int u = cur[i]; localVerts.Add(u);
                            foreach (int nt in vtets[u]) { Index4i qt = tets[nt]; for (int k = 0; k < 4 && localVerts.Count < MaxCompoundLocalVerts; ++k) localVerts.Add(qt[k]); }
                        }
                        for (int nv = v0; nv < pos.Count && localVerts.Count < MaxCompoundLocalVerts; ++nv) {
                            localVerts.Add(nv);
                            foreach (int nt in vtets[nv]) { Index4i qt = tets[nt]; for (int k = 0; k < 4 && localVerts.Count < MaxCompoundLocalVerts; ++k) localVerts.Add(qt[k]); }
                        }
                    }
                }
                if (visitCapSpent || total_ops() == before) break;
            }
        }

        bool compound_improved(CompoundJournal j)
        {
            var touched = new HashSet<int>();
            foreach (int tid in j.savedTets.Keys) touched.Add(tid);
            for (int tid = j.tetCount0; tid < tets.Count; ++tid) touched.Add(tid);
            foreach (var kv in j.savedVerts) {
                foreach (int tid in kv.Value.vtets) touched.Add(tid);
                if (kv.Key < vtets.Count) foreach (int tid in vtets[kv.Key]) touched.Add(tid);
            }
            for (int v = j.posCount0; v < pos.Count; ++v) foreach (int tid in vtets[v]) touched.Add(tid);

            Vector3d posBefore(int u) { return j.savedVerts.TryGetValue(u, out VertBackup sv) ? sv.pos : pos[u]; }

            bool guardOn = objective_on() && MaxDihedralGuard, hasBefore = false, hasAfter = false;
            double beforeWorst = 180, afterWorst = 180, beforeMinDih = TargetDegrees, afterMinDih = 180;
            foreach (int tid in touched) {
                bool inBefore = tid < j.tetCount0 && (j.savedTets.TryGetValue(tid, out var st) ? st.alive : alive[tid]);
                Index4i bt = inBefore ? (j.savedTets.TryGetValue(tid, out var st2) ? st2.tet : tets[tid]) : default;
                bool inAfter = tid < alive.Count && alive[tid];
                Index4i at = inAfter ? tets[tid] : default;
                if (inBefore && inAfter && at == bt && pos[at.a] == posBefore(at.a) && pos[at.b] == posBefore(at.b) && pos[at.c] == posBefore(at.c) && pos[at.d] == posBefore(at.d))
                    continue;
                if (inBefore) {
                    hasBefore = true;
                    Vector3d pa = posBefore(bt.a), pb = posBefore(bt.b), pc = posBefore(bt.c), pd = posBefore(bt.d);
                    beforeWorst = Math.Min(beforeWorst, quality_at(pa, pb, pc, pd));
                    if (guardOn) beforeMinDih = Math.Min(beforeMinDih, Quality(pa, pb, pc, pd));
                }
                if (inAfter) {
                    hasAfter = true;
                    double aq = quality_at(pos[at.a], pos[at.b], pos[at.c], pos[at.d]);
                    if (double.IsNaN(aq) || invalid_q(aq)) return false;
                    afterWorst = Math.Min(afterWorst, aq);
                    if (guardOn) afterMinDih = Math.Min(afterMinDih, Quality(pos[at.a], pos[at.b], pos[at.c], pos[at.d]));
                }
            }
            if (!hasBefore || !hasAfter) return false;
            if (guardOn && afterMinDih < beforeMinDih) return false;
            return afterWorst > beforeWorst;
        }

        List<(bool isSplit, int a, int b)> compound_seeds(int id)
        {
            Index4i t = tets[id];
            double maxDelta = 0;
            for (int i = 0; i < 4; ++i) for (int j = i + 1; j < 4; ++j) {
                Vector3d d = pos[t[i]] - pos[t[j]];
                maxDelta = Math.Max(maxDelta, Math.Max(Math.Abs(d.x), Math.Max(Math.Abs(d.y), Math.Abs(d.z))));
            }
            int shift = maxDelta > 0 && !double.IsInfinity(maxDelta) ? -ilogb_pos(maxDelta) : 0;

            var seeds = new List<(bool isSplit, int a, int b)>();
            if (Insertion) {
                var e = new List<(double, int, int)>(6);
                for (int i = 0; i < 4; ++i) for (int j = i + 1; j < 4; ++j) e.Add((-scaled_dist2(pos[t[i]], pos[t[j]], shift), t[i], t[j]));
                e.Sort();
                foreach (var (_, a, b) in e) seeds.Add((true, a, b));
            }
            if (Contraction) {
                var e = new List<(double, int, int)>(6);
                for (int i = 0; i < 4; ++i) for (int j = i + 1; j < 4; ++j) e.Add((scaled_dist2(pos[t[i]], pos[t[j]], shift), t[i], t[j]));
                e.Sort();
                foreach (var (_, a, b) in e) { if (!boundaryVertex[a]) seeds.Add((false, a, b)); if (!boundaryVertex[b]) seeds.Add((false, b, a)); }
            }
            return seeds;
        }

        /// <summary> (tests) called with true before a compound trial and with false after its rollback </summary>
        internal Action<bool> CompoundTrialForTest;

        bool try_compound_tet(int id, ref long attempts)
        {
            Index4i t = tets[id];
            var seeds = compound_seeds(id);
            if (seeds.Count == 0) return false;

            foreach (var (isSplit, a, b) in seeds) {
                if (CancelF() || visitCapSpent) break;
                if (MaxVisits > 0 && visits >= MaxVisits) { Counts["work_cap_reached"] = 1; visitCapSpent = true; break; }
                visits++;
                CompoundTrialForTest?.Invoke(true);
                var journal = new CompoundJournal(this);
                compoundJournal = journal; ignoreSplitFailed = true;
                bool seeded;
                try {
                    allowQualityDip = true;
                    try { seeded = isSplit ? try_split(a, b) : try_contract(a, b); }
                    finally { allowQualityDip = false; }
                    if (!seeded) { restore_meta_on_noop(journal); continue; }
                    attempts++;
                    var localVerts = new HashSet<int> { t.a, t.b, t.c, t.d };
                    foreach (int v in journal.savedVerts.Keys) localVerts.Add(v);
                    for (int v = journal.posCount0; v < pos.Count; ++v) localVerts.Add(v);
                    local_hill_climb(localVerts, RescueCompoundLocalPasses);
                    if (!CancelF() && compound_improved(journal)) return true;
                    rollback_journal(journal);
                    CompoundTrialForTest?.Invoke(false);
                } finally { compoundJournal = null; ignoreSplitFailed = false; }
            }
            return false;
        }

        void run_compound_rescue()
        {
            long passes = 0, attempts = 0, accepted = 0;
            for (int pass = 0; pass < RescueCompoundPasses && !CancelF() && !visitCapSpent; ++pass) {
                var bad = new List<(double q, int id)>();
                for (int id = 0; id < tets.Count; ++id) if (alive[id]) { double q = scan_quality(id); if (q < TargetDegrees) bad.Add((q, id)); }
                if (bad.Count == 0) break;
                bad.Sort();
                passes++;
                long acceptedBefore = accepted;
                foreach (var (_, id) in bad) {
                    if (CancelF() || visitCapSpent) break;
                    if (!alive[id] || quality(id) >= TargetDegrees) continue;
                    if (MaxVisits > 0 && visits >= MaxVisits) { Counts["work_cap_reached"] = 1; visitCapSpent = true; break; }
                    if (try_compound_tet(id, ref attempts)) accepted++;
                }
                if (accepted == acceptedBefore) break;
            }
            Counts["rescue_compound_passes"] = (Counts.TryGetValue("rescue_compound_passes", out long cp) ? cp : 0) + passes;
            Counts["rescue_compound_attempts"] = (Counts.TryGetValue("rescue_compound_attempts", out long ca) ? ca : 0) + attempts;
            Counts["rescue_compound_accepted"] = (Counts.TryGetValue("rescue_compound_accepted", out long ck) ? ck : 0) + accepted;
        }

        /// <summary>
        /// the steepest ascent direction of the smallest dihedral angle of v's star (Freitag, Jones, Plassmann 1995): the point of
        /// least norm in the convex hull of the gradients of the near-worst tets (within ActiveBand degrees of the worst), found by
        /// Gilbert's iteration; zero if there is no direction that raises all of them
        /// </summary>
        Vector3d active_direction(int v, double worstQ, double eps)
        {
            Vector3d p0 = pos[v];
            var gs = new List<Vector3d>();
            foreach (int id in vtets[v]) {
                double q = quality(id);
                if (!(q <= worstQ + ActiveBand)) continue;
                Vector3d g = Vector3d.Zero;
                for (int axis = 0; axis < 3; ++axis) {
                    Vector3d dv = Vector3d.Zero; dv[axis] = eps;
                    pos[v] = p0 + dv; double qp = quality(id);
                    pos[v] = p0 - dv; double qm = quality(id);
                    g[axis] = qp - qm;
                }
                pos[v] = p0;
                gs.Add(g);
            }
            return MinNormInHull(gs);
        }

        /// <summary>
        /// the point of least norm in the convex hull of gs (Gilbert's iteration, 64 steps); zero when it is below 1e-9 of the
        /// longest gradient (no direction raises all of them to first order). A candidate step only: the smoothing keeps a move only if the star's worst angle rises
        /// </summary>
        internal static Vector3d MinNormInHull(List<Vector3d> gs)
        {
            if (gs.Count == 0) return Vector3d.Zero;
            Vector3d x = gs[0];
            for (int it = 0; it < 64; ++it) {
                int best = 0; double bd = double.MaxValue;
                for (int i = 0; i < gs.Count; ++i) { double d = gs[i].Dot(x); if (d < bd) { bd = d; best = i; } }
                Vector3d e = x - gs[best];
                double ee = e.LengthSquared;
                if (!(ee > 0) || !(x.Dot(e) > 1e-12 * x.LengthSquared)) break;
                double t = Math.Min(1, x.Dot(e) / ee);
                x = x - t * e;
            }
            // the origin in the hull: the iteration only approaches it; call that no direction (relative, so scale-free)
            double gmax = 0;
            foreach (Vector3d g in gs) gmax = Math.Max(gmax, g.Length);
            if (!(x.Length > 1e-9 * gmax)) return Vector3d.Zero;
            return x;
        }
        /// <summary> tets within this many degrees of the worst of a star are active in the active-set direction </summary>
        internal double ActiveBand = 1;

        /// <summary>
        /// with the objective on (not time-based, so deterministic): stop when MaxDihedralStallPasses passes in a row neither lower the
        /// number of tets below the target nor raise the worst quality by more than MaxDihedralStallDegrees, beyond the best of both so
        /// far, while more than 1 / MaxDihedralStallFraction of the tets are below the target (a target the shape cannot meet keeps many
        /// tets bad, and every pass then works on all of them for a sliver of progress; a short tail of a few tets does not stall). Counts["maxdih_stall_stop"] = 1 when it stops the run. 0 = never
        /// </summary>
        internal int MaxDihedralStallPasses = 4;
        internal double MaxDihedralStallDegrees = 0.1;
        /// <summary> the stall stop applies only while more than 1 / this of the tets are below the target (a short tail of a few tets still makes progress after a plateau) </summary>
        internal int MaxDihedralStallFraction = 100;
        bool stallInit = true, stalled;
        int stallBestBad, stallCount;
        double stallBestWorst;

        /// <summary>
        /// work cap over every operation (opt-in, MeshTetrahedralization.MaxImproveVisitsPerVertex): at most this many visits of a bad tet (one visit
        /// tries edge removal, face removal, contraction, split, smoothing and boundary moves on it) over the whole run, all phases and the rescue
        /// passes together. 0 = no cap (the default: the run is bit for bit as without the option). A count, never wall-clock, so the result is
        /// deterministic and the same for every 2^k scale. When spent the improvement ends and Counts["work_cap_reached"] = 1 (only then the key exists).
        /// </summary>
        internal long MaxVisits = 0;
        long visits;
        bool visitCapSpent;
        /// <summary> the visits made so far </summary>
        internal long Visits { get { return visits; } }

        /// <summary>
        /// (tests, reference) true: the loop as before the scan cache of #1154, every pass computes the quality of every alive tet again. False (the default):
        /// the scans of a pass (the list of bad tets, any_bad) reuse the quality of a tet whose four vertices and their versions are unchanged since
        /// it was computed (the quality is a function of the four positions and of the objective's settings, which the entry records too;
        /// every change of a position or of a tet bumps the versions of its vertices), so a pass costs the operations on the bad tets and an
        /// integer comparison per other tet. The output is the same bit for bit. The cache takes about 64 bytes per tet id and does not shrink
        /// within a run (the ids of removed tets are reused).
        /// It also turns off what else only saves work and must not change the output: the memory of failed visits (visitFailed), the early end of a
        /// split's scan, the bound of the edge removal's table, and a contraction's quality check before its link condition.
        /// </summary>
        internal bool ReferenceHillClimb = false;
        /// <summary> (diagnosis) qualities the scans computed / took from the cache </summary>
        internal long ScanQualityComputed, ScanQualityCached;
        struct QualityEntry { public bool Valid; public Index4i Tet, Vers; public double Q, Target, MaxDih; }
        QualityEntry[] qualityCache = new QualityEntry[0];
        // the quality of a tet of the mesh as it stands between two operations, where the versions tell every change. Not while an operation
        // is under way that may be undone: undoing sets the versions back, and the next one would count up to the same numbers
        double star_quality(int id) { return ReferenceHillClimb || tetLog != null || guardFloor != double.NegativeInfinity ? quality(id) : cached_quality(id, out _); }
        // only for the scans and star_quality (guardFloor is off there: the guard changes the value)
        double scan_quality(int id)
        {
            if (ReferenceHillClimb) { ScanQualityComputed++; return quality(id); }
            double q = cached_quality(id, out bool cached);
            if (cached) ScanQualityCached++; else ScanQualityComputed++;
            return q;
        }
        double cached_quality(int id, out bool cached)
        {
            cached = true;
            Index4i t = tets[id];
            var vers = new Index4i(ver_of(t.a), ver_of(t.b), ver_of(t.c), ver_of(t.d));
            if (id >= qualityCache.Length) Array.Resize(ref qualityCache, Math.Max(tets.Count, Math.Max(id + 1, 2 * qualityCache.Length)));
            ref QualityEntry e = ref qualityCache[id];
            if (e.Valid && e.Tet == t && e.Vers == vers && e.Target == TargetDegrees && e.MaxDih.Equals(MaxDihedralDegrees)) return e.Q;
            cached = false;
            double q = quality(id);
            e = new QualityEntry { Valid = true, Tet = t, Vers = vers, Q = q, Target = TargetDegrees, MaxDih = MaxDihedralDegrees };
            return q;
        }

        /// <summary>
        /// opt-in (default 0 = off, the run is bit for bit as without it): end a phase of passes (the main passes, and separately the rescue passes) when this many passes
        /// in a row made no progress, judged at the start of each pass against the previous one: progress is a lower number of tets below
        /// the target by at least StallMinDrop of it, or a worst quality that rose by more than StallMinWorstGain degrees. A run whose bad tets
        /// are left with slow creeping steps (#1154: 200 passes at SliverDihedralDegrees 20 to 30) ends early, with the tets below the target
        /// that it still had; the pass that judges is counted in Counts["passes"] and does not run its operations; Counts["stall_stop"] counts the phases it ended (the key exists only then).
        /// </summary>
        internal int StallStopPasses = 0;
        /// <summary> (StallStopPasses) the fraction of the tets below the target that a pass must remove to count as progress </summary>
        internal double StallMinDrop = 0.01;
        /// <summary> (StallStopPasses) the rise of the worst quality, in degrees, that counts as progress </summary>
        internal double StallMinWorstGain = 0.1;

        /// <summary>
        /// (StallStopPasses) the rule as a function of the sequence of passes: Observe is called at the start of every pass with the number of tets below the target and the worst
        /// quality; it returns true when StallStopPasses passes in a row made no progress against the previous one. The first call only records.
        /// </summary>
        internal sealed class StallRule
        {
            readonly int passes; readonly double minDrop, minWorstGain;
            int prevBad = -1, run; double prevWorst;
            internal StallRule(int passes, double minDrop, double minWorstGain) { this.passes = passes; this.minDrop = minDrop; this.minWorstGain = minWorstGain; }
            internal bool Observe(int bad, double worst)
            {
                bool stop = false;
                if (prevBad >= 0) {
                    bool progress = bad <= prevBad * (1 - minDrop) || worst > prevWorst + minWorstGain;
                    run = progress ? 0 : run + 1;
                    stop = run >= passes;
                }
                prevBad = bad; prevWorst = worst;
                return stop;
            }
        }

        void hill_climb(int maxPasses)
        {
            StallRule stall = StallStopPasses > 0 ? new StallRule(StallStopPasses, StallMinDrop, StallMinWorstGain) : null, atTarget = null;
            for (int pass = 0; pass < maxPasses && !CancelF(); ++pass) {
                Counts["passes"]++;
                long before = Counts["edge_removals"] + Counts["face_removals"] + Counts["smooth_moves"] + Counts["boundary_moves"] + ins_count();
                // the bad tets, worst first (ids for ties: deterministic)
                var bad = new List<(double q, int id)>();
                int nAlive = 0;
                for (int id = 0; id < tets.Count; ++id)
                    if (alive[id]) { nAlive++; double q = scan_quality(id); if (q < TargetDegrees) bad.Add((q, id)); }
                bad.Sort();
                if (StopAtFirstPercentile > 0) {
                    int below = 0;
                    while (below < bad.Count && bad[below].q < StopAtFirstPercentile) ++below;
                    if (below <= (nAlive - 1) / 100) {
                        growthOff = true; Counts["target_reached"] = 1;
                        if (StallStopAtTarget > 0 && atTarget == null) atTarget = new StallRule(StallStopAtTarget, StallMinDrop, StallMinWorstGain);
                    } else atTarget = null;
                }
                double worstNow = bad.Count > 0 ? bad[0].q : double.MaxValue;
                if (stall != null && stall.Observe(bad.Count, worstNow) || atTarget != null && atTarget.Observe(bad.Count, worstNow)) {
                    Counts["stall_stop"] = (Counts.TryGetValue("stall_stop", out long ss) ? ss : 0) + 1;
                    break;          // (the pass that judges is counted in Counts["passes"], and does not run its operations)
                }
                if (objective_on() && MaxDihedralStallPasses > 0 && bad.Count * MaxDihedralStallFraction > nAlive) {
                    double worst = bad[0].q;
                    if (stallInit) { stallInit = false; stallBestBad = bad.Count; stallBestWorst = worst; stallCount = 0; }
                    else if (bad.Count < stallBestBad || worst > stallBestWorst + MaxDihedralStallDegrees) {
                        stallBestBad = Math.Min(stallBestBad, bad.Count); stallBestWorst = Math.Max(stallBestWorst, worst); stallCount = 0;
                    }
                    else if (++stallCount >= MaxDihedralStallPasses) { Counts["maxdih_stall_stop"] = 1; stalled = true; break; }
                }
                foreach (var (q0, id) in bad) {
                    if (CancelF()) break;
                    if (!alive[id] || star_quality(id) >= TargetDegrees) continue;
                    // the work cap (opt-in): when the budget is spent, the improvement ends (the worst tets are visited first in each pass)
                    if (MaxVisits > 0 && visits >= MaxVisits) { Counts["work_cap_reached"] = 1; visitCapSpent = true; break; }
                    visits++;
                    improve(id);
                    if (MaxAddedPoints > 0 && !growthOff && added_points() >= MaxAddedPoints) { growthOff = true; Counts["growth_limit_reached"] = 1; }
                }
                if (visitCapSpent) break;
                if (Counts["edge_removals"] + Counts["face_removals"] + Counts["smooth_moves"] + Counts["boundary_moves"] + ins_count() == before) break;
            }
        }

        long added_points() { return (Counts.TryGetValue("insertions", out long a) ? a : 0) - (Counts.TryGetValue("contractions", out long b) ? b : 0); }

        long ins_count() { return (Counts.TryGetValue("insertions", out long a) ? a : 0) + (Counts.TryGetValue("contractions", out long b) ? b : 0); }

        void classify_left()
        {
            // what is left, by the number of boundary vertices and boundary facets
            for (int id = 0; id < tets.Count; ++id) {
                if (!alive[id] || quality(id) >= TargetDegrees) continue;
                Index4i t = tets[id];
                int nv = 0, nf = 0;
                for (int i = 0; i < 4; ++i) {
                    if (boundaryVertex[t[i]]) nv++;
                    if (boundaryFaces.Contains(key(t[Delaunay3.FacetIndices[i, 0]], t[Delaunay3.FacetIndices[i, 1]], t[Delaunay3.FacetIndices[i, 2]]))) nf++;
                }
                string k = "left_v" + nv + "_f" + nf;
                Counts[k] = (Counts.TryGetValue(k, out long x) ? x : 0) + 1;
            }
        }

        // ---- diagnosis (docs/algorithms/TET_MESHING.md): why the tets left below the target stay there ----

        bool dry;
        double lastDp;
        string lastContract;
        string lastFace, lastBoundary;
        /// <summary> (diagnosis) one line per tet left below TargetDegrees after Diagnose() </summary>
        internal readonly List<string> DiagnosticLines = new List<string>();

        /// <summary>
        /// (diagnosis) for every tet left below TargetDegrees: its shape, how it touches the boundary, and why each operation fails
        /// on it (side-effect free: the operations run with dry set; splits are not tried). Adds "diag_*" counts.
        /// </summary>
        internal void Diagnose()
        {
            var bedges = new HashSet<(int, int)>();
            foreach (Index3i f in bfaces) for (int j = 0; j < 3; ++j) { int a = f[j], b = f[(j + 1) % 3]; bedges.Add(a < b ? (a, b) : (b, a)); }
            if (slides && cell == 0) build_grid();
            dry = true;
            var snapshot = new Dictionary<string, long>(Counts);
            var add = new Dictionary<string, long>();
            Action<string> inc = (k) => add[k] = (add.TryGetValue(k, out long x) ? x : 0) + 1;
            for (int id = 0; id < tets.Count; ++id) {
                if (!alive[id]) continue;
                double q = quality(id);
                if (q >= TargetDegrees) continue;
                Index4i t = tets[id];
                int nv = 0, nf = 0, ne = 0;
                for (int i = 0; i < 4; ++i) {
                    if (boundaryVertex[t[i]]) nv++;
                    if (boundaryFaces.Contains(key(t[Delaunay3.FacetIndices[i, 0]], t[Delaunay3.FacetIndices[i, 1]], t[Delaunay3.FacetIndices[i, 2]]))) nf++;
                }
                for (int i = 0; i < 4; ++i) for (int j = i + 1; j < 4; ++j) { int a = t[i], b = t[j]; if (bedges.Contains(a < b ? (a, b) : (b, a))) ne++; }
                string touch = nf > 0 ? "facet" + nf : ne > 0 ? "edge" + ne : nv > 0 ? "vertex" + nv : "interior";
                string shape = Shape(pos[t.a], pos[t.b], pos[t.c], pos[t.d]);
                inc("diag_touch_" + touch); inc("diag_shape_" + shape);
                bool can = false;
                // the shortest edge: boundary edge, chord between two boundary vertices, or with an interior end; ratio to the longest
                int sa = -1, sb = -1; double smin = double.MaxValue, smax = 0;
                for (int i = 0; i < 4; ++i) for (int j = i + 1; j < 4; ++j) { double l = pos[t[i]].Distance(pos[t[j]]); smax = Math.Max(smax, l); if (l < smin) { smin = l; sa = t[i]; sb = t[j]; } }
                string sk = bedges.Contains(sa < sb ? (sa, sb) : (sb, sa)) ? "bedge" : boundaryVertex[sa] && boundaryVertex[sb] ? "chord" : boundaryVertex[sa] || boundaryVertex[sb] ? "mixed" : "inner";
                if (shape == "needle" || shape == "wedge") {
                    inc("diag_short_" + sk);
                    if (Contraction) {
                        if (try_contract(sa, sb)) can = true;
                        string r1 = lastContract;
                        if (try_contract(sb, sa)) can = true;
                        string r2 = lastContract;
                        inc("diag_contract_" + sk + "_" + (string.CompareOrdinal(r1, r2) < 0 ? r1 + "_" + r2 : r2 + "_" + r1));
                        if (BoundarySlideLimit > 0) shape += "/short_in_caps:" + (smin / BoundarySlideLimit).ToString("F2", System.Globalization.CultureInfo.InvariantCulture) + "/long_in_caps:" + (smax / BoundarySlideLimit).ToString("F2", System.Globalization.CultureInfo.InvariantCulture);
                    }
                }
                shape += "/" + sk + ":" + (smin / smax).ToString("F2", System.Globalization.CultureInfo.InvariantCulture);
                // operations, as improve() would try them (all but the splits, which have no dry run)
                var why = new List<string>();
                for (int i = 0; i < 4; ++i) for (int j = i + 1; j < 4; ++j) {
                    int a = t[i], b = t[j];
                    bool be = bedges.Contains(a < b ? (a, b) : (b, a));
                    lastDp = double.NaN;
                    if (try_edge_removal(a, b)) { can = true; why.Add("E+"); continue; }
                    int m = 0; foreach (int k in vtets[a]) if (idx2(tets[k], b)) m++;
                    string r = be ? "Eb" : m > MaxRing ? "Er" + m : double.IsNaN(lastDp) ? "Eo" : "Ed" + m + ":" + lastDp.ToString("F1", System.Globalization.CultureInfo.InvariantCulture);
                    why.Add(r); inc("diag_edge_" + (r.StartsWith("Ed") ? "dp_not_better" : r.StartsWith("Er") ? "ring_too_large" : r == "Eb" ? "boundary_edge" : "open_ring"));
                }
                for (int i = 0; i < 4; ++i) {
                    lastFace = "boundary";
                    if (try_face_removal(id, i)) { can = true; why.Add("F+"); continue; }
                    why.Add("F" + lastFace[0]); inc("diag_face_" + lastFace);
                }
                for (int i = 0; i < 4; ++i) {
                    int v = t[i];
                    if (!boundaryVertex[v]) {
                        if (try_smooth(v)) { can = true; why.Add("S+"); continue; }
                        why.Add("Si"); inc("diag_smooth_interior_not_better");
                    } else if (slides) {
                        if (try_smooth_boundary(v)) { can = true; why.Add("B+"); continue; }
                        why.Add("B:" + lastBoundary); inc("diag_boundary_" + lastBoundary);
                    }
                }
                if (can) inc("diag_still_improvable");
                DiagnosticLines.Add(q.ToString("F2", System.Globalization.CultureInfo.InvariantCulture) + " " + shape + " " + touch + " v" + nv + " " + string.Join(" ", why));
            }
            dry = false;
            Counts.Clear();
            foreach (var kv in snapshot) Counts[kv.Key] = kv.Value;
            foreach (var kv in add) Counts[kv.Key] = kv.Value;
        }

        /// <summary>
        /// (diagnosis) the shape class of a bad tet after Cheng, Dey, Edelsbrunner, Facello, Teng 2000 (fig. 1): "sliver" (no short
        /// edge, no vertex over the opposite face's interior), "cap" (a vertex projects into the opposite face), "wedge" / "needle"
        /// (a short edge: shortest / longest below 0.3; wedge with at least two small dihedral angles)
        /// </summary>
        internal static string Shape(Vector3d a, Vector3d b, Vector3d c, Vector3d d)
        {
            Vector3d[] p = { a, b, c, d };
            double lmin = double.MaxValue, lmax = 0;
            for (int i = 0; i < 4; ++i) for (int j = i + 1; j < 4; ++j) { double l = p[i].Distance(p[j]); lmin = Math.Min(lmin, l); lmax = Math.Max(lmax, l); }
            Vector3d n0 = (c - b).Cross(d - b), n1 = (d - a).Cross(c - a), n2 = (b - a).Cross(d - a), n3 = (c - a).Cross(b - a);
            Vector3d[] n = { n0, n1, n2, n3 };
            int small = 0;
            for (int i = 0; i < 4; ++i) for (int j = i + 1; j < 4; ++j) if (dih(n[i], n[j]) < 10) small++;
            if (lmin < 0.3 * lmax) return small >= 2 ? "wedge" : "needle";
            for (int i = 0; i < 4; ++i) {
                // project p[i] onto the plane of the opposite face; inside its triangle?
                Vector3d u = p[Delaunay3.FacetIndices[i, 0]], v = p[Delaunay3.FacetIndices[i, 1]], w = p[Delaunay3.FacetIndices[i, 2]];
                Vector3d nn = (v - u).Cross(w - u);
                double nl2 = nn.LengthSquared; if (!(nl2 > 0)) continue;
                Vector3d x = p[i] - ((p[i] - u).Dot(nn) / nl2) * nn;
                double s0 = (v - u).Cross(x - u).Dot(nn), s1 = (w - v).Cross(x - v).Dot(nn), s2 = (u - w).Cross(x - w).Dot(nn);
                if (s0 > 0 && s1 > 0 && s2 > 0) return "cap";
            }
            return "sliver";
        }

        // ---- test hooks ----

        /// <summary> (tests) accept splits and contractions that pass the exact checks, whatever the quality </summary>
        internal bool IgnoreQualityForTest = false;
        /// <summary> (tests) the split point of an edge instead of its midpoint, to reach the exact checks that guard the rounding </summary>
        internal Func<Vector3d, Vector3d, Vector3d> SplitPointForTest;
        /// <summary> (tests) the split of edge (a, b) as the improvement would try it </summary>
        internal bool TrySplit(int a, int b) { if (slides && cell == 0) build_grid(); return try_split(a, b); }
        /// <summary> (tests) the contraction of u into w as the improvement would try it </summary>
        internal bool TryContract(int u, int w) { return try_contract(u, w); }
        /// <summary> (tests) the link condition of edge (u, w) for an interior u </summary>
        internal bool LinkCondition(int u, int w) { return link_ok(u, w); }
        internal bool IsBoundaryVertex(int v) { return boundaryVertex[v]; }
        internal bool IsBoundaryEdge(int a, int b) { return is_bedge(a, b); }
        internal int VertexCount => pos.Count;
        /// <summary> (tests) the alive tets </summary>
        internal List<Index4i> AliveTets() { var r = new List<Index4i>(); for (int id = 0; id < tets.Count; ++id) if (alive[id]) r.Add(tets[id]); return r; }
        /// <summary> (tests) the improver's internal state, in order: per vertex its tet ids and boundary face ids, the free tet ids, vertex position bits, bfaces, and sorted boundaryFaces </summary>
        internal string StateForTest()
        {
            var sb = new System.Text.StringBuilder();
            for (int v = 0; v < vtets.Count; ++v) { sb.Append(string.Join(",", vtets[v])).Append('|').Append(string.Join(",", vfaces[v])).Append(';'); }
            sb.Append('#').Append(string.Join(",", free)).Append('#').Append(tets.Count).Append('#').Append(pos.Count);
            sb.Append("#P:");
            for (int v = 0; v < pos.Count; ++v)
                sb.Append(BitConverter.DoubleToInt64Bits(pos[v].x)).Append(',').Append(BitConverter.DoubleToInt64Bits(pos[v].y)).Append(',').Append(BitConverter.DoubleToInt64Bits(pos[v].z)).Append(';');
            sb.Append("#BF:");
            for (int f = 0; f < bfaces.Count; ++f) sb.Append(bfaces[f].a).Append(',').Append(bfaces[f].b).Append(',').Append(bfaces[f].c).Append(';');
            var bfs = new List<(int, int, int)>(boundaryFaces);
            bfs.Sort();
            sb.Append("#BFS:");
            foreach (var bf in bfs) sb.Append(bf.Item1).Append(',').Append(bf.Item2).Append(',').Append(bf.Item3).Append(';');
            return sb.ToString();
        }
        /// <summary> (tests) full rollback state including lazy boundary grid, ver, slideMargin, sorted splitFailed and slideFailed memos, visitFailed (withVisits), and guardTrips </summary>
        internal string FullRollbackStateForTest(bool withVisits = false)
        {
            var sb = new System.Text.StringBuilder(StateForTest());
            sb.Append("#C:").Append(BitConverter.DoubleToInt64Bits(cell)).Append("#BIG:").Append(string.Join(",", bigFaces));
            var gkeys = new List<(long, long, long)>();
            foreach (var kv in grid) if (kv.Value.Count > 0) gkeys.Add(kv.Key);
            gkeys.Sort();
            sb.Append("#G:");
            foreach (var k in gkeys) sb.Append(k.Item1).Append(',').Append(k.Item2).Append(',').Append(k.Item3).Append(':').Append(string.Join(",", grid[k])).Append(';');
            sb.Append("#V:").Append(string.Join(",", ver));
            sb.Append("#M:");
            for (int i = 0; i < slideMargin.Count; ++i) sb.Append(BitConverter.DoubleToInt64Bits(slideMargin[i])).Append(',');
            var sf = new List<(int a, int b, int c, int d, long sig)>(splitFailed.Count);
            foreach (var kv in splitFailed) sf.Add((kv.Key.a, kv.Key.b, kv.Key.c, kv.Key.d, kv.Value));
            sf.Sort();
            sb.Append("#SF:");
            foreach (var e in sf) sb.Append(e.a).Append(',').Append(e.b).Append(',').Append(e.c).Append(',').Append(e.d).Append('=').Append(e.sig).Append(';');
            var failedSlides = new List<int>(slideFailed.Keys); failedSlides.Sort();
            sb.Append("#SL:");
            foreach (int v in failedSlides) sb.Append(v).Append('=').Append(slideFailed[v]).Append(';');
            if (withVisits) for (int i = 0; i < visitFailed.Length; ++i) if (visitFailed[i].Valid) sb.Append(i).Append('=').Append(visitFailed[i].Tet).Append(':').Append(visitFailed[i].Sig).Append(';');
            sb.Append("#GT:").Append(guardTrips);
            return sb.ToString();
        }
        /// <summary> (tests) ordered compound rescue seed list for tet id </summary>
        internal List<(bool isSplit, int a, int b)> CompoundSeedsForTest(int id) { return compound_seeds(id); }
        /// <summary> (tests) the neighbours of v </summary>
        internal SortedSet<int> Neighbours(int v) { var r = new SortedSet<int>(); foreach (int id in vtets[v]) { Index4i t = tets[id]; for (int i = 0; i < 4; ++i) if (t[i] != v) r.Add(t[i]); } return r; }

        // the tets whose edge removals, face removals, contractions and interior moves all failed at the last visit, with the state of the stars of
        // their four vertices. These operations look at nothing else, so with the same stars they fail again and are left out. (Splits have
        // splitFailed, moves of boundary vertices slideFailed: they look further)
        struct VisitEntry { public bool Valid, ActiveSet; public Index4i Tet; public long Sig; }
        VisitEntry[] visitFailed = new VisitEntry[0];
        /// <summary> (tests) visits that left out the operations known to fail </summary>
        internal long VisitsSkipped;

        void improve(int id)
        {
            Index4i t = tets[id];
            // off in a trial that may be undone (see slideFailed), and for the objective, whose failed operations count in Counts
            bool memo = !ReferenceHillClimb && compoundJournal == null && !objective_on();
            long sig = memo ? ring_signature(t) : 0;
            bool known = memo && id < visitFailed.Length && visitFailed[id].Valid && visitFailed[id].Tet == t && visitFailed[id].Sig == sig && visitFailed[id].ActiveSet == ActiveSet;
            if (known) VisitsSkipped++;
            // edges, face removals, contractions, splits, then smoothing of its interior vertices and moves of its boundary vertices
            for (int i = 0; i < 4 && !known; ++i)
                for (int j = i + 1; j < 4; ++j)
                    if (alive[id] && tets[id] == t && try_edge_removal(t[i], t[j])) return;
            for (int i = 0; i < 4 && !known; ++i)
                if (alive[id] && tets[id] == t && try_face_removal(id, i)) return;
            if (!known && Contraction && alive[id] && tets[id] == t && try_contract_tet(id)) return;
            if (Insertion && !growthOff && alive[id] && tets[id] == t && try_split_tet(id)) return;
            for (int i = 0; i < 4 && !known; ++i)
                if (alive[id] && tets[id] == t && !boundaryVertex[t[i]] && try_smooth(t[i])) return;
            if (memo && !known) {
                if (id >= visitFailed.Length) Array.Resize(ref visitFailed, Math.Max(tets.Count, 2 * visitFailed.Length));
                visitFailed[id] = new VisitEntry { Valid = true, Tet = t, Sig = sig, ActiveSet = ActiveSet };
            }
            if (slides)
                for (int i = 0; i < 4; ++i)
                    if (alive[id] && tets[id] == t && boundaryVertex[t[i]] && try_smooth_boundary(t[i])) return;
        }

        // RUN BRANCH ONLY (#2964): dry count of surface edge swaps. For every tet below 5 degrees: is there a surface edge of it whose swap
        // (ab with surface triangles abc, abd replaced by acd, bcd) is acceptable? Changes nothing
        internal string SwapDryCount()
        {
            if (slides && cell == 0) build_grid();
            var memo = new Dictionary<(int, int), double>();           // edge -> new smallest angle, or negative: refused (-1 cd exists, -2 ring, -3 quality, -4 envelope, -5 crossing)
            var reasons = new long[6];
            int flat = 0, fix = 0, fix5 = 0;
            for (int id = 0; id < tets.Count; ++id) {
                if (!alive[id]) continue;
                Index4i t = tets[id];
                if (!(Quality(pos[t.a], pos[t.b], pos[t.c], pos[t.d]) < 5)) continue;
                flat++;
                bool any = false, any5 = false;
                for (int i = 0; i < 4; ++i) for (int j = i + 1; j < 4; ++j) {
                    int a = Math.Min(t[i], t[j]), b = Math.Max(t[i], t[j]);
                    if (!is_bedge(a, b)) continue;
                    if (!memo.TryGetValue((a, b), out double q)) { q = swap_value(a, b); memo[(a, b)] = q; if (q < 0) reasons[(int)-q]++; else reasons[0]++; }
                    if (q > 0) { any = true; if (q >= 5) any5 = true; }
                }
                if (any) fix++;
                if (any5) fix5++;
            }
            return $"SWAP;{flat};{fix};{fix5};{reasons[0]};{reasons[1]};{reasons[2]};{reasons[3]};{reasons[4]};{reasons[5]}";
        }

        double swap_value(int a, int b)
        {
            var two = new List<int>();
            foreach (int f in vfaces[a]) { Index3i t = bfaces[f]; if ((t.a == b || t.b == b || t.c == b) && boundaryFaces.Contains(key(t.a, t.b, t.c))) two.Add(f); }
            if (two.Count != 2) return -2;
            int third(Index3i t) { for (int i = 0; i < 3; ++i) if (t[i] != a && t[i] != b) return t[i]; return -1; }
            int c = third(bfaces[two[0]]), d = third(bfaces[two[1]]);
            if (c == d) return -2;
            var next = new Dictionary<int, List<int>>(); var ring = new List<int>();
            foreach (int id in vtets[a]) {
                Index4i t = tets[id];
                if (!idx2(t, b)) continue;
                ring.Add(id);
                var o = new List<int>(); for (int i = 0; i < 4; ++i) if (t[i] != a && t[i] != b) o.Add(t[i]);
                for (int k = 0; k < 2; ++k) { if (!next.TryGetValue(o[k], out var l)) next[o[k]] = l = new List<int>(); l.Add(o[1 - k]); }
            }
            if (ring.Count < 1 || ring.Count > 12) return -2;
            // one tet: the swap removes it, cd is its opposite edge and may not be on the surface yet. More: cd is new
            if (ring.Count == 1) { if (is_bedge(c, d)) return -1; }
            else foreach (int id in vtets[c]) if (idx2(tets[id], d)) return -1;
            var path = new List<int> { c }; int prev = -1;
            while (path[path.Count - 1] != d && path.Count <= ring.Count) {
                int at = path[path.Count - 1];
                if (!next.TryGetValue(at, out var l)) return -2;
                int to = -1; foreach (int x in l) if (x != prev) { to = x; break; }
                if (to < 0) return -2;
                prev = at; path.Add(to);
            }
            if (path.Count != ring.Count + 1 || path[path.Count - 1] != d) return -2;
            if (!(Quality(pos[a], pos[b], pos[path[0]], pos[path[1]]) > 0)) path.Reverse();
            double old = 180; foreach (int id in ring) { Index4i t = tets[id]; old = Math.Min(old, Quality(pos[t.a], pos[t.b], pos[t.c], pos[t.d])); }
            int n = path.Count;
            var best = new double[n, n];
            for (int len = 1; len < n; ++len)
                for (int i = 0; i + len < n; ++i) {
                    int l = i + len;
                    if (len == 1) { best[i, l] = 180; continue; }
                    best[i, l] = -1;
                    for (int j = i + 1; j < l; ++j) {
                        double q = Math.Min(best[i, j], best[j, l]);
                        if (!(q > best[i, l])) continue;
                        q = Math.Min(q, Quality(pos[a], pos[path[i]], pos[path[j]], pos[path[l]]));
                        q = Math.Min(q, Quality(pos[b], pos[path[i]], pos[path[l]], pos[path[j]]));
                        best[i, l] = Math.Max(best[i, l], q);
                    }
                }
            double v = best[0, n - 1];
            if (!(v > 0 && v > old)) return -3;
            foreach (int x in new[] { a, b }) {
                if (EnvelopeTree != null && !EnvelopeBounds.IsWithin(EnvelopeTree, pos[x], pos[c], pos[d], EnvelopeDistance, 10)) return -4;
                var ia = new Index3i(x, c, d); var A = new Triangle3d(pos[x], pos[c], pos[d]);
                for (int f = 0; f < bfaces.Count; ++f) {
                    if (f == two[0] || f == two[1]) continue;
                    Index3i ib = bfaces[f];
                    if (!boundaryFaces.Contains(key(ib.a, ib.b, ib.c))) continue;
                    var B = new Triangle3d(pos[ib.a], pos[ib.b], pos[ib.c]);
                    if (boxes_meet(ref A, ref B) && TriangleTriangleFilter.IntersectsBeyondShared(ia, ref A, ib, ref B)) return -5;
                }
            }
            return v;
        }

        // ---- boundary smoothing ----

        // with an envelope: the vertices whose last move failed, with the state of their star. The same star fails again (its quality, the tried places and the
        // envelope depend on nothing else), so it is not tried twice; a move refused by another boundary triangle is, since that one may have moved
        readonly Dictionary<int, long> slideFailed = new Dictionary<int, long>();
        long star_signature(int v)
        {
            long h = 17;
            foreach (int id in vtets[v]) { Index4i q = tets[id]; for (int k = 0; k < 4; ++k) h = h * 31 + ((long)q[k] << 20) + ver_of(q[k]); }
            return h;
        }
        /// <summary> (tests) moves that were not tried again </summary>
        internal long SlidesSkipped;
        internal bool SlideMemo = true;

        bool try_smooth_boundary(int v)
        {
            // (in a trial that may be undone the memory is off: the undo takes the version counts back, and a later star could look like one of the trial)
            if (EnvelopeTree == null || !SlideMemo || compoundJournal != null || tetLog != null) return try_smooth_boundary_core(v);
            long sig = star_signature(v);
            if (slideFailed.TryGetValue(v, out long s0) && s0 == sig) { SlidesSkipped++; return false; }
            long self = Counts["boundary_refused_self"];
            if (try_smooth_boundary_core(v)) return true;
            if (Counts["boundary_refused_self"] == self) slideFailed[v] = sig;
            return false;
        }

        bool try_smooth_boundary_core(int v)
        {
            if (cell == 0) build_grid();
            List<int> star = vtets[v];
            double old = 180; int worst = -1;
            foreach (int id in star) { double q = star_quality(id); if (q < old) { old = q; worst = id; } }
            double gf = guard_floor(star);
            lastBoundary = "no_star";
            if (worst < 0) return false;
            Vector3d p0 = pos[v];
            Vector3d n = Vector3d.Zero;
            foreach (int f in vfaces[v]) { Index3i t = bfaces[f]; n += (pos[t.b] - pos[t.a]).Cross(pos[t.c] - pos[t.a]); }
            double nl = n.Length;
            if (TangentOnly && !(nl > 0)) return false;
            if (nl > 0) n /= nl;
            double h = 0; int ne = 0;
            foreach (int id in star) { Index4i t = tets[id]; for (int i = 0; i < 4; ++i) if (t[i] != v) { h += p0.Distance(pos[t[i]]); ne++; } }
            h /= ne;
            double eps = h * (1.0 / 1024);
            Vector3d g = Vector3d.Zero;
            for (int axis = 0; axis < 3; ++axis) {
                Vector3d dv = Vector3d.Zero; dv[axis] = eps;
                pos[v] = p0 + dv; double qp = quality(worst);
                pos[v] = p0 - dv; double qm = quality(worst);
                g[axis] = qp - qm;
            }
            pos[v] = p0;
            if (TangentOnly) g -= g.Dot(n) * n;           // in the tangent plane
            double gl = g.Length;
            lastBoundary = "no_gradient";
            if (!(gl > 0)) return false;
            // steps of the star's scale, but within the slide budget left (moves can be far below the edge length)
            double budget = slide_limit(v) - p0.Distance(orig[v]);
            lastBoundary = "budget";
            if (!(budget > 0)) return false;
            lastBoundary = "not_better";
            foreach (double sc in new[] { 0.25, 0.125, 0.0625, 0.03125 }) {
                Vector3d p = p0 + (Math.Min(sc * h, sc * 4 * budget) / gl) * g;
                if (p.Distance(orig[v]) > slide_limit(v)) { lastBoundary = "budget"; continue; }
                pos[v] = p;
                double q = 180;
                guardFloor = gf; long gt = guardTrips;
                foreach (int id in star) { q = Math.Min(q, quality(id)); if (q <= old) break; }
                guardFloor = double.NegativeInfinity; note_guard("boundary_move", gt);
                if (q > old) {
                    long ri = Counts["boundary_refused_input"];
                    if (boundary_move_ok(v, p0, p)) {
                        if (dry) { pos[v] = p0; return true; }
                        if (compoundJournal != null && tetLog == null) compoundJournal.SaveVert(v, p0, this);
                        Counts["boundary_moves"]++;
                        bump(v);
                        return true;
                    }
                    lastBoundary = Counts["boundary_refused_input"] > ri ? "refused_input" : "refused_self";
                }
                pos[v] = p0;
            }
            return false;
        }

        /// <summary> (tests) the largest distance of a vertex from its first position </summary>
        internal double MaxDisplacement()
        {
            double m = 0;
            for (int v = 0; v < pos.Count; ++v) if (boundaryVertex[v]) m = Math.Max(m, pos[v].Distance(orig[v]));
            return m;
        }

        /// <summary> (tests) moves vertex v to p without any check (to build up displaced states for BoundaryMoveAllowed) </summary>
        internal void SetPosition(int v, Vector3d p) { pos[v] = p; bump(v); }

        /// <summary> (tests) would moving boundary vertex v to p pass the exact checks (input and self-intersection)? </summary>
        internal bool BoundaryMoveAllowed(int v, Vector3d p)
        {
            if (cell == 0) build_grid();
            Vector3d p0 = pos[v];
            pos[v] = p;
            bool ok = boundary_move_ok(v, p0, p);
            pos[v] = p0;
            return ok;
        }

        // pos[v] is at p (the candidate); the old position is p0
        bool boundary_move_ok(int v, Vector3d p0, Vector3d p)
        {
            // the swept region: tets (p0, p, a, b) for the boundary link edges (a, b) of v; its faces include the moved triangles
            foreach (int f in vfaces[v]) {
                Index3i t = bfaces[f];
                int j = t.a == v ? 0 : t.b == v ? 1 : 2;
                Vector3d a = pos[t[(j + 1) % 3]], b = pos[t[(j + 2) % 3]];
                if (TetTouchesInput(p0, p, a, b)) { Counts["boundary_refused_input"]++; return false; }
            }
            if (EnvelopeTree != null) foreach (int f in vfaces[v]) {
                Index3i t = bfaces[f];
                if (!EnvelopeBounds.IsWithin(EnvelopeTree, pos[t.a], pos[t.b], pos[t.c], EnvelopeDistance, 10)) { Counts["boundary_refused_input"]++; return false; }
            }
            // the moved triangles against the other boundary triangles near them (exact, beyond shared corners)
            foreach (int f in vfaces[v]) {
                Index3i ia = bfaces[f];
                var A = new Triangle3d(pos[ia.a], pos[ia.b], pos[ia.c]);
                var box = new AxisAlignedBox3d(A.V0); box.Contain(A.V1); box.Contain(A.V2);
                // every face that can meet A is registered in a cell of A's box (its reach box contains it), or is a big face;
                // this includes the other faces of v's fan
                List<int> seen = near_faces(box);
                foreach (int o in seen) {
                    if (o == f || o >= bfaces.Count) continue;
                    Index3i ib = bfaces[o];
                    if (!boundaryFaces.Contains(key(ib.a, ib.b, ib.c))) continue;      // removed by a contraction or an undone split
                    var B = new Triangle3d(pos[ib.a], pos[ib.b], pos[ib.c]);
                    if (boxes_meet(ref A, ref B) && TriangleTriangleFilter.IntersectsBeyondShared(ia, ref A, ib, ref B)) { Counts["boundary_refused_self"]++; return false; }
                }
            }
            return true;
        }

        // the boundary faces registered in the cells of box (or big), once each (a stamp per face instead of a set), whose current
        // box meets box; reused list
        readonly List<int> nearList = new List<int>();
        int[] faceStamp = new int[0];
        int stamp;
        List<int> near_faces(AxisAlignedBox3d box)
        {
            nearList.Clear();
            if (faceStamp.Length < bfaces.Count) Array.Resize(ref faceStamp, Math.Max(bfaces.Count, 2 * faceStamp.Length));
            if (++stamp == int.MaxValue) { Array.Clear(faceStamp, 0, faceStamp.Length); stamp = 1; }
            foreach (int o in bigFaces) consider(o, box);
            foreach (var k in cells(box))
                if (grid.TryGetValue(k, out var l)) foreach (int o in l) consider(o, box);
            return nearList;
        }
        void consider(int o, AxisAlignedBox3d box)
        {
            if (o >= bfaces.Count || faceStamp[o] == stamp) return;
            faceStamp[o] = stamp;
            Index3i t = bfaces[o];
            Vector3d a = pos[t.a], b = pos[t.b], c = pos[t.c];
            for (int k = 0; k < 3; ++k)
                if (Math.Max(a[k], Math.Max(b[k], c[k])) < box.Min[k] || Math.Min(a[k], Math.Min(b[k], c[k])) > box.Max[k]) return;
            nearList.Add(o);
        }

        // the closed boxes of two triangles meet (a necessary condition for any common point)
        static bool boxes_meet(ref Triangle3d A, ref Triangle3d B)
        {
            for (int k = 0; k < 3; ++k) {
                double amin = Math.Min(A.V0[k], Math.Min(A.V1[k], A.V2[k])), amax = Math.Max(A.V0[k], Math.Max(A.V1[k], A.V2[k]));
                double bmin = Math.Min(B.V0[k], Math.Min(B.V1[k], B.V2[k])), bmax = Math.Max(B.V0[k], Math.Max(B.V1[k], B.V2[k]));
                if (amax < bmin || bmax < amin) return false;
            }
            return true;
        }

        bool TetTouchesInput(Vector3d a, Vector3d b, Vector3d c, Vector3d d)
        {
            return InputTree != null && MeshTetrahedralization.Refiner.TetTouchesMesh(InputTree, a, b, c, d);
        }

        // ---- vertex insertion: edge split + smoothing of the new vertex, kept only if the neighbourhood improves ----

        /// <summary>
        /// edge splits (interior edges, and boundary edges split in place: the two boundary triangles on the edge become four in their
        /// planes, so the boundary as a point set moves only by the rounding of the midpoint, checked exactly). A split is undone unless
        /// the smallest dihedral angle at the edge's neighbourhood strictly increases after smoothing the new vertex.
        /// </summary>
        internal bool Insertion = false;
        /// <summary> smoothing steps of a new vertex before the split is judged </summary>
        internal int SmoothIterations = 8;

        // failed splits: the tet and the versions of the vertices of its 1-ring at the time (a retry fails again unless one changed)
        readonly Dictionary<Index4i, long> splitFailed = new Dictionary<Index4i, long>();
        // a set of vertices: those whose vertexMark is vertexStamp
        int[] vertexMark = new int[0];
        int vertexStamp;
        void begin_vertex_marks()
        {
            if (vertexMark.Length < pos.Count) Array.Resize(ref vertexMark, Math.Max(pos.Count, 2 * vertexMark.Length));
            if (++vertexStamp == int.MaxValue) { Array.Clear(vertexMark, 0, vertexMark.Length); vertexStamp = 1; }
        }
        bool mark_vertex(int v) { if (vertexMark[v] == vertexStamp) return false; vertexMark[v] = vertexStamp; return true; }

        long ring_signature(Index4i t)
        {
            long h = 17;
            begin_vertex_marks();
            for (int i = 0; i < 4; ++i) foreach (int id in vtets[t[i]]) { Index4i q = tets[id]; for (int k = 0; k < 4; ++k) if (mark_vertex(q[k])) h = h * 31 + ((long)q[k] << 20) + ver_of(q[k]); }
            return h;
        }

        bool try_split_tet(int id)
        {
            Index4i t = tets[id];
            long sig = 0;
            if (!ignoreSplitFailed) {
                sig = ring_signature(t);
                if (splitFailed.TryGetValue(t, out long s0) && s0 == sig) return false;
            }
            bool r = try_split_tet_core(t);
            if (!r && !ignoreSplitFailed) splitFailed[t] = sig;       // (a split that fails leaves the stars and their versions as they were)
            return r;
        }

        bool try_split_tet_core(Index4i t)
        {
            var e = new List<(double, int, int)>();
            for (int i = 0; i < 4; ++i) for (int j = i + 1; j < 4; ++j) e.Add((-pos[t[i]].DistanceSquared(pos[t[j]]), t[i], t[j]));
            e.Sort();                                       // longest first
            foreach (var (_, a, b) in e) if (try_split(a, b)) return true;
            return InPlaneInsertion && try_points(t, e);
        }

        // boundary edges first (longest first), then boundary faces, then the interior
        bool try_points(Index4i t, List<(double, int, int)> edges)
        {
            foreach (var (_, a, b) in edges) {
                if (!is_bedge(a, b)) continue;
                var ring = new List<int>();
                foreach (int x in vtets[a]) if (idx2(tets[x], b)) ring.Add(x);
                var split = new List<int>();
                foreach (int f in vfaces[a]) { Index3i ft = bfaces[f]; if (Has(ft, b)) split.Add(f); }
                if (split.Count == 2 && try_cavity(0, 0.5 * (pos[a] + pos[b]), ring, split, a, b)) return true;
            }
            int id = -1;
            foreach (int x in vtets[t.a]) if (tets[x] == t) id = x;
            if (id < 0) return false;
            var faces = new List<int>();
            foreach (int x in new[] { t.a, t.b }) foreach (int f in vfaces[x]) { Index3i ft = bfaces[f]; if (idx2(t, ft.a) && idx2(t, ft.b) && idx2(t, ft.c) && !faces.Contains(f)) faces.Add(f); }
            foreach (int f in faces) {
                Index3i ft = bfaces[f];
                if (try_cavity(1, (pos[ft.a] + pos[ft.b] + pos[ft.c]) / 3.0, new List<int> { id }, new List<int> { f }, -1, -1)) return true;
            }
            return try_cavity(2, 0.25 * (pos[t.a] + pos[t.b] + pos[t.c] + pos[t.d]), new List<int> { id }, new List<int>(), -1, -1);
        }

        static bool Has(Index3i t, int v) => t.a == v || t.b == v || t.c == v;

        (int, int, int) face_key(Index4i t, int slot) => key(t[(slot + 1) % 4], t[(slot + 2) % 4], t[(slot + 3) % 4]);

        readonly Dictionary<(int, int, int), (int n, int tet, int slot)> cavityFaces = new Dictionary<(int, int, int), (int n, int tet, int slot)>();
        readonly List<(int tet, int slot)> cavitySurface = new List<(int tet, int slot)>();
        readonly HashSet<int> cavityUsed = new HashSet<int>(), cavityAll = new HashSet<int>();

        // the faces of the cavity's surface (valid until the next call), each as a tet and the slot of the vertex it is opposite to
        List<(int tet, int slot)> cavity_surface(List<int> cav)
        {
            var count = cavityFaces; count.Clear();
            foreach (int id in cav)
                for (int i = 0; i < 4; ++i) {
                    var k = face_key(tets[id], i);
                    count[k] = count.TryGetValue(k, out var o) ? (o.n + 1, o.tet, o.slot) : (1, id, i);
                }
            var r = cavitySurface; r.Clear();
            foreach (var x in count.Values) if (x.n == 1) r.Add((x.tet, x.slot));
            r.Sort();
            return r;
        }

        // the worst tet the point makes with the cavity's surface (split faces make none); the surface face that makes it
        double cavity_quality(List<int> cav, Vector3d m, HashSet<(int, int, int)> splitKeys, out int worstTet, out int worstSlot)
        {
            double q = 180; worstTet = -1; worstSlot = -1;
            HashSet<int> used = cavityUsed, all = cavityAll; used.Clear(); all.Clear();
            foreach (int id in cav) for (int i = 0; i < 4; ++i) all.Add(tets[id][i]);
            foreach (var (id, i) in cavity_surface(cav)) {
                Index4i t = tets[id];
                for (int j = 1; j < 4; ++j) used.Add(t[(i + j) % 4]);
                if (splitKeys.Contains(face_key(t, i))) continue;
                double x = Quality(i == 0 ? m : pos[t.a], i == 1 ? m : pos[t.b], i == 2 ? m : pos[t.c], i == 3 ? m : pos[t.d]);
                if (x < q) { q = x; worstTet = id; worstSlot = i; }
            }
            return used.Count == all.Count ? q : -1;       // no vertex may be swallowed
        }

        // one point m into the tets of start (grown across the face of the worst new tet while that improves); split: the boundary faces
        // m lies on (one face, or the two at the edge (ea, eb)). Kept only if the worst new tet beats the worst one gone
        bool try_cavity(int kind, Vector3d m, List<int> start, List<int> split, int ea, int eb)
        {
            Census[2 * kind]++;
            var cav = new List<int>(start);
            var splitKeys = new HashSet<(int, int, int)>();
            foreach (int f in split) { Index3i ft = bfaces[f]; splitKeys.Add(key(ft.a, ft.b, ft.c)); }
            double q = cavity_quality(cav, m, splitKeys, out int wt, out int ws);
            while (cav.Count < 64 && wt >= 0) {
                Index4i t = tets[wt];
                int other = -1;
                foreach (int x in vtets[t[(ws + 1) % 4]]) {
                    Index4i o = tets[x];
                    if (!idx2(o, t[(ws + 2) % 4]) || !idx2(o, t[(ws + 3) % 4]) || cav.Contains(x)) continue;
                    other = x;
                }
                if (other < 0) break;
                cav.Add(other);
                double q2 = cavity_quality(cav, m, splitKeys, out int wt2, out int ws2);
                if (!(q2 > q)) { cav.Remove(other); break; }
                q = q2; wt = wt2; ws = ws2;
            }
            if (!(q >= 0)) return false;
            var surface = new List<(Index4i t, int slot)>();
            foreach (var (id, slot) in cavity_surface(cav)) surface.Add((tets[id], slot));
            var nbSet = new SortedSet<int>();
            foreach (int id in cav) for (int i = 0; i < 4; ++i) nbSet.Add(tets[id][i]);
            var nb = new List<int>(nbSet);
            begin_snapshots();
            foreach (int x in nb) vtetsSnap.Add((x, copy_of(vtets[x]), ver_of(x)));
            int v = pos.Count;
            // a point on a boundary that may move: its cap counts from the first positions of its edge or face, as in try_split. Without that a new
            // point would start with a full cap at a place that has already moved
            Vector3d om = m; double margin = 0;
            if (split.Count > 0 && slides) {
                Index3i ft = bfaces[split[0]]; int[] on = ea >= 0 ? new[] { ea, eb } : new[] { ft.a, ft.b, ft.c };
                om = Vector3d.Zero;
                foreach (int x in on) { om += orig[x]; margin = Math.Max(margin, slide_margin(x)); }
                om /= on.Length;
                foreach (int x in on) margin += 8 * MathUtil.Epsilon * orig[x].MaxAbs;
                if (!(m.Distance(om) <= BoundarySlideLimit - margin)) return false;
            }
            pos.Add(m); orig.Add(om); vtets.Add(empty_list()); vfaces.Add(empty_list());
            while (slideMargin.Count < v) slideMargin.Add(0);
            slideMargin.Add(margin);
            boundaryVertex.Add(split.Count > 0);
            tetLog = tetLogBuffer;
            gridLog = gridLogBuffer;
            var countsBefore = new Dictionary<string, long>(Counts);
            int nfaces0 = bfaces.Count;
            cav.Sort();
            foreach (int id in cav) remove_tet(id);
            foreach (var (t, slot) in surface) {
                if (splitKeys.Contains(face_key(t, slot))) continue;
                Index4i c = t; c[slot] = v; add_tet(c);
            }
            foreach (int f in split) {
                Index3i t = bfaces[f];
                faceLog.Add((f, t));
                for (int j = 0; j < 3; ++j) snapshot_faces(t[j]);
                boundaryFaces.Remove(key(t.a, t.b, t.c));
                for (int j = 0; j < 3; ++j) vfaces[t[j]].Remove(f);
                // v replaces each corner in turn, keeping the orientation; not the one opposite the edge v lies on
                bool first = true;
                for (int j = 0; j < 3; ++j) {
                    if (ea >= 0 && t[j] != ea && t[j] != eb) continue;
                    Index3i fj = t; fj[j] = v;
                    if (first) { bfaces[f] = fj; add_face(f); first = false; } else { bfaces.Add(fj); add_face(bfaces.Count - 1); }
                }
            }
            if (split.Count == 0) for (int it = 0; it < SmoothIterations; ++it) if (!try_smooth(v)) break;
            foreach (int x in nb) try_edge_removal(v, x);
            var born = new List<Index4i>(); var gone = new List<Index4i>();
            foreach (var (_, t, added, _) in tetLog) {
                if (added) born.Add(t);
                else if (!born.Remove(t)) gone.Add(t);
            }
            double before = 180, after = 180;
            foreach (var t in gone) before = Math.Min(before, Quality(pos[t.a], pos[t.b], pos[t.c], pos[t.d]));
            foreach (var t in born) after = Math.Min(after, Quality(pos[t.a], pos[t.b], pos[t.c], pos[t.d]));
            if (after > before) {
                Census[2 * kind + 1]++;
                Counts["insertions"]++;
                if (compoundJournal != null) compoundJournal.RecordSplit(vtetsSnap, vfacesSnap, faceLog, tetLog, gridLog, this);
                tetLog = null; gridLog = null;
                return true;
            }
            undo_split(v, split.Count > 0, nfaces0);
            Counts.Clear(); foreach (var kv in countsBefore) Counts[kv.Key] = kv.Value;
            return false;
        }

        /// <summary> (tests) off: every split attempt runs to its end, as before the early rejection of #1154 </summary>
        internal bool SplitEarlyReject = true;
        /// <summary> (tests) split attempts the early rejection skipped </summary>
        internal long SplitEarlyRejects;

        // the refusal try_split would record for a boundary split at m, without changing anything: the halves of the ring tets must
        // be positive (else the attempt is not refused by the input, the old code's ok is false before the faces), then the first
        // boundary triangle on (a, b) whose flat tet with m touches the input
        bool split_refused_input(List<int> ringT, int a, int b, Vector3d m)
        {
            foreach (int id in ringT) {
                Index4i t = tets[id];
                Vector3d p1a = t.a == a ? m : pos[t.a], p1b = t.b == a ? m : pos[t.b], p1c = t.c == a ? m : pos[t.c], p1d = t.d == a ? m : pos[t.d];
                Vector3d p2a = t.a == b ? m : pos[t.a], p2b = t.b == b ? m : pos[t.b], p2c = t.c == b ? m : pos[t.c], p2d = t.d == b ? m : pos[t.d];
                if (Quality(p1a, p1b, p1c, p1d) < 0 || Quality(p2a, p2b, p2c, p2d) < 0) return false;
            }
            foreach (int f in vfaces[a]) {
                Index3i t = bfaces[f];
                if (!(t.a == b || t.b == b || t.c == b)) continue;
                int c = t.a != a && t.a != b ? t.a : t.b != a && t.b != b ? t.b : t.c;
                if (TetTouchesInput(pos[a], pos[b], pos[c], m)) return true;
            }
            return false;
        }

        // stamps instead of sets for the split's pre-work (it runs for every edge of every bad tet): the tets of the ring, the tets seen
        // by the neighbourhood's minimum, the neighbourhood's vertices
        int[] ringMark = new int[0], seenMark = new int[0], nbMark = new int[0];
        int markStamp;

        // what try_split and try_cavity need to undo themselves. Kept between the calls, because an attempt that fails is the common case
        // and new lists for each took more time than the attempt. Neither calls the other or itself
        readonly List<int> splitRing = new List<int>(), splitNb = new List<int>();
        readonly List<(int x, List<int> tets, int ver)> vtetsSnap = new List<(int, List<int>, int)>();
        readonly List<(int x, List<int> faces)> vfacesSnap = new List<(int, List<int>)>();
        readonly List<(int f, Index3i t)> faceLog = new List<(int f, Index3i t)>();
        readonly List<(int id, Index4i t, bool added, bool fromFree)> tetLogBuffer = new List<(int id, Index4i t, bool added, bool fromFree)>();
        readonly List<List<int>> gridLogBuffer = new List<List<int>>();
        readonly Stack<List<int>> spareLists = new Stack<List<int>>();

        void begin_snapshots()
        {
            foreach (var s in vtetsSnap) keep_list(s.tets);
            foreach (var s in vfacesSnap) keep_list(s.faces);
            vtetsSnap.Clear(); vfacesSnap.Clear(); faceLog.Clear(); tetLogBuffer.Clear(); gridLogBuffer.Clear();
        }

        void snapshot_faces(int x)
        {
            foreach (var s in vfacesSnap) if (s.x == x) return;
            vfacesSnap.Add((x, copy_of(vfaces[x])));
        }

        List<int> empty_list() => spareLists.Count > 0 ? spareLists.Pop() : new List<int>();
        List<int> copy_of(List<int> l) { List<int> c = empty_list(); c.AddRange(l); return c; }
        void keep_list(List<int> l) { l.Clear(); spareLists.Push(l); }

        bool try_split(int a, int b)
        {
            bool be = is_bedge(a, b);
            if (be && !slides) return false;
            List<int> ringT = splitRing; ringT.Clear();
            foreach (int id in vtets[a]) if (idx2(tets[id], b)) ringT.Add(id);
            if (ringT.Count == 0) return false;
            if (ringMark.Length < tets.Count) { int n = Math.Max(tets.Count, 2 * ringMark.Length); Array.Resize(ref ringMark, n); Array.Resize(ref seenMark, n); }
            if (nbMark.Length < pos.Count) Array.Resize(ref nbMark, Math.Max(pos.Count, 2 * nbMark.Length));
            if (++markStamp == int.MaxValue) { Array.Clear(ringMark, 0, ringMark.Length); Array.Clear(seenMark, 0, seenMark.Length); Array.Clear(nbMark, 0, nbMark.Length); markStamp = 1; }
            // the neighbourhood: tets at a, b and the ring vertices
            List<int> nb = splitNb; nb.Clear(); nb.Add(a); nb.Add(b);
            nbMark[a] = markStamp; nbMark[b] = markStamp;
            foreach (int id in ringT) { ringMark[id] = markStamp; Index4i t = tets[id]; for (int i = 0; i < 4; ++i) if (nbMark[t[i]] != markStamp) { nbMark[t[i]] = markStamp; nb.Add(t[i]); } }
            // old: the smallest quality over the stars of nb; untouched: the same over the tets that are not in the ring
            double old = 180, untouched = 180;
            bool guardOn = objective_on() && MaxDihedralGuard, splitTripped = false;
            double gmin = TargetDegrees;                // the guard's floor: min(TargetDegrees, the smallest dihedral of the neighbourhood's tets)
            // the early rejection below asks only whether a tet outside the ring is as bad as the ring's worst (untouched <= old): the first
            // one found answers it. In a wide star that saves most of the scan
            bool early = SplitEarlyReject && !IgnoreQualityForTest && !allowQualityDip, rejected = false;
            double ringWorst = double.NegativeInfinity;
            if (early && !guardOn && !ReferenceHillClimb) { ringWorst = 180; foreach (int id in ringT) ringWorst = Math.Min(ringWorst, star_quality(id)); }
            foreach (int x in nb) {
                if (rejected) break;
                foreach (int id in vtets[x]) {
                    if (seenMark[id] == markStamp) continue;
                    seenMark[id] = markStamp;
                    double qi = star_quality(id);
                    if (guardOn) { Index4i gt = tets[id]; gmin = Math.Min(gmin, Quality(pos[gt.a], pos[gt.b], pos[gt.c], pos[gt.d])); }
                    old = Math.Min(old, qi);
                    if (ringMark[id] == markStamp) continue;
                    untouched = Math.Min(untouched, qi);
                    if (qi <= ringWorst) { rejected = true; break; }
                }
            }
            Vector3d m = SplitPointForTest != null ? SplitPointForTest(pos[a], pos[b]) : 0.5 * (pos[a] + pos[b]);
            // the new vertex. Its slide cap is measured from the midpoint of the edge's first positions, which lies on the wrap surface
            // (up to rounding): boundary edges only ever get split, so each lies in one wrap triangle; and the vertex starts within the
            // cap of there (the mean of two vertices within the cap of theirs)
            if (cell == 0 && be) build_grid();
            int v = pos.Count;
            Vector3d om = 0.5 * (orig[a] + orig[b]);
            // the rounding of om (it is on the wrap only up to that): taken off the new vertex's cap, so that its distance to the wrap
            // stays within BoundarySlideLimit; a vertex that starts beyond its cap is not inserted
            double margin = Math.Max(slide_margin(a), slide_margin(b)) + 4 * MathUtil.Epsilon * (orig[a].MaxAbs + orig[b].MaxAbs);
            if (be && !(m.Distance(om) <= BoundarySlideLimit - margin)) return false;
            // Early rejection (#1154), exact: the split is kept only if now > old (below), where now is the smallest quality over the stars
            // of nb and v after the split, the smoothing of v and the edge removals around v. Those three only replace tets that contain
            // v: the split replaces the ring tets (those at a and b) by tets at v; smoothing moves v only (try_smooth,
            // try_smooth_boundary); try_edge_removal(v, x) removes the tets around the edge (v, x), all at v, and adds tets of its own.
            // So every tet of the stars of nb that is not in the ring survives unchanged (its vertices do not move, and it is still in
            // the star of the same nb vertex), and now <= untouched, the smallest quality of those. If untouched <= old (it is never
            // below: old is the minimum over a superset) the strict test must fail, and the attempt is undone with the same tets, ids,
            // free list, lists' order and counts (not the dead entries it leaves in ver and slideMargin, which only change hash values of the memo), except for Counts["split_refused_input"] and, with MaxDihedralDegrees, the diagnostic Counts["guard_trips_split"] (not evaluated here), which the refusal of a boundary split by the
            // input keeps: reproduced below by the same pure checks (inverted halves, then TetTouchesInput of the boundary triangles).
            if (early && (rejected || untouched <= old)) {
                SplitEarlyRejects++;
                if (be && split_refused_input(ringT, a, b, m)) Counts["split_refused_input"]++;
                return false;
            }
            // what the undo restores besides the journal: the order of the tet lists at the neighbourhood (later sums run over
            // them), and the vertices' versions (a refused split must not look like a change to the memo)
            begin_snapshots();
            foreach (int x in nb) vtetsSnap.Add((x, copy_of(vtets[x]), ver_of(x)));
            pos.Add(m); orig.Add(om); vtets.Add(empty_list()); vfaces.Add(empty_list());
            while (slideMargin.Count < v) slideMargin.Add(0);
            slideMargin.Add(margin);
            boundaryVertex.Add(be);
            tetLog = tetLogBuffer;
            gridLog = gridLogBuffer;
            var countsBefore = new Dictionary<string, long>(Counts);
            int nfaces0 = bfaces.Count;
            bool ok = true, refusedInput = false;
            foreach (int id in ringT) {
                Index4i t = tets[id];
                remove_tet(id);
                Index4i t1 = t, t2 = t;
                for (int i = 0; i < 4; ++i) { if (t1[i] == a) t1[i] = v; if (t2[i] == b) t2[i] = v; }
                if (ExactPredicates.Orient3d(pos[t1.a], pos[t1.b], pos[t1.c], pos[t1.d]) <= 0 || ExactPredicates.Orient3d(pos[t2.a], pos[t2.b], pos[t2.c], pos[t2.d]) <= 0) ok = false;
                add_tet(t1); add_tet(t2);
            }
            if (ok && be) {
                // the two boundary triangles on (a, b) become four; the new ones lie in the old ones' planes up to the rounding of m:
                // checked exactly as a move of v from the old triangles
                foreach (int f in new List<int>(vfaces[a])) {
                    Index3i t = bfaces[f];
                    if (!(t.a == b || t.b == b || t.c == b)) continue;
                    faceLog.Add((f, t));
                    for (int j = 0; j < 3; ++j) snapshot_faces(t[j]);
                    boundaryFaces.Remove(key(t.a, t.b, t.c));
                    for (int j = 0; j < 3; ++j) vfaces[t[j]].Remove(f);
                    Index3i f1 = t, f2 = t;
                    for (int j = 0; j < 3; ++j) { if (f1[j] == a) f1[j] = v; if (f2[j] == b) f2[j] = v; }
                    bfaces[f] = f1; add_face(f);
                    bfaces.Add(f2); add_face(bfaces.Count - 1);
                    int c = t.a != a && t.a != b ? t.a : t.b != a && t.b != b ? t.b : t.c;
                    if (ok && TetTouchesInput(pos[a], pos[b], pos[c], m)) { ok = false; refusedInput = true; }
                }
                if (ok) ok = faces_ok(v);
            }
            if (ok) {
                // smooth the new vertex (and its neighbours' tets by edge removal around it)
                for (int it = 0; it < SmoothIterations; ++it) {
                    bool moved = be ? try_smooth_boundary(v) : try_smooth(v);
                    if (!moved) break;
                }
                foreach (int x in nb) try_edge_removal(v, x);
                nb.Add(v);
                if (allowQualityDip) {
                    ok = true;
                } else {
                    guardFloor = guardOn ? gmin : double.NegativeInfinity; long gt = guardTrips;
                    double now = nbmin(nb);
                    guardFloor = double.NegativeInfinity; splitTripped = guardTrips != gt;
                    ok = now > old || IgnoreQualityForTest;
                }
            }
            if (ok) {
                Counts["insertions"]++;
                if (compoundJournal != null) compoundJournal.RecordSplit(vtetsSnap, vfacesSnap, faceLog, tetLog, gridLog, this);
                tetLog = null; gridLog = null;
                return true;
            }
            undo_split(v, be, nfaces0);
            // the counts of the undone operations go, the refusal stays
            Counts.Clear(); foreach (var kv in countsBefore) Counts[kv.Key] = kv.Value;
            if (refusedInput) Counts["split_refused_input"]++;
            if (splitTripped) Counts["guard_trips_split"] = (Counts.TryGetValue("guard_trips_split", out long gs) ? gs : 0) + 1;
            return false;
        }

        void undo_split(int v, bool be, int nfaces0)
        {
            // undo, in reverse: tets, alive and the free stack exactly as before
            var tl = tetLog; tetLog = null;
            for (int k = tl.Count - 1; k >= 0; --k) {
                var (id, t, added, fromFree) = tl[k];
                for (int i = 0; i < 4; ++i) { if (added) vtets[t[i]].Remove(id); else vtets[t[i]].Add(id); }
                if (added) {
                    alive[id] = false;
                    if (fromFree) free.Push(id);
                    else { tets.RemoveAt(tets.Count - 1); alive.RemoveAt(alive.Count - 1); }   // the last appended id
                } else {
                    tets[id] = t; alive[id] = true;
                    free.Pop();                                     // remove_tet pushed id last among what is still on the stack
                }
            }
            foreach (var (x, l, vv) in vtetsSnap) { vtets[x].Clear(); vtets[x].AddRange(l); ver[x] = vv; }
            var gl = gridLog; gridLog = null;
            for (int k = gl.Count - 1; k >= 0; --k) gl[k].RemoveAt(gl[k].Count - 1);
            if (be) {
                for (int f = bfaces.Count - 1; f >= nfaces0; --f) { Index3i t = bfaces[f]; boundaryFaces.Remove(key(t.a, t.b, t.c)); for (int j = 0; j < 3; ++j) vfaces[t[j]].Remove(f); }
                bfaces.RemoveRange(nfaces0, bfaces.Count - nfaces0);
                foreach (var (f, t) in faceLog) {
                    Index3i cur = bfaces[f]; boundaryFaces.Remove(key(cur.a, cur.b, cur.c));
                    bfaces[f] = t; boundaryFaces.Add(key(t.a, t.b, t.c));
                }
                foreach (var (x, l) in vfacesSnap) { vfaces[x].Clear(); vfaces[x].AddRange(l); }
            }
            keep_list(vtets[v]); keep_list(vfaces[v]);
            pos.RemoveAt(v); orig.RemoveAt(v); vtets.RemoveAt(v); vfaces.RemoveAt(v); boundaryVertex.RemoveAt(v); slideMargin.RemoveAt(v);
        }

        // per vertex: the part of BoundarySlideLimit taken off for the rounding of its first position (0 for wrap vertices)
        readonly List<double> slideMargin = new List<double>();
        double slide_margin(int v) { return v < slideMargin.Count ? slideMargin[v] : 0; }
        double slide_limit(int v) { return BoundarySlideLimit - slide_margin(v); }

        double nbmin(List<int> nb)
        {
            double q = 180;
            var seen = new HashSet<int>();
            foreach (int x in nb) foreach (int id in vtets[x]) if (seen.Add(id)) q = Math.Min(q, quality(id));
            return q;
        }

        void add_face(int f)
        {
            Index3i t = bfaces[f];
            boundaryFaces.Add(key(t.a, t.b, t.c));
            for (int j = 0; j < 3; ++j) vfaces[t[j]].Add(f);
            if (cell == 0) return;            // the grid is built later from orig (which has the new vertex)
            AxisAlignedBox3d b = reach_box(f);
            if (cell_count(b) > MaxCellsPerFace) { bigFaces.Add(f); gridLog?.Add(bigFaces); }
            else foreach (var k in cells(b)) { if (!grid.TryGetValue(k, out var l)) grid[k] = l = new List<int>(); l.Add(f); gridLog?.Add(l); }
        }

        // the faces at v against the other boundary faces near them (exact)
        bool faces_ok(int v)
        {
            foreach (int f in vfaces[v]) {
                Index3i ia = bfaces[f];
                var A = new Triangle3d(pos[ia.a], pos[ia.b], pos[ia.c]);
                var box = new AxisAlignedBox3d(A.V0); box.Contain(A.V1); box.Contain(A.V2);
                List<int> seen = near_faces(box);
                foreach (int o in seen) {
                    if (o == f || o >= bfaces.Count) continue;
                    Index3i ib = bfaces[o];
                    if (!boundaryFaces.Contains(key(ib.a, ib.b, ib.c))) continue;
                    var B = new Triangle3d(pos[ib.a], pos[ib.b], pos[ib.c]);
                    if (boxes_meet(ref A, ref B) && TriangleTriangleFilter.IntersectsBeyondShared(ia, ref A, ib, ref B)) return false;
                }
            }
            return true;
        }

        // ---- edge contraction ----

        /// <summary> edge contraction (merging an end of an edge of a bad tet into the other end) </summary>
        internal bool Contraction = false;

        // the edges of tet id, shortest first; each tried in both directions
        bool try_contract_tet(int id)
        {
            Index4i t = tets[id];
            var e = new List<(double, int, int)>();
            for (int i = 0; i < 4; ++i) for (int j = i + 1; j < 4; ++j) e.Add((pos[t[i]].DistanceSquared(pos[t[j]]), t[i], t[j]));
            e.Sort();
            foreach (var (_, a, b) in e) {
                if (try_contract(a, b)) return true;
                if (try_contract(b, a)) return true;
            }
            return false;
        }

        bool is_bedge(int a, int b)
        {
            foreach (int f in vfaces[a]) { Index3i t = bfaces[f]; if (t.a == b || t.b == b || t.c == b) return true; }
            return false;
        }

        /// <summary>
        /// merge the interior vertex u into w (w keeps its position; the boundary does not change, u has no boundary facet). The link
        /// condition (Dey, Edelsbrunner, Guha, Nekhayev 1999) keeps the complex a triangulation: every vertex, edge and triangle in the
        /// links of both u and w is in the link of the edge (u, w). Every new tet is exactly positive, and the smallest dihedral angle
        /// of the changed tets (u's star) strictly increases.
        /// </summary>
        bool try_contract(int u, int w)
        {
            lastContract = "boundary";
            if (boundaryVertex[u]) return false;
            lastContract = "link";
            // the link condition or the quality first gives the same answer; the quality is mostly settled by the first tets. The diagnosis
            // names the reason and the objective counts refusals, so they keep the order
            bool linkFirst = dry || ReferenceHillClimb || objective_on();
            if (linkFirst && !link_ok(u, w)) return false;
            List<int> su = vtets[u];
            lastContract = "not_better";
            double old = 180;
            foreach (int id in su) old = Math.Min(old, star_quality(id));
            double q = 180;
            double gf = allowQualityDip ? double.NegativeInfinity : guard_floor(su);
            foreach (int id in su) {
                Index4i t = tets[id];
                if (idx2(t, w)) continue;
                Index4i nt = t; for (int i = 0; i < 4; ++i) if (nt[i] == u) nt[i] = w;
                guardFloor = gf; long gt = guardTrips;
                q = Math.Min(q, quality(nt.a, nt.b, nt.c, nt.d));
                guardFloor = double.NegativeInfinity; note_guard("contract", gt);
                if (double.IsNaN(q) || invalid_q(q)) return false;
                if (!(q > old) && !IgnoreQualityForTest && !allowQualityDip) return false;
            }
            if (!linkFirst && !link_ok(u, w)) return false;
            lastContract = "ok";
            if (dry) return true;
            var changed = new List<Index4i>();
            foreach (int id in new List<int>(su)) {
                Index4i t = tets[id];
                remove_tet(id);
                if (idx2(t, w)) continue;
                for (int i = 0; i < 4; ++i) if (t[i] == u) t[i] = w;
                changed.Add(t);
            }
            foreach (Index4i t in changed) add_tet(t);
            Counts["contractions"]++;
            return true;
        }

        // link_ok's sets, kept between the calls
        readonly List<int> lkuw = new List<int>();
        readonly HashSet<(int, int)> lkuwE = new HashSet<(int, int)>(), ew = new HashSet<(int, int)>();
        readonly HashSet<(int, int, int)> fw = new HashSet<(int, int, int)>();
        readonly List<int> linkOthers = new List<int>(3);

        /// <summary>
        /// the link condition of the edge (u, w) for an interior u (Dey, Edelsbrunner, Guha, Nekhayev 1999): every vertex, edge and
        /// triangle in the links of both u and w is in the link of (u, w). False if (u, w) is not an edge.
        /// </summary>
        internal bool link_ok(int u, int w)
        {
            List<int> su = vtets[u], sw = vtets[w];
            lkuw.Clear();
            int nEdgeTets = 0;
            foreach (int id in su) {
                if (!idx2(tets[id], w)) continue;
                nEdgeTets++;
                others(tets[id], u, w, out int c, out int d); lkuw.Add(c); lkuw.Add(d);
            }
            if (nEdgeTets == 0) return false;
            // the vertices first: most edges fail there, and that needs none of the sets of edges and triangles
            begin_vertex_marks();
            foreach (int id in sw) { Index4i t = tets[id]; for (int i = 0; i < 4; ++i) mark_vertex(t[i]); }
            foreach (int id in su) {
                Index4i t = tets[id];
                if (idx2(t, w)) continue;
                for (int i = 0; i < 4; ++i) if (t[i] != u && vertexMark[t[i]] == vertexStamp && !lkuw.Contains(t[i])) return false;
            }
            lkuwE.Clear(); ew.Clear(); fw.Clear();
            foreach (int id in su) if (idx2(tets[id], w)) { others(tets[id], u, w, out int c, out int d); lkuwE.Add(c < d ? (c, d) : (d, c)); }
            List<int> o = linkOthers;
            foreach (int id in sw) {
                Index4i t = tets[id]; o.Clear();
                for (int i = 0; i < 4; ++i) if (t[i] != w) o.Add(t[i]);
                for (int i = 0; i < 3; ++i) for (int j = i + 1; j < 3; ++j) ew.Add(o[i] < o[j] ? (o[i], o[j]) : (o[j], o[i]));
                fw.Add(key(o[0], o[1], o[2]));
            }
            foreach (int id in su) {
                Index4i t = tets[id];
                if (idx2(t, w)) continue;
                o.Clear();
                for (int i = 0; i < 4; ++i) if (t[i] != u) o.Add(t[i]);
                for (int i = 0; i < 3; ++i) for (int j = i + 1; j < 3; ++j) { var k = o[i] < o[j] ? (o[i], o[j]) : (o[j], o[i]); if (ew.Contains(k) && !lkuwE.Contains(k)) return false; }
                if (fw.Contains(key(o[0], o[1], o[2]))) return false;
            }
            return true;
        }

        // ---- edge removal ----

        readonly List<int> ring = new List<int>(), ringTets = new List<int>();
        bool[] ringUsed = new bool[0];          // the tets of ringTets that the ring has passed

        // the closed ring of vertices around edge (a, b), in order; false if the edge is on the boundary (open ring) or too long
        bool edge_ring(int a, int b)
        {
            ring.Clear(); ringTets.Clear();
            foreach (int id in vtets[a])
                if (tets[id].a == b || tets[id].b == b || tets[id].c == b || tets[id].d == b) ringTets.Add(id);
            int m = ringTets.Count;
            if (m < 3 || m > MaxRing) return false;
            // orient: in the first tet (a, b, c, d) positively oriented with a, b first means the ring goes c -> d around a -> b
            int first = ringTets[0];
            others(tets[first], a, b, out int c, out int d);
            ring.Add(c);
            int cur = first, next = d;
            if (ringUsed.Length < m) ringUsed = new bool[m];
            Array.Clear(ringUsed, 0, m);
            ringUsed[0] = true;
            for (int k = 1; k < m; ++k) {
                ring.Add(next);
                int found = -1;
                for (int n = 0; n < m; ++n) {
                    if (ringUsed[n]) continue;
                    Index4i q = tets[ringTets[n]];
                    if (q.a == next || q.b == next || q.c == next || q.d == next) { found = ringTets[n]; ringUsed[n] = true; break; }
                }
                if (found < 0) return false;            // open ring: a boundary edge
                others(tets[found], a, b, out int x, out int y);
                next = x == next ? y : x;
                cur = found;
            }
            if (next != c) return false;                // not closed
            return true;
        }

        // the two other vertices of tet t (besides a, b), ordered so that (a, b, c, d) is positively oriented as a permutation
        void others(Index4i t, int a, int b, out int c, out int d)
        {
            c = d = -1;
            for (int i = 0; i < 4; ++i) {
                int v = t[i];
                if (v == a || v == b) continue;
                if (c < 0) c = v; else d = v;
            }
            // parity: (a, b, c, d) has the orientation of t if it is an even permutation of t
            if (!even_permutation(t, a, b, c, d)) { int x = c; c = d; d = x; }
        }

        static bool even_permutation(Index4i t, int a, int b, int c, int d)
        {
            int p0 = idx(t, a), p1 = idx(t, b), p2 = idx(t, c), p3 = idx(t, d);
            int inv = (p0 > p1 ? 1 : 0) + (p0 > p2 ? 1 : 0) + (p0 > p3 ? 1 : 0) + (p1 > p2 ? 1 : 0) + (p1 > p3 ? 1 : 0) + (p2 > p3 ? 1 : 0);
            return (inv & 1) == 0;
        }
        static int idx(Index4i t, int v) { return t.a == v ? 0 : t.b == v ? 1 : t.c == v ? 2 : 3; }

        double[] dpBest = new double[0];
        int[] dpSplit = new int[0];

        bool try_edge_removal(int a, int b)
        {
            if (!edge_ring(a, b)) return false;
            int m = ring.Count;
            double old = 180;
            foreach (int id in ringTets) old = Math.Min(old, quality(id));
            double none = objective_on() ? double.NegativeInfinity : -1;     // below every quality of a valid tet (the objective's go below -1)
            guardFloor = guard_floor(ringTets); long gt = guardTrips;
            // only a result above old counts, so whatever is not above it need not be told apart; except for the diagnosis (dry), which
            // reports the value, and for the objective, which counts its guard's refusals
            bool all = dry || ReferenceHillClimb || objective_on();
            if (!all) none = old;
            // DP over the ring polygon r0..r(m-1): best[i * m + k] = best min quality triangulating r_i..r_k (k - i >= 2)
            // (kept arrays, row i starts at i * m; an entry is read only after this call has written it)
            if (dpBest.Length < m * m) { dpBest = new double[m * m]; dpSplit = new int[m * m]; }
            double[] best = dpBest; int[] split = dpSplit;
            for (int len = 2; len < m; ++len)
                for (int i = 0; i + len < m; ++i) {
                    int k = i + len;
                    best[i * m + k] = none; split[i * m + k] = -1;
                    for (int j = i + 1; j < k; ++j) {
                        // triangle (r_i, r_j, r_k): the ring runs c -> d with Orient3d(a, b, c, d) > 0, which is clockwise seen from
                        // a, so (r_i, r_j, r_k, b) and (r_k, r_j, r_i, a) are the positive orientations
                        double q = 180;
                        if (j - i >= 2) q = Math.Min(q, best[i * m + j]);
                        if (k - j >= 2) q = Math.Min(q, best[j * m + k]);
                        if (!all && !(q > best[i * m + k])) continue;
                        q = Math.Min(q, quality(ring[i], ring[j], ring[k], b));
                        if (!all && !(q > best[i * m + k])) continue;
                        q = Math.Min(q, quality(ring[k], ring[j], ring[i], a));
                        if (q > best[i * m + k]) { best[i * m + k] = q; split[i * m + k] = j; }
                    }
                }
            guardFloor = double.NegativeInfinity;
            lastDp = best[m - 1];
            if (guardTrips != gt && !(best[m - 1] > old)) note_guard("edge_removal", gt);
            if (!(best[m - 1] > old)) return false;
            if (dry) return true;
            foreach (int id in ringTets) remove_tet(id);
            emit(0, m - 1, m, a, b);
            Counts["edge_removals"]++;
            return true;
        }

        void emit(int i, int k, int m, int a, int b)
        {
            if (k - i < 2) return;
            int j = dpSplit[i * m + k];
            add_tet(new Index4i(ring[i], ring[j], ring[k], b));
            add_tet(new Index4i(ring[k], ring[j], ring[i], a));
            emit(i, j, m, a, b);
            emit(j, k, m, a, b);
        }

        // ---- face removal (2-3) ----

        bool try_face_removal(int id, int i)
        {
            Index4i t = tets[id];
            int e = t[i];
            int f0 = t[Delaunay3.FacetIndices[i, 0]], f1 = t[Delaunay3.FacetIndices[i, 1]], f2 = t[Delaunay3.FacetIndices[i, 2]];
            // the other tet on facet (f0, f1, f2); none for a boundary facet
            int other = -1, d = -1;
            foreach (int k in vtets[f0]) {
                if (k == id) continue;
                Index4i ot = tets[k];
                if (idx2(ot, f1) && idx2(ot, f2)) {
                    other = k;
                    for (int s = 0; s < 4; ++s) if (ot[s] != f0 && ot[s] != f1 && ot[s] != f2) d = ot[s];
                    break;
                }
            }
            if (other < 0) return false;
            double old = Math.Min(quality(id), quality(other));
            guardFloor = objective_on() ? guard_floor(new[] { id, other }) : double.NegativeInfinity; long gt = guardTrips;
            // the outward facet (f0, f1, f2) of t: e is behind it, d in front (Orient3d(f0, f1, f2, d) > 0). New tets around edge
            // (d, e), one per facet edge, oriented as t: (f1, f0, d, e) etc.; all three positive exactly iff the segment de
            // crosses the facet's interior (the 2-3 flip is valid)
            double q0 = quality(f1, f0, d, e), q1 = quality(f2, f1, d, e), q2 = quality(f0, f2, d, e);
            double q = Math.Min(q0, Math.Min(q1, q2));
            guardFloor = double.NegativeInfinity; note_guard("face_removal", gt);
            if (!(q > old)) { lastFace = invalid_q(q) ? "invalid" : "not_better"; return false; }
            if (dry) return true;
            remove_tet(id); remove_tet(other);
            add_tet(new Index4i(f1, f0, d, e)); add_tet(new Index4i(f2, f1, d, e)); add_tet(new Index4i(f0, f2, d, e));
            Counts["face_removals"]++;
            return true;
        }
        static bool idx2(Index4i q, int v) { return q.a == v || q.b == v || q.c == v || q.d == v; }

        // ---- smoothing ----

        bool try_smooth(int v)
        {
            List<int> star = vtets[v];
            if (star.Count == 0) return false;
            double old = 180;
            int worst = -1;
            foreach (int id in star) { double q = star_quality(id); if (q < old) { old = q; worst = id; } }
            double gf = guard_floor(star);
            Vector3d p0 = pos[v];
            // the star's mean edge length sets the step scale
            double h = 0; int ne = 0;
            foreach (int id in star) { Index4i t = tets[id]; for (int i = 0; i < 4; ++i) if (t[i] != v) { h += p0.Distance(pos[t[i]]); ne++; } }
            h /= ne;
            // direction: numerical gradient of the worst tet's quality (central differences, step h / 1000)
            double eps = h * (1.0 / 1024);
            Vector3d g = Vector3d.Zero;
            for (int axis = 0; axis < 3; ++axis) {
                Vector3d dv = Vector3d.Zero; dv[axis] = eps;
                pos[v] = p0 + dv; double qp = quality(worst);
                pos[v] = p0 - dv; double qm = quality(worst);
                g[axis] = (qp - qm);
            }
            pos[v] = p0;
            double gl = g.Length;
            var candidates = new List<Vector3d>();
            if (gl > 0) foreach (double s in new[] { 0.25, 0.125, 0.0625, 0.03125 }) candidates.Add(p0 + (s * h / gl) * g);
            int nGradient = candidates.Count;
            // and the centroid of the star's other vertices (Laplacian)
            Vector3d cen = Vector3d.Zero; int nc = 0;
            foreach (int id in star) { Index4i t = tets[id]; for (int i = 0; i < 4; ++i) if (t[i] != v) { cen += pos[t[i]]; nc++; } }
            candidates.Add(cen / nc);
            // the active-set direction (rescue phase) goes after the worst tet's gradient and before the centroid; it is computed only
            // when the gradient steps fail (it costs six quality evaluations per active tet)
            for (int k = 0; k < candidates.Count; ++k) {
                if (k == nGradient && ActiveSet) {
                    pos[v] = p0;
                    Vector3d d = active_direction(v, old, eps);
                    double dl = d.Length;
                    var act = new List<Vector3d>();
                    if (dl > 0) foreach (double sc in new[] { 0.25, 0.125, 0.0625, 0.03125, 0.015625, 0.0078125 }) act.Add(p0 + (sc * h / dl) * d);
                    candidates.InsertRange(k, act);
                }
                pos[v] = candidates[k];
                double q = 180;
                guardFloor = gf; long gt = guardTrips;
                foreach (int id in star) { q = Math.Min(q, quality(id)); if (q <= old) break; }
                guardFloor = double.NegativeInfinity; note_guard("smooth", gt);
                if (q > old) {
                    if (dry) { pos[v] = p0; return true; }
                    if (compoundJournal != null && tetLog == null) compoundJournal.SaveVert(v, p0, this);
                    Counts["smooth_moves"]++; bump(v); return true;
                }
            }
            pos[v] = p0;
            return false;
        }

        internal TetMesh3 Result()
        {
            var m = new TetMesh3();
            var map = new int[pos.Count];
            for (int i = 0; i < map.Length; ++i) map[i] = -1;
            Func<int, int> vid = (v) => { if (map[v] < 0) { map[v] = m.Vertices.Count; m.Vertices.Add(pos[v]); } return map[v]; };
            for (int id = 0; id < tets.Count; ++id) {
                if (!alive[id]) continue;
                Index4i t = tets[id];
                m.Tets.Add(new Index4i(vid(t.a), vid(t.b), vid(t.c), vid(t.d)));
            }
            foreach (var f in boundary_oriented())
                m.BoundaryTriangles.Add(new Index3i(vid(f.a), vid(f.b), vid(f.c)));
            return m;
        }

        // boundary facets with the orientation of their tet (outward)
        IEnumerable<Index3i> boundary_oriented()
        {
            for (int id = 0; id < tets.Count; ++id) {
                if (!alive[id]) continue;
                Index4i t = tets[id];
                for (int i = 0; i < 4; ++i) {
                    int f0 = t[Delaunay3.FacetIndices[i, 0]], f1 = t[Delaunay3.FacetIndices[i, 1]], f2 = t[Delaunay3.FacetIndices[i, 2]];
                    if (boundaryFaces.Contains(key(f0, f1, f2))) yield return new Index3i(f0, f1, f2);
                }
            }
        }
    }
}
