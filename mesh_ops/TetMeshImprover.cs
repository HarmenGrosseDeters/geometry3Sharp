// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using g3;

// TetMeshImprover: this file holds the fields, the tets and grid, the quality measure and Run() with its passes. Further parts:
//   TetMeshImprover.Rescue.cs: the local hill climb and the compound rescue passes
//   TetMeshImprover.Smoothing.cs: moving vertices, interior and boundary
//   TetMeshImprover.Split.cs: splitting edges, faces and tets, with the cavity and its undo
//   TetMeshImprover.Reconnect.cs: contraction, edge removal and face removal
//   TetMeshImprover.Diagnose.cs: the diagnosis of tets left bad and the hooks for tests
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
    internal sealed partial class TetMeshImprover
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

        // ---- test hooks ----

        /// <summary> (tests) accept splits and contractions that pass the exact checks, whatever the quality </summary>
        internal bool IgnoreQualityForTest = false;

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

        // the boundary faces registered in the cells of box (or big), once each (a stamp per face instead of a set), whose current
        // box meets box; reused list
        readonly List<int> nearList = new List<int>();
        int[] faceStamp = new int[0];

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

        readonly Dictionary<(int, int, int), (int n, int tet, int slot)> cavityFaces = new Dictionary<(int, int, int), (int n, int tet, int slot)>();
        readonly List<(int tet, int slot)> cavitySurface = new List<(int tet, int slot)>();
        readonly HashSet<int> cavityUsed = new HashSet<int>(), cavityAll = new HashSet<int>();

        /// <summary> (tests) off: every split attempt runs to its end, as before the early rejection of #1154 </summary>
        internal bool SplitEarlyReject = true;

        // stamps instead of sets for the split's pre-work (it runs for every edge of every bad tet): the tets of the ring, the tets seen
        // by the neighbourhood's minimum, the neighbourhood's vertices
        int[] ringMark = new int[0], seenMark = new int[0], nbMark = new int[0];

        // what try_split and try_cavity need to undo themselves. Kept between the calls, because an attempt that fails is the common case
        // and new lists for each took more time than the attempt. Neither calls the other or itself
        readonly List<int> splitRing = new List<int>(), splitNb = new List<int>();
        readonly List<(int x, List<int> tets, int ver)> vtetsSnap = new List<(int, List<int>, int)>();
        readonly List<(int x, List<int> faces)> vfacesSnap = new List<(int, List<int>)>();
        readonly List<(int f, Index3i t)> faceLog = new List<(int f, Index3i t)>();
        readonly List<(int id, Index4i t, bool added, bool fromFree)> tetLogBuffer = new List<(int id, Index4i t, bool added, bool fromFree)>();
        readonly List<List<int>> gridLogBuffer = new List<List<int>>();
        readonly Stack<List<int>> spareLists = new Stack<List<int>>();

        // per vertex: the part of BoundarySlideLimit taken off for the rounding of its first position (0 for wrap vertices)
        readonly List<double> slideMargin = new List<double>();

        // ---- edge contraction ----

        /// <summary> edge contraction (merging an end of an edge of a bad tet into the other end) </summary>
        internal bool Contraction = false;

        // link_ok's sets, kept between the calls
        readonly List<int> lkuw = new List<int>();
        readonly HashSet<(int, int)> lkuwE = new HashSet<(int, int)>(), ew = new HashSet<(int, int)>();
        readonly HashSet<(int, int, int)> fw = new HashSet<(int, int, int)>();
        readonly List<int> linkOthers = new List<int>(3);

        // ---- edge removal ----

        readonly List<int> ring = new List<int>(), ringTets = new List<int>();
        bool[] ringUsed = new bool[0];          // the tets of ringTets that the ring has passed

        double[] dpBest = new double[0];
        int[] dpSplit = new int[0];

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
