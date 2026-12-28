// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Linq;
using g3;

namespace gs
{
    /// <summary>
    /// Cleanup pass to run after MeshAutoRepair (see MeshAutoRepair.PostRepairCleanup). Fixes defects
    /// that AutoRepair leaves behind or introduces:
    ///   - duplicate (two-sided) triangle pairs
    ///   - degenerate triangles (collapse needles onto a corner or the end that keeps the volume, bounded by MaxCollapseDisplacement and by the
    ///     volume guard below; flip caps and non-collapsible needles only when the new diagonal's midpoint stays within MaxCollapseDisplacement
    ///     of the old triangle pair and the flip fits in the same per-component volume budget)
    ///   - folded edges (flip, only if it reduces the local fold count and unfolds the surface; the sharp edge of a thin wedge or gap stays,
    ///     but a thin zigzag whose middle layer is one triangle counts as a turned triangle)
    ///   - bowtie vertices
    ///   - inside-out closed components that are not cavities of another component
    /// Self-intersections are not handled, and holes are not filled (it does not close a mesh).
    ///
    /// Volume guard (#2001, #2889): interior needle collapses and degenerate-triangle flips may change the volume of their connected component by at
    /// most the degenerate length L = sqrt(DegenerateAreaFactor) diag (the length whose square is the degenerate area) times half the
    /// component's area, in all over an Apply(): the sum of their |dV| stays at or below L A / 2, so the component's mean thickness 2 V / A
    /// changes by at most L. A collapse that would exceed it is refused, and its needle stays (RefusedVolumeCollapses counts the needles
    /// once; they are neither tried again nor flipped); a degenerate flip that would exceed it or whose new diagonal midpoint lies farther
    /// than MaxCollapseDisplacement * diag from the old triangle pair is also refused (coplanar flips have dV = 0 and midpoint distance 0,
    /// so planar cap flips are unaffected). dV is the volume term of Lindstrom and Turk (Fast and memory efficient polygonal
    /// simplification, IEEE Visualization 1998): the sum of the signed tetrahedra between the old and the new fan (for a flip, the single
    /// tetrahedron of its four vertices). The aspect-ratio rule
    /// (MaxAspectRatio) also takes the long, narrow faces of a real thin plate for needles, and MaxCollapseDisplacement lets a collapse move
    /// a corner by the plate's whole thickness: a 12 x 0.002 x 6 plate lost two thirds of its volume (#2001). A budget per component, not a
    /// bound per collapse: a plate split into K strips has K fans of 1/K of its area each and lost half of its volume within a per-collapse
    /// bound (review of #2001). The needle fixes of #1363 change the volume by far less; a degenerate component (thinner than L) may lose
    /// all of its volume and still collapses. The component of each triangle and its area are taken when the guard first runs in an Apply()
    /// and kept by triangle id (within an Apply no triangle is created: collapses remove triangles, flips keep their ids). Written as a
    /// product, so a reference diagonal that is not finite (L or A not finite) refuses nothing, as before. Limitation: a thin fin or small
    /// curved feature welded into a larger component is judged against the whole component's area, so its flattening or chained flips within
    /// MaxCollapseDisplacement per flip can still pass.
    ///
    /// Works on any mesh, in place (topology changes, no new mesh is created). Apply() returns no status; the
    /// statistics fields tell what was changed. Deterministic.
    /// </summary>
    public class MeshPostRepairCleanup
    {
        /// <summary> the mesh to clean, modified in place </summary>
        public DMesh3 Mesh;

        /// <summary> triangles with area below DegenerateAreaFactor * diag^2 (diagonal of the bounds of the triangles) are degenerate </summary>
        public double DegenerateAreaFactor = 1e-12;
        /// <summary>
        /// the diagonal diag of DegenerateAreaFactor instead of that of the bounds of the triangles, if finite and
        /// positive (NaN, the default: the bounds of the triangles). MeshRobustRepair passes the diagonal of the largest
        /// connected component, so that a small part far from the rest does not make every triangle degenerate
        /// </summary>
        public double ReferenceDiagonal = double.NaN;
        // the diagonal of MaxCollapseDisplacement, if below the reference diagonal (NaN: the reference diagonal). MeshRobustRepair passes the diagonal of
        // the largest part of a scene (MeshRepairMetrics.LargestPartDiagonal): the empty space between parts must not let a cleanup move their surfaces
        internal double DisplacementDiagonal = double.NaN;
        /// <summary> triangles with longest-edge/height ratio above this are treated like degenerate ones </summary>
        public double MaxAspectRatio = 1000;
        /// <summary> edges whose two triangle normals differ by more than this (degrees) are folds </summary>
        public double FoldAngleDeg = 175;
        /// <summary>
        /// a collapse of an edge between two interior vertices (#1363) moves the discarded vertex onto the kept one, that is by the length of the edge;
        /// the collapse is skipped if that is more than this fraction of the reference diagonal (ReferenceDiagonal, else the diagonal of the bounds of the triangles: the diagonal of DegenerateAreaFactor), so a needle
        /// cannot move the surface by more. Likewise, a degenerate-triangle flip (#2889) is skipped if the midpoint of the new diagonal lies farther
        /// than this fraction of the reference diagonal from the old triangle pair. 0 or less: no bound
        /// </summary>
        public double MaxCollapseDisplacement = 1e-4;
        /// <summary>
        /// a vertex with an edge whose two triangle normals differ by more than this (degrees) is a corner or a crease: of the two ends of a collapsed
        /// edge between interior vertices the one that is a corner or a crease is kept (#1363)
        /// </summary>
        public double CreaseAngleDeg = 20;
        /// <summary>
        /// if true (set by MeshAutoRepair for its cleanup step, off otherwise), a collapse or flip is refused where it would add a crossing, take the surface farther than
        /// MaxCollapseDisplacement from where it was before Apply() (steps in a row add up), or change the volume of a closed
        /// component by more than MaxVolumeChange (#3423)
        /// </summary>
        internal bool KeepShape = false;
        /// <summary> KeepShape: the largest change of the volume of a closed component, as a share of it, in all over an Apply() </summary>
        internal double MaxVolumeChange = 1e-4;
        /// <summary> maximum number of degenerate-triangle / fold passes (stops earlier when a pass changes nothing) </summary>
        public int MaxPasses = 10;

        /// <summary>
        /// statistics of the last Apply(): removed triangles of duplicate pairs (both of each pair are removed),
        /// bowtie vertices found before disconnecting, fixed degenerate triangles, flipped fold edges, and
        /// inside-out components that were reversed
        /// </summary>
        public int RemovedDuplicates, DisconnectedBowties, FixedDegenerate, FixedFolds, FlippedComponents;

        /// <summary> the mesh is cleaned in place </summary>
        public MeshPostRepairCleanup(DMesh3 mesh)
        {
            Mesh = mesh;
        }

        /// <summary>
        /// Run all cleanup steps on Mesh: remove duplicate pairs, then alternate degenerate-triangle and fold
        /// fixes (up to MaxPasses), remove isolated triangles, disconnect bowties, reverse inside-out components.
        /// </summary>
        public void Apply()
        {
            // outside an extent of [2^-100, 2^100] the squares of lengths and areas overflow or underflow: run on the
            // mesh scaled by a power of two to an extent of about 1 (exact) and scale it back, with the reference
            // diagonal; a 2^k scale then gives the unit-scale result times 2^k
            double s = MeshRepairMetrics.unit_scale_for_mesh(Mesh);
            LastUnitScale = s;
            if (s == 1) {
                apply_unit();
                return;
            }
            double reference = ReferenceDiagonal, displacement = DisplacementDiagonal;
            MeshRepairMetrics.ScaleVertices(Mesh, s);
            ReferenceDiagonal = s * reference;
            DisplacementDiagonal = s * displacement;
            try {
                apply_unit();
            } finally {
                ReferenceDiagonal = reference;
                DisplacementDiagonal = displacement;
                MeshRepairMetrics.ScaleVertices(Mesh, 1 / s);
            }
        }

        void apply_unit()
        {
            double diag = (ReferenceDiagonal > 0 && ReferenceDiagonal < double.PositiveInfinity) ? ReferenceDiagonal
                : Math.Max(MeshRepairMetrics.TriangleBounds(Mesh).DiagonalLength, MathUtil.Epsilon);
            // (with a corner at infinity every triangle would be degenerate and every collapse short enough: the whole mesh went)
            if (diag < double.PositiveInfinity == false)
                diag = Math.Max(finite_diagonal(), MathUtil.Epsilon);
            areaEps = DegenerateAreaFactor * diag * diag;
            foldCos = Math.Cos(FoldAngleDeg * MathUtil.Deg2Rad);
            creaseCos = Math.Cos(CreaseAngleDeg * MathUtil.Deg2Rad);
            refDiag = DisplacementDiagonal > 0 && DisplacementDiagonal < diag ? DisplacementDiagonal : diag;

            RemovedDuplicates = DisconnectedBowties = FixedDegenerate = FixedFolds = FlippedComponents = RefusedVolumeCollapses = 0;
            componentOfTriangle = null;
            componentArea = componentSpent = null;
            refusedNeedles.Clear();
            trianglesToAsk = edgesToAsk = null;
            shape = null;
            flatOnes.Clear();
            ModifiedTriangles?.Clear();

            remove_duplicate_triangles();
            for (int pass = 0; pass < MaxPasses; ++pass) {
                int n = fix_degenerate_triangles();
                n += fix_folds();
                if (n == 0)
                    break;
            }
            trianglesToAsk = edgesToAsk = null;
            flip_flat_ones();
            MeshEditor.RemoveIsolatedTriangles(Mesh);
            if (ModifiedTriangles != null) {
                int nBowties = 0;
                foreach (int vid in MeshIterators.bowtie_vertices(Mesh)) {
                    nBowties++;
                    foreach (int tid in Mesh.VtxTrianglesItr(vid))
                        ModifiedTriangles.Add(tid);
                }
                DisconnectedBowties = nBowties;
            } else {
                DisconnectedBowties = MeshIterators.bowtie_vertices(Mesh).Count;
            }
            if (DisconnectedBowties > 0)
                new MeshEditor(Mesh).DisconnectAllBowties();
            FlippedComponents = fix_inverted_components(Mesh, InvertedCache);
        }

        // the diagonal of the bounds of the corners that are finite
        double finite_diagonal()
        {
            AxisAlignedBox3d box = AxisAlignedBox3d.Empty;
            foreach (int tid in Mesh.TriangleIndices()) {
                Index3i tv = Mesh.GetTriangle(tid);
                for (int j = 0; j < 3; ++j) {
                    Vector3d v = Mesh.GetVertex(tv[j]);
                    if (v.IsFinite)
                        box.Contain(v);
                }
            }
            return box.DiagonalLength;
        }

        double areaEps, foldCos, creaseCos, refDiag;
        // the volume guard (#2001, #2889): the connected component of each triangle (by id), its area, and six times the volume the accepted
        // collapses and degenerate flips changed in it so far, from the first volume-changing edit of an Apply() on (null until then; reset
        // by every Apply). Within an Apply no triangle is created (collapses remove triangles, flips keep their ids, the duplicate removal runs
        // before), so the ids of the start stay valid, and a collapse never joins two components
        int[] componentOfTriangle;
        double[] componentArea, componentSpent, componentVolume;
        // the needles (triangles) whose collapse the guard refused in this Apply: not tried again, not flipped, not counted as fixed
        HashSet<int> refusedNeedles = new HashSet<int>();
        // those of them that are no needles: triangles with little or no area that a flip may remove
        SortedSet<int> flatOnes = new SortedSet<int>();
        // set by try_collapse_to_end: the last collapse was refused by the guard
        bool lastCollapseRefused;
        /// <summary> needles (degenerate triangles) whose collapse the volume guard refused in the last Apply() (#2001), each counted once; they stay in the mesh </summary>
        public int RefusedVolumeCollapses;
        // tests: if set, every interior needle collapse that reaches the guard appends 2 |dV| / (L A), the guard's ratio (refused above 1)
        internal List<double> VolumeGuardRatios;
        // optional (WindingContouring.PostProcess): if set, records every triangle whose vertex ids or positions were changed by
        // flips, collapses or bowtie disconnections during Apply() (removals and whole-component orientation reversals cannot add
        // self-intersections to a mesh that had none)
        internal HashSet<int> ModifiedTriangles;
        /// <summary> per-Apply cache for FindInvertedComponents (null: no cache, default) </summary>
        internal InvertedComponentsCache InvertedCache;
        /// <summary> the power-of-two unit scale used by the last Apply() (1: mesh was not scaled) </summary>
        internal double LastUnitScale = 1;


        // Two triangles with the same vertex set must be oppositely oriented (otherwise the edges
        // would be non-manifold), so the pair is a zero-volume component of its own. Remove both.
        void remove_duplicate_triangles()
        {
            // (two vertices have one edge at most, so the two triangles share all three edges)
            List<int> second = MeshIterators.where(Mesh.MaxTriangleID, (tid) => Mesh.IsTriangle(tid) && copy_of(tid) >= 0 && copy_of(tid) < tid);
            foreach (int copy in second)
                foreach (int tid in new[] { copy, copy_of(copy) })
                    if (Mesh.RemoveTriangle(tid, true, false) == MeshResult.Ok)
                        RemovedDuplicates++;
        }


        bool is_bad(int tid)
        {
            Vector3d a = Vector3d.Zero, b = Vector3d.Zero, c = Vector3d.Zero;
            Mesh.GetTriVertices(tid, ref a, ref b, ref c);
            double area = MathUtil.Area(a, b, c);
            if (area < areaEps)
                return true;
            double maxEdge = Math.Max(a.Distance(b), Math.Max(b.Distance(c), c.Distance(a)));
            return maxEdge * maxEdge / (2 * area) > MaxAspectRatio;
        }


        // the other triangle with the vertices of tid, or InvalidID
        int copy_of(int tid)
        {
            Index3i nb = Mesh.GetTriNeighbourTris(tid);
            return nb.a == nb.b && nb.b == nb.c ? nb.a : DMesh3.InvalidID;
        }

        // The two loops below ask every triangle or edge in the order of the ids, and edit the mesh on the way. What is asked reads only the triangle, or the two triangles of the
        // edge, so all are asked before the first edit, in parallel. In all later passes only those are asked again that needed an edit and did not get it (their surroundings
        // can have changed) or that an edit has touched. No edit makes a new id
        bool[] trianglesToAsk, edgesToAsk;
        // tests: true asks every triangle and edge when its turn comes, as before; the same mesh
        internal bool AskAllInTurn;

        bool[] to_ask(int count, Func<int, bool> f)
        {
            var ask = new bool[count];
            if (AskAllInTurn)
                f = (i) => true;
            foreach (int i in MeshIterators.where(count, f))
                ask[i] = true;
            return ask;
        }

        // triangle tid has other corners now, or the same ones in another order (rounding can differ then)
        void touched(int tid)
        {
            if (trianglesToAsk != null)
                trianglesToAsk[tid] = true;
            if (edgesToAsk != null) {
                Index3i te = Mesh.GetTriEdges(tid);
                edgesToAsk[te.a] = edgesToAsk[te.b] = edgesToAsk[te.c] = true;
            }
        }

        const double NeedleRatio = 0.1;

        // Degenerate triangles are either "needles" (one very short edge, collapse it) or
        // "caps" (one vertex near the opposite edge, flip that edge).
        int fix_degenerate_triangles()
        {
            int nFixed = 0;
            trianglesToAsk = trianglesToAsk ?? to_ask(Mesh.MaxTriangleID, (t) => Mesh.IsTriangle(t) && is_bad(t));
            for (int tid = 0; tid < trianglesToAsk.Length; ++tid) {
                if (!trianglesToAsk[tid])
                    continue;
                if (!Mesh.IsTriangle(tid) || refusedNeedles.Contains(tid) || !is_bad(tid)) {
                    trianglesToAsk[tid] = AskAllInTurn;
                    continue;
                }
                Index3i tv = Mesh.GetTriangle(tid);
                Index3i te = Mesh.GetTriEdges(tid);
                double[] len = new double[3];
                for (int j = 0; j < 3; ++j)
                    len[j] = Mesh.GetVertex(tv[j]).Distance(Mesh.GetVertex(tv[(j + 1) % 3]));
                int iShort = Array.IndexOf(len, len.Min());
                int iLong = Array.IndexOf(len, len.Max());

                // needle: shortest edge much shorter than the others
                if (len[iShort] < NeedleRatio * len[iLong]) {
                    if (try_collapse(te[iShort])) { nFixed++; continue; }
                    if (refused(tid, te[iShort])) continue;
                }
                if (try_flip(te[iLong], true)) { nFixed++; continue; }
                if (try_collapse(te[iShort])) { nFixed++; continue; }
                refused(tid, te[iShort]);
            }
            FixedDegenerate += nFixed;
            return nFixed;
        }


        // after a try_collapse of edge eid for triangle tid: if the guard refused it, its triangles are passed over from now on (not tried again, not flipped back and forth until MaxPasses);
        // true if so. The needles are counted, once each. A triangle that is no needle gets its turn at the end (flip_flat_ones)
        bool refused(int tid, int eid)
        {
            if (lastCollapseRefused == false)
                return false;
            lastCollapseRefused = false;
            Index2i et = Mesh.GetEdgeT(eid);
            foreach (int t in new[] { et.a, et.b })
                if (t != DMesh3.InvalidID && refusedNeedles.Add(t)) {
                    bool needle = is_needle(t);
                    if (needle || t == tid)
                        RefusedVolumeCollapses++;
                    if (needle == false)
                        flatOnes.Add(t);
                }
            return true;
        }

        // The triangles that were passed over beside a refused collapse although they are no needles. Their flips come last, and only those that cross no more than before: the result
        // is then never worse than without them
        void flip_flat_ones()
        {
            if (flatOnes.Count == 0)
                return;
            var crossings = new Crossings(Mesh);
            for (int pass = 0; pass < MaxPasses; ++pass) {
                int nFixed = 0;
                foreach (int tid in flatOnes.ToArray()) {
                    if (!Mesh.IsTriangle(tid) || !is_bad(tid) || is_needle(tid)) {
                        flatOnes.Remove(tid);
                        continue;
                    }
                    Index3i te = Mesh.GetTriEdges(tid);
                    int longest = te.a;
                    for (int j = 1; j < 3; ++j)
                        if (length_squared(te[j]) > length_squared(longest))
                            longest = te[j];
                    if (try_flip(longest, true, crossings))
                        nFixed++;
                }
                FixedDegenerate += nFixed;
                if (nFixed == 0)
                    break;
            }
        }

        double length_squared(int eid)
        {
            Index2i ev = Mesh.GetEdgeV(eid);
            return Mesh.GetVertex(ev.a).DistanceSquared(Mesh.GetVertex(ev.b));
        }

        // KeepShape: the surface before the first edit, the places each vertex stands for since, and the triangles for the crossing test. Built when first asked
        Shape shape;

        bool collapse_changes_shape(int keep, int discard, Vector3d newPos, Index2i removedT)
        {
            shape = shape ?? new Shape(Mesh);
            var old = new List<int>();
            var seen = new HashSet<int>();
            var next = new List<(Index3i, Triangle3d)>();
            // (where keep stays, its other triangles are not edited: they only take over points. A vertex with thousands of triangles is kept so,
            // one collapse after the other, without a look at each of them)
            bool keepStays = newPos == Mesh.GetVertex(keep);
            var stay = new List<Triangle3d>();
            foreach (int vid in new[] { discard, keep })
                foreach (int tid in Mesh.VtxTrianglesItr(vid)) {
                    if (seen.Add(tid) == false)
                        continue;
                    Index3i t = Mesh.GetTriangle(tid);
                    if (vid == keep && keepStays && tid != removedT.a && tid != removedT.b) {
                        stay.Add(new Triangle3d(Mesh.GetVertex(t.a), Mesh.GetVertex(t.b), Mesh.GetVertex(t.c)));
                        continue;
                    }
                    old.Add(tid);
                    if (tid == removedT.a || tid == removedT.b)
                        continue;
                    var T = new Triangle3d();
                    for (int j = 0; j < 3; ++j) {
                        if (t[j] == discard)
                            t[j] = keep;
                        T[j] = t[j] == keep ? newPos : Mesh.GetVertex(t[j]);
                    }
                    next.Add((t, T));
                }
            shape.Hold(old);
            if (MaxCollapseDisplacement > 0 && shape.Leaves(next, stay, MaxCollapseDisplacement * refDiag))
                return true;
            return shape.AddsCrossing(old, next);
        }

        bool flip_changes_shape(Index2i ev, Index2i ov, Index2i et)
        {
            shape = shape ?? new Shape(Mesh);
            var next = new List<(Index3i, Triangle3d)>();
            foreach (int end in new[] { ev.a, ev.b }) {
                var t = new Index3i(ov.a, ov.b, end);
                next.Add((t, new Triangle3d(Mesh.GetVertex(t.a), Mesh.GetVertex(t.b), Mesh.GetVertex(t.c))));
            }
            shape.Hold(new List<int> { et.a, et.b });
            if (MaxCollapseDisplacement > 0 && shape.Leaves(next, null, MaxCollapseDisplacement * refDiag))
                return true;
            return shape.AddsCrossing(new List<int> { et.a, et.b }, next);
        }

        class Shape
        {
            readonly DMesh3 mesh;
            readonly DMeshAABBTree3 before;
            readonly Crossings crossings;
            // the points of the surface before that each triangle stands for; a triangle without a list is still the one it was
            readonly Dictionary<int, List<Vector3d>> points = new Dictionary<int, List<Vector3d>>();

            public Shape(DMesh3 mesh)
            {
                this.mesh = mesh;
                before = new DMeshAABBTree3(new DMesh3(mesh), true);
                crossings = new Crossings(mesh);
            }

            public void Changed(int t0, int t1) => crossings.Flipped(t0, t1);

            public void Collapsed(int keep)
            {
                foreach (int t in mesh.VtxTrianglesItr(keep))
                    crossings.Flipped(t, t);
            }

            static void lattice(in Triangle3d T, List<Vector3d> to)
            {
                for (int i = 0; i <= Samples; ++i)
                    for (int j = 0; i + j <= Samples; ++j)
                        to.Add((i * T.V0 + j * T.V1 + (Samples - i - j) * T.V2) / Samples);
            }
            const int Samples = 6;

            // the points of the surface before that these triangles stand for, before an edit of them
            public void Hold(List<int> old)
            {
                holders = old;
                held = new List<Vector3d>();
                foreach (int tid in old)
                    if (points.TryGetValue(tid, out var list))
                        held.AddRange(list);
                    else {
                        var T = new Triangle3d();
                        mesh.GetTriVertices(tid, ref T.V0, ref T.V1, ref T.V2);
                        lattice(T, held);
                    }
            }
            List<int> holders;
            List<Vector3d> held;

            // whether a point of the new triangles is farther than limit from the surface before, or one of the held points farther than that from
            // them and from the triangles that stay
            public bool Leaves(List<(Index3i, Triangle3d)> next, List<Triangle3d> stay, double limit)
            {
                double limitSqr = limit * limit;
                var sample = new List<Vector3d>();
                foreach (var (_, T) in next)
                    lattice(T, sample);
                foreach (Vector3d p in sample) {
                    if (p.IsFinite == false)
                        continue;
                    int near = before.FindNearestTriangle(p, limit * 2);
                    if (near == DMesh3.InvalidID || MeshQueries.TriangleDistance(before.Mesh, near, p).DistanceSquared > limitSqr)
                        return true;
                }
                int count = next.Count + (stay?.Count ?? 0), last = 0;
                foreach (Vector3d p in held) {
                    bool found = false;
                    // (from the triangle that was near the point before: the held points come one patch after the other)
                    for (int k = 0; k < count && !found; ++k) {
                        int i = last + k < count ? last + k : last + k - count;
                        Vector3d q = p;
                        Triangle3d t = i < next.Count ? next[i].Item2 : stay[i - next.Count];
                        if (DistPoint3Triangle3.DistanceSqr(ref q, ref t, out _, out _) <= limitSqr) {
                            found = true;
                            last = i;
                        }
                    }
                    if (!found)
                        return true;
                }
                return false;
            }

            // the held edit was done: each held point goes to the nearest of the triangles there are now
            public void Give(IReadOnlyList<int> tris)
            {
                if (held == null)
                    return;
                var held_before = new HashSet<int>(holders);
                foreach (int tid in holders)
                    points.Remove(tid);
                var lists = new List<Vector3d>[tris.Count];
                var T = new Triangle3d[tris.Count];
                for (int i = 0; i < tris.Count; ++i) {
                    // (one that was not held keeps its own)
                    if (points.TryGetValue(tris[i], out lists[i]) == false) {
                        lists[i] = new List<Vector3d>();
                        if (held_before.Contains(tris[i]) == false) {
                            mesh.GetTriVertices(tris[i], ref T[i].V0, ref T[i].V1, ref T[i].V2);
                            lattice(T[i], lists[i]);
                        }
                        points[tris[i]] = lists[i];
                    }
                    mesh.GetTriVertices(tris[i], ref T[i].V0, ref T[i].V1, ref T[i].V2);
                }
                foreach (Vector3d p in held) {
                    double best = double.MaxValue;
                    int at = -1;
                    for (int i = 0; i < tris.Count && best > 0; ++i) {
                        Vector3d q = p;
                        double d = DistPoint3Triangle3.DistanceSqr(ref q, ref T[i], out _, out _);
                        if (d < best) {
                            best = d;
                            at = i;
                        }
                    }
                    if (at >= 0)
                        lists[at].Add(p);
                }
                held = null;
            }

            public bool AddsCrossing(List<int> old, List<(Index3i, Triangle3d)> next) => crossings.Adds(old, next);
        }

        // how many triangles cross one of two given ones, while only flips change the mesh
        internal class Crossings
        {
            readonly DMesh3 mesh;
            readonly DMeshAABBTree3 tree;
            readonly HashSet<int> flipped = new HashSet<int>();     // (the boxes of the tree are not theirs)
            // the flipped ones have a small tree of their own, built again when about the square root of their number has been flipped since (one by one all of them would be asked for every flip)
            DMeshAABBTree3 flippedTree;
            readonly List<int> flippedIds = new List<int>();        // (of the triangles of flippedTree)
            readonly HashSet<int> since = new HashSet<int>();
            public Crossings(DMesh3 mesh) { this.mesh = mesh; tree = new DMeshAABBTree3(new DMesh3(mesh), true); }

            public void Flipped(int t0, int t1)
            {
                foreach (int t in new[] { t0, t1 }) {
                    flipped.Add(t);
                    since.Add(t);
                }
                if (since.Count < 32 || (long)since.Count * since.Count < flipped.Count)
                    return;
                var copy = DMesh3.WithoutNormals();
                flippedIds.Clear();
                foreach (int t in flipped) {
                    if (mesh.IsTriangle(t) == false)
                        continue;
                    Triangle3d T = triangle(t);
                    copy.AppendTriangle(copy.AppendVertex(T.V0), copy.AppendVertex(T.V1), copy.AppendVertex(T.V2));
                    flippedIds.Add(t);
                }
                flippedTree = new DMeshAABBTree3(copy, true);
                since.Clear();
            }

            // (triangles without area cross nothing, as for MeshRepairMetrics.SelfIntersections)
            // (the box of a triangle in a plane of the axes has no thickness: boxes that only touch must count)
            public int Of(int t0, int t1)
            {
                int n = 0;
                foreach (int t in new[] { t0, t1 }) {
                    Triangle3d A = triangle(t);
                    if (ExactTriangleIntersection.IsDegenerate(ref A))
                        continue;
                    AxisAlignedBox3d box = mesh.GetTriBounds(t);
                    Action<int> ask = (u) => {
                        if (u == t0 || u == t1 || mesh.IsTriangle(u) == false)
                            return;
                        Triangle3d B = triangle(u);
                        if (box.IntersectsOrTouches(mesh.GetTriBounds(u)) && ExactTriangleIntersection.IsDegenerate(ref B) == false
                            && Remesher.pair_intersects(mesh.GetTriangle(t), ref A, mesh.GetTriangle(u), ref B))
                            ++n;
                    };
                    tree.DoTraversal(new DMeshAABBTree3.TreeTraversal { NextBoxDF = (b, depth) => b.IntersectsOrTouches(box), NextTriangleF = (u) => { if (flipped.Contains(u) == false) ask(u); } });
                    flippedTree?.DoTraversal(new DMeshAABBTree3.TreeTraversal { NextBoxDF = (b, depth) => b.IntersectsOrTouches(box), NextTriangleF = (u) => { if (since.Contains(flippedIds[u]) == false) ask(flippedIds[u]); } });
                    foreach (int u in since)
                        ask(u);
                }
                return n;
            }

            // whether the triangles next, in place of the triangles old, meet more triangles than those do
            public bool Adds(List<int> old, List<(Index3i, Triangle3d)> next)
            {
                var others = new HashSet<int>(old);
                int after = 0;
                for (int i = 0; i < next.Count; ++i) {
                    (Index3i ti, Triangle3d A) = next[i];
                    after += count(ti, A, others);
                    for (int j = i + 1; j < next.Count; ++j) {
                        (Index3i tj, Triangle3d B) = next[j];
                        if (meet(ti, A, tj, B))
                            ++after;
                    }
                }
                if (after == 0)
                    return false;
                int now = 0;
                for (int i = 0; i < old.Count; ++i) {
                    Index3i ti = mesh.GetTriangle(old[i]);
                    Triangle3d A = triangle(old[i]);
                    now += count(ti, A, others);
                    for (int j = i + 1; j < old.Count; ++j)
                        if (meet(ti, A, mesh.GetTriangle(old[j]), triangle(old[j])))
                            ++now;
                }
                return after > now;
            }

            static bool meet(Index3i ti, Triangle3d A, Index3i tj, Triangle3d B)
            {
                return A.V0.IsFinite && A.V1.IsFinite && A.V2.IsFinite && B.V0.IsFinite && B.V1.IsFinite && B.V2.IsFinite
                    && ExactTriangleIntersection.IsDegenerate(ref A) == false && ExactTriangleIntersection.IsDegenerate(ref B) == false
                    && Remesher.pair_intersects(ti, ref A, tj, ref B);
            }

            // the triangles of the mesh outside skip that A meets
            int count(Index3i ti, Triangle3d A, HashSet<int> skip)
            {
                AxisAlignedBox3d box = new AxisAlignedBox3d(A.V0);
                box.Contain(A.V1);
                box.Contain(A.V2);
                int n = 0;
                Action<int> ask = (u) => {
                    if (skip.Contains(u) == false && mesh.IsTriangle(u) && box.IntersectsOrTouches(mesh.GetTriBounds(u)) && meet(ti, A, mesh.GetTriangle(u), triangle(u)))
                        ++n;
                };
                tree.DoTraversal(new DMeshAABBTree3.TreeTraversal { NextBoxDF = (b, depth) => b.IntersectsOrTouches(box), NextTriangleF = (u) => { if (flipped.Contains(u) == false) ask(u); } });
                flippedTree?.DoTraversal(new DMeshAABBTree3.TreeTraversal { NextBoxDF = (b, depth) => b.IntersectsOrTouches(box), NextTriangleF = (u) => { if (since.Contains(flippedIds[u]) == false) ask(flippedIds[u]); } });
                foreach (int u in since)
                    ask(u);
                return n;
            }

            Triangle3d triangle(int tid)
            {
                Vector3d a = Vector3d.Zero, b = Vector3d.Zero, c = Vector3d.Zero;
                mesh.GetTriVertices(tid, ref a, ref b, ref c);
                return new Triangle3d(a, b, c);
            }
        }

        bool is_needle(int tid)
        {
            Vector3d a = Vector3d.Zero, b = Vector3d.Zero, c = Vector3d.Zero;
            Mesh.GetTriVertices(tid, ref a, ref b, ref c);
            double ab = a.Distance(b), bc = b.Distance(c), ca = c.Distance(a);
            return Math.Min(ab, Math.Min(bc, ca)) < NeedleRatio * Math.Max(ab, Math.Max(bc, ca));
        }

        int fix_folds()
        {
            int nFixed = 0;
            edgesToAsk = edgesToAsk ?? to_ask(Mesh.MaxEdgeID, is_fold_to_fix);
            for (int eid = 0; eid < edgesToAsk.Length; ++eid) {
                if (!edgesToAsk[eid])
                    continue;
                if (!is_fold_to_fix(eid))
                    edgesToAsk[eid] = AskAllInTurn;
                else if (try_flip(eid, false))
                    nFixed++;
            }
            FixedFolds += nFixed;
            return nFixed;
        }


        bool is_fold_to_fix(int eid)
        {
            if (!Mesh.IsEdge(eid) || Mesh.IsBoundaryEdge(eid))
                return false;
            Index2i et = Mesh.GetEdgeT(eid);
            return !is_bad(et.a) && !is_bad(et.b) && !(Mesh.GetTriNormal(et.a).Dot(Mesh.GetTriNormal(et.b)) >= foldCos);
        }


        // flip if the two new triangles are valid, not folded against each other and not
        // flipped relative to the old ones (unless the old ones were degenerate).
        // Degenerate flips (#2889) also obey the surface-deviation bound (midpoint of the new
        // diagonal c-d within MaxCollapseDisplacement * refDiag of the old triangle pair) and
        // share the component volume guard (#2001, 6 |dV| = |(b - a) x (c - a) . (d - a)|).
        bool try_flip(int eid, bool bOldDegenerate, Crossings crossings = null)
        {
            if (!Mesh.IsEdge(eid) || Mesh.IsBoundaryEdge(eid))
                return false;
            Index2i ev = Mesh.GetEdgeV(eid);
            Index2i ov = Mesh.GetEdgeOpposingV(eid);
            if (ov.a == ov.b || Mesh.FindEdge(ov.a, ov.b) != DMesh3.InvalidID)
                return false;
            Index2i et = Mesh.GetEdgeT(eid);
            Vector3d oldN = (Mesh.GetTriNormal(et.a) * Mesh.GetTriArea(et.a) + Mesh.GetTriNormal(et.b) * Mesh.GetTriArea(et.b));

            Vector3d a = Mesh.GetVertex(ev.a), b = Mesh.GetVertex(ev.b), c = Mesh.GetVertex(ov.a), d = Mesh.GetVertex(ov.b);
            // new triangles share edge c-d; orientation follows the old triangles
            Vector3d n0 = MathUtil.Normal(c, d, a), n1 = MathUtil.Normal(d, c, b);
            double a0 = MathUtil.Area(c, d, a), a1 = MathUtil.Area(d, c, b);
            if (a0 < areaEps || a1 < areaEps)
                return false;
            // orient consistently with the old patch (the normal sign of c,d,a depends on winding)
            Vector3d sumN = n0 * a0 + n1 * a1;
            if (n0.Dot(n1) < foldCos || n0.Dot(n1) < 0)
                return false;
            Vector3d oldDir = oldN;
            oldDir.Normalize(0);        // (an area: not Normalized, which gives zero below 2.2e-16)
            if (!bOldDegenerate && Math.Abs(sumN.Dot(oldDir)) < 0.5 * sumN.Length)
                return false;

            double sixFlipDeltaV = 0;
            int flipComp = -1;
            if (bOldDegenerate) {
                Vector3d ab = b - a, ac = c - a, ad = d - a;
                if (MaxCollapseDisplacement > 0) {
                    Vector3d mid = 0.5 * (ac + ad);
                    var t0 = new Triangle3d(Vector3d.Zero, ab, ac);
                    var t1 = new Triangle3d(Vector3d.Zero, ab, ad);
                    double midDist = Math.Sqrt(Math.Min(
                        DistPoint3Triangle3.DistanceSqr(ref mid, ref t0, out _, out _),
                        DistPoint3Triangle3.DistanceSqr(ref mid, ref t1, out _, out _)));
                    // (written so that a NaN distance or diagonal refuses the flip)
                    if (!(midDist <= MaxCollapseDisplacement * refDiag))
                        return false;
                }
                sixFlipDeltaV = Math.Abs(ab.Cross(ac).Dot(ad));
                if (sixFlipDeltaV > 0) {
                    if (componentArea == null)
                        component_areas();
                    flipComp = componentOfTriangle[et.a];
                    if (VolumeGuardRefuses(componentSpent[flipComp] + sixFlipDeltaV, areaEps, componentArea[flipComp])
                        || volume_share_refuses(componentSpent[flipComp] + sixFlipDeltaV, flipComp))
                        return false;
                }
            }

            // (a flip against a fold moves the surface too: it is held to the same distance)
            if (KeepShape && flip_changes_shape(ev, ov, et))
                return false;

            int foldsBefore = local_folds(et.a, et.b);
            // (a fold with something between its triangles is flipped only if that unfolds the surface)
            bool bMustUnfold = bOldDegenerate == false && is_flat_fold(eid) == false;
            if (bMustUnfold && has_second_fold(eid, et.a, et.b) == false)
                return false;
            double turnBefore = total_turn(et.a, et.b);
            int crossingsBefore = crossings == null ? 0 : crossings.Of(et.a, et.b);
            DMesh3.EdgeFlipInfo info;
            if (Mesh.FlipEdge(eid, out info) != MeshResult.Ok)
                return false;
            touched(info.t0);
            touched(info.t1);
            // undo if the flip produced triangles facing against the old patch, or did not reduce
            // folds on the five affected edges (degenerate fixes may keep the count)
            bool bFacingAgainst = oldN.Length > 0 && (Mesh.GetTriNormal(info.t0).Dot(oldN) < 0 || Mesh.GetTriNormal(info.t1).Dot(oldN) < 0);
            int foldsAfter = local_folds(info.t0, info.t1);
            if (bFacingAgainst || foldsAfter > foldsBefore || (!bOldDegenerate && foldsAfter == foldsBefore)
                || (bMustUnfold && turnBefore - total_turn(info.t0, info.t1) < MinUnfolded)
                || (crossings != null && crossings.Of(info.t0, info.t1) > crossingsBefore)) {
                Mesh.FlipEdge(info.eID, out info);
                // (a flip and its undo exchange the ids of the two triangles; twice more gives each its own again, by which flatOnes and the tree of crossings know them)
                if ((crossings != null || shape != null) && Mesh.FlipEdge(info.eID, out info) == MeshResult.Ok)
                    Mesh.FlipEdge(info.eID, out info);
                return false;
            }
            crossings?.Flipped(info.t0, info.t1);
            shape?.Changed(info.t0, info.t1);
            shape?.Give(new[] { info.t0, info.t1 });
            if (flipComp >= 0)
                componentSpent[flipComp] += sixFlipDeltaV;
            if (ModifiedTriangles != null) {
                ModifiedTriangles.Add(info.t0);
                ModifiedTriangles.Add(info.t1);
            }
            return true;
        }


        // Where a triangle is turned over, the surface runs forth, back and forth again: two folds, each turned by almost 2 in total_turn, and the flip of one makes both vanish. At the sharp
        // edge of a thin wedge (or of a thin gap) a flip cuts the wedge off, and one of the two is missing (#3658, #3724):
        //   - along a face the flip leaves a small wall at right angles to both sides, so the sum falls by about 2, even if another thin gap lies beside the edge
        //   - across a corner (a thin slit into the edge of a box) the sum can fall by 5, for the tip and four right angles, but there is no second fold
        // A limit: a real thin zigzag whose middle layer is one triangle has the shape of a turned triangle and is unfolded
        const double MinUnfolded = 2.5;
        // the second fold is turned by more than 136 degrees: a slit into the edge of a box whose walls lean by 45 degrees has edges turned by 135 (cos -0.707)
        const double SecondFoldCos = -0.72;

        // is another edge of triangles t0 and t1 turned far, too?
        bool has_second_fold(int eid, int t0, int t1)
        {
            foreach (int e in edges_of(t0, t1)) {
                if (e != eid && is_fold(e, SecondFoldCos))
                    return true;
            }
            return false;
        }

        // how much the surface turns at the edges of triangles t0 and t1: the sum of 1 - cos (0: flat, 1: a right angle, 2: folded back on itself)
        double total_turn(int t0, int t1)
        {
            double turn = 0;
            foreach (int eid in edges_of(t0, t1)) {
                Index2i et = Mesh.GetEdgeT(eid);
                if (is_fold(eid, 2))        // (any angle, both triangles with an area)
                    turn += 1 - Mesh.GetTriNormal(et.a).Dot(Mesh.GetTriNormal(et.b));
            }
            return turn;
        }

        // do the two triangles of the edge lie on each other within sqrt(areaEps)? Then they enclose nothing, neither material nor a gap
        bool is_flat_fold(int eid)
        {
            Index2i et = Mesh.GetEdgeT(eid), ov = Mesh.GetEdgeOpposingV(eid);
            Vector3d p = Mesh.GetVertex(Mesh.GetEdgeV(eid).a);
            // (the height of each opposite corner over the plane of the other triangle: the smaller one counts)
            double h0 = Mesh.GetTriNormal(et.a).Dot(Mesh.GetVertex(ov.b) - p), h1 = Mesh.GetTriNormal(et.b).Dot(Mesh.GetVertex(ov.a) - p);
            return Math.Min(Math.Abs(h0), Math.Abs(h1)) <= Math.Sqrt(areaEps);
        }

        HashSet<int> edges_of(int t0, int t1)
        {
            var edges = new HashSet<int>();
            Index3i e0 = Mesh.GetTriEdges(t0), e1 = Mesh.GetTriEdges(t1);
            for (int j = 0; j < 3; ++j) { edges.Add(e0[j]); edges.Add(e1[j]); }
            return edges;
        }

        // number of folded edges among the edges of triangles t0 and t1
        int local_folds(int t0, int t1)
        {
            int n = 0;
            foreach (int eid in edges_of(t0, t1)) {
                if (is_fold(eid, foldCos))
                    n++;
            }
            return n;
        }

        bool is_fold(int eid, double cos)
        {
            Index2i et = Mesh.GetEdgeT(eid);
            return et.b != DMesh3.InvalidID && !(Mesh.GetTriArea(et.a) < areaEps) && !(Mesh.GetTriArea(et.b) < areaEps)
                && Mesh.GetTriNormal(et.a).Dot(Mesh.GetTriNormal(et.b)) < cos;
        }


        // collapse an edge, rejecting collapses that flip neighbours. Between two interior vertices (#1363) onto one of its ends, the one that is a corner
        // or a crease, else the one that keeps the volume best (the midpoint moved a corner by half the edge), and not if the discarded vertex moves by more than
        // MaxCollapseDisplacement of the diagonal; an edge with a boundary vertex keeps that vertex, a boundary edge collapses to its midpoint (as before)
        bool try_collapse(int eid)
        {
            if (!Mesh.IsEdge(eid))
                return false;
            Index2i ev = Mesh.GetEdgeV(eid);
            bool bdryA = Mesh.IsBoundaryVertex(ev.a), bdryB = Mesh.IsBoundaryVertex(ev.b);
            if (bdryA && bdryB && !Mesh.IsBoundaryEdge(eid))
                return false;
            Index2i et = Mesh.GetEdgeT(eid);
            if (!bdryA && !bdryB)
                return try_collapse_to_end(ev, et);
            int keep = bdryB && !bdryA ? ev.b : ev.a;
            int discard = keep == ev.a ? ev.b : ev.a;
            Vector3d newPos = (bdryA != bdryB) ? Mesh.GetVertex(keep) : (Mesh.GetVertex(ev.a) + Mesh.GetVertex(ev.b)) * 0.5;
            if (creates_flip(keep, discard, newPos, et) || creates_flip(discard, keep, newPos, et))
                return false;
            if (KeepShape && collapse_changes_shape(keep, discard, newPos, et))
                return false;
            return collapse_into(keep, discard, newPos);
        }

        bool collapse_into(int keep, int discard, Vector3d newPos)
        {
            DMesh3.EdgeCollapseInfo info;
            if (Mesh.CollapseEdge(keep, discard, out info) != MeshResult.Ok)
                return false;
            Mesh.SetVertex(keep, newPos);
            if (shape != null) {
                var around = new List<int>(Mesh.VtxTrianglesItr(keep));
                shape.Collapsed(keep);
                shape.Give(around);
            }
            foreach (int tid in Mesh.VtxTrianglesItr(keep)) {
                touched(tid);
                ModifiedTriangles?.Add(tid);
            }
            return true;
        }

        bool try_collapse_to_end(Index2i ev, Index2i et)
        {
            Vector3d pa = Mesh.GetVertex(ev.a), pb = Mesh.GetVertex(ev.b);
            // (written so that a NaN length or diagonal refuses the collapse)
            if (MaxCollapseDisplacement > 0 && !(pa.Distance(pb) <= MaxCollapseDisplacement * refDiag))
                return false;
            bool fa = is_feature(ev.a), fb = is_feature(ev.b);
            bool aFirst;
            if (fa != fb)
                aFirst = fa;
            else {
                // (the same origin for both: the volume of the patch changes, not its sum over the closed mesh)
                Vector3d o = (pa + pb) * 0.5;
                double va = Math.Abs(collapse_volume_change(ev.a, ev.b, pa, o, et)), vb = Math.Abs(collapse_volume_change(ev.b, ev.a, pb, o, et));
                aFirst = va < vb || (va == vb && ev.a < ev.b);       // (a tie, eg a needle in a plane: the end with the lower id, as before)
            }
            for (int k = 0; k < 2; ++k) {
                int keep = (k == 0) == aFirst ? ev.a : ev.b, discard = keep == ev.a ? ev.b : ev.a;
                Vector3d newPos = keep == ev.a ? pa : pb;
                if (creates_flip(keep, discard, newPos, et) || creates_flip(discard, keep, newPos, et))
                    continue;
                if (changes_volume(keep, discard, newPos, et, out double sixDeltaV, out int component)) {
                    // (not the other end: that is the end that changes the volume more, or the feature end's partner, whose collapse
                    // would move the corner or crease itself, #1363)
                    lastCollapseRefused = true;
                    return false;
                }
                if (KeepShape && collapse_changes_shape(keep, discard, newPos, et))
                    continue;
                if (collapse_into(keep, discard, newPos)) {
                    componentSpent[component] += sixDeltaV;
                    return true;
                }
                return false;
            }
            return false;
        }

        // the volume guard (#2001, see the class comment): whether collapsing discard onto keep (at newPos) would bring the volume its
        // component's accepted collapses changed in this Apply (the sum of their |dV|) above L A / 2 (L = sqrt(DegenerateAreaFactor) diag,
        // A the component's area when the guard first ran). collapse_volume_change gives 6 dV (sixDeltaV: its absolute value). A budget per
        // component, not per collapse: a plate split into K strips has K fans of 1/K of its area each, every collapse within a per-collapse
        // bound, and lost half of its volume (review of #2001). NaN or infinite terms (a reference diagonal that is not finite) refuse nothing
        bool changes_volume(int keep, int discard, Vector3d newPos, Index2i removedT, out double sixDeltaV, out int component)
        {
            if (componentArea == null)
                component_areas();
            Vector3d o = (Mesh.GetVertex(keep) + Mesh.GetVertex(discard)) * 0.5;
            sixDeltaV = Math.Abs(collapse_volume_change(keep, discard, newPos, o, removedT));
            component = componentOfTriangle[removedT.a];
            double area = componentArea[component];
            VolumeGuardRatios?.Add((componentSpent[component] + sixDeltaV) / (3 * Math.Sqrt(areaEps) * area));
            return VolumeGuardRefuses(componentSpent[component] + sixDeltaV, areaEps, area) || volume_share_refuses(componentSpent[component] + sixDeltaV, component);
        }

        // KeepShape: six times the volume the component may change (MaxVolumeChange of it); no bound for one with a boundary
        bool volume_share_refuses(double spent, int component) => KeepShape && spent > MaxVolumeChange * componentVolume[component];

        // the comparison of the volume guard: 6 |dV| > 3 L A with L = sqrt(areaEps) (2 |dV| > L A). A product, so a term that is NaN or infinite
        // (a reference diagonal that is not finite) refuses nothing, as before the guard
        internal static bool VolumeGuardRefuses(double sixDeltaV, double areaEps, double componentArea)
        {
            return Math.Abs(sixDeltaV) > 3 * Math.Sqrt(areaEps) * componentArea;
        }

        // the connected components of the triangles now (by shared edges) and their areas
        void component_areas()
        {
            componentOfTriangle = new int[Mesh.MaxTriangleID];
            var areas = new List<double>();
            var volumes = new List<double>();    // (six times the volume, about the first corner of the component; infinite with a boundary)
            var stack = new Stack<int>();
            for (int t = 0; t < componentOfTriangle.Length; ++t)
                componentOfTriangle[t] = -1;
            foreach (int seed in Mesh.TriangleIndices()) {
                if (componentOfTriangle[seed] != -1)
                    continue;
                int c = areas.Count;
                double sum = 0, six = 0;
                bool open = false;
                Vector3d o = Mesh.GetVertex(Mesh.GetTriangle(seed).a);
                componentOfTriangle[seed] = c;
                stack.Push(seed);
                while (stack.Count > 0) {
                    int t = stack.Pop();
                    sum += Mesh.GetTriArea(t);
                    Index3i tv = Mesh.GetTriangle(t);
                    six += (Mesh.GetVertex(tv.a) - o).Dot((Mesh.GetVertex(tv.b) - o).Cross(Mesh.GetVertex(tv.c) - o));
                    Index3i nb = Mesh.GetTriNeighbourTris(t);
                    for (int j = 0; j < 3; ++j) {
                        open |= nb[j] == DMesh3.InvalidID;
                        if (nb[j] != DMesh3.InvalidID && componentOfTriangle[nb[j]] == -1) {
                            componentOfTriangle[nb[j]] = c;
                            stack.Push(nb[j]);
                        }
                    }
                }
                areas.Add(sum);
                volumes.Add(open ? double.PositiveInfinity : Math.Abs(six));
            }
            componentArea = areas.ToArray();
            componentVolume = volumes.ToArray();
            componentSpent = new double[componentArea.Length];
        }

        // a corner or a crease: an edge at the vertex whose two (not degenerate) triangles differ in direction by more than CreaseAngleDeg
        bool is_feature(int vid)
        {
            foreach (int eid in Mesh.VtxEdgesItr(vid)) {
                Index2i et = Mesh.GetEdgeT(eid);
                if (et.b == DMesh3.InvalidID || is_bad(et.a) || is_bad(et.b))
                    continue;
                if (Mesh.GetTriNormal(et.a).Dot(Mesh.GetTriNormal(et.b)) < creaseCos)
                    return true;
            }
            return false;
        }

        // six times the change of the volume under the patch of the triangles of two vertices when discard moves onto keep (at newPos), seen from the origin o
        double collapse_volume_change(int keep, int discard, Vector3d newPos, Vector3d o, Index2i removedT)
        {
            double sum = 0;
            var seen = new HashSet<int>();
            for (int k = 0; k < 2; ++k) {
                int v = k == 0 ? keep : discard;
                foreach (int tid in Mesh.VtxTrianglesItr(v)) {
                    if (seen.Add(tid) == false)
                        continue;
                    Index3i t = Mesh.GetTriangle(tid);
                    Vector3d p0 = Mesh.GetVertex(t.a) - o, p1 = Mesh.GetVertex(t.b) - o, p2 = Mesh.GetVertex(t.c) - o;
                    sum -= p0.Dot(p1.Cross(p2));
                    if (tid == removedT.a || tid == removedT.b)
                        continue;
                    Vector3d q0 = (t.a == keep || t.a == discard ? newPos : Mesh.GetVertex(t.a)) - o;
                    Vector3d q1 = (t.b == keep || t.b == discard ? newPos : Mesh.GetVertex(t.b)) - o;
                    Vector3d q2 = (t.c == keep || t.c == discard ? newPos : Mesh.GetVertex(t.c)) - o;
                    sum += q0.Dot(q1.Cross(q2));
                }
            }
            return sum;
        }

        bool creates_flip(int vid, int vOther, Vector3d newPos, Index2i removedT)
        {
            foreach (int tid in Mesh.VtxTrianglesItr(vid)) {
                if (tid == removedT.a || tid == removedT.b)
                    continue;
                Index3i t = Mesh.GetTriangle(tid);
                if (t.a == vOther || t.b == vOther || t.c == vOther)
                    continue;
                if (Mesh.GetTriArea(tid) < areaEps)
                    continue;
                Vector3d oldN = Mesh.GetTriNormal(tid);
                Vector3d p0 = t.a == vid ? newPos : Mesh.GetVertex(t.a);
                Vector3d p1 = t.b == vid ? newPos : Mesh.GetVertex(t.b);
                Vector3d p2 = t.c == vid ? newPos : Mesh.GetVertex(t.c);
                if (MathUtil.Area(p0, p1, p2) < areaEps || MathUtil.Normal(p0, p1, p2).Dot(oldN) < 0.2)
                    return true;
            }
            return false;
        }


        /// <summary>
        /// Per-Apply reuse cache for FindInvertedComponents: keyed weakly on (mesh reference, ShapeTimestamp),
        /// storing only the resulting inverted-components list so repeated checks skip rebuilding component
        /// submeshes, AABB trees and FastWindingNumber caches while keeping dead intermediate meshes GC-eligible.
        /// Never shared across Apply() calls.
        /// </summary>
        internal sealed class InvertedComponentsCache
        {
            internal sealed class Entry
            {
                public int ShapeTimestamp;
                public List<int[]> Inverted;
            }

            System.Runtime.CompilerServices.ConditionalWeakTable<DMesh3, Entry> entries
                = new System.Runtime.CompilerServices.ConditionalWeakTable<DMesh3, Entry>();
            internal int Hits;
            internal int Misses;

            internal bool TryGet(DMesh3 mesh, out Entry entry)
            {
                if (mesh != null && entries.TryGetValue(mesh, out entry)) {
                    if (entry.ShapeTimestamp == mesh.ShapeTimestamp) {
                        Hits++;
                        return true;
                    }
                    entries.Remove(mesh);
                }
                entry = null;
                return false;
            }

            internal void Store(DMesh3 mesh, List<int[]> inverted)
            {
                if (mesh == null)
                    return;
                entries.Remove(mesh);
                entries.Add(mesh, new Entry {
                    ShapeTimestamp = mesh.ShapeTimestamp,
                    Inverted = inverted
                });
            }

            internal void SeedEmpty(DMesh3 mesh)
            {
                if (mesh == null)
                    return;
                entries.Remove(mesh);
                entries.Add(mesh, new Entry {
                    ShapeTimestamp = mesh.ShapeTimestamp,
                    Inverted = new List<int[]>(0)
                });
            }

            // Alias an exact copy (e.g. new DMesh3(source), same vertex/triangle IDs and coordinates) so it
            // inherits cached FindInvertedComponents results without recomputing them.
            internal void CopyEntry(DMesh3 source, DMesh3 exactCopy)
            {
                if (source == null || exactCopy == null || ReferenceEquals(source, exactCopy))
                    return;
                if (entries.TryGetValue(source, out Entry src)) {
                    if (src.ShapeTimestamp == source.ShapeTimestamp) {
                        entries.Remove(exactCopy);
                        entries.Add(exactCopy, new Entry {
                            ShapeTimestamp = exactCopy.ShapeTimestamp,
                            Inverted = new List<int[]>(src.Inverted)
                        });
                    } else {
                        entries.Remove(source);
                    }
                }
            }

            internal void Clear()
            {
                entries = new System.Runtime.CompilerServices.ConditionalWeakTable<DMesh3, Entry>();
            }
        }

        /// <summary>
        /// Closed components whose orientation contradicts their nesting: an outer shell (inside an even
        /// number of other components) must have positive volume, a cavity (odd) negative volume. So
        /// inverted solids, and the cavities of a hollow solid that was inverted as a whole, are found. An
        /// inside-out component found so is not returned if an odd number of nearly closed open components
        /// (|winding number| above 0.75 inside it) enclose it: the cavity of an open shell. Open components can
        /// only take back a result, never add one. Returns their triangle sets (empty if
        /// there are none or no closed components). Does not modify the mesh.
        /// A component whose surface meets (intersects or touches, exactly) that of a component the majority of its
        /// interior samples lie in is not nested in it: crossing components have no nesting, and keep their
        /// orientation (they are never returned).
        /// Cost: the nesting is tested only for components whose box lies inside another one's (found by a sweep,
        /// so many components side by side are cheap), with a winding number tree per enclosing component; the
        /// surfaces for a component that would be returned (FindInvertedComponents). The nonzero rule (OrientationFlips) tests the surfaces of every
        /// component and container its samples lie in, and for a component to be flagged also those of the components whose boxes overlap its box
        /// (a second sweep, and the share of its surface inside each one that it meets, on up to 256 triangles).
        /// </summary>
        public static List<int[]> FindInvertedComponents(DMesh3 mesh)
        {
            return find_inverted(mesh, null, false);
        }

        /// <summary>
        /// The closed components to reverse so that the orientation of the mesh follows the nonzero winding number rule (#2609, owner decision
        /// 2026-12-11): the solid is where the winding number of the shells as given is not 0, a shell is a boundary of the solid exactly where that
        /// differs between its inside and outside, and every shell is oriented outward from the solid (or, where it is no boundary because the
        /// solid is on both sides, outward like the shell around it, so that overlapping and nested shells merge). With c the sum of the signs of the
        /// closed components that enclose a component (by the nesting test of FindInvertedComponents, and the sign of the exact volume): an
        /// inside-out component is reversed unless c is 1 (a cavity of an outward shell), an outward one is reversed only for c = -1 (a cavity of
        /// an inverted body). So an outward shell inside another is not a cavity (FindInvertedComponents, by parity, flags it: the inner shell of
        /// a part modelled twice, an insert in a housing), and an inward shell inside an inward one is merged, not read as a cavity. The same as
        /// FindInvertedComponents where no shell lies inside another, and for the usual cavities (inward inside outward). The open bodies and the
        /// shells whose surfaces meet are handled differently: a shell of the same orientation that this one meets does not enclose it (two
        /// overlapping parts: this one stands alone), and a shell of the other orientation that it meets encloses it, a cavity whose wall is dented through
        /// or touched, if more than half of its surface by area lies inside that shell, measured on points at the depth of the samples, whether or not the
        /// box of the shell contains the component's (so that the choice does not depend on the frame, except where walls touch or are coplanar), unless
        /// that shell lies mostly inside this one too (then neither encloses the other, and each stands alone; the same for the mirror, an outward shell in
        /// an inside-out body). Limits: a flagged shell that touches, dents or crosses the wall of a container keeps its orientation (a crossing part), so an outward cavity that touches the wall of an
        /// inside-out body is reversed with the body, and the scene differs from its mirror; identical outward and inward shells with a small shell inside stay refused, as before; and a point that lies on another shell's wall is decided by rounding, which differs between frames. With the per-Apply cache (it holds the result of this rule).
        /// </summary>
        internal static List<int[]> OrientationFlips(DMesh3 mesh, InvertedComponentsCache cache)
        {
            return find_inverted(mesh, cache, true);
        }

        static List<int[]> find_inverted(DMesh3 mesh, InvertedComponentsCache cache, bool nonzero)
        {
            if (nonzero == false)
                cache = null;
            if (cache != null && cache.TryGet(mesh, out InvertedComponentsCache.Entry hit))
                return new List<int[]>(hit.Inverted);
            if (cache != null)
                cache.Misses++;

            var result = new List<int[]>();
            var comps = new MeshConnectedComponents(mesh);
            comps.FindConnectedT();
            Func<int[], bool> isClosed = c => c.All(t => {
                Index3i te = mesh.GetTriEdges(t);
                return !mesh.IsBoundaryEdge(te.a) && !mesh.IsBoundaryEdge(te.b) && !mesh.IsBoundaryEdge(te.c);
            });
            var closed = new List<int[]>();
            var open = new List<int[]>();
            foreach (var c in comps.Components)
                (isClosed(c.Indices) ? closed : open).Add(c.Indices);
            if (closed.Count == 0) {
                cache?.Store(mesh, new List<int[]>(result));
                return result;
            }
            var openBodies = new OpenBodies(mesh, open);

            // (GetBounds, not the cached CachedBounds: the mesh is the caller's input, which a read must not write to, #1661)
            Vector3d center = mesh.GetBounds().Center;
            var volAreas = closed.Select(c => MeshMeasurements.VolumeArea(mesh, c, (vid) => mesh.GetVertex(vid) - center)).ToList();
            var vols = volAreas.Select(va => va.x).ToList();
            // the orientation from the exact sign of each volume (a filtered sum, exact where the floating-point sum
            // cannot decide: a sliver far from the centre, whose volume is below the rounding of the sum, is not taken as
            // inside out by a rounded sign; one of volume exactly zero is not inside out); the floating-point volumes
            // stay for the magnitudes (sample depth, open bodies)
            var signs = closed.Select(c => volume_sign(mesh, c)).ToList();
            var inverted = signs.Select(sg => sg < 0).ToList();
            if (closed.Count == 1) {
                if (inverted[0] && openBodies.Encloses(closed[0], vols[0], volAreas[0].y) == false)
                    result.Add(closed[0]);
                cache?.Store(mesh, new List<int[]>(result));
                return result;
            }
            var boxes = closed.Select(c => {
                var box = AxisAlignedBox3d.Empty;
                foreach (int t in c) box.Contain(mesh.GetTriBounds(t));
                return box;
            }).ToList();
            var trees = new DMeshAABBTree3[closed.Count];
            var subs = new DSubmesh3[closed.Count];
            var containers = enclosing_boxes(boxes);
            List<int>[] overlaps = null;       // (made when the first component needs it)
            Func<int, double> depthOf = k => Math.Min(1e-4 * boxes[k].DiagonalLength, 0.25 * Math.Abs(vols[k]) / volAreas[k].y);
            Func<int, DMeshAABBTree3> treeOf = k => {
                if (trees[k] == null) {
                    subs[k] = new DSubmesh3(mesh, closed[k]);
                    trees[k] = new DMeshAABBTree3(subs[k].SubMesh, true);
                    ++ContainerTreesBuilt;
                }
                return trees[k];
            };
            // (mutual(a, b): the surface of b lies mostly inside a. Where that holds both ways for shells whose boxes do not contain each other, neither encloses the
            // other, as for a crossing part; where the box of one holds the other, as for a thin-walled hollow body whose wall is below the depth of the samples, the inner one is a cavity)
            var shellPoints = new Dictionary<int, List<(double area, Vector3d p)>>();
            Func<int, List<(double area, Vector3d p)>> pointsOf = k => {
                List<(double area, Vector3d p)> pk;
                if (shellPoints.TryGetValue(k, out pk) == false)
                    shellPoints[k] = pk = share_points(mesh, closed[k], inverted[k], depthOf(k));
                return pk;
            };
            // (the box of a first: no tree is built for a shell that cannot hold half of b's surface)
            Func<int, int, bool> mutual = (a, b) => box_share(pointsOf(b), boxes[a]) > 0.5 + 1e-6 && mostly_inside(pointsOf(b), treeOf(a));
            var sampleLists = new List<Vector3d>[closed.Count];
            Func<int, List<Vector3d>> samplesOf = k => sampleLists[k] ?? (sampleLists[k] = interior_samples(mesh, closed[k], inverted[k], depthOf(k)));
            var insideVotes = new NestingVotes(mesh, closed, containers, samplesOf);
            // (the samples of a flat part lie on its surface, and where that touches another part the rounding of the winding number decides: asked of it as before)
            Func<int, bool> samplesAreInside = k => depthOf(k) > Math.Max(boxes[k].Min.MaxAbs, boxes[k].Max.MaxAbs) / (1L << 36);
            for (int i = 0; i < closed.Count; ++i) {
                // count enclosing components (|winding number| > 0.5, whatever their orientation). Sample
                // points lie slightly inside component i (the interiors of two components are disjoint or
                // nested, so any interior point decides), not on its surface: where components touch, a
                // surface point lies on the other component too, and there its winding number jumps between
                // 0 and 1 by rounding, so the result would depend on the unit or the position of the mesh
                List<int> nestedIn = null;
                List<(double area, Vector3d p)> pts_i = null;
                // only a component whose box contains this one's can enclose it
                foreach (int j in containers[i]) {
                    // a few samples vote, so one sample near a thin feature or another component does not decide
                    int votes = samplesAreInside(i) ? insideVotes.Of(i, j) : NestingVotes.Unknown;
                    if (votes == 0)
                        continue;                 // (no tree for a component that holds none of them)
                    treeOf(j);
                    if (votes == NestingVotes.Unknown)
                        votes = samplesOf(i).Count(p => Math.Abs(trees[j].FastWindingNumber(p)) > 0.5);
                    // (the nonzero rule: a container whose surface meets this component, with some of its samples inside, is crossed or dented by it. One of
                    // the same orientation: two overlapping parts, neither encloses the other, this one stands alone. One of the other orientation: a
                    // cavity whose wall is dented through or touched if most of the component's surface lies inside it, else a part that crosses the wall.
                    // The share is measured on many points (the nine samples are few and their choice depends on the frame, where the share is about half))
                    if (votes > 0 && nonzero && surfaces_meet(mesh, closed[i], subs[j], trees[j])) {
                        if (signs[j] != signs[i] && mostly_inside(pts_i ?? (pts_i = pointsOf(i)), trees[j]))
                            (nestedIn ?? (nestedIn = new List<int>())).Add(j);
                        continue;
                    }
                    if (2 * votes > samplesOf(i).Count)
                        (nestedIn ?? (nestedIn = new List<int>())).Add(j);
                }
                bool inOpenBody = false;      // (counted in the sum already)
                if (nonzero) {
                    // (the sum of the signs of the enclosing shells: the winding number around the component as given; a component of volume 0 has no inside)
                    // (a cavity that pokes out of the box of the container it meets is no candidate above, and in another frame it would be: the same
                    // test for every component whose box overlaps and whose orientation differs, so that the result does not depend on the frame)
                    foreach (int j in meeting_containers(mesh, closed, boxes, signs, (overlaps ?? (overlaps = overlapping_boxes(boxes, (a, b) => signs[a] != signs[b])))[i], containers[i], i,
                            pts_i ?? (pts_i = pointsOf(i)), subs, treeOf, mutual))
                        (nestedIn ?? (nestedIn = new List<int>())).Add(j);
                    int around = 0;
                    if (nestedIn != null)
                        foreach (int j in nestedIn)
                            around += signs[j];
                    bool flag = inverted[i] ? around != 1 : (signs[i] > 0 && around == -1);
                    // (#3513) an inward shell around this one can be the wall of a hollow in a nearly closed open body, which no closed component shows: then it is no inverted
                    // body, and each such open body counts as one more outward shell around. (Asked at those walls and at an inward shell itself; not at an outward one: a body near the
                    // opening is hardly enclosed. It takes a flag back, and sets one only for the hollow of an inside-out body in that hollow: around is below -1 there)
                    if ((flag || signs[i] > 0 && around < -1) && nestedIn != null) {
                        var openAround = new HashSet<int>();
                        foreach (int j in nestedIn)
                            if (inverted[j])
                                openAround.UnionWith(openBodies.Enclosing(closed[j], vols[j], volAreas[j].y));
                        if (openAround.Count > 0) {
                            if (inverted[i])
                                openAround.UnionWith(openBodies.Enclosing(closed[i], vols[i], volAreas[i].y));
                            around += openAround.Count;
                            flag = inverted[i] ? around != 1 : around == -1;
                            inOpenBody = true;
                        }
                    }
                    if (flag == false)
                        continue;
                } else {
                    bool cavity = nestedIn != null && (nestedIn.Count % 2) == 1;
                    if (inverted[i] == cavity)
                        continue;
                }
                // an inside-out shell that the closed components leave flagged may be the cavity of a nearly
                // closed open body: only that can take the flag back (never set one)
                if (inverted[i] && inOpenBody == false && openBodies.Encloses(closed[i], vols[i], volAreas[i].y))
                    continue;
                // nested only if the surfaces do not meet: crossing components (their interiors overlap, neither
                // encloses the other) have no nesting and keep their orientation. (Tested only for a component that
                // would be flagged, so a correctly oriented mesh pays nothing for it. For every flagged shell, as in the
                // parity rule: the real models (42322) need it, and the mirror of a dented cavity does not stay a cavity, a documented limit.)
                if (nestedIn != null && nestedIn.Any(j => surfaces_meet(mesh, closed[i], subs[j], trees[j])))
                    continue;
                result.Add(closed[i]);
            }
            if (cache != null)
                cache.Store(mesh, new List<int[]>(result));
            return result;
        }

        /// <summary>
        /// Evaluates which untouched negative-volume candidate components <see cref="FindInvertedComponents(DMesh3)"/>
        /// flags when components in <c>gone</c> are removed from <c>mesh</c>, reusing the precomputed
        /// component labelling, skipping non-candidate nesting checks and whole-mesh VolumeSign, avoiding
        /// full-mesh copies, and sharing container BVH/Winding trees across distinct <c>gone</c> subsets.
        /// Produces the exact same bit-for-bit result list as calling FindInvertedComponents on (mesh \ gone).
        /// </summary>
        internal sealed class FlaggedInvertedEvaluator
        {
            const int BoxBlock = 16384;
            readonly DMesh3 mesh;
            readonly int[] compStart;
            readonly int[] compTris;
            readonly int numComps;
            readonly bool[] isClosed;
            readonly AxisAlignedBox3d[] compBoxes;
            readonly Dictionary<int, int> compOfFirstTri;
            readonly AxisAlignedBox3d meshBounds;
            readonly int firstVertexId;
            readonly List<int> openIndices;
            readonly int[][] walkedComps;
            readonly DSubmesh3[] subs;
            readonly DMeshAABBTree3[] trees;
            byte[] walkState;
            List<int> walkStack;
            OpenBodies openBodies;

            internal FlaggedInvertedEvaluator(DMesh3 mesh, int[] compStart, int[] compTris)
            {
                this.mesh = mesh;
                this.compStart = compStart;
                this.compTris = compTris;
                numComps = compStart != null ? Math.Max(0, compStart.Length - 1) : 0;
                isClosed = new bool[numComps];
                compBoxes = new AxisAlignedBox3d[numComps];
                compOfFirstTri = new Dictionary<int, int>(numComps);
                openIndices = new List<int>();
                walkedComps = new int[numComps][];
                subs = new DSubmesh3[numComps];
                trees = new DMeshAABBTree3[numComps];
                meshBounds = mesh.GetBounds();
                firstVertexId = DMesh3.InvalidID;
                foreach (int vi in mesh.VertexIndices()) {
                    firstVertexId = vi;
                    break;
                }

                for (int c = 0; c < numComps; ++c) {
                    int first = compStart[c], count = compStart[c + 1] - first;
                    if (count <= 0)
                        continue;
                    compOfFirstTri[compTris[first]] = c;
                    if (count < BoxBlock) {
                        bool closed = true;
                        AxisAlignedBox3d box = AxisAlignedBox3d.Empty;
                        for (int i = 0; i < count; ++i) {
                            int t = compTris[first + i];
                            Index3i te = mesh.GetTriEdges(t);
                            if (mesh.IsBoundaryEdge(te.a) || mesh.IsBoundaryEdge(te.b) || mesh.IsBoundaryEdge(te.c))
                                closed = false;
                            Index3i tv = mesh.GetTriangle(t);
                            box.Contain(mesh.GetVertex(tv.a));
                            box.Contain(mesh.GetVertex(tv.b));
                            box.Contain(mesh.GetVertex(tv.c));
                        }
                        isClosed[c] = closed;
                        compBoxes[c] = box;
                    } else {
                        int nb = (count + BoxBlock - 1) / BoxBlock;
                        var bClosed = new bool[nb];
                        var bBoxes = new AxisAlignedBox3d[nb];
                        gParallel.ForRange(nb, (b) => {
                            int end = Math.Min(count, (b + 1) * BoxBlock);
                            bool cl = true;
                            AxisAlignedBox3d bx = AxisAlignedBox3d.Empty;
                            for (int i = b * BoxBlock; i < end; ++i) {
                                int t = compTris[first + i];
                                Index3i te = mesh.GetTriEdges(t);
                                if (mesh.IsBoundaryEdge(te.a) || mesh.IsBoundaryEdge(te.b) || mesh.IsBoundaryEdge(te.c))
                                    cl = false;
                                Index3i tv = mesh.GetTriangle(t);
                                bx.Contain(mesh.GetVertex(tv.a));
                                bx.Contain(mesh.GetVertex(tv.b));
                                bx.Contain(mesh.GetVertex(tv.c));
                            }
                            bClosed[b] = cl;
                            bBoxes[b] = bx;
                        });
                        bool closed = true;
                        AxisAlignedBox3d box = AxisAlignedBox3d.Empty;
                        for (int b = 0; b < nb; ++b) {
                            closed &= bClosed[b];
                            box.Contain(bBoxes[b]);
                        }
                        isClosed[c] = closed;
                        compBoxes[c] = box;
                    }
                    if (isClosed[c] == false)
                        openIndices.Add(c);
                }
            }

            int[] walked(int compIdx)
            {
                if (walkedComps[compIdx] != null)
                    return walkedComps[compIdx];
                if (walkState == null) {
                    walkState = new byte[mesh.MaxTriangleID];
                    walkStack = new List<int>();
                }
                var w = new List<int>(compStart[compIdx + 1] - compStart[compIdx]);
                MeshRoundingRepair.walk_component(mesh, compTris[compStart[compIdx]], walkState, walkStack, w);
                walkedComps[compIdx] = w.ToArray();
                return walkedComps[compIdx];
            }

            internal AxisAlignedBox3d bounds_without(List<int[]> gone)
            {
                if (gone == null || gone.Count == 0 || mesh.VertexCount == 0)
                    return meshBounds;
                bool touchesBoundary = false;
                bool firstVertTouched = false;
                for (int gi = 0; gi < gone.Count && !touchesBoundary; ++gi) {
                    int[] g = gone[gi];
                    for (int ti = 0; ti < g.Length && !touchesBoundary; ++ti) {
                        Index3i tv = mesh.GetTriangle(g[ti]);
                        for (int k = 0; k < 3; ++k) {
                            if (tv[k] == firstVertexId)
                                firstVertTouched = true;
                            Vector3d p = mesh.GetVertex(tv[k]);
                            if (!(p.x > meshBounds.Min.x && p.x < meshBounds.Max.x)
                                || !(p.y > meshBounds.Min.y && p.y < meshBounds.Max.y)
                                || !(p.z > meshBounds.Min.z && p.z < meshBounds.Max.z)) {
                                touchesBoundary = true;
                                break;
                            }
                        }
                    }
                }
                if (touchesBoundary == false && firstVertTouched) {
                    var firstTris = new HashSet<int>();
                    foreach (int t in mesh.VtxTrianglesItr(firstVertexId))
                        firstTris.Add(t);
                    foreach (int[] g in gone)
                        foreach (int t in g)
                            firstTris.Remove(t);
                    if (firstTris.Count == 0)
                        touchesBoundary = true;
                }
                if (touchesBoundary == false)
                    return meshBounds;

                var goneTri = new bool[mesh.MaxTriangleID];
                foreach (int[] g in gone)
                    foreach (int t in g)
                        goneTri[t] = true;

                bool first = true;
                double minx = 0, maxx = 0, miny = 0, maxy = 0, minz = 0, maxz = 0;
                foreach (int vi in mesh.VertexIndices()) {
                    if (mesh.GetVtxTriangleCount(vi) > 0) {
                        bool anyKept = false;
                        foreach (int t in mesh.VtxTrianglesItr(vi)) {
                            if (goneTri[t] == false) {
                                anyKept = true;
                                break;
                            }
                        }
                        if (anyKept == false)
                            continue;
                    }
                    Vector3d p = mesh.GetVertex(vi);
                    if (first) {
                        minx = maxx = p.x; miny = maxy = p.y; minz = maxz = p.z;
                        first = false;
                    } else {
                        if (p.x < minx) minx = p.x; else if (p.x > maxx) maxx = p.x;
                        if (p.y < miny) miny = p.y; else if (p.y > maxy) maxy = p.y;
                        if (p.z < minz) minz = p.z; else if (p.z > maxz) maxz = p.z;
                    }
                }
                return first ? AxisAlignedBox3d.Empty : new AxisAlignedBox3d(minx, miny, minz, maxx, maxy, maxz);
            }

            OpenBodies get_open_bodies(bool[] isGone)
            {
                bool anyOpenGone = false;
                for (int i = 0; i < openIndices.Count; ++i) {
                    if (isGone[openIndices[i]]) {
                        anyOpenGone = true;
                        break;
                    }
                }
                if (anyOpenGone == false) {
                    if (openBodies == null) {
                        var open = new List<int[]>(openIndices.Count);
                        foreach (int c in openIndices)
                            open.Add(walked(c));
                        openBodies = new OpenBodies(mesh, open);
                    }
                    return openBodies;
                }
                var filtered = new List<int[]>(openIndices.Count);
                foreach (int c in openIndices)
                    if (isGone[c] == false)
                        filtered.Add(walked(c));
                return new OpenBodies(mesh, filtered);
            }

            internal List<int[]> Evaluate(List<int[]> candidates, List<int[]> gone)
            {
                var result = new List<int[]>();
                if (candidates == null || candidates.Count == 0)
                    return result;

                var isGone = new bool[numComps];
                if (gone != null)
                    foreach (int[] g in gone)
                        if (g.Length > 0 && compOfFirstTri.TryGetValue(g[0], out int cg))
                            isGone[cg] = true;

                Vector3d center = bounds_without(gone).Center;
                foreach (int[] cand in candidates) {
                    if (cand.Length == 0 || compOfFirstTri.TryGetValue(cand[0], out int ci) == false || isGone[ci] || isClosed[ci] == false)
                        continue;

                    AxisAlignedBox3d boxI = compBoxes[ci];
                    Vector2d va = MeshMeasurements.VolumeArea(mesh, cand, (vid) => mesh.GetVertex(vid) - center);
                    List<Vector3d> samples = null;
                    List<int> nestedIn = null;

                    for (int j = 0; j < numComps; ++j) {
                        if (j == ci || isGone[j] || isClosed[j] == false || compBoxes[j].Contains(boxI) == false)
                            continue;
                        if (trees[j] == null) {
                            var sub = new DSubmesh3(mesh) { WantComponents = MeshComponents.None };
                            sub.Compute(walked(j));
                            subs[j] = sub;
                            trees[j] = new DMeshAABBTree3(sub.SubMesh, true);
                        }
                        if (samples == null)
                            samples = interior_samples(mesh, cand, true,
                                Math.Min(1e-4 * boxI.DiagonalLength, 0.25 * Math.Abs(va.x) / va.y));
                        int votes = samples.Count(p => Math.Abs(trees[j].FastWindingNumber(p)) > 0.5);
                        if (2 * votes > samples.Count)
                            (nestedIn ?? (nestedIn = new List<int>())).Add(j);
                    }

                    bool cavity = nestedIn != null && (nestedIn.Count % 2) == 1;
                    // All candidates already have inverted[i] == true (volume_sign < 0)
                    if (cavity || (openIndices.Count > 0 && get_open_bodies(isGone).Encloses(cand, va.x, va.y)))
                        continue;
                    if (nestedIn != null && nestedIn.Any(j => surfaces_meet(mesh, cand, subs[j], trees[j])))
                        continue;
                    result.Add(cand);
                }
                return result;
            }
        }

        /// <summary>
        /// The enclosed cavities of mesh (#2081): closed components nested in an odd number of other closed components, by the nesting test of
        /// FindInvertedComponents (interior samples, |winding number| above 0.5 at most of them, surfaces that do not meet), whose orientation (the
        /// exact sign of the volume) is the opposite of the innermost component around them (the one of least |volume|): the hollow of a hollow
        /// solid, also when the solid is inside out as a whole. A closed shell inside another with the same orientation (an insert in a housing,
        /// a part modelled twice) is not a cavity, and crossing or touching components have no nesting (a cavity whose surface touches its
        /// encloser's, or that a third component crosses, is not found). A component of zero exact volume is neither a cavity nor an encloser
        /// (it has no orientation). Open components are not considered. Each
        /// entry: the cavity's triangles and its encloser's. Empty if there are none. Does not modify the mesh.
        /// </summary>
        internal static List<(int[] Cavity, int[] Encloser)> FindEnclosedCavities(DMesh3 mesh)
        {
            var result = new List<(int[], int[])>();
            var comps = new MeshConnectedComponents(mesh);
            comps.FindConnectedT();
            var closed = new List<int[]>();
            foreach (var c in comps.Components)
                if (c.Indices.All(t => {
                    Index3i te = mesh.GetTriEdges(t);
                    return !mesh.IsBoundaryEdge(te.a) && !mesh.IsBoundaryEdge(te.b) && !mesh.IsBoundaryEdge(te.c);
                }))
                    closed.Add(c.Indices);
            if (closed.Count < 2)
                return result;
            var boxes = closed.Select(c => {
                var box = AxisAlignedBox3d.Empty;
                foreach (int t in c) box.Contain(mesh.GetTriBounds(t));
                return box;
            }).ToList();
            var containers = enclosing_boxes(boxes);
            if (containers.All(l => l.Count == 0))
                return result;
            // (GetBounds, not the cached CachedBounds: the mesh is the caller's input, #1661)
            Vector3d center = mesh.GetBounds().Center;
            var volAreas = closed.Select(c => MeshMeasurements.VolumeArea(mesh, c, (vid) => mesh.GetVertex(vid) - center)).ToList();
            // (the exact sign of each volume: a component of zero volume, eg a flat closed sliver, has no orientation and is neither a cavity nor
            // the encloser of one; its samples lie on its own surface)
            var signs = new int?[closed.Count];
            Func<int, int> sign = k => (signs[k] ?? (signs[k] = volume_sign(mesh, closed[k]))).Value;
            var trees = new DMeshAABBTree3[closed.Count];
            var subs = new DSubmesh3[closed.Count];
            for (int i = 0; i < closed.Count; ++i) {
                if (containers[i].Count == 0 || sign(i) == 0)
                    continue;
                List<Vector3d> samples = interior_samples(mesh, closed[i], sign(i) < 0,
                    Math.Min(1e-4 * boxes[i].DiagonalLength, 0.25 * Math.Abs(volAreas[i].x) / volAreas[i].y));
                var nestedIn = new List<int>();
                foreach (int j in containers[i]) {
                    if (trees[j] == null) {
                        subs[j] = new DSubmesh3(mesh, closed[j]);
                        trees[j] = new DMeshAABBTree3(subs[j].SubMesh, true);
                    }
                    int votes = samples.Count(p => Math.Abs(trees[j].FastWindingNumber(p)) > 0.5);
                    if (2 * votes > samples.Count)
                        nestedIn.Add(j);
                }
                if ((nestedIn.Count % 2) == 0)
                    continue;
                int inner = nestedIn.OrderBy(j => Math.Abs(volAreas[j].x)).ThenBy(j => j).First();
                if (sign(inner) == 0 || sign(i) == sign(inner))
                    continue;
                if (nestedIn.Any(j => surfaces_meet(mesh, closed[i], subs[j], trees[j])))
                    continue;
                result.Add((closed[i], closed[inner]));
            }
            return result;
        }

        /// <summary>
        /// The closed components of mesh with a nonzero exact volume that no odd number of nearly closed open components encloses (a cavity of an open
        /// shell, a solid inside one: OpenBodies.Encloses, |winding number| above 0.75), as a compacted mesh, each reversed where OrientationFlips
        /// flags it (outward unless a cavity of closed components by the nonzero rule), with no global reversal; null if none is left. Their reading uses
        /// their own volumes and the closed components around them, not the orientation of the whole. Does not modify mesh. The reference of
        /// the volume checks where the oriented copy encloses nothing (#1932).
        /// </summary>
        internal static DMesh3 ClosedReference(DMesh3 mesh)
        {
            var comps = new MeshConnectedComponents(mesh);
            comps.FindConnectedT();
            var closed = new List<int[]>();
            var open = new List<int[]>();
            foreach (var c in comps.Components) {
                bool isClosed = c.Indices.All(t => {
                    Index3i te = mesh.GetTriEdges(t);
                    return !mesh.IsBoundaryEdge(te.a) && !mesh.IsBoundaryEdge(te.b) && !mesh.IsBoundaryEdge(te.c);
                });
                (isClosed ? closed : open).Add(c.Indices);
            }
            if (closed.Count == 0)
                return null;
            var bodies = new OpenBodies(mesh, open);
            Vector3d center = mesh.GetBounds().Center;
            var keep = new HashSet<int>();
            foreach (int[] c in closed) {
                if (volume_sign(mesh, c) == 0)
                    continue;
                var va = MeshMeasurements.VolumeArea(mesh, c, (vid) => mesh.GetVertex(vid) - center);
                // |winding number| above 0.5 at most of its samples, not the 0.75 of FindInvertedComponents (OpenBodies.Encloses): leaving a part out only
                // makes the fallback check more lenient, back toward the old NaN-accept of master, so it can never refuse what master accepted, whereas a part
                // that an open body encloses but that is kept (a cavity of a bowl that is not nearly closed, read as a lone inverted shell and so as a solid
                // ball) can. A part enclosed below 0.5 is still read as a solid
                if (bodies.Encloses(c, va.x, va.y, volume_sign(mesh, c) < 0, 0.5))
                    continue;
                foreach (int t in c)
                    keep.Add(t);
            }
            if (keep.Count == 0)
                return null;
            // (ids kept, so the components that OrientationFlips(mesh) returns apply to the copy)
            var copy = new DMesh3(mesh, false, MeshComponents.None);
            foreach (int[] comp in OrientationFlips(mesh, null))
                foreach (int tid in comp)
                    if (keep.Contains(tid))
                        copy.ReverseTriOrientation(tid);
            foreach (int tid in mesh.TriangleIndices())
                if (keep.Contains(tid) == false)
                    copy.RemoveTriangle(tid, true);
            return new DMesh3(copy, true);
        }

        /// <summary>
        /// The nesting of the closed components of mesh (RemeshCertificate): per closed component (triangles connected across edges, no
        /// boundary edge), the number of other closed components that enclose it, read as FindInvertedComponents reads it (a vote of
        /// sample points slightly inside the component, |winding number| above 0.5; floating point, so checked, not exact), and the
        /// exact sign of its own volume. Components in the order of MeshConnectedComponents
        /// </summary>
        internal static List<(int depth, int volumeSign, int triangles)> NestingDepths(DMesh3 mesh)
        {
            var result = new List<(int, int, int)>();
            var comps = new MeshConnectedComponents(mesh);
            comps.FindConnectedT();
            var closed = new List<int[]>();
            foreach (var c in comps.Components)
                if (c.Indices.All(t => { Index3i te = mesh.GetTriEdges(t); return !mesh.IsBoundaryEdge(te.a) && !mesh.IsBoundaryEdge(te.b) && !mesh.IsBoundaryEdge(te.c); }))
                    closed.Add(c.Indices);
            if (closed.Count == 0) return result;
            Vector3d center = mesh.GetBounds().Center;
            var volAreas = closed.Select(c => MeshMeasurements.VolumeArea(mesh, c, (vid) => mesh.GetVertex(vid) - center)).ToList();
            var signs = closed.Select(c => volume_sign(mesh, c)).ToList();
            var boxes = closed.Select(c => {
                var box = AxisAlignedBox3d.Empty;
                foreach (int t in c) box.Contain(mesh.GetTriBounds(t));
                return box;
            }).ToList();
            var trees = new DMeshAABBTree3[closed.Count];
            var containers = enclosing_boxes(boxes);
            for (int i = 0; i < closed.Count; ++i) {
                int depth = 0;
                List<Vector3d> samples = null;
                // (a component of zero volume, exactly, has no inside: no depth by votes at samples that would lie on its
                // surface; as a container its winding number cancels, it holds nothing)
                if (signs[i] != 0)
                foreach (int j in containers[i]) {
                    if (trees[j] == null) trees[j] = new DMeshAABBTree3(new DSubmesh3(mesh, closed[j]).SubMesh, true);
                    if (samples == null)
                        samples = interior_samples(mesh, closed[i], signs[i] < 0,
                            Math.Min(1e-4 * boxes[i].DiagonalLength, 0.25 * Math.Abs(volAreas[i].x) / Math.Max(volAreas[i].y, double.Epsilon)));
                    int votes = samples.Count(p => Math.Abs(trees[j].FastWindingNumber(p)) > 0.5);
                    if (2 * votes > samples.Count) depth++;
                }
                result.Add((depth, signs[i], closed[i].Length));
            }
            return result;
        }

        /// <summary>
        /// The count of NestingReadings without the copies of the two readings: the closed components that the nonzero rule (OrientationFlips) and the
        /// parity reading (FindInvertedComponents) treat differently. 0 without a possible nesting (MayHaveNestedShells)
        /// </summary>
        internal static int CountFlippedByNesting(DMesh3 b)
        {
            if (b.TriangleCount == 0 || MayHaveNestedShells(b) == false)
                return 0;
            return nesting_difference(b, null, out _, out _, out _);
        }

        /// <summary>
        /// The flagged components of FindInvertedComponents (the parity reading) that are outward by their own volume: the outward shells it takes for
        /// cavities. For MeshWallThickness, which reads the nesting by parity. 0 without a possible nesting (MayHaveNestedShells)
        /// </summary>
        internal static int CountOutwardFlippedByParity(DMesh3 b)
        {
            if (b.TriangleCount == 0 || MayHaveNestedShells(b) == false)
                return 0;
            int count = 0;
            foreach (int[] comp in FindInvertedComponents(b))
                if (volume_sign(b, comp) > 0)
                    ++count;
            return count;
        }

        // the components that differ between the nonzero rule and the parity reading (flagged by one only), with both lists
        // outward: the components of the parity reading only that are outward by their own volume: the outward shells inside outward ones that the
        // parity reading takes for cavities (the only nesting that NestingAmbiguous refuses, #2609)
        static int nesting_difference(DMesh3 b, InvertedComponentsCache cache, out List<int[]> byRule, out List<int[]> byParity, out int outward)
        {
            outward = 0;
            byRule = OrientationFlips(b, cache);
            byParity = find_inverted(b, null, false);
            var rule = new HashSet<int>();
            foreach (int[] c in byRule)
                rule.Add(c[0]);
            int count = 0, both = 0;
            foreach (int[] c in byParity) {
                if (rule.Contains(c[0]))
                    ++both;
                else {
                    ++count;
                    if (volume_sign(b, c) > 0)
                        ++outward;
                }
            }
            return count + byRule.Count - both;
        }

        /// <summary>
        /// The two readings of the nesting of mesh (#1566, #1609, #2609): union is WindingContouring.OrientedCopy(mesh), the nonzero winding number rule
        /// (OrientationFlips: an outward shell inside another is not a cavity, the shells merge), reading the parity reading (a closed shell inside an
        /// odd number of others counts as a cavity and is reversed, FindInvertedComponents). count is the number of components the two treat
        /// differently. Both null and 0 if there is none (no shell can lie inside another, MayHaveNestedShells, or the two flag the same components)
        /// </summary>
        internal static void NestingReadings(DMesh3 b, out DMesh3 reading, out DMesh3 union, out int count)
        {
            NestingReadingsOutwardCached(b, out reading, out union, out count, out _, null);
        }

        internal static void NestingReadingsWithOutward(DMesh3 b, out DMesh3 reading, out DMesh3 union, out int count, out int outward)
        {
            NestingReadingsOutwardCached(b, out reading, out union, out count, out outward, null);
        }

        /// <summary> outward: how many of the differing components are outward shells inside outward ones (the parity reading takes them for cavities, the nonzero rule merges them) </summary>
        internal static void NestingReadingsOutwardCached(DMesh3 b, out DMesh3 reading, out DMesh3 union, out int count, out int outward, InvertedComponentsCache cache)
        {
            reading = union = null;
            count = 0;
            outward = 0;
            if (b.TriangleCount == 0)
                return;
            // (a shell can only be taken for a cavity inside another: no closed shell whose box lies in another's, no difference)
            if (MayHaveNestedShells(b) == false)
                return;
            // (a mesh with unused triangle ids: the lists are those of its compacted copy, which the oriented copies are made from)
            DMesh3 m = b.TriangleCount == b.MaxTriangleID ? b : new DMesh3(b, true);
            count = nesting_difference(m, ReferenceEquals(m, b) ? cache : null, out List<int[]> byRule, out List<int[]> byParity, out outward);
            if (count == 0)
                return;
            union = WindingContouring.OrientedCopy(m, byRule);
            reading = WindingContouring.OrientedCopy(m, byParity);
        }

        /// <summary>
        /// false if no closed component has its box inside the box of another closed component: then no shell lies inside another, and
        /// the nonzero rule and the parity reading flag the same components (the ones that are inside out by their own volume). Cheap (components, boxes, a sweep), no exact volume
        /// </summary>
        internal static bool MayHaveNestedShells(DMesh3 mesh)
        {
            var comp = new int[mesh.MaxTriangleID];      // (component id + 1, 0: not reached)
            var stack = new Stack<int>();
            var closedOf = new List<bool>();
            foreach (int start in mesh.TriangleIndices()) {
                if (comp[start] != 0)
                    continue;
                int id = closedOf.Count + 1;
                bool closed = true;
                comp[start] = id;
                stack.Push(start);
                while (stack.Count > 0) {
                    int t = stack.Pop();
                    Index3i te = mesh.GetTriEdges(t);
                    for (int k = 0; k < 3; ++k) {
                        Index2i et = mesh.GetEdgeT(te[k]);
                        if (et.b == DMesh3.InvalidID) {
                            closed = false;
                            continue;
                        }
                        int o = et.a == t ? et.b : et.a;
                        if (comp[o] == 0) {
                            comp[o] = id;
                            stack.Push(o);
                        }
                    }
                }
                closedOf.Add(closed);
                // (a mesh of one component, the common case, is done after this flood: no boxes)
                if (closedOf.Count == 1 && stack.Count == 0 && mesh.TriangleIndices().All(t => comp[t] != 0))
                    return false;
            }
            var boxes = new AxisAlignedBox3d[closedOf.Count];
            for (int i = 0; i < boxes.Length; ++i)
                boxes[i] = AxisAlignedBox3d.Empty;
            foreach (int t in mesh.TriangleIndices())
                if (closedOf[comp[t] - 1])
                    boxes[comp[t] - 1].Contain(mesh.GetTriBounds(t));
            var closedBoxes = new List<AxisAlignedBox3d>();
            for (int i = 0; i < boxes.Length; ++i)
                if (closedOf[i])
                    closedBoxes.Add(boxes[i]);
            if (closedBoxes.Count < 2)
                return false;
            foreach (var l in enclosing_boxes(closedBoxes))
                if (l.Count > 0)
                    return true;
            return false;
        }

        // the exact sign of the signed volume of the triangles tris (ExactPredicates.VolumeSign, relative to a vertex of
        // the first triangle)
        internal static int volume_sign(DMesh3 mesh, int[] tris)
        {
            var index = new Dictionary<int, int>();
            var xyz = new List<double>();
            var corners = new int[3 * tris.Length];
            for (int i = 0; i < tris.Length; ++i) {
                Index3i tv = mesh.GetTriangle(tris[i]);
                for (int k = 0; k < 3; ++k) {
                    if (index.TryGetValue(tv[k], out int id) == false) {
                        index[tv[k]] = id = xyz.Count / 3;
                        Vector3d p = mesh.GetVertex(tv[k]);
                        xyz.Add(p.x); xyz.Add(p.y); xyz.Add(p.z);
                    }
                    corners[3 * i + k] = id;
                }
            }
            return ExactPredicates.VolumeSign(xyz.ToArray(), corners);
        }

        // the components j of the other orientation whose box overlaps that of component i without containing it (so that j is not among the enclosing
        // candidates, which are found by the boxes and so by the frame), that hold most of i's surface and whose surface meets i's, and that are not mostly
        // inside i themselves: i is a cavity that pokes out of j through its wall. (The box of j is tried first, so that no tree is built for a shell that
        // cannot hold half of i's surface: a body with thousands of cavities builds none for them, and the surface test is made last.)
        static List<int> meeting_containers(DMesh3 mesh, List<int[]> closed, List<AxisAlignedBox3d> boxes, List<int> signs, List<int> near, List<int> candidates, int i,
            List<(double area, Vector3d p)> pts, DSubmesh3[] subs, Func<int, DMeshAABBTree3> treeOf, Func<int, int, bool> mutual)
        {
            List<int> found = null;
            foreach (int j in near) {
                if (candidates.BinarySearch(j) >= 0 || box_share(pts, boxes[j]) <= 0.5 + 1e-6)       // (the candidates are sorted)
                    continue;
                DMeshAABBTree3 tree = treeOf(j);
                if (mostly_inside(pts, tree) && surfaces_meet(mesh, closed[i], subs[j], tree) && mutual(i, j) == false)
                    (found ?? (found = new List<int>())).Add(j);
            }
            return found ?? new List<int>();
        }

        // for each box, the other boxes that overlap it and for which keep(i, j) holds: a sweep along x. (The pairs are recorded only if kept: for many
        // overlapping shells of the same orientation, which are of no interest, they would be all pairs.)
        internal static List<int>[] overlapping_boxes(List<AxisAlignedBox3d> boxes, Func<int, int, bool> keep)
        {
            int n = boxes.Count;
            var result = new List<int>[n];
            for (int i = 0; i < n; ++i)
                result[i] = new List<int>();
            int[] order = Enumerable.Range(0, n).OrderBy(i => boxes[i].Min.x).ToArray();
            var active = new List<int>();
            foreach (int i in order) {
                active.RemoveAll(j => boxes[j].Max.x < boxes[i].Min.x);
                foreach (int j in active)
                    if (boxes[j].Intersects(boxes[i]) && keep(i, j)) {
                        result[i].Add(j);
                        result[j].Add(i);
                    }
                active.Add(i);
            }
            return result;
        }

        /// <summary> (tests) the number of winding number trees that find_inverted built for enclosing candidates on this thread since it was last reset </summary>
        [ThreadStatic] internal static int ContainerTreesBuilt;

        // the points that stand for the surface of the component tris (up to 256 triangles spread over it, with their areas): each a point inside the component,
        // at the depth of the samples, below the triangle's centroid
        static List<(double area, Vector3d p)> share_points(DMesh3 mesh, int[] tris, bool inverted, double depth)
        {
            int n = Math.Min(256, tris.Length);
            var pts = new List<(double, Vector3d)>(n);
            for (int k = 0; k < n; ++k) {
                Vector3d nrm, c; double area;
                mesh.GetTriInfo(tris[(int)((long)k * tris.Length / n)], out nrm, out area, out c);
                if (!(area > 0) || nrm.IsNormalized == false)
                    continue;
                pts.Add((area, c + (inverted ? depth : -depth) * nrm));
            }
            return pts;
        }

        // as share_points, but at least SpreadPoints of them: each triangle of a coarse mesh is divided into equal parts (the same ones in every order of its corners), with a point beside the centre of each
        internal const int SpreadPoints = 256;
        internal static List<(double area, Vector3d p)> spread_points(DMesh3 mesh, int[] tris, bool inverted, double depth)
        {
            if (tris.Length >= SpreadPoints)
                return share_points(mesh, tris, inverted, depth);
            int n = (int)Math.Ceiling(Math.Sqrt(SpreadPoints / (double)tris.Length));
            var pts = new List<(double, Vector3d)>(tris.Length * n * n);
            foreach (int t in tris) {
                mesh.GetTriInfo(t, out Vector3d nrm, out double area, out _);
                if (!(area > 0) || nrm.IsNormalized == false)
                    continue;
                Index3i tv = mesh.GetTriangle(t);
                Vector3d a = mesh.GetVertex(tv.a), b = mesh.GetVertex(tv.b), c = mesh.GetVertex(tv.c), beside = (inverted ? depth : -depth) * nrm;
                // (in thirds of a part's side: the parts that stand like the triangle, then those between them)
                for (int turned = 0; turned < 2; ++turned)
                    for (int i = 0; i + turned < n; ++i)
                        for (int j = 0; i + j + turned < n; ++j) {
                            int u = 3 * i + 1 + turned, v = 3 * j + 1 + turned;
                            pts.Add((area, (u * a + v * b + (3 * n - u - v) * c) / (3 * n) + beside));
                        }
            }
            return pts;
        }

        // the share (by area) of the points that lie inside the closed component of tree (0 where there are no points)
        static double inside_share(List<(double area, Vector3d p)> pts, DMeshAABBTree3 tree)
        {
            double inside = 0, total = 0;
            foreach (var (area, p) in pts) {
                total += area;
                if (Math.Abs(tree.FastWindingNumber(p)) > 0.5)
                    inside += area;
            }
            return total > 0 ? inside / total : 0;
        }

        // the share of the points that lie in the box (an upper bound of the share inside a component of that box)
        static double box_share(List<(double area, Vector3d p)> pts, AxisAlignedBox3d box)
        {
            double inside = 0, total = 0;
            foreach (var (area, p) in pts) {
                total += area;
                if (box.Contains(p))
                    inside += area;
            }
            return total > 0 ? inside / total : 0;
        }

        // most of the surface of the component inside the closed component of tree: above a half by more than 1e-6. (The margin only covers a tie of the
        // share, as the sum of areas in another frame rounds differently; a share that is nearly a half for another reason is a coin flip as before.)
        static bool mostly_inside(List<(double area, Vector3d p)> pts, DMeshAABBTree3 tree)
        {
            return inside_share(pts, tree) > 0.5 + 1e-6;
        }

        // do the triangles tris of mesh meet (exactly: intersect or touch, beyond the vertices they share) a triangle
        // of the submesh sub (with its tree)?
        static bool surfaces_meet(DMesh3 mesh, int[] tris, DSubmesh3 sub, DMeshAABBTree3 tree)
        {
            DMesh3 other = sub.SubMesh;
            bool found = false;
            Index3i ia = Index3i.Zero;
            Triangle3d A = new Triangle3d();
            AxisAlignedBox3d box = AxisAlignedBox3d.Empty;
            var traversal = new DMeshAABBTree3.TreeTraversal() {
                NextBoxDF = (b, depth) => !found && b.Min.x <= box.Max.x && box.Min.x <= b.Max.x && b.Min.y <= box.Max.y
                    && box.Min.y <= b.Max.y && b.Min.z <= box.Max.z && box.Min.z <= b.Max.z,
                NextTriangleF = (tb) => {
                    if (found) return;
                    Index3i ib = other.GetTriangle(tb);
                    Triangle3d B = new Triangle3d(other.GetVertex(ib.a), other.GetVertex(ib.b), other.GetVertex(ib.c));
                    if (ExactTriangleIntersection.IsDegenerate(ref B)) return;
                    // (the base mesh's vertex ids: a vertex shared by the two components, a bowtie, is shared here)
                    Index3i jb = new Index3i(sub.MapVertexToBaseMesh(ib.a), sub.MapVertexToBaseMesh(ib.b), sub.MapVertexToBaseMesh(ib.c));
                    if (TriangleTriangleFilter.IntersectsBeyondShared(ia, ref A, jb, ref B))
                        found = true;
                }
            };
            foreach (int t in tris) {
                ia = mesh.GetTriangle(t);
                A = new Triangle3d(mesh.GetVertex(ia.a), mesh.GetVertex(ia.b), mesh.GetVertex(ia.c));
                if (ExactTriangleIntersection.IsDegenerate(ref A))
                    continue;
                box = new AxisAlignedBox3d(A.V0); box.Contain(A.V1); box.Contain(A.V2);
                tree.DoTraversal(traversal);
                if (found)
                    return true;
            }
            return false;
        }

        // the closed ones of the given components (triangle ids) that the open components of the mesh enclose together and none of them alone, eg the wall of a hollow
        // in a shell of two halves with a crack between them. The open ones must run outward around it. A tree is built only where the box of a closed one lies in that of all open ones
        internal static List<int> enclosed_by_open_together(DMesh3 mesh, IList<int[]> comps, AxisAlignedBox3d[] boxes)
        {
            var found = new List<int>();
            var isOpen = new bool[comps.Count];
            gParallel.ForRange(comps.Count, (k) => {
                isOpen[k] = Array.Exists(comps[k], t => {
                    Index3i te = mesh.GetTriEdges(t);
                    return mesh.IsBoundaryEdge(te.a) || mesh.IsBoundaryEdge(te.b) || mesh.IsBoundaryEdge(te.c);
                });
            });
            var open = new List<int[]>();
            var all = AxisAlignedBox3d.Empty;
            for (int k = 0; k < comps.Count; ++k)
                if (isOpen[k]) {
                    open.Add(comps[k]);
                    all.Contain(boxes[k]);
                }
            if (open.Count < 2)
                return found;
            var bodies = new OpenBodies(mesh, open);
            Vector3d center = mesh.GetBounds().Center;
            for (int k = 0; k < comps.Count; ++k) {
                if (isOpen[k] || all.Contains(boxes[k]) == false)
                    continue;
                Vector2d volArea = MeshMeasurements.VolumeArea(mesh, comps[k], (vid) => mesh.GetVertex(vid) - center);
                if (volArea.y > 0 && bodies.Enclosing(comps[k], volArea.x, volArea.y, volArea.x < 0).Contains(open.Count))
                    found.Add(k);
            }
            return found;
        }

        // The open components of a mesh as possible enclosing bodies of inside-out closed components (boxes and
        // winding number trees built when first needed, once)
        class OpenBodies
        {
            readonly DMesh3 mesh;
            readonly List<int[]> open;
            AxisAlignedBox3d[] boxes;
            DMeshAABBTree3[] trees;
            DMeshAABBTree3 together;        // (of all open components)

            public OpenBodies(DMesh3 mesh, List<int[]> open) { this.mesh = mesh; this.open = open; }

            // true if an odd number of them enclose the closed inside-out component comp: nearly closed ones (eg a
            // few boundary edges left), |winding number| above 0.75 at most of its interior samples; an open sheet
            // or bowl around it (about 0.5 and below) does not. Only those whose box contains comp's are tested.
            public bool Encloses(int[] comp, double vol, double area, bool inverted = true, double minWinding = 0.75)
            {
                return (Enclosing(comp, vol, area, inverted, minWinding).Count % 2) == 1;
            }

            // those that enclose it, by the same test. Where none does alone, all open ones together count as one more (its index is the number of them): a shell that
            // is cut into pieces, eg two halves with a crack between them, encloses a hollow that no piece of it encloses. Such a hollow must lie in them at every sample, and they must run outward around it (in pieces that run inward a wall that runs inward too is no hollow): loose parts of a file that a small inside-out body reaches out of are no shell around it
            public List<int> Enclosing(int[] comp, double vol, double area, bool inverted = true, double minWinding = 0.75)
            {
                var enclosing = new List<int>();
                if (open.Count == 0)
                    return enclosing;
                if (boxes == null) {
                    boxes = new AxisAlignedBox3d[open.Count];
                    trees = new DMeshAABBTree3[open.Count];
                    for (int j = 0; j < open.Count; ++j) {
                        boxes[j] = AxisAlignedBox3d.Empty;
                        foreach (int t in open[j]) boxes[j].Contain(mesh.GetTriBounds(t));
                    }
                }
                var box = AxisAlignedBox3d.Empty;
                foreach (int t in comp) box.Contain(mesh.GetTriBounds(t));
                List<Vector3d> samples = null;
                for (int j = 0; j < open.Count; ++j) {
                    if (boxes[j].Contains(box) == false)
                        continue;
                    if (samples == null)
                        samples = interior_samples(mesh, comp, inverted, Math.Min(1e-4 * box.DiagonalLength, 0.25 * Math.Abs(vol) / area));
                    if (trees[j] == null)
                        trees[j] = new DMeshAABBTree3(new DSubmesh3(mesh, open[j]).SubMesh, true);
                    int votes = samples.Count(p => Math.Abs(trees[j].FastWindingNumber(p)) > minWinding);
                    if (2 * votes > samples.Count)
                        enclosing.Add(j);
                }
                if (enclosing.Count > 0 || open.Count == 1)
                    return enclosing;
                var all = AxisAlignedBox3d.Empty;
                foreach (AxisAlignedBox3d b in boxes) all.Contain(b);
                if (all.Contains(box) == false)
                    return enclosing;
                // (more of them than for a majority: a part that reaches out by one of its sides only is to be seen)
                samples = interior_samples(mesh, comp, inverted, Math.Min(1e-4 * box.DiagonalLength, 0.25 * Math.Abs(vol) / area), 32);
                if (together == null)
                    together = new DMeshAABBTree3(new DSubmesh3(mesh, open.SelectMany(c => c).ToArray()).SubMesh, true);
                if (samples.Count > 0 && samples.All(p => together.FastWindingNumber(p) > minWinding))
                    enclosing.Add(open.Count);
                return enclosing;
            }
        }

        /// <summary>
        /// Up to 9 points just inside the closed component tris: centroids of well-shaped triangles (the
        /// largest inradius among evenly spread candidates), moved against the outward normal by
        /// min(maxOffset, inradius / 2). The caller limits maxOffset by 1e-4 * diag and by a quarter of
        /// |volume| / area (about t / 8 for a slab of thickness t), so that a point does not leave a thin
        /// component through its opposite side, and all lengths are relative to the component, so the points
        /// do not depend on the unit. inverted: the component has negative volume, its normals point inwards.
        /// If no candidate is a proper triangle, the plain centroids are returned.
        /// </summary>
        internal static List<Vector3d> interior_samples(DMesh3 mesh, int[] tris, bool inverted, double maxOffset, int nSamples = 9)
        {
            int nCandidates = 4 * nSamples;
            int n = Math.Min(nCandidates, tris.Length);
            var cands = new List<(double r, Vector3d c, Vector3d nrm)>(n);
            Vector3d va = Vector3d.Zero, vb = Vector3d.Zero, vc = Vector3d.Zero;
            for (int k = 0; k < n; ++k) {
                int tid = tris[(int)((long)k * tris.Length / n)];
                mesh.GetTriVertices(tid, ref va, ref vb, ref vc);
                Vector3d nrm = (vb - va).Cross(vc - va);
                double area2 = nrm.Length;
                double perim = va.Distance(vb) + vb.Distance(vc) + vc.Distance(va);
                if (!(area2 > 0) || !(perim > 0)) continue;
                cands.Add((area2 / perim, (va + vb + vc) / 3, nrm / area2));    // inradius = 2 area / perimeter
            }
            var result = new List<Vector3d>(nSamples);
            if (cands.Count == 0) {
                for (int k = 0; k < Math.Min(nSamples, tris.Length); ++k)
                    result.Add(mesh.GetTriCentroid(tris[(int)((long)k * tris.Length / Math.Min(nSamples, tris.Length))]));
                return result;
            }
            foreach (var cand in cands.OrderByDescending(x => x.r).Take(nSamples)) {
                double h = Math.Min(maxOffset, 0.5 * cand.r);
                result.Add(cand.c + (inverted ? h : -h) * cand.nrm);
            }
            return result;
        }

        // for each box, the other boxes that contain it: a sweep along x, in which a box can only be contained in
        // boxes that start at or before it and do not end before it starts
        internal static List<int>[] enclosing_boxes(List<AxisAlignedBox3d> boxes)
        {
            int n = boxes.Count;
            var result = new List<int>[n];
            int[] order = Enumerable.Range(0, n).OrderBy(i => boxes[i].Min.x).ToArray();
            var active = new List<int>();
            int next = 0;
            foreach (int i in order) {
                double x = boxes[i].Min.x;
                while (next < n && boxes[order[next]].Min.x <= x)
                    active.Add(order[next++]);
                active.RemoveAll(j => boxes[j].Max.x < x);
                result[i] = new List<int>();
                foreach (int j in active)
                    if (j != i && boxes[j].Contains(boxes[i]))
                        result[i].Add(j);
            }
            for (int i = 0; i < n; ++i)
                result[i].Sort();
            return result;
        }

        static int fix_inverted_components(DMesh3 mesh, InvertedComponentsCache cache)
        {
            var inverted = OrientationFlips(mesh, cache);
            foreach (var c in inverted)
                foreach (int tid in c)
                    mesh.ReverseTriOrientation(tid);
            return inverted.Count;
        }
    }
}
