using System;
using System.Collections.Generic;
using System.Collections;
using System.Diagnostics;

namespace g3 {
	public partial class Remesher
    {
        // PreventSelfIntersections: the current triangles by grid cell, valid while mesh.Timestamp == gridTimestamp
        TriangleHashGrid triangleGrid;
        int gridTimestamp = -1;
        double gridMeanEdge;
        // the last edge operation that was tested lies outside the guard region: nothing to test and no triangle of it in the grid
        bool operationOutsideRegion;
        /// <summary> (internal) false: a collapse or flip can jump over a separate part of the mesh, as before issue 3708 (tests, benchmarks) </summary>
        internal bool PreventPartJumps = true;

        /// <summary> (tests, benchmarks) collapses and flips refused because they would have jumped over a separate part, summed over all passes </summary>
        internal long PartJumpsRefused;

        /// <summary> (tests, benchmarks) moves of smoothing and projection taken back because the surface moved past a separate part with them </summary>
        internal long PartMovesReverted;

        // the separate parts of the mesh, kept with the grid; null: at most one, or the check is off
        PartSides parts;

        /// <summary> (tests) "" if the parts and their probes follow the mesh, else the first difference </summary>
        internal string PartProbeDifference()
        {
            return parts == null || gridTimestamp != mesh.Timestamp ? "no parts" : parts.Difference();
        }

        readonly HashSet<int> gridChangedTris = new HashSet<int>();
        readonly List<Index3i> gridNewIds = new List<Index3i>();
        readonly List<Triangle3d> gridNewTris = new List<Triangle3d>();

        /// <summary> PreventSelfIntersections: (re)build the triangle grid if the mesh changed since it was updated </summary>
        protected void ensure_triangle_grid()
        {
            if (triangleGrid != null && gridTimestamp == mesh.Timestamp)
                return;
            // cells of about the target edge length (the triangles the remesher creates), but not below the mean edge
            // of the mesh and not above twice it (relative values only: scale invariant). A cell far above the
            // triangles holds hundreds of them that every query visits (a thin tube with a wall-thickness sizing
            // field, target 0.8 but edges of 0.05: 3.6 s to 2.1 s); the queries' answers do not depend on the cell
            // size, and a triangle larger than 16 cells goes to a coarser level of the grid.
            // (within a pass of CheckedPasses the mean edge of its first grid is kept)
            if (inCheckedPass == false || !(gridMeanEdge > 0)) {
                double sum = 0; int n = 0;
                foreach (int eid in mesh.EdgeIndices()) {
                    Index2i ev = mesh.GetEdgeV(eid);
                    sum += mesh.GetVertex(ev.a).Distance(mesh.GetVertex(ev.b)); n++;
                }
                gridMeanEdge = sum / Math.Max(1, n);
            }
            double mean = gridMeanEdge;
            double cell = Math.Max(mean, Math.Min(MaxEdgeLength, 2 * mean));
            if (!(cell > 0) || double.IsInfinity(cell))
                cell = Math.Max(mesh.CachedBounds.MaxDim, double.Epsilon);
            triangleGrid = new TriangleHashGrid(mesh.CachedBounds.Min, cell);
            triangleGrid.Reserve(mesh.MaxTriangleID);
            foreach (int tid in mesh.TriangleIndices())
                add_to_grid(tid);
            // (a checked pass compares at its end which parts lie inside which)
            parts = PreventPartJumps && inCheckedPass == false ? PartSides.Of(mesh) : null;
            gridTimestamp = mesh.Timestamp;
        }

        // (with a guard region the grid holds only the triangles that meet it)
        void add_to_grid(int tid)
        {
            AxisAlignedBox3d box = triangle_box(tid);
            if (guardRegion == null || guardRegion.Meets(box))
                triangleGrid.Insert(tid, box);
        }

        AxisAlignedBox3d triangle_box(int tid)
        {
            Vector3d p0 = Vector3d.Zero, p1 = Vector3d.Zero, p2 = Vector3d.Zero;
            mesh.GetTriVertices(tid, ref p0, ref p1, ref p2);
            var box = new AxisAlignedBox3d(p0); box.Contain(p1); box.Contain(p2);
            return box;
        }

        // re-insert the triangles (their boxes changed), and the grid is up to date again
        void update_triangle_grid(int t0, int t1 = DMesh3.InvalidID)
        {
            if (operationOutsideRegion) {
                gridTimestamp = mesh.Timestamp;
                return;
            }
            foreach (int tid in new[] { t0, t1 }) {
                if (tid == DMesh3.InvalidID) continue;
                triangleGrid.Remove(tid);
                if (mesh.IsTriangle(tid)) {
                    add_to_grid(tid);
                    parts?.AfterChange(tid);
                }
            }
            gridTimestamp = mesh.Timestamp;
        }

        void update_triangle_grid_around(int vID)
        {
            foreach (int tid in mesh.VtxTrianglesFast(vID)) {
                triangleGrid.Remove(tid);
                add_to_grid(tid);
            }
            parts?.AfterChangeAround(vID);
            gridTimestamp = mesh.Timestamp;
        }

        // after a collapse to vKeep: the triangles of the old one-rings (in gridChangedTris) are gone or changed
        void update_triangle_grid_after_collapse(int vKeep, int removed0, int removed1)
        {
            parts?.AfterCollapse(vKeep, removed0, removed1);
            if (operationOutsideRegion) {
                gridTimestamp = mesh.Timestamp;
                return;
            }
            foreach (int tid in gridChangedTris)
                triangleGrid.Remove(tid);
            update_triangle_grid_around(vKeep);
        }

        /// <summary>
        /// (GuardedRemesh region rerun) not null: PreventSelfIntersections looks for a crossing with the other triangles of the mesh only where the
        /// bounds of the new or moved triangle meet one of these boxes. New triangles of one operation are still tested against each other. The result
        /// is then not guaranteed free of self-intersections: the caller checks it.
        /// </summary>
        internal List<AxisAlignedBox3d> GuardBoxes;

        bool outside_guard(AxisAlignedBox3d box)
        {
            return (GuardBoxes != null && !meets_guard_boxes(box)) || (guardRegion != null && !guardRegion.Meets(box));
        }

        bool meets_guard_boxes(AxisAlignedBox3d box)
        {
            foreach (AxisAlignedBox3d g in GuardBoxes)
                if (box.Min.x <= g.Max.x && box.Max.x >= g.Min.x && box.Min.y <= g.Max.y && box.Max.y >= g.Min.y
                    && box.Min.z <= g.Max.z && box.Max.z >= g.Min.z)
                    return true;
            return false;
        }

        // triangle A (vertex ids ia) intersects a triangle of the grid that is not in exclude (beyond shared vertices
        // or edges). Calls hit for each one if given, else stops at the first; skips the triangles for which skip is true
        bool intersects_grid(Index3i ia, ref Triangle3d A, HashSet<int> exclude, Action<int> hit = null, Func<int, bool> skip = null)
        {
            AxisAlignedBox3d box = new AxisAlignedBox3d(A.V0); box.Contain(A.V1); box.Contain(A.V2);
            if (outside_guard(box))
                return false;
            bool found = false;
            Triangle3d tri = A;
            triangleGrid.Query(box, (tc) => {
                // (Query compares closed boxes; AxisAlignedBox3d.Intersects is open and misses the flat boxes of
                // coplanar triangles on an axis plane)
                if ((found && hit == null) || (exclude != null && exclude.Contains(tc)) || mesh.IsTriangle(tc) == false)
                    return;
                if (skip != null && skip(tc))
                    return;
                Index3i ic = mesh.GetTriangle(tc);
                Triangle3d C = new Triangle3d(mesh.GetVertex(ic.a), mesh.GetVertex(ic.b), mesh.GetVertex(ic.c));
                if (ExactTriangleIntersection.IsDegenerate(ref C))
                    return;
                if (pair_intersects(ia, ref tri, ic, ref C)) {
                    found = true;
                    hit?.Invoke(tc);
                }
            });
            return found;
        }

        // ExactTriangleIntersection.IntersectsBeyondShared (the same answer). First TriangleTriangleFilter (with the plane
        // sides of neighbours in Orient3d's filter, BeyondSharedNeighbours, which decide most neighbours on curved surfaces), which decides
        // the pairs a projection onto an axis plane settles (nearly coplanar neighbours, triangles in one axis plane)
        // with Orient2d alone; then an exact shortcut for the common case of neighbours that share one vertex s: if the
        // other two corners of one triangle lie strictly on the same side of the other's plane, it meets that plane only
        // at s, so the pair meets only at s
        internal static bool pair_intersects(Index3i ia, ref Triangle3d A, Index3i ib, ref Triangle3d B)
        {
            // (neighbours on a curved surface: the plane sides in Orient3d's filter decide most of them first)
            int filtered = TriangleTriangleFilter.BeyondSharedNeighbours(ia, ref A, ib, ref B);
            if (filtered != TriangleTriangleFilter.Undecided)
                return filtered == TriangleTriangleFilter.Intersecting;
            int nShared = 0, sa = -1, sb = -1;
            for (int i = 0; i < 3; ++i)
                for (int j = 0; j < 3; ++j)
                    if (ia[i] == ib[j]) { nShared++; sa = i; sb = j; }
            if (nShared == 1) {
                if (beyond_plane(ref A, sa, B[(sb + 1) % 3], B[(sb + 2) % 3]) || beyond_plane(ref B, sb, A[(sa + 1) % 3], A[(sa + 2) % 3]))
                    return false;
            }
            return ExactTriangleIntersection.IntersectsBeyondShared(ia, ref A, ib, ref B);
        }

        // u and w strictly on the same side of the plane of T (s: the index of the shared corner, the plane's origin)
        static bool beyond_plane(ref Triangle3d T, int s, Vector3d u, Vector3d w)
        {
            Vector3d o = T[s], p = T[(s + 1) % 3], q = T[(s + 2) % 3];
            int su = ExactPredicates.Orient3d(o, p, q, u);
            if (su == 0)
                return false;
            int sw = ExactPredicates.Orient3d(o, p, q, w);
            return su * sw > 0;
        }

        // the new triangles (gridNewIds, gridNewTris) intersect each other or a triangle outside gridChangedTris
        bool new_triangles_intersect()
        {
            int n = gridNewTris.Count;
            for (int i = 0; i < n; ++i) {
                Triangle3d A = gridNewTris[i];
                for (int j = i + 1; j < n; ++j) {
                    Triangle3d B = gridNewTris[j];
                    GuardWork++;        // (the edge operations are serial: the count is deterministic)
                    if (pair_intersects(gridNewIds[i], ref A, gridNewIds[j], ref B))
                        return true;
                }
            }
            // against the rest: one grid query with the union of the new triangles' boxes, then for each candidate the new triangles whose
            // box it overlaps (as Reducer.collapse_creates_intersection): the pairs of a query per new triangle, but the cells are visited once
            if (newBoxes.Length < n) {
                newBoxes = new AxisAlignedBox3d[2 * n];
                newEdges = new TriangleTriangleFilter.ProjectedEdges[2 * n];
            }
            AxisAlignedBox3d union = AxisAlignedBox3d.Empty;
            newCount = 0;
            for (int i = 0; i < n; ++i) {
                Triangle3d A = gridNewTris[i];
                AxisAlignedBox3d box = new AxisAlignedBox3d(A.V0); box.Contain(A.V1); box.Contain(A.V2);
                if (outside_guard(box))
                    continue;
                int q = newCount++;
                gridNewTris[q] = A; gridNewIds[q] = gridNewIds[i];
                newBoxes[q] = box;
                newEdges[q] = TriangleTriangleFilter.ProjectedEdges.Of(ref A);
                union.Contain(box);
            }
            if (newCount == 0)
                return false;
            newHit = false;
            if (newCandidate == null) newCandidate = new_candidate;
            triangleGrid.Query(union, newCandidate);
            newRingBox = union;
            return newHit;
        }

        // new_triangles_intersect: the new triangles to test against the grid (gridNewTris, gridNewIds up to newCount), their boxes and projections
        AxisAlignedBox3d[] newBoxes = new AxisAlignedBox3d[0];
        TriangleTriangleFilter.ProjectedEdges[] newEdges = new TriangleTriangleFilter.ProjectedEdges[0];
        int newCount;
        // the box of all triangles around the kept vertex after the last collapse that was tested and not refused (PartSides), if none of them was skipped
        AxisAlignedBox3d newRingBox;
        bool newRingBoxValid;
        bool newHit;
        Action<int> newCandidate;

        // a candidate of the grid query of new_triangles_intersect
        void new_candidate(int tc)
        {
            if (newHit || gridChangedTris.Contains(tc) || mesh.IsTriangle(tc) == false)
                return;
            Index3i ic = Index3i.Zero;
            Triangle3d C = new Triangle3d();
            bool have = false;
            for (int i = 0; i < newCount; ++i) {
                // (closed boxes, as Query compares them)
                if (triangleGrid.QueryMatches(tc, ref newBoxes[i]) == false)
                    continue;
                if (have == false) {
                    ic = mesh.GetTriangle(tc);
                    C = new Triangle3d(mesh.GetVertex(ic.a), mesh.GetVertex(ic.b), mesh.GetVertex(ic.c));
                    if (ExactTriangleIntersection.IsDegenerate(ref C))
                        return;
                    have = true;
                }
                GuardWork++;
                Index3i ia = gridNewIds[i];
                if (ia.a != ic.a && ia.a != ic.b && ia.a != ic.c && ia.b != ic.a && ia.b != ic.b && ia.b != ic.c
                    && ia.c != ic.a && ia.c != ic.b && ia.c != ic.c && newEdges[i].Separates(ref C))
                    continue;
                Triangle3d A = gridNewTris[i];
                if (pair_intersects(ia, ref A, ic, ref C)) { newHit = true; return; }
            }
        }

        void add_new_triangle(Index3i ids, Vector3d p0, Vector3d p1, Vector3d p2)
        {
            var tri = new Triangle3d(p0, p1, p2);
            if (ExactTriangleIntersection.IsDegenerate(ref tri))
                return;         // touches nothing beyond its edges (skipped by the metric too)
            gridNewIds.Add(ids); gridNewTris.Add(tri);
        }

        /// <summary>
        /// PreventSelfIntersections: the triangles around a and b after collapsing edge [a,b] to vKeep at newPos
        /// intersect each other or a triangle outside the two one-rings
        /// </summary>
        protected bool collapse_creates_intersection(int a, int b, int vKeep, Vector3d newPos)
        {
            newRingBoxValid = false;
            if (guardRegion != null) {
                AxisAlignedBox3d rings = new AxisAlignedBox3d(newPos);
                rings.Contain(mesh.GetVertex(a)); rings.Contain(mesh.GetVertex(b));
                foreach (int eid in mesh.VtxEdgesFast(a)) rings.Contain(mesh.GetVertex(mesh.GetEdgeV(eid).a == a ? mesh.GetEdgeV(eid).b : mesh.GetEdgeV(eid).a));
                foreach (int eid in mesh.VtxEdgesFast(b)) rings.Contain(mesh.GetVertex(mesh.GetEdgeV(eid).a == b ? mesh.GetEdgeV(eid).b : mesh.GetEdgeV(eid).a));
                if (operationOutsideRegion = guardRegion.Meets(rings) == false)
                    return false;
            }
            gridChangedTris.Clear(); gridNewIds.Clear(); gridNewTris.Clear();
            foreach (int tid in mesh.VtxTrianglesFast(a)) gridChangedTris.Add(tid);
            foreach (int tid in mesh.VtxTrianglesFast(b)) gridChangedTris.Add(tid);
            int kept = 0;
            foreach (int tid in gridChangedTris) {
                Index3i t = mesh.GetTriangle(tid);
                bool hasA = t.a == a || t.b == a || t.c == a, hasB = t.a == b || t.b == b || t.c == b;
                if (hasA && hasB)
                    continue;       // removed by the collapse
                kept++;
                Index3i nt = t;
                for (int k = 0; k < 3; ++k)
                    if (nt[k] == a || nt[k] == b) nt[k] = vKeep;
                add_new_triangle(nt, nt.a == vKeep ? newPos : mesh.GetVertex(nt.a), nt.b == vKeep ? newPos : mesh.GetVertex(nt.b),
                    nt.c == vKeep ? newPos : mesh.GetVertex(nt.c));
            }
            if (new_triangles_intersect())
                return true;
            newRingBoxValid = kept > 0 && newCount == kept;
            return false;
        }

        /// <summary>
        /// PreventSelfIntersections: the triangles [c,d,b] and [d,c,a] after flipping edge [a,b] (triangles t0, t1)
        /// intersect each other or another triangle
        /// </summary>
        protected bool flip_creates_intersection(int a, int b, int c, int d, int t0, int t1)
        {
            if (outside_region(a, b, c, d))
                return false;
            gridChangedTris.Clear(); gridNewIds.Clear(); gridNewTris.Clear();
            gridChangedTris.Add(t0); gridChangedTris.Add(t1);
            add_new_triangle(new Index3i(c, d, b), mesh.GetVertex(c), mesh.GetVertex(d), mesh.GetVertex(b));
            add_new_triangle(new Index3i(d, c, a), mesh.GetVertex(d), mesh.GetVertex(c), mesh.GetVertex(a));
            return new_triangles_intersect();
        }

        // sets operationOutsideRegion for an operation on the triangles of these vertices (d can be invalid)
        bool outside_region(int a, int b, int c, int d)
        {
            if (guardRegion == null)
                return operationOutsideRegion = false;
            AxisAlignedBox3d box = new AxisAlignedBox3d(mesh.GetVertex(a));
            box.Contain(mesh.GetVertex(b)); box.Contain(mesh.GetVertex(c));
            if (d != DMesh3.InvalidID) box.Contain(mesh.GetVertex(d));
            return operationOutsideRegion = guardRegion.Meets(box) == false;
        }

        bool split_creates_intersection_counted(int a, int b, int c, int d, int t0, int t1)
        {
            if (split_creates_intersection(a, b, c, d, t0, t1) == false)
                return false;
            SelfIntersectionsRejected++;
            return true;
        }

        /// <summary>
        /// PreventSelfIntersections: the triangles after splitting edge [a,b] (triangles t0, t1, opposite vertices c,
        /// d; d invalid at the boundary) at its midpoint intersect each other or another triangle. They lie in the
        /// old ones, but a triangle that touched an old one only at a or b (allowed: a shared vertex) can meet a new
        /// one elsewhere (eg one folded onto the edge near a), and the rounded midpoint is not exactly on the edge.
        /// </summary>
        protected bool split_creates_intersection(int a, int b, int c, int d, int t0, int t1)
        {
            if (outside_region(a, b, c, d))
                return false;
            gridChangedTris.Clear(); gridNewIds.Clear(); gridNewTris.Clear();
            gridChangedTris.Add(t0);
            if (t1 != DMesh3.InvalidID) gridChangedTris.Add(t1);
            Vector3d vA = mesh.GetVertex(a), vB = mesh.GetVertex(b), vC = mesh.GetVertex(c);
            Vector3d vM = Vector3d.Lerp(vA, vB, 0.5);      // as DMesh3.SplitEdge
            const int m = -2;       // the new vertex: an id no triangle has
            add_new_triangle(new Index3i(a, m, c), vA, vM, vC);
            add_new_triangle(new Index3i(m, b, c), vM, vB, vC);
            if (d != DMesh3.InvalidID) {
                Vector3d vD = mesh.GetVertex(d);
                add_new_triangle(new Index3i(b, m, d), vB, vM, vD);
                add_new_triangle(new Index3i(m, a, d), vM, vA, vD);
            }
            return new_triangles_intersect();
        }

        // PreventSelfIntersections: after a split, vNew (created at vMid) may have been projected onto its constraint
        // target; it goes back to vMid if its triangles then intersect another one
        void check_split_vertex(int vNew, Vector3d vMid)
        {
            update_triangle_grid_around(vNew);
            if (mesh.GetVertex(vNew) == vMid)
                return;     // the new triangles lie in the old ones
            gridChangedTris.Clear(); gridNewIds.Clear(); gridNewTris.Clear();
            foreach (int tid in mesh.VtxTrianglesFast(vNew)) {
                gridChangedTris.Add(tid);
                Index3i t = mesh.GetTriangle(tid);
                add_new_triangle(t, mesh.GetVertex(t.a), mesh.GetVertex(t.b), mesh.GetVertex(t.c));
            }
            if (new_triangles_intersect()) {
                SelfIntersectionsRejected++;
                mesh.SetVertex(vNew, vMid);
                update_triangle_grid_around(vNew);
            }
        }

        // PreventSelfIntersections, buffered passes: apply the moves (vModifiedV, vBufferV), then revert the moves of
        // both triangles of every intersecting pair with a moved vertex until there is none. The first round (all
        // triangles at a moved vertex) runs in parallel over an AABB tree, the later ones (around the reverted
        // vertices) over the grid; each round collects a set of vertices to revert, so the result does not depend on
        // the order or the thread timing. The grid is up to date afterwards.
        void apply_moves_without_intersections(bool bParallel)
        {
            int NV = mesh.MaxVertexID;
            // the positions before the moves (of every vertex), and the vertices that move
            var oldPos = new Vector3d[NV];
            var movedV = new List<int>();
            Vector3d longest = Vector3d.Zero;
            for (int vid = 0; vid < NV; ++vid) {
                if (mesh.IsVertex(vid) == false)
                    continue;
                oldPos[vid] = mesh.GetVertex(vid);
                if (vModifiedV[vid]) {
                    movedV.Add(vid);
                    for (int k = 0; k < 3; ++k)
                        longest[k] = Math.Max(longest[k], Math.Abs(vBufferV[vid][k] - oldPos[vid][k]));
                    mesh.SetVertex(vid, vBufferV[vid]);
                }
            }
            if (movedV.Count == 0)
                return;
            triangleGrid = null;
            var dirty = new IdBitSet(mesh.MaxTriangleID);
            if (guardRegion == null) {
                foreach (int vid in movedV)
                    foreach (int tid in mesh.VtxTrianglesFast(vid))
                        dirty.Add(tid);
            }
            var revert = new IdBitSet(mesh.MaxVertexID);
            // no crossing is left: take back the moves that carried the surface past a separate part (issue #3730), and look for crossings again
            bool parts_passed()
            {
                if (parts == null)
                    return false;
                revert.Clear();
                if (parts.FindPassed(oldPos, is_moved, longest, triangleGrid, vid => revert.Add(vid)) == 0)
                    return false;
                foreach (int vid in revert) {
                    vModifiedV[vid] = false;
                    mesh.SetVertex(vid, oldPos[vid]);
                    PartMovesReverted++;
                    OnVertexMoveRejected(vid);
                }
                foreach (int vid in revert) {
                    update_triangle_grid_around(vid);
                    foreach (int tid in mesh.VtxTrianglesFast(vid))
                        dirty.Add(tid);
                }
                return true;
            }
            bool is_moved(int vid) { return vModifiedV[vid]; }
            void revert_moved_of(int tid) {
                Index3i t = mesh.GetTriangle(tid);
                if (is_moved(t.a)) revert.Add(t.a);
                if (is_moved(t.b)) revert.Add(t.b);
                if (is_moved(t.c)) revert.Add(t.c);
            }
            if (guardRegion != null) {
                // only the triangles in the region: few, so the rounds over the grid below do all of them
                foreach (int tid in mesh.TriangleIndices()) {
                    Index3i t = mesh.GetTriangle(tid);
                    if ((vModifiedV[t.a] || vModifiedV[t.b] || vModifiedV[t.c]) && guardRegion.Meets(triangle_box(tid)))
                        dirty.Add(tid);
                }
            } else {
                first_round_reverts(dirty, revert, bParallel);
                dirty.Clear();
            }
            foreach (int vid in revert) {
                vModifiedV[vid] = false;
                mesh.SetVertex(vid, oldPos[vid]);
                SelfIntersectionsRejected++;
                OnVertexMoveRejected(vid);
            }
            ensure_triangle_grid();     // after the first reverts: the later rounds use it
            foreach (int vid in revert)
                foreach (int tid in mesh.VtxTrianglesFast(vid))
                    dirty.Add(tid);
            while (dirty.Count > 0 || parts_passed()) {
                revert.Clear();
                foreach (int tid in dirty) {
                    if (mesh.IsTriangle(tid) == false)
                        continue;
                    Index3i t = mesh.GetTriangle(tid);
                    Triangle3d A = new Triangle3d(mesh.GetVertex(t.a), mesh.GetVertex(t.b), mesh.GetVertex(t.c));
                    bool aMoved = is_moved(t.a) || is_moved(t.b) || is_moved(t.c);
                    int self = tid;
                    // MaxDeviation: the band, checked by revert_band_leaving_moves on the moves before these reverts (before
                    // the degenerate skip: a degenerate triangle can still leave the band)
                    if (aMoved && MaxDeviation > 0 && leaves_band_now(tid)) {
                        revert_moved_of(self);
                        continue;
                    }
                    if (ExactTriangleIntersection.IsDegenerate(ref A))
                        continue;
                    // PreventNormalFlips / MinTriangleQuality: revert_flipping_moves checked all moves together; with some of
                    // them reverted the mix around a reverted vertex was not checked (a triangle with one move kept and one reverted)
                    if (aMoved && (PreventNormalFlips || MinTriangleQuality > 0) && flipped_against_before(tid, oldPos)) {
                        revert_moved_of(self);
                        continue;
                    }
                    // a pair of two dirty triangles is tested once, from the lower id (the positions do not change
                    // within the round)
                    intersects_grid(t, ref A, null, (tc) => {
                        if (tc == self)
                            return;
                        Index3i u = mesh.GetTriangle(tc);
                        bool uMoved = is_moved(u.a) || is_moved(u.b) || is_moved(u.c);
                        if (aMoved == false && uMoved == false)
                            return;     // both as before the pass
                        revert_moved_of(self);
                        revert_moved_of(tc);
                    }, (tc) => tc < self && dirty.Contains(tc));
                }
                dirty.Clear();
                foreach (int vid in revert) {
                    vModifiedV[vid] = false;
                    mesh.SetVertex(vid, oldPos[vid]);
                    SelfIntersectionsRejected++;
                    OnVertexMoveRejected(vid);
                }
                foreach (int vid in revert) {
                    update_triangle_grid_around(vid);
                    foreach (int tid in mesh.VtxTrianglesFast(vid))
                        dirty.Add(tid);
                }
            }
            gridTimestamp = mesh.Timestamp;
        }

        // apply_moves_without_intersections with MinTriangleQuality: triangle tid (some vertex still moved) faces against
        // its orientation before the pass (positions in before for the moved vertices), as revert_flipping_moves
        // decides it: a triangle that was not flat must not flip, a flat one that is no longer flat must face the way its
        // (not flat) neighbours did
        bool flipped_against_before(int tid, Vector3d[] before)
        {
            Vector3d pos_before(int v) => before[v];
            Index3i t = mesh.GetTriangle(tid);
            Vector3d a = pos_before(t.a), b = pos_before(t.b), c = pos_before(t.c);
            Vector3d na = mesh.GetVertex(t.a), nb = mesh.GetVertex(t.b), nc = mesh.GetVertex(t.c);
            Vector3d n0 = (b - a).Cross(c - a);
            if (TriangleQuality(ref a, ref b, ref c) < DegenerateFlipQuality) {
                if (TriangleQuality(ref na, ref nb, ref nc) < DegenerateFlipQuality)
                    return false;
                n0 = Vector3d.Zero;
                Index3i nbrs = mesh.GetTriNeighbourTris(tid);
                for (int k = 0; k < 3; ++k) {
                    if (nbrs[k] == DMesh3.InvalidID) continue;
                    Index3i u = mesh.GetTriangle(nbrs[k]);
                    Vector3d p = pos_before(u.a), q = pos_before(u.b), r = pos_before(u.c);
                    if (TriangleQuality(ref p, ref q, ref r) >= DegenerateFlipQuality)
                        n0 += (q - p).Cross(r - p);
                }
            }
            return !((nb - na).Cross(nc - na).Dot(n0) > 0);
        }

        // the first round of apply_moves_without_intersections: the moved vertices of both triangles of every
        // intersecting pair of a triangle in dirty with any other one, where one of the two has a moved vertex
        void first_round_reverts(IdBitSet dirty, IdBitSet revert, bool bParallel)
        {
            var tree = new DMeshAABBTree3(mesh, true);
            int[] tris = dirty.ToArray();
            bool[] isDirty = new bool[mesh.MaxTriangleID];
            foreach (int tid in tris)
                isDirty[tid] = true;
            bool moved(Index3i t) { return vModifiedV[t.a] || vModifiedV[t.b] || vModifiedV[t.c]; }
            var hits = new List<int>[tris.Length];
            Action<int> test = (k) => {
                int ta = tris[k];
                if (mesh.IsTriangle(ta) == false)
                    return;
                Index3i ia = mesh.GetTriangle(ta);
                Triangle3d A = new Triangle3d(mesh.GetVertex(ia.a), mesh.GetVertex(ia.b), mesh.GetVertex(ia.c));
                if (ExactTriangleIntersection.IsDegenerate(ref A))
                    return;
                bool aMoved = moved(ia);
                AxisAlignedBox3d box = new AxisAlignedBox3d(A.V0); box.Contain(A.V1); box.Contain(A.V2);
                List<int> local = null;
                tree.DoTraversal(new DMeshAABBTree3.TreeTraversal() {
                    // closed boxes (AxisAlignedBox3d.Intersects is open: flat boxes of axis-plane triangles)
                    NextBoxDF = (b, depth) => !(b.Max.x < box.Min.x || b.Min.x > box.Max.x || b.Max.y < box.Min.y || b.Min.y > box.Max.y
                        || b.Max.z < box.Min.z || b.Min.z > box.Max.z),
                    NextTriangleF = (tb) => {
                        if (tb == ta || (tb < ta && isDirty[tb]))
                            return;         // a pair of two dirty triangles once, from the lower id
                        Index3i ib = mesh.GetTriangle(tb);
                        if (aMoved == false && moved(ib) == false)
                            return;         // both as before the pass
                        Triangle3d B = new Triangle3d(mesh.GetVertex(ib.a), mesh.GetVertex(ib.b), mesh.GetVertex(ib.c));
                        if (ExactTriangleIntersection.IsDegenerate(ref B))
                            return;
                        if (pair_intersects(ia, ref A, ib, ref B)) {
                            if (local == null) local = new List<int>();
                            local.Add(tb);
                        }
                    }
                });
                hits[k] = local;
            };
            if (bParallel)
                gParallel.ForEach(Interval1i.Range(tris.Length), test);
            else
                for (int k = 0; k < tris.Length; ++k) test(k);
            void revert_moved(int tid) {
                Index3i t = mesh.GetTriangle(tid);
                if (vModifiedV[t.a]) revert.Add(t.a);
                if (vModifiedV[t.b]) revert.Add(t.b);
                if (vModifiedV[t.c]) revert.Add(t.c);
            }
            for (int k = 0; k < tris.Length; ++k) {
                if (hits[k] == null)
                    continue;
                revert_moved(tris[k]);
                foreach (int tb in hits[k])
                    revert_moved(tb);
            }
        }
    }
}
