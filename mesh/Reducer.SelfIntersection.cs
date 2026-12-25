using System;
using System.Collections.Generic;
using System.Diagnostics;

namespace g3
{
	public partial class Reducer
	{
        // the triangles around a and b after collapsing to vKeep at newPos: does one of them intersect a
        // triangle outside the two one-rings (or another new triangle beyond their shared vertex)?
        /// <summary>
        /// (tests) false: PreventSelfIntersections queries the grid once per new triangle (the reference) instead of
        /// once per collapse with the union of their boxes; the same answers
        /// </summary>
        internal bool SelfIntersectionUnionQuery = true;

        protected bool collapse_creates_intersection(int a, int b, int vKeep, Vector3d newPos)
        {
            return collapse_creates_intersection(a, b, vKeep, newPos, -1, -1, -1);
        }

        // (a2, b2, vKeep2 >= 0, PairCoincidentVertices: the twin edge collapses at the same time, to the same position; its new
        // triangles are checked as well, and a triangle's vertices of one position are one vertex)
        bool collapse_creates_intersection(int a, int b, int vKeep, Vector3d newPos, int a2, int b2, int vKeep2)
        {
            if (SelfIntersectionUnionQuery == false && a2 < 0)
                return collapse_creates_intersection_per_triangle(a, b, vKeep, newPos);
            gridRingTris.Clear();
            if (ringMark.Length < mesh.MaxTriangleID) { ringMark = new int[mesh.MaxTriangleID]; ringGen = 0; }
            ++ringGen;
            foreach (int tid in mesh.VtxTrianglesFast(a)) { gridRingTris.Add(tid); ringMark[tid] = ringGen; }
            foreach (int tid in mesh.VtxTrianglesFast(b)) { gridRingTris.Add(tid); ringMark[tid] = ringGen; }
            if (a2 >= 0) {
                foreach (int tid in mesh.VtxTrianglesFast(a2)) { gridRingTris.Add(tid); ringMark[tid] = ringGen; }
                foreach (int tid in mesh.VtxTrianglesFast(b2)) { gridRingTris.Add(tid); ringMark[tid] = ringGen; }
            }
            // (the lists and the query's callback are kept between collapses: this runs for every collapse)
            List<Index3i> newIds = siNewIds;
            List<Triangle3d> newTris = siNewTris;
            newIds.Clear(); newTris.Clear();
            bool allNew = true;
            foreach (int tid in gridRingTris) {
                Index3i t = mesh.GetTriangle(tid);
                bool hasA = t.a == a || t.b == a || t.c == a, hasB = t.a == b || t.b == b || t.c == b;
                if (hasA && hasB) continue;     // removed by the collapse
                if (a2 >= 0 && (t.a == a2 || t.b == a2 || t.c == a2) && (t.a == b2 || t.b == b2 || t.c == b2)) continue;
                Index3i nt = t;
                for (int k = 0; k < 3; ++k)
                    if (nt[k] == a || nt[k] == b) nt[k] = vKeep;
                    else if (a2 >= 0 && (nt[k] == a2 || nt[k] == b2)) nt[k] = vKeep2;
                Triangle3d tri = new Triangle3d(
                    nt.a == vKeep || nt.a == vKeep2 ? newPos : mesh.GetVertex(nt.a), nt.b == vKeep || nt.b == vKeep2 ? newPos : mesh.GetVertex(nt.b), nt.c == vKeep || nt.c == vKeep2 ? newPos : mesh.GetVertex(nt.c));
                if (is_finite(ref tri) == false || ExactTriangleIntersection.IsDegenerate(ref tri)) { allNew = false; continue; }
                newIds.Add(pair_ids(nt)); newTris.Add(tri);
            }
            if (KeepClearOf != null && collapse_meets_obstacle(a, b, newPos, newTris))
                return true;
            // the new triangles among themselves
            for (int i = 0; i < newTris.Count; ++i) {
                Triangle3d A = newTris[i];
                Index3i ia = newIds[i];
                for (int j = i + 1; j < newTris.Count; ++j) {
                    Triangle3d B = newTris[j];
                    if (TriangleTriangleFilter.IntersectsBeyondSharedNeighbours(ia, ref A, newIds[j], ref B))
                        return true;
                }
            }
            if (newTris.Count == 0)
                return false;
            // against the rest: one grid query with the union of the new triangles' boxes, then for each candidate
            // the new triangles whose query would have returned it (TriangleHashGrid.QueryMatches, the grid's own
            // test against the stored box). These are exactly the pairs
            // that a query per new triangle would test (each box lies in the union), so the answer is the same; the
            // new triangles share the kept vertex, and their boxes overlap: one query visits the cells once instead
            // of about ten times
            if (gridNewBoxes.Length < newTris.Count) gridNewBoxes = new AxisAlignedBox3d[2 * newTris.Count];
            if (gridNewEdges.Length < newTris.Count) gridNewEdges = new TriangleTriangleFilter.ProjectedEdges[2 * newTris.Count];
            AxisAlignedBox3d union = AxisAlignedBox3d.Empty;
            for (int i = 0; i < newTris.Count; ++i) {
                Triangle3d A = newTris[i];
                AxisAlignedBox3d box = new AxisAlignedBox3d(A.V0); box.Contain(A.V1); box.Contain(A.V2);
                gridNewBoxes[i] = box;
                gridNewEdges[i] = TriangleTriangleFilter.ProjectedEdges.Of(ref A);
                if (i == 0) union = box; else union.Contain(box);
            }
            if (localSiVerts != null)
                ensure_local_si_covers(ref union);
            siHit = false;
            if (siCandidate == null) siCandidate = si_candidate;
            triangleGrid.Query(union, siCandidate);
            newRingBox = union;
            newRingBoxValid = allNew && siHit == false;     // (collapse_jumps_part comes next)
            return siHit;
        }

        /// <summary>
        /// (tests) PreventSelfIntersections: a collapse is skipped if the vertex it keeps would have more triangles than this and than either end of the
        /// edge had (default 64). The check of a collapse tests every triangle around the kept vertex against the candidates of the grid, so
        /// its cost grows with that valence; on a flat regular lattice (every collapse has zero error) the collapses pile up on the same
        /// vertices and build stars of 150 and more triangles, which made one reduction of 71,708 triangles take 726 s (2 s without the
        /// check). With the limit the same reduction takes 8 s and the stars stop at 64. Meshes whose collapses stay below the limit
        /// are reduced as before, bit for bit; an input that already has a vertex above the limit (the cap centres of a cylinder of 128 slices) can reduce differently, and a target that only stars above the limit can reach (a disc with 160 fixed boundary vertices reduced to 160 triangles) ends a few triangles above it; int.MaxValue switches it off.
        /// </summary>
        internal int SelfIntersectionValenceLimit = 64;

        // would collapsing the edge (a, b) with the triangle t1 on its other side (-1 on a boundary edge) leave a vertex with too many
        // triangles? (each removed triangle is one of both ends' triangles: va + vb - 2 x removed)
        // (and, if ta >= 0, the twin edge (ta, tb) of PairCoincidentVertices that is collapsed with it, for the same limit)
        internal bool collapse_blocked_by_valence(int a, int b, int t1, int ta, int tb, int tT1)
        {
            return collapse_exceeds_valence(a, b, t1) || (ta >= 0 && collapse_exceeds_valence(ta, tb, tT1));
        }

        bool collapse_exceeds_valence(int a, int b, int t1)
        {
            int va = mesh.GetVtxTriangleCount(a), vb = mesh.GetVtxTriangleCount(b);
            int removed = t1 == DMesh3.InvalidID ? 1 : 2;
            return va + vb - 2 * removed > Math.Max(SelfIntersectionValenceLimit, Math.Max(va, vb));
        }

        /// <summary>
        /// (tests) false: the grid entries of the triangles around the kept vertex are removed and inserted again after a collapse, and the finite/degenerate
        /// state of a candidate is computed for every query (the reference); the same answers, only slower
        /// </summary>
        internal bool SelfIntersectionGridInPlace = true;

        // per triangle id: the grid version at which candState was computed (finite and not degenerate = 1, else 2); the triangle's geometry only changes
        // together with its grid entry (every collapse updates the triangles around the kept vertex; with a localized grid a triangle that leaves it is removed
        // and one that enters it is inserted, which counts a new version), so a stored state is current while the version is. A subclass that moves vertices
        // in OnEdgeCollapse must keep the grid current the same way (or switch SelfIntersectionGridInPlace off), as the grid's boxes need it too
        int[] candVersion = new int[0];
        byte[] candState = new byte[0];
        // the one-ring triangles of the collapse under test (gridRingTris as an array of marks)
        int[] ringMark = new int[0];
        int ringGen;

        /// <summary> (tests) "" if every stored candidate state of the self-intersection check is what a fresh computation gives for the triangle now, else the first difference </summary>
        internal string CandidateStateDifference()
        {
            if (triangleGrid == null || localSiVerts != null)    // (a localized grid does not use the cache: candidate_unusable)
                return "";
            foreach (int tid in mesh.TriangleIndices()) {
                if ((uint)tid >= (uint)candState.Length || candState[tid] == 0 || candVersion[tid] != triangleGrid.VersionOf(tid))
                    continue;
                Index3i ic = mesh.GetTriangle(tid);
                Triangle3d C = new Triangle3d(mesh.GetVertex(ic.a), mesh.GetVertex(ic.b), mesh.GetVertex(ic.c));
                byte fresh = (byte)((is_finite(ref C) == false || ExactTriangleIntersection.IsDegenerate(ref C)) ? 2 : 1);
                if (fresh != candState[tid])
                    return "triangle " + tid + " has the stored state " + candState[tid] + ", now " + fresh;
            }
            return "";
        }

        // is the candidate triangle tc (geometry C) one that the check does not test: a coordinate that is not finite, or degenerate? Kept per grid version
        internal bool candidate_unusable(int tc, ref Triangle3d C)
        {
            int gv = triangleGrid.VersionOf(tc);
            if (tc >= candVersion.Length) { int n = Math.Max(mesh.MaxTriangleID, tc + 1); Array.Resize(ref candVersion, n); Array.Resize(ref candState, n); }
            // (a localized grid: a collapse whose ring box is not finite touches no entry (the box test is false for NaN), so a stored state could outlive a triangle that became non-finite: no cache then)
            if (SelfIntersectionGridInPlace == false || localSiVerts != null || candVersion[tc] != gv || candState[tc] == 0) {
                candState[tc] = (byte)((is_finite(ref C) == false || ExactTriangleIntersection.IsDegenerate(ref C)) ? 2 : 1);
                candVersion[tc] = gv;
            }
            return candState[tc] == 2;
        }

        List<Index3i> siNewIds = new List<Index3i>();
        List<Triangle3d> siNewTris = new List<Triangle3d>();
        bool siHit;
        Action<int> siCandidate;

        // a candidate of the grid query of collapse_creates_intersection: the new triangles (siNewIds, siNewTris,
        // their boxes in gridNewBoxes) against triangle tc
        void si_candidate(int tc)
        {
            // (the query has tested the closed boxes. AxisAlignedBox3d.Intersects, which is open, must not
            // be used here: flat boxes of triangles in one axis plane never overlap by it)
            if (siHit || (uint)tc < (uint)ringMark.Length && ringMark[tc] == ringGen || mesh.IsTriangle(tc) == false) return;
            Index3i ic = mesh.GetTriangle(tc);
            Triangle3d C = new Triangle3d(mesh.GetVertex(ic.a), mesh.GetVertex(ic.b), mesh.GetVertex(ic.c));
            // (triangles with a coordinate that is not finite are not checked: the exact tests need finite input)
            if (candidate_unusable(tc, ref C)) return;
            ic = pair_ids(ic);
            for (int i = 0; i < siNewTris.Count && siHit == false; ++i) {
                if (triangleGrid.QueryMatches(tc, ref gridNewBoxes[i]) == false)
                    continue;
                // candidates without a shared vertex: first the edge lines of the new triangle, kept for this collapse
                // (most such candidates are separated by them: long slivers of reduced plates, docs/internal/research/
                // TRI_TRI_CANDIDATE_PAIRS_2026-11.md); then the filter and the exact test
                Index3i ia = siNewIds[i];
                if (ia.a != ic.a && ia.a != ic.b && ia.a != ic.c && ia.b != ic.a && ia.b != ic.b && ia.b != ic.c
                    && ia.c != ic.a && ia.c != ic.b && ia.c != ic.c && gridNewEdges[i].Separates(ref C))
                    continue;
                Triangle3d A = siNewTris[i];
                if (TriangleTriangleFilter.IntersectsBeyondSharedNeighbours(ia, ref A, ic, ref C))
                    siHit = true;
            }
        }

        // (tests) the check with one grid query per new triangle, as before the union query: the same answer
        bool collapse_creates_intersection_per_triangle(int a, int b, int vKeep, Vector3d newPos)
        {
            gridRingTris.Clear();
            foreach (int tid in mesh.VtxTrianglesFast(a)) gridRingTris.Add(tid);
            foreach (int tid in mesh.VtxTrianglesFast(b)) gridRingTris.Add(tid);
            var newIds = new List<Index3i>();
            var newTris = new List<Triangle3d>();
            foreach (int tid in gridRingTris) {
                Index3i t = mesh.GetTriangle(tid);
                bool hasA = t.a == a || t.b == a || t.c == a, hasB = t.a == b || t.b == b || t.c == b;
                if (hasA && hasB) continue;     // removed by the collapse
                Index3i nt = t;
                for (int k = 0; k < 3; ++k)
                    if (nt[k] == a || nt[k] == b) nt[k] = vKeep;
                Triangle3d tri = new Triangle3d(
                    nt.a == vKeep ? newPos : mesh.GetVertex(nt.a), nt.b == vKeep ? newPos : mesh.GetVertex(nt.b), nt.c == vKeep ? newPos : mesh.GetVertex(nt.c));
                if (is_finite(ref tri) == false || ExactTriangleIntersection.IsDegenerate(ref tri)) continue;
                newIds.Add(nt); newTris.Add(tri);
            }
            if (KeepClearOf != null && collapse_meets_obstacle(a, b, newPos, newTris))
                return true;
            for (int i = 0; i < newTris.Count; ++i) {
                Triangle3d A = newTris[i];
                Index3i ia = newIds[i];
                for (int j = i + 1; j < newTris.Count; ++j) {
                    Triangle3d B = newTris[j];
                    if (TriangleTriangleFilter.IntersectsBeyondSharedNeighbours(ia, ref A, newIds[j], ref B))
                        return true;
                }
                AxisAlignedBox3d box = new AxisAlignedBox3d(A.V0); box.Contain(A.V1); box.Contain(A.V2);
                if (localSiVerts != null)
                    ensure_local_si_covers(ref box);
                bool hit = false;
                triangleGrid.Query(box, (tc) => {
                    // (the query has tested the closed boxes. AxisAlignedBox3d.Intersects, which is open, must not
                    // be used here: flat boxes of triangles in one axis plane never overlap by it)
                    if (hit || gridRingTris.Contains(tc) || mesh.IsTriangle(tc) == false) return;
                    Index3i ic = mesh.GetTriangle(tc);
                    Triangle3d C = new Triangle3d(mesh.GetVertex(ic.a), mesh.GetVertex(ic.b), mesh.GetVertex(ic.c));
                    // (triangles with a coordinate that is not finite are not checked: the exact tests need finite input)
                    if (is_finite(ref C) == false || ExactTriangleIntersection.IsDegenerate(ref C)) return;
                    if (TriangleTriangleFilter.IntersectsBeyondSharedNeighbours(ia, ref A, ic, ref C))
                        hit = true;
                });
                if (hit)
                    return true;
            }
            return false;
        }

        static bool is_finite(ref Triangle3d t)
        {
            return t.V0.IsFinite && t.V1.IsFinite && t.V2.IsFinite;
        }

        // after a collapse: the triangles of the old one-rings (in gridRingTris) are gone or changed
        protected void update_triangle_grid(int vKeep)
        {
            if (SelfIntersectionGridInPlace == false) {
                foreach (int tid in gridRingTris)
                    triangleGrid.Remove(tid);
                foreach (int tid in mesh.VtxTrianglesFast(vKeep))
                    triangleGrid.Insert(tid, tri_box(tid));
                return;
            }
            // (the two removed triangles leave the grid; the ones that stay keep their id, so their entry is updated in place when its cells do not change, which is
            // most of them: no dictionary or list work. Same set of triangles and boxes as removing and inserting all of them)
            foreach (int tid in gridRingTris)
                if (mesh.IsTriangle(tid) == false)
                    triangleGrid.Remove(tid);
            foreach (int tid in mesh.VtxTrianglesFast(vKeep))
                triangleGrid.Update(tid, tri_box(tid));
        }

        void update_triangle_grid_local(int vKeep, int vKeep2)
        {
            foreach (int tid in gridRingTris) {
                if ((uint)tid < (uint)triInGrid.Length && triInGrid[tid]) {
                    triangleGrid.Remove(tid);
                    triInGrid[tid] = false;
                }
            }
            foreach (int tid in mesh.VtxTrianglesFast(vKeep)) {
                AxisAlignedBox3d tb = tri_box(tid);
                if (box_touches_local_si(ref tb)) {
                    triangleGrid.Insert(tid, tb);
                    if ((uint)tid < (uint)triInGrid.Length) triInGrid[tid] = true;
                }
            }
            if (vKeep2 >= 0) {
                foreach (int tid in mesh.VtxTrianglesFast(vKeep2)) {
                    AxisAlignedBox3d tb = tri_box(tid);
                    if (box_touches_local_si(ref tb)) {
                        triangleGrid.Insert(tid, tb);
                        if ((uint)tid < (uint)triInGrid.Length) triInGrid[tid] = true;
                    }
                }
            }
        }
	}
}
