using System;
using System.Collections.Generic;
using System.Collections;
using System.Diagnostics;

namespace g3 {
	public partial class Remesher
    {
        // PreventNormalFlips / MinTriangleQuality, issue #1441. flip_inverts_normals and collapse_creates_flip_or_invalid
        // compare a changed triangle with its own normal before the operation and pass a turn of up to 90 degrees. The
        // normal of a thin triangle is not a reference for the surface: on a curved surface it stands tilted (on a unit
        // sphere at an edge length of 0.23, triangles of quality 0.17 at 40 degrees, by the sagitta of their long edge
        // and by edge midpoints not yet projected), and one collapse turns it by another 55 degrees, to face into the
        // surface, without the test seeing more than those 55. So a collapse or valence flip is also rejected if a new triangle
        //  - ends more than 70 degrees from the ring normal: the sum of the normals (cross products, so area weighted:
        //    thin triangles count little) before the operation of the triangles around the edge's two vertices, each
        //    weighted with the cosine of its angle to the triangle's old normal, 0 if it faces against it (for a flip:
        //    to the sum of the two old normals), and
        //  - is farther from it than the old triangle was (for a flip: than that sum).
        // The ring normal is taken from the mesh as it is, so the check has no state and holds in every pass of every
        // subclass; the weight leaves out the triangles that face against the old normal, so across a sharp crease or
        // the rim of a thin plate the reference is the triangle's own side, and it is continuous: a face at right
        // angles (the cap at the rim of a cylinder) has the weight 0, not a share that depends on the rounding of a dot
        // product near 0 (with a 0 / 1 weight the result changed with a rotation of the input). A triangle that does not
        // turn (a collapse along a crease, in a plane) is never rejected, however far its side is from the ring normal. (Reducer.PreventFoldOver
        // is the same idea with the input normals each vertex has absorbed, which a remesher's moving vertices do not
        // have.) Measured on the jittered spheres of the issue (503 inputs, 6 passes): inputs with an inward facing
        // triangle after some pass 452 -> 2, after the last 105 -> 0; a bound of 90 degrees leaves 152 and 15, of 80
        // degrees 27 and 1, of 60 degrees 1 and 0 (benchmarks/RemeshQualityBenchmark/README.md).
        const double RingTurnCos = 0.3420201433256687;      // cos 70 degrees
        // (cosines equal up to rounding are not a turn)
        const double RingTurnSlack = 1e-9;
        // A collapse is checked for every triangle around the edge against all of them: quadratic in their number. Above
        // this number (a vertex of a valence above about 60, eg the pole of a fan with thousands of triangles, where
        // one collapse would take millions of products) the collapse keeps the tests it had.
        const int RingMaxTriangles = 128;

        // (scratch of the ring checks, which run in ProcessEdge, serially: the triangles around the edge's two vertices
        // with their corners and normals before the operation; nNew: after the collapse, set by collapse_creates_flat)
        struct RingTriangle { public int tid; public Index3i t; public Vector3d a, b, c, n, unit, nNew; }
        RingTriangle[] ringTriangles = new RingTriangle[32];
        int ringCount = 0;

        // the triangles around a and b (each once), their normals from edges scaled by f
        void collect_ring(int a, int b, double f)
        {
            ringCount = 0;
            for (int k = 0; k < 2; ++k)
                foreach (int tid in mesh.VtxTrianglesFast(k == 0 ? a : b)) {
                    Index3i t = mesh.GetTriangle(tid);
                    if (k == 1 && (t.a == a || t.b == a || t.c == a))
                        continue;
                    if (ringCount == ringTriangles.Length)
                        Array.Resize(ref ringTriangles, 2 * ringCount);
                    ref RingTriangle r = ref ringTriangles[ringCount++];
                    r.tid = tid; r.t = t;
                    mesh.GetTriVertices(tid, ref r.a, ref r.b, ref r.c);
                    r.n = ((r.b - r.a) * f).Cross((r.c - r.a) * f);
                    // (a triangle without an area, or with one too small for the length of its normal, has no weight)
                    double length = r.n.Length;
                    r.unit = (length > 0) ? r.n / length : Vector3d.Zero;
                }
        }

        // The sum of the collected normals, each weighted with the cosine of its angle to o (0 if it faces against o).
        // The cosines come from unit vectors, so the sum has the size of a normal (an edge length squared) and the
        // products in ring_cos that of two: no underflow or overflow where the flip tests have none.
        Vector3d facing_ring_normal(ref Vector3d o)
        {
            Vector3d sum = Vector3d.Zero;
            double length = o.Length;
            if (!(length > 0))
                return sum;
            Vector3d unit = o / length;
            for (int i = 0; i < ringCount; ++i) {
                double w = ringTriangles[i].unit.Dot(unit);
                if (w > 0)
                    sum += w * ringTriangles[i].n;
            }
            return sum;
        }

        // the cosine between n and ring; false if one of them has no length
        static bool ring_cos(ref Vector3d n, ref Vector3d ring, out double cos)
        {
            double l = n.Length * ring.Length;
            cos = n.Dot(ring) / l;
            return l > 0 && !double.IsNaN(cos) && !double.IsInfinity(cos);
        }

        // a new triangle (normal nNew) is beyond the bound from the ring normal and farther than cosOld
        static bool turns_from_ring(ref Vector3d nNew, ref Vector3d ring, double cosOld)
        {
            double cosNew;
            if (ring_cos(ref nNew, ref ring, out cosNew) == false)
                return false;       // (a flat new triangle: collapse_creates_flat, flip_creates_degenerate)
            return cosNew <= RingTurnCos && cosNew < cosOld - RingTurnSlack;
        }

        // collapsing edge [a,b] (triangles t0, t1) to newPos turns a triangle of either one-ring away from its ring normal
        internal bool collapse_turns_from_ring(int a, int b, ref Vector3d newPos, int t0, int t1, bool ringIsRead = false)
        {
            Vector3d pa = mesh.GetVertex(a), pb = mesh.GetVertex(b);
            Vector3d pc = mesh.GetVertex(IndexUtil.find_tri_other_vtx(a, b, mesh.GetTriangle(t0)));
            // (one factor for all normals, 1 for ordinary sizes: see collapse_creates_flip_or_invalid)
            double f = flip_edge_scale(ref pa, ref pb, ref pc);
            ringIsRead &= f == 1;
            if (ringIsRead == false)
                collect_ring(a, b, f);
            if (ringCount > RingMaxTriangles)
                return false;
            if (ringIsRead && ring_stays_in_cone(t0, t1))
                return false;
            for (int i = 0; i < ringCount; ++i) {
                if (ringTriangles[i].tid == t0 || ringTriangles[i].tid == t1)
                    continue;
                Vector3d nOld = ringTriangles[i].n;
                Vector3d ring = facing_ring_normal(ref nOld);
                double cosOld;
                if (ring_cos(ref nOld, ref ring, out cosOld) == false)
                    continue;       // a flat triangle has no side
                Index3i t = ringTriangles[i].t;
                pa = (t.a == a || t.a == b) ? newPos : ringTriangles[i].a;
                pb = (t.b == a || t.b == b) ? newPos : ringTriangles[i].b;
                pc = (t.c == a || t.c == b) ? newPos : ringTriangles[i].c;
                Vector3d nNew = ((pb - pa) * f).Cross((pc - pa) * f);
                if (turns_from_ring(ref nNew, ref ring, cosOld))
                    return true;
            }
            return false;
        }

        // the flip of edge [a,b] (opposite vertices c, d; t0 the triangle with c) turns a new triangle away from the ring
        // normal of the old pair (the sum of its two normals takes the place of the old normal)
        internal bool flip_turns_from_ring(int a, int b, int c, int d, int t0)
        {
            Index3i tri = mesh.GetTriangle(t0);
            int oa = a, ob = b;
            IndexUtil.orient_tri_edge(ref oa, ref ob, ref tri);
            Vector3d vA = mesh.GetVertex(oa), vB = mesh.GetVertex(ob), vC = mesh.GetVertex(c), vD = mesh.GetVertex(d);
            double f = flip_edge_scale(ref vA, ref vB, ref vC);
            Vector3d nOld = ((vB - vA) * f).Cross((vC - vA) * f) + ((vA - vB) * f).Cross((vD - vB) * f);
            collect_ring(a, b, f);
            Vector3d ring = facing_ring_normal(ref nOld);
            double cosOld;
            if (ring_cos(ref nOld, ref ring, out cosOld) == false)
                return false;       // a flat pair has no side
            Vector3d f0 = ((vD - vC) * f).Cross((vB - vC) * f), f1 = ((vC - vD) * f).Cross((vA - vD) * f);
            return turns_from_ring(ref f0, ref ring, cosOld) || turns_from_ring(ref f1, ref ring, cosOld);
        }

        // quality (MeshRefinerBase.TriangleQuality) below which a triangle counts as degenerate for flips
        const double DegenerateFlipQuality = 1e-6;

        // edge [a,b] with opposite vertices c and d: one of the triangles after the flip would be degenerate
        bool flip_creates_degenerate(ref Vector3d vA, ref Vector3d vB, int c, int d)
        {
            Vector3d vC = mesh.GetVertex(c), vD = mesh.GetVertex(d);
            return Math.Min(TriangleQuality(ref vC, ref vD, ref vB), TriangleQuality(ref vD, ref vC, ref vA)) < DegenerateFlipQuality;
        }

        // MinTriangleAreaRelative: edge [a,b] with opposite vertices c and d: a triangle of the flip is below the area floor and smaller than the
        // smaller of the two triangles it replaces (a NaN area never refuses)
        internal bool flip_area_rejects(ref Vector3d vA, ref Vector3d vB, int c, int d)
        {
            Vector3d vC = mesh.GetVertex(c), vD = mesh.GetVertex(d);
            double n0 = 0.5 * (vD - vC).Cross(vB - vC).Length, n1 = 0.5 * (vC - vD).Cross(vA - vD).Length;
            double nMin = Math.Min(n0, n1);
            if (!(nMin < MinCollapseTriangleArea))
                return false;
            double oMin = Math.Min(0.5 * (vB - vA).Cross(vC - vA).Length, 0.5 * (vA - vB).Cross(vD - vB).Length);
            return nMin < oMin;
        }

        // edge [a,b] with opposite vertices c and d: true if one of its triangles is degenerate, both
        // triangles after the flip are not, and the flip keeps the orientation (cd crosses ab)
        bool flip_removes_degenerate(ref Vector3d vA, ref Vector3d vB, int c, int d)
        {
            Vector3d vC = mesh.GetVertex(c), vD = mesh.GetVertex(d);
            double q0 = TriangleQuality(ref vA, ref vB, ref vC), q1 = TriangleQuality(ref vB, ref vA, ref vD);
            if (Math.Min(q0, q1) >= DegenerateFlipQuality)
                return false;
            double n0 = TriangleQuality(ref vC, ref vD, ref vB), n1 = TriangleQuality(ref vD, ref vC, ref vA);
            if (Math.Min(n0, n1) < 100 * DegenerateFlipQuality)
                return false;
            // the new triangles must face the same way as the non-degenerate old one
            Vector3d nOld = (q0 >= q1) ? MathUtil.Normal(ref vA, ref vB, ref vC) : MathUtil.Normal(ref vB, ref vA, ref vD);
            Vector3d nn0 = MathUtil.Normal(ref vC, ref vD, ref vB), nn1 = MathUtil.Normal(ref vD, ref vC, ref vA);
            return nOld.Dot(nn0) > 0 && nOld.Dot(nn1) > 0;
        }


        // edge [a,b] with opposite vertices c and d: one of its triangles is below MinTriangleQuality, the flip at
        // least doubles the minimum quality of the pair, and the new triangles face within 60 degrees of the better
        // old one (no flips across a ridge). Cosines from the unnormalized cross products: no absolute thresholds.
        bool flip_improves_poor(ref Vector3d vA, ref Vector3d vB, int c, int d)
        {
            Vector3d vC = mesh.GetVertex(c), vD = mesh.GetVertex(d);
            double q0 = TriangleQuality(ref vA, ref vB, ref vC), q1 = TriangleQuality(ref vB, ref vA, ref vD);
            double qmin = Math.Min(q0, q1);
            if (qmin >= MinTriangleQuality)
                return false;
            double n0 = TriangleQuality(ref vC, ref vD, ref vB), n1 = TriangleQuality(ref vD, ref vC, ref vA);
            if (!(Math.Min(n0, n1) > 2 * qmin))
                return false;
            Vector3d nOld = (q0 >= q1) ? (vB - vA).Cross(vC - vA) : (vA - vB).Cross(vD - vB);
            Vector3d nn0 = (vD - vC).Cross(vB - vC), nn1 = (vC - vD).Cross(vA - vD);
            return cos_above(ref nOld, ref nn0, 0.5) && cos_above(ref nOld, ref nn1, 0.5);
        }

        // collapsing edge [a,b] (triangles t0, t1) to newPos leaves a triangle of either one-ring flat that was not
        internal bool collapse_creates_flat(int a, int b, ref Vector3d newPos, int t0, int t1)
        {
            collect_ring(a, b, 1);
            for (int i = 0; i < ringCount; ++i) {
                ref RingTriangle r = ref ringTriangles[i];
                if (r.tid == t0 || r.tid == t1)
                    continue;
                Vector3d pa = r.t.a == a || r.t.a == b ? newPos : r.a, pb = r.t.b == a || r.t.b == b ? newPos : r.b, pc = r.t.c == a || r.t.c == b ? newPos : r.c;
                r.nNew = (pb - pa).Cross(pc - pa);
                double l2 = pa.DistanceSquared(pb) + pb.DistanceSquared(pc) + pc.DistanceSquared(pa);
                double q = l2 > 0 ? 4 * Math.Sqrt(3) * 0.5 * r.nNew.Length / l2 : 0;
                if (q < DegenerateFlipQuality && !(TriangleQuality(ref r.a, ref r.b, ref r.c) < DegenerateFlipQuality))
                    return true;
            }
            return false;
        }

        // All normals of the ring that collapse_creates_flat read, before and after the collapse, are within 34 degrees of one direction. The ring normal is a sum of
        // the old ones with weights that are not negative, so it is in that cone too, and no new normal is 70 degrees from it (RingTurnCos): the answer of the
        // quadratic test is known. False says nothing (also for a triangle without an area and for sizes whose squares leave the range of a double)
        internal bool ring_stays_in_cone(int t0, int t1)
        {
            const double CosCone = 0.83;
            if (ringCount == 0)
                return false;
            Vector3d axis = ringTriangles[0].unit;
            for (int i = 0; i < ringCount; ++i) {
                ref RingTriangle r = ref ringTriangles[i];
                if (!(r.unit.Dot(axis) > CosCone))
                    return false;
                if (r.tid == t0 || r.tid == t1)
                    continue;
                double d = r.nNew.Dot(axis);
                if (!(d > 0 && d * d > CosCone * CosCone * r.nNew.LengthSquared))
                    return false;
            }
            return true;
        }

        // collapse_creates_flip_or_invalid for both ends, on the ring that collapse_creates_flat read (not for MinCollapseTriangleQuality and MinCollapseTriangleArea)
        internal bool collapse_flips_in_ring(int a, int b, ref Vector3d newPos, int t0, int t1)
        {
            for (int i = 0; i < ringCount; ++i) {
                ref RingTriangle r = ref ringTriangles[i];
                if (r.tid == t0 || r.tid == t1)
                    continue;
                bool ha = r.t.a == a || r.t.b == a || r.t.c == a, hb = r.t.a == b || r.t.b == b || r.t.c == b;
                if (ha && hb)
                    return true;
                double f = flip_edge_scale(ref r.a, ref r.b, ref r.c);
                if (f != 1)
                    return collapse_creates_flip_or_invalid(a, b, ref newPos, t0, t1) || collapse_creates_flip_or_invalid(b, a, ref newPos, t0, t1);
                if (edge_flip_metric(ref r.n, ref r.nNew) <= edge_flip_tol)
                    return true;
            }
            return false;
        }

        // the cosine of the angle between the (unnormalized) vectors is above c
        static bool cos_above(ref Vector3d u, ref Vector3d v, double c)
        {
            double dot = u.Dot(v);
            return dot > 0 && dot * dot > c * c * u.LengthSquared * v.LengthSquared;
        }

        // MinTriangleQuality, issue #621. At the rim of a flat cap (the rim a feature curve) a flip or collapse can create a
        // side triangle with its corners on the rim (or two on it and one on the cap): it lies in the cap's plane, folded
        // onto the cap, and overlaps the cap's triangles there without flipping a normal (the side faces sideways, the
        // fold upwards, the cap downwards), so the normal checks pass it; a side triangle with a rim chord as an edge (two
        // rim vertices with a third between them) crosses the cap along it. Such a triangle has two or more feature
        // vertices (constrained to a curve or fixed), and the triangles it crosses lie around its feature corners, facing
        // away from it. So the new triangles with two or more feature vertices are tested exactly (pair_intersects) against
        // the triangles around their feature corners that face away (by more than 90 degrees), after the operation. The operation
        // is rejected if it gives more such intersections than its old triangles had (an operation at an existing
        // intersection, which the passes may still repair, is not blocked for it). The filters keep the exact tests to
        // operations at feature curves.

        bool is_feature_vertex(int vid) => vertex_is_constrained(vid);

        // the flip of edge [a,b] (triangles t0, t1, opposite vertices c, d) creates a feature fold
        internal bool flip_creates_feature_fold(int a, int b, int c, int d, int t0, int t1, double maxEdgeLen)
        {
            // not where the mesh is still far coarser than the target (an edge longer than 3 x the split length, as on
            // the input of a coarse cone, where the edges from the rim to the apex are flipped into rim chords): a fold
            // there is split up and repaired in the next passes, and rejecting those flips sends the passes elsewhere
            // (with PinSharpVertices on cone12 into hundreds of crossings at the cap). RemesherPro revisits only queued
            // edges, so a fold let through there can stay: 3 x, not less. Edges of the target size are split above 4/3
            // of it, so the passes that end the remesh are always checked
            if (mesh.GetVertex(a).DistanceSquared(mesh.GetVertex(b)) > 9 * maxEdgeLen * maxEdgeLen)
                return false;
            int nFeature = (is_feature_vertex(c) ? 1 : 0) + (is_feature_vertex(d) ? 1 : 0);
            if (nFeature == 0)
                return false;       // both new triangles have fewer than two feature vertices
            Index3i tri = mesh.GetTriangle(t0);
            int oa = a, ob = b;
            IndexUtil.orient_tri_edge(ref oa, ref ob, ref tri);
            var n0 = new Index3i(c, d, ob);
            var n1 = new Index3i(d, c, oa);
            int after = 0;
            if (nFeature + (is_feature_vertex(ob) ? 1 : 0) >= 2)
                after += fold_count(n0, n1, t0, t1, -1, -1, -1, Vector3d.Zero);
            if (nFeature + (is_feature_vertex(oa) ? 1 : 0) >= 2)
                after += fold_count(n1, n0, t0, t1, -1, -1, -1, Vector3d.Zero);
            if (after == 0)
                return false;
            // the old triangles, counted the same way (two or more feature vertices, at their feature corners)
            Index3i o0 = mesh.GetTriangle(t0), o1 = mesh.GetTriangle(t1);
            int before = 0;
            if (feature_count(o0) >= 2)
                before += fold_count(o0, o1, t0, t1, -1, -1, -1, Vector3d.Zero);
            if (feature_count(o1) >= 2)
                before += fold_count(o1, o0, t0, t1, -1, -1, -1, Vector3d.Zero);
            return after > before;
        }

        // collapsing edge [a,b] (triangles t0, t1) to vKeep at newPos creates a feature fold. Only a collapse of a vertex
        // that is not on a feature onto one that is (or onto a point of its curve): its triangles gain a feature vertex,
        // the way a side triangle next to the rim gets all its corners on the rim. (A collapse along a curve or away from
        // the curves leaves the number of feature vertices of each triangle as it was.)
        internal bool collapse_creates_feature_fold(int a, int b, int vKeep, Vector3d newPos, int t0, int t1)
        {
            bool fa = is_feature_vertex(a), fb = is_feature_vertex(b);
            if (fa == fb)
                return false;
            int v = fa ? b : a;         // the vertex that joins the feature
            foldRing.Clear();
            mesh.GetVtxTriangles(v, foldRing, true);
            int after = 0;
            foreach (int tid in foldRing) {
                if (tid == t0 || tid == t1)
                    continue;
                Index3i t = mesh.GetTriangle(tid);
                int nFeature = 1;       // vKeep
                for (int i = 0; i < 3; ++i)
                    if (t[i] != v && is_feature_vertex(t[i])) nFeature++;
                if (nFeature >= 2) {
                    Index3i mt = map_collapsed(t, a, b, vKeep);
                    after += fold_count(mt, mt, t0, t1, a, b, vKeep, newPos);
                }
            }
            if (after == 0)
                return false;
            // the same triangles before the collapse, counted the same way: the same filter, and v (which becomes
            // vKeep) as a feature corner
            int before = 0;
            Vector3d vPos = mesh.GetVertex(v);
            foreach (int tid in foldRing) {
                if (tid == t0 || tid == t1)
                    continue;
                Index3i t = mesh.GetTriangle(tid);
                if (feature_count(t) + 1 >= 2)
                    before += fold_count(t, t, -1, -1, -1, -1, v, vPos);
            }
            return after > before;
        }

        // (scratch lists of the fold checks, which run in ProcessEdge, serially)
        readonly List<int> foldRing = new List<int>(), foldNbrs = new List<int>(), foldSeen = new List<int>();

        int feature_count(Index3i t) => (is_feature_vertex(t.a) ? 1 : 0) + (is_feature_vertex(t.b) ? 1 : 0) + (is_feature_vertex(t.c) ? 1 : 0);

        static Index3i map_collapsed(Index3i t, int a, int b, int vKeep)
        {
            if (a < 0)
                return t;
            if (t.a == a || t.a == b) t.a = vKeep;
            if (t.b == a || t.b == b) t.b = vKeep;
            if (t.c == a || t.c == b) t.c = vKeep;
            return t;
        }

        Vector3d mapped_vertex(int v, int vKeep, Vector3d newPos) => (v == vKeep) ? newPos : mesh.GetVertex(v);

        // the number of triangles that triangle nt (vertex ids after the operation) intersects and that face away from it
        // (faces_against): the other new triangle other (a flip; nt itself otherwise), and the current triangles around
        // the feature corners of nt other than nt, r0 and r1. vKeep is at newPos and counts as a feature corner; with
        // a >= 0, a and b are collapsed to it (its triangles are those of a and b), with a < 0 it is a vertex of the mesh
        int fold_count(Index3i nt, Index3i other, int r0, int r1, int a, int b, int vKeep, Vector3d newPos)
        {
            var T = new Triangle3d(mapped_vertex(nt.a, vKeep, newPos), mapped_vertex(nt.b, vKeep, newPos), mapped_vertex(nt.c, vKeep, newPos));
            if (ExactTriangleIntersection.IsDegenerate(ref T))
                return 0;       // (no orientation, and the metric skips it; collapse_creates_flat rejects new ones)
            Vector3d nT = (T.V1 - T.V0).Cross(T.V2 - T.V0);
            int count = 0;
            if (other != nt) {
                var O = new Triangle3d(mapped_vertex(other.a, vKeep, newPos), mapped_vertex(other.b, vKeep, newPos), mapped_vertex(other.c, vKeep, newPos));
                if (faces_against(ref nT, ref O) && ExactTriangleIntersection.IsDegenerate(ref O) == false && pair_intersects(nt, ref T, other, ref O))
                    count++;
            }
            foldSeen.Clear();
            for (int i = 0; i < 3; ++i) {
                int w = nt[i];
                if (w != vKeep && is_feature_vertex(w) == false)
                    continue;       // (the triangles a fold overlaps lie at its feature corners)
                for (int k = 0; k < 2; ++k) {
                    int src = (w == vKeep && a >= 0) ? (k == 0 ? a : b) : (k == 0 ? w : -1);
                    if (src < 0)
                        continue;
                    foldNbrs.Clear();
                    mesh.GetVtxTriangles(src, foldNbrs, true);
                    foreach (int tid in foldNbrs) {
                        if (tid == r0 || tid == r1 || foldSeen.Contains(tid))
                            continue;
                        foldSeen.Add(tid);
                        Index3i u = map_collapsed(mesh.GetTriangle(tid), a, b, vKeep);
                        if (u == nt)
                            continue;
                        var U = new Triangle3d(mapped_vertex(u.a, vKeep, newPos), mapped_vertex(u.b, vKeep, newPos), mapped_vertex(u.c, vKeep, newPos));
                        if (faces_against(ref nT, ref U) == false || ExactTriangleIntersection.IsDegenerate(ref U))
                            continue;
                        if (pair_intersects(nt, ref T, u, ref U))
                            count++;
                    }
                }
            }
            return count;
        }

        // the triangle U faces more than 90 degrees away from the (unnormalized) normal nT: a fold lies on the cap facing
        // against it (180 degrees), a side triangle crossing the cap along a rim chord 100..125 degrees for these cones
        // and tapers (with 120 degrees, RemesherPro, which does not revisit them, kept such crossings). The sign of a dot
        // product of cross products, in floating point: no absolute threshold, the same decision under 2^k scaling, but
        // not exact near 90 degrees (a pair there may be tested or not; it only filters which pairs get the exact test)
        static bool faces_against(ref Vector3d nT, ref Triangle3d U)
        {
            Vector3d nU = (U.V1 - U.V0).Cross(U.V2 - U.V0);
            double dot = nT.Dot(nU);
            return dot < 0;
        }

        // edge [a,b] with opposite vertices c and d (d may be invalid): a neighbouring triangle is flat
        bool has_flat_neighbour(ref Vector3d vA, ref Vector3d vB, int c, int d)
        {
            Vector3d vC = mesh.GetVertex(c);
            if (TriangleQuality(ref vA, ref vB, ref vC) < DegenerateFlipQuality)
                return true;
            if (d == DMesh3.InvalidID)
                return false;
            Vector3d vD = mesh.GetVertex(d);
            return TriangleQuality(ref vB, ref vA, ref vD) < DegenerateFlipQuality;
        }
    }
}
