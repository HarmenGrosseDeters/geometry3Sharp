// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using g3;

// Tet improver: moving vertices, interior and boundary
namespace gs
{
    internal partial class TetMeshImprover
    {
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
    }
}
