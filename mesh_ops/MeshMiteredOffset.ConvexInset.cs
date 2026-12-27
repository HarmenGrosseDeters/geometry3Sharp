// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Threading;
using g3;

namespace gs
{
    // MeshMiteredOffset, the direct inward offset of a convex solid (#1806).
    public partial class MeshMiteredOffset
    {
        // ---- The convex Inward inset (#1806) ----
        //
        // For a closed solid S that is convex, the inward mitered offset by d is S intersected with the half-spaces of its face planes moved inward by d:
        //   inset(S) = S  \  (union of the inward face prisms) = intersection over the faces f of { x : n_f . x <= c_f - d }.
        // Proof. A point x of S has min_f dist(x, plane f) = dist(x, boundary of S): the ball of that radius around x lies inside every half-space of S, hence in S
        // (a convex S is the intersection of its face half-spaces). Let f be the face with the least plane distance r. The ball touches plane f at the projection p of
        // x, and p lies in S, so in S intersected with plane f, which is the (planar) face f, whose triangles' prisms cover p's column: x is in the prism of one
        // triangle of f if its depth r is at most d. Conversely a point in a prism of f has plane distance at most d. So the shell, the union of the prisms, is exactly
        // { x in S : min_f dist(x, plane f) <= d }, and S minus it is { x in S : n_f . x < c_f - d for all f }, the open polytope whose closure is the intersection above.
        // A convex solid has no reflex edge and no wedge or corner polyhedron is emitted for it in Inward mode (only the reflex edges of S have them), so the prisms
        // are all that the general path puts into its arrangement; the miter limit does not act. The fast path therefore computes the same solid.
        //
        // Convexity is decided by exact Orient3d with a tolerance tau (see the constants): the mesh is a closed connected manifold with V - E + F = 2 (a sphere) all of whose
        // faces have every vertex on their inner side or on their plane, or on the outer side by at most tau (exact Orient3d first; the distance, with its own rounding
        // added so that a true value above tau is never accepted, only for the outer-side hits). With tau = 0 every face lies in the boundary of P, the intersection of the
        // face half-spaces, and a closed connected surface inside the sphere that is the boundary of P is all of it, so S = P is convex. The tolerance is there because a convex
        // input from a generator is not exactly convex: the cone of #1806 (float radii) has quads that are planar only up to 1e-14, a rotated or UTM-shifted box up to the
        // ulp of its coordinates, and an exact test would send every such input to the general path. A solid convex within tau has reflex edges of depth at most tau; the
        // general path would add wedges of that size to an otherwise identical shell, so the inset differs by O(tau), far below the 5 % of d that the rounding repair may move
        // vertices and the 5 % of d of the distance check that every fast result passes. The test costs faces times vertices exact predicates, bounded by
        // ConvexInsetCheckBudget (about 4 million, 0.2 s); a larger solid takes the general path. Coplanar neighbouring faces are allowed.
        //
        // Soundness of the tolerance, in one place: the general path's shell for such an input is the fast path's plus wedges at the reflex edges (depth <= tau = 1e-3 d), so
        // the exact insets differ by O(tau); the welds move a vertex by at most 1e-3 d; both are far below the 5 % of d that the rounding repair of the general path may
        // move vertices and the 5 % of d of the distance window that the fast result must pass as well. A nearly convex input can therefore get another triangulation
        // than the general path would give (one fan per plane against the arrangement's), the same solid within those bounds.
        //
        // The result is the polytope clipped from a box by the shifted planes (one per patch of coplanar faces), emitted as fans. It goes through the checks of the
        // general path's result (closed, manifold, no self-intersection, the vertex distances to the input); if one fails, or the polytope is degenerate, the general
        // path runs as if the fast path did not exist (ConvexInsetFellBack). An empty inset is decided with a margin: empty also with the planes moved by ConvexInsetEmptyMarginFactor d less;
        // an empty inset only within that margin takes the general path. The polytope's vertices within 1e-3 d of each other are welded (ConvexInsetWeldFactor d) after every plane (where n shifted planes
        // meet in an apex, as at a needle tip, the input's own noise scatters their rounded intersection points; as separate vertices they make slivers and failing cap loops).
        bool try_convex_inset(Vector3d[] workVerts, List<Index3i> tris, Vector3d[] faceNormal, int[] patchId, List<long> edgeKeys,
            Dictionary<long, List<HalfEdgeInc>> edgeInc, List<int>[] vertTris, DMesh3 workMesh, double dWork, out DMesh3 res, out bool empty)
        {
            res = null;
            empty = false;
            int nt = tris.Count;
            // tau: see the constants
            double tau = Math.Min(ConvexInsetMaxToleranceFactor * dWork, Math.Max(ConvexInsetTolerance * dWork, ConvexInsetUlps * convexNoiseWork));
            if (!is_convex_sphere(workVerts, tris, edgeKeys, edgeInc, vertTris, ConvexInsetCheckBudget, tau))
                return false;
            if (anchored_signed_volume(workVerts, tris) <= 0)
                return false;

            // the planes: one per patch of coplanar faces (the canonical normal of the general path, through the least n . v of the patch's corners) where the patch is flat within
            // tau, which is every patch of a generator's mesh or a rotated box: faces coplanar up to rounding give planes 1e-10 apart, whose clipping leaves slivers.
            // A patch whose corners lie more than tau above that plane bulges (CoplanarDotThreshold merges faces whose normals differ by up to 1.4e-5 rad, a tent of
            // that slope over a face of 2 is 1e-5 high): one plane for it would cut it at its deepest corner, up to the sag deeper than the true inset, so each of its
            // faces gets its own plane, with its own unit normal through its own least corner, as the general path extrudes every triangle from its own position
            var planeNormal = new List<Vector3d>();
            var planeBase = new List<double>();
            var planeSrc = new List<int[]>();      // the input vertices each plane stands for
            var patchTris = new Dictionary<int, List<int>>();
            var patchOrder = new List<int>();
            double maxCoord = 0;
            for (int t = 0; t < nt; ++t) {
                if (!patchTris.TryGetValue(patchId[t], out List<int> list)) {
                    patchTris[patchId[t]] = list = new List<int>();
                    patchOrder.Add(patchId[t]);
                }
                list.Add(t);
                Index3i f = tris[t];
                maxCoord = Math.Max(maxCoord, Math.Max(max_abs(workVerts[f.a]), Math.Max(max_abs(workVerts[f.b]), max_abs(workVerts[f.c]))));
            }
            foreach (int pid in patchOrder) {
                var list = patchTris[pid];
                Vector3d n = faceNormal[list[0]];
                double least = double.MaxValue, most = double.MinValue;
                var srcVerts = new HashSet<int>();
                foreach (int t in list) {
                    Index3i f = tris[t];
                    foreach (int v in new[] { f.a, f.b, f.c }) {
                        srcVerts.Add(v);
                        double h = n.Dot(workVerts[v]);
                        least = Math.Min(least, h);
                        most = Math.Max(most, h);
                    }
                }
                if (ConvexInsetForcePatchPlanes || most - least <= tau) {
                    planeNormal.Add(n);
                    planeBase.Add(least);
                    { var sa = new int[srcVerts.Count]; srcVerts.CopyTo(sa); planeSrc.Add(sa); }
                    continue;
                }
                foreach (int t in list) {
                    Index3i f = tris[t];
                    Vector3d a = workVerts[f.a], b = workVerts[f.b], c = workVerts[f.c];
                    Vector3d nt1 = (b - a).Cross(c - a).Normalized;
                    planeNormal.Add(nt1);
                    planeBase.Add(Math.Min(nt1.Dot(a), Math.Min(nt1.Dot(b), nt1.Dot(c))));
                    planeSrc.Add(new[] { f.a, f.b, f.c });
                }
            }
            var normals = planeNormal.ToArray();
            var bases = planeBase.ToArray();
            double eps = 1e-9 * dWork;
            // the margin of the emptiness decision: 1e-3 d, or tau if that is larger (a polytope of a nearly convex input is only as exact as its planes)
            double margin = Math.Max(ConvexInsetEmptyMarginFactor * dWork, tau);

            DMesh3 candidate = clip_inset(normals, bases, dWork, maxCoord, eps, out bool clipEmpty);
            if (clipEmpty) {
                // empty: also with the planes moved by the margin less, else the boundary case is the general path's
                clip_inset(normals, bases, dWork - margin, maxCoord, eps, out bool lessEmpty);
                if (is_cancelled())
                    return false;
                if (lessEmpty) {
                    empty = true;
                    return true;
                }
                ConvexInsetFellBack = true;
                return false;
            }
            if (candidate == null || candidate.TriangleCount == 0) {
                ConvexInsetFellBack = true;
                return false;
            }
            if (ConvexInsetResultHook != null)
                candidate = ConvexInsetResultHook(candidate);
            // the checks of the general path's result (also with SafeRounding off: the fast path has no other judge), and the one it promises besides: no vertex deeper than d
            // by more than the tolerance and the weld (a vertex of the inset of a convex solid is at the distance d from the input; the lower bound 0.95 d is in the core check)
            if (candidate == null || candidate.TriangleCount == 0
                || MeshRobustRepair.NotCleanReason(candidate, checkSelfIntersections: true) != ""
                || !verify_result_distances_core(candidate, workMesh, null, dWork, Mode, MiterLimit, Cancellation, out _, out _)
                || !convex_result_distances_ok(candidate, workMesh, dWork, tau + ConvexInsetWeldFactor * dWork)
                || !convex_planes_not_too_deep(workVerts, normals, bases, planeSrc, dWork, tau + ConvexInsetWeldFactor * dWork)) {
                if (is_cancelled())
                    return false;
                ConvexInsetFellBack = true;
                return false;
            }
            res = candidate;
            return true;
        }

        // the vertices of the fast result are at the distance d from the input, within slack (tau and the weld) and the rounding of the distance (64 ulp of the coordinate size):
        // not deeper than d + slack (nearest triangle) and not shallower than d - slack. The distance from a point of a convex solid to its boundary is concave, so its minimum
        // over a facet is at the facet's vertices and this lower bound is sufficient; the maximum can lie inside a facet, which convex_planes_not_too_deep covers.
        static bool convex_result_distances_ok(DMesh3 resWork, DMesh3 inputWork, double dWork, double slack)
        {
            var tree = new DMeshAABBTree3(inputWork, autoBuild: true);
            foreach (int vid in resWork.VertexIndices()) {
                Vector3d v = resWork.GetVertex(vid);
                tree.FindNearestTriangleByClosestPoint(v, out double dist);
                double ulpSlack = ExactPoint3.ScaleB(1.0, pow2_exp(Math.Max(1.0, max_abs(v))) - 46);
                if (!(dist <= dWork + slack + ulpSlack) || !(dist >= dWork - slack - ulpSlack))
                    return false;
            }
            return true;
        }

        // the facet of a plane is the inset of the faces it was made from, so every input vertex of those faces must lie within d + slack of the shifted plane (signed distance
        // along the facet's normal): a patch that bulges above its plane by the sag s is cut s too deep, and only an interior point of the facet, not its vertices, sees it
        static bool convex_planes_not_too_deep(Vector3d[] workVerts, Vector3d[] normals, double[] bases, List<int[]> planeSrc, double dWork, double slack)
        {
            for (int k = 0; k < normals.Length; ++k) {
                foreach (int v in planeSrc[k]) {
                    Vector3d p = workVerts[v];
                    double ulpSlack = ExactPoint3.ScaleB(1.0, pow2_exp(Math.Max(1.0, max_abs(p))) - 46);
                    // signed distance of p inside the shifted plane n . x = base - d
                    if (!(normals[k].Dot(p) - (bases[k] - dWork) <= dWork + slack + ulpSlack))
                        return false;
                }
            }
            return true;
        }

        // the polytope of the shifted face planes inside a box, as a mesh; clipEmpty if a plane left nothing
        DMesh3 clip_inset(Vector3d[] normals, double[] bases, double d, double maxCoord, double eps, out bool clipEmpty)
        {
            clipEmpty = false;
            var poly = ConvexPolyhedron.CreateBox(2 * maxCoord + 4 * d + 1);
            for (int step = 0; step < normals.Length; ++step) {
                if (is_cancelled())
                    return null;
                bool ok = poly.Clip(normals[step], bases[step] - d, eps);
                if (step == ConvexInsetFailClipAt) {
                    // (tests: a numerical failure of the cap loops, as Clip reports it: false with the faces gone, but not because every vertex was outside)
                    poly.Faces.Clear();
                    poly.LastClipAllOutside = false;
                    ok = false;
                }
                if (!ok) {
                    clipEmpty = poly.LastClipAllOutside;      // (else the cap loops failed numerically: not an empty inset)
                    return null;
                }
                // (welded after every plane: near an apex the rounded points of many planes differ by the noise of the input, and clipping them as distinct
                // vertices makes the cap loops inconsistent)
                weld_close_vertices(poly, ConvexInsetWeldFactor * d);
            }
            var dst = DMesh3.WithoutNormals();
            if (!poly.EmitScaled(dst, Vector3d.Zero, 1.0, 0.0))
                return null;
            return dst;
        }

        // merges the used vertices of poly that lie within rho of an earlier one (a grid of cells of size rho, first come first served in index order) and drops the
        // faces that then have fewer than three distinct vertices
        static void weld_close_vertices(ConvexPolyhedron poly, double rho)
        {
            var used = poly.CollectUsedVertexIndices();
            var remap = new int[poly.Verts.Count];
            for (int i = 0; i < remap.Length; ++i) remap[i] = i;
            var grid = new Dictionary<(long, long, long), List<int>>();
            foreach (int v in used) {
                Vector3d p = poly.Verts[v];
                long cx = (long)Math.Floor(p.x / rho), cy = (long)Math.Floor(p.y / rho), cz = (long)Math.Floor(p.z / rho);
                int found = -1;
                for (int dx = -1; dx <= 1 && found < 0; ++dx)
                    for (int dy = -1; dy <= 1 && found < 0; ++dy)
                        for (int dz = -1; dz <= 1 && found < 0; ++dz)
                            if (grid.TryGetValue((cx + dx, cy + dy, cz + dz), out List<int> reps))
                                foreach (int r in reps)
                                    if ((poly.Verts[r] - p).LengthSquared <= rho * rho) { found = r; break; }
                if (found >= 0) {
                    remap[v] = found;
                } else {
                    if (!grid.TryGetValue((cx, cy, cz), out List<int> own))
                        grid[(cx, cy, cz)] = own = new List<int>();
                    own.Add(v);
                }
            }
            var faces = new List<List<int>>(poly.Faces.Count);
            foreach (var face in poly.Faces) {
                var f = new List<int>(face.Count);
                foreach (int v in face) {
                    int r = remap[v];
                    if (f.Count == 0 || f[f.Count - 1] != r)
                        f.Add(r);
                }
                while (f.Count > 1 && f[f.Count - 1] == f[0])
                    f.RemoveAt(f.Count - 1);
                if (f.Count >= 3)
                    faces.Add(f);
            }
            poly.Faces = faces;
        }

        // closed connected manifold sphere (V - E + F = 2) whose every face has all vertices on its inner side or its plane, by exact Orient3d; false if the test
        // would need more than budget (faces times vertices) predicates
        static bool is_convex_sphere(Vector3d[] workVerts, List<Index3i> tris, List<long> edgeKeys, Dictionary<long, List<HalfEdgeInc>> edgeInc,
            List<int>[] vertTris, long budget, double tolerance)
        {
            int nt = tris.Count, nv = workVerts.Length;
            int usedVerts = 0;
            for (int v = 0; v < nv; ++v)
                if (vertTris[v].Count > 0)
                    usedVerts++;
            if (usedVerts < 4 || (long)nt * usedVerts > budget)
                return false;
            // manifold: every edge has two faces that run opposite ways
            foreach (long key in edgeKeys) {
                var inc = edgeInc[key];
                if (inc.Count != 2 || !(inc[0].u == inc[1].v && inc[0].v == inc[1].u))
                    return false;
            }
            if (usedVerts - edgeKeys.Count + nt != 2)
                return false;
            // connected, over the edges
            var parent = new int[nt];
            for (int i = 0; i < nt; ++i) parent[i] = i;
            foreach (long key in edgeKeys)
                dsu_union(parent, edgeInc[key][0].tri, edgeInc[key][1].tri);
            int root = dsu_find(parent, 0);
            for (int i = 1; i < nt; ++i)
                if (dsu_find(parent, i) != root)
                    return false;
            // exact convexity: no vertex on the outer side of any face
            var used = new List<int>(usedVerts);
            for (int v = 0; v < nv; ++v)
                if (vertTris[v].Count > 0)
                    used.Add(v);
            for (int t = 0; t < nt; ++t) {
                Index3i f = tris[t];
                Vector3d a = workVerts[f.a], b = workVerts[f.b], c = workVerts[f.c];
                foreach (int v in used) {
                    if (v == f.a || v == f.b || v == f.c)
                        continue;
                    if (ExactPredicates.Orient3d(a, b, c, workVerts[v]) > 0) {
                        if (!(tolerance > 0))
                            return false;
                        // the distance of the vertex outside the face plane, from the unit normal; its rounding is at most 8 u |v - a| (the cross product, the length and the
                        // quotient, each a few ulps of the sizes involved, u = 2^-53), added to it so that a true distance above the tolerance is never accepted
                        Vector3d nn = (b - a).Cross(c - a);
                        double len = nn.Length;
                        Vector3d va = workVerts[v] - a;
                        if (!(len > 0) || nn.Dot(va) / len + 8 * 1.1102230246251565e-16 * va.Length > tolerance)
                            return false;
                    }
                }
            }
            return true;
        }
    }
}
