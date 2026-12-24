// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Threading;
using g3;

namespace gs
{
    // MeshMiteredOffset, the filling pieces at nearly flat vertices (#2363).
    public partial class MeshMiteredOffset
    {
        // the least |n . e| of a face normal n against a unit edge e of the face that counts as a face that does not lie in its offset plane (the rounding of a normal is about 1e-16)
        const double FlatVertexMismatch = 1e-12;

        // the points between the two corners of the convex edge are used up to this multiple of the distance of the farther corner (d, or a little more at a shifted plane) from the vertex (two faces at 0.16 degrees; the hole needs nearly coplanar faces)
        const double FlatVertexReach = 1 + 1e-6;

        // no cells at a vertex of an open sheet with a rim nearer than this multiple of d (the largest distance of a corner: d and the shift of a plane, at most 1e-3 d)
        const double FlatVertexRimClearance = 1.002;

        /// <summary> the faces around a vertex have at most two offset planes, so that it has no corner polyhedron </summary>
        static bool on_two_planes(List<int> umb, Vector3d[] normal, int[] patchId)
        {
            int a = umb[0], b = -1;
            foreach (int t in umb) {
                if (is_same_offset_plane(patchId[a], normal[a], patchId[t], normal[t]) || (b >= 0 && is_same_offset_plane(patchId[b], normal[b], patchId[t], normal[t])))
                    continue;
                if (b >= 0)
                    return false;
                b = t;
            }
            return true;
        }

        /// <summary>
        /// (#2363) The cells that close the hole over a vertex with one convex edge, or on a crease of two planes, where nearly coplanar faces share one plane. The faces of a patch take its mean normal, so their
        /// edges are no longer perpendicular to it (by up to 1e-5 or so), and the two prisms at an edge are shifted along the edge against each other. The wedge of the convex edge ends at the
        /// vertex, and between its end and the prisms of the other faces a hole as deep as d and about 1e-5 d wide stays open. (With two convex edges or more the corner polyhedron fills it. Two
        /// convex edges between only two planes, a vertex on a straight crease, have no such polyhedron, and the hole between the ends of the two wedges is closed in the same way.)
        /// The hole lies in the cone from the vertex v over the polygon of the points v + d n of the faces around it (docs/design/MITERED_OFFSET_ALGORITHM.md, P2). The cells are the
        /// tetrahedra of v and a fan of that polygon. The corners are at d from v (a shifted plane, <see cref="PatchPlanes"/>, as far as its prisms) and the points of the wedge at most
        /// <see cref="FlatVertexReach"/> times that, so the cells stay inside the ball around v. The offset contains it, except near the rim of
        /// an open sheet, where the caller asks for no cells. Returns the number of cells
        /// </summary>
        static int append_flat_vertex_cells(DMesh3 dst, int v, List<int> umb, Vector3d[] verts, List<Index3i> tris, Vector3d[] normal, int[] patchId, double side, double d,
            PatchPlanes planes, List<ConvexEdgeInfo> convexEdges, List<int> triCounts, ref double reach)
        {
            // the faces in their order around v
            var byFirst = new Dictionary<int, int>(umb.Count);
            foreach (int t in umb) {
                int k = tris[t].a == v ? 0 : tris[t].b == v ? 1 : 2;
                byFirst[tris[t][(k + 1) % 3]] = t;
            }
            if (byFirst.Count != umb.Count)
                return 0;
            var around = new List<int>(umb.Count);
            bool mismatch = false;
            for (int t = umb[0]; around.Count < umb.Count;) {
                around.Add(t);
                int k = tris[t].a == v ? 0 : tris[t].b == v ? 1 : 2;
                int w = tris[t][(k + 2) % 3];
                if (byFirst.TryGetValue(w, out int next) == false)
                    return 0;       // (an open umbrella)
                Vector3d e = verts[w] - verts[v];
                double tol = FlatVertexMismatch * e.Length;
                if (is_same_offset_plane(patchId[t], normal[t], patchId[next], normal[next]) == false && (Math.Abs(normal[t].Dot(e)) > tol || Math.Abs(normal[next].Dot(e)) > tol))
                    mismatch = true;
                t = next;
                if (t == umb[0] && around.Count < umb.Count)
                    return 0;
            }
            if (mismatch == false)
                return 0;
            // the convex edges: the faces on the two sides of each follow each other around v
            int second = -1;
            var edgeBefore = new Dictionary<int, ConvexEdgeInfo>(convexEdges.Count);
            foreach (ConvexEdgeInfo c in convexEdges)
                for (int i = 0; i < around.Count; ++i) {
                    int t = around[i], next = around[(i + 1) % around.Count];
                    if ((c.triA == t && c.triB == next) || (c.triA == next && c.triB == t)) { second = (i + 1) % around.Count; edgeBefore[second] = c; }
                }
            if (second < 0)
                return 0;
            // the corner of each prism over v, bit for bit, one per plane; from the plane after a convex edge around to that edge, whose two corners come last
            Vector3d corner(int t)
            {
                if (planes != null && planes.Has(patchId[t])) return planes.Shift(verts[v], normal[t], patchId[t], side, d);
                Vector3d off = d * normal[t];
                return side > 0 ? verts[v] + off : verts[v] - off;
            }
            var top = new List<Vector3d>(around.Count + 2);
            for (int i = 1; i <= around.Count; ++i) {
                int t = around[(second + i) % around.Count], prev = around[(second + i - 1) % around.Count];
                if (is_same_offset_plane(patchId[t], normal[t], patchId[prev], normal[prev]))
                    continue;
                if (edgeBefore.TryGetValue((second + i) % around.Count, out ConvexEdgeInfo edge)) {
                    // between them the other points of the wedge's end at v: the cells share that polygon with the wedge, else a gap of an ulp stays between the two
                    Vector3d p0 = corner(prev), p1 = corner(t);
                    var between = new List<Vector3d>(2);
                    double reachAt = FlatVertexReach * Math.Max(d, Math.Max((p0 - verts[v]).Length, (p1 - verts[v]).Length));
                    // (a wedge that was clipped at its ends and has no shifted plane keeps no record of its points)
                    Vector3d[] end = edge.ends != null || edge.profileWorkOffsets != null ? edge.WorkPointsAt(v, verts[v]) : Array.Empty<Vector3d>();
                    foreach (Vector3d q in end)
                        if (q != verts[v] && q != p0 && q != p1 && (q - verts[v]).Length <= reachAt) between.Add(q);
                    between.Sort((x, y) => (x - p0).Dot(p1 - p0).CompareTo((y - p0).Dot(p1 - p0)));
                    top.AddRange(between);
                }
                top.Add(corner(t));
            }
            if (top.Count < 3)
                return 0;
            int cells = 0;
            for (int i = 1; i + 1 < top.Count; ++i) {
                Vector3d a = top[0], b = top[i], c = top[i + 1];
                int o = ExactPredicates.Orient3d(a, b, c, verts[v]);
                if (o == 0)
                    continue;
                if (o > 0) { Vector3d x = b; b = c; c = x; }
                int iv = dst.AppendVertex(verts[v]), ia = dst.AppendVertex(a), ib = dst.AppendVertex(b), ic = dst.AppendVertex(c);
                dst.AppendTriangle(ia, ib, ic);
                dst.AppendTriangle(ib, ia, iv);
                dst.AppendTriangle(ic, ib, iv);
                dst.AppendTriangle(ia, ic, iv);
                // (the exact test above proves the orientation; is_strictly_positive_polyhedron can fail for so thin a cell, because its rounded centroid can lie outside)
                if (triCounts != null) triCounts.Add(4);
                reach = Math.Max(reach, Math.Max((a - verts[v]).Length, Math.Max((b - verts[v]).Length, (c - verts[v]).Length)) / d);
                cells++;
            }
            return cells;
        }
    }
}
