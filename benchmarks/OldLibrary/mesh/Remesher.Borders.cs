// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;

namespace g3
{
    // Open borders without constraints (KeepOpenBorders, #4590). Smoothing moves a border vertex towards its neighbours, which all lie on the inner side, and a collapse of the
    // edge from it inwards may remove it, so the mesh shrank at its border in every pass. The rule is that of the uniform remeshing of the pmp library (MIT license; the
    // rule, no code): border vertices stay in place and before the vertices inside, border edges are split and collapsed as the others
    public partial class Remesher
    {
        // the border turns by more than 45 degrees at a corner
        const double CosBorderCorner = 0.70710678118654752;

        // a collapse moves the border, or a crease, by at most this part of MinEdgeLength; a bend beyond that keeps its short edges
        const double MaxCut = 0.2;

        // 0: inside, or held by a constraint of the caller; 1: on an open border; 2: at a corner of the border, or where it passes more than once
        internal int border_rank(int vid)
        {
            if (mesh.IsBoundaryVertex(vid) == false)
                return 0;
            if (constraints != null) {
                VertexConstraint c = constraints.GetVertexConstraint(vid);
                if (c.Fixed || c.Target != null)
                    return 0;
            }
            Vector3d p = mesh.GetVertex(vid), first = Vector3d.Zero, second = Vector3d.Zero;
            int count = 0;
            foreach (int eid in mesh.VtxEdgesFast(vid)) {
                if (mesh.IsBoundaryEdge(eid) == false)
                    continue;
                Index2i ev = mesh.GetEdgeV(eid);
                Vector3d d = mesh.GetVertex(ev.a == vid ? ev.b : ev.a) - p;
                if (++count == 1) first = d; else second = d;
            }
            // (relative to the lengths: the same at every scale)
            return count == 2 && -first.Dot(second) >= CosBorderCorner * first.Length * second.Length ? 1 : 2;
        }

        // How far (squared) the border, or the creases, move away from their vertex gone when that is collapsed onto its neighbour keep: each piece from gone to a next
        // vertex on them then runs to keep
        internal double cut_squared(int gone, int keep, bool border)
        {
            Vector3d p = mesh.GetVertex(gone), end = mesh.GetVertex(keep);
            double cut = 0;
            foreach (int eid in mesh.VtxEdgesFast(gone)) {
                if (border ? mesh.IsBoundaryEdge(eid) == false : bent_edge_side(mesh, eid, CosCrease, out _) == 0)
                    continue;
                Index2i ev = mesh.GetEdgeV(eid);
                int w = ev.a == gone ? ev.b : ev.a;
                if (w == keep)
                    continue;
                // (Segment3d normalizes with a fixed limit, so not at every scale)
                Vector3d start = mesh.GetVertex(w), along = end - start;
                double length2 = along.LengthSquared, share = length2 > 0 ? MathUtil.Clamp((p - start).Dot(along) / length2, 0, 1) : 0;
                cut = Math.Max(cut, (start + share * along).DistanceSquared(p));
            }
            return cut;
        }

        // Border vertex gone is collapsed onto its border neighbour keep: the border then runs straight from the next border vertex w to keep, and the mesh gains or loses the
        // triangle w, gone, keep. True if another border vertex lies in it: that piece of border would be cut, by a filled notch or by a hole opened to the side.
        // (On a flat sheet the test is complete: border that enters the triangle can leave it only where it came in, so it has a vertex there)
        internal bool border_would_cross(int gone, int keep)
        {
            Vector3d a = mesh.GetVertex(gone), b = mesh.GetVertex(keep);
            foreach (int eid in mesh.VtxEdgesFast(gone)) {
                if (mesh.IsBoundaryEdge(eid) == false)
                    continue;
                Index2i ev = mesh.GetEdgeV(eid);
                int w = ev.a == gone ? ev.b : ev.a;
                if (w == keep)
                    continue;
                Vector3d c = mesh.GetVertex(w), n = (b - a).Cross(c - a);
                double size2 = Math.Max(a.DistanceSquared(b), Math.Max(a.DistanceSquared(c), b.DistanceSquared(c)));
                if (n.LengthSquared > 1e-16 * size2 * size2         // (else straight on)
                        && border_vertex_in(ref a, ref b, ref c, ref n, BorderCrossingHeight * BorderCrossingHeight * size2 * n.LengthSquared, gone, keep, w))
                    return true;
            }
            return false;
        }

        // Where the projection may move a free border vertex: only out of the plane of the surface around it. A border that a collapse has cut short lies beside the old
        // one, and its vertices would be pulled back sideways, through a piece of border that has been cut short there too
        internal Vector3d projected_border_place(int vid, Vector3d p)
        {
            if (KeepOpenBorders == false || MeshIsClosed || border_rank(vid) == 0)
                return p;
            Vector3d a = mesh.GetVertex(vid), n = MeshNormals.QuickCompute(mesh, vid);
            return a + n.Dot(p - a) * n;
        }

        // (how far beside the plane of the triangle a border vertex counts, as a part of the longest side: a bent sheet is not quite flat there)
        const double BorderCrossingHeight = 0.1;
        const double BorderTouch = 1e-3;

        bool border_vertex_in(ref Vector3d a, ref Vector3d b, ref Vector3d c, ref Vector3d n, double height2, int va, int vb, int vc)
        {
            Vector3d normal = n;
            if (borderVertices == null)
                find_border_vertices();
            Vector3d inA = n.Cross(b - a), inB = n.Cross(c - b), inC = n.Cross(a - c);
            // (a vertex on the new border counts too: two borders on one line touch)
            double touch = -BorderTouch * Math.Sqrt(height2) / BorderCrossingHeight;       // (longest side times length of n)
            double leastA = touch * a.Distance(b), leastB = touch * b.Distance(c), leastC = touch * c.Distance(a);
            AxisAlignedBox3d box = new AxisAlignedBox3d(a, a);
            box.Contain(b);
            box.Contain(c);
            box.Expand(BorderCrossingHeight * box.MaxDim);
            Vector3i lo = border_cell(box.Min), hi = border_cell(box.Max);
            if ((hi.x - lo.x + 1.0) * (hi.y - lo.y + 1.0) * (hi.z - lo.z + 1.0) > borderVertices.Count) {     // (a very long border edge)
                foreach (List<int> cell in borderVertices.Values)
                    if (any_in(cell, ref a, ref b, ref c))
                        return true;
                return false;
            }
            for (int x = lo.x; x <= hi.x; ++x)
                for (int y = lo.y; y <= hi.y; ++y)
                    for (int z = lo.z; z <= hi.z; ++z) {
                        List<int> cell;
                        if (borderVertices.TryGetValue(new Vector3i(x, y, z), out cell) && any_in(cell, ref a, ref b, ref c))
                            return true;
                    }
            return false;

            bool any_in(List<int> cell, ref Vector3d pa, ref Vector3d pb, ref Vector3d pc)
            {
                foreach (int v in cell) {
                    if (v == va || v == vb || v == vc || mesh.IsVertex(v) == false)
                        continue;
                    Vector3d p = mesh.GetVertex(v);
                    if (inA.Dot(p - pa) < leastA || inB.Dot(p - pb) < leastB || inC.Dot(p - pc) < leastC)
                        continue;
                    double h = normal.Dot(p - pa);
                    if (h * h <= height2 && mesh.IsBoundaryVertex(v))
                        return true;
                }
                return false;
            }
        }

        // the border vertices by place. Found when a pass first needs them; a split adds its new one, and those that are gone stay in it
        internal Dictionary<Vector3i, List<int>> borderVertices;
        double borderCellSize;

        Vector3i border_cell(Vector3d p)
        {
            return new Vector3i(border_index(p.x), border_index(p.y), border_index(p.z));
        }
        int border_index(double x) { return (int)MathUtil.Clamp(Math.Floor(x / borderCellSize), -1e9, 1e9); }

        void find_border_vertices()
        {
            borderVertices = new Dictionary<Vector3i, List<int>>();
            borderCellSize = MaxEdgeLength;
            foreach (int v in mesh.VertexIndices())
                if (mesh.IsBoundaryVertex(v))
                    add_border_vertex(v);
        }

        void add_border_vertex(int v)
        {
            if (borderVertices == null)
                return;
            Vector3i at = border_cell(mesh.GetVertex(v));
            List<int> cell;
            if (borderVertices.TryGetValue(at, out cell) == false)
                borderVertices[at] = cell = new List<int>();
            cell.Add(v);
        }
    }
}
