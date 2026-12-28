// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
namespace g3
{
    // Open borders without constraints (KeepOpenBorders, #4590). Smoothing moves a border vertex towards its neighbours, which all lie on the inner side, and a collapse of the
    // edge from it inwards may remove it, so the mesh shrank at its border in every pass. The rule is that of the uniform remeshing of the pmp library (MIT license; the
    // rule, no code): border vertices stay in place and before the vertices inside, border edges are split and collapsed as the others
    public partial class Remesher
    {
        // the border turns by more than 45 degrees at a corner
        const double CosBorderCorner = 0.70710678118654752;

        // 0: inside, or held by a constraint of the caller; 1: on an open border; 2: at a corner of the border, or where it passes more than once
        int border_rank(int vid)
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
    }
}
