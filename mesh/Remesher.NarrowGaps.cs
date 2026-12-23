// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;

namespace g3
{
    // KeepNarrowGaps (#2229): smoothing within the tangent plane, and no collapse that bends the surface around it
    public partial class Remesher
    {
        // cosine of 20 degrees: the largest turn of a triangle in a collapse with KeepNarrowGaps
        const double CosMaxCollapseTurn = 0.93969262078590838;

        // CustomSmoothF, or the weights of SmoothType, with KeepNarrowGaps without the part of the move along the vertex normal
        private protected Func<DMesh3, int, double, Vector3d> smoothing_function()
        {
            if (CustomSmoothF != null)
                return CustomSmoothF;
            Func<DMesh3, int, double, Vector3d> smooth = SmoothType == SmoothTypes.MeanValue ? MeshUtil.MeanValueSmooth
                : SmoothType == SmoothTypes.Cotan ? MeshUtil.CotanSmooth : (Func<DMesh3, int, double, Vector3d>)MeshUtil.UniformSmooth;
            if (!KeepNarrowGaps)
                return smooth;
            return (mesh, vid, t) => {
                Vector3d p = mesh.GetVertex(vid), move = smooth(mesh, vid, 1) - p, n = MeshNormals.QuickCompute(mesh, vid);
                return p + t * (move - n.Dot(move) * n);
            };
        }

        // a collapse that moves v onto its neighbour other, at p, would turn a triangle of v by more than 20 degrees (a triangle that is flat before or after has no
        // direction; collapse_creates_flat looks at those)
        internal bool collapse_turns_triangle(int v, int other, ref Vector3d p)
        {
            foreach (int tid in mesh.VtxTrianglesItr(v)) {
                Index3i t = mesh.GetTriangle(tid);
                if (t.a == other || t.b == other || t.c == other)
                    continue;
                Vector3d a = mesh.GetVertex(t.a), b = mesh.GetVertex(t.b), c = mesh.GetVertex(t.c);
                Vector3d before = (b - a).Cross(c - a);
                if (t.a == v) a = p; else if (t.b == v) b = p; else c = p;
                Vector3d after = (b - a).Cross(c - a);
                if (before.Dot(after) < CosMaxCollapseTurn * before.Length * after.Length)
                    return true;
            }
            return false;
        }
    }
}
