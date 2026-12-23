// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;

namespace g3
{
    // KeepNarrowGaps (#2229): smoothing within the tangent plane, and no collapse or flip that bends the surface around it
    public partial class Remesher
    {
        // cosine of 20 degrees: the largest turn of a triangle in a collapse with KeepNarrowGaps
        const double CosMaxCollapseTurn = 0.93969262078590838;
        // cosine of 30 degrees: the largest turn of a triangle in a flip with KeepNarrowGaps
        public static bool MeasureOldFlips = false;     // MEASUREMENT BRANCH ONLY
        const double CosMaxFlipTurn = 0.86602540378443865;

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

        // the flip of edge ab (opposite vertices c in t0 and d) would create a triangle that turns by more than 30 degrees from both old ones, eg one that cuts
        // the corner of a held rim: its two rim edges stay, so the triangle over them lies on the wrong side of the face beyond the rim. (A flat triangle has no
        // direction: if both old ones are flat, or the new one is, this says nothing.)
        internal bool flip_turns_triangle(int a, int b, int c, int d, int t0)
        {
            if (MeasureOldFlips) return false;
            IndexUtil.orient_tri_edge(ref a, ref b, mesh.GetTriangle(t0));
            Vector3d vA = mesh.GetVertex(a), vB = mesh.GetVertex(b), vC = mesh.GetVertex(c), vD = mesh.GetVertex(d);
            Vector3d old0 = (vB - vA).Cross(vC - vA), old1 = (vA - vB).Cross(vD - vB);
            return turns_from_both((vD - vC).Cross(vB - vC), old0, old1) || turns_from_both((vC - vD).Cross(vA - vD), old0, old1);
        }

        static bool turns_from_both(Vector3d n, Vector3d old0, Vector3d old1)
        {
            n = by_largest_component(n);
            old0 = by_largest_component(old0);
            old1 = by_largest_component(old1);
            double limit0 = CosMaxFlipTurn * n.Length * old0.Length, limit1 = CosMaxFlipTurn * n.Length * old1.Length;
            return (limit0 > 0 || limit1 > 0) && (limit0 > 0 && n.Dot(old0) >= limit0) == false && (limit1 > 0 && n.Dot(old1) >= limit1) == false;
        }

        // (the products of two triangle normals underflow or overflow beyond edge lengths of about 2^-269 and 2^255; divided, a 2^k scaled mesh gives the same bits)
        static Vector3d by_largest_component(Vector3d n)
        {
            double m = n.MaxAbs;
            return m > 0 ? n / m : n;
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
                Vector3d before = by_largest_component((b - a).Cross(c - a));
                if (t.a == v) a = p; else if (t.b == v) b = p; else c = p;
                Vector3d after = by_largest_component((b - a).Cross(c - a));
                if (before.Dot(after) < CosMaxCollapseTurn * before.Length * after.Length)
                    return true;
            }
            return false;
        }
    }
}
