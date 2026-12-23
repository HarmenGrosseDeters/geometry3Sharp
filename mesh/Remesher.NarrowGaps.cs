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
        const double CosMaxFlipTurn = 0.86602540378443865;
        // the normals of two sides that meet in a knife edge (KeepNarrowGaps): more than about 154 degrees apart
        const double CosKnifeEdge = -0.9;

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
                Vector3d p = mesh.GetVertex(vid), n = MeshNormals.QuickCompute(mesh, vid, out bool oneWay);
                // (the normal of a knife edge is an average of two opposite ones and says nothing: the move would go inwards, through one of the sides)
                if (oneWay == false && on_knife_edge(mesh, vid))
                    return p;
                Vector3d move = smooth(mesh, vid, 1) - p;
                return p + t * (move - n.Dot(move) * n);
            };
        }

        // vid is on a knife edge, where the two sides of a part meet at less than about 26 degrees (the rim of a flat lens, a trailing edge): the sides around
        // it lie over each other, and the edge goes on at both ends. The second condition tells it from a vertex that was pushed over its neighbours, which
        // has the same ring, but whose neighbours lie in one sheet: smoothing has to move that one back
        public static bool MeasureOldKnife = false;     // MEASUREMENT BRANCH ONLY
        internal static bool on_knife_edge(DMesh3 mesh, int vid)
        {
            if (MeasureOldKnife || sides_overlap(mesh, vid) == false)
                return false;
            int n = 0;
            foreach (int eid in mesh.VtxEdgesFast(vid)) {
                Index2i ev = mesh.GetEdgeV(eid);
                if (is_folded_edge(mesh, eid) && sides_overlap(mesh, ev.a == vid ? ev.b : ev.a))
                    n++;
            }
            return n >= 2;
        }

        // the two triangles of the edge have nearly opposite normals
        internal static bool is_folded_edge(DMesh3 mesh, int eid)
        {
            Index2i et = mesh.GetEdgeT(eid);
            if (et.b == DMesh3.InvalidID)
                return false;
            Vector3d n0 = triangle_direction(mesh, et.a), n1 = triangle_direction(mesh, et.b);
            return n0.Dot(n1) < CosKnifeEdge * n0.Length * n1.Length;
        }

        static Vector3d triangle_direction(DMesh3 mesh, int tid)
        {
            Index3i t = mesh.GetTriangle(tid);
            Vector3d a = mesh.GetVertex(t.a);
            return by_largest_component((mesh.GetVertex(t.b) - a).Cross(mesh.GetVertex(t.c) - a));
        }

        // seen along the normal of the largest triangle of vid, one of the others is seen from behind, and the ring of vid does not go around it: the two sides
        // cover the same directions
        static bool sides_overlap(DMesh3 mesh, int vid)
        {
            Vector3d p = mesh.GetVertex(vid), normal = Vector3d.Zero, first = Vector3d.Zero;
            double scale = 0, largest = 0;
            foreach (int nbr in mesh.VtxVerticesFast(vid))
                scale = Math.Max(scale, (mesh.GetVertex(nbr) - p).MaxAbs);
            if (!(scale > 0))
                return false;
            foreach (int tid in mesh.VtxTrianglesFast(vid)) {
                ring_edge(mesh, tid, vid, ref p, scale, out Vector3d a, out Vector3d b);
                Vector3d n = a.Cross(b);
                double area = n.LengthSquared;
                if (area > largest) {
                    largest = area;
                    normal = n;
                    first = a;
                }
            }
            if (!(largest > 0))
                return false;
            bool behind = false;
            foreach (int tid in mesh.VtxTrianglesFast(vid)) {
                ring_edge(mesh, tid, vid, ref p, scale, out Vector3d a, out Vector3d b);
                Vector3d n = a.Cross(b);
                if (n.Dot(normal) < CosKnifeEdge * n.Length * Math.Sqrt(largest)) {
                    behind = true;
                    break;
                }
            }
            if (behind == false || mesh.IsBoundaryVertex(vid))
                return false;
            // how often the ring goes around vid: its signed crossings of a ray in the plane
            Vector3d up = normal.Cross(first);
            int turns = 0;
            foreach (int tid in mesh.VtxTrianglesFast(vid)) {
                ring_edge(mesh, tid, vid, ref p, scale, out Vector3d a, out Vector3d b);
                bool below = up.Dot(a) < 0;
                if (below == up.Dot(b) < 0)
                    continue;
                double side = normal.Dot(a.Cross(b));
                if (below && side > 0)
                    turns++;
                else if (below == false && side < 0)
                    turns--;
            }
            return turns == 0;
        }

        // the edge of triangle tid opposite vid, relative to vid (at p) and divided by scale
        static void ring_edge(DMesh3 mesh, int tid, int vid, ref Vector3d p, double scale, out Vector3d a, out Vector3d b)
        {
            Index3i t = mesh.GetTriangle(tid);
            int va = t.a == vid ? t.b : t.b == vid ? t.c : t.a, vb = t.a == vid ? t.c : t.b == vid ? t.a : t.b;
            a = (mesh.GetVertex(va) - p) / scale;
            b = (mesh.GetVertex(vb) - p) / scale;
        }

        // the flip of edge ab (opposite vertices c and d) would create a triangle that turns by more than 30 degrees from both old ones, eg one that cuts
        // the corner of a held rim: its two rim edges stay, so the triangle over them lies on the wrong side of the face beyond the rim. (A flat triangle has no
        // direction: if both old ones are flat, or the new one is, this says nothing.)
        internal bool flip_turns_triangle(int a, int b, int c, int d)
        {
            Vector3d vA = mesh.GetVertex(a), vB = mesh.GetVertex(b), vC = mesh.GetVertex(c), vD = mesh.GetVertex(d);
            // (all four normals change their sign if t0 has the edge as ba)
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
