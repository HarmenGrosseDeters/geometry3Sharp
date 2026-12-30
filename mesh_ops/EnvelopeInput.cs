// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Linq;
using g3;

namespace gs
{
    /// <summary>
    /// What the improvement asks of the input alone: its search tree, the two ways to ask whether a face stays within the envelope, and the points on the creases of thin walls and slits (EnvelopeThinGuard). It depends on
    /// nothing else, so it is made while the input is simplified. Read only once made.
    /// </summary>
    internal sealed class EnvelopeInput
    {
        public readonly DMeshAABBTree3 Tree;
        public readonly TriangleDeviationBounds Bounds, Plain;      // (Plain decides; Bounds says the same sooner where it can: TriangleDeviationBounds.IsWithinAs)
        public readonly Vector3d[] Thin; public readonly bool[] Buried;       // (points at thin places; Buried: inside the solid)

        public EnvelopeInput(DMesh3 input, double eps)
        {
            Tree = new DMeshAABBTree3(input, true); Tree.FastWindingNumber(Vector3d.Zero);
            Plain = new TriangleDeviationBounds(input) { PatchBound = true }; Bounds = new TriangleDeviationBounds(input) { PatchBound = true }; Bounds.UseOneLook(); Bounds.FlatFirst = Bounds.PrepareFlatRegions(eps);
            thin_places(input, Tree, eps, out Thin, out Buried);
        }

        static void thin_places(DMesh3 input, DMeshAABBTree3 tree, double eps, out Vector3d[] at, out bool[] buried)
        {
            double r = 2 * eps, apart = 5 * eps;
            // is there a wall or gap thinner than 4 eps at a point of a triangle: no ball of radius 2 eps touches it from this side or that
            bool thin(int t, in Vector3d p) { Vector3d n = input.GetTriNormal(t); return n.LengthSquared > 0.5 && (tree.FindNearestTriangle(p + r * n, out _, 0.99 * r) != DMesh3.InvalidID || tree.FindNearestTriangle(p - r * n, out _, 0.99 * r) != DMesh3.InvalidID); }
            // (at a crease no ball fits into the corner itself: the triangles beside it are asked a little away from it)
            bool thin_beside(int t, in Vector3d p)
            {
                Vector3d c = input.GetTriCentroid(t); double l = c.Distance(p), away = 2.5 * r; return thin(t, l <= away ? c : p + (away / l) * (c - p));
            }
            bool both(in Vector3d p, int t) { Vector3d n = 0.05 * eps * input.GetTriNormal(t); return Math.Abs(tree.FastWindingNumber(p + n)) > 0.5 && Math.Abs(tree.FastWindingNumber(p - n)) > 0.5; }
            var points = new List<Vector3d>(); var hidden = new List<bool>(); var cells = new Dictionary<(long, long, long), List<int>>();
            void take(in Vector3d p, int t)
            {
                (long x, long y, long z) = ((long)Math.Floor(p.x / apart), (long)Math.Floor(p.y / apart), (long)Math.Floor(p.z / apart));
                for (long i = -1; i <= 1; ++i) for (long j = -1; j <= 1; ++j) for (long k = -1; k <= 1; ++k) if (cells.TryGetValue((x + i, y + j, z + k), out var l)) foreach (int s in l) if (points[s].Distance(p) < apart) return;
                if (!cells.TryGetValue((x, y, z), out var own)) cells[(x, y, z)] = own = new List<int>();
                own.Add(points.Count); points.Add(p); hidden.Add(both(p + 1e-3 * (input.GetTriCentroid(t) - p), t));
            }
            var creases = new List<int>(); var ends = new Dictionary<int, int>();
            foreach (int e in input.EdgeIndices()) {
                Index2i t = input.GetEdgeT(e); if (t.b == DMesh3.InvalidID || input.GetTriNormal(t.a).Dot(input.GetTriNormal(t.b)) > 0.98) continue;       // (an open rim ends no solid)
                creases.Add(e); Index2i v = input.GetEdgeV(e); foreach (int u in new[] { v.a, v.b }) ends[u] = ends.TryGetValue(u, out int n) ? n + 1 : 1;
            }
            // corners first, then the other vertices of creases, then points along them
            foreach (var (v, n) in ends.OrderBy(x => x.Value == 2).ThenBy(x => x.Key).Select(x => (x.Key, x.Value))) { Vector3d p = input.GetVertex(v); foreach (int t in input.VtxTrianglesItr(v)) if (thin_beside(t, p)) { take(p, t); break; } }
            foreach (int e in creases) {
                Index2i v = input.GetEdgeV(e), t = input.GetEdgeT(e); Vector3d a = input.GetVertex(v.a), b = input.GetVertex(v.b); int n = (int)(a.Distance(b) / apart);
                for (int i = 1; i <= n; ++i) { Vector3d p = Vector3d.Lerp(a, b, i / (n + 1.0)); if (thin_beside(t.a, p)) take(p, t.a); else if (thin_beside(t.b, p)) take(p, t.b); }
            }
            at = points.ToArray(); buried = hidden.ToArray();
        }
    }
}
