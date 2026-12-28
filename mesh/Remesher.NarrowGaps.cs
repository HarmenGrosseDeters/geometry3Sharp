// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;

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
        // cosine of 45 degrees: the smallest bend of a crease whose vertices only move along it (KeepNarrowGaps)
        const double CosCrease = 0.70710678118654752;

        // the three rules added when KeepNarrowGaps became the default (2026-12-23): at a flip, on a knife edge and on a crease. The remeshed copy of QuadRemesher
        // (RemeshedCopyKeepsWalls) was measured without them and is made without them
        internal bool GapRulesAtBends = true;

        // CustomSmoothF, or the weights of SmoothType, with KeepNarrowGaps without the part of the move along the vertex normal
        private protected Func<DMesh3, int, double, Vector3d> smoothing_function()
        {
            if (CustomSmoothF != null)
                return CustomSmoothF;
            Func<DMesh3, int, double, Vector3d> smooth = SmoothType == SmoothTypes.MeanValue ? MeshUtil.MeanValueSmooth
                : SmoothType == SmoothTypes.Cotan ? MeshUtil.CotanSmooth : (Func<DMesh3, int, double, Vector3d>)MeshUtil.UniformSmooth;
            if (!KeepNarrowGaps)
                return smooth;
            if (!GapRulesAtBends)
                return (mesh, vid, t) => {
                    Vector3d p = mesh.GetVertex(vid), move = smooth(mesh, vid, 1) - p, n = MeshNormals.QuickCompute(mesh, vid);
                    return p + t * (move - n.Dot(move) * n);
                };
            return (mesh, vid, t) => {
                Vector3d p = mesh.GetVertex(vid);
                var fan = new NormalFan(mesh, vid);
                bool folded = false, crease = fan.IsFlat == false && on_crease(mesh, vid, out folded);
                // (a knife edge stays: at a rim that bends, a move along it goes outwards or inwards all the same)
                if (folded && on_knife_edge(mesh, vid))
                    return p;
                if (crease == false) {
                    Vector3d m = smooth(mesh, vid, 1) - p;
                    return p + t * (m - fan.Normal.Dot(m) * fan.Normal);
                }
                return p + t * fan.RemoveNormalParts(smooth(mesh, vid, 1) - p);
            };
        }

        // the directions in which a vertex would leave one of its triangles: the sum of area * n * n^T over them. Its large eigenvalues belong to the normal of a
        // smooth place, to both normals of a crease and to all directions of a corner. The mean normal alone is not enough: at a crease it lies between the two
        // faces, and a move across it leaves the body beside one of them (two boxes with a narrow gap crossed each other)
        internal readonly struct NormalFan
        {
            // eigenvalues above this share of the largest count: two equal faces that meet at more than about 20 degrees
            const double MinShare = 0.03;
            [ThreadStatic] static List<int> ringTriangles;
            [ThreadStatic] static Vector3d[] ringNormals;
            readonly double xx, xy, xz, yy, yz, zz;
            // the mean normal (bit for bit that of MeshNormals.QuickCompute)
            public readonly Vector3d Normal;
            // no second direction counts and no triangle is seen from behind: only Normal is a direction to stay away from
            public readonly bool IsFlat;

            public NormalFan(DMesh3 mesh, int vid)
            {
                xx = xy = xz = yy = yz = zz = 0;
                Vector3d a = Vector3d.Zero, b = Vector3d.Zero, c = Vector3d.Zero;
                Vector3d sum = Vector3d.Zero, first = Vector3d.Zero;
                List<int> tris = ringTriangles ??= new List<int>();
                tris.Clear();
                mesh.GetVtxTrianglesFast(vid, tris);
                tris.Sort();
                if (ringNormals == null || ringNormals.Length < tris.Count)
                    ringNormals = new Vector3d[tris.Count + 16];
                Vector3d[] normals = ringNormals;
                for (int i = 0; i < tris.Count; ++i) {
                    mesh.GetTriVertices(tris[i], ref a, ref b, ref c);
                    normals[i] = 0.5 * (b - a).Cross(c - a);
                    sum += normals[i];
                }
                Normal = MeshNormals.UnitOrZero(sum);
                // the quick answer for most vertices: every triangle within 9.6 degrees of the mean normal, so less than 0.0289 for the other directions
                IsFlat = true;
                for (int i = 0; i < tris.Count && IsFlat; ++i) {
                    double d = normals[i].Dot(Normal);
                    IsFlat = d > 0 && d * d > 0.972 * normals[i].LengthSquared;
                }
                if (IsFlat)
                    return;
                double firstLength = 0;
                bool oneWay = true;
                for (int i = 0; i < tris.Count; ++i) {
                    Vector3d n = normals[i];
                    double m = n.MaxAbs;
                    if (!(m > 0))
                        continue;
                    // (by its largest component, as by_largest_component)
                    n /= m;
                    double length = n.Length, w = m / length;
                    if (firstLength == 0) {
                        first = n;
                        firstLength = length;
                    }
                    // (72 degrees from the first one: then no two of them are 154 apart, as at a knife edge)
                    oneWay &= n.Dot(first) > 0.3 * length * firstLength;
                    xx += w * n.x * n.x; xy += w * n.x * n.y; xz += w * n.x * n.z;
                    yy += w * n.y * n.y; yz += w * n.y * n.z; zz += w * n.z * n.z;
                }
                double along = Along(Normal);
                IsFlat = oneWay && xx + yy + zz - along <= MinShare * along;
            }

            double Along(Vector3d d) => d.x * (xx * d.x + 2 * (xy * d.y + xz * d.z)) + d.y * (yy * d.y + 2 * yz * d.z) + zz * d.z * d.z;

            public Vector3d RemoveNormalParts(Vector3d move)
            {
                Vector3d normal = Normal;
                double sum = xx + yy + zz;
                if (!(sum > 0))
                    return Vector3d.Zero;
                var solver = new SymmetricEigenSolver(3, 64);
                solver.Solve(new double[] { xx / sum, xy / sum, xz / sum, xy / sum, yy / sum, yz / sum, xz / sum, yz / sum, zz / sum }, SymmetricEigenSolver.SortType.Decreasing);
                double[] share = solver.GetEigenvalues();
                for (int i = 0; i < 3 && (i == 0 || share[i] > MinShare * share[0]); ++i) {
                    double[] q = solver.GetEigenvector(i);
                    var d = new Vector3d(q[0], q[1], q[2]);
                    move -= d.Dot(move) * d;
                    normal -= d.Dot(normal) * d;
                }
                // a crease so sharp that the second direction has a small share only: the mean normal shows it
                if (normal.Length > 0.5) {
                    normal.Normalize();
                    move -= normal.Dot(move) * normal;
                }
                return move;
            }
        }

        // two edges of vid bend by more than 45 degrees in the same direction: a crease of the shape. (A wrinkle in a thin wall has bends in both directions; a vertex
        // held on it would keep it.) folded: one of its edges is nearly folded onto itself, as at a knife edge
        internal static bool on_crease(DMesh3 mesh, int vid, out bool folded)
        {
            return creases_at(mesh, vid, out folded) >= 2;
        }

        // how many edges of vid bend by more than 45 degrees in the same direction: 2 on a crease, 3 (which stands for more) at a corner, 0 (for 1 too) elsewhere
        static int creases_at(DMesh3 mesh, int vid)
        {
            int n = creases_at(mesh, vid, out _);
            return n < 2 ? 0 : Math.Min(n, 3);
        }

        static int creases_at(DMesh3 mesh, int vid, out bool folded)
        {
            int convex = 0, concave = 0;
            folded = false;
            foreach (int eid in mesh.VtxEdgesFast(vid)) {
                int bend = bent_edge_side(mesh, eid, CosCrease, out bool isFolded);
                folded |= isFolded;
                if (bend > 0) convex++; else if (bend < 0) concave++;
            }
            return Math.Max(convex, concave);
        }

        // the collapse of v onto its neighbour other, at p, would push a triangle of v through one that shares a vertex with it: at detail much smaller than the
        // edge length asked for, a collapse that turns every triangle little can still fold one over its neighbours. (PreventSelfIntersections looks at the whole mesh)
        bool collapse_folds_over_neighbours(int v, int other, ref Vector3d p)
        {
            foreach (int tid in mesh.VtxTrianglesFast(v)) {
                Index3i t = mesh.GetTriangle(tid);
                if (t.a == other || t.b == other || t.c == other)
                    continue;
                int x = t.a == v ? t.b : t.b == v ? t.c : t.a, y = t.a == v ? t.c : t.b == v ? t.a : t.b;
                Vector3d vX = mesh.GetVertex(x), vY = mesh.GetVertex(y), n = (vX - p).Cross(vY - p);
                if (crosses_at_vertex(other, x, y, ref p, ref vX, ref vY, ref n, v, other, ref p)
                        || crosses_at_vertex(x, y, other, ref vX, ref vY, ref p, ref n, v, other, ref p)
                        || crosses_at_vertex(y, other, x, ref vY, ref p, ref vX, ref n, v, other, ref p))
                    return true;
            }
            return false;
        }

        // the same for the flip of edge ab, of triangles t0 and t1, to cd
        bool flip_folds_over_neighbours(int a, int b, int c, int d, int t0, int t1)
        {
            Vector3d vC = mesh.GetVertex(c), vD = mesh.GetVertex(d), none = Vector3d.Zero;
            for (int k = 0; k < 2; ++k) {
                int e = k == 0 ? a : b;
                Vector3d vE = mesh.GetVertex(e), n = (vD - vC).Cross(vE - vC);
                if (crosses_at_vertex(c, d, e, ref vC, ref vD, ref vE, ref n, -1, -1, ref none, t0, t1)
                        || crosses_at_vertex(d, e, c, ref vD, ref vE, ref vC, ref n, -1, -1, ref none, t0, t1)
                        || crosses_at_vertex(e, c, d, ref vE, ref vC, ref vD, ref n, -1, -1, ref none, t0, t1))
                    return true;
            }
            return false;
        }

        // the triangle s, q, r with normal n crosses another triangle of its corner s, one that shares no edge with it. moved, to, p: vertex moved counts as vertex
        // to, at p (a collapse); skip0, skip1: triangles that the operation removes
        bool crosses_at_vertex(int s, int q, int r, ref Vector3d vS, ref Vector3d vQ, ref Vector3d vR, ref Vector3d n, int moved, int to, ref Vector3d p, int skip0 = -1, int skip1 = -1)
        {
            // (a pair of planes that only touch the other triangle at s: the quick answer for almost all. The margin is far above the rounding)
            const double Margin = 1e-20;
            double n2 = Margin * n.LengthSquared;
            foreach (int tid in mesh.VtxTrianglesFast(s)) {
                if (tid == skip0 || tid == skip1)
                    continue;
                Index3i u = mesh.GetTriangle(tid);
                int x = u.a == s ? u.b : u.b == s ? u.c : u.a, y = u.a == s ? u.c : u.b == s ? u.a : u.b;
                if (x == moved) x = to;
                if (y == moved) y = to;
                if (x == q || x == r || y == q || y == r || x == s || y == s)
                    continue;
                Vector3d vX = x == to ? p : mesh.GetVertex(x), vY = y == to ? p : mesh.GetVertex(y);
                Vector3d dX = vX - vS, dY = vY - vS;
                double sideX = n.Dot(dX), sideY = n.Dot(dY);
                if (sideX * sideY > 0 && sideX * sideX > n2 * dX.LengthSquared && sideY * sideY > n2 * dY.LengthSquared)
                    continue;
                Vector3d m = dX.Cross(dY), dQ = vQ - vS, dR = vR - vS;
                double sideQ = m.Dot(dQ), sideR = m.Dot(dR), m2 = Margin * m.LengthSquared;
                if (sideQ * sideR > 0 && sideQ * sideQ > m2 * dQ.LengthSquared && sideR * sideR > m2 * dR.LengthSquared)
                    continue;
                Triangle3d T = new Triangle3d(vS, vQ, vR), U = new Triangle3d(vS, vX, vY);
                if (pair_intersects(new Index3i(s, q, r), ref T, new Index3i(s, x, y), ref U))
                    return true;
            }
            return false;
        }

        // vid is on a knife edge, where the two sides of a part meet at less than about 26 degrees (the rim of a flat lens, a trailing edge): the sides around
        // it lie over each other, and the edge goes on at both ends, bent the same way. The second condition tells it from a vertex that was pushed over its neighbours, which
        // has the same ring, but whose neighbours lie in one sheet: smoothing has to move that one back
        internal static bool on_knife_edge(DMesh3 mesh, int vid)
        {
            if (sides_overlap(mesh, vid) == false)
                return false;
            int convex = 0, concave = 0;
            foreach (int eid in mesh.VtxEdgesFast(vid)) {
                Index2i ev = mesh.GetEdgeV(eid);
                int fold = bent_edge_side(mesh, eid, CosKnifeEdge, out _);
                if (fold == 0 || sides_overlap(mesh, ev.a == vid ? ev.b : ev.a) == false)
                    continue;
                if (fold > 0) convex++; else concave++;
            }
            return convex >= 2 || concave >= 2;
        }

        // 0 unless the normals of the two triangles of an edge are farther apart than the cosine: then 1 at the outer edge of a part, -1 at the bottom of a groove
        // (0 too if all four vertices lie in one plane: that is a sheet folded onto itself). isFolded: they are nearly opposite, as at a knife edge
        static int bent_edge_side(DMesh3 mesh, int eid, double cos, out bool isFolded)
        {
            isFolded = false;
            Index2i et = mesh.GetEdgeT(eid);
            if (et.b == DMesh3.InvalidID)
                return 0;
            Vector3d n0 = triangle_normal(mesh, et.a), n1 = triangle_normal(mesh, et.b);
            if (surely_within_45_degrees(n0, n1))
                return 0;
            n0 = by_largest_component(n0);
            n1 = by_largest_component(n1);
            double dot = n0.Dot(n1), length = n0.Length * n1.Length;
            isFolded = dot < CosKnifeEdge * length;
            if (!(dot < cos * length))
                return 0;
            Vector3d d = by_largest_component(mesh.GetVertex(mesh.GetEdgeOpposingV(eid).b) - mesh.GetVertex(mesh.GetEdgeV(eid).a));
            double side = d.Dot(n0), limit = 1e-12 * d.Length * n0.Length;
            return side < -limit ? 1 : side > limit ? -1 : 0;
        }

        // the quick answer for almost every edge, with a margin for rounding. (A product that under- or overflows compares as false and leaves the answer to the scaled test)
        static bool surely_within_45_degrees(Vector3d n0, Vector3d n1)
        {
            double dot = n0.Dot(n1);
            return dot > 0 && dot * dot > 0.5001 * n0.LengthSquared * n1.LengthSquared;
        }

        static Vector3d triangle_normal(DMesh3 mesh, int tid)
        {
            Index3i t = mesh.GetTriangle(tid);
            Vector3d a = mesh.GetVertex(t.a);
            return (mesh.GetVertex(t.b) - a).Cross(mesh.GetVertex(t.c) - a);
        }

        // seen along the normal of the largest triangle of vid, one of the others is seen from behind, and the ring of vid does not go around it: the two sides
        // cover the same directions
        internal static bool sides_overlap(DMesh3 mesh, int vid)
        {
            if (all_face_one_way(mesh, vid))
                return false;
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

        // the quick answer for almost every vertex: no triangle of vid turns by more than about 72 degrees from the first one, so no two of them by 154. (A product that
        // under- or overflows compares as false and leaves the answer to the scaled test)
        static bool all_face_one_way(DMesh3 mesh, int vid)
        {
            Vector3d first = Vector3d.Zero, a = Vector3d.Zero, b = Vector3d.Zero, c = Vector3d.Zero;
            double firstSquared = -1;
            foreach (int tid in mesh.VtxTrianglesFast(vid)) {
                mesh.GetTriVertices(tid, ref a, ref b, ref c);
                Vector3d n = (b - a).Cross(c - a);
                if (firstSquared < 0) {
                    first = n;
                    firstSquared = n.LengthSquared;
                    continue;
                }
                double d = n.Dot(first);
                if (!(d > 0 && d * d > 0.09 * firstSquared * n.LengthSquared))
                    return false;
            }
            return true;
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

        // the collapse of v onto its neighbour other, at p, leaves no edge longer than maxLength (SeparateSweeps) and turns no triangle (KeepNarrowGaps)
        bool collapse_stays_near(int v, int other, ref Vector3d p, double maxLength)
        {
            return (SeparateSweeps && collapse_creates_long_edge(v, other, ref p, maxLength)) == false
                && (KeepNarrowGaps && collapse_turns_triangle(v, other, ref p)) == false;
        }

        // a collapse that moves v onto its neighbour other, at p, would turn a triangle of v by more than 20 degrees (a triangle that is flat before or after has no
        // direction; collapse_creates_flat looks at those)
        internal bool collapse_turns_triangle(int v, int other, ref Vector3d p)
        {
            foreach (int tid in mesh.VtxTrianglesFast(v)) {
                Index3i t = mesh.GetTriangle(tid);
                if (t.a == other || t.b == other || t.c == other)
                    continue;
                Vector3d a = mesh.GetVertex(t.a), b = mesh.GetVertex(t.b), c = mesh.GetVertex(t.c);
                Vector3d before = (b - a).Cross(c - a);
                if (t.a == v) a = p; else if (t.b == v) b = p; else c = p;
                Vector3d after = (b - a).Cross(c - a);
                // (clearly below the bound, without a square root)
                double dot = before.Dot(after), l2 = before.LengthSquared * after.LengthSquared;
                if (dot > 0 && l2 > 1e-200 && l2 < 1e200 && dot * dot > 0.8831 * l2)
                    continue;
                before = by_largest_component(before); after = by_largest_component(after);
                if (before.Dot(after) < CosMaxCollapseTurn * before.Length * after.Length)
                    return true;
            }
            return false;
        }
    }
}
