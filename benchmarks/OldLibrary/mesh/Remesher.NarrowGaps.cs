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
            bends_at(mesh, vid, out int convex, out int concave, out folded);
            return Math.Max(convex, concave);
        }

        // no two edges of vid bend by more than 45 degrees in opposite directions
        static bool bends_one_way(DMesh3 mesh, int vid)
        {
            bends_at(mesh, vid, out int convex, out int concave, out _);
            return convex == 0 || concave == 0;
        }

        static void bends_at(DMesh3 mesh, int vid, out int convex, out int concave, out bool folded)
        {
            convex = concave = 0;
            folded = false;
            foreach (int eid in mesh.VtxEdgesFast(vid)) {
                int bend = bent_edge_side(mesh, eid, CosCrease, out bool isFolded);
                folded |= isFolded;
                if (bend > 0) convex++; else if (bend < 0) concave++;
            }
        }

        // the collapse of v onto its neighbour other, at p, would push a triangle of v through one that shares a vertex with it: at detail much smaller than the
        // edge length asked for, a collapse that turns every triangle little can still fold one over its neighbours. (PreventSelfIntersections looks at the whole mesh.)
        // It only happens where the surface already folds back near the edge (on five web models all of 20 refused collapses had two triangles more than 160
        // degrees apart at a vertex they touch, and 99 % of the collapses have none), so the neighbours are read there only.
        // Where the triangles cross already, as the input may, nothing is refused: the collapse may well remove the crossing
        internal bool collapse_folds_over_neighbours(int v, int other, ref Vector3d p)
        {
            bool folded = folds_back(other);
            if (folded == false) {
                foreach (int nbr in mesh.VtxVerticesFast(v)) {
                    if (folds_back(nbr)) {
                        folded = true;
                        break;
                    }
                }
            }
            if (folded == false)
                return false;
            Vector3d now = mesh.GetVertex(v);
            return moved_fan_crosses(v, other, ref p) && moved_fan_crosses(v, v, ref now) == false;
        }

        // the triangles of v without those of vertex to, with v moved to p and called to, cross each other or a triangle that shares a vertex with them
        bool moved_fan_crosses(int v, int other, ref Vector3d p)
        {
            movedCorners.Clear();
            foreach (int tid in mesh.VtxTrianglesFast(v)) {
                Index3i t = mesh.GetTriangle(tid);
                if (other != v && (t.a == other || t.b == other || t.c == other))
                    continue;
                int x = t.a == v ? t.b : t.b == v ? t.c : t.a, y = t.a == v ? t.c : t.b == v ? t.a : t.b;
                Vector3d vX = mesh.GetVertex(x), vY = mesh.GetVertex(y);
                // (against the moved triangles before it)
                if (moved_corner_crossed(other, x, y, ref p, ref vX, ref vY))
                    return true;
                add_moved_triangle(other, x, y, ref p, ref vX, ref vY);
            }
            return moved_triangles_cross(v, -1, -1);
        }

        // the same for the flip of edge ab, of triangles t0 and t1, to cd
        internal bool flip_folds_over_neighbours(int a, int b, int c, int d, int t0, int t1)
        {
            if ((folds_back(a) || folds_back(b) || folds_back(c) || folds_back(d)) == false)
                return false;
            movedCorners.Clear();
            Vector3d vA = mesh.GetVertex(a), vB = mesh.GetVertex(b), vC = mesh.GetVertex(c), vD = mesh.GetVertex(d);
            add_moved_triangle(c, d, a, ref vC, ref vD, ref vA);
            add_moved_triangle(c, d, b, ref vC, ref vD, ref vB);
            if (moved_triangles_cross(-1, t0, t1) == false)
                return false;
            movedCorners.Clear();
            add_moved_triangle(a, b, c, ref vA, ref vB, ref vC);
            add_moved_triangle(a, b, d, ref vA, ref vB, ref vD);
            return moved_triangles_cross(-1, t0, t1) == false;
        }

        // a triangle as an operation would leave it crosses another one of its corners, without the triangles of vertex gone, t0 and t1 (the operation removes or
        // moves them). Every triangle beside them is read once for each corner it shares
        bool moved_triangles_cross(int gone, int t0, int t1)
        {
            for (int i = 0; i < movedCorners.Count; ++i) {
                int s = movedCorners.Array[i].S;
                bool seen = false;
                for (int j = 0; j < i && seen == false; ++j)
                    seen = movedCorners.Array[j].S == s;
                if (seen)
                    continue;
                Vector3d vS = movedCorners.Array[i].VS;
                foreach (int tid in mesh.VtxTrianglesFast(s)) {
                    if (tid == t0 || tid == t1)
                        continue;
                    Index3i u = mesh.GetTriangle(tid);
                    if (u.a == gone || u.b == gone || u.c == gone)
                        continue;
                    int x = u.a == s ? u.b : u.b == s ? u.c : u.a, y = u.a == s ? u.c : u.b == s ? u.a : u.b;
                    Vector3d vX = mesh.GetVertex(x), vY = mesh.GetVertex(y);
                    if (moved_corner_crossed(s, x, y, ref vS, ref vX, ref vY))
                        return true;
                }
            }
            return false;
        }

        // a triangle of vid is turned by more than about 72 degrees from another one. Kept for a sweep over the edges, and found again where a vertex got other
        // triangles; the vertices around it have turned a little only
        internal bool folds_back(int vid)
        {
            if (vid >= foldsBack.Length)
                return all_face_one_way(mesh, vid) == false;
            if (foldsBack[vid] == 0)
                foldsBack[vid] = all_face_one_way(mesh, vid) ? (sbyte)1 : (sbyte)2;
            return foldsBack[vid] == 2;
        }

        sbyte[] foldsBack = new sbyte[0];     // 0: not known

        internal void forget_folds_back()
        {
            if (KeepNarrowGaps == false || PreventSelfIntersections)
                return;
            if (foldsBack.Length < mesh.MaxVertexID)
                foldsBack = new sbyte[mesh.MaxVertexID];
            else
                Array.Clear(foldsBack, 0, foldsBack.Length);
        }

        void forget_folds_back(int vid)
        {
            if (vid < foldsBack.Length)
                foldsBack[vid] = 0;
        }

        readonly MovedCornerList movedCorners = new MovedCornerList();

        void add_moved_triangle(int a, int b, int c, ref Vector3d vA, ref Vector3d vB, ref Vector3d vC)
        {
            Vector3d n = (vB - vA).Cross(vC - vA);
            movedCorners.Add(new MovedCorner(a, b, c, ref vA, ref vB, ref vC, ref n));
            movedCorners.Add(new MovedCorner(b, c, a, ref vB, ref vC, ref vA, ref n));
            movedCorners.Add(new MovedCorner(c, a, b, ref vC, ref vA, ref vB, ref n));
        }

        // triangle s, x, y crosses one of the moved triangles at their common corner s. (With a second common corner they meet along an edge)
        bool moved_corner_crossed(int s, int x, int y, ref Vector3d vS, ref Vector3d vX, ref Vector3d vY)
        {
            double xx = vX.x - vS.x, xy = vX.y - vS.y, xz = vX.z - vS.z, yx = vY.x - vS.x, yy = vY.y - vS.y, yz = vY.z - vS.z;
            double x2 = xx * xx + xy * xy + xz * xz, y2 = yx * yx + yy * yy + yz * yz;
            for (int i = 0; i < movedCorners.Count; ++i) {
                ref MovedCorner t = ref movedCorners.Array[i];
                if (t.S != s || x == t.Q || x == t.R || y == t.Q || y == t.R)
                    continue;
                // the quick answers for almost all. Seen along the normal of t, the two corners at s lie on the two sides of the line along an edge of t ...
                double qx = t.NQ.x * xx + t.NQ.y * xy + t.NQ.z * xz, qy = t.NQ.x * yx + t.NQ.y * yy + t.NQ.z * yz;
                if (qx < 0 && qy < 0 && qx * qx > t.LeastQ * x2 && qy * qy > t.LeastQ * y2)
                    continue;
                double rx = t.NR.x * xx + t.NR.y * xy + t.NR.z * xz, ry = t.NR.x * yx + t.NR.y * yy + t.NR.z * yz;
                if (rx > 0 && ry > 0 && rx * rx > t.LeastR * x2 && ry * ry > t.LeastR * y2)
                    continue;
                // ... or one triangle lies on one side of the other's plane, and touches it at s only
                double hx = t.N.x * xx + t.N.y * xy + t.N.z * xz, hy = t.N.x * yx + t.N.y * yy + t.N.z * yz;
                if (hx * hy > 0 && hx * hx > t.LeastN * x2 && hy * hy > t.LeastN * y2)
                    continue;
                Vector3d m = new Vector3d(xy * yz - xz * yy, xz * yx - xx * yz, xx * yy - xy * yx), q = t.VQ - vS, r = t.VR - vS;
                double hq = m.Dot(q), hr = m.Dot(r), least = MovedCorner.Margin * m.LengthSquared;
                if (hq * hr > 0 && hq * hq > least * q.LengthSquared && hr * hr > least * r.LengthSquared)
                    continue;
                // ... or the line along an edge of the other one parts them
                if (qx * qx > t.LeastQ * x2 && rx * rx > t.LeastR * x2 && qy * qy > t.LeastQ * y2 && ry * ry > t.LeastR * y2) {
                    double facing = m.Dot(t.N);
                    if (facing * facing > least * t.N.LengthSquared
                            && (facing > 0 ? (qx > 0 && rx > 0) || (qy < 0 && ry < 0) : (qy > 0 && ry > 0) || (qx < 0 && rx < 0)))
                        continue;
                }
                Triangle3d T = new Triangle3d(t.VS, t.VQ, t.VR), U = new Triangle3d(vS, vX, vY);
                if (pair_intersects(new Index3i(t.S, t.Q, t.R), ref T, new Index3i(s, x, y), ref U))
                    return true;
            }
            return false;
        }

        // (tests) triangles a and b, which have their first corner in common, cross there
        internal bool corners_cross(ref Triangle3d a, ref Triangle3d b)
        {
            movedCorners.Clear();
            add_moved_triangle(0, 1, 2, ref a.V0, ref a.V1, ref a.V2);
            return moved_corner_crossed(0, 3, 4, ref b.V0, ref b.V1, ref b.V2);
        }

        // corner s of a triangle s, q, r as an operation would leave it
        struct MovedCorner
        {
            // (relative to the lengths, squared: far above the rounding)
            public const double Margin = 1e-20;
            public int S, Q, R;
            // the normal, and the directions in the triangle's plane to the left of q and of r
            public Vector3d VS, VQ, VR, N, NQ, NR;
            public double LeastN, LeastQ, LeastR;

            public MovedCorner(int s, int q, int r, ref Vector3d vS, ref Vector3d vQ, ref Vector3d vR, ref Vector3d n)
            {
                S = s; Q = q; R = r; VS = vS; VQ = vQ; VR = vR; N = n;
                Vector3d dQ = vQ - vS, dR = vR - vS;
                NQ = n.Cross(dQ); NR = n.Cross(dR);
                LeastN = Margin * n.LengthSquared;
                LeastQ = LeastN * dQ.LengthSquared; LeastR = LeastN * dR.LengthSquared;
            }
        }

        sealed class MovedCornerList
        {
            public MovedCorner[] Array = new MovedCorner[48];
            public int Count;
            public void Clear() { Count = 0; }
            public void Add(MovedCorner c)
            {
                if (Count == Array.Length)
                    System.Array.Resize(ref Array, 2 * Count);
                Array[Count++] = c;
            }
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
