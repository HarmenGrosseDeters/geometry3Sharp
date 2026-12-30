// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using g3;

namespace gs
{
    // MeshMiteredOffset, corners that stand out past the offset of the faces around them.
    //
    // Where the offset ends: let q be the point of the input nearest to x, on the side being offset. x belongs to the mitered offset if it lies on or below the offset plane of every face that
    // meets at q. (q in a face: the prism. q on an edge: the wedge. q at a vertex: the corner. In all three x - q lies in the cone of the normals at q, so the planes bound its length.)
    // The corner of a vertex v is cut by the planes of the faces AT v only. It obeys the rule where v is the nearest point. It can break it where the corner runs past its own edges
    // (they are relaxed for the common point of three planes, which lies far out when two of the planes are nearly parallel) and where two edges at v are nearly opposite (their overlap margins
    // open a long flat tip between them). There other faces are nearer than v, and nothing cut the corner at their planes: a spike of several d on a flat face, reported as Success (#3134).
    public partial class MeshMiteredOffset
    {
        // a corner may stand this far (in units of d) past the offset plane before it is cut
        const double SpikeSlack = 2e-3;
        const int MaxSpikeCuts = 60;
        // Beyond the rim of an open sheet no plane of a face ends a corner. It ends the ridges that run into the rim there, and may stand over the rim by d, like the ball it has to cover. It is cut
        // from this overhang on (in units of d): the corners of the box of planes around that ball are left alone
        const double RimOverhang = 1.2;
        // A result vertex may stand this far past every piece of the offset. More than the cuts leave: a corner is convex and has to cover the ball around its vertex and its ridges, so a flat bulge
        // between two ridges can stay (up to 0.28 seen). Such a result is usable, a tip of several d is not
        const double ResultSpikeSlack = 0.3;

        /// <summary> the input surface with its offset planes: how far does a point stand out past the offset at its nearest point </summary>
        internal sealed class OffsetPlanesAt
        {
            readonly DMesh3 mesh;       // (the triangle ids are the indices of tris)
            readonly Vector3d[] verts, normals;
            readonly List<Index3i> tris;
            readonly int[] patchId;
            readonly PatchPlanes planes;
            readonly double d;
            readonly List<int> near = new List<int>();
            DMeshAABBTree3 tree;

            /// <summary> the number of corners that were cut </summary>
            public int CutCorners;

            public OffsetPlanesAt(DMesh3 mesh, Vector3d[] verts, List<Index3i> tris, Vector3d[] normals, int[] patchId, PatchPlanes planes, double d)
            {
                this.mesh = mesh;
                this.verts = verts;
                this.tris = tris;
                this.normals = normals;
                this.patchId = patchId;
                this.planes = planes;
                this.d = d;
            }

            Vector3d closest(int t, Vector3d x)
            {
                return new DistPoint3Triangle3(x, new Triangle3d(verts[tris[t].a], verts[tris[t].b], verts[tris[t].c])).Compute().TriangleClosest;
            }

            /// <summary> the offset plane n . x = rhs of the face t, which contains q </summary>
            public double PlaneOffset(int t, Vector3d q, double side)
            {
                int pid = patchId[t];
                return planes != null && planes.Has(pid) ? side * planes.C(pid, side, d) : side * normals[t].Dot(q) + d;
            }

            // the largest height of x over the offset planes of those of the given faces that contain q
            double height_over(List<int> faces, Vector3d x, Vector3d q, double side, out int face)
            {
                double worst = double.MinValue, tol = Math.Max(1e-6 * d, 1e-15 * max_abs(q));
                face = -1;
                for (int i = 0; i < faces.Count; ++i) {
                    int t = faces[i];
                    if (normals[t].LengthSquared < 0.5 || closest(t, q).Distance(q) > tol)
                        continue;
                    double h = side * normals[t].Dot(x) - PlaneOffset(t, q, side);
                    if (h > worst) { worst = h; face = t; }
                }
                return face < 0 ? 0 : worst / d;
            }

            /// <summary>
            /// How far x (near the vertex v with the faces <paramref name="umbrella"/>) stands out past the offset at its nearest point q, in units of d; 0 or less: it belongs to the offset.
            /// <paramref name="face"/> is the face whose offset plane is exceeded most, <paramref name="on"/> the side of that plane: the other one than <paramref name="side"/>
            /// where both sides are offset and the corner of one side comes out on the other. Beyond the rim of an open sheet there is no such plane: <paramref name="away"/> is the
            /// direction in which x overhangs it, else zero
            /// </summary>
            public double Excess(int v, List<int> umbrella, Vector3d x, double side, bool bothSides, out Vector3d q, out int face, out double on, out Vector3d away)
            {
                q = verts[v];
                away = Vector3d.Zero;
                face = -1;
                on = side;
                double best = double.MaxValue;
                int at = -1;
                for (int i = 0; i < umbrella.Count; ++i) {
                    Vector3d c = closest(umbrella[i], x);
                    double r = c.DistanceSquared(x);
                    if (r < best) { best = r; q = c; at = umbrella[i]; }
                }
                if (best <= d * d)
                    return 0;
                // away from the border of the umbrella its faces are all the faces at q, and x belongs to one of their pieces. (Not if x lies behind them: a corner that runs into
                // a thin wall can come out on its other side)
                Index3i f = tris[at];
                Vector3d a = verts[f.a == v ? f.b : f.a], b = verts[f.c == v ? f.b : f.c];
                if (new Segment3d(a, b).DistanceSquared(q) > 1e-12 * d * d) {
                    double height = height_over(umbrella, x, q, side, out face);
                    if (height > -1 && height <= SpikeSlack && !(bothSides && side_of(umbrella, x, q) == -side))
                        return bothSides ? rim_excess(umbrella, x, q, side, out away) : 0;
                }
                if (tree == null)
                    tree = new DMeshAABBTree3(mesh, autoBuild: true);
                int n = tree.FindNearestTriangleByClosestPoint(x, out double dist);
                if (n == DMesh3.InvalidID || dist <= d)
                    return 0;
                q = closest(n, x);
                collect_near(q, 1e-5 * d);
                double over = height_over(near, x, q, side, out face);
                if (!bothSides)
                    return over;
                int beside = side_of(near, x, q);
                if (beside == -side || (beside == 0 && over <= -1)) {
                    on = -side;
                    over = height_over(near, x, q, on, out face);
                }
                return over > SpikeSlack ? over : rim_excess(near, x, q, on, out away);
            }

            // how far x stands out past the rim, if q lies on one
            double rim_excess(List<int> faces, Vector3d x, Vector3d q, double side, out Vector3d away)
            {
                away = Vector3d.Zero;
                if (!on_rim(faces, q))
                    return 0;
                double over = overhang(faces, x, q, side, out away) / d;
                if (over > RimOverhang)
                    return over - 1;
                away = Vector3d.Zero;
                return 0;
            }

            // q lies on an edge that only one of the faces has
            bool on_rim(List<int> faces, Vector3d q)
            {
                double tol = Math.Max(1e-6 * d, 1e-15 * max_abs(q));
                for (int i = 0; i < faces.Count; ++i)
                    for (int k = 0; k < 3; ++k) {
                        int a = tris[faces[i]][k], b = tris[faces[i]][(k + 1) % 3], others = 0;
                        if (new Segment3d(verts[a], verts[b]).DistanceSquared(q) > tol * tol)
                            continue;
                        for (int j = 0; j < faces.Count && others == 0; ++j) {
                            Index3i f = tris[faces[j]];
                            others = j != i && (f.a == a || f.b == a || f.c == a) && (f.a == b || f.b == b || f.c == b) ? 1 : 0;
                        }
                        if (others == 0)
                            return true;
                    }
                return false;
            }

            // the distance of x - q from the cone of the normals of those of the faces that contain q (the miters of the ridges at q lie in it), and the direction away from it
            double overhang(List<int> faces, Vector3d x, Vector3d q, double side, out Vector3d away)
            {
                double tol = Math.Max(1e-6 * d, 1e-15 * max_abs(q));
                var n = new List<Vector3d>(faces.Count);
                for (int i = 0; i < faces.Count; ++i)
                    if (normals[faces[i]].LengthSquared >= 0.5 && closest(faces[i], q).Distance(q) <= tol)
                        n.Add(side * normals[faces[i]]);
                Vector3d r = x - q;
                Vector3d best = r;
                if (in_cone(n, r, 0)) {
                    away = Vector3d.Zero;
                    return 0;
                }
                for (int i = 0; i < n.Count; ++i) {
                    Vector3d p = r - Math.Max(0, r.Dot(n[i])) * n[i];
                    if (p.LengthSquared < best.LengthSquared) best = p;
                    for (int j = i + 1; j < n.Count; ++j) {
                        double c = n[i].Dot(n[j]), k = 1 - c * c, a = r.Dot(n[i]) - c * r.Dot(n[j]), b = r.Dot(n[j]) - c * r.Dot(n[i]);
                        if (k < 1e-12 || a < 0 || b < 0)
                            continue;
                        p = r - (a / k) * n[i] - (b / k) * n[j];
                        if (p.LengthSquared < best.LengthSquared) best = p;
                    }
                }
                away = best;
                return best.Length;
            }

            // the side of the surface on which x lies, if q is its nearest point: 1 or -1, by the normals of the faces at q weighted with their angles there (the sign of the distance to a mesh).
            // 0: not known, at a rim and at an edge of more than two faces
            int side_of(List<int> faces, Vector3d x, Vector3d q)
            {
                double tol = Math.Max(1e-6 * d, 1e-15 * max_abs(q));
                Vector3d sum = Vector3d.Zero;
                var edges = new Dictionary<long, int>(PairKeys.Comparer);
                for (int i = 0; i < faces.Count; ++i) {
                    Index3i f = tris[faces[i]];
                    if (normals[faces[i]].LengthSquared < 0.5 || closest(faces[i], q).Distance(q) > tol)
                        continue;
                    double angle = 1;
                    for (int k = 0; k < 3; ++k) {
                        Vector3d a = verts[f[k]], b = verts[f[(k + 1) % 3]], c = verts[f[(k + 2) % 3]];
                        if (a.Distance(q) <= tol)
                            angle = Vector3d.AngleR((b - a).Normalized, (c - a).Normalized);
                        if (new Segment3d(a, b).DistanceSquared(q) <= tol * tol) {
                            long key = edge_key(f[k], f[(k + 1) % 3]);
                            edges.TryGetValue(key, out int n);
                            edges[key] = n + 1;
                        }
                    }
                    sum += angle * normals[faces[i]];
                }
                foreach (KeyValuePair<long, int> e in edges)
                    if (e.Value != 2)
                        return 0;
                double h = sum.Dot(x - q);
                return Math.Abs(h) <= 1e-9 * sum.Length * x.Distance(q) ? 0 : h > 0 ? 1 : -1;
            }

            void collect_near(Vector3d q, double radius)
            {
                near.Clear();
                var box = new AxisAlignedBox3f(new Vector3f(q), (float)(1.001 * radius + 4e-7 * max_abs(q)));
                tree.DoTraversal(new DMeshAABBTree3.TreeTraversal() { NextBoxF = (bounds, depth) => bounds.Intersects(box), NextTriangleF = t => near.Add(t) });
            }

            /// <summary>
            /// The point x of a result belongs to a piece of the offset: a face prism, the wedge of a ridge or the corner of a vertex, each up to the offset planes and
            /// <paramref name="slack"/> (in units of d) more. Not only the pieces at the nearest point count: the miter of a sharp edge can rightly stand over another face
            /// </summary>
            public bool Belongs(Vector3d x, bool positive, bool negative, double reach, double miterLimit, double slack)
            {
                if (tree == null)
                    tree = new DMeshAABBTree3(mesh, autoBuild: true);
                int n = tree.FindNearestTriangleByClosestPoint(x, out double dist);
                if (n == DMesh3.InvalidID || dist <= (1 + slack) * d)
                    return true;
                Vector3d q = closest(n, x);
                collect_near(q, 1e-5 * d);
                // (x lies on the side where its height over the surface, not over the offset plane at 1, is not negative)
                double up = positive ? height_over(near, x, q, 1, out _) : double.MinValue, down = negative ? height_over(near, x, q, -1, out _) : double.MinValue;
                int beside = positive && negative ? side_of(near, x, q) : 0;
                bool rim = positive && negative && beside == 0 && on_rim(near, q);
                if ((up >= -1 && beside >= 0 && up <= slack && !(rim && overhang(near, x, q, 1, out _) > (RimOverhang + slack) * d))
                    || (down >= -1 && beside <= 0 && down <= slack && !(rim && overhang(near, x, q, -1, out _) > (RimOverhang + slack) * d)))
                    return true;
                collect_near(x, reach * d);
                var faces = new List<int>(near);
                return (positive && in_a_piece(faces, x, 1, negative, reach * d, 2 / (miterLimit * miterLimit) - 1, slack)) || (negative && in_a_piece(faces, x, -1, positive, reach * d, 2 / (miterLimit * miterLimit) - 1, slack));
            }

            bool in_a_piece(List<int> faces, Vector3d x, double side, bool rims, double radius, double bladeCosine, double slack)
            {
                double high = (1 + slack) * d;
                var around = new Dictionary<int, List<int>>();
                var edges = new Dictionary<long, List<int>>(PairKeys.Comparer);
                foreach (int t in faces) {
                    if (normals[t].LengthSquared < 0.5) continue;
                    for (int k = 0; k < 3; ++k) {
                        int a = tris[t][k], b = tris[t][(k + 1) % 3];
                        if (!around.TryGetValue(a, out List<int> at))
                            around[a] = at = new List<int>(8);
                        at.Add(t);
                        long key = edge_key(a, b);
                        if (!edges.TryGetValue(key, out List<int> others))
                            edges[key] = others = new List<int>(1);
                        // the wedge between t and another face t2 at the edge: over the edge, between the two normals, below both planes
                        Vector3d e = verts[b] - verts[a], r = x - verts[a];
                        double s = r.Dot(e) / e.LengthSquared;
                        r -= s * e;
                        for (int i = 0; i < others.Count; ++i) {
                            Vector3d n1 = side * normals[t], n2 = side * normals[others[i]];
                            double c = n1.Dot(n2), h1 = r.Dot(n1), h2 = r.Dot(n2), least = -1e-3 * d * n1.Cross(n2).Length - 1e-9 * r.Length;
                            // a blade: the miters at its edge and at its ends stop at the limit, not at planes of the other faces
                            if (c < bladeCosine && h1 <= high && h2 <= high && (r + (s - MathUtil.Clamp(s, 0, 1)) * e).Length <= radius)
                                return true;
                            if (s >= -1e-4 && s <= 1 + 1e-4 && c < 1 - 1e-12 && h1 <= high && h2 <= high && h1 - c * h2 >= least && h2 - c * h1 >= least)
                                return true;
                        }
                        others.Add(t);
                    }
                }
                // (more than two faces: the solids at the edge have wedges and corners of their own, and which faces belong together is not known here)
                foreach (KeyValuePair<long, List<int>> e in edges)
                    if (e.Value.Count > 2)
                        return true;
                foreach (KeyValuePair<int, List<int>> v in around) {
                    Vector3d r = x - verts[v.Key];
                    if (r.Length > radius)
                        continue;       // (farther away not all faces of the vertex are among the given ones)
                    // the faces at the vertex that are connected by edges: solids that touch in it have a corner each
                    for (int left = v.Value.Count; left > 0; ) {
                        var fan = new List<int> { v.Value[--left] };
                        for (int i = 0; i < fan.Count; ++i)
                            for (int k = left - 1; k >= 0; --k)
                                if (after(fan[i], v.Key, 1) == after(v.Value[k], v.Key, 2) || after(fan[i], v.Key, 2) == after(v.Value[k], v.Key, 1)) {
                                    fan.Add(v.Value[k]);
                                    v.Value[k] = v.Value[--left];
                                }
                        if (fan.TrueForAll(t => side * normals[t].Dot(r) <= high)
                            && (in_normal_cone(fan, r, side) || (rims && on_rim(fan, verts[v.Key]) && overhang(fan, x, verts[v.Key], side, out _) <= (RimOverhang + slack) * d)))
                            return true;
                    }
                }
                return false;
            }

            // r is a sum of three of the normals with factors that are not negative, or at most 1e-3 d away from such sums
            bool in_normal_cone(List<int> faces, Vector3d r, double side)
            {
                var n = new List<Vector3d>(faces.Count);
                for (int i = 0; i < faces.Count; ++i)
                    n.Add(side * normals[faces[i]]);
                return in_cone(n, r, 1e-3 * d);
            }

            static bool in_cone(List<Vector3d> normals, Vector3d r, double tolerance)
            {
                bool inside(Vector3d a, Vector3d b, double sign) { Vector3d n = a.Cross(b); return sign * r.Dot(n) >= -tolerance * n.Length; }
                for (int i = 0; i < normals.Count; ++i)
                    for (int j = i + 1; j < normals.Count; ++j)
                        for (int k = j + 1; k < normals.Count; ++k) {
                            Vector3d a = normals[i], b = normals[j], c = normals[k];
                            double det = a.Dot(b.Cross(c));
                            if (Math.Abs(det) >= 1e-14 && inside(a, b, Math.Sign(det)) && inside(b, c, Math.Sign(det)) && inside(c, a, Math.Sign(det)))
                                return true;
                        }
                return false;
            }

            /// <summary>
            /// The parts of the corner <paramref name="poly"/> of v (in units of d, relative to v) that belong to the offset whatever lies around: over v itself (behind its edge planes) and
            /// over its ridges, where the wedge can be cut shorter than the corner. Every point of <paramref name="poly"/> is below the planes of all faces at v
            /// </summary>
            public List<ConvexPolyhedron> OwnParts(int v, List<int> umbrella, ConvexPolyhedron poly, List<(Vector3d dir, double rhs, double maxLenNorm)> edges, double side, double eps)
            {
                var parts = new List<ConvexPolyhedron>();
                ConvexPolyhedron over = poly.Copy();
                bool some = true;
                for (int i = 0; i < edges.Count && some; ++i)
                    some = over.Clip(edges[i].dir, 0.0, eps);
                // the faces by the vertex after v and by the one before it: the edge v w lies in one of each
                var before = new Dictionary<int, int>(umbrella.Count);
                for (int i = 0; i < umbrella.Count; ++i)
                    before[after(umbrella[i], v, 2)] = umbrella[i];
                bool rim = false;
                for (int i = 0; i < umbrella.Count; ++i)
                    rim |= !before.ContainsKey(after(umbrella[i], v, 1));
                if (some && (!rim || clip_to_normal_cone(over, umbrella, side, eps)))
                    parts.Add(over);
                for (int i = 0; i < umbrella.Count; ++i) {
                    int t = umbrella[i], w = after(t, v, 1);
                    if (!before.TryGetValue(w, out int t2) || !safe_normalize(verts[w] - verts[v], out Vector3d along, out double length)
                        || !into_face(t, after(t, v, 2), v, along, out Vector3d in1) || !into_face(t2, after(t2, v, 1), v, along, out Vector3d in2) || side * normals[t].Dot(in2) >= 0)
                        continue;
                    ConvexPolyhedron ridge = poly.Copy();
                    if (ridge.Clip(-along, 0.0, eps) && ridge.Clip(along, length / d, eps) && ridge.Clip(in1, 0.0, eps) && ridge.Clip(in2, 0.0, eps))
                        parts.Add(ridge);
                }
                return parts;
            }

            // The edge planes at a vertex on the rim leave everything beyond the rim. Only the part in the cone of the normals ends the ridges. False: nothing is left, or there is no such cone
            bool clip_to_normal_cone(ConvexPolyhedron part, List<int> umbrella, double side, double eps)
            {
                bool bounded = false;
                for (int i = 0; i < umbrella.Count; ++i)
                    for (int j = i + 1; j < umbrella.Count; ++j) {
                        if (!safe_normalize(normals[umbrella[i]].Cross(normals[umbrella[j]]), out Vector3d n, out double sine) || sine < 1e-9)
                            continue;
                        double min = 0, max = 0;
                        for (int k = 0; k < umbrella.Count; ++k) {
                            double h = side * n.Dot(normals[umbrella[k]]);
                            min = Math.Min(min, h);
                            max = Math.Max(max, h);
                        }
                        // (all normals on one side of the plane of two: a side of the cone)
                        if ((min > -1e-9) == (max < 1e-9))
                            continue;
                        bounded = true;
                        if (!part.Clip(max < 1e-9 ? n : -n, 0.0, eps))
                            return false;
                    }
                return bounded;
            }

            int after(int t, int v, int steps)
            {
                Index3i f = tris[t];
                return f[((f.a == v ? 0 : f.b == v ? 1 : 2) + steps) % 3];
            }

            // the unit direction from the edge (v, along) towards the vertex w of the face, perpendicular to the edge
            bool into_face(int t, int w, int v, Vector3d along, out Vector3d dir)
            {
                Vector3d e = verts[w] - verts[v];
                return safe_normalize(e - e.Dot(along) * along, out dir, out _);
            }

            public Vector3d Normal(int t) => normals[t];

            public double Distance(Vector3d x)
            {
                tree.FindNearestTriangleByClosestPoint(x, out double dist);
                return dist;
            }
        }

        /// <summary>
        /// Cuts what stands out past the offset (the rule above) off the corner of v: the point that stands out farthest first, with the offset plane of the face below it. Where that plane would
        /// also take a part that belongs to the offset (a valley), it is moved out to spare it, or a plane between the two is taken. Never cut: the ball of radius d around v, which
        /// the corner has to cover, and <see cref="OffsetPlanesAt.OwnParts"/>. A point that no plane separates from these stays. False if a cut failed
        /// </summary>
        internal static bool cut_spikes(ConvexPolyhedron poly, int v, List<int> umbrella, OffsetPlanesAt surface, Vector3d vPos, List<(Vector3d dir, double rhs, double maxLenNorm)> edges,
            double d, double side, bool shell, ClipCorner clip, double eps, byte kind)
        {
            var excess = new Dictionary<int, (double height, Vector3d q, int face, double on, Vector3d away)>();      // (a cut only adds vertices, their indices stay)
            List<ConvexPolyhedron> own = null;
            for (int k = 0; k < MaxSpikeCuts; ++k) {
                List<int> used = poly.CollectUsedVertexIndices();
                double worst = SpikeSlack;
                int tip = -1;
                for (int i = 0; i < used.Count; ++i) {
                    if (!excess.TryGetValue(used[i], out var s)) {
                        s = (0, Vector3d.Zero, -1, side, Vector3d.Zero);
                        Vector3d x = poly.Verts[used[i]];
                        if (x.LengthSquared > 1.0)
                            s.height = surface.Excess(v, umbrella, vPos + d * x, side, shell, out s.q, out s.face, out s.on, out s.away);
                        excess[used[i]] = s;
                    }
                    if (s.height > worst) { worst = s.height; tip = used[i]; }
                }
                if (tip < 0)
                    return true;
                if (own == null) {
                    own = surface.OwnParts(v, umbrella, poly, edges, side, eps);
                    surface.CutCorners++;
                }
                Vector3d p = poly.Verts[tip], away = excess[tip].away;
                Vector3d n = Vector3d.Zero;
                double rhs = 0, depth = 0.5 * SpikeSlack;
                bool found = false;
                void attempt(Vector3d dir, double limit)
                {
                    if (!safe_normalize(dir, out dir, out _))
                        return;
                    double r = Math.Max(Math.Max(1.0, limit), support(own, dir));
                    if (dir.Dot(p) - r > depth) { depth = dir.Dot(p) - r; n = dir; rhs = r; found = true; }
                }
                if (away.LengthSquared > 0) {
                    safe_normalize(away, out away, out _);
                    attempt(away, 1 + away.Dot(excess[tip].q - vPos) / d);
                } else {
                    Vector3d face = excess[tip].on * surface.Normal(excess[tip].face);
                    attempt(face, (surface.PlaneOffset(excess[tip].face, excess[tip].q, excess[tip].on) - face.Dot(vPos)) / d);
                }
                if (!found) {
                    attempt(p, 1.0);
                    if (own.Count > 0) {
                        Vector3d gap = p - closest_point(own, p);
                        attempt(gap, 1.0);
                        if (safe_normalize(gap, out gap, out _))
                            attempt(gap + p / p.Length, 1.0);
                    }
                }
                if (!found)
                    excess[tip] = (0, Vector3d.Zero, -1, side, Vector3d.Zero);
                else if (!clip(n, rhs, eps, kind))
                    return false;
            }
            return true;
        }

        /// <summary>
        /// Refuses a result with a vertex that no piece of the offset reaches. The distance check cannot see it: it has to allow sqrt(3) * MiterLimit everywhere, for the miter of a sharp corner.
        /// The cuts above leave no such vertex as far as known; this is for the case that they do
        /// </summary>
        bool verify_no_spikes(DMesh3 result, OffsetPlanesAt surface, double d)
        {
            double reach = Math.Sqrt(3) * MiterLimit * MaxDistanceSlack;
            foreach (int v in result.VertexIndices()) {
                if (Cancellation.IsCancellationRequested) {
                    fail(OffsetStatus.Cancelled, "cancelled during the check for spikes");
                    return false;
                }
                Vector3d x = result.GetVertex(v);
                if (surface.Belongs(x, Mode != OffsetModes.Inward, Mode != OffsetModes.Outward, reach, MiterLimit, ResultSpikeSlack))
                    continue;
                fail(OffsetStatus.Failed, string.Format(System.Globalization.CultureInfo.InvariantCulture,
                    "the result has a spike: a vertex at {0:G4}*d stands out past the miters of the faces, edges and vertices around it", surface.Distance(x) / d));
                return false;
            }
            return true;
        }

        static double support(List<ConvexPolyhedron> parts, Vector3d n)
        {
            double max = double.MinValue;
            for (int i = 0; i < parts.Count; ++i)
                foreach (int k in parts[i].CollectUsedVertexIndices())
                    max = Math.Max(max, n.Dot(parts[i].Verts[k]));
            return max;
        }

        static Vector3d closest_point(List<ConvexPolyhedron> parts, Vector3d p)
        {
            double best = double.MaxValue;
            Vector3d closest = p;
            for (int i = 0; i < parts.Count; ++i) {
                List<Vector3d> x = parts[i].Verts;
                foreach (List<int> f in parts[i].Faces) {
                    for (int k = 1; k + 1 < f.Count; ++k) {
                        Vector3d c = new DistPoint3Triangle3(p, new Triangle3d(x[f[0]], x[f[k]], x[f[k + 1]])).Compute().TriangleClosest;
                        double r = c.DistanceSquared(p);
                        if (r < best) { best = r; closest = c; }
                    }
                }
            }
            return closest;
        }
    }
}
