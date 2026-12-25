using System;
using System.Collections.Generic;

namespace g3
{
    /// <summary>
    /// The nearly flat regions of a mesh with their borders, to show in one step that a triangle over such a region is close to the
    /// mesh, however many triangles of the mesh lie below it. TriangleDeviationBounds.patch_bound shows the same by walking
    /// over all of them, so its work grows with the area of the triangle; here it grows with the border edges near the triangle.
    ///
    /// A region is a set of triangles connected over edges, whose corners are all within Tolerance of one plane and whose normals are
    /// within 60 degrees of the plane's normal. Every triangle is in at most one region; regions of fewer than MinTriangles
    /// triangles are not kept. A triangle whose corners lie on a line up to rounding is in no region (has_area).
    ///
    /// Why Covers is right (it is point 2 and 4 of patch_bound's comment, for a set found beforehand):
    ///  1. All triangles of a region are positively oriented in the projection to its plane. Let w(y) be the number of them above y. It
    ///     changes only across border edges: no neighbour, a neighbour of another region, or one of inconsistent orientation (the edge
    ///     traversed the same way). So w is constant on a connected set that no border edge meets.
    ///  2. Let Q be the query triangle, Q' its projection, E the points of Q' at least m inside of its three sides. If no border edge meets
    ///     E and one point of E is covered (the centroid, w >= 1), every y in E has a point z of the region straight above it.
    ///  3. A point x of Q projects into Q', which is within r = m / sin(a / 2) of E, a the smallest angle of Q'. With y in E nearest to the
    ///     projection of x, and z above y: |x - z| is at most r + |height of x| + |height of z|, so
    ///     r + (largest corner height of Q) + (largest height of the region) at most eps shows it for all of Q.
    /// m is 2^-16 eps, but at least 2^-45 of the coordinates' size: far above the rounding of the 2D tests (a few 2^-53 of that size),
    /// which use m / 2 as their limit. Edges of Q along the border of a region, the common case, are therefore no obstacle.
    ///  4. A Q' that is nearly a segment (after a collapse on a flat face often three corners on a line) has no such E. Then E is its longest
    ///     side, moved by k to the side of the region's triangle near the centroid, without e at both ends, and a segment from there to the
    ///     centroid of that triangle (which is covered). A point of Q' is at most (height over the longest side) + k + e from E.
    /// Read only after construction, so safe to use from several threads.
    /// </summary>
    internal sealed class FlatRegions
    {
        /// <summary> smaller regions are not kept: the patch bound walks over them quickly </summary>
        internal const int MinTriangles = 32;
        // border edges in a leaf of a region's tree
        const int LeafEdges = 4;

        internal sealed class Region
        {
            public Vector3d Origin, X, Y, Normal;
            /// <summary> the largest distance of a corner from the plane </summary>
            public double Height;
            /// <summary> the largest coordinate of a corner, in space or from Origin: the scale of the rounding </summary>
            public double Size;
            /// <summary> the largest distance of a corner from Origin along an axis </summary>
            public double Extent;
            public int Triangles;
            // the border edges in the plane, ordered so that node (from, to) of the tree has the halves of its range as children
            public (Vector2d A, Vector2d B)[] Border;
            public AxisAlignedBox2d[] Boxes;

            public Vector2d ToPlane(Vector3d v)
            {
                v -= Origin;
                return new Vector2d(v.Dot(X), v.Dot(Y));
            }
        }

        readonly DMesh3 mesh;
        readonly int[] regionOf;
        readonly List<Region> regions = new List<Region>();
        /// <summary> the largest distance of a region's corner from its plane </summary>
        internal readonly double Tolerance;
        /// <summary> the distance the regions are meant for (For) </summary>
        internal double Eps { get; private set; }

        /// <summary> the regions for Covers with this eps: a quarter of it for the region's own height, the rest for the triangle </summary>
        internal static FlatRegions For(DMesh3 mesh, double eps) { return new FlatRegions(mesh, 0.25 * eps) { Eps = eps }; }

        internal int Count => regions.Count;
        internal Region RegionOf(int tid) { return tid < 0 || tid >= regionOf.Length || regionOf[tid] < 0 ? null : regions[regionOf[tid]]; }

        internal FlatRegions(DMesh3 mesh, double tolerance)
        {
            this.mesh = mesh;
            Tolerance = tolerance;
            int n = mesh.MaxTriangleID;
            regionOf = new int[n];
            for (int k = 0; k < n; ++k) regionOf[k] = -1;
            var tried = new int[n];             // the last seed + 1 that saw the triangle
            var members = new List<int>();
            for (int seed = 0; seed < n; ++seed) {
                if (!mesh.IsTriangle(seed) || regionOf[seed] != -1)
                    continue;
                grow(seed, tried, members);
            }
        }

        void grow(int seed, int[] tried, List<int> members)
        {
            Index3i t = mesh.GetTriangle(seed);
            Vector3d a = mesh.GetVertex(t.a), b = mesh.GetVertex(t.b), c = mesh.GetVertex(t.c);
            Vector3d normal = (b - a).Cross(c - a);
            double len = normal.Length, len1 = (b - a).Length;
            if (!has_area(b - a, c - a, len) || !(len < double.MaxValue))
                return;
            normal /= len;
            Vector3d x = (b - a) / len1;
            var region = new Region() { Origin = a, X = x, Y = normal.Cross(x), Normal = normal };
            // (a quick no for curved surfaces: only a triangle whose neighbours all fit starts a region, as those inside of one do)
            Index3i around = mesh.GetTriNeighbourTris(seed);
            for (int j = 0; j < 3; ++j)
                if (around[j] < 0 || regionOf[around[j]] != -1 || !fits(region, around[j]))
                    return;
            int id = regions.Count;
            members.Clear();
            members.Add(seed);
            tried[seed] = seed + 1;
            for (int k = 0; k < members.Count; ++k) {
                Index3i nb = mesh.GetTriNeighbourTris(members[k]);
                for (int j = 0; j < 3; ++j) {
                    int o = nb[j];
                    if (o < 0 || regionOf[o] != -1 || tried[o] == seed + 1)
                        continue;
                    tried[o] = seed + 1;
                    if (fits(region, o))
                        members.Add(o);
                }
            }
            if (members.Count < MinTriangles)
                return;
            foreach (int tid in members) regionOf[tid] = id;
            finish(region, members, id);
            regions.Add(region);
        }

        // Is the direction of the cross product of the two edges, of length cross, a normal? For corners on a line up to rounding it
        // is noise: a region's plane taken from it skews the projection, and a triangle without area covers nothing
        static bool has_area(Vector3d e1, Vector3d e2, double cross)
        {
            return cross > MinSine * e1.Length * e2.Length;
        }
        const double MinSine = 1.0 / (1L << 32);

        bool fits(Region r, int tid)
        {
            Index3i t = mesh.GetTriangle(tid);
            Vector3d a = mesh.GetVertex(t.a) - r.Origin, b = mesh.GetVertex(t.b) - r.Origin, c = mesh.GetVertex(t.c) - r.Origin;
            if (!(Math.Abs(a.Dot(r.Normal)) <= Tolerance && Math.Abs(b.Dot(r.Normal)) <= Tolerance && Math.Abs(c.Dot(r.Normal)) <= Tolerance))
                return false;
            // (the edges from the corners as they are: moved to the origin they round at its distance)
            Vector3d v = mesh.GetVertex(t.a), e1 = mesh.GetVertex(t.b) - v, e2 = mesh.GetVertex(t.c) - v;
            Vector3d n = e1.Cross(e2);
            double len = n.Length;
            return n.Dot(r.Normal) > 0.5 * len && has_area(e1, e2, len);
        }

        void finish(Region r, List<int> members, int id)
        {
            r.Triangles = members.Count;
            var border = new List<(Vector2d, Vector2d)>();
            foreach (int tid in members) {
                Index3i t = mesh.GetTriangle(tid);
                Index3i nb = mesh.GetTriNeighbourTris(tid);
                for (int j = 0; j < 3; ++j) {
                    Vector3d v = mesh.GetVertex(t[j]) - r.Origin;
                    r.Height = Math.Max(r.Height, Math.Abs(v.Dot(r.Normal)));
                    r.Extent = Math.Max(r.Extent, v.MaxAbs);
                    r.Size = Math.Max(r.Size, Math.Max(v.MaxAbs, mesh.GetVertex(t[j]).MaxAbs));
                    int o = nb[j];
                    if (o >= 0 && regionOf[o] == id && TriangleDeviationBounds.traverses(mesh.GetTriangle(o), t[(j + 1) % 3], t[j]))
                        continue;
                    border.Add((r.ToPlane(mesh.GetVertex(t[j])), r.ToPlane(mesh.GetVertex(t[(j + 1) % 3]))));
                }
            }
            r.Border = border.ToArray();
            int nodes = 1;
            while (nodes * LeafEdges < r.Border.Length) nodes *= 2;
            r.Boxes = new AxisAlignedBox2d[2 * nodes];
            build(r, 0, r.Border.Length, 1);
        }

        // node 1 is the root, 2 k and 2 k + 1 are the children of k; the halves differ by at most one edge, so a node at the depth
        // where the array ends has at most LeafEdges edges
        static bool leaf(Region r, int node) { return 2 * node >= r.Boxes.Length; }

        static void build(Region r, int from, int to, int node)
        {
            AxisAlignedBox2d box = AxisAlignedBox2d.Empty;
            for (int k = from; k < to; ++k) { box.Contain(r.Border[k].A); box.Contain(r.Border[k].B); }
            r.Boxes[node] = box;
            if (leaf(r, node))
                return;
            bool alongX = box.Width > box.Height;
            // (equal keys: by the other coordinate, so that the order does not depend on the sort)
            Array.Sort(r.Border, from, to - from, Comparer<(Vector2d A, Vector2d B)>.Create((p, q) => {
                Vector2d mp = p.A + p.B, mq = q.A + q.B;
                int c = alongX ? mp.x.CompareTo(mq.x) : mp.y.CompareTo(mq.y);
                return c != 0 ? c : (alongX ? mp.y.CompareTo(mq.y) : mp.x.CompareTo(mq.x));
            }));
            int mid = (from + to) / 2;
            build(r, from, mid, 2 * node);
            build(r, mid, to, 2 * node + 1);
        }

        /// <summary>
        /// Is every point of the triangle (a, b, c) within eps of the mesh? near is the triangle of the mesh nearest to the centroid.
        /// True only if the region of near shows it (the comment of the class); false says nothing.
        /// rest (0: none) is kept free: true then shows that every point is within eps - rest
        /// </summary>
        internal bool Covers(Vector3d a, Vector3d b, Vector3d c, int near, double eps, double rest = 0)
        {
            Region r = RegionOf(near);
            if (r == null)
                return false;
            // (room for the rounding of the heights, and for that of a measured distance, the root of a squared-distance form with an error of
            // about 2^-26 of the region's extent near the surface: no measured distance of a point of the triangle is above eps - rest then)
            eps = 0.999 * eps - rest - r.Extent / (1 << 25);
            double height = Math.Max(Math.Abs((a - r.Origin).Dot(r.Normal)), Math.Max(Math.Abs((b - r.Origin).Dot(r.Normal)), Math.Abs((c - r.Origin).Dot(r.Normal))));
            if (!(height + r.Height < eps))
                return false;
            var q = new Query();
            q.P0 = r.ToPlane(a); q.P1 = r.ToPlane(b); q.P2 = r.ToPlane(c);
            double area = edge_side(q.P0, q.P1, q.P2);
            if (area < 0) { Vector2d t = q.P1; q.P1 = q.P2; q.P2 = t; area = -area; }
            double size = Math.Max(r.Size, Math.Max(a.MaxAbs, Math.Max(b.MaxAbs, c.MaxAbs)));
            double m = Math.Max(eps / 65536, size / (1L << 45));
            double e0 = (q.P1 - q.P0).Length, e1 = (q.P2 - q.P1).Length, e2 = (q.P0 - q.P2).Length;
            // (the centroid is a third of each height inside: at least 2 m, so it is in E, and E is not empty)
            if (!(area >= 6 * m * Math.Max(e0, Math.Max(e1, e2))))
                return covers_thin(r, q.P0, q.P1, q.P2, e0, e1, e2, area, near, size, eps - (height + r.Height));
            q.D0 = (q.P1 - q.P0) / e0; q.D1 = (q.P2 - q.P1) / e1; q.D2 = (q.P0 - q.P2) / e2;
            // the corners of E and how far they are from those of Q'
            double r0, r1, r2;
            q.E0 = q.P0 + inset(q.D2, q.D0, m, out r0); q.E1 = q.P1 + inset(q.D0, q.D1, m, out r1); q.E2 = q.P2 + inset(q.D1, q.D2, m, out r2);
            if (!(height + r.Height + Math.Max(r0, Math.Max(r1, r2)) <= eps))
                return covers_thin(r, q.P0, q.P1, q.P2, e0, e1, e2, area, near, size, eps - (height + r.Height));
            q.Limit = 0.5 * m;
            q.Box = new AxisAlignedBox2d(q.P0); q.Box.Contain(q.P1); q.Box.Contain(q.P2);
            if (!in_projection(r, near, (q.P0 + q.P1 + q.P2) / 3, q.Limit))
                return false;
            return r.Border.Length == 0 || clear(r, ref q, 0, r.Border.Length, 1);
        }

        // Covers for a triangle Q' (counterclockwise) that is nearly a segment, with the distance left in the plane (point 4 of the comment
        // of the class)
        bool covers_thin(Region r, Vector2d p0, Vector2d p1, Vector2d p2, double e0, double e1, double e2, double area, int near, double size, double left)
        {
            Vector2d p, d, center = (p0 + p1 + p2) / 3;
            double len;
            if (e0 >= e1 && e0 >= e2) { p = p0; d = p1 - p0; len = e0; }
            else if (e1 >= e2) { p = p1; d = p2 - p1; len = e1; }
            else { p = p2; d = p0 - p2; len = e2; }
            double k = Math.Max(left / 1024, size / (1L << 43));
            // (much more is left out at the ends than the shift: the side may leave a corner of the region at a small angle to its border)
            double e = Math.Max(left / 32, k);
            if (!(len > 4 * e) || !(area / len + k + e <= left))
                return false;
            d /= len;
            Index3i t = mesh.GetTriangle(near);
            Vector2d z = (r.ToPlane(mesh.GetVertex(t.a)) + r.ToPlane(mesh.GetVertex(t.b)) + r.ToPlane(mesh.GetVertex(t.c))) / 3;
            Vector2d shift = (inside(z, p, d) >= 0 ? k : -k) * new Vector2d(-d.y, d.x);
            Vector2d s0 = p + e * d + shift, s1 = p + (len - e) * d + shift;
            Vector2d s = p + Math.Max(e, Math.Min(len - e, (center - p).Dot(d))) * d + shift;
            return clear_of_segment(r, s0, s1, 0.5 * k) && clear_of_segment(r, s, z, 0.25 * k);
        }

        // is every border edge farther than limit from the segment (a, b)?
        static bool clear_of_segment(Region r, Vector2d a, Vector2d b, double limit)
        {
            Vector2d d = b - a;
            double len = d.Length;
            if (len > 0) d /= len;
            AxisAlignedBox2d box = new AxisAlignedBox2d(a);
            box.Contain(b);
            box.Expand(limit);
            return clear_of_segment(r, a, b, d, ref box, limit, 0, r.Border.Length, 1);
        }

        static bool clear_of_segment(Region r, Vector2d a, Vector2d b, Vector2d d, ref AxisAlignedBox2d sbox, double limit, int from, int to, int node)
        {
            AxisAlignedBox2d box = r.Boxes[node];
            // (the box beside the segment's line, on either side)
            if (!sbox.Intersects(box) || (d != Vector2d.Zero && (outside(ref box, a, d, -limit) || outside(ref box, a, -d, -limit))))
                return true;
            if (!leaf(r, node)) {
                int mid = (from + to) / 2;
                return clear_of_segment(r, a, b, d, ref sbox, limit, from, mid, 2 * node) && clear_of_segment(r, a, b, d, ref sbox, limit, mid, to, 2 * node + 1);
            }
            for (int k = from; k < to; ++k) {
                Vector2d p = r.Border[k].A, q = r.Border[k].B;
                double sp = edge_side(a, b, p), sq = edge_side(a, b, q), sa = edge_side(p, q, a), sb = edge_side(p, q, b);
                // (they cross, or an end of one is near the other: two segments that do not cross are closest at an end)
                if ((sp > 0) != (sq > 0) && (sa > 0) != (sb > 0))
                    return false;
                double l = limit * limit;
                if (distance_sqr(p, q, a) <= l || distance_sqr(p, q, b) <= l || distance_sqr(a, b, p) <= l || distance_sqr(a, b, q) <= l)
                    return false;
            }
            return true;
        }

        struct Query
        {
            // Q' (counterclockwise), the directions of its sides, E's corners, and the limit of the 2D tests
            public Vector2d P0, P1, P2, D0, D1, D2, E0, E1, E2;
            public double Limit;
            public AxisAlignedBox2d Box;
        }

        // from a corner of a counterclockwise triangle to the corner of the triangle m inside of its sides; din, dout: the unit directions
        // of the sides that end and start there. The way is along the bisector, m / sin(a / 2) long
        static Vector2d inset(Vector2d din, Vector2d dout, double m, out double length)
        {
            Vector2d u = dout - din;                                // (along the bisector, 2 cos(a / 2) long; a is the angle between dout and -din)
            double sin = din.x * dout.y - din.y * dout.x;           // sin(a) = 2 sin(a / 2) cos(a / 2)
            Vector2d w = u * (m / sin);
            length = w.Length;
            return w;
        }

        // is the point in the projection of the triangle, or at most limit away from it? (Often it is on an edge, eg on a regular grid, and
        // the rounding decides.) The centroid is m or more inside of E, so with limit <= m / 2 a point of the triangle next to it is in E
        bool in_projection(Region r, int tid, Vector2d p, double limit)
        {
            Index3i t = mesh.GetTriangle(tid);
            Vector2d a = r.ToPlane(mesh.GetVertex(t.a)), b = r.ToPlane(mesh.GetVertex(t.b)), c = r.ToPlane(mesh.GetVertex(t.c));
            if (edge_side(a, b, p) >= 0 && edge_side(b, c, p) >= 0 && edge_side(c, a, p) >= 0)
                return true;
            limit *= limit;
            return distance_sqr(a, b, p) <= limit || distance_sqr(b, c, p) <= limit || distance_sqr(c, a, p) <= limit;
        }

        static double distance_sqr(Vector2d a, Vector2d b, Vector2d p)
        {
            Vector2d d = b - a;
            double l = d.LengthSquared, t = l > 0 ? Math.Max(0, Math.Min(1, (p - a).Dot(d) / l)) : 0;
            return (a + t * d - p).LengthSquared;
        }

        // does no border edge of the node meet E?
        static bool clear(Region r, ref Query q, int from, int to, int node)
        {
            AxisAlignedBox2d box = r.Boxes[node];
            if (!q.Box.Intersects(box) || outside(ref box, q.P0, q.D0, q.Limit) || outside(ref box, q.P1, q.D1, q.Limit) || outside(ref box, q.P2, q.D2, q.Limit))
                return true;
            if (!leaf(r, node)) {
                int mid = (from + to) / 2;
                return clear(r, ref q, from, mid, 2 * node) && clear(r, ref q, mid, to, 2 * node + 1);
            }
            for (int k = from; k < to; ++k) {
                Vector2d a = r.Border[k].A, b = r.Border[k].B;
                if (Math.Max(inside(a, q.P0, q.D0), inside(b, q.P0, q.D0)) <= q.Limit || Math.Max(inside(a, q.P1, q.D1), inside(b, q.P1, q.D1)) <= q.Limit
                    || Math.Max(inside(a, q.P2, q.D2), inside(b, q.P2, q.D2)) <= q.Limit)
                    continue;
                // or E lies on one side of the edge's line
                double len = (b - a).Length;
                double s0 = edge_side(a, b, q.E0), s1 = edge_side(a, b, q.E1), s2 = edge_side(a, b, q.E2), limit = q.Limit * len;
                if (Math.Min(s0, Math.Min(s1, s2)) >= limit || Math.Max(s0, Math.Max(s1, s2)) <= -limit)
                    continue;
                return false;
            }
            return true;
        }

        // how far p is inside of the side through o along the unit direction d (left of it)
        static double inside(Vector2d p, Vector2d o, Vector2d d) { return d.x * (p.y - o.y) - d.y * (p.x - o.x); }

        // is the whole box less than limit inside of that side? Its innermost corner decides
        static bool outside(ref AxisAlignedBox2d box, Vector2d o, Vector2d d, double limit)
        {
            return inside(new Vector2d(d.y > 0 ? box.Min.x : box.Max.x, d.x > 0 ? box.Max.y : box.Min.y), o, d) <= limit;
        }

        // doubled signed area of (a, b, p): positive if p is left of a -> b
        static double edge_side(Vector2d a, Vector2d b, Vector2d p)
        {
            return (b.x - a.x) * (p.y - a.y) - (b.y - a.y) * (p.x - a.x);
        }
    }
}
