// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;

namespace g3
{
    /// <summary> Outcome of <see cref="Visibility2d"/>. </summary>
    public enum Visibility2dStatus
    {
        Success,
        /// <summary> The eye is not inside the domain of the mesh. </summary>
        EyeOutside,
        /// <summary> The eye lies on a wall (domain boundary or constraint edge); move it off the wall. </summary>
        EyeOnWall
    }

    /// <summary> What is visible from a point. </summary>
    public sealed class Visibility2dResult
    {
        public Visibility2dStatus Status { get; }
        public bool Ok => Status == Visibility2dStatus.Success;
        /// <summary> The visibility polygon, counter-clockwise, star-shaped around the eye (null unless <see cref="Ok"/>). </summary>
        public Polygon2d Polygon { get; }

        internal Visibility2dResult(Visibility2dStatus status, Polygon2d polygon)
        {
            Status = status; Polygon = polygon;
        }
    }

    /// <summary>
    /// Visibility polygon of a point inside the domain of a <see cref="ConstrainedMesh2"/> (walls are its boundary and constraint edges,
    /// so holes and free wall segments block sight) by triangular expansion (Bungiu, Hemmer, Hershberger, Huang and Kröller 2014): the
    /// view cone is carried from triangle to triangle and narrowed by their vertices, with exact orientation tests; no angles are computed.
    /// Only the triangles that can be seen are visited. Points where a sight ray hits a wall are computed in floating point; all other
    /// corners are mesh vertices. Parts of zero width (a wall seen exactly edge on, "antennae") are omitted. With walls
    /// that are only nearly collinear the polygon can have slivers and cross itself within the rounding of the hit points. One instance can answer many
    /// queries; it is not thread safe.
    /// </summary>
    public sealed class Visibility2d
    {
        readonly ConstrainedMesh2 mesh;
        readonly HashSet<long> constrained = new HashSet<long>(EdgeKeyComparer.Instance);

        public Visibility2d(ConstrainedMesh2 mesh)
        {
            this.mesh = mesh ?? throw new ArgumentNullException(nameof(mesh));
            foreach (Mesh2Subsegment s in mesh.Subsegments) constrained.Add(Key(s.A, s.B));
        }

        static long Key(int a, int b) => a < b ? ((long)a << 32) | (uint)b : ((long)b << 32) | (uint)a;

        static bool OnSegment(Vector2d a, Vector2d b, Vector2d p) =>
            ExactPredicates.Orient2d(a, b, p) == 0 && Math.Min(a.x, b.x) <= p.x && p.x <= Math.Max(a.x, b.x) && Math.Min(a.y, b.y) <= p.y && p.y <= Math.Max(a.y, b.y);

        /// <summary> The neighbour across edge k of triangle t (from vertex k to vertex k + 1), or -1 if that edge is a wall. </summary>
        int Open(int t, int k)
        {
            Index3i tr = mesh.Triangles[t];
            if (constrained.Contains(Key(tr[k], tr[(k + 1) % 3]))) return -1;
            return mesh.Neighbours[t][(k + 2) % 3];
        }

        struct Window
        {
            public int Triangle, Edge; // edge from vertex Edge to Edge + 1 of Triangle: right and left end as seen from the eye
            public Vector2d Right, Left; // the sight cone, given by two points (mesh vertices)
        }

        /// <summary> The part of the domain that is visible from <paramref name="eye"/>. </summary>
        public Visibility2dResult Compute(Vector2d eye)
        {
            if (!mesh.TryLocate(eye, out int first)) return new Visibility2dResult(Visibility2dStatus.EyeOutside, null);

            // every triangle that contains the eye (several if it lies on an edge or a vertex)
            var around = new List<int> { first };
            var inAround = new HashSet<int> { first };
            for (int i = 0; i < around.Count; ++i)
            {
                int t = around[i];
                Index3i tr = mesh.Triangles[t];
                for (int k = 0; k < 3; ++k)
                {
                    if (!OnSegment(mesh.Vertices[tr[k]], mesh.Vertices[tr[(k + 1) % 3]], eye)) continue;
                    int n = Open(t, k);
                    if (n < 0) return new Visibility2dResult(Visibility2dStatus.EyeOnWall, null);
                    if (inAround.Add(n)) around.Add(n);
                }
            }

            // the edges around them, counter-clockwise around the eye
            var start = new Dictionary<int, (int t, int k)>();
            foreach (int t in around)
            {
                Index3i tr = mesh.Triangles[t];
                for (int k = 0; k < 3; ++k)
                    if (!OnSegment(mesh.Vertices[tr[k]], mesh.Vertices[tr[(k + 1) % 3]], eye))
                        start[tr[k]] = (t, k);
            }
            int begin = int.MaxValue;
            foreach (int v in start.Keys) if (v < begin) begin = v;

            var points = new List<Vector2d>();
            var stack = new Stack<Window>();
            int at = begin;
            for (int count = 0; count < start.Count; ++count)
            {
                var (t, k) = start[at];
                Index3i tr = mesh.Triangles[t];
                at = tr[(k + 1) % 3];
                stack.Push(new Window { Triangle = t, Edge = k, Right = mesh.Vertices[tr[k]], Left = mesh.Vertices[at] });
                while (stack.Count > 0)
                    Expand(eye, stack.Pop(), stack, points);
            }
            return new Visibility2dResult(Visibility2dStatus.Success, Clean(points));
        }

        /// <summary> Sees through one edge: a wall adds its visible part, else the two other edges of the triangle behind it follow. </summary>
        void Expand(Vector2d eye, Window w, Stack<Window> stack, List<Vector2d> points)
        {
            Index3i tr = mesh.Triangles[w.Triangle];
            int ia = tr[w.Edge], ib = tr[(w.Edge + 1) % 3];
            Vector2d a = mesh.Vertices[ia], b = mesh.Vertices[ib];
            int n = Open(w.Triangle, w.Edge);
            if (n < 0)
            {
                points.Add(ExactPredicates.Orient2d(eye, w.Right, a) < 0 ? Hit(eye, w.Right, a, b) : a);
                points.Add(ExactPredicates.Orient2d(eye, w.Left, b) > 0 ? Hit(eye, w.Left, a, b) : b);
                return;
            }
            // the triangle behind: its vertex v opposite the edge (ib -> ia there)
            Index3i tn = mesh.Triangles[n];
            int j = 0;
            while (!(tn[j] == ib && tn[(j + 1) % 3] == ia)) ++j;
            Vector2d v = mesh.Vertices[tn[(j + 2) % 3]];
            bool rightOfCone = ExactPredicates.Orient2d(eye, w.Right, v) <= 0;
            bool leftOfCone = ExactPredicates.Orient2d(eye, w.Left, v) >= 0;
            // edges (a, v) from vertex j + 1 and (v, b) from vertex j + 2; the left one goes on the stack first, so the right one is seen first
            if (!leftOfCone) Push(eye, n, (j + 2) % 3, v, b, rightOfCone ? w.Right : v, w.Left, stack);
            if (!rightOfCone) Push(eye, n, (j + 1) % 3, a, v, w.Right, leftOfCone ? w.Left : v, stack);
        }

        static void Push(Vector2d eye, int t, int k, Vector2d s, Vector2d e, Vector2d coneRight, Vector2d coneLeft, Stack<Window> stack)
        {
            // narrow the cone to the angle of the edge (s right end, e left end)
            Vector2d right = ExactPredicates.Orient2d(eye, coneRight, s) > 0 ? s : coneRight;
            Vector2d left = ExactPredicates.Orient2d(eye, coneLeft, e) < 0 ? e : coneLeft;
            if (ExactPredicates.Orient2d(eye, right, left) <= 0) return; // no width left
            stack.Push(new Window { Triangle = t, Edge = k, Right = right, Left = left });
        }

        /// <summary> Where the ray from the eye through <paramref name="through"/> meets the line of the wall (a, b), inside the wall. </summary>
        static Vector2d Hit(Vector2d eye, Vector2d through, Vector2d a, Vector2d b)
        {
            Vector2d d = through - eye, e = b - a, f = a - eye;
            // scale by a power of two (exact) so that the products neither underflow nor overflow; u does not depend on the scale
            double s = InversePowerOfTwo(Math.Max(Math.Max(Math.Max(Math.Abs(d.x), Math.Abs(d.y)), Math.Max(Math.Abs(e.x), Math.Abs(e.y))), Math.Max(Math.Abs(f.x), Math.Abs(f.y))));
            Vector2d sd = d * s, se = e * s, sf = f * s;
            double den = sd.x * se.y - sd.y * se.x;
            if (den == 0) return a;
            double u = -(sd.x * sf.y - sd.y * sf.x) / den;
            if (u < 0) u = 0; else if (u > 1) u = 1;
            return a + u * e;
        }

        /// <summary> 2^-e for the binary exponent e of x. </summary>
        static double InversePowerOfTwo(double x)
        {
            int exponent = (int)((BitConverter.DoubleToInt64Bits(x) >> 52) & 0x7ff);
            return BitConverter.Int64BitsToDouble((long)Math.Max(1, 2046 - exponent) << 52);
        }

        static Polygon2d Clean(List<Vector2d> pts)
        {
            var clean = new List<Vector2d>(pts.Count);
            foreach (Vector2d p in pts)
                if (clean.Count == 0 || clean[clean.Count - 1] != p) clean.Add(p);
            while (clean.Count > 1 && clean[0] == clean[clean.Count - 1]) clean.RemoveAt(clean.Count - 1);
            // drop vertices in the middle of a straight run
            var result = new List<Vector2d>(clean.Count);
            int n = clean.Count;
            for (int i = 0; i < n; ++i)
            {
                Vector2d prev = clean[(i + n - 1) % n], p = clean[i], next = clean[(i + 1) % n];
                // (p between prev and next, compared per coordinate: a dot product underflows at small scales)
                if (ExactPredicates.Orient2d(prev, p, next) == 0 &&
                    (prev.x != p.x ? (p.x > prev.x ? next.x > p.x : next.x < p.x) : (p.y > prev.y ? next.y > p.y : next.y < p.y))) continue;
                result.Add(p);
            }
            var poly = new Polygon2d();
            foreach (Vector2d p in result) poly.AppendVertex(p);
            return poly;
        }
    }
}
