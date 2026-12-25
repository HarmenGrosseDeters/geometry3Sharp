// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
// The geometry of TerrainPolygonStatistics. Every combinatorial decision is made in integers: all plan coordinates are integers after one
// common power-of-two scaling, and every constructed point is the meet of two integer lines, kept as homogeneous integers (X : Y : W).
// Every term of an area or an integral is an exact ratio, rounded once to a double-word with a bound and summed in value order.
// Areas are boundary sums (Green): the boundary of a set of points is made of the pieces of the region outlines that have it on one side.
using System;
using System.Collections.Generic;
using System.Numerics;
using g3;

namespace gs
{
    public sealed partial class TerrainPolygonStatistics
    {
        // ---- integers and rounding

        static int MinExponent(double value)
        {
            int e = int.MaxValue;
            TerrainProfile.AccumMinExp(value, ref e);
            return e;
        }

        // value / 2^baseExp, an integer for baseExp <= MinExponent(value)
        static BigInteger Scaled(double value, int baseExp) { return TerrainProfile.ScaledInt(value, baseExp); }

        static double Power2(int e)
        {
            return BitConverter.Int64BitsToDouble((long)(e + 1023) << 52);      // -1022 <= e <= 1023
        }

        static double Times2(double v, int e)
        {
            for (; e > 1000; e -= 1000) v *= Power2(1000);
            for (; e < -1000; e += 1000) v *= Power2(-1000);
            return v * Power2(e);
        }

        static int BitLength(BigInteger n)
        {
            byte[] bytes = n.ToByteArray();                 // little endian, n > 0: the top byte may be a zero sign byte
            int i = bytes.Length - 1;
            while (i > 0 && bytes[i] == 0) --i;
            int length = 8 * i;
            for (int b = bytes[i]; b != 0; b >>= 1) ++length;
            return length;
        }

        /// <summary> num / den * 2^exp as a double-word; the result depends on the value only, not on how it is written as a ratio </summary>
        static DoubleWord Ratio(BigInteger num, BigInteger den, int exp)
        {
            if (num.IsZero) return DoubleWord.Of(0);
            bool negative = (num.Sign < 0) != (den.Sign < 0);
            BigInteger n = BigInteger.Abs(num), d = BigInteger.Abs(den);
            int shift = 107 - (BitLength(n) - BitLength(d));
            BigInteger q = shift >= 0 ? (n << shift) / d : n / (d << -shift);
            while (q >= (BigInteger.One << 107)) { q >>= 1; --shift; }
            while (q < (BigInteger.One << 106)) { ++shift; q = shift >= 0 ? (n << shift) / d : n / (d << -shift); }
            int e = exp - shift;
            if (e < -560)                                   // below the range of the double-word: 0 with that as its bound
                return new DoubleWord(0, 0, Power2(-450));
            if (e > 370)
                return DoubleWord.Invalid;
            double hi = (double)(long)(q >> 54) * Power2(54 + e);
            double lo = (double)(long)((q >> 1) & ((BigInteger.One << 53) - 1)) * Power2(1 + e);
            double s = hi + lo, t = lo - (s - hi);
            if (negative) { s = -s; t = -t; }
            return new DoubleWord(s, t, Math.Abs(s) * Power2(-103));
        }

        /// <summary> a sum that does not depend on the order in which the terms arrive </summary>
        static DoubleWord Sum(List<DoubleWord> terms)
        {
            terms.Sort((a, b) => a.Hi != b.Hi ? a.Hi.CompareTo(b.Hi) : a.Lo != b.Lo ? a.Lo.CompareTo(b.Lo) : a.Err.CompareTo(b.Err));
            DoubleWord sum = DoubleWord.Of(0);
            foreach (var t in terms)
                sum += t;
            return sum;
        }

        static double Round(DoubleWord x, int exp, ref double bound)
        {
            if (!x.IsValid)                                 // no bound: no number
                return double.NaN;
            double v = x.Hi + x.Lo;
            double rest = (x.Hi - v) + x.Lo;
            double result = Times2(v, exp) + 0.0;
            // (a result below the normal range is rounded once more)
            double below = v != 0 && Math.Abs(result) < Power2(-1022) ? double.Epsilon : 0;
            bound = Math.Max(bound, Times2((x.Err + Math.Abs(rest)) * (1 + Power2(-40)), exp) + below);
            return result;
        }

        // ---- points, lines, edges

        readonly struct Point
        {
            public readonly BigInteger X, Y, W;             // W > 0
            public readonly double ApproxX, ApproxY;        // within 4 units in the last place, or infinite, or NaN

            public Point(BigInteger x, BigInteger y, BigInteger w)
            {
                if (w.Sign < 0) { x = -x; y = -y; w = -w; }
                X = x; Y = y; W = w;
                double dw = (double)w;
                if (double.IsInfinity(dw))
                    dw = double.NaN;                        // (x / infinity would give 0 for a value that is not)
                ApproxX = (double)x / dw;
                ApproxY = (double)y / dw;
            }

            public bool SameAs(in Point o) { return X * o.W == o.X * W && Y * o.W == o.Y * W; }
        }

        // the line A x + B y + C = 0, positive on the left of its direction (B, -A)
        readonly struct Line
        {
            public readonly BigInteger A, B, C;
            public Line(BigInteger a, BigInteger b, BigInteger c) { A = a; B = b; C = c; }

            public static Line Through(in Point p, in Point q)
            {
                return new Line(p.Y * q.W - q.Y * p.W, q.X * p.W - p.X * q.W, p.X * q.Y - q.X * p.Y);
            }

            public Line Reversed { get { return new Line(-A, -B, -C); } }
            public int Side(in Point p) { return (A * p.X + B * p.Y + C * p.W).Sign; }

            public Point Meet(in Line o) { return new Point(B * o.C - o.B * C, C * o.A - o.C * A, A * o.B - o.A * B); }

            /// <summary> the sign of the position of q after p along the direction </summary>
            public int Order(in Point p, in Point q) { return ((B * q.X - A * q.Y) * p.W - (B * p.X - A * p.Y) * q.W).Sign; }

            public bool SameDirection(in Line o) { return (A * o.A + B * o.B).Sign > 0; }

            /// <summary> strictly between p and q, for a point of this line </summary>
            public bool Between(in Point p, in Point q, in Point x) { return Order(p, x) > 0 && Order(x, q) > 0; }
        }

        sealed class Edge
        {
            public Point U, V;
            public Line Line;                               // from U to V, the region on the left
            public double MinX, MinY, MaxX, MaxY;           // of the approximations, widened: a box test can only keep too much

            public Edge(in Point u, in Point v, in Line line)
            {
                U = u; V = v; Line = line;
                double mx = 1e-9 * Math.Max(Math.Abs(u.ApproxX), Math.Abs(v.ApproxX));
                double my = 1e-9 * Math.Max(Math.Abs(u.ApproxY), Math.Abs(v.ApproxY));
                MinX = Math.Min(u.ApproxX, v.ApproxX) - mx; MaxX = Math.Max(u.ApproxX, v.ApproxX) + mx;
                MinY = Math.Min(u.ApproxY, v.ApproxY) - my; MaxY = Math.Max(u.ApproxY, v.ApproxY) + my;
            }

            // (negated comparisons: a NaN of an overflowed approximation keeps the pair)
            public bool Misses(Edge o) { return MinX > o.MaxX || o.MinX > MaxX || MinY > o.MaxY || o.MinY > MaxY; }

            /// <summary> Line.Side, decided in doubles where their rounding cannot change the sign (NaN and infinity decide nothing) </summary>
            public int Side(in Point p)
            {
                double ux = U.ApproxX, uy = U.ApproxY, vx = V.ApproxX, vy = V.ApproxY, x = p.ApproxX, y = p.ApproxY;
                double turn = (vx - ux) * (y - uy) - (vy - uy) * (x - ux);
                // some 90 units in the last place of the largest products; the constant covers underflow
                double doubt = 1e-14 * ((Math.Abs(vx) + Math.Abs(ux)) * (Math.Abs(y) + Math.Abs(uy))
                    + (Math.Abs(vy) + Math.Abs(uy)) * (Math.Abs(x) + Math.Abs(ux))) + 1e-290;
                if (turn > doubt) return 1;
                if (turn < -doubt) return -1;
                return Line.Side(p);
            }
        }

        // the items of a list by their boxes: a binary tree that halves the longer side. An unbounded side finds what a ray can meet.
        sealed class BoxTree
        {
            readonly int[] order;
            readonly AxisAlignedBox2d[] boxes, nodes;       // of the items; of the ranges, stored at their middle

            public BoxTree(AxisAlignedBox2d[] boxes)
            {
                this.boxes = boxes;
                nodes = new AxisAlignedBox2d[boxes.Length];
                order = new int[boxes.Length];
                for (int i = 0; i < order.Length; ++i)
                    order[i] = i;
                Build(0, order.Length, new double[order.Length]);
            }

            void Build(int from, int to, double[] key)
            {
                if (from >= to)
                    return;
                var all = boxes[order[from]];
                for (int i = from + 1; i < to; ++i) {
                    var b = boxes[order[i]];
                    all = new AxisAlignedBox2d(Math.Min(all.Min.x, b.Min.x), Math.Min(all.Min.y, b.Min.y), Math.Max(all.Max.x, b.Max.x), Math.Max(all.Max.y, b.Max.y));
                }
                bool wide = all.Max.x - all.Min.x > all.Max.y - all.Min.y;
                for (int i = from; i < to; ++i)
                    key[i] = wide ? boxes[order[i]].Min.x : boxes[order[i]].Min.y;
                Array.Sort(key, order, from, to - from);
                int mid = (from + to) / 2;
                nodes[mid] = all;
                Build(from, mid, key);
                Build(mid + 1, to, key);
            }

            static bool Apart(in AxisAlignedBox2d b, double x0, double y0, double x1, double y1)
                => b.Min.x > x1 || b.Max.x < x0 || b.Min.y > y1 || b.Max.y < y0;

            /// <summary> the items in the order of the tree: any stretch of it lies close together </summary>
            public int[] Order { get { return order; } }

            /// <summary> the items whose box meets the given one, in ascending order </summary>
            public List<int> Query(double x0, double y0, double x1, double y1)
            {
                var found = new List<int>();
                Query(0, order.Length, x0, y0, x1, y1, found);
                found.Sort();
                return found;
            }

            void Query(int from, int to, double x0, double y0, double x1, double y1, List<int> found)
            {
                if (from >= to)
                    return;
                int mid = (from + to) / 2;
                if (Apart(nodes[mid], x0, y0, x1, y1))
                    return;
                Query(from, mid, x0, y0, x1, y1, found);
                if (!Apart(boxes[order[mid]], x0, y0, x1, y1))
                    found.Add(order[mid]);
                Query(mid + 1, to, x0, y0, x1, y1, found);
            }
        }

        // edges with their box tree
        sealed class EdgeSet
        {
            public readonly List<Edge> All;
            readonly BoxTree tree;
            public readonly Chains Closed;                  // null if the edges are no rings, each in its order

            public EdgeSet(List<Edge> edges, int[] ringStarts = null)
            {
                if (ringStarts != null) Closed = new Chains(edges, ringStarts);
                All = edges;
                if (edges.Count > 16)                       // a few edges are faster read one by one
                    tree = new BoxTree(edges.ConvertAll(e => new AxisAlignedBox2d(e.MinX, e.MinY, e.MaxX, e.MaxY)).ToArray());
            }

            /// <summary> at least every edge whose box meets the given one, in the order of All; the caller still tests each </summary>
            public List<Edge> Near(double x0, double y0, double x1, double y1)
            {
                if (tree == null || double.IsNaN(x0 + y0) || double.IsNaN(y1))
                    return All;
                var found = tree.Query(x0, y0, x1, y1);
                var list = new List<Edge>(found.Count);
                foreach (int i in found)
                    list.Add(All[i]);
                return list;
            }
        }

        struct Piece
        {
            public Point U, V;
        }

        enum Where { Outside, Inside, OnSame, OnOpposite }

        /// <summary> where the point m of a piece with line along lies, for a region given by its outline (winding number) </summary>
        static Where Locate(EdgeSet region, in Point m, in Line along)
        {
            int winding = 0;
            double mx = m.ApproxX, my = m.ApproxY;
            double sx = 1e-9 * Math.Abs(mx), sy = 1e-9 * Math.Abs(my);
            Edge on = null;
            if (region.Closed != null)
                region.Closed.Wind(m, ref winding, ref on);
            else
                foreach (var e in region.Near(mx - sx, my - sy, double.MaxValue, my + sy))
                    if (!(e.MinY > my + sy || e.MaxY < my - sy || e.MaxX < mx - sx) && !Wind(e, m, ref winding)) {
                        on = e;
                        break;
                    }
            if (on != null)
                return on.Line.SameDirection(along) ? Where.OnSame : Where.OnOpposite;
            return winding != 0 ? Where.Inside : Where.Outside;
        }

        static bool Below(in Point p, in Point m)
        {
            double rise = p.ApproxY - m.ApproxY, doubt = 1e-14 * (Math.Abs(p.ApproxY) + Math.Abs(m.ApproxY)) + 1e-290;
            if (rise > doubt) return false;
            if (rise < -doubt) return true;
            return (p.Y * m.W - m.Y * p.W).Sign <= 0;
        }

        // the crossing of the ray from m to the right with e; false if m lies on e
        static bool Wind(Edge e, in Point m, ref int winding)
        {
            int side = e.Side(m);
            if (side == 0 && e.Line.Order(e.U, m) >= 0 && e.Line.Order(m, e.V) >= 0)
                return false;
            bool uBelow = Below(e.U, m), vBelow = Below(e.V, m);
            if (uBelow && !vBelow && side > 0) ++winding;
            else if (!uBelow && vBelow && side < 0) --winding;
            return true;
        }

        // Rings, one after the other, as a tree of halves. Where a stretch of edges lies all to the right of the start of a ray, its crossings
        // add up to (first point below the ray) - (last point below the ray) for each part of a ring in it: the points between cancel, and a
        // whole ring adds nothing. So only the two cut ends of the stretch count, and only edges near the start of the ray are looked at.
        sealed class Chains
        {
            readonly List<Edge> edges;
            readonly int[] start;                           // of each edge: the first edge of its ring
            readonly AxisAlignedBox2d[] boxes;              // of the ranges, stored at their middle

            public Chains(List<Edge> edges, int[] start)
            {
                this.edges = edges;
                this.start = start;
                boxes = new AxisAlignedBox2d[edges.Count];
                Build(0, edges.Count);
            }

            AxisAlignedBox2d Build(int from, int to)
            {
                int mid = (from + to) / 2;
                var e = edges[mid];
                var box = new AxisAlignedBox2d(e.MinX, e.MinY, e.MaxX, e.MaxY);
                for (int half = 0; half < 2; ++half) {
                    int a = half == 0 ? from : mid + 1, b = half == 0 ? mid : to;
                    if (a >= b) continue;
                    var o = Build(a, b);
                    box = new AxisAlignedBox2d(Math.Min(box.Min.x, o.Min.x), Math.Min(box.Min.y, o.Min.y), Math.Max(box.Max.x, o.Max.x), Math.Max(box.Max.y, o.Max.y));
                }
                return boxes[mid] = box;                    // (Math.Min and Max keep a NaN)
            }

            public void Wind(in Point m, ref int winding, ref Edge on) { Wind(0, edges.Count, m, ref winding, ref on); }

            void Wind(int from, int to, in Point m, ref int winding, ref Edge on)
            {
                if (from >= to || on != null)
                    return;
                int mid = (from + to) / 2;
                var box = boxes[mid];
                double sx = 1e-9 * Math.Abs(m.ApproxX), sy = 1e-9 * Math.Abs(m.ApproxY);
                if (box.Min.y > m.ApproxY + sy || box.Max.y < m.ApproxY - sy || box.Max.x < m.ApproxX - sx)
                    return;
                if (box.Min.x > m.ApproxX + sx) {
                    winding += (Below(edges[from].U, m) ? 1 : 0) - (Below(edges[start[from]].U, m) ? 1 : 0)
                             + (Below(edges[start[to - 1]].U, m) ? 1 : 0) - (Below(edges[to - 1].V, m) ? 1 : 0);
                    return;
                }
                Wind(from, mid, m, ref winding, ref on);
                if (on != null)
                    return;
                if (!TerrainPolygonStatistics.Wind(edges[mid], m, ref winding)) {
                    on = edges[mid];
                    return;
                }
                Wind(mid + 1, to, m, ref winding, ref on);
            }
        }

        /// <summary>
        /// The boundaries of the sets S(in region 0, in region 1, ...), bit r of the argument for region r. split[r]: the edges of region r that
        /// can meet the window of interest; locate[r]: those a ray from a point of the window can meet. Each set's pieces have it on the left.
        /// </summary>
        static List<Piece>[] Boundaries(EdgeSet[] split, EdgeSet[] locate, Func<int, bool>[] sets)
        {
            var result = new List<Piece>[sets.Length];
            for (int s = 0; s < sets.Length; ++s)
                result[s] = new List<Piece>();
            var cuts = new List<Point>();
            for (int r = 0; r < split.Length; ++r) {
                foreach (var e in split[r].All) {
                    cuts.Clear();
                    cuts.Add(e.U);
                    for (int q = 0; q < split.Length; ++q) {
                        if (q == r) continue;
                        foreach (var f in split[q].Near(e.MinX, e.MinY, e.MaxX, e.MaxY)) {
                            if (e.Misses(f)) continue;
                            int t1 = e.Side(f.U), t2 = e.Side(f.V);
                            if (t1 == 0 && t2 == 0) {
                                if (e.Line.Between(e.U, e.V, f.U)) cuts.Add(f.U);
                                if (e.Line.Between(e.U, e.V, f.V)) cuts.Add(f.V);
                            } else if (t1 * t2 <= 0 && f.Side(e.U) * f.Side(e.V) < 0) {
                                cuts.Add(e.Line.Meet(f.Line));
                            }
                        }
                    }
                    if (cuts.Count > 2) {
                        Line along = e.Line;
                        cuts.Sort((a, b) => along.Order(b, a));
                    }
                    cuts.Add(e.V);
                    Point from = cuts[0];
                    for (int i = 1; i < cuts.Count; ++i) {
                        Point to = cuts[i];
                        if (from.SameAs(to)) continue;
                        var mid = new Point(from.X * to.W + to.X * from.W, from.Y * to.W + to.Y * from.W, 2 * from.W * to.W);
                        int left = 1 << r, right = 0;
                        bool earlier = false;
                        for (int q = 0; q < split.Length && !earlier; ++q) {
                            if (q == r) continue;
                            Where w = Locate(locate[q], mid, e.Line);
                            if (w == Where.Inside) { left |= 1 << q; right |= 1 << q; }
                            else if (w == Where.OnSame) { left |= 1 << q; earlier = q < r; }
                            else if (w == Where.OnOpposite) { right |= 1 << q; earlier = q < r; }
                        }
                        if (!earlier) {                     // a piece shared with an earlier region is taken from that one
                            for (int s = 0; s < sets.Length; ++s) {
                                bool l = sets[s](left), rt = sets[s](right);
                                if (l && !rt) result[s].Add(new Piece { U = from, V = to });
                                else if (!l && rt) result[s].Add(new Piece { U = to, V = from });
                            }
                        }
                        from = to;
                    }
                }
            }
            return result;
        }

        // ---- the frame of one call

        sealed class Frame
        {
            public readonly int PlanExp, HeightExp;         // coordinate = integer * 2^exp
            public readonly int PlanScale, HeightScale;     // results are computed for coordinates / 2^scale
            public readonly BigInteger Datum;
            public readonly double DatumValue;

            public Frame(DMesh3[] meshes, Vector2d[][][] rings, double datum)
            {
                int plan = int.MaxValue, height = int.MaxValue;
                double extent = 0, top = Math.Abs(datum);
                foreach (var mesh in meshes) {
                    double x0 = double.MaxValue, y0 = double.MaxValue, x1 = double.MinValue, y1 = double.MinValue;
                    foreach (int vid in mesh.VertexIndices()) {
                        if (mesh.GetVtxTriangleCount(vid) == 0) continue;
                        Vector3d v = mesh.GetVertex(vid);
                        plan = Math.Min(plan, Math.Min(MinExponent(v.x), MinExponent(v.y)));
                        height = Math.Min(height, MinExponent(v.z));
                        x0 = Math.Min(x0, v.x); x1 = Math.Max(x1, v.x);
                        y0 = Math.Min(y0, v.y); y1 = Math.Max(y1, v.y);
                        top = Math.Max(top, Math.Abs(v.z));
                    }
                    extent = Math.Max(extent, Math.Max(x1 - x0, y1 - y0));
                }
                foreach (var polygon in rings)
                    foreach (var ring in polygon)
                        foreach (var v in ring)
                            if (Usable(v.x) && Usable(v.y))
                                plan = Math.Min(plan, Math.Min(MinExponent(v.x), MinExponent(v.y)));
                height = Math.Min(height, MinExponent(datum));
                PlanExp = plan == int.MaxValue ? 0 : plan;
                HeightExp = height == int.MaxValue ? 0 : height;
                PlanScale = extent > 0 ? Exponent(extent) : 0;
                HeightScale = top > 0 ? Exponent(top) : 0;
                Datum = Scaled(datum, HeightExp);
                DatumValue = datum;
            }

            static int Exponent(double positive) { return MinExponent(positive) + 52; }

            public Point Plan(double x, double y) { return new Point(Scaled(x, PlanExp), Scaled(y, PlanExp), BigInteger.One); }

            /// <summary> exponent that turns an area in integer units into the computing units </summary>
            public int AreaUnit { get { return 2 * (PlanExp - PlanScale); } }
            public int ValueUnit { get { return HeightExp - HeightScale; } }
        }

        static bool Usable(double v) { return Math.Abs(v) <= TerrainInputRange.MaxMagnitude; }

        // ---- surfaces

        sealed class Surface
        {
            public readonly Triangle3d[] Triangles;         // counter-clockwise in plan, from the lexicographically smallest corner
            public readonly TriangleQuadtree2d Tree;
            public readonly List<Edge> Outline;             // the boundary of the covered plan region
            public readonly Point Low;                      // the lower left corner of the triangles

            public Surface(DMesh3 mesh, Frame frame)
            {
                var triangles = new List<Triangle3d>(mesh.TriangleCount);
                var net = new Dictionary<(double, double, double, double), int>();
                foreach (int tid in mesh.TriangleIndices()) {
                    Index3i t = mesh.GetTriangle(tid);
                    Vector3d a = mesh.GetVertex(t.a), b = mesh.GetVertex(t.b), c = mesh.GetVertex(t.c);
                    int turn = ExactPredicates.Orient2d(a.xy, b.xy, c.xy);
                    if (turn == 0) continue;
                    if (turn < 0) { Vector3d x = b; b = c; c = x; }
                    while (Less(b, a) || Less(c, a)) { Vector3d x = a; a = b; b = c; c = x; }
                    triangles.Add(new Triangle3d(a, b, c));
                    Count(net, a, b); Count(net, b, c); Count(net, c, a);
                }
                Triangles = triangles.ToArray();
                double left = double.MaxValue, bottom = double.MaxValue;
                foreach (var t in Triangles) {
                    left = Math.Min(left, t.V0.x);          // V0 has the smallest x
                    bottom = Math.Min(bottom, Math.Min(t.V0.y, Math.Min(t.V1.y, t.V2.y)));
                }
                Low = Triangles.Length > 0 ? frame.Plan(left, bottom) : frame.Plan(0, 0);
                Tree = TriangleQuadtree2d.Over(Triangles);
                Outline = OutlineOf(net, frame);
            }

            static bool Less(Vector3d a, Vector3d b) { return a.x < b.x || (a.x == b.x && a.y < b.y); }

            // the directed edges, opposite ones cancelling
            static void Count(Dictionary<(double, double, double, double), int> net, Vector3d a, Vector3d b)
            {
                bool forward = Less(a, b);
                var key = forward ? (a.x + 0.0, a.y + 0.0, b.x + 0.0, b.y + 0.0) : (b.x + 0.0, b.y + 0.0, a.x + 0.0, a.y + 0.0);
                net.TryGetValue(key, out int n);
                n += forward ? 1 : -1;
                if (n == 0) net.Remove(key);
                else net[key] = n;
            }

            // edges that remain may still cancel in part (walls, T-junctions): sweep along each supporting line
            static List<Edge> OutlineOf(Dictionary<(double, double, double, double), int> net, Frame frame)
            {
                var lines = new Dictionary<(BigInteger, BigInteger, BigInteger), List<(Point, int)>>();
                var keys = new List<(double, double, double, double)>(net.Keys);
                keys.Sort();
                foreach (var key in keys) {
                    Point p = frame.Plan(key.Item1, key.Item2), q = frame.Plan(key.Item3, key.Item4);      // p before q
                    Line line = Line.Through(p, q);
                    BigInteger g = BigInteger.GreatestCommonDivisor(BigInteger.GreatestCommonDivisor(line.A, line.B), line.C);
                    var id = (line.A / g, line.B / g, line.C / g);
                    if (!lines.TryGetValue(id, out var events))
                        lines[id] = events = new List<(Point, int)>();
                    events.Add((p, net[key]));
                    events.Add((q, -net[key]));
                }
                var outline = new List<Edge>();
                foreach (var pair in lines) {
                    var line = new Line(pair.Key.Item1, pair.Key.Item2, pair.Key.Item3);
                    var events = pair.Value;
                    events.Sort((a, b) => line.Order(b.Item1, a.Item1));
                    int count = 0, open = 0;
                    Point start = default;
                    for (int i = 0; i < events.Count; ) {
                        Point at = events[i].Item1;
                        for (; i < events.Count && events[i].Item1.SameAs(at); ++i)
                            count += events[i].Item2;
                        int now = Math.Sign(count);
                        if (now == open) continue;
                        if (open > 0) outline.Add(new Edge(start, at, line));
                        else if (open < 0) outline.Add(new Edge(at, start, line.Reversed));
                        open = now;
                        start = at;
                    }
                }
                return outline;
            }
        }

        // ---- convex pieces of the surfaces

        struct Corner
        {
            public Point At;
            public Line Next;                               // of the edge to the next corner, the inside on the left
        }

        // the part of a convex polygon on the left of or on the line; empty if it has no area
        static List<Corner> Clip(List<Corner> polygon, in Line line)
        {
            var result = new List<Corner>(polygon.Count + 1);
            int n = polygon.Count;
            var side = new int[n];
            for (int i = 0; i < n; ++i)
                side[i] = line.Side(polygon[i].At);
            for (int i = 0; i < n; ++i) {
                Corner a = polygon[i];
                int sa = side[i], sb = side[(i + 1) % n];
                if (sa > 0) {
                    result.Add(a);
                    if (sb < 0) result.Add(new Corner { At = a.Next.Meet(line), Next = line });
                } else if (sa == 0) {
                    result.Add(new Corner { At = a.At, Next = sb < 0 ? line : a.Next });
                } else if (sb > 0) {
                    result.Add(new Corner { At = a.Next.Meet(line), Next = a.Next });
                }
            }
            if (result.Count > 2)
                foreach (var c in result)
                    if (result[0].Next.Side(c.At) != 0)
                        return result;
            result.Clear();
            return result;
        }

        // a triangle of a surface in integers: plan corners, heights and the plane height = (Gx x + Gy y + G) / Det
        struct Facet
        {
            public Point P0, P1, P2;
            public BigInteger Z0, Z1, Z2, Det, Gx, Gy, G;

            public Facet(in Triangle3d t, Frame frame)
            {
                P0 = frame.Plan(t.V0.x, t.V0.y); P1 = frame.Plan(t.V1.x, t.V1.y); P2 = frame.Plan(t.V2.x, t.V2.y);
                Z0 = Scaled(t.V0.z, frame.HeightExp); Z1 = Scaled(t.V1.z, frame.HeightExp); Z2 = Scaled(t.V2.z, frame.HeightExp);
                BigInteger ux = P1.X - P0.X, uy = P1.Y - P0.Y, uz = Z1 - Z0, vx = P2.X - P0.X, vy = P2.Y - P0.Y, vz = Z2 - Z0;
                Det = ux * vy - uy * vx;
                Gx = uz * vy - vz * uy;
                Gy = ux * vz - vx * uz;
                G = Z0 * Det - Gx * P0.X - Gy * P0.Y;
            }

            public List<Corner> Corners()
            {
                return new List<Corner> {
                    new Corner { At = P0, Next = Line.Through(P0, P1) },
                    new Corner { At = P1, Next = Line.Through(P1, P2) },
                    new Corner { At = P2, Next = Line.Through(P2, P0) } };
            }
        }

        // the linear function (Gx x + Gy y + G) / Det over a piece: a height or a difference of heights
        struct Plane
        {
            public BigInteger Gx, Gy, G, Det;               // Det > 0
            public BigInteger Times(in Point p) { return Gx * p.X + Gy * p.Y + G * p.W; }      // value * Det * W
        }

        // ---- one polygon

        sealed class Totals
        {
            public readonly List<DoubleWord> Raw = new List<DoubleWord>(), Positive = new List<DoubleWord>(), Negative = new List<DoubleWord>();
            public bool Any;
            public BigInteger LowNum, LowDen, HighNum, HighDen;

            // terms are summed in value order and extrema compared exactly: the order of the blocks does not show
            public void Add(Totals o)
            {
                Raw.AddRange(o.Raw); Positive.AddRange(o.Positive); Negative.AddRange(o.Negative);
                if (!o.Any) return;
                Value(o.LowNum, o.LowDen);
                Value(o.HighNum, o.HighDen);
            }

            public void Value(BigInteger num, BigInteger den)
            {
                if (!Any || num * LowDen < LowNum * den) { LowNum = num; LowDen = den; }
                if (!Any || num * HighDen > HighNum * den) { HighNum = num; HighDen = den; }
                Any = true;
            }
        }

        static BigInteger TwiceArea(in Point u, in Point v, in Point o)          // times U.W V.W
        {
            return (u.X - o.X * u.W) * (v.Y - o.Y * v.W) - (u.Y - o.Y * u.W) * (v.X - o.X * v.W);
        }

        static DoubleWord Area(List<Piece> boundary, in Point o, Frame frame)
        {
            var terms = new List<DoubleWord>(boundary.Count);
            foreach (var piece in boundary)
                terms.Add(Ratio(TwiceArea(piece.U, piece.V, o), 2 * piece.U.W * piece.V.W, frame.AreaUnit));
            return Sum(terms);
        }

        // the integral of f - shift over the region inside the boundary, one term per piece (fan from o)
        static void Integrate(List<Piece> boundary, in Point o, in Plane f, in BigInteger shift, Frame frame, List<DoubleWord> terms, BigInteger sign)
        {
            BigInteger atOrigin = f.Times(o) - shift * f.Det;
            foreach (var piece in boundary) {
                Point u = piece.U, v = piece.V;
                BigInteger area = TwiceArea(u, v, o);
                if (area.IsZero) continue;
                BigInteger fu = f.Times(u) - shift * f.Det * u.W, fv = f.Times(v) - shift * f.Det * v.W;
                BigInteger sum = atOrigin * u.W * v.W + fu * v.W + fv * u.W;
                BigInteger w = u.W * v.W;
                terms.Add(Ratio(sign * area * sum, 6 * w * w * f.Det, frame.AreaUnit + frame.ValueUnit));
            }
        }

        // the whole piece is strictly on one side of the line of e
        static bool Passes(Edge e, List<Corner> corners)
        {
            int side = e.Side(corners[0].At);
            for (int i = 1; i < corners.Count && side != 0; ++i)
                if (e.Side(corners[i].At) != side)
                    return false;
            return side != 0;
        }

        /// <summary> the boundary of polygon intersected with the convex piece, or null </summary>
        static List<Piece> Intersection(PlanPolygon polygon, List<Corner> corners)
        {
            int n = corners.Count;
            var convex = new List<Edge>(n);
            for (int i = 0; i < n; ++i)
                if (!corners[i].At.SameAs(corners[(i + 1) % n].At))
                    convex.Add(new Edge(corners[i].At, corners[(i + 1) % n].At, corners[i].Next));
            double x0 = double.MaxValue, y0 = double.MaxValue, x1 = double.MinValue, y1 = double.MinValue;
            foreach (var f in convex) {
                x0 = Math.Min(x0, f.MinX); y0 = Math.Min(y0, f.MinY);
                x1 = Math.Max(x1, f.MaxX); y1 = Math.Max(y1, f.MaxY);
            }
            // every outline edge that can reach into the piece, also one that stays inside it (a small hole)
            // (a long slanted edge has a box that meets far more pieces than the edge itself)
            var near = polygon.Edges.Near(x0, y0, x1, y1).FindAll(e => !(e.MinX > x1 || e.MaxX < x0 || e.MinY > y1 || e.MaxY < y0) && !Passes(e, corners));
            var inside = new EdgeSet(convex);
            var pieces = Boundaries(new[] { new EdgeSet(near), inside }, new[] { polygon.Edges, inside }, new Func<int, bool>[] { bits => bits == 3 })[0];
            return pieces.Count > 0 ? pieces : null;
        }

        sealed class PlanPolygon
        {
            public EdgeSet Edges;                           // outer ring counter-clockwise, holes clockwise
            public BigInteger TwiceArea;                    // in integer units
            public AxisAlignedBox2d Box;                    // in the coordinates of the input
            public AxisAlignedBox2d[] EdgeBoxes;            // of their edges, in the coordinates of the input
            public Vector2d[] From, To;                     // their ends, in the order of the boxes
            public BoxTree EdgeTree;                         // over the boxes

            /// <summary> no edge of the outline comes near the box: what lies in it is all inside or all outside </summary>
            public bool Clear(in AxisAlignedBox2d box)
            {
                if (!box.Intersects(Box))
                    return true;
                return EdgeTree.Query(box.Min.x, box.Min.y, box.Max.x, box.Max.y).Count == 0;
            }

            /// <summary> for a point that is not on the outline: exact winding number </summary>
            public bool Contains(Vector2d p)
            {
                int winding = 0;
                foreach (int i in EdgeTree.Query(p.x, p.y, double.MaxValue, p.y)) {
                    Vector2d a = From[i], b = To[i];
                    if (a.y <= p.y) {
                        if (b.y > p.y && ExactPredicates.Orient2d(a, b, p) > 0) ++winding;
                    } else if (b.y <= p.y && ExactPredicates.Orient2d(a, b, p) < 0) --winding;
                }
                // the rings keep their input orientation here: an odd count is inside
                return (winding & 1) != 0;
            }

        }

        // the integrals, positive and negative part and the extrema of f - datum over polygon intersected with the piece
        static void Accumulate(PlanPolygon polygon, List<Corner> corners, in Point o, bool whole, in Plane f, Frame frame, Totals totals)
        {
            var boundary = whole ? Outline(corners) : Intersection(polygon, corners);
            if (boundary == null)
                return;
            Integrate(boundary, o, f, BigInteger.Zero, frame, totals.Raw, BigInteger.One);
            BigInteger datum = frame.Datum;
            bool above = false, below = false;
            foreach (var piece in boundary) {
                foreach (var p in new[] { piece.U, piece.V }) {
                    BigInteger value = f.Times(p), den = f.Det * p.W;
                    totals.Value(value, den);
                    int s = (value - datum * den).Sign;
                    above |= s > 0;
                    below |= s < 0;
                }
            }
            if (above && !below)
                Integrate(boundary, o, f, datum, frame, totals.Positive, BigInteger.One);
            else if (below && !above)
                Integrate(boundary, o, f, datum, frame, totals.Negative, BigInteger.MinusOne);
            else if (above) {
                // split the piece along the line f = datum
                var line = new Line(f.Gx, f.Gy, f.G - datum * f.Det);
                List<Corner> upper = Clip(corners, line), lower = Clip(corners, line.Reversed);
                var high = upper.Count == 0 ? null : whole ? Outline(upper) : Intersection(polygon, upper);
                var low = lower.Count == 0 ? null : whole ? Outline(lower) : Intersection(polygon, lower);
                if (high != null) Integrate(high, o, f, datum, frame, totals.Positive, BigInteger.One);
                if (low != null) Integrate(low, o, f, datum, frame, totals.Negative, BigInteger.MinusOne);
            }
        }

        // a triangle of one surface that the outline does not come near and that lies inside the polygon; false if the datum splits it
        static bool AccumulateWhole(in Triangle3d t, Frame frame, Totals totals)
        {
            int p = frame.PlanExp, h = frame.HeightExp;
            BigInteger x0 = Scaled(t.V0.x, p), y0 = Scaled(t.V0.y, p);
            BigInteger det = (Scaled(t.V1.x, p) - x0) * (Scaled(t.V2.y, p) - y0) - (Scaled(t.V1.y, p) - y0) * (Scaled(t.V2.x, p) - x0);
            double low = Math.Min(t.V0.z, Math.Min(t.V1.z, t.V2.z)), high = Math.Max(t.V0.z, Math.Max(t.V1.z, t.V2.z));
            BigInteger sum = Scaled(t.V0.z, h) + Scaled(t.V1.z, h) + Scaled(t.V2.z, h), shifted = sum - 3 * frame.Datum;
            bool above = low >= frame.DatumValue, below = high <= frame.DatumValue;
            if (!above && !below)
                return false;
            int exp = frame.AreaUnit + frame.ValueUnit;
            totals.Raw.Add(Ratio(det * sum, 6, exp));
            if (above) totals.Positive.Add(Ratio(det * shifted, 6, exp));
            else totals.Negative.Add(Ratio(-det * shifted, 6, exp));
            totals.Value(Scaled(low, h), BigInteger.One);
            totals.Value(Scaled(high, h), BigInteger.One);
            return true;
        }

        // the outline of a convex piece that lies inside the polygon
        static List<Piece> Outline(List<Corner> corners)
        {
            var all = new List<Piece>(corners.Count);
            for (int i = 0; i < corners.Count; ++i)
                if (!corners[i].At.SameAs(corners[(i + 1) % corners.Count].At))
                    all.Add(new Piece { U = corners[i].At, V = corners[(i + 1) % corners.Count].At });
            return all;
        }

        // do two counter-clockwise triangles overlap with positive area (exact)
        static bool Overlap(in Triangle3d a, in Triangle3d b)
        {
            return !Separates(a, b) && !Separates(b, a);
        }

        static bool Separates(in Triangle3d t, in Triangle3d u)
        {
            Vector2d t0 = t.V0.xy, t1 = t.V1.xy, t2 = t.V2.xy, u0 = u.V0.xy, u1 = u.V1.xy, u2 = u.V2.xy;
            return Beyond(t0, t1, u0, u1, u2) || Beyond(t1, t2, u0, u1, u2) || Beyond(t2, t0, u0, u1, u2);
        }

        static bool Beyond(Vector2d a, Vector2d b, Vector2d p, Vector2d q, Vector2d r)
        {
            return ExactPredicates.Orient2d(a, b, p) <= 0 && ExactPredicates.Orient2d(a, b, q) <= 0 && ExactPredicates.Orient2d(a, b, r) <= 0;
        }

        // everything one triangle of the first surface adds
        void Triangle(PlanPolygon polygon, Surface[] surfaces, Frame frame, int id, List<int> near, Totals totals)
        {
            Triangle3d t = surfaces[0].Triangles[id];
            AxisAlignedBox2d box = QuadtreeBounds(t);
            bool whole = polygon.Clear(box);
            if (whole && !polygon.Contains(t.V0.xy))
                return;
            if (surfaces.Length == 1) {
                if (whole && AccumulateWhole(t, frame, totals))
                    return;
                var s = new Facet(t, frame);
                var piece = s.Corners();
                Accumulate(polygon, piece, piece[0].At, whole, new Plane { Gx = s.Gx, Gy = s.Gy, G = s.G, Det = s.Det }, frame, totals);
                return;
            }
            var a = new Facet(t, frame);
            List<Corner> corners = null;
            surfaces[1].Tree.QueryRectangle(box, near);
            foreach (int j in near) {
                Triangle3d u = surfaces[1].Triangles[j];
                if (!Overlap(t, u))
                    continue;
                var b = new Facet(u, frame);
                var both = corners ?? (corners = a.Corners());
                foreach (var edge in b.Corners()) {
                    both = Clip(both, edge.Next);
                    if (both.Count == 0) break;
                }
                if (both.Count == 0) continue;
                var d = new Plane { Gx = b.Gx * a.Det - a.Gx * b.Det, Gy = b.Gy * a.Det - a.Gy * b.Det, G = b.G * a.Det - a.G * b.Det, Det = a.Det * b.Det };
                Accumulate(polygon, both, corners[0].At, whole, d, frame, totals);
            }
        }

        PolygonHeightStatistics Evaluate(Vector2d[][] rings, Surface[] surfaces, Frame frame)
        {
            var result = new PolygonHeightStatistics { Message = "" };
            var polygon = Prepare(rings, frame, result);
            if (polygon == null)
                return result;

            // ---- areas from the outlines
            var split = new EdgeSet[1 + surfaces.Length];
            var locate = new EdgeSet[1 + surfaces.Length];
            split[0] = locate[0] = polygon.Edges;
            double wx0 = double.MaxValue, wy0 = double.MaxValue, wx1 = double.MinValue, wy1 = double.MinValue;
            foreach (var e in polygon.Edges.All) {
                wx0 = Math.Min(wx0, e.MinX); wy0 = Math.Min(wy0, e.MinY);
                wx1 = Math.Max(wx1, e.MaxX); wy1 = Math.Max(wy1, e.MaxY);
            }
            for (int s = 0; s < surfaces.Length; ++s) {
                var window = new List<Edge>();
                var rays = new List<Edge>();
                foreach (var e in surfaces[s].Outline) {
                    if (e.MinY > wy1 || e.MaxY < wy0 || e.MaxX < wx0) continue;
                    rays.Add(e);
                    if (!(e.MinX > wx1)) window.Add(e);
                }
                split[1 + s] = new EdgeSet(window);
                locate[1 + s] = new EdgeSet(rays);
            }
            var sets = surfaces.Length == 2
                ? new Func<int, bool>[] { b => b == 7, b => (b & 1) != 0 && b != 7, b => b == 3, b => b == 5, b => b == 1 }
                : new Func<int, bool>[] { b => b == 3, b => b == 1 };
            var boundaries = Boundaries(split, locate, sets);
            Point o = surfaces[0].Low;
            var areas = new DoubleWord[5];
            for (int s = 0; s < 5; ++s)
                areas[s] = s < boundaries.Length ? Area(boundaries[s], o, frame) : DoubleWord.Of(0);

            double areaBound = 0;
            int unit = 2 * frame.PlanScale;
            result.PolygonArea = Round(Ratio(polygon.TwiceArea, 2, frame.AreaUnit), unit, ref areaBound);
            result.CoveredArea = Round(areas[0], unit, ref areaBound);
            result.UncoveredArea = Round(areas[1], unit, ref areaBound);
            result.FirstOnlyArea = Round(areas[2], unit, ref areaBound);
            result.SecondOnlyArea = Round(areas[3], unit, ref areaBound);
            result.NeitherArea = Round(areas[4], unit, ref areaBound);
            result.AreaErrorBound = areaBound;
            if (boundaries[0].Count == 0) {
                result.Status = PolygonHeightStatisticsStatus.NoCoverage;
                result.Message = "no covered area";
                return result;
            }

            // ---- integrals and extrema from the pieces
            var totals = new Totals();
            var found = new List<int>();
            surfaces[0].Tree.QueryRectangle(polygon.Box, found);
            const int Block = 512;
            var blocks = new Totals[(found.Count + Block - 1) / Block];
            gParallel.ForEach(Interval1i.Range(blocks.Length), k => {
                if (Stop())
                    return;
                var own = new Totals();
                var near = new List<int>();
                for (int i = k * Block, end = Math.Min(found.Count, i + Block); i < end; ++i)
                    Triangle(polygon, surfaces, frame, found[i], near, own);
                blocks[k] = own;
            });
            if (Stop())
                return result;
            foreach (var block in blocks)
                totals.Add(block);

            double valueBound = 0, integralBound = 0;
            int value = frame.HeightScale, integral = unit + frame.HeightScale;
            result.Minimum = Round(Ratio(totals.LowNum, totals.LowDen, frame.ValueUnit), value, ref valueBound);
            result.Maximum = Round(Ratio(totals.HighNum, totals.HighDen, frame.ValueUnit), value, ref valueBound);
            DoubleWord positive = Sum(totals.Positive), negative = Sum(totals.Negative);
            result.PositivePart = Round(positive, integral, ref integralBound);
            result.NegativePart = Round(negative, integral, ref integralBound);
            result.Integral = Round(positive - negative, integral, ref integralBound);
            result.Mean = Round(DoubleWord.Div(Sum(totals.Raw), areas[0]), value, ref valueBound);
            result.ValueErrorBound = valueBound;
            result.IntegralErrorBound = integralBound;
            return result;
        }

        static AxisAlignedBox2d QuadtreeBounds(in Triangle3d t)
        {
            var box = new AxisAlignedBox2d(new Vector2d(t.V0.x, t.V0.y));
            box.Contain(new Vector2d(t.V1.x, t.V1.y));
            box.Contain(new Vector2d(t.V2.x, t.V2.y));
            return box;
        }
    }
}
