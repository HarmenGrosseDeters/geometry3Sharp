using System;
using System.Collections.Generic;
using System.Linq;

namespace g3
{
    /// <summary>
    /// The pair search of MeshPlaneCut's check of its caps (has_bad_cap), for caps with very many triangles (#3922). The box joins of
    /// MeshRepairMetrics are quadratic there: the long thin triangles between two straight sides with many corners run at an angle, so the box of each
    /// contains many others and many walls, in every frame.
    ///
    /// 1. Cap against cap: CoversOnce proves that the triangles, as they lie in a plane, form a triangulation without overlap. It compares only edges of the outline.
    /// 2. Cap against the rest: Walls keeps of each other triangle only a box of its part in the range of heights of the caps, which is small in the plane
    ///    also for a long or oblique wall, and searches with the thin cap triangle itself (TriangleSeparatingAxes.BoxApart) and not with its box.
    ///
    /// Many long sides at an angle to the frame (turned fins, nested diamonds) have wide boxes here too, while the joins above turn the frame or set such triangles apart.
    /// So both stop at Limit pairs, in proportion to the triangles, and the caller compares all pairs with overlapping boxes as before: the time is
    /// O(n log n) more than that at most.
    ///
    /// Both only leave out pairs that are proved to have nothing in common beyond the corners they share, so the verdict is that of a test of all pairs.
    /// </summary>
    internal static class ExactMeshCapCheck
    {
        /// <summary> the pairs that a search over count edges or triangles may compare: a cap with many corners on straight sides needs about 12 per triangle </summary>
        internal static long Limit(int count)
        {
            return 10000 + 32L * count;
        }

        // (tests: the last call on this thread) the pairs of edges, and of a loop and an edge, that CoversOnce looked at
        [ThreadStatic] internal static long LastEdgePairs;

        /// <summary>
        /// True if the triangles, with the corner positions at[], are proved to meet only at corners and edges that they share by id. False: not proved, or too many
        /// pairs of edges (Limit).
        ///
        /// Conditions, all decided exactly (comparisons of doubles and ExactPredicates.Orient2d):
        ///   (a) every triangle has the same strict orientation as listed (mirrored if it is clockwise, so counter-clockwise below);
        ///   (b) an edge belongs to one triangle (a boundary edge) or to two that run through it in opposite directions;
        ///   (c) every corner has no boundary edge, or one that ends and one that starts there, so the boundary is a set of closed loops;
        ///   (d) two boundary edges meet at most in a corner that they share by id;
        ///   (e) a loop that turns counter-clockwise lies inside no other loop, counted with their turns, a clockwise one (a hole) inside exactly one.
        ///
        /// Proof. For a point x on no edge let c(x) be the number of triangles that contain it. By (a) it is the sum of the winding numbers of the triangle
        /// outlines around x, and by (b) the interior edges cancel in it, so c(x) is the winding number of the boundary around x and constant on each region
        /// between the loops. By (c) and (d) the loops are simple and disjoint, so a region other than the unbounded one (c = 0) lies along
        /// a loop, and all of one side of a loop is one region. The winding number of a loop's surroundings by the other loops is w, the same at all of its
        /// points. A counter-clockwise loop has w + 1 inside and w outside, a clockwise one w - 1 inside and w outside, so (e) gives
        /// 0 and 1 in both cases: c is at most 1, and no two triangles have an inner point in common.
        /// Let two triangles A and B have a point p in common that is not in a shared corner or edge. It is on the outline of both (else inner points are
        /// common). Seen from A it is a corner or on an edge without its ends. If no boundary edge contains p, then the triangles at that corner, or the two at
        /// that edge, fill a whole neighbourhood of p (by (b) they close up around it, by (a) they turn one way), and B, which has inner points there,
        /// is one of them: then p is a shared corner or in a shared edge. If a boundary edge e contains p, then by (d) p is a corner of all boundary edges
        /// through it, with one id v, or an inner point of e alone. The triangles that have p as a corner v or in an edge, taken as fans around p,
        /// each start and end at a boundary edge through p (or close up, and then fill the neighbourhood, which leaves no room for another). By (c) and (d) there
        /// are only two boundary directions at p, so there is one fan, and all triangles at p share the corner v or lie at e's one side. So A and B share p.
        ///
        /// The result in space: MeshPlaneCut calls it with the corners projected along a coordinate axis, which is exact. The projection of a triangle with
        /// a strict orientation is one-to-one, so two triangles have in space only common points of features that they share, too.
        /// </summary>
        internal static bool CoversOnce(List<Index3i> triangles, Vector2d[] at)
        {
            LastEdgePairs = 0;
            if (triangles.Count == 0)
                return true;
            int side = orientation(triangles[0], at);
            if (side == 0)
                return false;
            var edges = new HashSet<long>(EdgeKeyComparer.Instance);        // directed edges
            foreach (Index3i t in triangles) {
                if (orientation(t, at) != side)
                    return false;
                for (int j = 0; j < 3; ++j) {
                    long key = side > 0 ? directed(t[j], t[(j + 1) % 3]) : directed(t[(j + 1) % 3], t[j]);
                    if (!edges.Add(key))
                        return false;
                }
            }
            // the boundary: from each corner on it to the next one
            var next = new int[at.Length];
            var previous = new int[at.Length];
            for (int i = 0; i < next.Length; ++i)
                next[i] = previous[i] = -1;
            var starts = new List<int>();
            foreach (Index3i t in triangles)
                for (int j = 0; j < 3; ++j) {
                    int a = side > 0 ? t[j] : t[(j + 1) % 3], b = side > 0 ? t[(j + 1) % 3] : t[j];
                    if (edges.Contains(directed(b, a)))
                        continue;
                    if (next[a] >= 0 || previous[b] >= 0)
                        return false;
                    next[a] = b;
                    previous[b] = a;
                    starts.Add(a);
                }
            foreach (int a in starts)
                if (previous[a] < 0)
                    return false;

            var boxes = new List<AxisAlignedBox3d>(starts.Count);
            foreach (int a in starts)
                boxes.Add(edge_box(at[a], at[next[a]]));
            var tree = new TriangleBoxTree(boxes);
            bool simple = true;
            long limit = Limit(starts.Count);
            foreach (Index2i task in tree.SelfPairTasks(1))
                if (simple)
                    tree.SelfPairs(task, (i, j) => simple = ++LastEdgePairs <= limit && apart(starts[i], next[starts[i]], starts[j], next[starts[j]], at));
            return simple && nested_as_holes(starts, next, previous, at, tree);
        }

        static int orientation(Index3i t, Vector2d[] at)
        {
            return ExactPredicates.Orient2d(at[t.a], at[t.b], at[t.c]);
        }

        static long directed(int a, int b)
        {
            return ((long)a << 32) | (uint)b;
        }

        static AxisAlignedBox3d edge_box(Vector2d a, Vector2d b)
        {
            return new AxisAlignedBox3d(Math.Min(a.x, b.x), Math.Min(a.y, b.y), 0, Math.Max(a.x, b.x), Math.Max(a.y, b.y), 0);
        }

        // condition (d) for two directed boundary edges whose boxes overlap: no common point but a corner that both have
        static bool apart(int a, int b, int c, int d, Vector2d[] at)
        {
            if (a == d && b == c)
                return false;
            if (b == c || a == d) {
                // one after the other: they overlap only if they lie in line and turn back
                int s = b == c ? b : a, p = b == c ? a : b, q = b == c ? d : c;
                return ExactPredicates.Orient2d(at[s], at[p], at[q]) != 0 || before(at[p], at[s]) != before(at[q], at[s]);
            }
            int c1 = ExactPredicates.Orient2d(at[a], at[b], at[c]), d1 = ExactPredicates.Orient2d(at[a], at[b], at[d]);
            if (c1 * d1 > 0)
                return true;
            int a1 = ExactPredicates.Orient2d(at[c], at[d], at[a]), b1 = ExactPredicates.Orient2d(at[c], at[d], at[b]);
            // (both edges reach the other's line and their boxes overlap: they meet, also where all four corners are in line)
            return a1 * b1 > 0;
        }

        static bool before(Vector2d a, Vector2d b)
        {
            return a.x < b.x || (a.x == b.x && a.y < b.y);
        }

        // condition (e): the winding number of the other loops at the first corner p of each loop (in the order of before()), by the edges that cross the ray
        // from there towards smaller x. An edge is taken from its lower end up to but without its upper end. No other loop goes through p, and
        // the loop itself has nothing before p.
        // The loops are taken in the order of p.x. Edges that end before p.x cross the ray if p.y is in their range: they are counted together, as sums over the
        // sorted y (a Fenwick tree), so that a row of loops is not quadratic. For the others that reach p.x, whose boxes contain p, Orient2d decides
        static bool nested_as_holes(List<int> starts, int[] next, int[] previous, Vector2d[] at, TriangleBoxTree tree)
        {
            var seen = new bool[next.Length];
            var firsts = new List<int>();
            foreach (int start in starts) {
                if (seen[start])
                    continue;
                int first = start;
                for (int v = start; !seen[v]; v = next[v]) {
                    seen[v] = true;
                    if (before(at[v], at[first]))
                        first = v;
                }
                firsts.Add(first);
            }
            firsts.Sort((a, b) => at[a].x.CompareTo(at[b].x));
            double[] ends = starts.Select(a => Math.Max(at[a].x, at[next[a]].x)).ToArray();
            int[] byEnd = starts.ToArray();
            Array.Sort(ends, byEnd);
            double[] heights = starts.Select(a => at[a].y).Distinct().ToArray();
            Array.Sort(heights);
            var sums = new int[heights.Length + 1];

            int passed = 0;
            var hits = new List<int>();
            foreach (int first in firsts) {
                Vector2d p = at[first];
                for (; passed < ends.Length && ends[passed] < p.x; ++passed) {
                    int a = byEnd[passed], b = next[a];
                    // (1 for an edge that goes down, from its lower end on, and back at its upper end; -1 for one that goes up; nothing for a level one)
                    add(sums, Array.BinarySearch(heights, at[a].y), -1);
                    add(sums, Array.BinarySearch(heights, at[b].y), 1);
                }
                int winding = sum(sums, Array.BinarySearch(heights, p.y));
                hits.Clear();
                tree.Query(new AxisAlignedBox3d(p.x, p.y, 0, p.x, p.y, 0), hits);
                if ((LastEdgePairs += hits.Count) > Limit(starts.Count))
                    return false;
                foreach (int hit in hits) {
                    int a = starts[hit], b = next[a];
                    if (a == first || b == first)
                        continue;
                    bool up = at[a].y <= p.y && p.y < at[b].y, down = at[b].y <= p.y && p.y < at[a].y;
                    if (!up && !down)
                        continue;
                    // (p to the right of the edge as it goes up)
                    int s = up ? ExactPredicates.Orient2d(at[a], at[b], p) : ExactPredicates.Orient2d(at[b], at[a], p);
                    if (s < 0)
                        winding += up ? -1 : 1;
                }
                int turn = ExactPredicates.Orient2d(at[previous[first]], p, at[next[first]]);
                if (turn == 0 || winding != (turn > 0 ? 0 : 1))
                    return false;
            }
            return true;
        }

        // sums of a Fenwick tree: add value at index i; the sum of the values at 0 to i
        static void add(int[] sums, int i, int value)
        {
            for (int k = i + 1; k < sums.Length; k += k & -k)
                sums[k] += value;
        }

        static int sum(int[] sums, int i)
        {
            int result = 0;
            for (int k = i + 1; k > 0; k -= k & -k)
                result += sums[k];
            return result;
        }


        /// <summary>
        /// The triangles beside the caps, by a box of the part of each in the range of heights of the caps.
        ///
        /// Everything is in the coordinates L(p) = (r_0 . p, r_1 . p, r_2 . p) of a frame, r_2 along the normal of the plane. L is linear, so a common point of two
        /// triangles in space is a common point of their images. ExactMeshAlignedBoxes.Box gives a box that contains the exact L of a corner.
        /// </summary>
        internal sealed class Walls
        {
            readonly Matrix3d frame;
            readonly double bottom, top;
            readonly List<AxisAlignedBox3d> boxes = new List<AxisAlignedBox3d>();
            readonly List<int> ids = new List<int>();
            readonly double[] axes = new double[TriangleSeparatingAxes.Stride];
            TriangleBoxTree tree;

            /// <summary> for these cap triangles: the range of heights is that of L's third coordinate over their corners </summary>
            internal Walls(Matrix3d frame, IEnumerable<Triangle3d> caps)
            {
                this.frame = frame;
                Interval1d heights = Interval1d.Empty;
                foreach (Triangle3d t in caps)
                    for (int j = 0; j < 3; ++j) {
                        AxisAlignedBox3d corner = Corner(ref frame, t[j]);
                        heights.Contain(corner.Min.z);
                        heights.Contain(corner.Max.z);
                    }
                bottom = heights.a; top = heights.b;
            }

            /// <summary> a box around L(p) (infinite where a value is not finite) </summary>
            internal static AxisAlignedBox3d Corner(ref Matrix3d frame, Vector3d p)
            {
                AxisAlignedBox3d box;
                if (ExactMeshAlignedBoxes.Box(ref frame, p, p, p, out box))
                    return box;
                return new AxisAlignedBox3d(double.NegativeInfinity, double.NegativeInfinity, double.NegativeInfinity,
                    double.PositiveInfinity, double.PositiveInfinity, double.PositiveInfinity);
            }

            /// <summary> adds the triangle, unless it is proved to have no point in the range of heights </summary>
            internal void Add(int id, Vector3d v0, Vector3d v1, Vector3d v2)
            {
                Matrix3d f = frame;
                AxisAlignedBox3d a = Corner(ref f, v0), b = Corner(ref f, v1), c = Corner(ref f, v2);
                AxisAlignedBox3d box;
                if (!in_range(a, b, c, bottom, top, out box))
                    return;
                boxes.Add(box);
                ids.Add(id);
                tree = null;
            }

            // A box that contains the points between the heights bottom and top of every triangle with its corners in a, b, c; false if there are none
            internal static bool in_range(AxisAlignedBox3d a, AxisAlignedBox3d b, AxisAlignedBox3d c, double bottom, double top, out AxisAlignedBox3d box)
            {
                // (the part below the top and the part above the bottom each contain the part in the range, and so does what their boxes have in common)
                AxisAlignedBox3d below = part(a, b, c, top, 1), above = part(a, b, c, -bottom, -1);
                box = new AxisAlignedBox3d(
                    Math.Max(below.Min.x, above.Min.x), Math.Max(below.Min.y, above.Min.y), Math.Max(below.Min.z, above.Min.z),
                    Math.Min(below.Max.x, above.Max.x), Math.Min(below.Max.y, above.Max.y), Math.Min(below.Max.z, above.Max.z));
                return !(box.Min.x > box.Max.x || box.Min.y > box.Max.y || box.Min.z > box.Max.z);
            }

            // A box that contains the points of the triangle with sign * height <= limit; a, b, c: boxes around its corners. These points are the convex hull of
            // the corners among them and of the points of the edges at the limit, which add_end covers
            static AxisAlignedBox3d part(AxisAlignedBox3d a, AxisAlignedBox3d b, AxisAlignedBox3d c, double limit, int sign)
            {
                var box = AxisAlignedBox3d.Empty;
                add_end(ref a, ref b, limit, sign, ref box); add_end(ref b, ref a, limit, sign, ref box);
                add_end(ref b, ref c, limit, sign, ref box); add_end(ref c, ref b, limit, sign, ref box);
                add_end(ref c, ref a, limit, sign, ref box); add_end(ref a, ref c, limit, sign, ref box);
                return box;
            }

            // Adds a box around the points of the edge from p (in the box a) to q (in the box b) with sign * height <= limit, if p can be among them.
            // With h = sign * height, these are p + t (q - p) with 0 <= t <= 1 and t (h_q - h_p) <= limit - h_p. For h_q > h_p that is t <= (limit - h_p) / (h_q - h_p).
            // The numerator is at most limit - (smallest h_p) and the denominator at least (smallest h_q) - (largest h_p), and where that is
            // positive t is at most their quotient. Four roundings of at most u each (two differences, quotient,
            // product) are covered by the factor 1 + 8u, and an error of a subnormal quotient, at most 2^-1074, by the margin below. Else the whole edge is added.
            // The coordinate x_p + t (x_q - x_p) = (1 - t) x_p + t x_q is monotonic in t, so its extremes are at t = 0 and at the largest t, and there
            // it lies between the values with the lower and with the upper ends of the two boxes. Such a value is computed as fl(x + fl(t fl(y - x))) with an
            // error below u |y - x| (difference) + u |t (y - x)| (1 + u) (product) + u |result| (sum) + 2^-1074 < 8u max(|x|, |y|) + 2^-1074; the margin
            // of 16u and 2^-1072 covers it and its own rounding. A value that is not finite gives an infinite end (NaN compares as false in both tests below)
            static void add_end(ref AxisAlignedBox3d a, ref AxisAlignedBox3d b, double limit, int sign, ref AxisAlignedBox3d box)
            {
                const double Unit = 1.1102230246251565e-16;
                double low = sign > 0 ? a.Min.z : -a.Max.z, high = sign > 0 ? a.Max.z : -a.Min.z, other = sign > 0 ? b.Min.z : -b.Max.z;
                if (low > limit)
                    return;
                box.Contain(a);
                double t = (limit - low) / (other - high) * (1 + 8 * Unit);
                if (!(other > high && t < 1)) {
                    box.Contain(b);
                    return;
                }
                Vector3d min = Vector3d.Zero, max = Vector3d.Zero;
                for (int j = 0; j < 3; ++j) {
                    double x = a.Min[j], y = b.Min[j];
                    min[j] = x + t * (y - x) - (16 * Unit * Math.Max(Math.Abs(x), Math.Abs(y)) + TriangleSeparatingAxes.Tiny);
                    x = a.Max[j]; y = b.Max[j];
                    max[j] = x + t * (y - x) + (16 * Unit * Math.Max(Math.Abs(x), Math.Abs(y)) + TriangleSeparatingAxes.Tiny);
                }
                if (min.IsFinite && max.IsFinite) {
                    box.Contain(min);
                    box.Contain(max);
                } else
                    box.Contain(b);
            }

            // TriangleSeparatingAxes.Compute for a triangle with its corners somewhere in the boxes a, b, c: the axes of the boxes' centers (any axis is valid), and
            // on each the interval of all three boxes with the margin of that class, so that BoxApart is right for every such triangle
            internal static void axes_of(ref AxisAlignedBox3d a, ref AxisAlignedBox3d b, ref AxisAlignedBox3d c, double[] data)
            {
                TriangleSeparatingAxes.Compute(a.Center, b.Center, c.Center, data, 0);
                for (int k = 0; k < 4; ++k) {
                    var axis = new Vector3d(data[3 * k], data[3 * k + 1], data[3 * k + 2]);
                    double lo, hi, lo1, hi1, lo2, hi2;
                    interval(ref axis, ref a, out lo, out hi);
                    interval(ref axis, ref b, out lo1, out hi1);
                    interval(ref axis, ref c, out lo2, out hi2);
                    // (NaN if an end is NaN: then nothing is apart along this axis)
                    data[12 + 2 * k] = Math.Min(lo, Math.Min(lo1, lo2));
                    data[13 + 2 * k] = Math.Max(hi, Math.Max(hi1, hi2));
                }
            }

            // the smallest and the largest projection of a box are those of two opposite corners
            static void interval(ref Vector3d axis, ref AxisAlignedBox3d b, out double lo, out double hi)
            {
                var first = new Vector3d(axis.x >= 0 ? b.Min.x : b.Max.x, axis.y >= 0 ? b.Min.y : b.Max.y, axis.z >= 0 ? b.Min.z : b.Max.z);
                var last = new Vector3d(axis.x >= 0 ? b.Max.x : b.Min.x, axis.y >= 0 ? b.Max.y : b.Min.y, axis.z >= 0 ? b.Max.z : b.Min.z);
                TriangleSeparatingAxes.Interval(axis.x, axis.y, axis.z, first, last, last, out lo, out hi);
            }

            /// <summary>
            /// the ids of the added triangles that can have a point in common with the cap triangle, appended to hits; it must lie in the range of heights.
            /// Not for several threads at once
            /// </summary>
            internal void Near(Vector3d v0, Vector3d v1, Vector3d v2, List<int> hits)
            {
                if (tree == null)
                    tree = new TriangleBoxTree(boxes);
                Matrix3d f = frame;
                AxisAlignedBox3d a = Corner(ref f, v0), b = Corner(ref f, v1), c = Corner(ref f, v2), all = a;
                all.Contain(b); all.Contain(c);
                axes_of(ref a, ref b, ref c, axes);
                int from = hits.Count;
                tree.QueryAgainstAxes(all, axes, 0, hits);
                for (int i = from; i < hits.Count; ++i)
                    hits[i] = ids[hits[i]];
            }
        }
    }
}
