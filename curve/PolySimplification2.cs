using System;
using System.Collections.Generic;
using System.Linq;
using System.Text;

namespace g3
{
    /// <summary>
    /// 2D Polyline/Polygon simplification.
    /// 
    /// This is a more complex approach than Polygon.Simplify(), which uses sequential vtx clustering
    /// and then runs douglas-peucker algorithm. That method can end up modifying long straight segments,
    /// which is not ideal in many contexts (eg manufacturing).
    /// 
    /// Strategy here is :
    ///   1) find runs of vertices that are very close to straight lines (default 0.01mm deviation tol)
    ///   2) find all straight segments longer than threshold distance (default 2mm)
    ///   3) discard vertices that deviate less than tolerance (default = 0.2mm)
    ///      from sequential-points-segment, unless they are required to preserve
    ///      straight segments
    ///      
    /// [TODO] currently doing greedy search in 1,3. Could do more optimal search.
    /// [TODO] currently measuring deviation of p1...pN-1 from line [p0,pN] for points [p0,p1,...pN].
    ///   could alternately fit best segment to p1...pN (p0 is already fixed).
    /// [TODO] 2d variant of variational shape segmentation?
    /// 
    /// </summary>
    public class PolySimplification2
    {
        List<Vector2d> Vertices;
        bool IsLoop;

        /// <summary>
        /// A series of points that deviates less than this distance from
        /// a line segment are considered 'on' that line
        /// </summary>
        public double StraightLineDeviationThreshold = 0.01;

        /// <summary>
        /// After collapsing straight lines, any segment longer than
        /// this distance is explicitly preserved: its two points follow each other in Result (with input points between them
        /// only where the input leaves the segment, see SimplifyDeviationThreshold). This goes before a short result: a loop that is thinner than
        /// SimplifyDeviationThreshold keeps the ends of all such segments.
        /// </summary>
        public double PreserveStraightSegLen = 2.0f;

        /// <summary>
        /// we skip vertices that deviate less than this distance from
        /// the currently-accumulated line segment
        /// </summary>
        public double SimplifyDeviationThreshold = 0.2;

        /// <summary>
        /// The simplified points, a new list for each call of Simplify(). A loop keeps at least three different points if the input
        /// has them. The points are points of the input, in its order; a loop can start at another point than the input.
        /// </summary>
        public List<Vector2d> Result;


        public PolySimplification2(Polygon2d polygon)
        {
            Vertices = new List<Vector2d>(polygon.Vertices);
            IsLoop = true;
        }

        public PolySimplification2(PolyLine2d polycurve)
        {
            Vertices = new List<Vector2d>(polycurve.Vertices);
            IsLoop = false;
        }



        /// <summary>
        /// simplify outer and holes of a polygon solid with same thresholds
        /// </summary>
        public static void Simplify(GeneralPolygon2d solid, double deviationThresh)
        {
            PolySimplification2 simp = new PolySimplification2(solid.Outer);
            simp.SimplifyDeviationThreshold = deviationThresh;
            simp.Simplify();
            solid.Outer.SetVertices(simp.Result, true);

            foreach (var hole in solid.Holes) {
                PolySimplification2 holesimp = new PolySimplification2(hole);
                holesimp.SimplifyDeviationThreshold = deviationThresh;
                holesimp.Simplify();
                hole.SetVertices(holesimp.Result, true);
            }
        }



        public void Simplify()
        {
            bool[] keep_seg = new bool[Vertices.Count];
            Array.Clear(keep_seg, 0, keep_seg.Length);

            // collapse straight lines
            three_at_fixed_places = false;
            List<Vector2d> linear = collapse_by_deviation_tol(Vertices, keep_seg, StraightLineDeviationThreshold);

            find_constrained_segments(linear, keep_seg);

            bool refused;
            Result = restore_far_vertices(collapse_by_deviation_tol(linear, keep_seg, SimplifyDeviationThreshold), out refused);

            if (refused && three_at_fixed_places) {
                // the three points taken from a thin loop can be badly placed: try the ones farthest apart
                linear = add_far_points(new List<int>() { 0 }, Vertices);
                Array.Clear(keep_seg, 0, keep_seg.Length);
                find_constrained_segments(linear, keep_seg);
                Result = restore_far_vertices(collapse_by_deviation_tol(linear, keep_seg, SimplifyDeviationThreshold), out refused);
            }
        }



        // The passes above measure to the line of a segment, so they cut off a spike along that line, and a loop they
        // collapse keeps three vertices at fixed indices. Where an input vertex is left farther than twice the two
        // deviation thresholds from the piece of the result that replaces it, vertices of that piece are added back
        // (Douglas-Peucker) until all are within their sum. If that adds a self-crossing, vertices are added to the other
        // pieces too. Other results are unchanged, and so is one where this does not help either, or where the crossings
        // cannot be counted.
        // refused is true if vertices are missing that would add a self-crossing.
        List<Vector2d> restore_far_vertices(List<Vector2d> collapsed, out bool refused)
        {
            refused = false;
            double tolerance = SimplifyDeviationThreshold + StraightLineDeviationThreshold;
            List<Vector2d> pieces = collapsed;
            // a line that returns to its start can be left as one point, which has no piece: give it its end
            if (!IsLoop && collapsed.Count == 1 && farthest(new Segment2d(collapsed[0], collapsed[0]), 0, Vertices.Count, 2 * tolerance) >= 0)
                pieces = new List<Vector2d>() { collapsed[0], Vertices[Vertices.Count - 1] };
            int[] ends = find_in_input(pieces);
            if (ends == null || !(tolerance > 0))
                return collapsed;

            // first only the pieces that miss a vertex, then all: such a piece can cross one that is within the tolerance
            int allowed = -1;
            double far = 2 * tolerance;
            for (int round = 0; round < 16; ++round) {
                double tol = tolerance / (1 << (round % 8));
                List<Vector2d> restored = split_far_pieces(pieces, ends, (round < 8) ? far : tol, tol);
                if (restored == null || restored.Count == collapsed.Count)
                    return collapsed;
                int crossings = CountCrossings(restored, IsLoop);
                if (crossings == 0)
                    return restored;
                if (round == 0)
                    allowed = CountCrossings(collapsed, IsLoop);
                if (allowed < 0)
                    break;
                if (crossings >= 0 && crossings <= allowed)
                    return restored;
            }
            refused = true;
            return collapsed;
        }



        // the input index of each point of the result, increasing (in a loop: once around), or null if not found
        int[] find_in_input(List<Vector2d> points)
        {
            int N = Vertices.Count, M = points.Count;
            if (M == 0 || N < 2)
                return null;
            int[] ends = new int[M];
            int tries = 0;
            for (int start = 0; start < (IsLoop ? N : 1) && tries < 8; ++start) {
                if (Vertices[start] != points[0])
                    continue;
                ++tries;
                ends[0] = start;
                int i = start, found = 1;
                while (found < M && ++i < start + N) {
                    if (Vertices[i % N] == points[found])
                        ends[found++] = i;
                }
                if (found == M) {
                    if (!IsLoop)
                        ends[M - 1] = N - 1;       // the last vertex, or one closer to it than MathUtil.Epsilon
                    return ends;
                }
            }
            return null;
        }



        // the result with vertices added to the pieces that are farther than 'far' from their input, or null when
        // that takes too many comparisons
        List<Vector2d> split_far_pieces(List<Vector2d> points, int[] ends, double far, double tolerance)
        {
            int N = Vertices.Count, M = points.Count;
            long budget = 4000000 + 64L * N;
            List<Vector2d> result = new List<Vector2d>();
            List<int> added = new List<int>();
            Stack<Index2i> spans = new Stack<Index2i>();
            for (int j = 0; j < M; ++j) {
                result.Add(points[j]);
                if (j == M - 1 && !IsLoop)
                    break;
                int a = ends[j], b = (j < M - 1) ? ends[j + 1] : ends[0] + N;
                Segment2d piece = new Segment2d(points[j], points[(j + 1) % M]);
                budget -= b - a;
                if (farthest(piece, a, b, far) < 0)
                    continue;

                added.Clear();
                spans.Push(new Index2i(a, b));
                while (spans.Count > 0) {
                    Index2i span = spans.Pop();
                    budget -= span.b - span.a;
                    if (budget < 0)
                        return null;
                    Vector2d p0 = (span.a == a) ? points[j] : Vertices[span.a % N];
                    Vector2d p1 = (span.b == b) ? points[(j + 1) % M] : Vertices[span.b % N];
                    int split = farthest(new Segment2d(p0, p1), span.a, span.b, tolerance);
                    if (split >= 0) {
                        added.Add(split);
                        spans.Push(new Index2i(span.a, split));
                        spans.Push(new Index2i(split, span.b));
                    }
                }
                added.Sort();
                foreach (int i in added)
                    result.Add(Vertices[i % N]);
            }
            return result;
        }



        // the input vertex strictly between a and b that is farthest from the segment and farther than tolerance, or -1
        int farthest(Segment2d seg, int a, int b, double tolerance)
        {
            int far_i = -1;
            double far_sqr = tolerance * tolerance;
            for (int i = a + 1; i < b; ++i) {
                double d = seg.DistanceSquared(Vertices[i % Vertices.Count]);
                if (d > far_sqr) {
                    far_sqr = d;
                    far_i = i;
                }
            }
            return far_i;
        }



        // Polygon2d / PolyLine2d.Simplify
        // code adapted from: http://softsurfer.com/Archive/algorithm_0205/algorithm_0205.htm
        // Copyright 2002, softSurfer (www.softsurfer.com)
        // This code may be freely used and modified for any purpose
        // providing that this copyright notice is included with it.
        // SoftSurfer makes no warranty for this code, and cannot be held
        // liable for any real or imagined damage resulting from its use.
        // Users of this code must verify correctness for their application.
        // simplifyDP():
        //  This is the Douglas-Peucker recursive simplification routine
        //  It just marks vertices that are part of the simplified polyline
        //  for approximating the polyline subchain v[j] to v[k].
        //    Input:  tol = approximation tolerance
        //            v[] = polyline array of vertex points
        //            j,k = indices for the subchain v[j] to v[k]
        //    Output: mk[] = array of markers matching vertex array v[]
        internal static void simplifyDP( double tol, Vector2d[] v, int j, int k, bool[] mk )
        {
            if (k <= j+1) // there is nothing to simplify
                return;

            // check for adequate approximation by segment S from v[j] to v[k]
            int maxi = j;          // index of vertex farthest from S
            double maxd2 = 0;         // distance squared of farthest vertex
            double tol2 = tol * tol;  // tolerance squared
            Segment2d S = new Segment2d(v[j], v[k]);    // segment from v[j] to v[k]

            // test each vertex v[i] for max distance from S
            // Note: this works in any dimension (2D, 3D, ...)
            for (int i = j+1; i < k; i++) {
                double dv2 = S.DistanceSquared(v[i]);
                if (dv2 <= maxd2)
                    continue;
                // v[i] is a new max vertex
                maxi = i;
                maxd2 = dv2;
            }
            if (maxd2 > tol2) {       // error is worse than the tolerance
                // split the polyline at the farthest vertex from S
                mk[maxi] = true;      // mark v[maxi] for the simplified polyline
                // recursively simplify the two subpolylines at v[maxi]
                simplifyDP( tol, v, j, maxi, mk );  // polyline v[j] to v[maxi]
                simplifyDP( tol, v, maxi, k, mk );  // polyline v[maxi] to v[k]
            }
            // else the approximation is OK, so ignore intermediate vertices
            return;
        }



        // Polygon2d / PolyLine2d.Simplify(bSimplifyStraightLines: false): mark every point of v[0..n) that lies on the
        // segment between its two neighbours, to 1e-9 of that segment's length (the same after a rotation or a scaling)
        internal static void keep_straight_points(Vector2d[] v, int n, bool[] mk, bool isLoop)
        {
            for (int i = isLoop ? 0 : 1; i < (isLoop ? n : n - 1); ++i) {
                Vector2d a = v[(i + n - 1) % n], b = v[(i + 1) % n], e = b - a, d = v[i] - a;
                double len2 = e.LengthSquared, along = d.Dot(e);
                // (and the rounding of the coordinates themselves, eg of map coordinates: 2 units in the last place of the largest)
                double rounding = 2 * MathUtil.Epsilon * Math.Max(Math.Max(Math.Abs(a.x), Math.Abs(a.y)), Math.Max(Math.Abs(b.x), Math.Abs(b.y)));
                if (along > 0 && along < len2 && Math.Abs(e.DotPerp(d)) <= 1e-9 * len2 + rounding * Math.Sqrt(len2))
                    mk[i] = true;
            }
        }

        // the number of edge pairs that cross properly (touching and collinear overlap do not count), or -1 when
        // counting would take too many comparisons (long edges that all overlap, in both directions). Edges are
        // sorted by their smallest coordinate along the axis where their extents are shorter in total, so that only
        // edges with overlapping ranges are compared.
        internal static int CountCrossings(List<Vector2d> points, bool isLoop)
        {
            int N = points.Count;
            int NE = isLoop ? N : N - 1;
            if (NE < 3)
                return 0;
            double extent_x = 0, extent_y = 0, magnitude = 0;
            for (int i = 0; i < NE; ++i) {
                Vector2d d = points[(i + 1) % N] - points[i];
                extent_x += Math.Abs(d.x);
                extent_y += Math.Abs(d.y);
            }
            foreach (Vector2d p in points)
                magnitude = Math.Max(magnitude, Math.Max(Math.Abs(p.x), Math.Abs(p.y)));
            int axis = (extent_x <= extent_y) ? 0 : 1;
            double[] min = new double[NE];
            int[] order = new int[NE];
            for (int i = 0; i < NE; ++i) {
                min[i] = Math.Min(points[i][axis], points[(i + 1) % N][axis]);
                order[i] = i;
            }
            Array.Sort(min, order);
            long budget = 4000000 + 64L * NE;
            int count = 0;
            for (int i = 0; i < NE; ++i) {
                Vector2d a = points[order[i]], b = points[(order[i] + 1) % N];
                double max = Math.Max(a[axis], b[axis]);
                for (int j = i + 1; j < NE && min[j] < max; ++j) {
                    if (--budget < 0)
                        return -1;
                    Vector2d c = points[order[j]], d = points[(order[j] + 1) % N];
                    if (opposite_sides(a, b, c, d, magnitude) && opposite_sides(c, d, a, b, magnitude))
                        count++;
                }
            }
            return count;
        }

        // c and d on different sides of the line through a and b. A point that is off the line by no more than the
        // rounding of the coordinates (up to 'magnitude') counts as on it: a spike that goes out and back on the same
        // line is not a crossing, also rotated or far from the origin
        static bool opposite_sides(Vector2d a, Vector2d b, Vector2d c, Vector2d d, double magnitude)
        {
            Vector2d e = b - a;
            double tol = 1e-14 * magnitude * e.Length;
            double sc = e.DotPerp(c - a), sd = e.DotPerp(d - a);
            return (sc > tol && sd < -tol) || (sc < -tol && sd > tol);
        }



        void find_constrained_segments(List<Vector2d> vertices, bool[] markers)
        {
            int N = vertices.Count;
            int NStop = (IsLoop) ? vertices.Count : vertices.Count - 1;
            for (int si = 0; si < NStop; si++) {
                int i0 = si, i1 = (si + 1) % N;
                if (vertices[i0].DistanceSquared(vertices[i1]) > PreserveStraightSegLen * PreserveStraightSegLen)
                    markers[i0] = true;
            }

        }



        List<Vector2d> collapse_by_deviation_tol(List<Vector2d> input, bool[] keep_segments, double offset_threshold)
        {
            int N = input.Count;
            int NStop = (IsLoop) ? input.Count : input.Count-1;

            List<Vector2d> result = new List<Vector2d>();
            result.Add(input[0]);

            double thresh_sqr = offset_threshold * offset_threshold;

            int last_i = 0;
            int cur_i = 1;
            int skip_count = 0;

            if (keep_segments[0]) {         // if first segment is constrained
                result.Add(input[1]);
                last_i = 1;             // and the second segment can be constrained too, so go on with that one
            }

            while ( cur_i < NStop) { 
                int i0 = cur_i, i1 = (cur_i + 1) % N;

                if ( keep_segments[i0] ) {
                    if (last_i != i0) {
                        // skip join segment if it is degenerate
                        double join_dist = input[i0].Distance(result[result.Count - 1]);
                        if ( join_dist > MathUtil.Epsilon)
                            result.Add(input[i0]);
                    }
                    result.Add(input[i1]);
                    last_i = i1;
                    skip_count = 0;
                    if (i1 == 0) {
                        cur_i = NStop;
                    } else {
                        cur_i = i1;
                    }
                    continue;
                }

                Vector2d dir = input[i1] - input[last_i];
                Line2d accum_line = new Line2d(input[last_i], dir.Normalized);

                // find deviation of vertices between last_i and next
                double max_dev_sqr = 0;
                for (int k = last_i + 1; k <= cur_i; k++) {
                    double distSqr = accum_line.DistanceSquared(input[k]);
                    if (distSqr > max_dev_sqr)
                        max_dev_sqr = distSqr;
                }

                // if we deviated too much, we keep this first vertex
                if ( max_dev_sqr > thresh_sqr) {
                    result.Add(input[cur_i]);
                    last_i = cur_i;
                    cur_i++;
                    skip_count = 0;
                } else {
                    // skip this vertex
                    cur_i++;
                    skip_count++;
                }
            }

            
            if ( IsLoop ) {
                // if we skipped everything, rest of code doesn't work
                if (result.Count < 3)
                    return handle_tiny_case(result, input, keep_segments, offset_threshold);

                Line2d last_line = Line2d.FromPoints(input[last_i], input[cur_i % N]);
                bool collinear_startv = last_line.DistanceSquared(result[0]) < thresh_sqr;
                bool collinear_starts = last_line.DistanceSquared(result[1]) < thresh_sqr;
                bool two_left = result.Count == 4 && input[last_i] == result[1];        // start is the tip of a spike
                if (collinear_startv && collinear_starts && result.Count > 3 && !two_left && !keep_segments[0]) {
                    // last seg is collinear w/ start seg (and that one is not constrained), merge them
                    result[0] = input[last_i];
                    result.RemoveAt(result.Count - 1);

                } else if (collinear_startv) {
                    // skip last vertex

                } else {
                    result.Add(input[input.Count - 1]);
                }

            } else {
                // in polyline we always add last vertex
                result.Add(input[input.Count - 1]);
            }

            // keeping a segment can append a vertex that is already there: the end of a polyline, or the
            // start of a loop when its closing segment is kept
            for (int i = result.Count - 1; i > 0; --i) {
                if (result[i].Distance(result[i - 1]) < MathUtil.Epsilon)
                    result.RemoveAt(i);
            }
            if (IsLoop && result.Count > 1 && result[result.Count - 1].Distance(result[0]) < MathUtil.Epsilon)
                result.RemoveAt(result.Count - 1);

            // two points going back and forth are not a loop (unless the input is no more than that)
            if (IsLoop && distinct_count(result) < 3 && distinct_count(input) >= 3)
                return add_far_points(result.ConvertAll(v => input.IndexOf(v)).Distinct().ToList(), input);       // (points can repeat)

            return result;
        }


        // the number of different points, counted up to 3
        static int distinct_count(List<Vector2d> points)
        {
            int second = points.FindIndex(v => v != points[0]);
            if (second < 0)
                return 1;
            return points.Exists(v => v != points[0] && v != points[second]) ? 3 : 2;
        }



        // the input points at these indices, in their order. While they are fewer than three different points, the one farthest from them (from the
        // segment between two) is added, so that a loop keeps an area. The input points can be fewer than three themselves.
        static List<Vector2d> add_far_points(List<int> indices, List<Vector2d> input)
        {
            while (true) {
                Vector2d a = input[indices[0]], b = a;
                foreach (int i in indices) {
                    if (input[i] != a)
                        b = input[i];
                }
                List<Vector2d> points = indices.ConvertAll(i => input[i]);
                int far_i = -1;
                double far_sqr = -1;
                if (distinct_count(points) < 3) {
                    Segment2d seg = new Segment2d(a, b);
                    for (int i = 0; i < input.Count; ++i) {
                        double d = (input[i] == a || input[i] == b) ? -1 : (a == b) ? a.DistanceSquared(input[i]) : seg.DistanceSquared(input[i]);
                        if (d > far_sqr) {
                            far_sqr = d;
                            far_i = i;
                        }
                    }
                }
                if (far_i == -1)
                    return points;
                indices.Add(far_i);
                indices.Sort();
            }
        }



        bool three_at_fixed_places;         // set if handle_tiny_case took its points without looking at them

        List<Vector2d> handle_tiny_case(List<Vector2d> result, List<Vector2d> input, bool[] keep_segments, double offset_threshold)
        {
            // not much we can really do here (a copy, because the caller of Simplify() gets this list)
            int N = input.Count;
            if (N <= 3)
                return new List<Vector2d>(input);

            // the ends of the constrained segments have to stay
            List<int> kept = new List<int>();
            for (int i = 0; i < N; ++i) {
                if (keep_segments[i] || keep_segments[(i + N - 1) % N])
                    kept.Add(i);
            }
            if (kept.Count > 0)
                return add_far_points(kept, input);

            three_at_fixed_places = true;
            result.Clear();
            result.Add(input[0]);
            result.Add(input[N/3]);
            result.Add(input[N-N/3]);
            if (distinct_count(result) < 3)
                return add_far_points(new List<int>() { 0 }, input);
            return result;
        }


    }
}
