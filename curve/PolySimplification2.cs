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
        /// this distance is explicitly preserved
        /// </summary>
        public double PreserveStraightSegLen = 2.0f;

        /// <summary>
        /// we skip vertices that deviate less than this distance from
        /// the currently-accumulated line segment
        /// </summary>
        public double SimplifyDeviationThreshold = 0.2;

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
            Result = without_new_crossings(simplify_pass(SimplifyDeviationThreshold, true));
        }



        List<Vector2d> simplify_pass(double deviationThreshold, bool keepSpikes)
        {
            bool[] keep_seg = new bool[Vertices.Count];

            // collapse straight lines
            List<Vector2d> linear = collapse_by_deviation_tol(Vertices, keep_seg, StraightLineDeviationThreshold, keepSpikes);

            find_constrained_segments(linear, keep_seg);

            return collapse_by_deviation_tol(linear, keep_seg, deviationThreshold, keepSpikes);
        }



        // Keeping a spike can make a result cross itself where cutting it off did not. Where the result has more
        // crossings than with the spikes cut off (keepSpikes false, which is the upstream rule), smaller deviation
        // thresholds are tried: they keep more vertices, and stay within the given one. If none of them helps, the
        // result with the spikes cut off is returned, so keeping spikes never adds a crossing.
        List<Vector2d> without_new_crossings(List<Vector2d> result)
        {
            int count = CountCrossings(result, IsLoop);
            if (count <= 0)
                return result;
            List<Vector2d> cut = simplify_pass(SimplifyDeviationThreshold, false);
            int allowed = CountCrossings(cut, IsLoop);
            if (allowed < 0 || count <= allowed)
                return result;
            double threshold = SimplifyDeviationThreshold;
            for (int i = 0; i < 8; ++i) {
                threshold *= 0.8;
                List<Vector2d> finer = simplify_pass(threshold, true);
                int finer_count = CountCrossings(finer, IsLoop);
                if (finer_count >= 0 && finer_count <= allowed)
                    return finer;
            }
            return cut;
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
            double extent_x = 0, extent_y = 0;
            for (int i = 0; i < NE; ++i) {
                Vector2d d = points[(i + 1) % N] - points[i];
                extent_x += Math.Abs(d.x);
                extent_y += Math.Abs(d.y);
            }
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
                    if (opposite_sides(a, b, c, d) && opposite_sides(c, d, a, b))
                        count++;
                }
            }
            return count;
        }

        // c and d clearly on different sides of the line through a and b. A point within a millionth of the edge
        // length of the line counts as on it: a spike that goes out and back on the same line is not a crossing,
        // also when rounding (rotated or far from the origin) puts its points off the line
        static bool opposite_sides(Vector2d a, Vector2d b, Vector2d c, Vector2d d)
        {
            Vector2d e = b - a;
            double tol = 1e-6 * e.LengthSquared;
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



        List<Vector2d> collapse_by_deviation_tol(List<Vector2d> input, bool[] keep_segments, double offset_threshold, bool keepSpikes)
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
                last_i = 1; cur_i = 2;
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
                Segment2d accum_seg = new Segment2d(input[last_i], input[i1]);

                // find deviation of vertices between last_i and next
                double max_dev_sqr = 0;
                for (int k = last_i + 1; k <= cur_i; k++) {
                    double distSqr = keepSpikes
                        ? deviation_sqr(accum_line, accum_seg, input[k], offset_threshold)
                        : accum_line.DistanceSquared(input[k]);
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
                    return handle_tiny_case(result, input, keep_segments, offset_threshold, keepSpikes);

                Line2d last_line = Line2d.FromPoints(input[last_i], input[cur_i % N]);
                bool collinear_startv = last_line.DistanceSquared(result[0]) < thresh_sqr;
                bool collinear_starts = last_line.DistanceSquared(result[1]) < thresh_sqr;
                // merging drops the start vertex, so it has to lie on the merged segment, not only on its line
                bool merge = collinear_startv && collinear_starts && result.Count > 3;
                if (merge && keepSpikes && new Segment2d(input[last_i], result[1]).DistanceSquared(result[0]) >= thresh_sqr)
                    merge = false;
                if (merge) {
                    // last seg is collinear w/ start seg, merge them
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

            return result;
        }



        // Squared distance of p to the accumulated segment. Up to twice the threshold beyond its ends this is the distance to
        // the line, which keeps the results of ordinary input. Farther out it is the distance to the segment: a spike
        // along the line has zero distance to the line and would be cut off.
        static double deviation_sqr(Line2d line, Segment2d seg, Vector2d p, double threshold)
        {
            double along = (p - seg.Center).Dot(seg.Direction);
            if (Math.Abs(along) - seg.Extent > 2 * threshold)
                return seg.DistanceSquared(p);
            return line.DistanceSquared(p);
        }



        List<Vector2d> handle_tiny_case(List<Vector2d> result, List<Vector2d> input, bool[] keep_segments, double offset_threshold, bool keepSpikes)
        {
            int N = input.Count;
            if (N == 3)
                return input;       // not much we can really do here...

            // three points at fixed indices can miss a corner by far more than the threshold: split each of the three
            // spans at its farthest vertex until all vertices are within it (Douglas-Peucker)
            List<int> keep = new List<int>() { 0, N / 3, N - N / 3 };
            if (keepSpikes) {
                Stack<Index2i> spans = new Stack<Index2i>();
                spans.Push(new Index2i(0, N / 3));
                spans.Push(new Index2i(N / 3, N - N / 3));
                spans.Push(new Index2i(N - N / 3, N));
                while (spans.Count > 0) {
                    Index2i span = spans.Pop();
                    Segment2d seg = new Segment2d(input[span.a], input[span.b % N]);
                    int far_i = -1;
                    double far_sqr = offset_threshold * offset_threshold;
                    for (int i = span.a + 1; i < span.b; ++i) {
                        double d = seg.DistanceSquared(input[i]);
                        if (d > far_sqr) {
                            far_sqr = d;
                            far_i = i;
                        }
                    }
                    if (far_i >= 0) {
                        keep.Add(far_i);
                        spans.Push(new Index2i(span.a, far_i));
                        spans.Push(new Index2i(far_i, span.b));
                    }
                }
                keep.Sort();
            }

            result.Clear();
            foreach (int i in keep)
                result.Add(input[i]);
            return result;
        }


    }
}
