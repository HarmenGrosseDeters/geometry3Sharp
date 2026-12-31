using System;
using System.Collections.Generic;
using g3;

namespace gs
{
    /// <summary>
    /// The lost-area report of <see cref="MeshRobustRepair"/> (#1479, MeasureLostArea): how much of the input's surface is not represented in
    /// the result. Every triangle of the input is sampled at the centroids of the k*k equal sub-triangles of its barycentric subdivision (so
    /// each sample stands for the same share of the triangle's area; k from the triangle count, SamplesTarget, and larger for a triangle whose
    /// area is above the mean: a rule that follows the area, so that one huge triangle among many small ones is not judged by 16 samples), the
    /// distance of each sample to the result is the nearest-point query of MeshBatchQueries (the batch runs the single DMeshAABBTree3 queries, so its
    /// results do not depend on the thread count), and a sample farther than the tolerance from the result is lost. LostArea is the sum of the
    /// lost samples' shares of their triangles' areas, taken serially in triangle id order (the sums are the same for a parallel and a serial batch,
    /// and for a power of two scaled input, bit for bit: every operation scales exactly). A report, no judgment: it does not know whether the input
    /// surface should be in the result (an interior wall of a solid is lost by design). Triangles without area are not sampled and never listed.
    /// </summary>
    internal static class MeshRobustRepairLostArea
    {
        /// <summary> about this many samples in all for triangles of the mean area (k*k per triangle, k in 1..MaxSubdivisions): the cost is that many nearest-triangle queries </summary>
        internal const int SamplesTarget = 1 << 19;
        internal const int MaxSubdivisions = 4;
        /// <summary> a distance this small can be rounding alone, in units in the last place of the largest coordinate (as MeshRobustRepair.LostAreaQueryUlps); on a needle the computed distance of a point to its own triangle can be larger </summary>
        internal const double RoundingUlps = MeshRobustRepair.LostAreaQueryUlps;
        /// <summary>
        /// a triangle of more than the mean area gets k scaled by the square root of its area over the mean (so about the same area per sample),
        /// at most this: 1024 samples. The samples spent this way add up to about the base budget again (the areas sum to n times the mean). Beyond the
        /// cap a triangle of more than 1024 / k^2 times the mean area has samples of a larger share each
        /// </summary>
        internal const int MaxLargeSubdivisions = 32;
        // the points of a batch: bounded memory for any input (a batch ends at the first triangle that reaches this many samples)
        // (small enough that the cancel check between batches, about 25 ms of queries each, is prompt: the batch's own token is not used, the caller's cancel is a Func)
        const int ChunkSamples = 1 << 15;

        internal sealed class Report
        {
            /// <summary> area of the input (of the triangles that were sampled) </summary>
            public double InputArea;
            /// <summary> estimated area of the input farther than the tolerance from the result </summary>
            public double LostArea;
            /// <summary>
            /// the part of LostArea whose samples lie outside the result's solid (generalized winding number of the result at the sample at most 1/2,
            /// DMeshAABBTree3.WindingNumber): surface that is gone, not dropped inside the solid (an interior wall, a part inside a part)
            /// </summary>
            public double LostOutsideArea;
            /// <summary> (classify) the part of LostOutsideArea that bounded no solid of the input: open sheets, fins (see behind_of) </summary>
            public double LostOpenArea;
            /// <summary> (classify) the part of LostOutsideArea whose solid is still there: surface that moved, not surface that is gone </summary>
            public double MovedArea;
            /// <summary>
            /// (classify) the part of LostOutsideArea that lies no farther than moved from the result and bounded no solid (NoSolid, or lost_a_wall is false): a sheet on top of another surface, which is still
            /// there. Not only a part of LostOpenArea: between a surface and a sheet on it that is stored twice, the winding number is that of a solid
            /// </summary>
            public double LayerArea;
            /// <summary> input triangles with area and more than half (lostShare) of their samples lost (ids of the input) </summary>
            public List<int> LostTriangles = new List<int>();
            /// <summary> for each of LostTriangles a sample of it that is lost (the middle one of them) </summary>
            public List<Vector3d> LostAt = new List<Vector3d>();
            /// <summary> the largest distance of a sample to the result (also of a sample that is not lost); PositiveInfinity for an empty result </summary>
            public double MaxDistance;
            /// <summary> the subdivisions of a triangle of the mean area (SubdivisionsFor) </summary>
            public int Subdivisions;
            /// <summary> samples taken in all </summary>
            public long Samples;
            /// <summary> the samples whose distance was asked for (all, or with classify those outside the solid of a closed result) </summary>
            public long Distances;
            /// <summary> the most points one batch held (tests: the buffers follow the input, not a fixed size) </summary>
            public int PeakBatchSamples;
        }

        internal static int SubdivisionsFor(int triangleCount)
        {
            if (triangleCount <= 0)
                return 1;
            int k = (int)Math.Floor(Math.Sqrt((double)SamplesTarget / triangleCount));
            return Math.Max(1, Math.Min(MaxSubdivisions, k));
        }

        /// <summary> the subdivisions of a triangle of the given area when the base is k and the mean area is mean (0: no samples, a triangle without area) </summary>
        internal static int SubdivisionsOf(double area, double mean, int k)
        {
            if (!(area > 0))
                return 0;
            if (!(area > mean) || !(mean > 0))
                return k;
            double scaled = Math.Ceiling(k * Math.Sqrt(area / mean));
            return (int)Math.Min(MaxLargeSubdivisions, Math.Max(k, scaled));
        }

        /// <summary>
        /// Measure the input against the result. tolerance is an absolute length (a sample at a distance of more than it is lost). Returns null if
        /// cancelled. parallel: the batch queries on all cores (the report is the same either way). classify: with LostOpenArea, MovedArea and LayerArea (moved: the length by which
        /// the stage that made the result may move surface), and triangles that are in the
        /// result unchanged (the same three corners) are not sampled, as nothing of them is lost (they are missing in Samples and MaxDistance). In a closed result the
        /// distance is then asked for the samples outside its solid only: far inside, that is by far the slowest query, and nothing there counts as lost outside. So
        /// LostArea, LostTriangles and MaxDistance are those of the outside there. outsideArea false: without LostOutsideArea (0), whose winding numbers take
        /// minutes where the result is a file of many loose triangles; not with classify. farthest false: without MaxDistance (0), so that no distance is searched farther than the
        /// tolerance (with classify: than moved, if that is more), and the winding numbers are asked for the lost samples only. The areas are the same bit for bit, but LostArea and
        /// LostTriangles are those of all samples with classify too. Many times faster where the result is large or the surface lies deep in its solid.
        /// resultTree: the tree of result, if the caller has it. lostShare: LostTriangles are those with more than this share of their samples lost. unchanged: the triangles that input and
        /// result share, if the caller has them: they are not sampled. No area is lost there, so the report is the same but for the counts of samples, and MaxDistance is asked again of all
        /// if the other triangles leave it within the rounding of a distance
        /// </summary>
        public static Report Measure(DMesh3 input, DMesh3 result, double tolerance, bool parallel = true, Func<bool> cancel = null, bool classify = false, double moved = 0, bool outsideArea = true, bool farthest = true, DMeshAABBTree3 resultTree = null, double lostShare = 0.5, Unchanged unchanged = null)
        {
            if (double.IsNaN(tolerance) || tolerance < 0)
                throw new ArgumentOutOfRangeException("tolerance", "the tolerance of the lost-area report must be a number of at least 0");
            int cancelled = 0;
            Func<bool> isCancelled = cancel == null ? null : (Func<bool>)(() => {
                if (System.Threading.Volatile.Read(ref cancelled) != 0) return true;
                if (cancel()) {
                    System.Threading.Volatile.Write(ref cancelled, 1);
                    return true;
                }
                return false;
            });
            if (isCancelled != null && isCancelled())
                return null;
            var report = new Report();
            int n = input.TriangleCount;
            int kBase = report.Subdivisions = SubdivisionsFor(n);
            var ids = new int[n];
            var areas = new double[n];
            double total = 0;
            int at = 0;
            foreach (int t in input.TriangleIndices()) {
                ids[at] = t;
                double a = input.GetTriArea(t);
                areas[at++] = a;
                if (a > 0)
                    total += a;
            }
            report.InputArea = total;
            // (not for an input whose areas overflow, coordinates of about 1e150 and more: Apply() works in a frame of extent 1 to 2 and never gets there)
            if (!(total > 0) || double.IsInfinity(total))
                return report;
            double mean = total / n;
            var ks = new int[n];
            for (int i = 0; i < n; ++i)
                ks[i] = SubdivisionsOf(areas[i], mean, kBase);
            if (isCancelled != null && isCancelled())
                return null;
            if (classify && unchanged == null)
                unchanged = new Unchanged(input, result);
            // (the rounding of a distance: a sample on its own triangle is no farther. A tolerance below it can count one as lost, so that no triangle is left out then)
            double rounding = 0;
            if (unchanged != null) {
                AxisAlignedBox3d all = MeshRepairMetrics.TriangleBounds(input);
                all.Contain(MeshRepairMetrics.TriangleBounds(result));
                rounding = RoundingUlps * Ulp(Math.Max(all.Min.MaxAbs, all.Max.MaxAbs));
                if (classify == false && (tolerance > rounding) == false)
                    unchanged = null;
                else if (skip(input, unchanged, ids, ks) == false && (classify || farthest == false))
                    return report;
            }
            if (isCancelled != null && isCancelled())
                return null;
            DMeshAABBTree3 tree = result.TriangleCount > 0 ? resultTree ?? new DMeshAABBTree3(result, true) : null;
            var options = new BatchOptions() { Parallel = parallel, CancelF = isCancelled };
            if (farthest == false && tree != null)
                options.MaxDistance = search_limit(Math.Max(tolerance, classify ? moved : 0), input, result, tolerance, out options.StopDistance);
            bool outsideFirst = farthest && classify && tree != null && result.IsClosed();
            double lost = 0, lostOutside = 0, maxDist = 0;
            var lostPoints = new List<Vector3d>();
            var gone = classify ? new List<GoneSample>() : null;
            int first = 0;
            while (first < n) {
                // the triangles of one batch: up to ChunkSamples samples (at least one triangle)
                int count = 0, samples = 0;
                while (first + count < n && (count == 0 || samples < ChunkSamples)) {
                    samples += ks[first + count] * ks[first + count];
                    count++;
                }
                if (isCancelled != null && isCancelled())
                    return null;
                var points = new Vector3d[samples];
                int p = 0;
                for (int i = first; i < first + count; ++i) {
                    if (ks[i] == 0)
                        continue;
                    Vector3d a = Vector3d.Zero, b = Vector3d.Zero, c = Vector3d.Zero;
                    input.GetTriVertices(ids[i], ref a, ref b, ref c);
                    Samples(a, b, c, ks[i], points, p);
                    p += ks[i] * ks[i];
                }
                // (outsideFirst: the index of the sample in found, -1 for one inside the solid)
                int[] asked = null;
                Vector3d[] ask = points;
                if (outsideFirst) {
                    bool[] isOutside = outside_of(tree, points, parallel, isCancelled);
                    if (isOutside == null)
                        return null;
                    asked = new int[samples];
                    int open = 0;
                    for (int j = 0; j < samples; ++j)
                        asked[j] = isOutside[j] ? open++ : -1;
                    ask = new Vector3d[open];
                    for (int j = 0; j < samples; ++j)
                        if (asked[j] >= 0)
                            ask[asked[j]] = points[j];
                }
                NearestPointResult[] found = null;
                if (tree != null && ask.Length > 0) {
                    found = new NearestPointResult[ask.Length];
                    BatchStatus bs = MeshBatchQueries.NearestPointBatch(tree, ask, found, null, options);
                    if (bs == BatchStatus.Cancelled)
                        return null;
                }
                Func<int, double> distance = (j) => asked == null ? sample_distance(found, points, j) : asked[j] < 0 ? 0 : sample_distance(found, ask, asked[j]);
                report.Samples += samples;
                report.Distances += ask.Length;
                report.PeakBatchSamples = Math.Max(report.PeakBatchSamples, samples);
                // the lost samples outside the result's solid: one winding number query per lost sample, in parallel into flags by index (the
                // same flags for any thread count), summed serially below. An empty result has no solid: every lost sample is outside
                lostPoints.Clear();
                for (int j = 0; j < samples; ++j)
                    if (distance(j) > tolerance)
                        lostPoints.Add(points[j]);
                bool[] outside;
                if (tree == null || outsideFirst) {
                    outside = new bool[lostPoints.Count];
                    for (int j = 0; j < outside.Length; ++j) outside[j] = true;
                } else if (outsideArea == false && classify == false) {
                    outside = new bool[lostPoints.Count];
                } else {
                    outside = outside_of(tree, lostPoints, parallel, isCancelled);
                    if (outside == null)
                        return null;
                }
                int nextLost = 0;
                p = 0;
                for (int i = first; i < first + count; ++i) {
                    int perTri = ks[i] * ks[i];
                    if (perTri == 0)
                        continue;
                    int lostSamples = 0, outsideSamples = 0;
                    for (int j = 0; j < perTri; ++j) {
                        double d = distance(p + j);
                        if (d > maxDist)
                            maxDist = d;
                        if (d > tolerance) {
                            lostSamples++;
                            if (outside[nextLost]) {
                                outsideSamples++;
                                gone?.Add(new GoneSample() { Point = lostPoints[nextLost], Triangle = ids[i], Area = areas[i] / perTri, Near = d <= moved });
                            }
                            nextLost++;
                        }
                    }
                    p += perTri;
                    if (lostSamples > 0)
                        lost += areas[i] * ((double)lostSamples / perTri);
                    if (outsideSamples > 0)
                        lostOutside += areas[i] * ((double)outsideSamples / perTri);
                    if (lostSamples > lostShare * perTri) {
                        report.LostTriangles.Add(ids[i]);
                        report.LostAt.Add(lostPoints[nextLost - 1 - lostSamples / 2]);
                    }
                }
                first += count;
            }
            if (unchanged != null && classify == false && farthest && (maxDist > rounding) == false)
                return Measure(input, result, tolerance, parallel, isCancelled, false, moved, outsideArea, true, tree, lostShare);
            report.LostArea = lost;
            report.LostOutsideArea = lostOutside;
            if (gone != null && gone.Count > 0 && sort_gone(report, input, tree, gone, tolerance, moved, parallel, isCancelled) == false)
                return null;
            report.MaxDistance = farthest ? maxDist : 0;
            return report;
        }

        /// <summary> (tests) the nearest triangle is searched for every sample </summary>
        [ThreadStatic] internal static bool SearchNearestOnThisThread;

        // The distance up to which the nearest triangle is searched so that every comparison of the distance with limit comes out as without one. The search compares squared distances, whose rounding
        // error is that of the squared coordinate differences (|p - v|^2 cancels), some 2^-50 of the square of the extent: a distance of limit may read as sqrt(limit^2 + 2^-50 extent^2). The
        // compared distance is that to the closest point, whose coordinates are rounded. stop: a triangle that near is surely within lost, as the nearest one is, whichever it is (-1: no distance is)
        static double search_limit(double limit, DMesh3 input, DMesh3 result, double lost, out double stop)
        {
            AxisAlignedBox3d box = MeshRepairMetrics.TriangleBounds(input);
            box.Contain(MeshRepairMetrics.TriangleBounds(result));
            double extent = box.DiagonalLength, round = 16 * Ulp(Math.Max(box.Min.MaxAbs, box.Max.MaxAbs)), near = limit + round, far = Math.Sqrt(near * near * (1 + 1e-6) + 1e-12 * extent * extent);
            double surely = lost - round, left = surely * surely * (1 - 1e-6) - 1e-12 * extent * extent;
            stop = SearchNearestOnThisThread == false && surely > 0 && left > 0 ? Math.Sqrt(left) : -1;
            return far > limit && far < double.MaxValue ? far : double.MaxValue;
        }

        // for each point: outside the solid of the tree's mesh, by its winding number (the same flags for any thread count); null if cancelled
        static bool[] outside_of(DMeshAABBTree3 tree, IList<Vector3d> points, bool parallel, Func<bool> cancel = null)
        {
            var outside = new bool[points.Count];
            if (outside.Length == 0)
                return outside;
            if (cancel == null) {
                Action<int> wn = (j) => { outside[j] = !(tree.WindingNumber(points[j]) > 0.5); };
                if (parallel) {
                    tree.WindingNumber(points[0]);      // (its cache, before the parallel queries)
                    gParallel.ForEach(Interval1i.Range(outside.Length), wn);
                } else {
                    for (int j = 0; j < outside.Length; ++j) wn(j);
                }
                return outside;
            }
            int stop = 0;
            Func<bool> cancelled = () => {
                if (System.Threading.Volatile.Read(ref stop) != 0) return true;
                if (cancel()) {
                    System.Threading.Volatile.Write(ref stop, 1);
                    return true;
                }
                return false;
            };
            if (cancelled())
                return null;
            Action<int> wnc = (j) => {
                if (System.Threading.Volatile.Read(ref stop) != 0 || ((j & 63) == 0 && cancelled())) return;
                outside[j] = !(tree.WindingNumber(points[j]) > 0.5);
            };
            if (parallel) {
                tree.WindingNumber(points[0]);      // (its cache, before the parallel queries)
                if (cancelled())
                    return null;
                gParallel.ForEach(Interval1i.Range(outside.Length), wnc);
            } else {
                for (int j = 0; j < outside.Length; ++j) {
                    if (System.Threading.Volatile.Read(ref stop) != 0 || ((j & 63) == 0 && cancelled())) return null;
                    wnc(j);
                }
            }
            return System.Threading.Volatile.Read(ref stop) != 0 ? null : outside;
        }

        /// <summary> the triangles with the same three corners in two meshes </summary>
        internal sealed class Unchanged
        {
            public readonly DMesh3 Input, Result;
            readonly bool[] ofInput, ofResult;
            readonly int inputStamp, resultStamp;

            public Unchanged(DMesh3 input, DMesh3 result)
            {
                Input = input; Result = result;
                inputStamp = input.ShapeTimestamp; resultStamp = result.ShapeTimestamp;
                ofInput = new bool[input.MaxTriangleID];
                ofResult = new bool[result.MaxTriangleID];
                var at = new Dictionary<Vector3d, int>(result.VertexCount);
                foreach (int v in result.VertexIndices())
                    at[result.GetVertex(v)] = v;
                // (each corner once, not in each of its triangles)
                var to = new int[input.MaxVertexID];
                foreach (int v in input.VertexIndices())
                    to[v] = at.TryGetValue(input.GetVertex(v), out int r) ? r : DMesh3.InvalidID;
                foreach (int t in input.TriangleIndices()) {
                    Index3i tv = input.GetTriangle(t);
                    int a = to[tv.a], b = to[tv.b], c = to[tv.c];
                    if (a == DMesh3.InvalidID || b == DMesh3.InvalidID || c == DMesh3.InvalidID || a == b || b == c || c == a)
                        continue;
                    int r = result.FindTriangle(a, b, c);
                    if (r != DMesh3.InvalidID)
                        ofInput[t] = ofResult[r] = true;
                }
            }

            /// <summary> per triangle id of m, one of the two meshes; null if m is neither or has changed since </summary>
            public bool[] Of(DMesh3 m)
            {
                if (Input.ShapeTimestamp != inputStamp || Result.ShapeTimestamp != resultStamp)
                    return null;
                return ReferenceEquals(m, Input) ? ofInput : ReferenceEquals(m, Result) ? ofResult : null;
            }
        }

        // ks = 0 for the triangles that are unchanged; false if these are all
        static bool skip(DMesh3 input, Unchanged unchanged, int[] ids, int[] ks)
        {
            bool[] same = unchanged.Of(input);
            bool any = false;
            for (int i = 0; i < ids.Length; ++i) {
                if (ks[i] == 0)
                    continue;
                if (same != null && same[ids[i]])
                    ks[i] = 0;
                else
                    any = true;
            }
            return any;
        }

        enum Behind { NoSolid, Gone, Kept }

        struct GoneSample
        {
            public Vector3d Point;
            public int Triangle;
            public double Area;
            public bool Near;
        }

        /// <summary> at most this many of the samples outside the result are looked at one by one (behind_of: a ray and up to four winding numbers each, slow in an open
        /// mesh); of more, every k-th, which stand for the others </summary>
        internal const int MaxSorted = 1 << 15;

        // LostOpenArea and MovedArea of the report: the shares of the samples in gone, of the area LostOutsideArea. false if cancelled
        static bool sort_gone(Report report, DMesh3 input, DMeshAABBTree3 result, List<GoneSample> gone, double tolerance, double moved, bool parallel, Func<bool> cancel)
        {
            if (cancel != null && cancel())
                return false;
            int stride = (gone.Count + MaxSorted - 1) / MaxSorted, n = (gone.Count + stride - 1) / stride;
            var tree = new DMeshAABBTree3(input, true);
            if (cancel != null && cancel())
                return false;
            var winding = new SolidBooleanPipeline.ResultCheck.WindingNumber(tree);     // (its caches, before the parallel queries; that of the result is there since the samples were sorted by it)
            double step = 1e-9 * MeshRepairMetrics.TriangleBounds(input).DiagonalLength;
            var behind = new Behind[n];
            var sheet = new bool[n];
            int stop = 0;
            Action<int> look = (k) => {
                if (cancel != null && (System.Threading.Volatile.Read(ref stop) != 0 || ((k & 15) == 0 && cancel()))) {
                    System.Threading.Volatile.Write(ref stop, 1);
                    return;
                }
                GoneSample g = gone[k * stride];
                behind[k] = behind_of(input, tree, winding, result, g.Triangle, g.Point, step, moved);
                sheet[k] = g.Near && lost_both_sides(input, tree, result, g.Triangle, g.Point, step, tolerance) == false && (behind[k] == Behind.NoSolid || (behind[k] == Behind.Gone && lost_a_wall(input, tree, result, g.Triangle, g.Point, step, moved) == false));
            };
            const int batch = 1024;
            for (int first = 0; first < n; first += batch) {
                if (System.Threading.Volatile.Read(ref stop) != 0 || (cancel != null && cancel()))
                    return false;
                int end = Math.Min(n, first + batch);
                if (parallel)
                    gParallel.ForEach(new Interval1i(first, end - 1), look);
                else
                    for (int k = first; k < end; ++k) {
                        if (System.Threading.Volatile.Read(ref stop) != 0 || (cancel != null && ((k & 15) == 0) && cancel()))
                            return false;
                        look(k);
                    }
                if (System.Threading.Volatile.Read(ref stop) != 0 || (cancel != null && cancel()))
                    return false;
            }
            if (System.Threading.Volatile.Read(ref stop) != 0 || (cancel != null && cancel()))
                return false;
            double all = 0, open = 0, kept = 0, layer = 0;
            for (int k = 0; k < n; ++k) {
                double a = gone[k * stride].Area;
                all += a;
                open += behind[k] == Behind.NoSolid ? a : 0;
                kept += behind[k] == Behind.Kept ? a : 0;
                layer += sheet[k] ? a : 0;
            }
            report.LostOpenArea = report.LostOutsideArea * (open / all);
            report.MovedArea = report.LostOutsideArea * (kept / all);
            report.LayerArea = report.LostOutsideArea * (layer / all);
            return true;
        }

        /// <summary> the winding number of the input from which a point counts as solid, in magnitude (a reversed part is one, too) </summary>
        internal const double SolidWinding = 0.75;

        // What is behind the surface at p, on triangle t of the input: from p along the normal, to either side, the point half way to the next surface is solid where the
        // surface bounds a solid. An open sheet has no such side, unless it curves around the space beside it so far that this reads as closed (a box without its
        // lid). The solid is kept where the result is solid behind p too: half way for a thin wall, and not deeper than moved, so that a boss that is gone does
        // not count as moved because the body below it is there
        static Behind behind_of(DMesh3 input, DMeshAABBTree3 tree, SolidBooleanPipeline.ResultCheck.WindingNumber winding, DMeshAABBTree3 result, int t, Vector3d p, double step, double moved)
        {
            Vector3d normal = input.GetTriNormal(t);
            if (!(normal.LengthSquared > 0.5))
                return Behind.NoSolid;
            Behind found = Behind.NoSolid;
            for (int side = -1; side <= 1; side += 2) {
                Vector3d d = side * normal;
                var ray = new Ray3d(p + step * d, d, true);
                int hit = tree.FindNearestHitTriangle(ray);
                if (hit == DMesh3.InvalidID)
                    continue;
                var cross = new IntrRay3Triangle3(ray, new Triangle3d(input.GetTriVertex(hit, 0), input.GetTriVertex(hit, 1), input.GetTriVertex(hit, 2)));
                if (cross.Find() == false)
                    continue;
                double half = 0.5 * cross.RayParameter;
                if (winding.IsAtLeast(p + (step + half) * d, SolidWinding) == false)
                    continue;
                if (result == null || !(result.WindingNumber(p + (step + Math.Min(half, moved)) * d) > 0.5))
                    return Behind.Gone;
                found = Behind.Kept;
            }
            return found;
        }

        // Is one side of the surface at p a solid that the result does not have, by the surfaces that the line through p along the normal crosses? Asked at the point half way to the next surface: their
        // directions add up to a way out (or, inside out, a way in) both ways. Below a sheet that lies on a surface they do not, however often it is stored
        static bool lost_a_wall(DMesh3 input, DMeshAABBTree3 tree, DMeshAABBTree3 result, int t, Vector3d p, double step, double moved)
        {
            Vector3d normal = input.GetTriNormal(t);
            for (int side = -1; side <= 1; side += 2) {
                Vector3d d = side * normal;
                var ray = new Ray3d(p + step * d, d, true);
                int hit = tree.FindNearestHitTriangle(ray);
                if (hit == DMesh3.InvalidID)
                    continue;
                var cross = new IntrRay3Triangle3(ray, new Triangle3d(input.GetTriVertex(hit, 0), input.GetTriVertex(hit, 1), input.GetTriVertex(hit, 2)));
                if (cross.Find() == false)
                    continue;
                double half = 0.5 * cross.RayParameter;
                int ahead = ways_out(input, tree, p + (step + half) * d, d), back = ways_out(input, tree, p + (step + half) * d, -d);
                if (((ahead > 0 && back > 0) || (ahead < 0 && back < 0)) && (result == null || !(result.WindingNumber(p + (step + Math.Min(half, moved)) * d) > 0.5)))
                    return true;
            }
            return false;
        }
        // Does the next surface to one side of p face the other way than the one at p (both lead out, or both in), and is it gone too? Then both sides of a wall are gone, whatever lies around it:
        // beside an open surface neither the winding number nor the directions along the whole line show it
        static bool lost_both_sides(DMesh3 input, DMeshAABBTree3 tree, DMeshAABBTree3 result, int t, Vector3d p, double step, double tolerance)
        {
            Vector3d normal = input.GetTriNormal(t);
            if (!(normal.LengthSquared > 0.5))
                return false;
            for (int side = -1; side <= 1; side += 2) {
                Vector3d d = side * normal;
                var ray = new Ray3d(p + step * d, d, true);
                int hit = tree.FindNearestHitTriangle(ray);
                if (hit == DMesh3.InvalidID || !(side * input.GetTriNormal(hit).Dot(d) < 0))
                    continue;
                var cross = new IntrRay3Triangle3(ray, new Triangle3d(input.GetTriVertex(hit, 0), input.GetTriVertex(hit, 1), input.GetTriVertex(hit, 2)));
                if (cross.Find() == false)
                    continue;
                if (result == null)
                    return true;
                Vector3d q = ray.PointAt(cross.RayParameter);
                int near = result.FindNearestTriangle(q);
                if (near == DMesh3.InvalidID || MeshQueries.TriangleDistance(result.Mesh, near, q).DistanceSquared > tolerance * tolerance)
                    return true;
            }
            return false;
        }
        // of the surfaces that the ray crosses, those that lead out minus those that lead in
        static int ways_out(DMesh3 input, DMeshAABBTree3 tree, Vector3d from, Vector3d d)
        {
            var hits = new List<int>();
            tree.FindAllHitTriangles(new Ray3d(from, d, true), hits);
            int n = 0;
            foreach (int t in hits)
                n += Math.Sign(input.GetTriNormal(t).Dot(d));
            return n;
        }

        // The distance is that of the sample to the nearest point the query returns, not the query's own distance: that one was, until #3898, the square
        // root of a quadratic form of the triangle's corners and the point whose terms cancel for a point on the triangle, so it was wrong by
        // about sqrt(epsilon) times the triangle's size (4.6e-9 on a unit sphere against itself, at any distance from the origin), where the
        // difference of two points near each other is exact to a few units in the last place of the coordinates. Infinity without a result
        static double sample_distance(NearestPointResult[] found, Vector3d[] points, int j)
        {
            if (found != null && found[j].Triangle != DMesh3.InvalidID)
                return (points[j] - found[j].Point).Length;
            return double.PositiveInfinity;
        }

        /// <summary> the samples of (a, b, c) for k subdivisions: the centroids of the k*k equal sub-triangles </summary>
        internal static Vector3d[] SamplePoints(Vector3d a, Vector3d b, Vector3d c, int k)
        {
            var into = new Vector3d[k * k];
            Samples(a, b, c, k, into, 0);
            return into;
        }

        // the centroids of the k*k equal sub-triangles of (a, b, c): k(k+1)/2 pointing like the triangle, k(k-1)/2 pointing the other way
        internal static void Samples(Vector3d a, Vector3d b, Vector3d c, int k, Vector3d[] into, int at)
        {
            Vector3d e1 = b - a, e2 = c - a;
            for (int i = 0; i < k; ++i)
                for (int j = 0; i + j < k; ++j) {
                    into[at++] = a + (e1 * (i + 1.0 / 3) + e2 * (j + 1.0 / 3)) / k;
                    if (i + j < k - 1)
                        into[at++] = a + (e1 * (i + 2.0 / 3) + e2 * (j + 2.0 / 3)) / k;
                }
        }

        // The unit in the last place of x >= 0 (2^(e - 1075) for the exponent field e), the same value as the rounding's own
        // helper (MeshRoundingRepair.ulp, which is private in a file whose mutation shards are split by character
        // position, so it is repeated here instead of being opened up).
        internal static double Ulp(double x)
        {
            if (!(x < double.PositiveInfinity))
                return double.NaN;
            long bits = BitConverter.DoubleToInt64Bits(x);
            int e = (int)((bits >> 52) & 0x7FF);
            return e > 52 ? BitConverter.Int64BitsToDouble((long)(e - 52) << 52)
                : e > 0 ? BitConverter.Int64BitsToDouble(1L << (e - 1)) : double.Epsilon;
        }
    }
}
