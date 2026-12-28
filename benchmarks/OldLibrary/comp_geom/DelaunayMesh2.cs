// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Numerics;
using System.Runtime.CompilerServices;
using System.Threading;

namespace g3
{
    /// <summary>
    /// Delaunay triangulation of a 2D point set over its convex hull, with exact predicates and without Steiner points.
    /// </summary>
    /// <remarks>
    /// <para>Vertex ids are input indices. Exact duplicates are mapped to their first input index and are in no triangle;
    /// signed zeros count as equal. Fewer than three distinct points, or all collinear, give an empty mesh.</para>
    /// <para>Cocircular points (ties of the Delaunay property) are resolved by a rule that depends only on the points
    /// and their indices: each Delaunay cell with more than three vertices is triangulated as a fan from its vertex with
    /// the smallest index. The result is therefore the same for any insertion order, and bit-identical across runs,
    /// threads and power-of-two scalings of the input.</para>
    /// <para>The finished mesh is verified in linear time (orientation, adjacency, local Delaunay property, convex hull);
    /// a defect, which is not expected, gives <see cref="Triangulation2Status.Failed"/> instead of an invalid mesh.</para>
    /// <para>Independent instances, and one instance on different threads, may compute concurrently. Expected time
    /// O(n log n).</para>
    /// </remarks>
    public sealed partial class DelaunayMesh2
    {
        /// <summary> Coordinates with a larger absolute value are rejected: beyond it the exact predicates could overflow. </summary>
        public const double CoordinateLimit = 1e70;

        /// <summary> Default point count from which the non-Build phases run in parallel. </summary>
        internal const int DefaultParallelMinPoints = 16384;

        /// <summary>
        /// Internal thread control for tests and benchmarks: 0 = default (<see cref="gParallel.ForRange(int, Action{int})"/>
        /// when n &gt;= <see cref="ParallelMinPoints"/> and ProcessorCount &gt; 1), 1 = serial, &gt; 1 = fixed
        /// <see cref="WorkerTeam"/> of at most this many threads. Ignored when <see cref="gParallel.SerialOnThisThread"/> is set.
        /// </summary>
        internal int MaxThreads;

        /// <summary> Internal threshold override for tests (defaults to <see cref="DefaultParallelMinPoints"/>). </summary>
        internal int ParallelMinPoints = DefaultParallelMinPoints;

        /// <summary> Internal block count override for tests (0 = automatic). </summary>
        internal int ForceBlocksForTests;

        /// <summary> Diagnostic for tests: whether the last <see cref="Compute"/> call on this thread took the parallel non-Build phases. </summary>
        [ThreadStatic] internal static bool LastComputeUsedParallelPhasesOnThisThread;

        /// <summary> Triangulates the points. </summary>
        /// <param name="points">The input points; index i is the identity of point i.</param>
        /// <param name="cancellationToken">Checked during the insertion; cancelling throws and leaves no state behind.</param>
        /// <returns>A mesh on Success or Empty; no mesh on Failed.</returns>
        /// <exception cref="ArgumentNullException">The input is null.</exception>
        /// <exception cref="ArgumentException">A coordinate is NaN, infinite, or larger than <see cref="CoordinateLimit"/> in absolute value.</exception>
        /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
        [MethodImpl(JitHints.Optimize)]
        public Triangulation2Result Compute(IReadOnlyList<Vector2d> points, CancellationToken cancellationToken = default(CancellationToken))
        {
            LastComputeUsedParallelPhasesOnThisThread = false;
            LastComputeUsedDivideAndConquerOnThisThread = false;
            LastDivideAndConquerSeamFallbackCountOnThisThread = 0;
            LastDivideAndConquerDegenerateFallbackCountOnThisThread = 0;
            if (points == null) throw new ArgumentNullException(nameof(points));
            int n = points.Count;
            int minPts = Math.Max(2, ParallelMinPoints);
            bool par = MaxThreads != 1 && (gParallel.SerialOnThisThread || Environment.ProcessorCount > 1 || MaxThreads > 1);
            if (DivideAndConquer) {
                int dcMinPts = divideAndConquerOverride == true ? minPts : DefaultParallelMinPoints;
                int leafCount = LeafCountFor(n, dcMinPts);
                if (leafCount > 1) {
                    LastComputeUsedParallelPhasesOnThisThread = par;
                    if (par) {
                        using (var runner = new DelaunayKernel2.ParallelRunner(MaxThreads, ForceBlocksForTests))
                            return ComputeDivideAndConquer(points, leafCount, runner, cancellationToken);
                    }
                    return ComputeDivideAndConquer(points, leafCount, null, cancellationToken);
                }
            }
            bool useParallel = n >= minPts && par;
            LastComputeUsedParallelPhasesOnThisThread = useParallel;
            if (!useParallel) return ComputeSerial(points, cancellationToken);

            using (var runner = new DelaunayKernel2.ParallelRunner(MaxThreads, ForceBlocksForTests)) {
                var vertices = CopyAndValidateParallel(points, runner);
                cancellationToken.ThrowIfCancellationRequested();
                var order = DelaunayKernel2.InsertionOrderParallel(vertices, runner);
                PermuteParallel(vertices, order, runner, out var pts, out var vertexInit, out var repInit);
                var kernel = new DelaunayKernel2(pts, order, vertexInit, repInit);
                bool area;
                try {
                    area = kernel.Build(cancellationToken);
                } catch (InvalidOperationException e) {
                    return Publish(kernel, vertices, false, e.Message, runner);
                }
                return Publish(kernel, vertices, area, null, runner);
            }
        }

        [MethodImpl(JitHints.Optimize)]
        static Triangulation2Result ComputeSerial(IReadOnlyList<Vector2d> points, CancellationToken cancellationToken)
        {
            int n = points.Count;
            var vertices = CopyAndValidateSerial(points);
            cancellationToken.ThrowIfCancellationRequested();
            var order = DelaunayKernel2.InsertionOrder(vertices);
            var pts = new Vector2d[n];
            for (int r = 0; r < n; ++r) pts[r] = vertices[order[r]];
            var kernel = new DelaunayKernel2(pts, order);
            bool area;
            try {
                area = kernel.Build(cancellationToken);
            } catch (InvalidOperationException e) {
                return Publish(kernel, vertices, false, e.Message, null);
            }
            return Publish(kernel, vertices, area, null, null);
        }

        [MethodImpl(JitHints.Optimize)]
        internal static Vector2d[] CopyAndValidateSerial(IReadOnlyList<Vector2d> points)
        {
            int n = points.Count;
            var vertices = new Vector2d[n];
            if (points is Vector2d[] arr) {
                for (int i = 0; i < n; ++i) {
                    var p = arr[i];
                    double px = p.x, py = p.y;
                    if (!(Math.Abs(px) <= CoordinateLimit) || !(Math.Abs(py) <= CoordinateLimit))
                        CheckCoordinate(px, py, "points[" + i + "]");
                    // +0 for -0, so that equal points have equal bits
                    if (px == 0) px = 0.0;
                    if (py == 0) py = 0.0;
                    vertices[i] = new Vector2d(px, py);
                }
            } else {
                for (int i = 0; i < n; ++i) {
                    var p = points[i];
                    double px = p.x, py = p.y;
                    if (!(Math.Abs(px) <= CoordinateLimit) || !(Math.Abs(py) <= CoordinateLimit))
                        CheckCoordinate(px, py, "points[" + i + "]");
                    // +0 for -0, so that equal points have equal bits
                    if (px == 0) px = 0.0;
                    if (py == 0) py = 0.0;
                    vertices[i] = new Vector2d(px, py);
                }
            }
            return vertices;
        }

        [MethodImpl(JitHints.Optimize)]
        internal static Vector2d[] CopyAndValidateParallel(IReadOnlyList<Vector2d> points, DelaunayKernel2.ParallelRunner runner)
        {
            // Only parallelize reads over known thread-safe random-access collections (Vector2d[] and List<Vector2d>).
            var arr = points as Vector2d[];
            var list = arr == null ? points as List<Vector2d> : null;
            if (arr == null && list == null) return CopyAndValidateSerial(points);

            int n = points.Count;
            var vertices = new Vector2d[n];
            int blocks = runner.Blocks(n, 4096);
            var firstBad = new int[blocks];
            var firstBadCoord = new Vector2d[blocks];
            for (int b = 0; b < blocks; ++b) firstBad[b] = int.MaxValue;

            if (arr != null) {
                runner.For(blocks, b => {
                    DelaunayKernel2.ParallelRunner.BlockRange(b, blocks, n, out int lo, out int hi);
                    for (int i = lo; i < hi; ++i) {
                        var p = arr[i];
                        double px = p.x, py = p.y;
                        if (!(Math.Abs(px) <= CoordinateLimit) || !(Math.Abs(py) <= CoordinateLimit)) {
                            firstBad[b] = i;
                            firstBadCoord[b] = new Vector2d(px, py);
                            return;
                        }
                        if (px == 0) px = 0.0;
                        if (py == 0) py = 0.0;
                        vertices[i] = new Vector2d(px, py);
                    }
                });
            } else {
                runner.For(blocks, b => {
                    DelaunayKernel2.ParallelRunner.BlockRange(b, blocks, n, out int lo, out int hi);
                    for (int i = lo; i < hi; ++i) {
                        var p = list[i];
                        double px = p.x, py = p.y;
                        if (!(Math.Abs(px) <= CoordinateLimit) || !(Math.Abs(py) <= CoordinateLimit)) {
                            firstBad[b] = i;
                            firstBadCoord[b] = new Vector2d(px, py);
                            return;
                        }
                        if (px == 0) px = 0.0;
                        if (py == 0) py = 0.0;
                        vertices[i] = new Vector2d(px, py);
                    }
                });
            }

            for (int b = 0; b < blocks; ++b) {
                int bad = firstBad[b];
                if (bad < int.MaxValue) {
                    var p = firstBadCoord[b];
                    CheckCoordinate(p.x, p.y, "points[" + bad + "]");
                    throw new InvalidOperationException("points[" + bad + "] failed coordinate validation.");
                }
            }
            return vertices;
        }

        [MethodImpl(JitHints.Optimize)]
        internal static void PermuteParallel(Vector2d[] vertices, int[] order, DelaunayKernel2.ParallelRunner runner,
            out Vector2d[] pts, out int[] vertexInit, out int[] repInit)
        {
            int n = vertices.Length;
            var pOut = new Vector2d[n];
            var vOut = new int[n];
            var rOut = new int[n];
            int blocks = runner.Blocks(n, 4096);
            runner.For(blocks, b => {
                DelaunayKernel2.ParallelRunner.BlockRange(b, blocks, n, out int lo, out int hi);
                for (int r = lo; r < hi; ++r) {
                    int idx = order[r];
                    pOut[r] = vertices[idx];
                    vOut[r] = -1;
                    rOut[r] = idx;
                }
            });
            pts = pOut; vertexInit = vOut; repInit = rOut;
        }

        /// <summary>
        /// Verifies and canonicalizes the built kernel and publishes the result: Failed with the coordinate of the defect, Empty
        /// without area, Success otherwise. (Separate from Compute so that a test can hand it a corrupted kernel.)
        /// </summary>
        internal static Triangulation2Result Publish(DelaunayKernel2 kernel, Vector2d[] vertices, bool area, string failure)
            => Publish(kernel, vertices, area, failure, null);

        internal static Triangulation2Result Publish(DelaunayKernel2 kernel, Vector2d[] vertices, bool area, string failure, DelaunayKernel2.ParallelRunner runner)
        {
            int n = vertices.Length;
            var order = kernel.Input;
            if (failure == null && area) {
                int ties = runner != null ? kernel.CanonicalizeTies(runner, out failure) : kernel.CanonicalizeTies(out failure);
                if (ties < 0) area = false;
            }
            if (failure != null) {
                int v = kernel.FailureVertex;
                return new Triangulation2Result(Triangulation2Status.Failed, Triangulation2FailureKind.InvalidTopology, null,
                    v >= 0 && v < n ? vertices[order[v]] : (Vector2d?)null, failure);
            }
            var mapping = new int[n];
            if (!area) {
                // no triangle: duplicates are still mapped to their first index
                var first = new Dictionary<Vector2d, int>();
                for (int i = 0; i < n; ++i) {
                    if (!first.TryGetValue(vertices[i], out int f)) first.Add(vertices[i], f = i);
                    mapping[i] = f;
                }
                var empty = new TriangulationMesh2(vertices, mapping, new Index3i[0], new Index3i[0]);
                return new Triangulation2Result(Triangulation2Status.Empty, Triangulation2FailureKind.None, empty);
            }
            Index3i[] triangles, neighbours;
            if (runner != null) {
                ExtractParallel(kernel, mapping, runner, out triangles, out neighbours);
            } else {
                for (int r = 0; r < n; ++r) mapping[order[r]] = kernel.Representative[kernel.Vertex[r]];
                Extract(kernel, out triangles, out neighbours);
            }
            var mesh = new TriangulationMesh2(vertices, mapping, triangles, neighbours);
            return new Triangulation2Result(Triangulation2Status.Success, Triangulation2FailureKind.None, mesh);
        }

        internal static void CheckCoordinate(double x, double y, string name)
        {
            if (double.IsNaN(x) || double.IsInfinity(x) || Math.Abs(x) > CoordinateLimit)
                throw new ArgumentException(name + " has an invalid x coordinate (" + x.ToString("R", System.Globalization.CultureInfo.InvariantCulture) + "): it must be finite and at most 1e70 in absolute value.");
            if (double.IsNaN(y) || double.IsInfinity(y) || Math.Abs(y) > CoordinateLimit)
                throw new ArgumentException(name + " has an invalid y coordinate (" + y.ToString("R", System.Globalization.CultureInfo.InvariantCulture) + "): it must be finite and at most 1e70 in absolute value.");
        }

        /// <summary>
        /// The real triangles, in the kernel's (deterministic) order, with representative vertex ids, each rotated to start at
        /// its smallest id; neighbours across the edge opposite each vertex.
        /// </summary>
        [MethodImpl(JitHints.Optimize)]
        internal static void Extract(DelaunayKernel2 k, out Index3i[] triangles, out Index3i[] neighbours)
        {
            int slots = k.TriangleSlots;
            var rep = k.Representative;
            var V = k.V; var H = k.H;
            int inf = k.Infinite;
            var id = new int[slots];
            var rotation = new byte[slots];
            int count = 0;
            for (int s = 0, b0 = 0; s < slots; ++s, b0 += 3) {
                int a = V[b0], b = V[b0 + 1], c = V[b0 + 2];
                if (a == inf || b == inf || c == inf) { id[s] = -1; continue; }
                a = rep[a]; b = rep[b]; c = rep[c];
                rotation[s] = (byte)(a < b && a < c ? 0 : b < c ? 1 : 2);
                id[s] = count++;
            }
            triangles = new Index3i[count];
            neighbours = new Index3i[count];
            for (int s = 0, b0 = 0; s < slots; ++s, b0 += 3) {
                int i = id[s];
                if (i < 0) continue;
                int r = rotation[s], e0, e1, e2;
                if (r == 0) { e0 = b0; e1 = b0 + 1; e2 = b0 + 2; }
                else if (r == 1) { e0 = b0 + 1; e1 = b0 + 2; e2 = b0; }
                else { e0 = b0 + 2; e1 = b0; e2 = b0 + 1; }
                triangles[i] = new Index3i(rep[V[e0]], rep[V[e1]], rep[V[e2]]);
                // the edge opposite output vertex j starts at output vertex j + 1
                neighbours[i] = new Index3i(id[H[e1] / 3], id[H[e2] / 3], id[H[e0] / 3]);
            }
        }

        /// <summary>
        /// Parallel <see cref="Extract"/> + <c>InputToVertex</c> mapping: two disjoint block passes separated by an
        /// exact integer prefix sum over block counts, producing slot-for-slot identical triangles and neighbours.
        /// </summary>
        [MethodImpl(JitHints.Optimize)]
        internal static void ExtractParallel(DelaunayKernel2 k, int[] mapping, DelaunayKernel2.ParallelRunner runner,
            out Index3i[] triangles, out Index3i[] neighbours)
        {
            int n = mapping.Length;
            var order = k.Input;
            var rep = k.Representative;
            var ver = k.Vertex;
            int nBlocks = runner.Blocks(n, 4096);
            runner.For(nBlocks, b => {
                DelaunayKernel2.ParallelRunner.BlockRange(b, nBlocks, n, out int lo, out int hi);
                for (int r = lo; r < hi; ++r) mapping[order[r]] = rep[ver[r]];
            });

            int slots = k.TriangleSlots;
            if (slots == 0) {
                triangles = new Index3i[0];
                neighbours = new Index3i[0];
                return;
            }
            var V = k.V; var H = k.H;
            int inf = k.Infinite;
            var id = new int[slots];
            var rotation = new byte[slots];
            int blocks = runner.Blocks(slots, 4096);
            var blockCount = new int[blocks];

            // Pass 1: per-block real triangle count, local id, and smallest-vertex rotation.
            runner.For(blocks, b => {
                DelaunayKernel2.ParallelRunner.BlockRange(b, blocks, slots, out int lo, out int hi);
                int local = 0;
                for (int s = lo, b0 = 3 * lo; s < hi; ++s, b0 += 3) {
                    int a = V[b0], bb = V[b0 + 1], c = V[b0 + 2];
                    if (a == inf || bb == inf || c == inf) { id[s] = -1; continue; }
                    a = rep[a]; bb = rep[bb]; c = rep[c];
                    rotation[s] = (byte)(a < bb && a < c ? 0 : bb < c ? 1 : 2);
                    id[s] = local++;
                }
                blockCount[b] = local;
            });

            // Serial prefix sum over block counts -> exact global output offsets.
            var blockStart = new int[blocks];
            int count = 0;
            for (int b = 0; b < blocks; ++b) {
                blockStart[b] = count;
                count += blockCount[b];
            }

            // Pass 1.5: add blockStart[b] so id[s] holds final global output indices before Pass 2 reads neighbours.
            if (blocks > 1) {
                runner.For(blocks, b => {
                    int off = blockStart[b];
                    if (off == 0) return;
                    DelaunayKernel2.ParallelRunner.BlockRange(b, blocks, slots, out int lo, out int hi);
                    for (int s = lo; s < hi; ++s) {
                        int cur = id[s];
                        if (cur >= 0) id[s] = cur + off;
                    }
                });
            }

            var tris = new Index3i[count];
            var nbs = new Index3i[count];

            // Pass 2: parallel scatter into disjoint [blockStart[b], blockStart[b] + blockCount[b]) slices.
            runner.For(blocks, b => {
                DelaunayKernel2.ParallelRunner.BlockRange(b, blocks, slots, out int lo, out int hi);
                for (int s = lo, b0 = 3 * lo; s < hi; ++s, b0 += 3) {
                    int i = id[s];
                    if (i < 0) continue;
                    int r = rotation[s], e0, e1, e2;
                    if (r == 0) { e0 = b0; e1 = b0 + 1; e2 = b0 + 2; }
                    else if (r == 1) { e0 = b0 + 1; e1 = b0 + 2; e2 = b0; }
                    else { e0 = b0 + 2; e1 = b0; e2 = b0 + 1; }
                    tris[i] = new Index3i(rep[V[e0]], rep[V[e1]], rep[V[e2]]);
                    nbs[i] = new Index3i(id[(int)((uint)H[e1] / 3u)], id[(int)((uint)H[e2] / 3u)], id[(int)((uint)H[e0] / 3u)]);
                }
            });

            triangles = tris;
            neighbours = nbs;
        }

        /// <summary>
        /// Exact sign of Orient2d(u, w, (a + b + c) / 3), evaluated without dividing by 3 via 3 * Orient2d(u, w, G) =
        /// (w - u) x ((a - u) + (b - u) + (c - u)). Uses a conservative normal-range double filter with exact BigInteger fallback,
        /// so thin, huge, subnormal, and mixed-scale triangles always match the exact rational centroid.
        /// </summary>
        internal static int OrientCentroid2d(Vector2d u, Vector2d w, Vector2d a, Vector2d b, Vector2d c)
        {
            double dx = w.x - u.x, dy = w.y - u.y;
            double ax = a.x - u.x, ay = a.y - u.y;
            double bx = b.x - u.x, by = b.y - u.y;
            double cx = c.x - u.x, cy = c.y - u.y;
            double adx = Math.Abs(dx), ady = Math.Abs(dy);
            double sumAbsX = Math.Abs(ax) + Math.Abs(bx) + Math.Abs(cx);
            double sumAbsY = Math.Abs(ay) + Math.Abs(by) + Math.Abs(cy);
            if (adx < 1e140 && ady < 1e140 && sumAbsX < 1e140 && sumAbsY < 1e140) {
                double sx = ax + bx + cx, sy = ay + by + cy;
                double det = dx * sy - dy * sx;
                double errScale = adx * sumAbsY + ady * sumAbsX;
                if (Math.Abs(det) > errScale * 1e-13 && Math.Abs(det) > 1e-280)
                    return det > 0 ? 1 : -1;
            }
            return OrientCentroid2dExact(u, w, a, b, c);
        }

        static int OrientCentroid2dExact(Vector2d u, Vector2d w, Vector2d a, Vector2d b, Vector2d c)
        {
            double[] vals = { u.x, u.y, w.x, w.y, a.x, a.y, b.x, b.y, c.x, c.y };
            var mant = new BigInteger[10];
            var exp = new int[10];
            int emin = int.MaxValue;
            for (int i = 0; i < 10; ++i) {
                ExactPoint3.Decompose(vals[i], out mant[i], out exp[i]);
                if (!mant[i].IsZero && exp[i] < emin) emin = exp[i];
            }
            if (emin == int.MaxValue) return 0;
            var q = new BigInteger[10];
            for (int i = 0; i < 10; ++i) q[i] = mant[i].IsZero ? BigInteger.Zero : mant[i] << (exp[i] - emin);
            BigInteger ux = q[0], uy = q[1], wx = q[2], wy = q[3];
            BigInteger sx = (q[4] - ux) + (q[6] - ux) + (q[8] - ux);
            BigInteger sy = (q[5] - uy) + (q[7] - uy) + (q[9] - uy);
            return ((wx - ux) * sy - (wy - uy) * sx).Sign;
        }

        /// <summary> Exact check whether (a + b + c) / 3 == v. </summary>
        internal static bool CentroidEqualsVertex(Vector2d v, Vector2d a, Vector2d b, Vector2d c)
        {
            double ax = a.x - v.x, bx = b.x - v.x, cx = c.x - v.x;
            double ay = a.y - v.y, by = b.y - v.y, cy = c.y - v.y;
            double sx = Math.Abs(ax) + Math.Abs(bx) + Math.Abs(cx);
            double sy = Math.Abs(ay) + Math.Abs(by) + Math.Abs(cy);
            if (sx < 1e140 && sy < 1e140) {
                if (Math.Abs(ax + bx + cx) > sx * 1e-12 + 1e-280) return false;
                if (Math.Abs(ay + by + cy) > sy * 1e-12 + 1e-280) return false;
            }
            return Sum3EqualsZeroExact(v.x, a.x, b.x, c.x) && Sum3EqualsZeroExact(v.y, a.y, b.y, c.y);
        }

        static bool Sum3EqualsZeroExact(double v, double a, double b, double c)
        {
            double[] vals = { v, a, b, c };
            var mant = new BigInteger[4];
            var exp = new int[4];
            int emin = int.MaxValue;
            for (int i = 0; i < 4; ++i) {
                ExactPoint3.Decompose(vals[i], out mant[i], out exp[i]);
                if (!mant[i].IsZero && exp[i] < emin) emin = exp[i];
            }
            if (emin == int.MaxValue) return true;
            BigInteger qv = mant[0].IsZero ? BigInteger.Zero : mant[0] << (exp[0] - emin);
            BigInteger qa = mant[1].IsZero ? BigInteger.Zero : mant[1] << (exp[1] - emin);
            BigInteger qb = mant[2].IsZero ? BigInteger.Zero : mant[2] << (exp[2] - emin);
            BigInteger qc = mant[3].IsZero ? BigInteger.Zero : mant[3] << (exp[3] - emin);
            return ((qa - qv) + (qb - qv) + (qc - qv)).IsZero;
        }
    }
}
