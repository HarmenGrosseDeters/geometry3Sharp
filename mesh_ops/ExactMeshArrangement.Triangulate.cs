// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Numerics;
using System.Runtime.CompilerServices;

// Exact arrangement: inserting the points and segments of each input triangle and triangulating it
namespace g3
{
    internal partial class ExactMeshArrangement
    {
        // per-worker reusable scratch for prepare_triangle / prepare_touched (one instance per parallel worker)
        readonly struct SegmentKey
        {
            public readonly int Lo, Hi;
            public readonly Segment Seg;
            public SegmentKey(int lo, int hi, Segment seg) { Lo = lo; Hi = hi; Seg = seg; }
        }

        sealed class SegmentKeyComparer : IComparer<SegmentKey>
        {
            readonly ExactMeshArrangement arr;
            public SegmentKeyComparer(ExactMeshArrangement arr) { this.arr = arr; }
            [MethodImpl(JitHints.Optimize)]
            public int Compare(SegmentKey x, SegmentKey y)
            {
                int c = arr.ComparePoints(x.Lo, y.Lo);
                if (c == 0) c = arr.ComparePoints(x.Hi, y.Hi);
                return (c != 0) ? c : x.Seg.Line.CompareTo(y.Seg.Line);
            }
        }

        sealed class PrepareScratch
        {
            public readonly BoxGrid2 Grid = new BoxGrid2();
            public readonly HashSet<long> Seen = new HashSet<long>(EdgeKeyComparer.Instance);
            public readonly List<SegmentKey> SegKeys = new List<SegmentKey>(32);
            public readonly SegmentKeyComparer SegComparer;
            public readonly KeyCache Cache;
            public PrepareScratch(ExactMeshArrangement arr, int keyCacheSize = 0)
            {
                SegComparer = new SegmentKeyComparer(arr);
                Cache = keyCacheSize > 0 ? new KeyCache(keyCacheSize) : null;
            }
            public void ResetForNext()
            {
                Seen.Clear();
                SegKeys.Clear();
            }
        }

        sealed class PointOrderComparer : IComparer<int>
        {
            readonly ExactMeshArrangement arr;
            public PointOrderComparer(ExactMeshArrangement arr) { this.arr = arr; }
            [MethodImpl(JitHints.Optimize)]
            public int Compare(int a, int b) { return arr.ComparePoints(a, b); }
        }

        // per-worker reusable scratch for triangulate / triangulate_touched (one instance per parallel worker)
        sealed class TriangulateScratch
        {
            readonly ExactMeshArrangement arr;
            public readonly LocalPoints Local;
            public readonly ExactTriangulation2 Tri = new ExactTriangulation2();
            public readonly BoxGrid2 Grid = new BoxGrid2();
            public readonly List<int> Candidates = new List<int>(32);
            public readonly List<int> On = new List<int>(16);
            public readonly PointOrderComparer PointOrder;
            public readonly Func<int, int, int, int> OrientDel;
            public readonly Func<int, int, int, int, int> InCircleDel;
            InputTriangle curT;

            public TriangulateScratch(ExactMeshArrangement arr)
            {
                this.arr = arr;
                Local = arr.LocalFilters ? new LocalPoints(arr) : null;
                PointOrder = new PointOrderComparer(arr);
                OrientDel = (a, b, c) => this.arr.Orient(curT, a, b, c, Local);
                InCircleDel = (a, b, c, d) => this.arr.InCircle(curT, a, b, c, d, Local);
            }

            public void BeginTriangle(InputTriangle t)
            {
                curT = t;
                if (Local != null)
                    Local.Reset(t);
                Tri.Reset(t.Corners[0], t.Corners[1], t.Corners[2], OrientDel, InCircleDel);
            }
        }

        // points where the segments of t cross (only happens with three or more meshes, or self-intersections)
        [MethodImpl(JitHints.Optimize)]
        void prepare_triangle(int ti, PrepareScratch scratch)
        {
            if (PostCulled != null && PostCulled[ti])
                return;
            InputTriangle t = Triangles[ti];
            // (the coplanar triangles that it meets only at shared vertices or edges are added by the pair loop, in the order the
            // loop ran, without a point or a segment: ascending before the early return, as prepare_touched makes it for the others;
            // the list of an untouched triangle is the shared empty one: only a list of two or more is sorted)
            if (t.Coplanar.Count > 1) t.Coplanar.Sort();
            if (t.Degenerate || (t.Segments.Count == 0 && t.Points.Count == 0))
                return;
            prepare_touched(ti, t, scratch);
        }

        // (kept out of prepare_triangle so the hot untouched-triangle fast path stays small)
        [MethodImpl(JitHints.Optimize)]
        void prepare_touched(int ti, InputTriangle t, PrepareScratch scratch)
        {
            scratch.ResetForNext();
            // coincident points of different constructions are merged
            var points = new HashSet<int>();
            foreach (int p in t.Points)
                points.Add(Canonical(p));
            t.Points = points;
            // (#1630, RegionClipping: the clips of flat edges of embedded regions become ghosts: no constraint, but their crossings with the constraints stay vertices,
            // and so do their ends on a constraint or on a side that is not flat; a function of the constraint segments and the sides, the same in every triangle that has them)
            List<Segment> ghosts = null;
            if (regionClipped != null) {
                var reals = new List<Segment>();
                for (int k = 0; k < t.Segments.Count; ++k) {
                    Segment s = t.Segments[k];
                    if (is_ghost_segment(s))
                        (ghosts ?? (ghosts = new List<Segment>())).Add(new Segment(Canonical(s.P), Canonical(s.Q), s.Line));
                    else
                        reals.Add(s);
                }
                // (the order of the ghosts, which follows the pair loop, changes nothing: ghost_points only adds points to a set that touched_points sorts; not sorted, sorting
                // them was 600 ms of the 1.7 s of the ring 481 series)
                if (ghosts != null)
                    t.Segments = reals;
            }
            for (int k = 0; k < t.Segments.Count; ++k) {
                Segment s = t.Segments[k];
                t.Segments[k] = new Segment(Canonical(s.P), Canonical(s.Q), s.Line);
            }
            // unique segments
            // deterministic order (the pairs were intersected in parallel)
            // (only lists with elements: Sort also changes the version of an empty list, and the empty ones are
            // shared by all untouched triangles, which other threads enumerate)
            int segCount = t.Segments.Count;
            if (segCount > 1) {
                List<SegmentKey> segKeys = scratch.SegKeys;
                for (int k = 0; k < segCount; ++k) {
                    Segment s = t.Segments[k];
                    int xa = (ComparePoints(s.P, s.Q) <= 0) ? s.P : s.Q;
                    int xb = (xa == s.P) ? s.Q : s.P;
                    segKeys.Add(new SegmentKey(xa, xb, s));
                }
                segKeys.Sort(scratch.SegComparer);
                for (int k = 0; k < segCount; ++k)
                    t.Segments[k] = segKeys[k].Seg;
            }
            if (t.Coplanar.Count > 1) t.Coplanar.Sort();
            var unique = new List<Segment>();
            HashSet<long> seen = scratch.Seen;
            // (#1630: the lines of the segments that are dropped as duplicates, for the edge planes of the output edges)
            Dictionary<long, List<int>> aliases = (RecordEdgeLines && t.Coplanar.Count >= EdgeLinesMinCoplanar) ? new Dictionary<long, List<int>>(EdgeKeyComparer.Instance) : null;
            foreach (Segment s in t.Segments) {
                if (s.P == s.Q) { t.Points.Add(s.P); continue; }
                long key = EdgeKey(s.P, s.Q);
                if (seen.Add(key))
                    unique.Add(s);
                else if (aliases != null) {
                    List<int> l;
                    if (aliases.TryGetValue(key, out l) == false) aliases[key] = l = new List<int>();
                    l.Add(s.Line);
                }
            }
            t.Aliases = aliases;
            t.Segments = unique;
            foreach (Segment s in unique) {
                t.Points.Add(s.P);
                t.Points.Add(s.Q);
            }
            // pairs of segments whose boxes overlap (a grid of the boxes: a triangle can have thousands of segments)
            BoxGrid2 grid = scratch.Grid;
            grid.Reset(this, t, unique.Count);
            for (int k = 0; k < unique.Count; ++k) {
                Segment s = unique[k];
                grid.Add(s.P, s.Q);
            }
            grid.ForEachCrossing(t, ti, unique, scratch.Cache);
            if (ghosts != null)
                foreach (Segment g in ghosts)
                    ghost_points(t, ti, g, grid, unique, scratch.Cache);
            System.Threading.Interlocked.Add(ref CandidateTests, grid.Examined);
            for (int k = 0; k < 3; ++k)
                t.Points.Remove(t.Corners[k]);
        }

        [MethodImpl(JitHints.Optimize)]
        void test_segment_crossing(InputTriangle t, int ti, List<Segment> unique, int i, int j, KeyCache cache = null)
        {
            Segment a = unique[i], b = unique[j];
            if (a.P == b.P || a.P == b.Q || a.Q == b.P || a.Q == b.Q)
                return;
            int o1 = Orient(t, a.P, a.Q, b.P), o2 = Orient(t, a.P, a.Q, b.Q);
            if (o1 * o2 >= 0) return;
            int o3 = Orient(t, b.P, b.Q, a.P), o4 = Orient(t, b.P, b.Q, a.Q);
            if (o3 * o4 >= 0) return;
            t.Points.Add(PlanesPointImplicit(4 * ti, a.Line, b.Line, cache));
            System.Threading.Interlocked.Increment(ref SegmentCrossings);
        }


        [MethodImpl(JitHints.Optimize)]
        void triangulate(int ti, TriangulateScratch scratch, out List<OutputTriangle> output, out List<long> constraints)
        {
            output = null;
            constraints = null;
            if (PostCulled != null && PostCulled[ti])
                return;
            InputTriangle t = Triangles[ti];
            // (untouched triangles are output as they are, by the caller)
            if (t.Degenerate || (t.Points.Count == 0 && t.Segments.Count == 0))
                return;
            triangulate_touched(ti, t, scratch, out output, out constraints);
        }

        /// <summary>
        /// Uniform grid over the projection of a triangle, of the boxes of items (segments p-q or points p = q):
        /// each box contains the exact item (approximations widened by their error bounds), so items whose exact
        /// points meet have overlapping boxes. About one cell per item; fewer cells where the boxes are large (long
        /// oblique segments cover many cells), so that the cells hold at most a few times as many entries as there
        /// are items; a single cell for few items.
        /// </summary>
        sealed class BoxGrid2
        {
            ExactMeshArrangement arr;
            int i, j, n0;
            Box2 bounds;
            int n;
            double cx, cy;
            readonly List<Box2> boxes = new List<Box2>(16);
            bool built;
            // flat CSR storage for multi-cell grids (n > 1); unused when n == 1
            int[] cellCount;
            int[] cellStart;
            int[] cellItems;
            int[] itemRange;
            // an axis-aligned box in the projection: min x, min y, max x, max y (as the elements 0-3 of the arrays before)
            struct Box2
            {
                public double X0, Y0, X1, Y1;
                public double this[int k]
                {
                    [MethodImpl(MethodImplOptions.AggressiveInlining)]
                    readonly get { return k == 0 ? X0 : k == 1 ? Y0 : k == 2 ? X1 : Y1; }
                    [MethodImpl(MethodImplOptions.AggressiveInlining)]
                    set { if (k == 0) X0 = value; else if (k == 1) Y0 = value; else if (k == 2) X1 = value; else Y1 = value; }
                }
            }
            /// <summary> pairs of items (or of the query and an item) whose boxes were compared </summary>
            public long Examined;

            public BoxGrid2() { }

            [MethodImpl(JitHints.Optimize)]
            public BoxGrid2(ExactMeshArrangement arr, InputTriangle t, int count)
            {
                Reset(arr, t, count);
            }

            [MethodImpl(JitHints.Optimize)]
            public void Reset(ExactMeshArrangement arr, InputTriangle t, int count)
            {
                this.arr = arr;
                i = (t.Axis + 1) % 3; j = (t.Axis + 2) % 3;
                Box2 b = box(t.Corners[0], t.Corners[0]);
                for (int k = 0; k < 3; ++k) {
                    int c = t.Corners[k];
                    Box2 cb = box(c, c);
                    b[0] = MathUtil.MinExact(b[0], cb[0]); b[1] = MathUtil.MinExact(b[1], cb[1]); b[2] = MathUtil.MaxExact(b[2], cb[2]); b[3] = MathUtil.MaxExact(b[3], cb[3]);
                }
                bounds = b;
                n0 = (count < 16) ? 1 : Math.Min(1024, (int)Math.Ceiling(Math.Sqrt(count)));
                built = false;
                n = 1;
                Examined = 0;
                boxes.Clear();
            }

            [MethodImpl(JitHints.Optimize)]
            void set_size(int size)
            {
                n = size;
                cx = (bounds[2] - bounds[0]) / n; cy = (bounds[3] - bounds[1]) / n;
                if (!(cx > 0 && cy > 0 && cx < double.MaxValue && cy < double.MaxValue))
                    n = 1;
            }

            // the cells, after all items are added: the grid is made coarser while the boxes would have more than
            // 8 entries per item (64 at least)
            [MethodImpl(JitHints.Optimize)]
            void build()
            {
                if (built)
                    return;
                built = true;
                int m = boxes.Count;
                if (n0 <= 1 || m == 0) {
                    n = 1;
                    return;
                }
                long limit = 8L * m + 64;
                for (set_size(n0); n > 1; set_size(n / 2)) {
                    long entries = 0;
                    for (int k = 0; k < m; ++k) {
                        int ix0, iy0, ix1, iy1;
                        range(boxes[k], out ix0, out iy0, out ix1, out iy1);
                        entries += (long)(ix1 - ix0 + 1) * (iy1 - iy0 + 1);
                    }
                    if (entries <= limit)
                        break;
                }
                if (n == 1)
                    return;
                int nCells = n * n;
                if (cellCount == null || cellCount.Length < nCells) {
                    cellCount = new int[nCells];
                    cellStart = new int[nCells + 1];
                } else {
                    Array.Clear(cellCount, 0, nCells);
                }
                int rNeed = m * 4;
                if (itemRange == null || itemRange.Length < rNeed)
                    itemRange = new int[rNeed];
                int total = 0;
                for (int k = 0; k < m; ++k) {
                    int ix0, iy0, ix1, iy1;
                    range(boxes[k], out ix0, out iy0, out ix1, out iy1);
                    int rBase = 4 * k;
                    itemRange[rBase] = ix0; itemRange[rBase + 1] = iy0; itemRange[rBase + 2] = ix1; itemRange[rBase + 3] = iy1;
                    for (int x = ix0; x <= ix1; ++x) {
                        int row = x * n;
                        for (int y = iy0; y <= iy1; ++y) {
                            cellCount[row + y]++;
                            total++;
                        }
                    }
                }
                int sum = 0;
                for (int c = 0; c < nCells; ++c) {
                    cellStart[c] = sum;
                    int cnt = cellCount[c];
                    cellCount[c] = sum;
                    sum += cnt;
                }
                cellStart[nCells] = sum;
                if (cellItems == null || cellItems.Length < total)
                    cellItems = new int[total];
                for (int k = 0; k < m; ++k) {
                    int rBase = 4 * k;
                    int ix0 = itemRange[rBase], iy0 = itemRange[rBase + 1], ix1 = itemRange[rBase + 2], iy1 = itemRange[rBase + 3];
                    for (int x = ix0; x <= ix1; ++x) {
                        int row = x * n;
                        for (int y = iy0; y <= iy1; ++y)
                            cellItems[cellCount[row + y]++] = k;
                    }
                }
            }

            // the box of the segment p-q: min x, min y, max x, max y
            [MethodImpl(JitHints.Optimize)]
            Box2 box(int p, int q)
            {
                Vector3d a = arr.approx[p], c = arr.approx[q];
                double e = MathUtil.MaxExact(arr.approxErr[p], arr.approxErr[q]);
                var r = new Box2 { X0 = MathUtil.MinExact(a[i], c[i]), Y0 = MathUtil.MinExact(a[j], c[j]), X1 = MathUtil.MaxExact(a[i], c[i]), Y1 = MathUtil.MaxExact(a[j], c[j]) };
                for (int k = 0; k < 4; ++k) {
                    // widened by the error bound and the rounding of this sum
                    double w = e + 4 * U * (Math.Abs(r[k]) + e);
                    r[k] += (k < 2) ? -w : w;
                }
                return r;
            }

            [MethodImpl(JitHints.Optimize)]
            int cell(double v, double v0, double c)
            {
                double f = Math.Floor((v - v0) / c);
                return !(f > 0) ? 0 : (f >= n - 1) ? n - 1 : (int)f;
            }

            [MethodImpl(JitHints.Optimize)]
            void range(in Box2 b, out int ix0, out int iy0, out int ix1, out int iy1)
            {
                if (n == 1) { ix0 = iy0 = ix1 = iy1 = 0; return; }
                ix0 = cell(b[0], bounds[0], cx); iy0 = cell(b[1], bounds[1], cy); ix1 = cell(b[2], bounds[0], cx); iy1 = cell(b[3], bounds[1], cy);
            }

            static bool overlap(in Box2 a, in Box2 b)
            {
                return !(a[2] < b[0] || b[2] < a[0] || a[3] < b[1] || b[3] < a[1]);
            }

            /// <summary> add an item (index: the number of items added before), before the first query </summary>
            [MethodImpl(JitHints.Optimize)]
            public void Add(int p, int q)
            {
                if (built)
                    throw new InvalidOperationException("BoxGrid2: items added after a query");
                boxes.Add(box(p, q));
            }

            /// <summary> f(k) once for every item k whose box overlaps the box of the segment p-q </summary>
            [MethodImpl(JitHints.Optimize)]
            public void Query(int p, int q, Action<int> f)
            {
                build();
                Box2 b = box(p, q);
                if (n == 1) {
                    int m = boxes.Count;
                    for (int k = 0; k < m; ++k) {
                        Examined++;
                        if (overlap(b, boxes[k]))
                            f(k);
                    }
                    return;
                }
                int ix0, iy0, ix1, iy1;
                range(b, out ix0, out iy0, out ix1, out iy1);
                for (int x = ix0; x <= ix1; ++x) {
                    int row = x * n;
                    for (int y = iy0; y <= iy1; ++y) {
                        int c = row + y;
                        int start = cellStart[c], end = cellStart[c + 1];
                        for (int pos = start; pos < end; ++pos) {
                            int k = cellItems[pos];
                            Examined++;
                            // (reported in the first cell of the query that has the item)
                            int rBase = 4 * k;
                            if (x == Math.Max(ix0, itemRange[rBase]) && y == Math.Max(iy0, itemRange[rBase + 1]) && overlap(b, boxes[k]))
                                f(k);
                        }
                    }
                }
            }

            /// <summary> appends ordered[k] into dst once for every item k whose box overlaps the box of segment p-q </summary>
            [MethodImpl(JitHints.Optimize)]
            public void QueryInto(int p, int q, int[] ordered, List<int> dst)
            {
                build();
                Box2 b = box(p, q);
                if (n == 1) {
                    int m = boxes.Count;
                    for (int k = 0; k < m; ++k) {
                        Examined++;
                        if (overlap(b, boxes[k]))
                            dst.Add(ordered[k]);
                    }
                    return;
                }
                int ix0, iy0, ix1, iy1;
                range(b, out ix0, out iy0, out ix1, out iy1);
                for (int x = ix0; x <= ix1; ++x) {
                    int row = x * n;
                    for (int y = iy0; y <= iy1; ++y) {
                        int c = row + y;
                        int start = cellStart[c], end = cellStart[c + 1];
                        for (int pos = start; pos < end; ++pos) {
                            int k = cellItems[pos];
                            Examined++;
                            int rBase = 4 * k;
                            if (x == Math.Max(ix0, itemRange[rBase]) && y == Math.Max(iy0, itemRange[rBase + 1]) && overlap(b, boxes[k]))
                                dst.Add(ordered[k]);
                        }
                    }
                }
            }

            /// <summary> tests every overlapping pair of segments (a, b), a &lt; b, via test_segment_crossing without closure allocation </summary>
            [MethodImpl(JitHints.Optimize)]
            public void ForEachCrossing(InputTriangle t, int ti, List<Segment> unique, KeyCache cache = null)
            {
                build();
                if (n == 1) {
                    int m = boxes.Count;
                    for (int a = 0; a < m; ++a) {
                        Box2 ba = boxes[a];
                        for (int b = a + 1; b < m; ++b) {
                            Examined++;
                            if (overlap(ba, boxes[b]))
                                arr.test_segment_crossing(t, ti, unique, a, b, cache);
                        }
                    }
                    return;
                }
                for (int x = 0; x < n; ++x) {
                    int row = x * n;
                    for (int y = 0; y < n; ++y) {
                        int c = row + y;
                        int start = cellStart[c], end = cellStart[c + 1];
                        for (int s = start; s < end; ++s) {
                            int a = cellItems[s];
                            int ra0 = itemRange[4 * a], ra1 = itemRange[4 * a + 1];
                            Box2 ba = boxes[a];
                            for (int u = s + 1; u < end; ++u) {
                                int b = cellItems[u];
                                Examined++;
                                // (reported in the first cell that has both)
                                if (x == Math.Max(ra0, itemRange[4 * b]) && y == Math.Max(ra1, itemRange[4 * b + 1]) && overlap(ba, boxes[b]))
                                    arr.test_segment_crossing(t, ti, unique, a, b, cache);
                            }
                        }
                    }
                }
            }

            /// <summary> tests ghost segment g against every real segment whose box overlaps g's box without closure allocation </summary>
            [MethodImpl(JitHints.Optimize)]
            public void ForEachGhost(InputTriangle t, int ti, Segment g, List<Segment> real, KeyCache cache = null)
            {
                build();
                Box2 b = box(g.P, g.Q);
                if (n == 1) {
                    int m = boxes.Count;
                    for (int k = 0; k < m; ++k) {
                        Examined++;
                        if (overlap(b, boxes[k]))
                            arr.test_ghost_against_real(t, ti, g, real[k], cache);
                    }
                    return;
                }
                int ix0, iy0, ix1, iy1;
                range(b, out ix0, out iy0, out ix1, out iy1);
                for (int x = ix0; x <= ix1; ++x) {
                    int row = x * n;
                    for (int y = iy0; y <= iy1; ++y) {
                        int c = row + y;
                        int start = cellStart[c], end = cellStart[c + 1];
                        for (int pos = start; pos < end; ++pos) {
                            int k = cellItems[pos];
                            Examined++;
                            int rBase = 4 * k;
                            if (x == Math.Max(ix0, itemRange[rBase]) && y == Math.Max(iy0, itemRange[rBase + 1]) && overlap(b, boxes[k]))
                                arr.test_ghost_against_real(t, ti, g, real[k], cache);
                        }
                    }
                }
            }
        }
    }
}
