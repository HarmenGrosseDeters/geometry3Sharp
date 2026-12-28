// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;

namespace g3
{
    /// <summary>
    /// Segments a mesh into charts: connected regions of triangles with similar normals, for a texture atlas.
    ///
    /// Region growing in the style of variational shape approximation (Cohen-Steiner, Alliez and Desbrun 2004,
    /// L2,1 metric) with the compactness term of D-Charts (Julius, Kraevoy and Sheffer 2005): each chart has a
    /// proxy (normal N, centroid C); the charts are grown from seed triangles in order of the cost
    /// area * (|n - N|^2 + Compactness * |c - C|^2 / D^2) (D the bounding box diagonal of the region), then
    /// proxies and seeds are updated (Lloyd iterations). While a triangle deviates from its chart's normal by
    /// more than MaxNormalAngle degrees and there are fewer than MaxCharts charts, a chart is seeded at the
    /// worst triangle (the farthest point heuristic) and the charts are regrown. Every chart is connected
    /// (grown through edges). Triangles of less than 5% of the mean area are ignored in the deviation (the
    /// normals of slivers are noise). Charts are not guaranteed to be discs; MeshDiscCut cuts them if needed.
    /// </summary>
    public class MeshChartSegmentation
    {
        public DMesh3 Mesh;
        /// <summary> largest angle in degrees between a triangle normal and the normal of its chart </summary>
        public double MaxNormalAngle = 40;
        public int MaxCharts = 64;
        /// <summary> weight of the distance to the chart centroid in the growing cost (compact, round charts) </summary>
        public double Compactness = 0.1;
        public int LloydIterations = 4;

        /// <summary> chart index by triangle id (-1 for unused ids) after Compute() </summary>
        public int[] TriangleChart;
        public int ChartCount;
        /// <summary> largest angle in degrees between a triangle normal and its chart normal after Compute() </summary>
        public double MaxAngle;

        public MeshChartSegmentation(DMesh3 mesh)
        {
            Mesh = mesh;
        }

        public bool Compute()
        {
            var tris = new List<int>(Mesh.TriangleIndices());
            TriangleChart = new int[Mesh.MaxTriangleID];
            for (int i = 0; i < TriangleChart.Length; ++i) TriangleChart[i] = -1;
            ChartCount = 0; MaxAngle = 0;
            if (tris.Count == 0)
                return false;
            int[] labels;
            double maxAngle;
            ChartCount = Segment(Mesh, tris, MaxNormalAngle, Math.Max(1, MaxCharts), Compactness, LloydIterations, 1, out labels, out maxAngle);
            for (int k = 0; k < tris.Count; ++k)
                TriangleChart[tris[k]] = labels[k];
            MaxAngle = maxAngle;
            return true;
        }


        /// <summary>
        /// Splits the connected region of triangles into exactly two connected charts (fewer only for a single
        /// triangle): the second proxy is seeded at the triangle whose normal deviates most, or, in a flat
        /// region, at the triangle farthest from the first seed. labels[k] is 0 or 1 for tris[k].
        /// </summary>
        public static int SplitInTwo(DMesh3 mesh, IList<int> tris, double compactness, out int[] labels)
        {
            double maxAngle;
            return Segment(mesh, tris, 0, 2, compactness, 4, 2, out labels, out maxAngle);
        }


        // from this many triangles the growing takes the bucket queue (its tables are a few MB; SplitInTwo makes many small calls)
        internal const int BucketQueueFrom = 20000;

        /// <summary>
        /// segments the triangles tris (any subset of the mesh) into at most maxCharts connected charts, with at
        /// least minCharts (if there are that many triangles per connected part); returns the chart count
        /// </summary>
        internal static int Segment(DMesh3 mesh, IList<int> tris, double maxNormalAngleDeg, int maxCharts, double compactness,
            int lloydIterations, int minCharts, out int[] labels, out double maxAngleDeg, int localFrom = LocalFrom)
        {
            State saved;
            return Segment(mesh, tris, maxNormalAngleDeg, maxCharts, compactness, lloydIterations, minCharts, out labels, out maxAngleDeg,
                null, 0, out saved, localFrom);
        }

        /// <summary> the seeds and chart proxies when a segmentation first had a given number of charts </summary>
        internal sealed class State
        {
            internal int[] Seeds;
            internal Vector3d[] Normals, Centers;
        }

        /// <summary>
        /// Segment, which can save and resume. saved: the state at saveAt charts (null if the segmentation stops
        /// below). Passed as `from` to a call with maxCharts = saveAt and otherwise the same arguments, it gives the
        /// result of that call without repeating the passes up to there.
        /// </summary>
        internal static int Segment(DMesh3 mesh, IList<int> tris, double maxNormalAngleDeg, int maxCharts, double compactness,
            int lloydIterations, int minCharts, out int[] labels, out double maxAngleDeg, State from, int saveAt, out State saved,
            int localFrom = LocalFrom, Func<bool> abandon = null)
        {
            saved = null;
            int n = tris.Count;
            var local = new Dictionary<int, int>();
            for (int k = 0; k < n; ++k) local[tris[k]] = k;
            Vector3d[] nrm = new Vector3d[n], cen = new Vector3d[n];
            double[] area = new double[n];
            int[][] nbr = new int[n][];
            AxisAlignedBox3d box = AxisAlignedBox3d.Empty;
            for (int k = 0; k < n; ++k) {
                Vector3d a = mesh.GetVertex(mesh.GetTriangle(tris[k]).a), b = mesh.GetVertex(mesh.GetTriangle(tris[k]).b), c = mesh.GetVertex(mesh.GetTriangle(tris[k]).c);
                Vector3d cr = (b - a).Cross(c - a);
                double len = cr.Length;
                area[k] = 0.5 * len;
                nrm[k] = len > 0 && MathUtil.IsFinite(len) ? cr / len : Vector3d.Zero;
                cen[k] = (a + b + c) / 3;
                box.Contain(a); box.Contain(b); box.Contain(c);
                Index3i nb = mesh.GetTriNeighbourTris(tris[k]);
                var list = new List<int>(3);
                for (int j = 0; j < 3; ++j) {
                    int l;
                    if (nb[j] != DMesh3.InvalidID && local.TryGetValue(nb[j], out l)) list.Add(l);
                }
                nbr[k] = list.ToArray();
            }
            double D2 = Math.Max(box.DiagonalLength * box.DiagonalLength, 1e-300);
            // tiny triangles still need a positive cost
            double meanArea = 0;
            foreach (double a in area) meanArea += a;
            meanArea /= Math.Max(n, 1);
            double minArea = 1e-12 * meanArea, sliverArea = 0.05 * meanArea;

            labels = new int[n];
            for (int k = 0; k < n; ++k) labels[k] = -1;

            // one seed per connected part
            var seeds = new List<int>();
            {
                int[] part = new int[n];
                for (int k = 0; k < n; ++k) part[k] = -1;
                for (int s = 0; s < n; ++s) {
                    if (part[s] >= 0) continue;
                    var stack = new Stack<int>();
                    stack.Push(s); part[s] = seeds.Count;
                    while (stack.Count > 0) {
                        int t = stack.Pop();
                        foreach (int m in nbr[t]) if (part[m] < 0) { part[m] = seeds.Count; stack.Push(m); }
                    }
                    seeds.Add(s);
                }
            }
            var pN = new List<Vector3d>();
            var pC = new List<Vector3d>();
            foreach (int s in seeds) { pN.Add(nrm[s]); pC.Add(cen[s]); }
            if (from != null) {
                seeds = new List<int>(from.Seeds);
                pN = new List<Vector3d>(from.Normals);
                pC = new List<Vector3d>(from.Centers);
            }
            Func<int, int, double> cost = (t, k) =>
                Math.Max(area[t], minArea) * ((nrm[t] - pN[k]).LengthSquared + compactness * (cen[t] - pC[k]).LengthSquared / D2);

            // add charts one at a time with one Lloyd iteration each, then converge with the full iterations
            maxAngleDeg = 0;
            bool final = from != null;      // a saved state is at its chart limit: only the converging is left
            var work = new GrowWork(n, n >= BucketQueueFrom);
            // large meshes: a new chart regrows only the split chart and its neighbours (local, #3452)
            LocalGrowth regions = n >= localFrom ? new LocalGrowth(n) : null;
            List<int> near = null;
            int lastFull = 0;
            while (true) {
                if (abandon != null && abandon())
                    break;      // (the result is not wanted any more: it is incomplete)
                if (near != null) {
                    ++LocalPasses;
                    regions.Regrow(near, seeds, pN, pC, nbr, labels, cost, work, nrm, cen, area, minArea, sliverArea);
                }
                else for (int iter = 0; iter < (final ? Math.Max(1, lloydIterations) : 1); ++iter) {
                    grow(seeds, nbr, labels, cost, work);
                    // update the proxies, then the seeds (triangle of least cost in each chart)
                    int K = seeds.Count;
                    var sumN = new Vector3d[K]; var sumC = new Vector3d[K]; var sumA = new double[K];
                    for (int t = 0; t < n; ++t) {
                        int k = labels[t];
                        double w = Math.Max(area[t], minArea);
                        sumN[k] += w * nrm[t]; sumC[k] += w * cen[t]; sumA[k] += w;
                    }
                    for (int k = 0; k < K; ++k) {
                        double l = sumN[k].Length;
                        pN[k] = l > 0 ? sumN[k] / l : pN[k];
                        pC[k] = sumC[k] / sumA[k];
                    }
                    double[] bestCost = new double[K];
                    for (int k = 0; k < K; ++k) bestCost[k] = double.PositiveInfinity;
                    for (int t = 0; t < n; ++t) {
                        double c = cost(t, labels[t]) / Math.Max(area[t], minArea);
                        if (c < bestCost[labels[t]]) { bestCost[labels[t]] = c; seeds[labels[t]] = t; }
                    }
                }
                if (near == null) {
                    grow(seeds, nbr, labels, cost, work);
                    lastFull = seeds.Count;
                    if (regions != null) regions.Stale = true;
                }

                // worst triangle: largest normal deviation (ties, eg in a flat chart: farthest from the seed);
                // slivers (eg from marching cubes) have arbitrary normals and do not count
                // (and are never seeds: a chart seeded at a cap keeps a zero normal and stays a single cap)
                int worst = -1; double worstAngle = -1, worstDist = -1;
                if (near != null)
                    regions.Worst(out worst, out worstAngle, out worstDist);
                for (int pass = 0; pass < 2 && worst < 0; ++pass)
                    for (int t = 0; t < n; ++t) {
                        if (pass == 0 && area[t] < sliverArea) continue;
                        double ang = nrm[t].LengthSquared > 0 ? Vector3d.AngleD(nrm[t], pN[labels[t]]) : 0;
                        if (!MathUtil.IsFinite(ang)) ang = 0;
                        double dist = (cen[t] - cen[seeds[labels[t]]]).LengthSquared;
                        if (ang > worstAngle + 1e-9 || (Math.Abs(ang - worstAngle) <= 1e-9 && dist > worstDist)) {
                            worst = t; worstAngle = ang; worstDist = dist;
                        }
                    }
                maxAngleDeg = Math.Max(worstAngle, 0);
                bool needMore = seeds.Count < minCharts || worstAngle > maxNormalAngleDeg;
                if (saved == null && seeds.Count == saveAt)
                    saved = new State { Seeds = seeds.ToArray(), Normals = pN.ToArray(), Centers = pC.ToArray() };
                // a chart that minCharts asks for is seeded even where the worst triangle is a seed already (the only
                // one that is no sliver, or a central one that also deviates most): at the farthest triangle then
                bool forced = seeds.Count < Math.Min(minCharts, n);
                bool canAdd = seeds.Count < maxCharts && (forced || !seeds.Contains(worst)) && !(seeds.Count >= minCharts && worstAngle < 1e-6);
                if (!needMore || !canAdd) {
                    if (final) break;
                    near = null;
                    final = true;     // converge, then check again
                    continue;
                }
                final = false;
                // in a flat region the deviation is about the same everywhere: seed at the farthest triangle
                if (worstAngle < 1e-3 || seeds.Contains(worst)) {
                    double far = -1;
                    for (int pass = 0; pass < 2 && far < 0; ++pass)
                        for (int t = 0; t < n; ++t) {
                            if (pass == 0 && area[t] < sliverArea) continue;
                            double dist = (cen[t] - cen[seeds[labels[t]]]).LengthSquared;
                            if (dist > far && !seeds.Contains(t)) { far = dist; worst = t; }
                        }
                }
                near = null;
                if (regions != null && worstAngle >= 1e-3 && seeds.Count >= LocalCharts && 4 * (seeds.Count + 1) < 5 * lastFull)
                    near = regions.Around(labels[worst], seeds, nbr, labels, nrm, cen, area, sliverArea);
                seeds.Add(worst);
                pN.Add(nrm[worst]); pC.Add(cen[worst]);
            }
            return seeds.Count;
        }

        // from this many triangles and charts on, a new chart regrows only the charts around the one it splits; all
        // charts are regrown when their number has grown by a quarter, and in the final converging
        internal const int LocalFrom = 50000, LocalCharts = 16;

        /// <summary> for tests: the local passes on this thread so far </summary>
        [ThreadStatic] internal static int LocalPasses;

        // the triangles and the worst triangle of each chart, kept up to date over local passes
        sealed class LocalGrowth
        {
            internal bool Stale = true;
            readonly List<List<int>> members = new List<List<int>>();
            readonly List<int> worstTri = new List<int>();
            readonly List<double> worstAngle = new List<double>(), worstDist = new List<double>();
            readonly int[] released;

            internal LocalGrowth(int n) { released = new int[n]; }

            // the charts to regrow when chart c is split: c, its neighbours and the new one; null where they hold more than half
            // of the triangles (the whole mesh is grown then)
            internal List<int> Around(int c, List<int> seeds, int[][] nbr, int[] labels, Vector3d[] nrm, Vector3d[] cen, double[] area, double sliverArea)
            {
                if (Stale) {
                    members.Clear(); worstTri.Clear(); worstAngle.Clear(); worstDist.Clear();
                    for (int k = 0; k < seeds.Count; ++k) add();
                    for (int t = 0; t < labels.Length; ++t) members[labels[t]].Add(t);
                    rescan = true;
                    Stale = false;
                }
                var set = new HashSet<int> { c };
                foreach (int t in members[c])
                    foreach (int m in nbr[t]) set.Add(labels[m]);
                // a large chart next to the split one (eg the flat part of a plate with bumps): regrowing around it costs
                // about as much as the whole mesh and gives worse charts
                int count = 0;
                foreach (int k in set) count += members[k].Count;
                if (2 * count > released.Length)
                    return null;
                var near = new List<int>(set);
                near.Sort();
                near.Add(seeds.Count);
                add();
                return near;
            }

            bool rescan;

            void add() { members.Add(new List<int>()); worstTri.Add(-1); worstAngle.Add(-1); worstDist.Add(-1); }

            internal void Regrow(List<int> near, List<int> seeds, List<Vector3d> pN, List<Vector3d> pC, int[][] nbr, int[] labels,
                Func<int, int, double> cost, GrowWork work, Vector3d[] nrm, Vector3d[] cen, double[] area, double minArea, double sliverArea)
            {
                int count = 0;
                foreach (int k in near) {
                    foreach (int t in members[k]) released[count++] = t;
                    members[k].Clear();
                }
                flood(count, near, seeds, nbr, labels, cost, work);
                var sumN = new Vector3d[seeds.Count]; var sumC = new Vector3d[seeds.Count]; var sumA = new double[seeds.Count];
                for (int i = 0; i < count; ++i) {
                    int t = released[i], k = labels[t];
                    double w = Math.Max(area[t], minArea);
                    sumN[k] += w * nrm[t]; sumC[k] += w * cen[t]; sumA[k] += w;
                }
                foreach (int k in near) {
                    double l = sumN[k].Length;
                    pN[k] = l > 0 ? sumN[k] / l : pN[k];
                    pC[k] = sumC[k] / sumA[k];
                }
                var best = new double[seeds.Count];
                foreach (int k in near) best[k] = double.PositiveInfinity;
                for (int i = 0; i < count; ++i) {
                    int t = released[i], k = labels[t];
                    double c = cost(t, k) / Math.Max(area[t], minArea);
                    if (c < best[k]) { best[k] = c; seeds[k] = t; }
                }
                flood(count, near, seeds, nbr, labels, cost, work);
                for (int i = 0; i < count; ++i) members[labels[released[i]]].Add(released[i]);
                if (rescan) {
                    rescan = false;
                    for (int k = 0; k < seeds.Count; ++k) scan(k, seeds, pN, nrm, cen, area, sliverArea);
                } else
                    foreach (int k in near) scan(k, seeds, pN, nrm, cen, area, sliverArea);
            }

            void flood(int count, List<int> near, List<int> seeds, int[][] nbr, int[] labels, Func<int, int, double> cost, GrowWork work)
            {
                for (int i = 0; i < count; ++i) { labels[released[i]] = -1; work.Chart[released[i]] = -1; }
                foreach (int k in near) labels[seeds[k]] = k;
                foreach (int k in near)
                    foreach (int m in nbr[seeds[k]])
                        if (labels[m] < 0) push(work, cost(m, k), m, k);
                double c; int t0, k0;
                while (work.Queue.Pop(out c, out t0, out k0)) {
                    if (labels[t0] >= 0) continue;
                    labels[t0] = k0;
                    foreach (int m in nbr[t0])
                        if (labels[m] < 0 && work.Chart[m] != k0) push(work, cost(m, k0), m, k0);
                }
            }

            void scan(int k, List<int> seeds, List<Vector3d> pN, Vector3d[] nrm, Vector3d[] cen, double[] area, double sliverArea)
            {
                worstTri[k] = -1; worstAngle[k] = -1; worstDist[k] = -1;
                foreach (int t in members[k]) {
                    if (area[t] < sliverArea) continue;
                    double ang = nrm[t].LengthSquared > 0 ? Vector3d.AngleD(nrm[t], pN[k]) : 0;
                    if (!MathUtil.IsFinite(ang)) ang = 0;
                    double dist = (cen[t] - cen[seeds[k]]).LengthSquared;
                    if (ang > worstAngle[k] + 1e-9 || (Math.Abs(ang - worstAngle[k]) <= 1e-9 && dist > worstDist[k])) {
                        worstTri[k] = t; worstAngle[k] = ang; worstDist[k] = dist;
                    }
                }
            }

            internal void Worst(out int worst, out double angle, out double distance)
            {
                worst = -1; angle = -1; distance = -1;
                for (int k = 0; k < worstTri.Count; ++k)
                    if (worstAngle[k] > angle + 1e-9 || (Math.Abs(worstAngle[k] - angle) <= 1e-9 && worstDist[k] > distance)) {
                        worst = worstTri[k]; angle = worstAngle[k]; distance = worstDist[k];
                    }
            }
        }

        // flood from the seeds in order of cost; each triangle joins the chart that reaches it first
        // (a binary heap ordered by (cost, triangle, chart), the order of the Tuple<double, int, int> it replaces)
        // the heap and the best entry of each triangle, kept between calls of grow
        sealed class GrowWork
        {
            internal readonly GrowQueue Queue;
            internal readonly double[] Cost;
            internal readonly int[] Chart;
            internal GrowWork(int n, bool buckets)
            {
                Queue = buckets ? (GrowQueue)new GrowBuckets() : new GrowHeap(Math.Max(16, n));
                Cost = new double[n];
                Chart = new int[n];
            }
        }

        static void grow(List<int> seeds, int[][] nbr, int[] labels, Func<int, int, double> cost, GrowWork work)
        {
            int n = labels.Length;
            for (int t = 0; t < n; ++t) { labels[t] = -1; work.Chart[t] = -1; }
            GrowQueue heap = work.Queue;
            for (int k = 0; k < seeds.Count; ++k) {
                labels[seeds[k]] = k;
            }
            for (int k = 0; k < seeds.Count; ++k)
                foreach (int m in nbr[seeds[k]])
                    if (labels[m] < 0) push(work, cost(m, k), m, k);
            double c; int t0, k0;
            while (heap.Pop(out c, out t0, out k0)) {
                if (labels[t0] >= 0) continue;
                labels[t0] = k0;
                foreach (int m in nbr[t0])
                    if (labels[m] < 0 && work.Chart[m] != k0) push(work, cost(m, k0), m, k0);
            }
        }

        // an entry that does not come before one already in the heap for the same triangle would never label it
        static void push(GrowWork work, double cost, int tri, int chart)
        {
            int best = work.Chart[tri];
            if (best >= 0) {
                int r = cost.CompareTo(work.Cost[tri]);
                if (r > 0 || (r == 0 && chart >= best))
                    return;
            }
            work.Cost[tri] = cost;
            work.Chart[tri] = chart;
            work.Queue.Push(cost, tri, chart);
        }

        internal abstract class GrowQueue
        {
            internal abstract void Push(double cost, int tri, int chart);
            internal abstract bool Pop(out double cost, out int tri, out int chart);
        }

        // The same order as GrowHeap, faster for long fronts: one small heap per range of costs (the exponent and the
        // upper 8 mantissa bits, which grow with a nonnegative double), found through a two-level bit set.
        internal sealed class GrowBuckets : GrowQueue
        {
            const int N = 1 << 19;
            struct Entry { public double C; public int T, K; }
            readonly Entry[][] heaps = new Entry[N][];
            readonly int[] counts = new int[N];
            readonly ulong[] used = new ulong[N >> 6], usedWords = new ulong[N >> 12];

            static bool less(in Entry x, in Entry y) => GrowHeap.less(x.C, x.T, x.K, y.C, y.T, y.K);

            // index of the lowest set bit (v != 0)
            static int lowestBit(ulong v)
            {
                int i = 0;
                if ((v & 0xffffffffUL) == 0) { i += 32; v >>= 32; }
                if ((v & 0xffffUL) == 0) { i += 16; v >>= 16; }
                if ((v & 0xffUL) == 0) { i += 8; v >>= 8; }
                if ((v & 0xfUL) == 0) { i += 4; v >>= 4; }
                if ((v & 0x3UL) == 0) { i += 2; v >>= 2; }
                if ((v & 0x1UL) == 0) i += 1;
                return i;
            }

            internal override void Push(double cost, int tri, int chart)
            {
                // NaN sorts first (double.CompareTo), so it goes into the first bucket, as does zero
                int b = cost > 0 ? (int)(BitConverter.DoubleToInt64Bits(cost) >> 44) : 0;
                Entry[] h = heaps[b];
                int i = counts[b]++;
                if (h == null) h = heaps[b] = new Entry[4];
                else if (i == h.Length) { Array.Resize(ref h, 2 * i); heaps[b] = h; }
                if (i == 0) { used[b >> 6] |= 1UL << (b & 63); usedWords[b >> 12] |= 1UL << ((b >> 6) & 63); }
                var e = new Entry { C = cost, T = tri, K = chart };
                while (i > 0) {
                    int parent = (i - 1) >> 1;
                    if (!less(e, h[parent])) break;
                    h[i] = h[parent];
                    i = parent;
                }
                h[i] = e;
            }

            internal override bool Pop(out double cost, out int tri, out int chart)
            {
                for (int j = 0; j < usedWords.Length; ++j) {
                    if (usedWords[j] == 0) continue;
                    int w = (j << 6) + lowestBit(usedWords[j]);
                    int b = (w << 6) + lowestBit(used[w]);
                    Entry[] h = heaps[b];
                    cost = h[0].C; tri = h[0].T; chart = h[0].K;
                    int count = --counts[b];
                    if (count > 0) {
                        Entry last = h[count];
                        int i = 0;
                        while (true) {
                            int ch = 2 * i + 1;
                            if (ch >= count) break;
                            if (ch + 1 < count && less(h[ch + 1], h[ch])) ++ch;
                            if (!less(h[ch], last)) break;
                            h[i] = h[ch];
                            i = ch;
                        }
                        h[i] = last;
                    } else {
                        used[w] &= ~(1UL << (b & 63));
                        if (used[w] == 0) usedWords[j] &= ~(1UL << (w & 63));
                    }
                    return true;
                }
                cost = 0; tri = chart = -1;
                return false;
            }
        }

        // min-heap of (cost, triangle, chart) in the order of Tuple.Create(cost, triangle, chart) (double.CompareTo, then ints)
        internal sealed class GrowHeap : GrowQueue
        {
            double[] c; int[] t, k; int count;
            internal GrowHeap(int capacity) { c = new double[capacity]; t = new int[capacity]; k = new int[capacity]; }
            internal static bool less(double c1, int t1, int k1, double c2, int t2, int k2)
            {
                int r = c1.CompareTo(c2);
                if (r != 0) return r < 0;
                if (t1 != t2) return t1 < t2;
                return k1 < k2;
            }
            internal override void Push(double cost, int tri, int chart)
            {
                if (count == c.Length) { Array.Resize(ref c, count * 2); Array.Resize(ref t, count * 2); Array.Resize(ref k, count * 2); }
                int i = count++;
                while (i > 0) {
                    int parent = (i - 1) >> 1;
                    if (!less(cost, tri, chart, c[parent], t[parent], k[parent])) break;
                    c[i] = c[parent]; t[i] = t[parent]; k[i] = k[parent];
                    i = parent;
                }
                c[i] = cost; t[i] = tri; k[i] = chart;
            }
            internal override bool Pop(out double cost, out int tri, out int chart)
            {
                if (count == 0) { cost = 0; tri = chart = -1; return false; }
                cost = c[0]; tri = t[0]; chart = k[0];
                --count;
                if (count > 0) {
                    double lc = c[count]; int lt = t[count], lk = k[count];
                    int i = 0;
                    while (true) {
                        int ch = 2 * i + 1;
                        if (ch >= count) break;
                        if (ch + 1 < count && less(c[ch + 1], t[ch + 1], k[ch + 1], c[ch], t[ch], k[ch])) ++ch;
                        if (!less(c[ch], t[ch], k[ch], lc, lt, lk)) break;
                        c[i] = c[ch]; t[i] = t[ch]; k[i] = k[ch];
                        i = ch;
                    }
                    c[i] = lc; t[i] = lt; k[i] = lk;
                }
                return true;
            }
        }
    }
}
