// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Runtime.CompilerServices;
#if NETCOREAPP3_0_OR_GREATER
using System.Numerics;
#endif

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

        // allows unit tests to verify IncrementalFullGrowth is bit-identical to full grow()
        internal static bool UseIncrementalFull = true;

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
            int[] nbrData = new int[3 * n];
            byte[] nbrCount = new byte[n];
            AxisAlignedBox3d box = AxisAlignedBox3d.Empty;
            for (int k = 0; k < n; ++k) {
                Index3i tri = mesh.GetTriangle(tris[k]);
                Vector3d a = mesh.GetVertex(tri.a), b = mesh.GetVertex(tri.b), c = mesh.GetVertex(tri.c);
                Vector3d cr = (b - a).Cross(c - a);
                double len = cr.Length;
                area[k] = 0.5 * len;
                nrm[k] = len > 0 && MathUtil.IsFinite(len) ? cr / len : Vector3d.Zero;
                cen[k] = (a + b + c) / 3;
                box.Contain(a); box.Contain(b); box.Contain(c);
                Index3i nb = mesh.GetTriNeighbourTris(tris[k]);
                byte cnt = 0;
                int off = k * 3;
                for (int j = 0; j < 3; ++j) {
                    int l;
                    if (nb[j] != DMesh3.InvalidID && local.TryGetValue(nb[j], out l))
                        nbrData[off + cnt++] = l;
                }
                nbrCount[k] = cnt;
            }
            double D2 = Math.Max(box.DiagonalLength * box.DiagonalLength, 1e-300);
            // tiny triangles still need a positive cost
            double meanArea = 0;
            foreach (double a in area) meanArea += a;
            meanArea /= Math.Max(n, 1);
            double minArea = 1e-12 * meanArea, sliverArea = 0.05 * meanArea;
            double[] wArea = new double[n];
            for (int k = 0; k < n; ++k) wArea[k] = Math.Max(area[k], minArea);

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
                        int off = t * 3, cnt = nbrCount[t];
                        for (int j = 0; j < cnt; ++j) {
                            int m = nbrData[off + j];
                            if (part[m] < 0) { part[m] = seeds.Count; stack.Push(m); }
                        }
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

            // add charts one at a time with one Lloyd iteration each, then converge with the full iterations
            maxAngleDeg = 0;
            bool final = from != null;      // a saved state is at its chart limit: only the converging is left
            bool useBuckets = n >= (BucketQueueFromForTest > 0 ? BucketQueueFromForTest : BucketQueueFrom);
            var work = new GrowWork(n, useBuckets);
            bool useInc = UseIncrementalFull && useBuckets && maxCharts > 2;
            IncrementalState inc = useInc ? new IncrementalState(n) : null;
            // large meshes: a new chart regrows only the split chart and its neighbours (local, #3452)
            LocalGrowth regions = n >= localFrom ? new LocalGrowth(n) : null;
            List<int> near = null;
            int lastFull = 0;
            while (true) {
                if (abandon != null && abandon())
                    break;      // (the result is not wanted any more: it is incomplete)
                if (near != null) {
                    ++LocalPasses;
                    regions.Regrow(near, seeds, pN, pC, nbrData, nbrCount, labels, work, nrm, cen, area, wArea, sliverArea, compactness, D2);
                    if (inc != null) inc.Valid = false;
                }
                else for (int iter = 0; iter < (final ? Math.Max(1, lloydIterations) : 1); ++iter) {
                    growOrIncremental(seeds, pN, pC, nbrData, nbrCount, labels, work, nrm, cen, wArea, compactness, D2, inc);
                    // update the proxies, then the seeds (triangle of least cost in each chart)
                    int K = seeds.Count;
                    var sumN = new Vector3d[K]; var sumC = new Vector3d[K]; var sumA = new double[K];
                    for (int t = 0; t < n; ++t) {
                        int k = labels[t];
                        double w = wArea[t];
                        sumN[k] += w * nrm[t]; sumC[k] += w * cen[t]; sumA[k] += w;
                    }
                    for (int k = 0; k < K; ++k) {
                        double l = sumN[k].Length;
                        pN[k] = l > 0 ? sumN[k] / l : pN[k];
                        pC[k] = sumC[k] / sumA[k];
                    }
                    double[] bestCost = new double[K];
                    for (int k = 0; k < K; ++k) bestCost[k] = double.PositiveInfinity;
                    work.SyncProxies(pN, pC);
                    Vector3d[] pNArr = work.PN, pCArr = work.PC;
                    for (int t = 0; t < n; ++t) {
                        int k = labels[t];
                        double c = TriCost(t, k, nrm, cen, wArea, pNArr, pCArr, compactness, D2) / wArea[t];
                        if (c < bestCost[k]) { bestCost[k] = c; seeds[k] = t; }
                    }
                }
                if (near == null) {
                    growOrIncremental(seeds, pN, pC, nbrData, nbrCount, labels, work, nrm, cen, wArea, compactness, D2, inc);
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
                    near = regions.Around(labels[worst], seeds, nbrData, nbrCount, labels);
                seeds.Add(worst);
                pN.Add(nrm[worst]); pC.Add(cen[worst]);
            }
            return seeds.Count;
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static double TriCost(int t, int k, Vector3d[] nrm, Vector3d[] cen, double[] wArea, Vector3d[] pN, Vector3d[] pC, double compactness, double D2)
        {
            Vector3d tn = nrm[t], pn = pN[k];
            double dnx = tn.x - pn.x, dny = tn.y - pn.y, dnz = tn.z - pn.z;
            Vector3d tc = cen[t], pc = pC[k];
            double dcx = tc.x - pc.x, dcy = tc.y - pc.y, dcz = tc.z - pc.z;
            return wArea[t] * ((dnx * dnx + dny * dny + dnz * dnz) + compactness * (dcx * dcx + dcy * dcy + dcz * dcz) / D2);
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static bool ExactDoubleEq(double a, double b)
            => !double.IsNaN(a) && !double.IsNaN(b) && BitConverter.DoubleToInt64Bits(a) == BitConverter.DoubleToInt64Bits(b);

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static bool ExactVecEq(in Vector3d a, in Vector3d b)
            => ExactDoubleEq(a.x, b.x) && ExactDoubleEq(a.y, b.y) && ExactDoubleEq(a.z, b.z);

        // from this many triangles and charts on, a new chart regrows only the charts around the one it splits; all
        // charts are regrown when their number has grown by a quarter, and in the final converging
        internal const int LocalFrom = 50000, LocalCharts = 16;

        /// <summary> for tests: lowers BucketQueueFrom on this thread (0: the default), so that small meshes grow incrementally </summary>
        [ThreadStatic] internal static int BucketQueueFromForTest;

        /// <summary> for tests: compares the labels and the pop order of every incremental growth with a full one </summary>
        [ThreadStatic] internal static Action<bool> IncrementalOrderCheck;

        /// <summary> for tests: the local passes on this thread so far </summary>
        [ThreadStatic] internal static int LocalPasses;

        /// <summary> for tests: incremental full-grow calls that committed without fallback </summary>
        [ThreadStatic] internal static int IncrementalGrowHits;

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
            internal List<int> Around(int c, List<int> seeds, int[] nbrData, byte[] nbrCount, int[] labels)
            {
                if (Stale) {
                    members.Clear(); worstTri.Clear(); worstAngle.Clear(); worstDist.Clear();
                    for (int k = 0; k < seeds.Count; ++k) add();
                    for (int t = 0; t < labels.Length; ++t) members[labels[t]].Add(t);
                    rescan = true;
                    Stale = false;
                }
                var set = new HashSet<int> { c };
                foreach (int t in members[c]) {
                    int off = t * 3, cnt = nbrCount[t];
                    for (int j = 0; j < cnt; ++j) set.Add(labels[nbrData[off + j]]);
                }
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

            internal void Regrow(List<int> near, List<int> seeds, List<Vector3d> pN, List<Vector3d> pC, int[] nbrData, byte[] nbrCount, int[] labels,
                GrowWork work, Vector3d[] nrm, Vector3d[] cen, double[] area, double[] wArea, double sliverArea, double compactness, double D2)
            {
                int count = 0;
                foreach (int k in near) {
                    foreach (int t in members[k]) released[count++] = t;
                    members[k].Clear();
                }
                work.SyncProxies(pN, pC);
                flood(count, near, seeds, nbrData, nbrCount, labels, work, nrm, cen, wArea, compactness, D2);
                var sumN = new Vector3d[seeds.Count]; var sumC = new Vector3d[seeds.Count]; var sumA = new double[seeds.Count];
                for (int i = 0; i < count; ++i) {
                    int t = released[i], k = labels[t];
                    double w = wArea[t];
                    sumN[k] += w * nrm[t]; sumC[k] += w * cen[t]; sumA[k] += w;
                }
                foreach (int k in near) {
                    double l = sumN[k].Length;
                    pN[k] = l > 0 ? sumN[k] / l : pN[k];
                    pC[k] = sumC[k] / sumA[k];
                }
                work.SyncProxies(pN, pC);
                Vector3d[] pNArr = work.PN, pCArr = work.PC;
                var best = new double[seeds.Count];
                foreach (int k in near) best[k] = double.PositiveInfinity;
                for (int i = 0; i < count; ++i) {
                    int t = released[i], k = labels[t];
                    double c = TriCost(t, k, nrm, cen, wArea, pNArr, pCArr, compactness, D2) / wArea[t];
                    if (c < best[k]) { best[k] = c; seeds[k] = t; }
                }
                flood(count, near, seeds, nbrData, nbrCount, labels, work, nrm, cen, wArea, compactness, D2);
                for (int i = 0; i < count; ++i) members[labels[released[i]]].Add(released[i]);
                if (rescan) {
                    rescan = false;
                    for (int k = 0; k < seeds.Count; ++k) scan(k, seeds, pN, nrm, cen, area, sliverArea);
                } else
                    foreach (int k in near) scan(k, seeds, pN, nrm, cen, area, sliverArea);
            }

            void flood(int count, List<int> near, List<int> seeds, int[] nbrData, byte[] nbrCount, int[] labels, GrowWork work,
                Vector3d[] nrm, Vector3d[] cen, double[] wArea, double compactness, double D2)
            {
                double[] workCost = work.Cost;
                int[] workChart = work.Chart;
                Vector3d[] pNArr = work.PN, pCArr = work.PC;
                for (int i = 0; i < count; ++i) { int r = released[i]; labels[r] = -1; workChart[r] = -1; }
                foreach (int k in near) labels[seeds[k]] = k;
                GrowBuckets buckets = work.Buckets;
                if (buckets != null) {
                    foreach (int k in near) {
                        int s = seeds[k], off = s * 3, cnt = nbrCount[s];
                        for (int j = 0; j < cnt; ++j) {
                            int m = nbrData[off + j];
                            if (labels[m] < 0) pushBucket(buckets, workCost, workChart, TriCost(m, k, nrm, cen, wArea, pNArr, pCArr, compactness, D2), m, k);
                        }
                    }
                    double c; int t0, k0;
                    while (buckets.Pop(out c, out t0, out k0)) {
                        if (labels[t0] >= 0) continue;
                        labels[t0] = k0;
                        int off = t0 * 3, cnt = nbrCount[t0];
                        for (int j = 0; j < cnt; ++j) {
                            int m = nbrData[off + j];
                            if (labels[m] < 0 && workChart[m] != k0)
                                pushBucket(buckets, workCost, workChart, TriCost(m, k0, nrm, cen, wArea, pNArr, pCArr, compactness, D2), m, k0);
                        }
                    }
                } else {
                    foreach (int k in near) {
                        int s = seeds[k], off = s * 3, cnt = nbrCount[s];
                        for (int j = 0; j < cnt; ++j) {
                            int m = nbrData[off + j];
                            if (labels[m] < 0) push(work, TriCost(m, k, nrm, cen, wArea, pNArr, pCArr, compactness, D2), m, k);
                        }
                    }
                    GrowQueue q = work.Queue;
                    double c; int t0, k0;
                    while (q.Pop(out c, out t0, out k0)) {
                        if (labels[t0] >= 0) continue;
                        labels[t0] = k0;
                        int off = t0 * 3, cnt = nbrCount[t0];
                        for (int j = 0; j < cnt; ++j) {
                            int m = nbrData[off + j];
                            if (labels[m] < 0 && workChart[m] != k0)
                                push(work, TriCost(m, k0, nrm, cen, wArea, pNArr, pCArr, compactness, D2), m, k0);
                        }
                    }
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
            internal readonly GrowBuckets Buckets;
            internal readonly double[] Cost;
            internal readonly int[] Chart;
            internal Vector3d[] PN = Array.Empty<Vector3d>();
            internal Vector3d[] PC = Array.Empty<Vector3d>();
            internal GrowWork(int n, bool buckets)
            {
                if (buckets) {
                    Buckets = new GrowBuckets();
                    Queue = Buckets;
                } else {
                    Queue = new GrowHeap(Math.Max(16, n));
                }
                Cost = new double[n];
                Chart = new int[n];
            }
            internal void SyncProxies(List<Vector3d> pN, List<Vector3d> pC)
            {
                int k = pN.Count;
                if (PN.Length < k) {
                    int sz = Math.Max(k, Math.Max(16, PN.Length * 2));
                    PN = new Vector3d[sz];
                    PC = new Vector3d[sz];
                }
                pN.CopyTo(PN);
                pC.CopyTo(PC);
            }
        }

        // Exact incremental state for full grow(): replays only changed charts and verifies against the previous
        // exact pop order (PrevOrder). Any spillover into a kept chart expands the changed set and retries
        // (or falls back to full grow()), guaranteeing bit-identical labels and pop order.
        internal struct OrderEntry { public double Cost; public int Tri, Chart; }

        sealed class IncrementalState
        {
            internal bool Valid;
            internal int PrevK;
            internal int[] PrevSeeds = Array.Empty<int>();
            internal Vector3d[] PrevPN = Array.Empty<Vector3d>();
            internal Vector3d[] PrevPC = Array.Empty<Vector3d>();
            internal readonly int[] PrevLabels;
            internal OrderEntry[] PrevOrder, NewOrder;
            internal int PrevOrderCount;
            internal int[] ChangedEpoch = Array.Empty<int>();
            internal readonly int[] RelEpoch;
            internal readonly int[] BEpoch;
            internal readonly int[] SeedEpoch;
            internal readonly int[] RelTris;
            internal readonly int[] BTris;
            internal int CurEpoch;
            internal readonly List<int> ChangedCharts = new List<int>();

            internal IncrementalState(int n)
            {
                PrevLabels = new int[n];
                PrevOrder = new OrderEntry[n];
                NewOrder = new OrderEntry[n];
                RelEpoch = new int[n];
                BEpoch = new int[n];
                SeedEpoch = new int[n];
                RelTris = new int[n];
                BTris = new int[n];
            }

            internal int NextEpoch()
            {
                if (CurEpoch == int.MaxValue) {
                    Array.Clear(ChangedEpoch, 0, ChangedEpoch.Length);
                    Array.Clear(RelEpoch, 0, RelEpoch.Length);
                    Array.Clear(BEpoch, 0, BEpoch.Length);
                    Array.Clear(SeedEpoch, 0, SeedEpoch.Length);
                    CurEpoch = 0;
                }
                return ++CurEpoch;
            }

            internal void EnsureChartCapacity(int k)
            {
                if (PrevSeeds.Length < k) {
                    int sz = Math.Max(k, Math.Max(16, PrevSeeds.Length * 2));
                    Array.Resize(ref PrevSeeds, sz);
                    Array.Resize(ref PrevPN, sz);
                    Array.Resize(ref PrevPC, sz);
                    Array.Resize(ref ChangedEpoch, sz);
                }
            }
        }

        static void growOrIncremental(List<int> seeds, List<Vector3d> pN, List<Vector3d> pC, int[] nbrData, byte[] nbrCount,
            int[] labels, GrowWork work, Vector3d[] nrm, Vector3d[] cen, double[] wArea, double compactness, double D2, IncrementalState inc)
        {
            work.SyncProxies(pN, pC);
            if (inc == null) {
                growFull(seeds, nbrData, nbrCount, labels, work, nrm, cen, wArea, compactness, D2, null);
                return;
            }
            if (!inc.Valid || !tryGrowIncremental(seeds, nbrData, nbrCount, labels, work, nrm, cen, wArea, compactness, D2, inc)) {
                growFull(seeds, nbrData, nbrCount, labels, work, nrm, cen, wArea, compactness, D2, inc);
            }
            else if (IncrementalOrderCheck != null)
                IncrementalOrderCheck(sameAsFull(seeds, pN, pC, nbrData, nbrCount, labels, nrm, cen, wArea, compactness, D2, inc));
        }

        // for tests: a full growth from the same seeds gives the same labels and pop order, bit for bit
        static bool sameAsFull(List<int> seeds, List<Vector3d> pN, List<Vector3d> pC, int[] nbrData, byte[] nbrCount,
            int[] labels, Vector3d[] nrm, Vector3d[] cen, double[] wArea, double compactness, double D2, IncrementalState inc)
        {
            int n = labels.Length;
            var full = new IncrementalState(n);
            var fullLabels = new int[n];
            var work = new GrowWork(n, true);
            work.SyncProxies(pN, pC);
            growFull(seeds, nbrData, nbrCount, fullLabels, work, nrm, cen, wArea, compactness, D2, full);
            if (full.PrevOrderCount != inc.PrevOrderCount) return false;
            for (int t = 0; t < n; ++t)
                if (fullLabels[t] != labels[t] || inc.PrevLabels[t] != labels[t]) return false;
            for (int i = 0; i < full.PrevOrderCount; ++i) {
                OrderEntry a = full.PrevOrder[i], b = inc.PrevOrder[i];
                if (a.Tri != b.Tri || a.Chart != b.Chart || a.Cost.CompareTo(b.Cost) != 0) return false;
            }
            return true;
        }

        static void growFull(List<int> seeds, int[] nbrData, byte[] nbrCount, int[] labels, GrowWork work,
            Vector3d[] nrm, Vector3d[] cen, double[] wArea, double compactness, double D2, IncrementalState inc)
        {
            int n = labels.Length;
            int K = seeds.Count;
            double[] workCost = work.Cost;
            int[] workChart = work.Chart;
            Vector3d[] pNArr = work.PN, pCArr = work.PC;
            for (int t = 0; t < n; ++t) { labels[t] = -1; workChart[t] = -1; }

            bool record = inc != null;
            int seedEp = 0;
            bool dupSeed = false;
            OrderEntry[] prevOrder = null;
            int orderCount = 0;
            if (record) {
                inc.EnsureChartCapacity(K);
                seedEp = inc.NextEpoch();
                prevOrder = inc.PrevOrder;
            }
            for (int k = 0; k < K; ++k) {
                int s = seeds[k];
                if (record) {
                    if (inc.SeedEpoch[s] == seedEp) dupSeed = true;
                    inc.SeedEpoch[s] = seedEp;
                }
                labels[s] = k;
            }
            GrowBuckets buckets = work.Buckets;
            if (buckets != null) {
                for (int k = 0; k < K; ++k) {
                    int s = seeds[k], off = s * 3, cnt = nbrCount[s];
                    for (int j = 0; j < cnt; ++j) {
                        int m = nbrData[off + j];
                        if (labels[m] < 0)
                            pushBucket(buckets, workCost, workChart, TriCost(m, k, nrm, cen, wArea, pNArr, pCArr, compactness, D2), m, k);
                    }
                }
                double c; int t0, k0;
                if (record) {
                    while (buckets.Pop(out c, out t0, out k0)) {
                        if (labels[t0] >= 0) continue;
                        labels[t0] = k0;
                        prevOrder[orderCount++] = new OrderEntry { Cost = c, Tri = t0, Chart = k0 };
                        int off = t0 * 3, cnt = nbrCount[t0];
                        for (int j = 0; j < cnt; ++j) {
                            int m = nbrData[off + j];
                            if (labels[m] < 0 && workChart[m] != k0)
                                pushBucket(buckets, workCost, workChart, TriCost(m, k0, nrm, cen, wArea, pNArr, pCArr, compactness, D2), m, k0);
                        }
                    }
                } else {
                    while (buckets.Pop(out c, out t0, out k0)) {
                        if (labels[t0] >= 0) continue;
                        labels[t0] = k0;
                        int off = t0 * 3, cnt = nbrCount[t0];
                        for (int j = 0; j < cnt; ++j) {
                            int m = nbrData[off + j];
                            if (labels[m] < 0 && workChart[m] != k0)
                                pushBucket(buckets, workCost, workChart, TriCost(m, k0, nrm, cen, wArea, pNArr, pCArr, compactness, D2), m, k0);
                        }
                    }
                }
            } else {
                for (int k = 0; k < K; ++k) {
                    int s = seeds[k], off = s * 3, cnt = nbrCount[s];
                    for (int j = 0; j < cnt; ++j) {
                        int m = nbrData[off + j];
                        if (labels[m] < 0)
                            push(work, TriCost(m, k, nrm, cen, wArea, pNArr, pCArr, compactness, D2), m, k);
                    }
                }
                GrowQueue heap = work.Queue;
                double c; int t0, k0;
                while (heap.Pop(out c, out t0, out k0)) {
                    if (labels[t0] >= 0) continue;
                    labels[t0] = k0;
                    int off = t0 * 3, cnt = nbrCount[t0];
                    for (int j = 0; j < cnt; ++j) {
                        int m = nbrData[off + j];
                        if (labels[m] < 0 && workChart[m] != k0)
                            push(work, TriCost(m, k0, nrm, cen, wArea, pNArr, pCArr, compactness, D2), m, k0);
                    }
                }
            }
            if (record) {
                bool hasNaN = false;
                for (int k = 0; k < K; ++k) {
                    inc.PrevSeeds[k] = seeds[k];
                    inc.PrevPN[k] = pNArr[k];
                    inc.PrevPC[k] = pCArr[k];
                    if (double.IsNaN(pNArr[k].x) || double.IsNaN(pNArr[k].y) || double.IsNaN(pNArr[k].z) ||
                        double.IsNaN(pCArr[k].x) || double.IsNaN(pCArr[k].y) || double.IsNaN(pCArr[k].z))
                        hasNaN = true;
                }
                if (dupSeed || hasNaN) {
                    inc.Valid = false;
                } else {
                    inc.PrevK = K;
                    Array.Copy(labels, inc.PrevLabels, n);
                    inc.PrevOrderCount = orderCount;
                    inc.Valid = true;
                }
            }
        }

        static bool tryGrowIncremental(List<int> seeds, int[] nbrData, byte[] nbrCount, int[] labels, GrowWork work,
            Vector3d[] nrm, Vector3d[] cen, double[] wArea, double compactness, double D2, IncrementalState inc)
        {
            int n = labels.Length;
            int K = seeds.Count;
            int prevK = inc.PrevK;
            if (prevK <= 0 || K < prevK) return false;
            inc.EnsureChartCapacity(K);

            Vector3d[] pNArr = work.PN, pCArr = work.PC;
            double[] workCost = work.Cost;
            int[] workChart = work.Chart;
            GrowBuckets buckets = work.Buckets;
            int[] prevLabels = inc.PrevLabels;
            OrderEntry[] prevOrder = inc.PrevOrder;
            OrderEntry[] newOrder = inc.NewOrder;
            int prevOrderCount = inc.PrevOrderCount;
            int[] relEpoch = inc.RelEpoch;
            int[] bEpoch = inc.BEpoch;
            int[] seedEpoch = inc.SeedEpoch;
            int[] relTris = inc.RelTris;
            int[] bTris = inc.BTris;
            int[] changedEpoch = inc.ChangedEpoch;
            List<int> changed = inc.ChangedCharts;
            changed.Clear();

            int checkEp = inc.NextEpoch();
            for (int k = 0; k < K; ++k) {
                int s = seeds[k];
                if (seedEpoch[s] == checkEp) return false;   // duplicate seed
                seedEpoch[s] = checkEp;
                Vector3d pn = pNArr[k], pc = pCArr[k];
                if (double.IsNaN(pn.x) || double.IsNaN(pn.y) || double.IsNaN(pn.z) ||
                    double.IsNaN(pc.x) || double.IsNaN(pc.y) || double.IsNaN(pc.z))
                    return false;
                bool ch = k >= prevK || s != inc.PrevSeeds[k] || !ExactVecEq(pn, inc.PrevPN[k]) || !ExactVecEq(pc, inc.PrevPC[k]);
                if (ch) {
                    if (changedEpoch[k] != checkEp) {
                        changedEpoch[k] = checkEp;
                        changed.Add(k);
                    }
                    if (k >= prevK || s != inc.PrevSeeds[k]) {
                        int oldChartOfSeed = prevLabels[s];
                        if (oldChartOfSeed >= 0 && oldChartOfSeed < prevK && changedEpoch[oldChartOfSeed] != checkEp) {
                            changedEpoch[oldChartOfSeed] = checkEp;
                            changed.Add(oldChartOfSeed);
                        }
                    }
                }
            }
            if (changed.Count == 0) {
                // identical seeds and proxies: labels already equal prevLabels
                ++IncrementalGrowHits;
                return true;
            }
            if (changed.Count >= prevK) return false;

            const int MaxExpansions = 4;
            for (int attempt = 0; attempt <= MaxExpansions; ++attempt) {
                int ep = inc.NextEpoch();
                for (int i = 0; i < changed.Count; ++i)
                    changedEpoch[changed[i]] = ep;

                int rCount = 0;
                for (int t = 0; t < n; ++t) {
                    int pl = prevLabels[t];
                    if (pl >= 0 && changedEpoch[pl] == ep) {
                        relEpoch[t] = ep;
                        relTris[rCount++] = t;
                    }
                }
                if (rCount * 3 > n) return false;

                int bCount = 0;
                for (int i = 0; i < rCount; ++i) {
                    int t = relTris[i], off = t * 3, cnt = nbrCount[t];
                    for (int j = 0; j < cnt; ++j) {
                        int m = nbrData[off + j];
                        if (relEpoch[m] != ep && bEpoch[m] != ep) {
                            bEpoch[m] = ep;
                            bTris[bCount++] = m;
                        }
                    }
                }

                // reset labels and queue-best state only on R union B (outside R union B labels[] == prevLabels[])
                for (int i = 0; i < rCount; ++i) { int t = relTris[i]; labels[t] = -1; workChart[t] = -1; }
                for (int i = 0; i < bCount; ++i) { int u = bTris[i]; labels[u] = -1; workChart[u] = -1; }
                for (int k = 0; k < K; ++k) labels[seeds[k]] = k;

                // seed pushes: changed seeds push all unlabeled neighbors; kept seeds in B push only neighbors in R
                for (int k = 0; k < K; ++k) {
                    int s = seeds[k];
                    bool isChanged = changedEpoch[k] == ep;
                    if (!isChanged && bEpoch[s] != ep) continue;
                    int off = s * 3, cnt = nbrCount[s];
                    for (int j = 0; j < cnt; ++j) {
                        int m = nbrData[off + j];
                        if (labels[m] < 0 && (isChanged || relEpoch[m] == ep))
                            pushBucket(buckets, workCost, workChart, TriCost(m, k, nrm, cen, wArea, pNArr, pCArr, compactness, D2), m, k);
                    }
                }

                int nextPrev = 0;
                int newOrderCount = 0;
                bool spilled = false;
                int spillChart = -1;
                double qc, pc; int qt, qk, pt, pk;
                bool hasQ = buckets.Peek(out qc, out qt, out qk);
                while (nextPrev < prevOrderCount && relEpoch[prevOrder[nextPrev].Tri] == ep) ++nextPrev;

                while (hasQ || nextPrev < prevOrderCount) {
                    if (!hasQ) {
                        // fast drain of remaining kept triangles until a boundary triangle pushes into R
                        while (nextPrev < prevOrderCount) {
                            OrderEntry pe = prevOrder[nextPrev++];
                            pt = pe.Tri;
                            if (relEpoch[pt] == ep) continue;
                            newOrder[newOrderCount++] = pe;
                            if (bEpoch[pt] == ep) {
                                pk = pe.Chart;
                                labels[pt] = pk;
                                int off = pt * 3, cnt = nbrCount[pt];
                                for (int j = 0; j < cnt; ++j) {
                                    int m = nbrData[off + j];
                                    if (relEpoch[m] == ep && labels[m] < 0 && workChart[m] != pk)
                                        pushBucket(buckets, workCost, workChart, TriCost(m, pk, nrm, cen, wArea, pNArr, pCArr, compactness, D2), m, pk);
                                }
                                hasQ = buckets.Peek(out qc, out qt, out qk);
                                if (hasQ) {
                                    while (nextPrev < prevOrderCount && relEpoch[prevOrder[nextPrev].Tri] == ep) ++nextPrev;
                                    break;
                                }
                            }
                        }
                        continue;
                    }

                    bool popQ;
                    OrderEntry pEntry = default;
                    if (nextPrev >= prevOrderCount) {
                        popQ = true;
                    } else {
                        pEntry = prevOrder[nextPrev];
                        pt = pEntry.Tri;
                        pk = pEntry.Chart;
                        pc = pEntry.Cost;
                        popQ = GrowHeap.less(qc, qt, qk, pc, pt, pk);
                    }
                    if (popQ) {
                        buckets.Pop(out qc, out qt, out qk);
                        if (labels[qt] < 0) {
                            if (relEpoch[qt] != ep) {
                                // kept triangle qt was reached earlier by a changed chart -> spillover
                                spilled = true;
                                spillChart = prevLabels[qt];
                                break;
                            }
                            labels[qt] = qk;
                            newOrder[newOrderCount++] = new OrderEntry { Cost = qc, Tri = qt, Chart = qk };
                            int off = qt * 3, cnt = nbrCount[qt];
                            for (int j = 0; j < cnt; ++j) {
                                int m = nbrData[off + j];
                                if (labels[m] < 0 && workChart[m] != qk)
                                    pushBucket(buckets, workCost, workChart, TriCost(m, qk, nrm, cen, wArea, pNArr, pCArr, compactness, D2), m, qk);
                            }
                        }
                        hasQ = buckets.Peek(out qc, out qt, out qk);
                    } else {
                        ++nextPrev;
                        pt = pEntry.Tri;
                        newOrder[newOrderCount++] = pEntry;
                        if (bEpoch[pt] == ep) {
                            pk = pEntry.Chart;
                            labels[pt] = pk;
                            int off = pt * 3, cnt = nbrCount[pt];
                            for (int j = 0; j < cnt; ++j) {
                                int m = nbrData[off + j];
                                if (relEpoch[m] == ep && labels[m] < 0 && workChart[m] != pk)
                                    pushBucket(buckets, workCost, workChart, TriCost(m, pk, nrm, cen, wArea, pNArr, pCArr, compactness, D2), m, pk);
                            }
                            hasQ = buckets.Peek(out qc, out qt, out qk);
                        }
                        while (nextPrev < prevOrderCount && relEpoch[prevOrder[nextPrev].Tri] == ep) ++nextPrev;
                    }
                }

                if (spilled) {
                    buckets.Clear();
                    if (spillChart < 0 || attempt == MaxExpansions) return false;
                    changed.Add(spillChart);
                    continue;
                }

                // commit verified result
                for (int i = 0; i < rCount; ++i) {
                    int t = relTris[i];
                    prevLabels[t] = labels[t];
                }
                inc.PrevOrder = newOrder;
                inc.NewOrder = prevOrder;
                inc.PrevOrderCount = newOrderCount;
                inc.PrevK = K;
                for (int k = 0; k < K; ++k) {
                    inc.PrevSeeds[k] = seeds[k];
                    inc.PrevPN[k] = pNArr[k];
                    inc.PrevPC[k] = pCArr[k];
                }
                inc.Valid = true;
                ++IncrementalGrowHits;
                return true;
            }
            return false;
        }

        // an entry that does not come before one already in the heap for the same triangle would never label it
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static void pushBucket(GrowBuckets buckets, double[] workCost, int[] workChart, double cost, int tri, int chart)
        {
            int best = workChart[tri];
            if (best >= 0) {
                double bc = workCost[tri];
                if (cost > bc) return;
                if (cost == bc) {
                    if (chart >= best) return;
                } else if (!(cost < bc)) {
                    int r = cost.CompareTo(bc);
                    if (r > 0 || (r == 0 && chart >= best))
                        return;
                }
            }
            workCost[tri] = cost;
            workChart[tri] = chart;
            buckets.Push(cost, tri, chart);
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static void push(GrowWork work, double cost, int tri, int chart)
        {
            int best = work.Chart[tri];
            if (best >= 0) {
                double bc = work.Cost[tri];
                if (cost > bc) return;
                if (cost == bc) {
                    if (chart >= best) return;
                } else if (!(cost < bc)) {
                    int r = cost.CompareTo(bc);
                    if (r > 0 || (r == 0 && chart >= best))
                        return;
                }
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
        // upper 8 mantissa bits, which grow with a nonnegative double), found through a three-level bit set.
        internal sealed class GrowBuckets : GrowQueue
        {
            const int N = 1 << 19;
            struct Entry { public double C; public int T, K; }
            readonly Entry[][] heaps = new Entry[N][];
            readonly int[] counts = new int[N];
            readonly ulong[] used = new ulong[N >> 6], usedWords = new ulong[N >> 12];
            ulong usedTop0, usedTop1;

            [MethodImpl(MethodImplOptions.AggressiveInlining)]
            static bool less(in Entry x, in Entry y) => GrowHeap.less(x.C, x.T, x.K, y.C, y.T, y.K);

            // index of the lowest set bit (v != 0)
            [MethodImpl(MethodImplOptions.AggressiveInlining)]
            static int lowestBit(ulong v)
            {
#if NETCOREAPP3_0_OR_GREATER
                return BitOperations.TrailingZeroCount(v);
#else
                int i = 0;
                if ((v & 0xffffffffUL) == 0) { i += 32; v >>= 32; }
                if ((v & 0xffffUL) == 0) { i += 16; v >>= 16; }
                if ((v & 0xffUL) == 0) { i += 8; v >>= 8; }
                if ((v & 0xfUL) == 0) { i += 4; v >>= 4; }
                if ((v & 0x3UL) == 0) { i += 2; v >>= 2; }
                if ((v & 0x1UL) == 0) i += 1;
                return i;
#endif
            }

            internal override void Push(double cost, int tri, int chart)
            {
                // NaN sorts first (double.CompareTo), so it goes into the first bucket, as does zero
                int b = cost > 0 ? (int)(BitConverter.DoubleToInt64Bits(cost) >> 44) : 0;
                Entry[] h = heaps[b];
                int i = counts[b]++;
                if (h == null) h = heaps[b] = new Entry[4];
                else if (i == h.Length) { Array.Resize(ref h, 2 * i); heaps[b] = h; }
                if (i == 0) {
                    int w = b >> 6;
                    int j = w >> 6;
                    used[w] |= 1UL << (b & 63);
                    usedWords[j] |= 1UL << (w & 63);
                    if (j < 64) usedTop0 |= 1UL << j;
                    else usedTop1 |= 1UL << (j - 64);
                }
                var e = new Entry { C = cost, T = tri, K = chart };
                while (i > 0) {
                    int parent = (i - 1) >> 1;
                    if (!less(e, h[parent])) break;
                    h[i] = h[parent];
                    i = parent;
                }
                h[i] = e;
            }

            internal bool Peek(out double cost, out int tri, out int chart)
            {
                int j;
                if (usedTop0 != 0) j = lowestBit(usedTop0);
                else if (usedTop1 != 0) j = 64 + lowestBit(usedTop1);
                else { cost = 0; tri = chart = -1; return false; }
                int w = (j << 6) + lowestBit(usedWords[j]);
                int b = (w << 6) + lowestBit(used[w]);
                Entry e = heaps[b][0];
                cost = e.C; tri = e.T; chart = e.K;
                return true;
            }

            internal override bool Pop(out double cost, out int tri, out int chart)
            {
                int j;
                if (usedTop0 != 0) j = lowestBit(usedTop0);
                else if (usedTop1 != 0) j = 64 + lowestBit(usedTop1);
                else { cost = 0; tri = chart = -1; return false; }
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
                    if (used[w] == 0) {
                        usedWords[j] &= ~(1UL << (w & 63));
                        if (usedWords[j] == 0) {
                            if (j < 64) usedTop0 &= ~(1UL << j);
                            else usedTop1 &= ~(1UL << (j - 64));
                        }
                    }
                }
                return true;
            }

            internal void Clear()
            {
                while (usedTop0 != 0) {
                    clearWord(lowestBit(usedTop0));
                    usedTop0 &= usedTop0 - 1;
                }
                while (usedTop1 != 0) {
                    clearWord(64 + lowestBit(usedTop1));
                    usedTop1 &= usedTop1 - 1;
                }
            }

            void clearWord(int j)
            {
                ulong mw = usedWords[j];
                usedWords[j] = 0;
                while (mw != 0) {
                    int w = (j << 6) + lowestBit(mw);
                    mw &= mw - 1;
                    ulong mb = used[w];
                    used[w] = 0;
                    while (mb != 0) {
                        int b = (w << 6) + lowestBit(mb);
                        mb &= mb - 1;
                        counts[b] = 0;
                    }
                }
            }
        }

        // min-heap of (cost, triangle, chart) in the order of Tuple.Create(cost, triangle, chart) (double.CompareTo, then ints)
        internal sealed class GrowHeap : GrowQueue
        {
            double[] c; int[] t, k; int count;
            internal GrowHeap(int capacity) { c = new double[capacity]; t = new int[capacity]; k = new int[capacity]; }
            [MethodImpl(MethodImplOptions.AggressiveInlining)]
            internal static bool less(double c1, int t1, int k1, double c2, int t2, int k2)
            {
                if (c1 < c2) return true;
                if (c1 > c2) return false;
                if (c1 == c2) return t1 != t2 ? t1 < t2 : k1 < k2;
                int r = c1.CompareTo(c2);
                if (r != 0) return r < 0;
                return t1 != t2 ? t1 < t2 : k1 < k2;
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
