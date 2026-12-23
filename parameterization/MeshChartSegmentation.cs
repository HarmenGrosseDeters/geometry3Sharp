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


        /// <summary>
        /// segments the triangles tris (any subset of the mesh) into at most maxCharts connected charts, with at
        /// least minCharts (if there are that many triangles per connected part); returns the chart count.
        /// Each added chart costs one pass over the region, so K charts take time in K times its size. From
        /// batchFrom charts on, a pass adds up to K / 64 charts, each at the worst triangle of one of the worst
        /// charts; below it (and by default) one.
        /// </summary>
        internal static int Segment(DMesh3 mesh, IList<int> tris, double maxNormalAngleDeg, int maxCharts, double compactness,
            int lloydIterations, int minCharts, out int[] labels, out double maxAngleDeg, int batchFrom = int.MaxValue)
        {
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
            Func<int, int, double> cost = (t, k) =>
                Math.Max(area[t], minArea) * ((nrm[t] - pN[k]).LengthSquared + compactness * (cen[t] - pC[k]).LengthSquared / D2);

            // add charts one at a time with one Lloyd iteration each, then converge with the full iterations
            maxAngleDeg = 0;
            bool final = false;
            // from batchFrom charts on: a pass regrows only the charts that got a new seed (their triangles stay connected
            // to one of the two seeds), and everything again when the chart count has grown by a quarter
            List<int> changed = null;
            int lastFull = 0;
            int[] owner = labels;
            Action regrow = () => {
                if (changed == null || final) grow(seeds, nbr, owner, cost);
                else growIn(changed, seeds, nbr, owner, cost);
            };
            while (true) {
                for (int iter = 0; iter < (final ? Math.Max(1, lloydIterations) : 1); ++iter) {
                    regrow();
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
                regrow();

                // worst triangle: largest normal deviation (ties, eg in a flat chart: farthest from the seed);
                // slivers (eg from marching cubes) have arbitrary normals and do not count
                // (and are never seeds: a chart seeded at a cap keeps a zero normal and stays a single cap)
                int worst = -1; double worstAngle = -1, worstDist = -1;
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
                bool canAdd = seeds.Count < maxCharts && !seeds.Contains(worst) && !(seeds.Count >= minCharts && worstAngle < 1e-6);
                if (!needMore || !canAdd) {
                    if (final) break;
                    final = true;     // converge, then check again
                    continue;
                }
                final = false;
                // in a flat region the deviation is about the same everywhere: seed at the farthest triangle
                if (worstAngle < 1e-3) {
                    double far = -1;
                    for (int pass = 0; pass < 2 && far < 0; ++pass)
                        for (int t = 0; t < n; ++t) {
                            if (pass == 0 && area[t] < sliverArea) continue;
                            double dist = (cen[t] - cen[seeds[labels[t]]]).LengthSquared;
                            if (dist > far && !seeds.Contains(t)) { far = dist; worst = t; }
                        }
                }
                int batch = worstAngle >= 1e-3 && seeds.Count >= batchFrom ? Math.Min(seeds.Count / 64, maxCharts - seeds.Count) : 1;
                bool near = worstAngle >= 1e-3 && seeds.Count >= batchFrom && 4 * seeds.Count < 5 * lastFull;
                if (!near) lastFull = seeds.Count;
                int old = seeds.Count, worstChart = labels[worst];
                List<int> more = batch > 1 ? worstPerChart(seeds, pN, nrm, cen, area, sliverArea, labels, maxNormalAngleDeg, labels[worst], batch - 1) : null;
                seeds.Add(worst);
                pN.Add(nrm[worst]); pC.Add(cen[worst]);
                if (more != null)
                    foreach (int t in more) {
                        seeds.Add(t);
                        pN.Add(nrm[t]); pC.Add(cen[t]);
                    }
                changed = null;
                if (near) {
                    changed = new List<int> { worstChart };
                    if (more != null)
                        foreach (int t in more) changed.Add(labels[t]);
                    for (int k = old; k < seeds.Count; ++k) changed.Add(k);
                }
            }
            return seeds.Count;
        }

        // the worst triangle (largest deviation over maxAngleDeg, ties: farthest from the seed) of each chart but skip,
        // slivers and seeds left out; of these the worst `count`
        static List<int> worstPerChart(List<int> seeds, List<Vector3d> pN, Vector3d[] nrm, Vector3d[] cen, double[] area,
            double sliverArea, int[] labels, double maxAngleDeg, int skip, int count)
        {
            var angle = new double[seeds.Count];
            var dist = new double[seeds.Count];
            var tri = new int[seeds.Count];
            for (int k = 0; k < tri.Length; ++k) tri[k] = -1;
            for (int t = 0; t < labels.Length; ++t) {
                int k = labels[t];
                if (k == skip || area[t] < sliverArea || nrm[t].LengthSquared == 0) continue;
                double ang = Vector3d.AngleD(nrm[t], pN[k]);
                if (!(ang > maxAngleDeg) || t == seeds[k]) continue;
                double d = (cen[t] - cen[seeds[k]]).LengthSquared;
                if (tri[k] < 0 || ang > angle[k] + 1e-9 || (Math.Abs(ang - angle[k]) <= 1e-9 && d > dist[k])) {
                    tri[k] = t; angle[k] = ang; dist[k] = d;
                }
            }
            var order = new List<int>();
            for (int k = 0; k < tri.Length; ++k)
                if (tri[k] >= 0) order.Add(k);
            order.Sort((a, b) => angle[a] != angle[b] ? angle[b].CompareTo(angle[a]) : a.CompareTo(b));
            var result = new List<int>();
            for (int i = 0; i < order.Count && i < count; ++i) result.Add(tri[order[i]]);
            return result;
        }

        // flood from the seeds in order of cost; each triangle joins the chart that reaches it first
        // (a binary heap ordered by (cost, triangle, chart), the order of the Tuple<double, int, int> it replaces)
        static void grow(List<int> seeds, int[][] nbr, int[] labels, Func<int, int, double> cost)
        {
            int n = labels.Length;
            for (int t = 0; t < n; ++t) labels[t] = -1;
            var heap = new GrowHeap(Math.Max(16, 2 * n));
            for (int k = 0; k < seeds.Count; ++k) {
                labels[seeds[k]] = k;
            }
            for (int k = 0; k < seeds.Count; ++k)
                foreach (int m in nbr[seeds[k]])
                    if (labels[m] < 0) heap.Push(cost(m, k), m, k);
            double c; int t0, k0;
            while (heap.Pop(out c, out t0, out k0)) {
                if (labels[t0] >= 0) continue;
                labels[t0] = k0;
                foreach (int m in nbr[t0])
                    if (labels[m] < 0) heap.Push(cost(m, k0), m, k0);
            }
        }

        // as grow, for the charts in `changed` only: their triangles are given out again among their seeds
        static void growIn(List<int> changed, List<int> seeds, int[][] nbr, int[] labels, Func<int, int, double> cost)
        {
            var isChanged = new bool[seeds.Count];
            foreach (int k in changed) isChanged[k] = true;
            int n = labels.Length;
            for (int t = 0; t < n; ++t)
                if (labels[t] >= 0 && isChanged[labels[t]]) labels[t] = -1;
            var heap = new GrowHeap(1024);
            foreach (int k in changed)
                labels[seeds[k]] = k;
            foreach (int k in changed)
                foreach (int m in nbr[seeds[k]])
                    if (labels[m] < 0) heap.Push(cost(m, k), m, k);
            double c; int t0, k0;
            while (heap.Pop(out c, out t0, out k0)) {
                if (labels[t0] >= 0) continue;
                labels[t0] = k0;
                foreach (int m in nbr[t0])
                    if (labels[m] < 0) heap.Push(cost(m, k0), m, k0);
            }
        }

        // min-heap of (cost, triangle, chart) in the order of Tuple.Create(cost, triangle, chart) (double.CompareTo, then ints)
        internal sealed class GrowHeap
        {
            double[] c; int[] t, k; int count;
            internal GrowHeap(int capacity) { c = new double[capacity]; t = new int[capacity]; k = new int[capacity]; }
            static bool less(double c1, int t1, int k1, double c2, int t2, int k2)
            {
                int r = c1.CompareTo(c2);
                if (r != 0) return r < 0;
                if (t1 != t2) return t1 < t2;
                return k1 < k2;
            }
            internal void Push(double cost, int tri, int chart)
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
            internal bool Pop(out double cost, out int tri, out int chart)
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
