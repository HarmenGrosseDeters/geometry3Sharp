// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;

namespace g3
{
    /// <summary>
    /// Deterministic, step-limited triangle-by-triangle greedy UV unfolder used as a last-resort fallback when
    /// disc cutting, flattening or stored-float rounding repair cannot otherwise produce a valid chart.
    ///
    /// Method: Sorkine et al. (2002), "Bounded-distortion Piecewise Mesh Parameterization"; xatlas (MIT) uses a
    /// similar piecewise fallback (PiecewiseParam) for invalid charts. Each chart maintains a single circular
    /// boundary loop so every output chart is guaranteed to be a topological disc (Euler characteristic 1, one
    /// boundary loop), and checks candidate triangles against a two-tier spatial hash grid with exact predicates
    /// (ExactPredicates.Orient2d and UVOverlap.InteriorsOverlap). Degenerate (zero-area) 3D triangles are emitted
    /// as point charts at the origin. All limits are step counts (never wall-clock time) so results repeat exactly.
    /// </summary>
    internal static class UVGreedyUnfolder
    {
        public const int MaxTrisPerChart = 4096;
        public const int MaxStepsPerChart = 65536;
        public const long MaxGlobalSteps = 50000000;

        const double MinAreaScale = 0.5;
        const double MaxAreaScale = 2.0;
        const int MaxGridCellsPerTri = 16;
        const int MaxLargeTrisPerChart = 64;

        public sealed class UnfoldedChart
        {
            public DMesh3 Disc;
            public Vector2d[] UV;
            public int[] ToWorkV;
            public int[] ToWorkT;
            public bool IsPoint;
        }

        struct CandKey : IComparable<CandKey>
        {
            public double Cost;
            public int FaceId;
            public int Slot;

            public int CompareTo(CandKey o)
            {
                int c = Cost.CompareTo(o.Cost);
                if (c != 0) return c;
                c = FaceId.CompareTo(o.FaceId);
                return c != 0 ? c : Slot.CompareTo(o.Slot);
            }
        }

        struct CandVal
        {
            public int ToT, VA, VB, VC;
        }

        // Minimal array-backed binary min-heap (netstandard2.0 compatible; PriorityQueue is .NET 6+).
        sealed class MinHeap
        {
            CandKey[] keys = new CandKey[256];
            CandVal[] vals = new CandVal[256];
            public int Count;

            public void Clear() { Count = 0; }

            public void Push(CandVal v, CandKey k)
            {
                if (Count == keys.Length) {
                    int cap = keys.Length * 2;
                    Array.Resize(ref keys, cap);
                    Array.Resize(ref vals, cap);
                }
                int i = Count++;
                while (i > 0) {
                    int p = (i - 1) >> 1;
                    if (k.CompareTo(keys[p]) >= 0) break;
                    keys[i] = keys[p];
                    vals[i] = vals[p];
                    i = p;
                }
                keys[i] = k;
                vals[i] = v;
            }

            public CandVal Pop()
            {
                CandVal res = vals[0];
                int last = --Count;
                if (last > 0) {
                    CandKey k = keys[last];
                    CandVal v = vals[last];
                    int i = 0;
                    while (true) {
                        int l = (i << 1) + 1;
                        if (l >= last) break;
                        int r = l + 1;
                        int m = (r < last && keys[r].CompareTo(keys[l]) < 0) ? r : l;
                        if (k.CompareTo(keys[m]) <= 0) break;
                        keys[i] = keys[m];
                        vals[i] = vals[m];
                        i = m;
                    }
                    keys[i] = k;
                    vals[i] = v;
                }
                return res;
            }
        }

        sealed class TriGrid
        {
            double invH;
            double slitEps;
            double slitEpsSq;
            readonly Dictionary<long, List<int>> cells = new Dictionary<long, List<int>>(256, EdgeKeyComparer.Instance);
            readonly List<long> touched = new List<long>(256);
            readonly List<int> large = new List<int>(64);
            int maxLargeTris = MaxLargeTrisPerChart;
            int curStamp = 1;

            struct Entry
            {
                public int V0, V1, V2;
                public Vector2d A, B, C;
                public double MinX, MinY, MaxX, MaxY;
                public int Stamp;
            }

            readonly List<Entry> entries = new List<Entry>(256);

            static long CellKey(int ix, int iy)
            {
                return (((long)(ix + 0x20000000)) << 32) | (uint)(iy + 0x20000000);
            }

            int Cell(double v)
            {
                double c = Math.Floor(v * invH);
                if (c < -0x1F000000) return -0x1F000000;
                if (c > 0x1F000000) return 0x1F000000;
                return (int)c;
            }

            static double PointSegDistSq(Vector2d p, Vector2d a, Vector2d b)
            {
                Vector2d ab = b - a;
                double lenSq = ab.x * ab.x + ab.y * ab.y;
                if (!(lenSq > 0))
                    return (p - a).LengthSquared;
                double t = ((p.x - a.x) * ab.x + (p.y - a.y) * ab.y) / lenSq;
                if (t < 0) t = 0;
                else if (t > 1) t = 1;
                double dx = p.x - (a.x + t * ab.x);
                double dy = p.y - (a.y + t * ab.y);
                return dx * dx + dy * dy;
            }

            bool ConflictsWithEntry(int va, int vb, int vc, Vector2d a, Vector2d b, Vector2d c, Entry e)
            {
                if (UVOverlap.InteriorsOverlap(a, b, c, e.A, e.B, e.C))
                    return true;
                // Guard against near-zero-width slits that cross by 0.5 ULP when rounded to float.
                if (va != e.V0 && va != e.V1 && va != e.V2) {
                    if (PointSegDistSq(a, e.A, e.B) <= slitEpsSq || PointSegDistSq(a, e.B, e.C) <= slitEpsSq || PointSegDistSq(a, e.C, e.A) <= slitEpsSq)
                        return true;
                }
                if (vb != e.V0 && vb != e.V1 && vb != e.V2) {
                    if (PointSegDistSq(b, e.A, e.B) <= slitEpsSq || PointSegDistSq(b, e.B, e.C) <= slitEpsSq || PointSegDistSq(b, e.C, e.A) <= slitEpsSq)
                        return true;
                }
                if (vc != e.V0 && vc != e.V1 && vc != e.V2) {
                    if (PointSegDistSq(c, e.A, e.B) <= slitEpsSq || PointSegDistSq(c, e.B, e.C) <= slitEpsSq || PointSegDistSq(c, e.C, e.A) <= slitEpsSq)
                        return true;
                }
                if (e.V0 != va && e.V0 != vb && e.V0 != vc) {
                    if (PointSegDistSq(e.A, a, b) <= slitEpsSq || PointSegDistSq(e.A, b, c) <= slitEpsSq || PointSegDistSq(e.A, c, a) <= slitEpsSq)
                        return true;
                }
                if (e.V1 != va && e.V1 != vb && e.V1 != vc) {
                    if (PointSegDistSq(e.B, a, b) <= slitEpsSq || PointSegDistSq(e.B, b, c) <= slitEpsSq || PointSegDistSq(e.B, c, a) <= slitEpsSq)
                        return true;
                }
                if (e.V2 != va && e.V2 != vb && e.V2 != vc) {
                    if (PointSegDistSq(e.C, a, b) <= slitEpsSq || PointSegDistSq(e.C, b, c) <= slitEpsSq || PointSegDistSq(e.C, c, a) <= slitEpsSq)
                        return true;
                }
                return false;
            }

            public void Reset(double h, int maxLargeTrisPerChart)
            {
                for (int i = 0; i < touched.Count; ++i)
                    cells[touched[i]].Clear();
                touched.Clear();
                large.Clear();
                entries.Clear();
                double cellH = Math.Max(h, 1e-12);
                invH = 1.0 / cellH;
                slitEps = 1e-6 * cellH;
                slitEpsSq = slitEps * slitEps;
                maxLargeTris = maxLargeTrisPerChart;
                curStamp = 1;
            }

            public bool OverlapsAny(int va, int vb, int vc, Vector2d a, Vector2d b, Vector2d c, out long tests)
            {
                tests = 0;
                double minX = Math.Min(a.x, Math.Min(b.x, c.x)) - slitEps;
                double maxX = Math.Max(a.x, Math.Max(b.x, c.x)) + slitEps;
                double minY = Math.Min(a.y, Math.Min(b.y, c.y)) - slitEps;
                double maxY = Math.Max(a.y, Math.Max(b.y, c.y)) + slitEps;

                for (int i = 0; i < large.Count; ++i) {
                    Entry e = entries[large[i]];
                    if (!(minX < e.MaxX && e.MinX < maxX && minY < e.MaxY && e.MinY < maxY)) continue;
                    tests++;
                    if (ConflictsWithEntry(va, vb, vc, a, b, c, e)) return true;
                }

                int x0 = Cell(minX), x1 = Cell(maxX), y0 = Cell(minY), y1 = Cell(maxY);
                long span = (long)(x1 - x0 + 1) * (y1 - y0 + 1);
                if (span > MaxGridCellsPerTri && large.Count >= maxLargeTris) {
                    tests++;
                    return true;
                }
                if (span > MaxGridCellsPerTri) {
                    for (int i = 0; i < entries.Count; ++i) {
                        Entry e = entries[i];
                        if (!(minX < e.MaxX && e.MinX < maxX && minY < e.MaxY && e.MinY < maxY)) continue;
                        tests++;
                        if (ConflictsWithEntry(va, vb, vc, a, b, c, e)) return true;
                    }
                    return false;
                }

                int st = ++curStamp;
                for (int iy = y0; iy <= y1; ++iy) {
                    for (int ix = x0; ix <= x1; ++ix) {
                        List<int> list;
                        if (!cells.TryGetValue(CellKey(ix, iy), out list)) continue;
                        for (int k = 0; k < list.Count; ++k) {
                            int idx = list[k];
                            Entry e = entries[idx];
                            if (e.Stamp == st) continue;
                            e.Stamp = st;
                            entries[idx] = e;
                            if (!(minX < e.MaxX && e.MinX < maxX && minY < e.MaxY && e.MinY < maxY)) continue;
                            tests++;
                            if (ConflictsWithEntry(va, vb, vc, a, b, c, e)) return true;
                        }
                    }
                }
                return false;
            }

            public void Add(int va, int vb, int vc, Vector2d a, Vector2d b, Vector2d c)
            {
                double minX = Math.Min(a.x, Math.Min(b.x, c.x));
                double maxX = Math.Max(a.x, Math.Max(b.x, c.x));
                double minY = Math.Min(a.y, Math.Min(b.y, c.y));
                double maxY = Math.Max(a.y, Math.Max(b.y, c.y));
                int idx = entries.Count;
                entries.Add(new Entry {
                    V0 = va, V1 = vb, V2 = vc,
                    A = a, B = b, C = c,
                    MinX = minX, MinY = minY, MaxX = maxX, MaxY = maxY,
                    Stamp = 0
                });
                int x0 = Cell(minX), x1 = Cell(maxX), y0 = Cell(minY), y1 = Cell(maxY);
                if ((long)(x1 - x0 + 1) * (y1 - y0 + 1) > MaxGridCellsPerTri) {
                    large.Add(idx);
                    return;
                }
                for (int iy = y0; iy <= y1; ++iy) {
                    for (int ix = x0; ix <= x1; ++ix) {
                        long k = CellKey(ix, iy);
                        List<int> list;
                        if (!cells.TryGetValue(k, out list)) {
                            list = new List<int>(8);
                            cells[k] = list;
                        }
                        if (list.Count == 0) touched.Add(k);
                        list.Add(idx);
                    }
                }
            }
        }

        static long EdgeKey(int a, int b)
        {
            return a < b ? (((long)a << 32) | (uint)b) : (((long)b << 32) | (uint)a);
        }

        static bool DirectedEdgeInTri(Index3i f, int a, int b)
        {
            return (f.a == a && f.b == b) || (f.b == a && f.c == b) || (f.c == a && f.a == b);
        }

        static int OppositeVertex(Index3i f, int a, int b)
        {
            if (f.a != a && f.a != b) return f.a;
            if (f.b != a && f.b != b) return f.b;
            return f.c;
        }

        static bool TryEmbedSingleTri(Vector3d p0, Vector3d p1, Vector3d p2, out Vector2d u0, out Vector2d u1, out Vector2d u2)
        {
            u0 = u1 = u2 = Vector2d.Zero;
            if (new TriangleFrame(p0, p1, p2).Degenerate) return false;
            // Rotate longest edge onto +x so single-triangle charts keep maximum float height across 0/90 deg packing.
            double l01 = p0.DistanceSquared(p1);
            double l12 = p1.DistanceSquared(p2);
            double l20 = p2.DistanceSquared(p0);
            int shift = (l12 >= l01 && l12 >= l20) ? 1 : (l20 >= l01 && l20 >= l12) ? 2 : 0;
            Vector3d a = shift == 0 ? p0 : shift == 1 ? p1 : p2;
            Vector3d b = shift == 0 ? p1 : shift == 1 ? p2 : p0;
            Vector3d c = shift == 0 ? p2 : shift == 1 ? p0 : p1;

            Vector3d d1 = b - a;
            Vector3d d2 = c - a;
            double x1 = d1.Length;
            if (!(x1 > 0) || !MathUtil.IsFinite(x1)) return false;
            Vector3d e1 = d1 / x1;
            Vector3d n = e1.Cross(d2);
            double nLen = n.Length;
            if (!(nLen > 0) || !MathUtil.IsFinite(nLen)) return false;
            Vector3d e2 = (n / nLen).Cross(e1);
            Vector2d ua = Vector2d.Zero;
            Vector2d ub = new Vector2d(x1, 0);
            Vector2d uc = new Vector2d(d2.Dot(e1), d2.Dot(e2));
            if (!MathUtil.IsFinite(uc.x) || !MathUtil.IsFinite(uc.y)) return false;
            if (ExactPredicates.Orient2d(ua, ub, uc) <= 0) return false;

            if (shift == 0) { u0 = ua; u1 = ub; u2 = uc; }
            else if (shift == 1) { u1 = ua; u2 = ub; u0 = uc; }
            else { u2 = ua; u0 = ub; u1 = uc; }
            return true;
        }

        static bool TryUnfoldAcrossEdge(
            Vector3d a3, Vector3d b3, Vector3d c3,
            Vector2d ua, Vector2d ub,
            out Vector2d uc)
        {
            uc = Vector2d.Zero;
            Vector3d e3 = b3 - a3;
            double len3 = e3.Length;
            if (!(len3 > 0) || !MathUtil.IsFinite(len3)) return false;
            Vector3d dir3 = e3 / len3;
            Vector3d ac = c3 - a3;
            double x = ac.Dot(dir3);
            Vector3d perp3 = ac - x * dir3;
            double h = perp3.Length;
            if (!(h > 0) || !MathUtil.IsFinite(h)) return false;

            Vector2d e2 = ub - ua;
            double len2 = e2.Length;
            if (!(len2 > 0) || !MathUtil.IsFinite(len2)) return false;
            double s = len2 / len3;
            Vector2d dir2 = e2 / len2;
            // Neighbor runs vb -> va -> vc, so vc must lie to the right of va -> vb (left of vb -> va).
            Vector2d perp2 = new Vector2d(dir2.y, -dir2.x);
            uc = ua + s * (x * dir2 + h * perp2);
            return MathUtil.IsFinite(uc.x) && MathUtil.IsFinite(uc.y);
        }

        static bool CheckStretch(Vector3d p0, Vector3d p1, Vector3d p2, Vector2d u0, Vector2d u1, Vector2d u2, double maxConf)
        {
            Vector3d d1 = p1 - p0, d2 = p2 - p0;
            double x1 = d1.Length;
            if (!(x1 > 0)) return false;
            Vector3d e1 = d1 / x1;
            Vector3d n = e1.Cross(d2);
            double nLen = n.Length;
            if (!(nLen > 0)) return false;
            Vector3d e2 = (n / nLen).Cross(e1);
            double x2 = d2.Dot(e1), y2 = d2.Dot(e2);
            if (!(Math.Abs(y2) > 0)) return false;

            Vector2d q1 = u1 - u0, q2 = u2 - u0;
            double ja = q1.x / x1, jc = q1.y / x1;
            double jb = (q2.x - ja * x2) / y2, jd = (q2.y - jc * x2) / y2;
            double E = 0.5 * (ja * ja + jc * jc + jb * jb + jd * jd);
            double det = ja * jd - jb * jc;
            if (!(det >= MinAreaScale && det <= MaxAreaScale)) return false;
            double disc = Math.Sqrt(Math.Max(0.0, E * E - det * det));
            double s1 = Math.Sqrt(Math.Max(0.0, E + disc));
            double s2 = Math.Sqrt(Math.Max(0.0, E - disc));
            if (!(s2 > 0)) return false;
            return s1 / s2 <= maxConf;
        }

        static UnfoldedChart BuildSingleTriChart(DMesh3 work, int wt, Vector2d u0, Vector2d u1, Vector2d u2, bool isPoint)
        {
            Index3i f = work.GetTriangle(wt);
            var disc = new DMesh3(MeshComponents.None);
            int a = disc.AppendVertex(work.GetVertex(f.a));
            int b = disc.AppendVertex(work.GetVertex(f.b));
            int c = disc.AppendVertex(work.GetVertex(f.c));
            disc.AppendTriangle(a, b, c);
            return new UnfoldedChart {
                Disc = disc,
                UV = new[] { u0, u1, u2 },
                ToWorkV = new[] { f.a, f.b, f.c },
                ToWorkT = new[] { wt },
                IsPoint = isPoint
            };
        }

        /// <summary>
        /// Splits a region unconditionally into one isometric single-triangle disc chart per non-degenerate triangle
        /// and point charts for degenerate 3D triangles.
        /// </summary>
        public static List<UnfoldedChart> SplitToSingleTriangles(DMesh3 work, IList<int> regionTris)
        {
            var sorted = new int[regionTris.Count];
            for (int i = 0; i < regionTris.Count; ++i) sorted[i] = regionTris[i];
            Array.Sort(sorted);

            var result = new List<UnfoldedChart>(sorted.Length);
            for (int i = 0; i < sorted.Length; ++i) {
                int wt = sorted[i];
                Index3i f = work.GetTriangle(wt);
                Vector2d u0, u1, u2;
                if (TryEmbedSingleTri(work.GetVertex(f.a), work.GetVertex(f.b), work.GetVertex(f.c), out u0, out u1, out u2))
                    result.Add(BuildSingleTriChart(work, wt, u0, u1, u2, false));
                else
                    result.Add(BuildSingleTriChart(work, wt, Vector2d.Zero, Vector2d.Zero, Vector2d.Zero, true));
            }
            return result;
        }

        /// <summary>
        /// Greedily unfolds the given work-mesh triangles into overlap-free, flip-free topological disc charts.
        /// Deterministic and step-limited via globalSteps.
        /// </summary>
        public static List<UnfoldedChart> Unfold(DMesh3 work, IList<int> regionTris, double maxConformalDistortion, ref long globalSteps,
            int maxTrisPerChart = MaxTrisPerChart, int maxStepsPerChart = MaxStepsPerChart,
            long maxGlobalSteps = MaxGlobalSteps, int maxLargeTrisPerChart = MaxLargeTrisPerChart)
        {
            var result = new List<UnfoldedChart>();
            if (regionTris.Count == 0)
                return result;

            var sorted = new int[regionTris.Count];
            for (int i = 0; i < regionTris.Count; ++i) sorted[i] = regionTris[i];
            Array.Sort(sorted);

            double maxConf = Math.Max(1.01, Math.Min(2.0, maxConformalDistortion));

            // Compact local index maps so unfolding a small chart inside a huge mesh allocates O(regionTris).
            var localOfT = new Dictionary<int, int>(sorted.Length);
            var localOfV = new Dictionary<int, int>(sorted.Length);
            var worldOfV = new List<int>(sorted.Length);
            for (int i = 0; i < sorted.Length; ++i) {
                int wt = sorted[i];
                localOfT[wt] = i;
                Index3i f = work.GetTriangle(wt);
                for (int j = 0; j < 3; ++j) {
                    int wv = f[j];
                    if (!localOfV.ContainsKey(wv)) {
                        localOfV[wv] = worldOfV.Count;
                        worldOfV.Add(wv);
                    }
                }
            }

            int nT = sorted.Length;
            int nV = worldOfV.Count;
            var triNrm = new Vector3d[nT];
            var triDeg = new bool[nT];
            var assigned = new bool[nT];
            for (int i = 0; i < nT; ++i) {
                int wt = sorted[i];
                Index3i f = work.GetTriangle(wt);
                Vector3d a = work.GetVertex(f.a), b = work.GetVertex(f.b), c = work.GetVertex(f.c);
                if (new TriangleFrame(a, b, c).Degenerate) {
                    triDeg[i] = true;
                    assigned[i] = true;
                    result.Add(BuildSingleTriChart(work, wt, Vector2d.Zero, Vector2d.Zero, Vector2d.Zero, true));
                } else {
                    Vector3d cr = (b - a).Cross(c - a);
                    double len = cr.Length;
                    if (!(len > 0) || !MathUtil.IsFinite(len)) {
                        triDeg[i] = true;
                        assigned[i] = true;
                        result.Add(BuildSingleTriChart(work, wt, Vector2d.Zero, Vector2d.Zero, Vector2d.Zero, true));
                    } else
                        triNrm[i] = cr / len;
                }
            }

            var vStamp = new int[nV];
            var vUV = new Vector2d[nV];
            var bNext = new int[nV];
            var bPrev = new int[nV];
            var vLocal = new int[nV];
            var chartEdges = new HashSet<long>(EdgeKeyComparer.Instance);
            var chartVerts = new List<int>(256);
            var chartTris = new List<int>(256);
            var grid = new TriGrid();
            var pq = new MinHeap();
            int curStamp = 1;

            for (int seedLi = 0; seedLi < nT; ++seedLi) {
                if (assigned[seedLi]) continue;
                int seedWt = sorted[seedLi];
                Index3i sf = work.GetTriangle(seedWt);
                Vector3d sp0 = work.GetVertex(sf.a), sp1 = work.GetVertex(sf.b), sp2 = work.GetVertex(sf.c);
                Vector2d su0, su1, su2;
                if (!TryEmbedSingleTri(sp0, sp1, sp2, out su0, out su1, out su2)) {
                    assigned[seedLi] = true;
                    result.Add(BuildSingleTriChart(work, seedWt, Vector2d.Zero, Vector2d.Zero, Vector2d.Zero, true));
                    continue;
                }
                if (globalSteps >= maxGlobalSteps) {
                    assigned[seedLi] = true;
                    result.Add(BuildSingleTriChart(work, seedWt, su0, su1, su2, false));
                    continue;
                }

                double seedEdge = (sp0.Distance(sp1) + sp1.Distance(sp2) + sp2.Distance(sp0)) / 3.0;
                double seedEdgeSafe = Math.Max(seedEdge, 1e-12);
                Vector3d seedCenter = (sp0 + sp1 + sp2) / 3.0;

                curStamp++;
                chartVerts.Clear();
                chartTris.Clear();
                chartEdges.Clear();
                pq.Clear();
                grid.Reset(2.0 * seedEdgeSafe, maxLargeTrisPerChart);

                int lv0 = localOfV[sf.a], lv1 = localOfV[sf.b], lv2 = localOfV[sf.c];
                vStamp[lv0] = curStamp; vUV[lv0] = su0; chartVerts.Add(lv0);
                vStamp[lv1] = curStamp; vUV[lv1] = su1; chartVerts.Add(lv1);
                vStamp[lv2] = curStamp; vUV[lv2] = su2; chartVerts.Add(lv2);

                // Seed single circular CCW boundary loop: lv0 -> lv1 -> lv2 -> lv0.
                bNext[lv0] = lv1; bPrev[lv1] = lv0;
                bNext[lv1] = lv2; bPrev[lv2] = lv1;
                bNext[lv2] = lv0; bPrev[lv0] = lv2;
                int bLen = 3;
                chartEdges.Add(EdgeKey(lv0, lv1));
                chartEdges.Add(EdgeKey(lv1, lv2));
                chartEdges.Add(EdgeKey(lv2, lv0));

                grid.Add(lv0, lv1, lv2, su0, su1, su2);
                chartTris.Add(seedWt);
                assigned[seedLi] = true;

                int slot = 0;
                Action<int, int> enqueueNeighbors = (wt, wLi) => {
                    Index3i wf = work.GetTriangle(wt);
                    Index3i te = work.GetTriEdges(wt);
                    for (int j = 0; j < 3; ++j) {
                        Index2i et = work.GetEdgeT(te[j]);
                        if (et.b == DMesh3.InvalidID) continue;
                        int nbWt = et.a == wt ? et.b : et.a;
                        int nbLi;
                        if (!localOfT.TryGetValue(nbWt, out nbLi) || assigned[nbLi]) continue;
                        Index2i ev = work.GetEdgeV(te[j]);
                        int va = ev.a, vb = ev.b;
                        if (!DirectedEdgeInTri(wf, va, vb)) { int tmp = va; va = vb; vb = tmp; }
                        Index3i nf = work.GetTriangle(nbWt);
                        if (!DirectedEdgeInTri(nf, vb, va)) continue;
                        int vc = OppositeVertex(nf, vb, va);
                        Vector3d nc = (work.GetVertex(nf.a) + work.GetVertex(nf.b) + work.GetVertex(nf.c)) / 3.0;
                        double nDot = MathUtil.Clamp(triNrm[wLi].Dot(triNrm[nbLi]), -1.0, 1.0);
                        double cost = (1.0 - nDot) + 0.05 * (nc.Distance(seedCenter) / seedEdgeSafe);
                        pq.Push(new CandVal { ToT = nbWt, VA = va, VB = vb, VC = vc },
                            new CandKey { Cost = cost, FaceId = nbWt, Slot = slot++ });
                    }
                };
                enqueueNeighbors(seedWt, seedLi);

                int chartSteps = 0;
                while (pq.Count > 0 && chartTris.Count < maxTrisPerChart && chartSteps < maxStepsPerChart && globalSteps < maxGlobalSteps) {
                    CandVal cv = pq.Pop();
                    chartSteps++;
                    globalSteps++;
                    int nbLi = localOfT[cv.ToT];
                    if (assigned[nbLi]) continue;

                    int la = localOfV[cv.VA], lb = localOfV[cv.VB], lc = localOfV[cv.VC];
                    // Defensive disc invariants: edge la -> lb must still lie on the single circular boundary loop,
                    // and closing an ear requires bLen >= 4 and no duplicate interior edge (also backed by Orient2d
                    // and exact TriGrid.OverlapsAny below).
                    if (bNext[la] != lb) continue;

                    Vector2d ua = vUV[la], ub = vUV[lb], uc;
                    bool hasVc = vStamp[lc] == curStamp;
                    int earMode = 0; // 0 = new vertex, 1 = close at lb (bNext[lb]==lc), 2 = close at la (bPrev[la]==lc)
                    if (hasVc) {
                        if (bLen < 4) continue;
                        if (bNext[lb] == lc && !chartEdges.Contains(EdgeKey(la, lc))) earMode = 1;
                        else if (bPrev[la] == lc && !chartEdges.Contains(EdgeKey(lc, lb))) earMode = 2;
                        else continue;
                        uc = vUV[lc];
                        if (ExactPredicates.Orient2d(ub, ua, uc) <= 0) continue;
                        if (!CheckStretch(work.GetVertex(cv.VB), work.GetVertex(cv.VA), work.GetVertex(cv.VC), ub, ua, uc, maxConf)) continue;
                    } else {
                        if (!TryUnfoldAcrossEdge(work.GetVertex(cv.VA), work.GetVertex(cv.VB), work.GetVertex(cv.VC), ua, ub, out uc)) continue;
                        if (ExactPredicates.Orient2d(ub, ua, uc) <= 0) continue;
                    }

                    long tests;
                    bool hits = grid.OverlapsAny(lb, la, lc, ub, ua, uc, out tests);
                    chartSteps += (int)Math.Min(tests, 10000);
                    globalSteps += tests;
                    if (hits) continue;

                    if (earMode == 0) {
                        vStamp[lc] = curStamp;
                        vUV[lc] = uc;
                        chartVerts.Add(lc);
                        bNext[la] = lc; bPrev[lc] = la;
                        bNext[lc] = lb; bPrev[lb] = lc;
                        bLen++;
                        chartEdges.Add(EdgeKey(la, lc));
                        chartEdges.Add(EdgeKey(lc, lb));
                    } else if (earMode == 1) {
                        bNext[lb] = bPrev[lb] = -1;
                        bNext[la] = lc; bPrev[lc] = la;
                        bLen--;
                        chartEdges.Add(EdgeKey(la, lc));
                    } else {
                        bNext[la] = bPrev[la] = -1;
                        bNext[lc] = lb; bPrev[lb] = lc;
                        bLen--;
                        chartEdges.Add(EdgeKey(lc, lb));
                    }

                    grid.Add(lb, la, lc, ub, ua, uc);
                    chartTris.Add(cv.ToT);
                    assigned[nbLi] = true;
                    enqueueNeighbors(cv.ToT, nbLi);
                }

                // Convert compact local vertices back to work vertex IDs for disc creation.
                if (chartTris.Count == 1) {
                    result.Add(BuildSingleTriChart(work, seedWt, su0, su1, su2, false));
                } else {
                    var disc = new DMesh3(MeshComponents.None);
                    var uv = new Vector2d[chartVerts.Count];
                    var toV = new int[chartVerts.Count];
                    for (int i = 0; i < chartVerts.Count; ++i) {
                        int lv = chartVerts[i];
                        int wv = worldOfV[lv];
                        disc.AppendVertex(work.GetVertex(wv));
                        uv[i] = vUV[lv];
                        toV[i] = wv;
                        vLocal[lv] = i;
                    }
                    var toT = new int[chartTris.Count];
                    for (int i = 0; i < chartTris.Count; ++i) {
                        int wt = chartTris[i];
                        Index3i f = work.GetTriangle(wt);
                        disc.AppendTriangle(vLocal[localOfV[f.a]], vLocal[localOfV[f.b]], vLocal[localOfV[f.c]]);
                        toT[i] = wt;
                    }
                    result.Add(new UnfoldedChart {
                        Disc = disc,
                        UV = uv,
                        ToWorkV = toV,
                        ToWorkT = toT,
                        IsPoint = false
                    });
                }
            }
            return result;
        }
    }
}
