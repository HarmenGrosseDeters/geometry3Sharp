// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;

namespace g3
{
    /// <summary>
    /// Exact test of a UV layout for overlaps: pairs of UV triangles whose interiors intersect, and UV triangles
    /// that are inverted (clockwise) or degenerate (zero area). Uses the exact orientation predicate
    /// (ExactPredicates.Orient2d) on the double coordinates, so touching triangles (shared edges and vertices,
    /// charts that only touch) are never reported and every reported pair really overlaps.
    ///
    /// Two triangles with disjoint interiors are separated by the line through one of their six edges
    /// (separating axis theorem for convex polygons), which is what is tested. Candidate pairs come from a
    /// hierarchy of uniform grids over the UV bounding box (cells of twice the median size of the triangles of
    /// each level), so that mixed triangle sizes stay near linear.
    /// </summary>
    public class UVOverlap
    {
        /// <summary> pairs of triangle ids whose UV interiors overlap </summary>
        public int OverlappingPairs;
        /// <summary> triangles with negative UV orientation (clockwise) </summary>
        public int InvertedTriangles;
        /// <summary> triangles with zero UV area (exactly collinear corners) </summary>
        public int DegenerateTriangles;
        /// <summary> ids of the inverted triangles (all of them) </summary>
        public List<int> InvertedTriangleIds = new List<int>();
        /// <summary> ids of the degenerate triangles (all of them) </summary>
        public List<int> DegenerateTriangleIds = new List<int>();
        /// <summary> the overlapping pairs (at most MaxReportedPairs) </summary>
        public List<Index2i> Pairs = new List<Index2i>();
        public int MaxReportedPairs = 100;

        /// <summary> no overlaps, no inverted and no degenerate UV triangles </summary>
        public bool IsInjective { get { return OverlappingPairs == 0 && InvertedTriangles == 0 && DegenerateTriangles == 0; } }

        /// <summary> test the UVs (by vertex id) of the triangles of the mesh </summary>
        public static UVOverlap Compute(DMesh3 mesh, IList<Vector2d> uv, int maxReportedPairs = 100)
        {
            var r = new UVOverlap() { MaxReportedPairs = maxReportedPairs };
            r.compute(mesh, uv);
            return r;
        }

        // only overlapping pairs for which this is true are counted and stored (the triangle ids, in either order)
        Func<int, int, bool> pairFilter;

        /// <summary> as Compute, counting and storing only the overlapping pairs that pass the filter </summary>
        internal static UVOverlap Compute(DMesh3 mesh, IList<Vector2d> uv, int maxReportedPairs, Func<int, int, bool> pairFilter)
        {
            var r = new UVOverlap() { MaxReportedPairs = maxReportedPairs, pairFilter = pairFilter };
            r.compute(mesh, uv, false);
            return r;
        }

        /// <summary> as Compute, stopping at the first overlapping pair (or inverted triangle) when stopAtFirst is true </summary>
        internal static UVOverlap Compute(DMesh3 mesh, IList<Vector2d> uv, int maxReportedPairs, bool stopAtFirst)
        {
            var r = new UVOverlap() { MaxReportedPairs = maxReportedPairs };
            r.compute(mesh, uv, stopAtFirst);
            return r;
        }

        /// <summary> test the vertex UVs of the mesh </summary>
        public static UVOverlap Compute(DMesh3 mesh)
        {
            if (!mesh.HasVertexUVs)
                throw new ArgumentException("UVOverlap.Compute: mesh has no vertex UVs");
            Vector2d[] uv = new Vector2d[mesh.MaxVertexID];
            foreach (int vid in mesh.VertexIndices())
                uv[vid] = (Vector2d)mesh.GetVertexUV(vid);
            return Compute(mesh, uv);
        }

        struct Tri
        {
            public int Id;
            public Vector2d A, B, C;   // counter-clockwise
            public AxisAlignedBox2d Box;
        }

        internal static int ParallelTriangleThreshold = 4096;
        static readonly bool EarlyInverted = Environment.GetEnvironmentVariable("UVT_EARLYINV") == "1";

        void compute(DMesh3 mesh, IList<Vector2d> uv, bool stopAtFirst = false)
        {
            int nt = mesh.TriangleCount;
            int[] tids = new int[nt];
            if (mesh.IsCompactT) {
                for (int i = 0; i < nt; ++i) tids[i] = i;
            } else {
                int k = 0;
                foreach (int tid in mesh.TriangleIndices()) tids[k++] = tid;
            }

            Tri[] tris;
            int triCount = 0;
            AxisAlignedBox2d all = AxisAlignedBox2d.Empty;
            if (nt >= ParallelTriangleThreshold) {
                if (uv == null || uv.Count < mesh.MaxVertexID) {
                    for (int k = 0; k < nt; ++k) {
                        Index3i t = mesh.GetTriangle(tids[k]);
                        Vector2d a = uv[t.a], b = uv[t.b], c = uv[t.c];
                    }
                }
                var status = new byte[nt]; // 0 = valid, 1 = degen, 2 = inverted
                tris = new Tri[nt];
                int nBlocks = Math.Min(32, Math.Max(2, nt / 1024));
                gParallel.ForRange(nBlocks, bi => {
                    int k0 = (int)((long)bi * nt / nBlocks);
                    int k1 = (int)((long)(bi + 1) * nt / nBlocks);
                    for (int k = k0; k < k1; ++k) {
                        int tid = tids[k];
                        Index3i t = mesh.GetTriangle(tid);
                        Vector2d a = uv[t.a], b = uv[t.b], c = uv[t.c];
                        if (!finite(a) || !finite(b) || !finite(c)) { status[k] = 1; continue; }
                        int o = ExactPredicates.Orient2d(a, b, c);
                        if (o == 0) { status[k] = 1; continue; }
                        if (o < 0) { status[k] = 2; Vector2d tmp = b; b = c; c = tmp; }
                        AxisAlignedBox2d box = new AxisAlignedBox2d(a);
                        box.Contain(b); box.Contain(c);
                        tris[k] = new Tri() { Id = tid, A = a, B = b, C = c, Box = box };
                    }
                });
                for (int k = 0; k < nt; ++k) {
                    byte st = status[k];
                    if (st == 1) { DegenerateTriangles++; DegenerateTriangleIds.Add(tids[k]); continue; }
                    if (st == 2) { InvertedTriangles++; InvertedTriangleIds.Add(tids[k]); }
                    if (triCount != k) tris[triCount] = tris[k];
                    all.Contain(tris[triCount].Box);
                    triCount++;
                }
            } else {
                tris = new Tri[nt];
                for (int k = 0; k < nt; ++k) {
                    int tid = tids[k];
                    Index3i t = mesh.GetTriangle(tid);
                    Vector2d a = uv[t.a], b = uv[t.b], c = uv[t.c];
                    if (!finite(a) || !finite(b) || !finite(c)) { DegenerateTriangles++; DegenerateTriangleIds.Add(tid); continue; }
                    int o = ExactPredicates.Orient2d(a, b, c);
                    if (o == 0) { DegenerateTriangles++; DegenerateTriangleIds.Add(tid); continue; }   // empty interior
                    if (o < 0) { InvertedTriangles++; InvertedTriangleIds.Add(tid); if (stopAtFirst && EarlyInverted) { UVProf.Count("invertedStop"); return; } Vector2d tmp = b; b = c; c = tmp; }
                    AxisAlignedBox2d box = new AxisAlignedBox2d(a);
                    box.Contain(b); box.Contain(c);
                    tris[triCount] = new Tri() { Id = tid, A = a, B = b, C = c, Box = box };
                    all.Contain(box);
                    triCount++;
                }
            }
            if (stopAtFirst && InvertedTriangles > 0) {
                UVProf.Count("invertedStop");
                return;
            }
            if (triCount < 2)
                return;

            // a hierarchy of uniform grids: each level has cells of about twice the median size of the triangles
            // that did not fit a finer level, and keeps the triangles covering at most LargeCells of its cells (at
            // least half of them). Pairs within a level are tested in the cell of the lower left corner of their
            // box intersection, pairs across levels by looking up the finer triangle in the coarser grids.
            var levels = new List<Level>();
            int[] levelOf = new int[triCount];
            var remaining = new List<int>(triCount);
            for (int i = 0; i < triCount; ++i) remaining.Add(i);
            while (remaining.Count > 0) {
                var level = new Level(tris, remaining, all, levels.Count == MaxLevels - 1);
                foreach (int i in level.Members) levelOf[i] = levels.Count;
                levels.Add(level);
                remaining = level.Rest;
            }

            bool parallel = triCount >= ParallelTriangleThreshold && pairFilter == null && !stopAtFirst;
            int maxPairs = MaxReportedPairs;
            int maxBlocks = Math.Max(8, 8 * Environment.ProcessorCount);

            // Same-level pairs (preserving exact Dictionary insertion order and pair order)
            foreach (Level level in levels) {
                int nc = level.NumCells;
                if (nc == 0) continue;
                if (!parallel || nc < 64 || level.CellTris.Length < ParallelTriangleThreshold) {
                    for (int ci = 0; ci < nc; ++ci) {
                        int key = level.CellKeys[ci];
                        int p0 = level.CellOff[ci], p1 = level.CellOff[ci + 1];
                        for (int p = p0; p < p1; ++p) {
                            Tri s = tris[level.CellTris[p]];
                            for (int q = p + 1; q < p1; ++q) {
                                Tri t = tris[level.CellTris[q]];
                                if (!boxesOverlap(s.Box, t.Box))
                                    continue;
                                int rx = level.CX(Math.Max(s.Box.Min.x, t.Box.Min.x)), ry = level.CY(Math.Max(s.Box.Min.y, t.Box.Min.y));
                                if (ry * level.NX + rx != key)
                                    continue;
                                test(s, t);
                                if (stopAtFirst && OverlappingPairs > 0)
                                    return;
                            }
                        }
                    }
                    continue;
                }
                int nBlocks = Math.Min(nc, maxBlocks);
                var bCount = new int[nBlocks];
                var bPairs = new List<Index2i>[nBlocks];
                int[] cellKeys = level.CellKeys, cellOff = level.CellOff, cellTris = level.CellTris;
                int nx = level.NX;
                gParallel.ForRange(nBlocks, bi => {
                    int c0 = (int)((long)bi * nc / nBlocks);
                    int c1 = (int)((long)(bi + 1) * nc / nBlocks);
                    int cnt = 0;
                    List<Index2i> lp = null;
                    for (int ci = c0; ci < c1; ++ci) {
                        int key = cellKeys[ci];
                        int p0 = cellOff[ci], p1 = cellOff[ci + 1];
                        for (int p = p0; p < p1; ++p) {
                            Tri s = tris[cellTris[p]];
                            for (int q = p + 1; q < p1; ++q) {
                                Tri t = tris[cellTris[q]];
                                if (!boxesOverlap(s.Box, t.Box))
                                    continue;
                                int rx = level.CX(Math.Max(s.Box.Min.x, t.Box.Min.x)), ry = level.CY(Math.Max(s.Box.Min.y, t.Box.Min.y));
                                if (ry * nx + rx != key)
                                    continue;
                                if (InteriorsOverlap(s.A, s.B, s.C, t.A, t.B, t.C)) {
                                    cnt++;
                                    if (maxPairs > 0 && (lp == null || lp.Count < maxPairs)) {
                                        if (lp == null) lp = new List<Index2i>();
                                        lp.Add(new Index2i(Math.Min(s.Id, t.Id), Math.Max(s.Id, t.Id)));
                                    }
                                }
                            }
                        }
                    }
                    bCount[bi] = cnt;
                    bPairs[bi] = lp;
                });
                for (int bi = 0; bi < nBlocks; ++bi) {
                    OverlappingPairs += bCount[bi];
                    if (bPairs[bi] != null && Pairs.Count < maxPairs) {
                        int take = Math.Min(bPairs[bi].Count, maxPairs - Pairs.Count);
                        for (int k = 0; k < take; ++k) Pairs.Add(bPairs[bi][k]);
                    }
                }
            }

            // Cross-level pairs
            if (levels.Count > 1) {
                if (!parallel) {
                    int[] stamp = new int[triCount];
                    for (int i = 0; i < triCount; ++i) {
                        AxisAlignedBox2d b = tris[i].Box;
                        int mark = i + 1;
                        for (int l = levelOf[i] + 1; l < levels.Count; ++l) {
                            Level level = levels[l];
                            int x0 = level.CX(b.Min.x), x1 = level.CX(b.Max.x), y0 = level.CY(b.Min.y), y1 = level.CY(b.Max.y);
                            for (int y = y0; y <= y1; ++y) {
                                int row = y * level.NX;
                                for (int x = x0; x <= x1; ++x) {
                                    int ci = level.FindCell(row + x);
                                    if (ci < 0) continue;
                                    int p0 = level.CellOff[ci], p1 = level.CellOff[ci + 1];
                                    for (int p = p0; p < p1; ++p) {
                                        int j = level.CellTris[p];
                                        if (stamp[j] == mark) continue;
                                        stamp[j] = mark;
                                        if (boxesOverlap(b, tris[j].Box)) {
                                            test(tris[i], tris[j]);
                                            if (stopAtFirst && OverlappingPairs > 0)
                                                return;
                                        }
                                    }
                                }
                            }
                        }
                    }
                    return;
                }
                int nBlocks = Math.Min(triCount, maxBlocks);
                var bCount = new int[nBlocks];
                var bPairs = new List<Index2i>[nBlocks];
                gParallel.ForRange<StampState>(nBlocks, () => new StampState(triCount), (bi, st) => {
                    int i0 = (int)((long)bi * triCount / nBlocks);
                    int i1 = (int)((long)(bi + 1) * triCount / nBlocks);
                    int cnt = 0;
                    List<Index2i> lp = null;
                    int[] stamp = st.Stamp;
                    for (int i = i0; i < i1; ++i) {
                        int mark = st.Next();
                        Tri si = tris[i];
                        AxisAlignedBox2d b = si.Box;
                        for (int l = levelOf[i] + 1; l < levels.Count; ++l) {
                            Level level = levels[l];
                            int x0 = level.CX(b.Min.x), x1 = level.CX(b.Max.x), y0 = level.CY(b.Min.y), y1 = level.CY(b.Max.y);
                            for (int y = y0; y <= y1; ++y) {
                                int row = y * level.NX;
                                for (int x = x0; x <= x1; ++x) {
                                    int ci = level.FindCell(row + x);
                                    if (ci < 0) continue;
                                    int p0 = level.CellOff[ci], p1 = level.CellOff[ci + 1];
                                    for (int p = p0; p < p1; ++p) {
                                        int j = level.CellTris[p];
                                        if (stamp[j] == mark) continue;
                                        stamp[j] = mark;
                                        Tri sj = tris[j];
                                        if (boxesOverlap(b, sj.Box) && InteriorsOverlap(si.A, si.B, si.C, sj.A, sj.B, sj.C)) {
                                            cnt++;
                                            if (maxPairs > 0 && (lp == null || lp.Count < maxPairs)) {
                                                if (lp == null) lp = new List<Index2i>();
                                                lp.Add(new Index2i(Math.Min(si.Id, sj.Id), Math.Max(si.Id, sj.Id)));
                                            }
                                        }
                                    }
                                }
                            }
                        }
                    }
                    bCount[bi] = cnt;
                    bPairs[bi] = lp;
                });
                for (int bi = 0; bi < nBlocks; ++bi) {
                    OverlappingPairs += bCount[bi];
                    if (bPairs[bi] != null && Pairs.Count < maxPairs) {
                        int take = Math.Min(bPairs[bi].Count, maxPairs - Pairs.Count);
                        for (int k = 0; k < take; ++k) Pairs.Add(bPairs[bi][k]);
                    }
                }
            }
        }

        sealed class StampState
        {
            public readonly int[] Stamp;
            int cur;
            public StampState(int n) { Stamp = new int[n]; }
            public int Next()
            {
                if (++cur == int.MaxValue) { Array.Clear(Stamp, 0, Stamp.Length); cur = 1; }
                return cur;
            }
        }

        // interiors can only overlap if the open boxes overlap
        static bool boxesOverlap(AxisAlignedBox2d s, AxisAlignedBox2d t)
        {
            return s.Min.x < t.Max.x && t.Min.x < s.Max.x && s.Min.y < t.Max.y && t.Min.y < s.Max.y;
        }

        const int MaxLevels = 32;
        const int DirectMapLimit = 262144;

        class Level
        {
            public int NX, NY;
            double hx, hy, x0, y0;
            public int NumCells;
            public int[] CellKeys, CellOff, CellTris;
            int[] directMap;
            int[] hashKeys, hashVals;
            int hashMask;
            public List<int> Members = new List<int>(), Rest = new List<int>();

            public Level(Tri[] tris, List<int> items, AxisAlignedBox2d all, bool last)
            {
                int n = items.Count;
                var sizes = new double[n];
                if (n >= ParallelTriangleThreshold) {
                    int nBlocks = Math.Min(32, Math.Max(2, n / 1024));
                    gParallel.ForRange(nBlocks, bi => {
                        int k0 = (int)((long)bi * n / nBlocks);
                        int k1 = (int)((long)(bi + 1) * n / nBlocks);
                        for (int k = k0; k < k1; ++k) {
                            AxisAlignedBox2d b = tris[items[k]].Box;
                            sizes[k] = Math.Max(b.Width, b.Height);
                        }
                    });
                } else {
                    for (int k = 0; k < n; ++k) {
                        AxisAlignedBox2d b = tris[items[k]].Box;
                        sizes[k] = Math.Max(b.Width, b.Height);
                    }
                }
                Array.Sort(sizes);
                double h = 2 * sizes[n / 2];
                double W = Math.Max(all.Width, 1e-300), H = Math.Max(all.Height, 1e-300);
                if (!(h > 0)) h = Math.Max(W, H);
                NX = MathUtil.ToIntSaturating(Math.Min(2048, Math.Max(1, Math.Ceiling(W / h))));
                NY = MathUtil.ToIntSaturating(Math.Min(2048, Math.Max(1, Math.Ceiling(H / h))));
                hx = W / NX; hy = H / NY; x0 = all.Min.x; y0 = all.Min.y;

                // 2-pass O(m) CSR builder preserving exact first-seen Dictionary<int, List<int>> cell order
                long gridSize = (long)NX * NY;
                bool useDirect = gridSize <= DirectMapLimit;
                if (useDirect) {
                    directMap = new int[(int)gridSize];
                    for (int k = 0; k < directMap.Length; ++k) directMap[k] = -1;
                } else {
                    int cap = 16;
                    long target = Math.Max(16L, (long)n * 2);
                    while (cap < target && cap < (1 << 29)) cap <<= 1;
                    hashMask = cap - 1;
                    hashKeys = new int[cap];
                    hashVals = new int[cap];
                    for (int k = 0; k < cap; ++k) hashKeys[k] = -1;
                }

                int initCells = useDirect ? Math.Min((int)gridSize, Math.Max(16, n * 2)) : Math.Max(16, n);
                var cellKeys = new int[initCells];
                var cellCounts = new int[initCells];
                var memBounds = new int[4 * n];
                int nc = 0, memCount = 0;
                long totalPairs = 0;

                for (int k = 0; k < n; ++k) {
                    int i = items[k];
                    AxisAlignedBox2d b = tris[i].Box;
                    int cx0 = CX(b.Min.x), cx1 = CX(b.Max.x), cy0 = CY(b.Min.y), cy1 = CY(b.Max.y);
                    if (!last && (long)(cx1 - cx0 + 1) * (cy1 - cy0 + 1) > LargeCells) { Rest.Add(i); continue; }
                    Members.Add(i);
                    int mo = 4 * memCount++;
                    memBounds[mo] = cx0; memBounds[mo + 1] = cx1; memBounds[mo + 2] = cy0; memBounds[mo + 3] = cy1;
                    for (int y = cy0; y <= cy1; ++y) {
                        int row = y * NX;
                        for (int x = cx0; x <= cx1; ++x) {
                            int key = row + x;
                            int ci;
                            if (useDirect) {
                                ci = directMap[key];
                                if (ci < 0) {
                                    ci = nc++;
                                    if (ci == cellKeys.Length) {
                                        int newCap = cellKeys.Length * 2;
                                        Array.Resize(ref cellKeys, newCap);
                                        Array.Resize(ref cellCounts, newCap);
                                    }
                                    directMap[key] = ci;
                                    cellKeys[ci] = key;
                                }
                            } else {
                                if (nc * 2 >= hashKeys.Length) growHash();
                                int slot = (int)((uint)key * 2654435761u) & hashMask;
                                while (true) {
                                    int hk = hashKeys[slot];
                                    if (hk == key) { ci = hashVals[slot]; break; }
                                    if (hk == -1) {
                                        ci = nc++;
                                        if (ci == cellKeys.Length) {
                                            int newCap = cellKeys.Length * 2;
                                            Array.Resize(ref cellKeys, newCap);
                                            Array.Resize(ref cellCounts, newCap);
                                        }
                                        hashKeys[slot] = key;
                                        hashVals[slot] = ci;
                                        cellKeys[ci] = key;
                                        break;
                                    }
                                    slot = (slot + 1) & hashMask;
                                }
                            }
                            cellCounts[ci]++;
                            totalPairs++;
                        }
                    }
                }

                NumCells = nc;
                if (nc == 0) {
                    CellKeys = new int[0]; CellOff = new int[1]; CellTris = new int[0];
                    return;
                }
                CellKeys = cellKeys;
                CellOff = new int[nc + 1];
                int[] cur = new int[nc];
                for (int c = 0; c < nc; ++c) {
                    cur[c] = CellOff[c];
                    CellOff[c + 1] = CellOff[c] + cellCounts[c];
                }
                CellTris = new int[(int)totalPairs];
                for (int k = 0; k < memCount; ++k) {
                    int i = Members[k];
                    int mo = 4 * k;
                    int cx0 = memBounds[mo], cx1 = memBounds[mo + 1], cy0 = memBounds[mo + 2], cy1 = memBounds[mo + 3];
                    for (int y = cy0; y <= cy1; ++y) {
                        int row = y * NX;
                        for (int x = cx0; x <= cx1; ++x) {
                            int ci = FindCell(row + x);
                            CellTris[cur[ci]++] = i;
                        }
                    }
                }
            }

            void growHash()
            {
                int oldCap = hashKeys.Length;
                int newCap = oldCap * 2;
                int newMask = newCap - 1;
                var newKeys = new int[newCap];
                var newVals = new int[newCap];
                for (int k = 0; k < newCap; ++k) newKeys[k] = -1;
                for (int k = 0; k < oldCap; ++k) {
                    int key = hashKeys[k];
                    if (key == -1) continue;
                    int slot = (int)((uint)key * 2654435761u) & newMask;
                    while (newKeys[slot] != -1) slot = (slot + 1) & newMask;
                    newKeys[slot] = key;
                    newVals[slot] = hashVals[k];
                }
                hashKeys = newKeys;
                hashVals = newVals;
                hashMask = newMask;
            }

            public int FindCell(int key)
            {
                if (directMap != null) return directMap[key];
                if (hashKeys == null) return -1;
                int slot = (int)((uint)key * 2654435761u) & hashMask;
                while (true) {
                    int k = hashKeys[slot];
                    if (k == key) return hashVals[slot];
                    if (k == -1) return -1;
                    slot = (slot + 1) & hashMask;
                }
            }

            public int CX(double x) { return Math.Min(NX - 1, Math.Max(0, MathUtil.ToIntSaturating((x - x0) / hx))); }
            public int CY(double y) { return Math.Min(NY - 1, Math.Max(0, MathUtil.ToIntSaturating((y - y0) / hy))); }
        }

        const int LargeCells = 64;

        void test(Tri s, Tri t)
        {
            if (InteriorsOverlap(s.A, s.B, s.C, t.A, t.B, t.C) && (pairFilter == null || pairFilter(s.Id, t.Id))) {
                OverlappingPairs++;
                if (Pairs.Count < MaxReportedPairs)
                    Pairs.Add(new Index2i(Math.Min(s.Id, t.Id), Math.Max(s.Id, t.Id)));
            }
        }

        static bool finite(Vector2d p) { return MathUtil.IsFinite(p.x) && MathUtil.IsFinite(p.y); }

        /// <summary>
        /// true if the interiors of the counter-clockwise triangles (a0,a1,a2) and (b0,b1,b2) intersect (exact)
        /// </summary>
        public static bool InteriorsOverlap(Vector2d a0, Vector2d a1, Vector2d a2, Vector2d b0, Vector2d b1, Vector2d b2)
        {
            return !separates(a0, a1, b0, b1, b2) && !separates(a1, a2, b0, b1, b2) && !separates(a2, a0, b0, b1, b2)
                && !separates(b0, b1, a0, a1, a2) && !separates(b1, b2, a0, a1, a2) && !separates(b2, b0, a0, a1, a2);
        }

        // the line through the counter-clockwise edge (p,q) has all of x,y,z on its closed right side
        static bool separates(Vector2d p, Vector2d q, Vector2d x, Vector2d y, Vector2d z)
        {
            return ExactPredicates.Orient2d(p, q, x) <= 0 && ExactPredicates.Orient2d(p, q, y) <= 0 && ExactPredicates.Orient2d(p, q, z) <= 0;
        }
    }
}
