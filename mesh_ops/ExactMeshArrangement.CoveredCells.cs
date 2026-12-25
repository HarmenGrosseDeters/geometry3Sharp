using System;
using System.Collections.Generic;
using System.Runtime.CompilerServices;

namespace g3
{
    // Which part of each input triangle the covers leave open, in doubles with their error bounds: the triangle is halved again and again, a cell that is certainly strictly
    // inside one cover is left out. Two triangles can only meet in a point that some cover does not have strictly inside where an open cell of one meets an open cell of the other; all other
    // pairs are dropped before any exact sign or point (docs/internal/design/MITERED_COVERED_CUT_LINES.md). A cell that is wrongly kept only costs time.
    internal partial class ExactMeshArrangement
    {
        /// <summary> how often a triangle is halved at most; 0: no cells (tests) </summary>
        internal int CoverCellDepth = DefaultCoverCellDepth;
        internal const int DefaultCoverCellDepth = 8;
        /// <summary> of the last Compute: the open cells kept, and the pairs they dropped </summary>
        internal long CoverCells, CoverCellPairsDropped;

        /// <summary>
        /// Gives, for the number of pairs found, a question about a box (min, max in input coordinates): does it lie in a part of space that the caller expects to be covered (no point of the
        /// result's boundary is in it)? 1: all of it, -1: no part of it that is known, 0: neither. The answer depends on the box alone, on any thread. What of a triangle lies there is not open
        /// either. It is not known to be covered: if a part of the boundary is there, the result is not closed, and the caller has to start again without. Null, or gives null: none. Used with
        /// covers only, and only where covers_pay
        /// </summary>
        internal Func<int, Func<Vector3d, Vector3d, int>> CoverCore;
        Func<Vector3d, Vector3d, int> coreQuestion;
        /// <summary> of the last Compute: whether there was a core, and the input triangles that lie in it </summary>
        internal bool UsedCore;
        internal int CoreCulled;

        // the core for a triangle a-b-c in grid approximations with this error: 1 in it, -1 no part of it can be shown to be, 0 neither
        int in_core(Vector3d a, Vector3d b, Vector3d c, double err)
        {
            Vector3d min, max;
            min.x = ExactPoint3.ScaleB(MathUtil.MinExact(a.x, MathUtil.MinExact(b.x, c.x)) - err + centerD[0], ScaleExp);
            min.y = ExactPoint3.ScaleB(MathUtil.MinExact(a.y, MathUtil.MinExact(b.y, c.y)) - err + centerD[1], ScaleExp);
            min.z = ExactPoint3.ScaleB(MathUtil.MinExact(a.z, MathUtil.MinExact(b.z, c.z)) - err + centerD[2], ScaleExp);
            max.x = ExactPoint3.ScaleB(MathUtil.MaxExact(a.x, MathUtil.MaxExact(b.x, c.x)) + err + centerD[0], ScaleExp);
            max.y = ExactPoint3.ScaleB(MathUtil.MaxExact(a.y, MathUtil.MaxExact(b.y, c.y)) + err + centerD[1], ScaleExp);
            max.z = ExactPoint3.ScaleB(MathUtil.MaxExact(a.z, MathUtil.MaxExact(b.z, c.z)) + err + centerD[2], ScaleExp);
            return coreQuestion(min, max);
        }

        // all of a-b-c is in the core
        bool all_in_core(Vector3d a, Vector3d b, Vector3d c, double err, int depth)
        {
            int state = in_core(a, b, c, err);
            if (state != 0 || depth >= CoverCellDepth)
                return state > 0;
            halve(ref a, ref b, ref c);
            Vector3d m = 0.5 * (a + b);
            return all_in_core(a, m, c, err, depth + 1) && all_in_core(m, b, c, err, depth + 1);
        }

        // takes the input triangles that lie in the core, and their pairs. After covers_pay, which decides from all pairs whether anything is left out
        void cull_core(List<long> pairs)
        {
            coreQuestion = CoverCore is null ? null : CoverCore(pairs.Count);
            UsedCore = coreQuestion is not null;
            if (UsedCore == false)
                return;
            var inCore = new bool[coverFirst];
            gParallel.ForRange(coverFirst, (ti) => {
                if (triDegenerate[ti] || Culled[ti] || Cancellation.IsCancellationRequested)
                    return;
                Index3i t = triCorners[ti];
                inCore[ti] = all_in_core(approx[t.a], approx[t.b], approx[t.c], MathUtil.MaxExact(approxErr[t.a], MathUtil.MaxExact(approxErr[t.b], approxErr[t.c])), 0);
            });
            for (int ti = 0; ti < coverFirst; ++ti)
                if (inCore[ti]) {
                    Culled[ti] = true;
                    CoreCulled++;
                }
            int kept = 0;
            for (int i = 0; i < pairs.Count; ++i)
                if (inCore[(int)(pairs[i] >> 32)] == false && inCore[(int)(pairs[i] & 0xFFFFFFFF)] == false)
                    pairs[kept++] = pairs[i];
            pairs.RemoveRange(kept, pairs.Count - kept);
        }

        // turns a-b-c so that a-b is the longest edge
        static void halve(ref Vector3d a, ref Vector3d b, ref Vector3d c)
        {
            double ab = (a - b).LengthSquared, bc = (b - c).LengthSquared, ca = (c - a).LengthSquared;
            if (bc >= ab && bc >= ca) { Vector3d w = a; a = b; b = c; c = w; }
            else if (ca >= ab) { Vector3d w = c; c = b; b = a; a = w; }
        }

        // the open cells of a triangle: three corners each (9 doubles), their common error and box; the exact cells are within Err of them
        sealed class OpenCells
        {
            public double[] Corners;
            public double Err;
            public AxisAlignedBox3d Box;
        }
        OpenCells[] openCells;                  // per input triangle; null: nothing of it is known to be covered

        sealed class CellScratch
        {
            public readonly List<int> Covers = new List<int>();         // the covers that can have a part of the cell, a stack over the levels
            public readonly List<ulong> Ends = new List<ulong>();       // and for each of them the planes at which the triangle ends (planes_at_end)
            public readonly List<ulong> Ask = new List<ulong>();        // and the planes that do not have the whole cell behind them (bit k as in Ends): the halves ask only these
            public readonly List<double> Open = new List<double>();
            public double Err;
            public int Depth;
            public int[] KeptT = new int[64], KeptU = new int[64];
            public AxisAlignedBox3d[] BoxT = new AxisAlignedBox3d[64], BoxU = new AxisAlignedBox3d[64];
        }
        [ThreadStatic] static CellScratch cellScratch;

        List<int>[] planeFacets;                // per input triangle that stands for a plane (CanonicalPlane): the entries of coverTris in that plane
        List<int>[] facetRim;                   // per entry of coverTris the edges of its facet that are not flat (4 * triangle + 1 + edge)

        // the open cells of all triangles that are in a pair (after prepare_covers). A cell costs about as much as a fifth of a pair, so a triangle in n pairs is halved
        // only until there are 4 n to 8 n cells: many cells of a triangle in two or three pairs cost more than these pairs
        void find_open_cells(List<long> pairs)
        {
            openCells = new OpenCells[coverFirst];
            CoverCells = CoverCellPairsDropped = 0;
            if (CoverCellDepth <= 0 || DisableFilters)
                return;
            planeFacets = null;
            if (UsedCoverFacets) {
                planeFacets = new List<int>[Triangles.Count];
                facetRim = new List<int>[coverTris.Count];
                for (int c = 0; c + 1 < coverStart.Count; ++c)
                    for (int k = coverStart[c]; k < coverStart[c + 1]; ++k) {
                        int plane = coverPlane[k] >> 2;
                        (planeFacets[plane] ?? (planeFacets[plane] = new List<int>())).Add(k);
                    }
                gParallel.ForRange(coverStart.Count - 1, (c) => {
                    for (int k = coverStart[c]; k < coverStart[c + 1]; ++k) {
                        var rim = new List<int>();
                        for (int f = facetStart[c]; f < facetStart[c + 1]; ++f) {
                            int u = facetTris[f];
                            if (same_side(coverTris[k], u) == false)        // (not by CanonicalPlane: equal planes can have two keys, and the rim would stay open)
                                continue;
                            for (int e = 0; e < 3; ++e)
                                if ((flatEdges[u - coverFirst] & (1 << e)) == 0)
                                    rim.Add(4 * u + 1 + e);
                        }
                        facetRim[k] = rim;
                    }
                });
            }
            var count = new int[Triangles.Count];
            foreach (long pr in pairs) {
                ++count[(int)(pr >> 32)];
                ++count[(int)(pr & 0xFFFFFFFF)];
            }
            gParallel.ForRange(coverFirst, (ti) => {
                if (count[ti] > 0 && triDegenerate[ti] == false && Culled[ti] == false && Cancellation.IsCancellationRequested == false)
                    open_cells_of(ti, cell_depth(count[ti]));
            });
            foreach (OpenCells t in openCells)
                if (t != null)
                    CoverCells += t.Corners.Length / 9;
        }

        // the largest d up to CoverCellDepth with 2^d <= 8 n
        int cell_depth(int n)
        {
            int d = 3;
            for (; d < CoverCellDepth && n > 1; n >>= 1)
                ++d;
            return Math.Min(d, CoverCellDepth);
        }

        // the open cells of triangle ti. What a facet of a lower component covers is not open: no line of a triangle in another plane is needed there (on_facet); the lines of
        // triangles in the same plane do not ask the cells
        void open_cells_of(int ti, int depth)
        {
            CellScratch s = cellScratch ?? (cellScratch = new CellScratch());
            s.Depth = depth;
            Index3i t = triCorners[ti];
            Vector3d a = approx[t.a], b = approx[t.b], c = approx[t.c];
            double size = 0, err = 0;
            AxisAlignedBox3d box = AxisAlignedBox3d.Empty;
            for (int k = 0; k < 3; ++k) {
                Vector3d x = approx[t[k]];
                box.Contain(x);
                size = MathUtil.MaxExact(size, MathUtil.MaxExact(Math.Abs(x.x), MathUtil.MaxExact(Math.Abs(x.y), Math.Abs(x.z))));
                err = MathUtil.MaxExact(err, approxErr[t[k]]);
            }
            // (each halving rounds a corner once, by at most U |x|, and averages the errors before it. No input is known that needs this term: the bound of plane_value hides these
            // few half ulps in practice, but nothing proves that it always does)
            s.Err = err + (CoverCellDepth + 2) * 2 * U * size;
            s.Covers.Clear(); s.Open.Clear(); s.Ends.Clear(); s.Ask.Clear();
            coverTree.Query(box, s.Covers);
            int near = 0;
            for (int i = 0; i < s.Covers.Count; ++i) {
                int cover = s.Covers[i];
                ulong ends, ask;
                if (planes_at_end(ti, cover, a, b, c, s.Err, out ends, out ask)) {
                    s.Covers[near++] = cover;
                    s.Ends.Add(ends); s.Ask.Add(ask);
                }
            }
            s.Covers.RemoveRange(near, s.Covers.Count - near);
            int component = UsedCoverFacets ? triComponent[ti] : -1;
            List<int> facets = component > 0 ? planeFacets[CanonicalPlane(4 * ti) >> 2] : null;
            if (facets != null)
                foreach (int k in facets) {     // (in the order of the components)
                    if (k >= coverStart[component])
                        break;
                    if (same_side(coverTris[k], ti)) {
                        s.Covers.Add(~k);
                        s.Ends.Add(0); s.Ask.Add(0);
                    }
                }
            if ((s.Covers.Count == 0 && coreQuestion is null) || split_cell(s, a, b, c, 0, s.Covers.Count, 0, coreQuestion is not null) == false)
                return;
            var cells = new OpenCells() { Corners = s.Open.ToArray(), Err = s.Err, Box = AxisAlignedBox3d.Empty };
            for (int i = 0; i < cells.Corners.Length; i += 3)
                cells.Box.Contain(new Vector3d(cells.Corners[i], cells.Corners[i + 1], cells.Corners[i + 2]));
            widen(ref cells.Box, 2 * s.Err);
            openCells[ti] = cells;
        }

        // adds the open cells of a-b-c to s.Open; false: nothing of it is covered (then it is one cell). The covers to ask are s.Covers[from..to), and with core the core
        [MethodImpl(JitHints.Optimize)]
        bool split_cell(CellScratch s, Vector3d a, Vector3d b, Vector3d c, int from, int to, int depth, bool core)
        {
            if (core) {
                int state = in_core(a, b, c, s.Err);
                if (state > 0)
                    return true;
                core = state == 0;
            }
            List<int> covers = s.Covers;
            int top = covers.Count;
            for (int i = from; i < to; ++i) {
                ulong ask = s.Ask[i];
                int state = covers[i] < 0 ? cell_in_facet(~covers[i], a, b, c, s.Err) : cell_in_cover(covers[i], s.Ends[i], ref ask, a, b, c, s.Err);
                if (state > 0) {
                    covers.RemoveRange(top, covers.Count - top); s.Ends.RemoveRange(top, s.Ends.Count - top); s.Ask.RemoveRange(top, s.Ask.Count - top);
                    return true;
                }
                if (state == 0) {
                    covers.Add(covers[i]);
                    s.Ends.Add(s.Ends[i]); s.Ask.Add(ask);
                }
            }
            int end = covers.Count, cells = s.Open.Count;
            bool any = false;
            if ((end > top || core) && depth < s.Depth) {
                halve(ref a, ref b, ref c);
                Vector3d m = 0.5 * (a + b);
                bool one = split_cell(s, a, m, c, top, end, depth + 1, core), two = split_cell(s, m, b, c, top, end, depth + 1, core);
                any = one || two;
            }
            covers.RemoveRange(top, covers.Count - top); s.Ends.RemoveRange(top, s.Ends.Count - top); s.Ask.RemoveRange(top, s.Ask.Count - top);
            if (any == false) {
                // (the cells of the halves are one)
                s.Open.RemoveRange(cells, s.Open.Count - cells);
                add_corner(s.Open, a); add_corner(s.Open, b); add_corner(s.Open, c);
            }
            return any;
        }

        static void widen(ref AxisAlignedBox3d box, double by)
        {
            var m = new Vector3d(by, by, by);
            box.Contain(box.Min - m);
            box.Contain(box.Max + m);
        }

        static bool meet(in AxisAlignedBox3d a, in AxisAlignedBox3d b)
        {
            return a.Min.x <= b.Max.x && b.Min.x <= a.Max.x && a.Min.y <= b.Max.y && b.Min.y <= a.Max.y && a.Min.z <= b.Max.z && b.Min.z <= a.Max.z;
        }

        static void add_corner(List<double> to, Vector3d x) { to.Add(x.x); to.Add(x.y); to.Add(x.z); }

        // false: no part of triangle ti is certainly strictly inside component c or on a facet of it (as cell_in_cover -1). ends: the planes of c (bit k: entry coverStart[c] + k)
        // that have a corner of the triangle on them or too near to say, and none in front: exact. The triangle ends at the plane, so what it has on the facet there is covered for
        // every line (on_facet)
        [MethodImpl(JitHints.Optimize)]
        bool planes_at_end(int ti, int c, Vector3d a, Vector3d b, Vector3d d, double err, out ulong ends, out ulong ask)
        {
            ends = ask = 0;
            int first = coverStart[c], n = coverStart[c + 1] - first;
            ulong near = 0;
            for (int k = 0; k < n; ++k) {
                int o = 4 * (first + k);
                double e0, e1, e2, v0 = plane_value(coverApprox, o, a, err, out e0), v1 = plane_value(coverApprox, o, b, err, out e1), v2 = plane_value(coverApprox, o, d, err, out e2);
                bool in0 = v0 < -e0, in1 = v1 < -e1, in2 = v2 < -e2;
                if (in0 && in1 && in2)
                    continue;
                bool front = v0 > e0 || v1 > e1 || v2 > e2;
                if ((in0 || in1 || in2) == false && (front || k >= 64 || UsedCoverFacets == false))
                    return false;
                if (k < 64)
                    ask |= 1UL << k;
                if (front == false && k < 64)
                    near |= 1UL << k;
            }
            if (UsedCoverFacets)
                for (int k = 0; near != 0; ++k, near >>= 1)
                    if ((near & 1) != 0 && coverPlane[first + k] != CanonicalPlane(4 * ti) && side_of(ti, coverTris[first + k]) < 0)
                        ends |= 1UL << k;
            return true;
        }

        // 1: the cell is certainly strictly inside component c, or on a facet of it at which the triangle ends; -1: no part of it is certainly inside; 0: a part can be.
        // ask: the planes that a cell around this one was not certainly behind; those that this one is behind are taken out
        [MethodImpl(JitHints.Optimize)]
        int cell_in_cover(int c, ulong ends, ref ulong ask, Vector3d x0, Vector3d x1, Vector3d x2, double err)
        {
            int result = 1;
            for (int k = coverStart[c]; k < coverStart[c + 1]; ++k) {
                int i = k - coverStart[c];
                if (i < 64 && (ask & (1UL << i)) == 0)
                    continue;
                double e0, e1, e2, v0 = plane_value(coverApprox, 4 * k, x0, err, out e0), v1 = plane_value(coverApprox, 4 * k, x1, err, out e1), v2 = plane_value(coverApprox, 4 * k, x2, err, out e2);
                bool in0 = v0 < -e0, in1 = v1 < -e1, in2 = v2 < -e2;
                if (in0 && in1 && in2) {
                    if (i < 64) ask &= ~(1UL << i);
                    continue;
                }
                if (i < 64 && (ends & (1UL << i)) != 0) {
                    if (result > 0 && cell_in_facet(k, x0, x1, x2, err) < 1)
                        result = 0;
                    continue;
                }
                if ((in0 || in1 || in2) == false)
                    return -1;
                result = 0;
            }
            return result;
        }

        // the same for the facet of entry k of coverTris, the cell in its plane. Inside all edges of the rim no edge of it meets the cell, and the rim winds around the cell
        [MethodImpl(JitHints.Optimize)]
        int cell_in_facet(int k, Vector3d x0, Vector3d x1, Vector3d x2, double err)
        {
            int result = 1;
            foreach (int e in facetRim[k]) {
                double[] pa = Triangles[e >> 2].PlaneApprox;
                int o = 4 * (e & 3);
                double e0, e1, e2, v0 = plane_value(pa, o, x0, err, out e0), v1 = plane_value(pa, o, x1, err, out e1), v2 = plane_value(pa, o, x2, err, out e2);
                bool in0 = v0 < -e0, in1 = v1 < -e1, in2 = v2 < -e2;
                if ((in0 || in1 || in2) == false)
                    return -1;
                if ((in0 && in1 && in2) == false)
                    result = 0;
            }
            return result;
        }

        // no point in which the triangles meet is outside all covers: certain, by their open cells
        [MethodImpl(JitHints.Optimize)]
        bool meet_in_covered_cells(int ti, int ui)
        {
            OpenCells t = openCells[ti], u = openCells[ui];
            if (t == null && u == null)
                return false;
            CellScratch s = cellScratch ?? (cellScratch = new CellScratch());
            int nt = open_cells_at(t, ti, u, ui, ref s.BoxT);
            if (nt == 0)
                return true;
            int nu = open_cells_at(u, ui, t, ti, ref s.BoxU);
            for (int i = 0; i < nt; ++i)
                for (int j = 0; j < nu; ++j)
                    if (meet(s.BoxT[i], s.BoxU[j]))
                        return false;
            return true;
        }

        // the boxes of the open cells of triangle ti that can have a point of the plane of ui, near its open cells
        [MethodImpl(JitHints.Optimize)]
        int open_cells_at(OpenCells t, int ti, OpenCells u, int ui, ref AxisAlignedBox3d[] boxes)
        {
            if (t == null) {
                AxisAlignedBox3d whole = AxisAlignedBox3d.Empty;
                Index3i c = triCorners[ti];
                contain_point(ref whole, c.a); contain_point(ref whole, c.b); contain_point(ref whole, c.c);
                boxes[0] = whole;
                return u == null || meet(whole, u.Box) ? 1 : 0;
            }
            if (t.Corners.Length == 0 || (u != null && meet(t.Box, u.Box) == false))
                return 0;
            double[] pa = Triangles[ui].PlaneApprox, q = t.Corners;
            int n = 0;
            for (int i = 0; i < q.Length; i += 9) {
                Vector3d a = new Vector3d(q[i], q[i + 1], q[i + 2]), b = new Vector3d(q[i + 3], q[i + 4], q[i + 5]), c = new Vector3d(q[i + 6], q[i + 7], q[i + 8]);
                double e0, e1, e2, v0 = plane_value(pa, 0, a, t.Err, out e0), v1 = plane_value(pa, 0, b, t.Err, out e1), v2 = plane_value(pa, 0, c, t.Err, out e2);
                if ((v0 > e0 && v1 > e1 && v2 > e2) || (v0 < -e0 && v1 < -e1 && v2 < -e2))
                    continue;
                AxisAlignedBox3d box = AxisAlignedBox3d.Empty;
                box.Contain(a); box.Contain(b); box.Contain(c);
                widen(ref box, 2 * t.Err);
                if (u != null && meet(box, u.Box) == false)
                    continue;
                if (n == boxes.Length)
                    Array.Resize(ref boxes, 2 * n);
                boxes[n++] = box;
            }
            return n;
        }
    }
}
