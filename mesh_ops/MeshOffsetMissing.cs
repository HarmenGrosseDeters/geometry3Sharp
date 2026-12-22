using System;
using System.Collections.Generic;
using System.Threading;
using System.Threading.Tasks;
using g3;

namespace gs
{
    // (#2623) The other side of the band: the band certificate proves that the result is near the offset surface, not that the offset surface is near the result.
    // A part (or a gap) thinner than about a cell has no grid node in it and is left out without a trace. Points of the offset surface over the input's faces show
    // it, and the cells around them can be contoured finer (the refinement of cells by topology is that of Zint et al., "Feature-Preserving Offset Mesh Generation
    // from Topology-Adapted Octrees", CGF 42(5), 2023; paper only: here the points of the input's faces choose the cells, not a disk test).
    public partial class MeshOffset
    {
        /// <summary>
        /// Checks that the offset surface is near the result (the band certificate covers the other direction only) and sets OffsetPointsChecked, MissingPoints and
        /// MissingDistance. Points at |Distance| over the input's faces, about one per cell, are tested. It finds missing surface, it does not prove that nothing is
        /// missing: the rounded parts at edges and vertices and anything smaller than a cell are not tested. The mesh is the same with and without it.
        /// </summary>
        public bool CheckMissingSurface = false;
        /// <summary>
        /// Opt-in (default false): where the check finds missing surface, the cells around it are contoured again at half, a quarter and an eighth of the cell, and a
        /// result is kept only if it is closed and manifold, no worse in SelfIntersectionFree and degenerate triangles, its BandDeviation is within the tolerance or
        /// no larger than before, and fewer points are missing. Implies CheckMissingSurface. Changes the output only where it is on and surface is missing. A part thinner than about an eighth of the cell can stay missing: see MissingPoints.
        /// </summary>
        public bool RefineMissingSurface = false;
        /// <summary> with CheckMissingSurface: points of the offset surface tested (0: not tested, or no point of an input face at |Distance| is on the offset surface) </summary>
        public int OffsetPointsChecked { get; private set; }
        /// <summary> with CheckMissingSurface: tested points farther than the band tolerance from Result; above 0, a part of the offset surface is missing in Result </summary>
        public int MissingPoints { get; private set; }
        /// <summary> with CheckMissingSurface: largest distance of a tested point from Result, in mesh units, if above the band tolerance, else 0 </summary>
        public double MissingDistance { get; private set; }
        /// <summary> with RefineMissingSurface: how many times finer than UsedCellSize the cells around the missing surface are in Result (1: not refined) </summary>
        public int MissingRefineFactor { get; private set; } = 1;

        // a part (or gap) counts from this thickness on (in cells, half of it on each side of its middle)
        const double MissingMinDepth = 0.02;

        // the points of the offset surface over the input's faces: p + d n for the centres p of a grid of patches of at most a cell on each triangle, where no
        // triangle of the input is nearer than |d| and the surface has a part of some depth behind it (a wall of exactly 2 |d| leaves a sheet without volume)
        internal static List<Vector3d> offset_points(DMesh3 input, DMeshAABBTree3 tree, double d, double h, bool parallel, Func<bool> cancelF)
        {
            double ad = Math.Abs(d), step = MissingMinDepth * h, dStep = d < 0 ? d - step : d + step;
            var tids = new List<int>(input.TriangleIndices());
            var per = new Vector3d[tids.Count][];
            Action<int> one = (idx) => {
                if ((idx & 255) == 0 && cancelF()) return;
                Vector3d a = Vector3d.Zero, b = Vector3d.Zero, c = Vector3d.Zero;
                input.GetTriVertices(tids[idx], ref a, ref b, ref c);
                Vector3d n = (b - a).Cross(c - a);
                double len = n.Length;
                if (!(len > 0)) return;
                n = n / len;
                // the longest edge a b as the base, rows parallel to it
                double lab = (b - a).Length, lbc = (c - b).Length, lca = (a - c).Length;
                if (lbc >= lab && lbc >= lca) { Vector3d t = a; a = b; b = c; c = t; lab = lbc; }
                else if (lca >= lab && lca >= lbc) { Vector3d t = a; a = c; c = b; b = t; lab = lca; }
                int rows = (int)Math.Min(1 << 20, Math.Max(1, Math.Ceiling(len / lab / h)));
                var found = new List<Vector3d>();
                for (int r = 0; r < rows; ++r) {
                    double w = (r + 0.5) / rows;
                    int cols = (int)Math.Min(1 << 20, Math.Max(1, Math.Ceiling((1 - w) * lab / h)));
                    for (int q = 0; q < cols; ++q) {
                        double u = (1 - w) * (q + 0.5) / cols;
                        Vector3d p = a + u * (b - a) + w * (c - a);
                        Vector3d y = p + d * n;
                        if (tree.FindNearestTriangle(y, ad * (1 - 1e-9)) != DMesh3.InvalidID) continue;
                        if (tree.FindNearestTriangle(p + dStep * n, ad + 0.5 * step) != DMesh3.InvalidID) continue;
                        found.Add(y);
                    }
                }
                per[idx] = found.ToArray();
            };
            if (parallel) gParallel.ForEach(Interval1i.Range(tids.Count), one);
            else for (int i = 0; i < tids.Count; ++i) one(i);
            var points = new List<Vector3d>();
            foreach (Vector3d[] l in per) if (l != null) points.AddRange(l);
            return points;
        }

        // the points farther than tol from the result, in their order, and the largest of their distances
        static List<Vector3d> missing_points(DMesh3 result, List<Vector3d> points, double tol, bool parallel, Func<bool> cancelF, out double largest)
        {
            var dist = new double[points.Count];
            var tree = new DMeshAABBTree3(result, true);
            Action<int> one = (i) => {
                if ((i & 1023) == 0 && cancelF()) return;
                if (tree.FindNearestTriangle(points[i], tol * (1 + 1e-9)) != DMesh3.InvalidID) return;
                double sq;
                tree.FindNearestTriangle(points[i], out sq);
                dist[i] = Math.Sqrt(sq);
            };
            if (parallel) gParallel.ForEach(Interval1i.Range(points.Count), one);
            else for (int i = 0; i < points.Count; ++i) one(i);
            largest = 0;
            var missing = new List<Vector3d>();
            for (int i = 0; i < points.Count; ++i)
                if (dist[i] > 0) { missing.Add(points[i]); largest = Math.Max(largest, dist[i]); }
            return missing;
        }

        // One contour with the cells around the missing points (and those of prior) at h / F; null: rejected. The region grows through every coarse face that the
        // finer surface crosses where the coarse grid sees no crossing, so that the transition to the coarse cells joins the same surface on both sides
        DMesh3 refine_missing(DualContouring dc, Func<Vector3i, double> nodeValue, Vector3d origin, double h, DMeshAABBTree3 tree, DMesh3 input, DMesh3 first,
            List<Vector3d> missing, List<Vector3i> badCells, double d, double tol, int F, ref List<Vector3i> region, ref double dev, ref int unc)
        {
            double ad = Math.Abs(d), hf = h / F;
            int log2F = F == 2 ? 1 : F == 4 ? 2 : 3;
            Func<Vector3i, double> fine = fine_node_value(tree, nodeValue, origin, h, d, F);
            var keys = new HashSet<long>(EdgeKeyComparer.Instance);
            var cells = new List<Vector3i>();
            Action<int, int, int> add = (i, j, l) => {
                if (i < 0 || j < 0 || l < 0) return;
                if (keys.Add(pack(i, j, l))) cells.Add(new Vector3i(i, j, l));
            };
            if (region != null) foreach (Vector3i c in region) add(c.x, c.y, c.z);
            foreach (Vector3d y in missing)
                add((int)Math.Floor((y.x - origin.x) / h), (int)Math.Floor((y.y - origin.y) / h), (int)Math.Floor((y.z - origin.z) / h));
            foreach (Vector3i c in badCells) add(c.x, c.y, c.z);
            var fineCells = new List<Vector3i>();
            // the cells in layers: each layer in parallel, its finds and the cells it adds in the order of its cells (cells grows)
            long evaluations = 0;
            for (int from = 0; from < cells.Count; ) {
                if (CancelF()) return null;
                int start = from, n = Math.Min(cells.Count - from, 4096);
                from += n;
                var found = new List<Vector3i>[n];
                var grow = new int[n];
                Action<int> one = (i) => {
                    Vector3i c = cells[start + i];
                    var own = new List<Vector3i>();
                    long count = 0;
                    crossed_fine_cells(tree, fine, origin, h, ad, new Vector3i(F * c.x, F * c.y, F * c.z), F, F, own, ref count);
                    Interlocked.Add(ref evaluations, count);
                    if (own.Count == 0) return;
                    found[i] = own;
                    for (int f = 0; f < 6; ++f)
                        if (hidden_crossing(nodeValue, fine, own, c, f >> 1, f & 1, F)) grow[i] |= 1 << f;
                };
                if (UseParallel) gParallel.ForEach(Interval1i.Range(n), one);
                else for (int i = 0; i < n; ++i) one(i);
                if (evaluations > MaxStoredNodes) { RefineRejectReason = "node limit"; return null; }
                for (int i = 0; i < n; ++i) {
                    if (found[i] == null) continue;
                    fineCells.AddRange(found[i]);
                    for (int f = 0; f < 6; ++f)
                        if ((grow[i] & (1 << f)) != 0) {
                            Vector3i o = cells[start + i];
                            o[f >> 1] += (f & 1) == 0 ? -1 : 1;
                            add(o.x, o.y, o.z);
                        }
                }
            }
            // no fine cell crossed at any missing point: still too coarse for the part, and the contour would be the one before
            var crossed = new HashSet<long>(EdgeKeyComparer.Instance);
            foreach (Vector3i c in fineCells) crossed.Add(pack(c.x, c.y, c.z));
            bool any = false;
            for (int i = 0; i < missing.Count && !any; ++i) {
                Vector3d y = missing[i];
                int fi = (int)Math.Floor((y.x - origin.x) / hf), fj = (int)Math.Floor((y.y - origin.y) / hf), fl = (int)Math.Floor((y.z - origin.z) / hf);
                for (int q = 0; q < 27 && !any; ++q) {
                    int ci = fi - 1 + q % 3, cj = fj - 1 + (q / 3) % 3, cl = fl - 1 + q / 9;
                    any = ci >= 0 && cj >= 0 && cl >= 0 && crossed.Contains(pack(ci, cj, cl));
                }
            }
            if (!any) return null;
            Comparison<Vector3i> order = (a, b) => a.z != b.z ? a.z.CompareTo(b.z) : (a.y != b.y ? a.y.CompareTo(b.y) : a.x.CompareTo(b.x));
            cells.Sort(order); fineCells.Sort(order);
            dc.SetRefinement(F, cells, fineCells, fine);
            dc.Generate();
            DMesh3 second = dc.Mesh;
            if (CancelF()) return null;
            string reject = refined_reject_reason(dc, first, second, SelfIntersectionFree);
            if (reject != "") { RefineRejectReason = reject; return null; }
            int unc2;
            var bad = new List<int>();
            double dev2 = band_deviation(input, tree, second, d, tol, MaxBandSplitDepth, UseParallel, out unc2, bad, ExtraCertifyDepth, CancelF);
            // the cells of triangles that are not certified join the next, finer region
            badCells.Clear();
            foreach (int tid in bad) {
                Index3i t = second.GetTriangle(tid);
                for (int k = 0; k < 3; ++k) {
                    Vector3d v = second.GetVertex(t[k]);
                    var c = new Vector3i((int)Math.Floor((v.x - origin.x) / h), (int)Math.Floor((v.y - origin.y) / h), (int)Math.Floor((v.z - origin.z) / h));
                    if (badCells.Count == 0 || badCells[badCells.Count - 1] != c) badCells.Add(c);
                }
            }
            if (!(dev2 <= Math.Max(tol, dev))) { RefineRejectReason = "bound not lower"; return null; }
            dev = dev2; unc = unc2; region = cells;
            return second;
        }

        // the fine cells of the cube of size^3 fine cells at lo with a sign change; F = d - sd is 1-Lipschitz, so a cube whose centre is farther from the offset surface than its half diagonal has none
        internal static void crossed_fine_cells(DMeshAABBTree3 tree, Func<Vector3i, double> fine, Vector3d origin, double h, double ad, Vector3i lo, int size, int F, List<Vector3i> found, ref long evaluations)
        {
            double hf = h / F;
            if (size > 1) {
                double half = 0.5 * size;
                var c = new Vector3d(origin.x + hf * (lo.x + half), origin.y + hf * (lo.y + half), origin.z + hf * (lo.z + half));
                double r = 0.8661 * size * hf, sq;
                ++evaluations;
                int t = tree.FindNearestTriangle(c, out sq, ad + 1.01 * r);
                if (t == DMesh3.InvalidID || Math.Sqrt(sq) < ad - r) return;
                int s = size / 2;
                for (int o = 0; o < 8; ++o)
                    crossed_fine_cells(tree, fine, origin, h, ad, new Vector3i(lo.x + s * (o & 1), lo.y + s * ((o >> 1) & 1), lo.z + s * ((o >> 2) & 1)), s, F, found, ref evaluations);
                return;
            }
            bool any = false, all = true;
            for (int q = 0; q < 8; ++q) {
                bool ins = fine(new Vector3i(lo.x + (q & 1), lo.y + ((q >> 1) & 1), lo.z + ((q >> 2) & 1))) > 0;
                any |= ins; all &= ins;
            }
            evaluations += 2;
            if (any && !all) found.Add(lo);
        }

        // does the finer surface cross the face of coarse cell c where the coarse grid cannot see it: a sign change on a face whose four corners agree, or two on one of its edges
        internal static bool hidden_crossing(Func<Vector3i, double> coarse, Func<Vector3i, double> fine, List<Vector3i> fineCells, Vector3i c, int axis, int side, int F)
        {
            int u = (axis + 1) % 3, v = (axis + 2) % 3, plane = F * (c[axis] + side);
            int inside = 0;
            for (int q = 0; q < 4; ++q) {
                Vector3i n = c;
                n[axis] += side; n[u] += q & 1; n[v] += q >> 1;
                if (coarse(n) > 0) ++inside;
            }
            bool uniform = inside == 0 || inside == 4;
            if (uniform) {
                for (int i = 0; i < fineCells.Count; ++i) {
                    Vector3i f = fineCells[i];
                    if (f[axis] + side != plane) continue;
                    for (int q = 0; q < 4; ++q) {
                        Vector3i n = f;
                        n[axis] = plane; n[u] += q & 1; n[v] += q >> 1;
                        if ((fine(n) > 0) != (inside == 4)) return true;
                    }
                }
                return false;
            }
            for (int e = 0; e < 4; ++e) {
                int along = e < 2 ? u : v, other = e < 2 ? v : u, changes = 0;
                bool last = false;
                for (int k = 0; k <= F; ++k) {
                    Vector3i n = new Vector3i(F * c.x, F * c.y, F * c.z);
                    n[axis] = plane; n[along] += k; n[other] += (e & 1) * F;
                    bool ins = fine(n) > 0;
                    if (k > 0 && ins != last) ++changes;
                    last = ins;
                }
                if (changes > 1) return true;
            }
            return false;
        }
    }
}
