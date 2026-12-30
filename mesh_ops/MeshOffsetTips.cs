using System;
using System.Collections.Generic;
using System.Linq;
using g3;

namespace gs
{
    // (#2623) What is still missing after the finest round of RefineMissingSurface is mostly the tip of a wedge: a strip along its edge where it is thinner than an eighth
    // of the cell. Only there the cells of that round are cut again, as it cut those of the grid: its contour is the coarse one now, with the cell h / 8.
    public partial class MeshOffset
    {
        // one round of the repair: what it is asked for, and what the next one needs of it
        sealed class MissingRound
        {
            public bool OnlyCells;           // stop once the cells are known
            public bool Always;              // contour also where no fine cell is at a missing point
            public long Limit;               // on the fine cells (0: a quarter of MaxStoredNodes)
            public bool TooCoarse;           // a large gap, and less than a quarter of it seen by these cells
            public int Around;               // the cells of each missing point and this many around it
            public List<Vector3i> Cells, FineCells;
            public Func<Vector3i, double> Fine;
            public List<int> Bad;            // the uncertified triangles of the mesh, and the deviation of each triangle
            public double[] Dev;
            public int F;                    // of its mesh, kept or rejected (null: none), for the round that repeats it with more cells
            public DMesh3 Mesh;
            public bool Free;
            public Func<Vector3d, bool> Nearby;      // (null: everywhere)
        }

        const int FinestRound = 8, FinestTips = 8;
        // the cells (h / 8) between the tips' region and the border of the finest round's: 3 rings are replaced, a triangle and its vertices' neighbour cells reach 3 more
        const int TipMargin = 6;
        const int TipWiden = 12;         // where the region has to grow for that, it grows by more, so that the next finer round seldom needs it again
        const int MaxWider = 4;

        // A wide flat gap has far more cells than a tip. Whether a round there would see the gap, and whether it would exceed the limit on the cells, is known from a few hundred
        // of them, before the time for all is spent (two plates with a gap of 0.05 h between their offsets: 9 s instead of 64 s for the same answer)
        internal const int LargeGap = 100000, GapSample = 512;
        bool worthwhile(MissingRound round, List<Vector3i> cells, List<Vector3d> missing, DMeshAABBTree3 tree, Func<Vector3i, double> fine, Vector3d origin, double h, double ad, int F)
        {
            var own = new List<Vector3i>();
            long evaluations = 0;
            int seen = 0;
            for (int i = 0; i < GapSample; ++i) {
                Vector3d y = missing[(int)((long)i * missing.Count / GapSample)];
                Vector3i c = cell_at(y, origin, h), at = cell_at(y, origin, h / F);
                own.Clear();
                crossed_fine_cells(tree, fine, origin, h, ad, new Vector3i(F * c.x, F * c.y, F * c.z), F, F, own, ref evaluations);
                if (own.Exists(o => Math.Abs(o.x - at.x) <= 1 && Math.Abs(o.y - at.y) <= 1 && Math.Abs(o.z - at.z) <= 1)) ++seen;
            }
            if (seen < GapSample / 4) { round.TooCoarse = true; return false; }
            own.Clear();
            for (int i = 0; i < GapSample; ++i) {
                Vector3i c = cells[(int)((long)i * cells.Count / GapSample)];
                crossed_fine_cells(tree, fine, origin, h, ad, new Vector3i(F * c.x, F * c.y, F * c.z), F, F, own, ref evaluations);
            }
            // (near the limit the round itself counts)
            if ((double)own.Count / GapSample * cells.Count > 1.25 * round.Limit) { RefineRejectReason = "node limit"; return false; }
            return true;
        }

        // the cells of the grid within margin cells (of the finest round) of the given ones that are not in region
        internal static List<Vector3i> outside(List<Vector3i> cells, int margin, HashSet<Vector3i> region)
        {
            var found = new List<Vector3i>();
            var seen = new HashSet<Vector3i>();
            foreach (Vector3i c in cells)
                for (int l = Math.Max(0, c.z - margin) / FinestRound; l <= (c.z + margin) / FinestRound; ++l)
                    for (int j = Math.Max(0, c.y - margin) / FinestRound; j <= (c.y + margin) / FinestRound; ++j)
                        for (int i = Math.Max(0, c.x - margin) / FinestRound; i <= (c.x + margin) / FinestRound; ++i) {
                            var o = new Vector3i(i, j, l);
                            if (!region.Contains(o) && seen.Add(o)) found.Add(o);
                        }
            return found;
        }

        // Rounds at h / 16, h / 32 and h / 64 around what cover still misses. A round that is not better in every respect leaves result as it is
        void refine_tips(DualContouring dc, LocalBase grid, MissingRound finest, Func<Vector3i, double> nodeValue, Vector3d origin, double h,
            Func<double, Func<Vector3i, double>, int, List<Vector3i>, DualContouring> contour, DMeshAABBTree3 tree, DMesh3 input, double d, double tol, double near,
            ref DMesh3 result, ref Cover cover, List<Vector3i> region, ref double dev, ref int unc)
        {
            double h1 = h / FinestRound;
            // the tips are thin strips: with four times the cells of the whole contour, or half a million, the missing part is no tip but a sheet, which can take minutes and millions of triangles
            long limit = Math.Max(4L * grid.Cells.Count, MaxStoredNodes / 20);
            // the contour of the finest round, for the region. That round is not kept where no fine cell of it is at a missing point (a gap along the axes of the grid): then it is contoured here
            DMesh3 coarse = finest != null ? result : null;
            bool coarseFree = SelfIntersectionFree;
            var inRegion = new HashSet<Vector3i>();
            if (finest != null) inRegion.UnionWith(region);
            Func<Vector3i, double> fine = finest != null ? finest.Fine : fine_node_value(tree, nodeValue, origin, h, d, FinestRound);
            List<Vector3i> tips = null;                     // the cells of the last kept round here
            var badCells = new List<Vector3i>();
            var again = new RejectedCells(cell_at(input.CachedBounds.Max + Math.Abs(d) * Vector3d.One, origin, h1));
            Cover ofCoarse = cover;                         // (its patches outside a round's region are not tested again: the region has to hold all that it has left)
            for (int F = 2; F <= FinestTips && cover.Bound > near && !CancelF(); F *= 2) {
                List<Vector3d> missing = null;
                double dev2 = dev; int unc2 = unc; bool free2 = true; Func<Vector3d, bool> nearby;
                List<Vector3i> tips2 = tips;
                MissingRound round = null;
                bool inside = false;
                for (int attempt = 0; attempt < MaxWider && !inside; ++attempt) {
                    missing = ofCoarse.Missing.Concat(ofCoarse.Open).ToList();
                    if (ofCoarse != cover) missing.AddRange(cover.Missing.Concat(cover.Open));
                    round = new MissingRound { OnlyCells = true, Around = 2, Limit = limit };
                    RefineRejectReason = "";
                    tips2 = tips;
                    refine_missing(null, null, fine, origin, h1, tree, input, result, missing, badCells, d, tol, F, ref tips2, ref dev2, ref unc2, ref free2, out nearby, round);
                    if (RefineRejectReason != "" || CancelF()) return;
                    if (round.TooCoarse) break;
                    if (round.Cells.Any(c => Math.Max(c.x, Math.Max(c.y, c.z)) >= (1 << 20) / FinestTips - TipMargin)) return;      // (the keys of the finest cells)

                    // the seam has to lie where the finest round has its fine cells: at their border the contour differs from one with fine cells on both sides
                    List<Vector3i> more = outside(round.Cells, TipMargin, inRegion);
                    if (more.Count > 0) more = outside(round.Cells, TipWiden, inRegion);
                    if (more.Count == 0) { inside = true; break; }      // (never the first time without a finest round)
                    List<Vector3i> region2; double dev1; int unc1; bool free1;
                    MissingRound wider; DMesh3 mesh;
                    var repeat = new RejectedCells(cell_at(input.CachedBounds.Max + Math.Abs(d) * Vector3d.One, origin, h));
                    var asked = new List<Vector3i>(more);
                    MissingRound last = finest;
                    for (;;) {
                        region2 = region; dev1 = dev; unc1 = unc; free1 = coarseFree;
                        wider = new MissingRound { Always = true };
                        mesh = refine_missing(dc, grid, nodeValue, origin, h, tree, input, coarse ?? result, missing, asked, d, tol, FinestRound, ref region2, ref dev1, ref unc1, ref free1, out nearby, wider, last);
                        last = wider;
                        // (rejected for a few triangles that are not certified: once more with their cells, as the rounds before)
                        if (mesh != null || RefineRejectReason != "bound not lower" || !repeat.Add(asked, FinestRound, rejectedUnc, rejectedDev)) break;
                        asked.AddRange(more);
                    }
                    if (mesh == null) return;
                    Cover wide = cover_again(input, tree, mesh, d, h, near, nearby);
                    if (grid.Unchecked) { wide.Add(grid.Owed(mesh, nearby)); grid.Unchecked = false; }
                    if (CancelF()) return;
                    wide.AddThin(ofCoarse);
                    coarse = mesh; region = region2; finest = wider; fine = wider.Fine; coarseFree = free1; ofCoarse = wide;
                    inRegion.UnionWith(region);
                    if (wide.BetterThan(cover, h)) {
                        result = mesh; cover = wide; dev = dev1; unc = unc1; SelfIntersectionFree = free1; MissingRefineFactor = FinestRound;
                        if (cover.Bound <= near) return;
                    }
                }
                if (round.TooCoarse) continue;
                if (!inside) { RefineRejectReason = "seam"; return; }

                MissingRound at = finest;
                Func<Vector3i, double> values = fine;
                var fromFinest = new LocalBase { Coarse = coarse, CoarseBad = at.Bad, CoarseDev = at.Dev, CoarseFree = coarseFree, Finest = true, Cells = at.FineCells,
                    Contour = (part) => contour(h1, values, FinestRound, part) };
                round = new MissingRound { Cells = round.Cells, FineCells = round.FineCells };
                tips2 = tips; dev2 = dev; unc2 = unc;
                DMesh3 refined = refine_missing(null, fromFinest, values, origin, h1, tree, input, coarse, missing, badCells, d, tol, F, ref tips2, ref dev2, ref unc2, ref free2, out nearby, round);
                if (refined == null) {
                    if (at_limit(RefineRejectReason)) break;
                    if (RefineRejectReason == "bound not lower" && again.Add(badCells, F, rejectedUnc, rejectedDev)) F /= 2;
                    continue;
                }
                Cover left = cover_again(input, tree, refined, d, h, near, nearby);
                if (CancelF()) break;
                if (!left.BetterThan(cover, h)) { RefineRejectReason = "not less missing"; continue; }
                left.AddThin(ofCoarse); left.AddThin(cover);
                result = refined; cover = left; tips = tips2; dev = dev2; unc = unc2;
                SelfIntersectionFree = coarseFree; MissingRefineFactor = FinestRound * F; RefineRejectReason = "";
            }
        }
    }
}
