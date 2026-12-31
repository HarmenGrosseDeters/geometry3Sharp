using System;
using System.Collections.Generic;
using System.Linq;
using g3;

namespace gs
{
    // (#4492) RefineMissingSurface in steps, each of which halves the cells only around what the step before still misses. A step that cut everything refined so far once more
    // would have four times the cells of the one before wherever a wide thin part is found already, and only its rim still lacks something: up to 400 times what is needed.
    public partial class MeshOffset
    {
        internal bool GradedRounds = true;         // (tests) false: every round cuts all the cells that the rounds before did
        internal int GradedSteps { get; private set; }      // (tests) contours made by the steps
        internal Action<DMesh3, DMesh3, Func<Vector3d, bool>, Cover> StepForTests;      // (tests) the mesh before a step and after it, the places checked again and what is missing
        internal int StepsForTests = int.MaxValue;      // (tests) after so many steps the rounds follow, as at the node limit
        const int FinestGraded = FinestRound * FinestTips;
        const int MaxCertifyRepeats = 3;

        // the contour after a step: the coarse one of the next
        sealed class GradedLevel
        {
            public int Per;                         // its cells are h / Per
            public DMesh3 Mesh;
            public Cover Cover;
            public MissingRound Round;              // (Cells: the cells of the level before that it cuts)
            public HashSet<Vector3i> Region;
            public Func<Vector3i, double> Values;   // the field at its nodes
            public LocalBase Base;
        }

        // what the steps share; the best result so far is in Result, Cover, Dev and Unc
        sealed class GradedRun
        {
            public DualContouring Dc; public Vector3d Origin; public double H0, H, D, Tol, Near;      // (H0: the cell of the grid, H: that of the check)
            public Func<double, Func<Vector3i, double>, int, List<Vector3i>, DualContouring> Contour;
            public DMeshAABBTree3 Tree; public DMesh3 Input;
            public List<GradedLevel> Levels = new List<GradedLevel>();
            public DMesh3 Result; public Cover Cover; public double Dev; public int Unc;
            public List<Vector3i> First;            // cells that the first step cuts in any case (those of RefineUncertified)
            public long TipLimit;
        }

        // true: complete, cancelled or at a limit. false: a step did not fit to the one before, so that only rounds on the contour of the whole grid can go on
        bool repair_graded(DualContouring dc, LocalBase local, Func<Vector3i, double> nodeValue, Vector3d origin, double hGrid,
            Func<double, Func<Vector3i, double>, int, List<Vector3i>, DualContouring> contour, DMeshAABBTree3 tree, DMesh3 mesh, double d, double h, double tol, double near,
            ref DMesh3 result, ref Cover cover, ref List<Vector3i> region, ref double dev, ref int unc)
        {
            if (!(cover.Bound > near)) return true;
            var run = new GradedRun { Dc = dc, Origin = origin, H0 = hGrid, H = h, D = d, Tol = tol, Near = near, Contour = contour, Tree = tree, Input = mesh, Result = result, Cover = cover, Dev = dev, Unc = unc,
                First = region, TipLimit = Math.Max(4L * local.Cells.Count, MaxStoredNodes / 20) };
            run.Levels.Add(new GradedLevel { Per = 1, Mesh = local.Coarse, Cover = cover, Values = nodeValue, Base = local });
            bool fits = true;
            for (int k = 1; (1 << k) <= FinestGraded && run.Cover.Bound > near && !CancelF(); ++k) {
                if (k > StepsForTests) { fits = false; break; }
                GradedLevel before = run.Levels[k - 1];
                List<Vector3i> bad = cells_to_certify(before, origin, hGrid / before.Per);
                if (graded_step(run, k, bad)) continue;
                fits = CancelF() || RefineRejectReason == "work limit" || (at_limit(RefineRejectReason) && MissingRefineFactor >= FinestRound);
                break;
            }
            // complete, but some triangles are not certified, mostly at the border of the finer cells: the last step once more with their cells among the finer ones
            for (int repeat = 0; fits && repeat < MaxCertifyRepeats && run.Unc > 0 && !(run.Cover.Bound > near) && !CancelF(); ++repeat) {
                int k = run.Levels.Count - 1, uncBefore = run.Unc;
                List<Vector3i> bad = cells_to_certify(run.Levels[k], origin, 2 * hGrid / run.Levels[k].Per);
                if (bad.Count == 0 || !graded_step(run, k, bad) || run.Unc >= uncBefore) break;
            }
            if (!CancelF() && !(run.Cover.Bound > near)) RefineRejectReason = "";
            result = run.Result; cover = run.Cover; dev = run.Dev; unc = run.Unc;
            if (MissingRefineFactor > 1 && run.Levels.Count > 1) region = run.Levels[1].Round.Cells;      // (for rounds after these: they start from the first contour again)
            return fits;
        }

        // the cells of size h of a level's uncertified triangles
        List<Vector3i> cells_to_certify(GradedLevel level, Vector3d origin, double h)
        {
            var cells = new List<Vector3i>();
            if (level.Round == null) return cells;
            var corners = new List<Vector3d>();
            add_corners(level.Mesh, level.Round.Bad, corners);
            next_cells(corners, origin, h, cells);
            return cells;
        }

        // Levels[k] from Levels[k - 1], with the cells around what that misses and the cells more (of its grid); the levels from k on are replaced. false: not possible, see RefineRejectReason
        bool graded_step(GradedRun run, int k, List<Vector3i> more)
        {
            int per = 1 << (k - 1);
            double hb = run.H0 / per;
            var asked = new List<Vector3i>(more);
            var again = new RejectedCells(cell_at(run.Input.CachedBounds.Max + Math.Abs(run.D) * Vector3d.One, run.Origin, hb));
            MissingRound last = run.Levels.Count > k ? run.Levels[k].Round : null;      // (the step is made again with more cells: only what these change)
            for (int widened = 0; ; ) {
                if (CancelF()) return false;
                GradedLevel before = run.Levels[k - 1];
                List<Vector3d> missing = before.Cover.Missing.Concat(before.Cover.Open).ToList();
                List<Vector3i> region = k == 1 ? run.First : null;
                double dev = run.Dev; int unc = run.Unc; bool free = SelfIntersectionFree;
                Func<Vector3d, bool> nearby;
                var round = new MissingRound { Always = true, Around = 1, Limit = 2 * per > FinestRound ? run.TipLimit : 0 };
                RefineRejectReason = "";
                if (k > 1) {
                    // the seam has to lie where the level before has its own fine cells: at their border its contour differs from one with fine cells on both sides
                    round.OnlyCells = true;
                    refine_missing(null, null, before.Values, run.Origin, hb, run.Tree, run.Input, before.Mesh, missing, asked, run.D, run.Tol, 2, ref region, ref dev, ref unc, ref free, out nearby, round, last);
                    if (RefineRejectReason != "" || CancelF()) return false;
                    if (round.Cells.Any(c => Math.Max(c.x, Math.Max(c.y, c.z)) >= (1 << 19) - TipMargin)) { RefineRejectReason = "node limit"; return false; }      // (the keys of the finer cells)
                    // (only cells that hold a part of the surface count, here and there)
                    Func<Vector3i, double> finer = round.Fine;
                    List<Vector3i> cut = holding_surface(round.Cells, run, finer, hb);
                    if (holding_surface(outside(cut, TipMargin, before.Region, 2), run, before.Values, 2 * hb).Count > 0) {
                        if (++widened > MaxWider) { RefineRejectReason = "seam"; return false; }
                        List<Vector3i> wider = holding_surface(outside(cut, TipWiden, before.Region, 2), run, before.Values, 2 * hb);
                        wider.AddRange(before.Round.Cells);
                        if (!graded_step(run, k - 1, wider)) return false;
                        last = null;
                        if (!(run.Cover.Bound > run.Near)) return true;
                        continue;
                    }
                    round = last != null ? new MissingRound { Always = true, Around = 1 } : new MissingRound { Cells = round.Cells, FineCells = round.FineCells, Always = true, Around = 1 };
                }
                ++GradedSteps;
                DMesh3 refined = refine_missing(k == 1 ? run.Dc : null, before.Base, before.Values, run.Origin, hb, run.Tree, run.Input, before.Mesh, missing, asked, run.D, run.Tol, 2,
                    ref region, ref dev, ref unc, ref free, out nearby, round, last);
                if (CancelF() || (refined == null && round.Mesh == null)) return false;
                if (refined == null && RefineRejectReason == "bound not lower" && again.Add(asked, 2 * per, rejectedUnc, rejectedDev)) {
                    last = round;      // (its cells, those of more among them, stay)
                    continue;
                }
                var level = new GradedLevel { Per = 2 * per, Mesh = round.Mesh, Round = round, Region = new HashSet<Vector3i>(round.Cells), Values = round.Fine };
                Func<Vector3i, double> values = round.Fine;
                level.Base = new LocalBase { Coarse = round.Mesh, CoarseBad = round.Bad, CoarseDev = round.Dev, CoarseFree = round.Free, Finest = true, Steps = true, Per = 2 * per, Cells = round.FineCells,
                    Contour = (part) => run.Contour(0.5 * hb, values, 2 * per, part) };
                // (also where the step is no better, for a part that these cells do not see yet: the next one starts from it, and then only the places around its own cells are checked)
                level.Cover = cover_again(run.Input, run.Tree, round.Mesh, run.D, run.H, run.Near, nearby);
                if (CancelF()) return false;
                level.Cover.AddThin(before.Cover);
                StepForTests?.Invoke(before.Mesh, round.Mesh, nearby, level.Cover);
                run.Levels.RemoveRange(k, run.Levels.Count - k);
                run.Levels.Add(level);
                if (refined == null) return true;       // (RefineRejectReason: "bound not lower")
                if (!level.Cover.BetterThan(run.Cover, run.H) && !(unc < run.Unc && !(level.Cover.Bound > run.Near))) { RefineRejectReason = "not less missing"; return true; }
                run.Result = refined; run.Cover = level.Cover; run.Dev = dev; run.Unc = unc;
                SelfIntersectionFree = free; MissingRefineFactor = 2 * per; RefineRejectReason = "";
                return true;
            }
        }

        // those of the cells (of size h) that the surface crosses, by the field at the nodes of cells half as large
        List<Vector3i> holding_surface(List<Vector3i> cells, GradedRun run, Func<Vector3i, double> fine, double h)
        {
            var holds = new bool[cells.Count];
            Action<int> one = (i) => {
                var own = new List<Vector3i>();
                long count = 0;
                Vector3i c = cells[i];
                crossed_fine_cells(run.Tree, fine, run.Origin, h, Math.Abs(run.D), new Vector3i(2 * c.x, 2 * c.y, 2 * c.z), 2, 2, own, ref count);
                holds[i] = own.Count > 0;
            };
            if (UseParallel) gParallel.ForEach(Interval1i.Range(cells.Count), one);
            else for (int i = 0; i < cells.Count; ++i) one(i);
            var found = new List<Vector3i>();
            for (int i = 0; i < cells.Count; ++i) if (holds[i]) found.Add(cells[i]);
            return found;
        }
    }
}
