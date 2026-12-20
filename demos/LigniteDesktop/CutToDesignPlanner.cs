using System;
using System.Collections.Generic;
using System.Linq;
using System.Numerics;
using g3;

namespace LigniteDesktop
{
    public enum CutToDesignBlockState
    {
        Pending,
        Active,
        Done,
        SkippedEmpty,
        SkippedUnreachable
    }

    /// <summary>
    /// One scheduled cut block derived from the positive difference <c>max(0, current - target)</c>
    /// on a <see cref="DesignSurface"/>. Blocks whose remaining cut volume is at or below the threshold are
    /// marked <see cref="CutToDesignBlockState.SkippedEmpty"/> so machines never drive to "dig air".
    /// </summary>
    public sealed class CutToDesignBlock
    {
        public int Id;
        public int Bench;                // 1-based from pit floor upward
        public int Sector;
        public int Band;
        public double ThetaLo, ThetaHi;
        public double DLo, DHi;          // signed distance range in this bench's frame
        public double ToeZ, CrestZ;
        public double InitialCutM3;
        public double RemainingCutM3;
        public CutToDesignBlockState State = CutToDesignBlockState.Pending;
        public List<int> Predecessors { get; } = new List<int>();
        public List<Vector2> BenchLine { get; set; } = new List<Vector2>();
        public bool FaceRight { get; set; } = true;
        public string Note { get; set; } = "";
    }

    /// <summary>
    /// Helper functions and precedence-ordered schedule connecting a <see cref="DesignSurface"/> to the live
    /// excavator loop. Reuses <see cref="CutBlockPlan"/> footprints and <see cref="MiningPlan.Build"/> stations.
    /// </summary>
    public sealed class CutToDesignSchedule
    {
        public DesignSurface Design { get; private set; }
        public double CellM { get; private set; }
        public double BandM { get; private set; }
        public int SectorCount { get; private set; }
        public double MinBlockCutM3 { get; private set; }
        public double InitialCutM3 { get; private set; }
        /// <summary> Exact count of blocks currently in <see cref="CutToDesignBlockState.SkippedEmpty"/>. </summary>
        public int SkippedEmptyCount => Blocks.Count(b => b.State == CutToDesignBlockState.SkippedEmpty);
        public List<CutToDesignBlock> Blocks { get; } = new List<CutToDesignBlock>();

        /// <summary> Number of blocks currently waiting to be executed. </summary>
        public int PendingCount => Blocks.Count(b => b.State == CutToDesignBlockState.Pending);
        /// <summary> Number of blocks completed. </summary>
        public int DoneCount => Blocks.Count(b => b.State == CutToDesignBlockState.Done);
        /// <summary> Sum of remaining cut volume across Pending/Active blocks. </summary>
        public double RemainingPlannedCutM3 => Blocks.Where(b => b.State == CutToDesignBlockState.Pending || b.State == CutToDesignBlockState.Active).Sum(b => b.RemainingCutM3);

        /// <summary> Maximum cell count permitted in <see cref="Build(DesignSurface, Func{double, double, double}, double, double, double, double, double, double, double, double)"/>. </summary>
        public const long MaxCells = 25_000_000L;

        /// <summary>
        /// Builds a precedence-ordered cut-to-design block schedule strictly from the positive difference
        /// between <paramref name="current"/> and <paramref name="design"/>.
        /// Empty ("air") blocks with cut volume &lt;= <paramref name="minBlockCutM3"/> are marked
        /// <see cref="CutToDesignBlockState.SkippedEmpty"/> immediately.
        /// Window extents (<c>x1 - x0</c>, <c>y1 - y0</c>) should be multiples of <paramref name="cellM"/>;
        /// partial trailing strips smaller than <paramref name="cellM"/> are omitted by <see cref="Math.Floor(double)"/>.
        /// </summary>
        public static CutToDesignSchedule Build(
            DesignSurface design,
            Func<double, double, double> current,
            double x0, double y0, double x1, double y1,
            double cellM = 20.0,
            double bandM = 80.0,
            double sectorLengthM = 240.0,
            double minBlockCutM3 = 100.0)
        {
            if (design == null || !design.Valid) throw new ArgumentException("Design surface must be valid.", nameof(design));
            if (current == null) throw new ArgumentNullException(nameof(current));
            if (design.Floor == null || design.Benches.Count == 0)
                throw new ArgumentException("Design surface must have a floor and at least one bench for block scheduling.", nameof(design));
            if (!double.IsFinite(cellM) || !(cellM > 0.0)) throw new ArgumentOutOfRangeException(nameof(cellM));
            if (!double.IsFinite(bandM) || !(bandM > 0.0)) throw new ArgumentOutOfRangeException(nameof(bandM));
            if (!double.IsFinite(x0) || !double.IsFinite(y0) || !double.IsFinite(x1) || !double.IsFinite(y1) || !(x1 > x0) || !(y1 > y0))
                throw new ArgumentException("Window must be finite and have positive extent.");

            var sched = new CutToDesignSchedule {
                Design = design,
                CellM = cellM,
                BandM = bandM,
                MinBlockCutM3 = double.IsFinite(minBlockCutM3) ? Math.Max(0.0, minBlockCutM3) : 0.0
            };

            long nxL = Math.Max(1L, (long)Math.Floor((x1 - x0) / cellM));
            long nyL = Math.Max(1L, (long)Math.Floor((y1 - y0) / cellM));
            if (nxL > MaxCells || nyL > MaxCells || nxL > MaxCells / nyL)
                throw new ArgumentOutOfRangeException(nameof(cellM), $"Grid cell count ({nxL} x {nyL}) exceeds MaxCells ({MaxCells}).");
            int nx = (int)nxL, ny = (int)nyL;
            double rRef = Math.Max(50.0, 0.5 * (design.Floor.MaxVertexDistance + design.Benches.Count * (design.WallRunM + design.MidBermM) * 0.5));
            sched.SectorCount = Math.Clamp((int)Math.Round(2.0 * Math.PI * rRef / Math.Max(10.0, sectorLengthM)), 4, 64);
            double sectorW = 2.0 * Math.PI / sched.SectorCount;
            double sd0 = design.Floor.SignedDistance(design.Floor.Cx, design.Floor.Cy);
            double dOrigin = -(Math.Ceiling(-sd0 / bandM) + 1.0) * bandM;
            double area = cellM * cellM;
            int nb = design.Benches.Count;

            var index = new Dictionary<(int b, int s, int k), int>();
            for (int iy = 0; iy < ny; ++iy) {
                double y = y0 + (iy + 0.5) * cellM;
                for (int ix = 0; ix < nx; ++ix) {
                    double x = x0 + (ix + 0.5) * cellM;
                    double cur = current(x, y);
                    double tgt = design.TargetZ(x, y);
                    if (!double.IsFinite(cur) || !double.IsFinite(tgt) || cur <= tgt) continue;

                    double cellCut = (cur - tgt) * area;
                    sched.InitialCutM3 += cellCut;

                    for (int b = 0; b < nb; ++b) {
                        var bn = design.Benches[b];
                        double hi = b == nb - 1 ? cur : Math.Min(cur, bn.CrestZ);
                        double lo = Math.Max(tgt, bn.ToeZ);
                        double thick = hi - lo;
                        if (!(thick > 0.0)) continue;

                        double bx = design.Floor.Cx + bn.ShiftX;
                        double by = design.Floor.Cy + bn.ShiftY;
                        double th = Math.Atan2(y - by, x - bx);
                        if (th < 0.0) th += 2.0 * Math.PI;
                        int s = Math.Min(sched.SectorCount - 1, (int)(th / sectorW));
                        double d = design.Floor.SignedDistance(x - bn.ShiftX, y - bn.ShiftY);
                        int k = Math.Max(0, (int)Math.Floor((d - dOrigin) / bandM));
                        var key = (bn.Index, s, k);
                        if (!index.TryGetValue(key, out int id)) {
                            id = sched.Blocks.Count;
                            index[key] = id;
                            sched.Blocks.Add(new CutToDesignBlock {
                                Id = id,
                                Bench = bn.Index,
                                Sector = s,
                                Band = k,
                                ThetaLo = s * sectorW,
                                ThetaHi = (s + 1) * sectorW,
                                DLo = dOrigin + k * bandM,
                                DHi = dOrigin + (k + 1) * bandM,
                                ToeZ = bn.ToeZ,
                                CrestZ = bn.CrestZ
                            });
                        }
                        var blk = sched.Blocks[id];
                        double vol = thick * area;
                        blk.InitialCutM3 += vol;
                        blk.RemainingCutM3 += vol;
                    }
                }
            }

            // Skip empty/negligible blocks and compute bench lines for active blocks
            double cycleMax = design.WallRunM + design.WorkingBermM;
            int lead = Math.Max(1, (int)Math.Ceiling(cycleMax / bandM));
            var maxBand = new Dictionary<(int b, int s), int>();
            foreach (var blk in sched.Blocks) {
                var key = (blk.Bench, blk.Sector);
                if (!maxBand.TryGetValue(key, out int mk) || blk.Band > mk) maxBand[key] = blk.Band;
                if (blk.InitialCutM3 <= sched.MinBlockCutM3) {
                    blk.State = CutToDesignBlockState.SkippedEmpty;
                    blk.Note = "below minimum cut volume";
                } else {
                    double dLine = Math.Max(blk.DLo, sd0 + 1.0);
                    if (dLine < blk.DHi) {
                        blk.BenchLine = design.BenchLine(blk.Bench, dLine, blk.ThetaLo, blk.ThetaHi);
                        blk.FaceRight = true; // CCW contour around pit centre: right normal points outward into face
                    } else if (blk.DHi <= sd0 + 1.0) {
                        // Innermost band when (Cx, Cy) is not the Chebyshev centre: push line 1 m inside reachable level set
                        blk.BenchLine = design.BenchLine(blk.Bench, sd0 + 1.0, blk.ThetaLo, blk.ThetaHi);
                        blk.FaceRight = true;
                    }
                    if (blk.BenchLine.Count < 2) {
                        blk.State = CutToDesignBlockState.SkippedEmpty;
                        blk.Note = "no face line inside floor contour";
                        }
                }
            }

            // Precedence: inner band before outer band, previous sector before next sector, bench above leads by one cycle
            foreach (var blk in sched.Blocks) {
                if (index.TryGetValue((blk.Bench, blk.Sector, blk.Band - 1), out int prevBand))
                    blk.Predecessors.Add(prevBand);
                if (blk.Sector > 0 && index.TryGetValue((blk.Bench, blk.Sector - 1, blk.Band), out int prevSec))
                    blk.Predecessors.Add(prevSec);
                if (blk.Bench < nb && maxBand.TryGetValue((blk.Bench + 1, blk.Sector), out int top)) {
                    int kk = Math.Min(top, blk.Band + lead);
                    for (; kk >= 0; --kk) {
                        if (index.TryGetValue((blk.Bench + 1, blk.Sector, kk), out int above)) {
                            blk.Predecessors.Add(above);
                            break;
                        }
                    }
                }
            }

            return sched;
        }

        /// <summary> Builds a schedule over the full extent of <paramref name="store"/>. </summary>
        public static CutToDesignSchedule Build(
            DesignSurface design,
            DgmTileStore store,
            double cellM = 20.0,
            double bandM = 80.0,
            double sectorLengthM = 240.0,
            double minBlockCutM3 = 100.0)
        {
            if (store == null) throw new ArgumentNullException(nameof(store));
            return Build(design, (x, y) => store.SampleHeight(x, y), 0.0, 0.0, store.WidthMetres, store.HeightMetres, cellM, bandM, sectorLengthM, minBlockCutM3);
        }

        /// <summary>
        /// Returns the next ready pending block whose predecessors are all finished/skipped.
        /// Priority: same bench as <paramref name="preferredBench"/>, then higher bench, then lower sector, then inner band.
        /// </summary>
        public CutToDesignBlock NextReadyBlock(int preferredBench = -1)
        {
            CutToDesignBlock best = null;
            foreach (var blk in Blocks) {
                if (blk.State != CutToDesignBlockState.Pending) continue;
                bool ready = true;
                for (int i = 0; i < blk.Predecessors.Count; ++i) {
                    var ps = Blocks[blk.Predecessors[i]].State;
                    if (ps == CutToDesignBlockState.Pending || ps == CutToDesignBlockState.Active) {
                        ready = false;
                        break;
                    }
                }
                if (!ready) continue;
                if (best == null || ComparePriority(blk, best, preferredBench) < 0)
                    best = blk;
            }
            return best;
        }

        static int ComparePriority(CutToDesignBlock a, CutToDesignBlock b, int preferredBench)
        {
            bool aPref = preferredBench > 0 && a.Bench == preferredBench;
            bool bPref = preferredBench > 0 && b.Bench == preferredBench;
            if (aPref != bPref) return aPref ? -1 : 1;
            if (a.Bench != b.Bench) return b.Bench.CompareTo(a.Bench);   // higher bench first (top-down)
            if (a.Sector != b.Sector) return a.Sector.CompareTo(b.Sector);
            return a.Band.CompareTo(b.Band);
        }

        /// <summary>
        /// Pure query: returns true iff <paramref name="blk"/> still has ground above <see cref="Design"/> within its bench
        /// elevation slab (<c>[ToeZ, CrestZ]</c>; top bench unbounded above) by more than <paramref name="tolM"/>.
        /// Does not mutate block state or <see cref="SkippedEmptyCount"/>.
        /// </summary>
        public bool EvaluateRemainingCut(CutToDesignBlock blk, Func<double, double, double> current, double tolM = 0.05)
        {
            if (blk == null || current == null || blk.BenchLine.Count < 2) return false;
            var bn = Design.Benches[blk.Bench - 1];
            bool isTopBench = blk.Bench == Design.Benches.Count;
            double rMax = Math.Max(10.0, blk.DHi - blk.DLo);
            double step = Math.Max(2.0, Math.Min(CellM * 0.5, 10.0));
            double bx = Design.Floor.Cx + bn.ShiftX, by = Design.Floor.Cy + bn.ShiftY;
            double sd0 = Design.Floor.SignedDistance(Design.Floor.Cx, Design.Floor.Cy);
            int angSteps = Math.Max(3, (int)Math.Ceiling((blk.ThetaHi - blk.ThetaLo) * Math.Max(20.0, blk.DHi + Design.Floor.MaxVertexDistance) / step));
            int radSteps = Math.Max(3, (int)Math.Ceiling(rMax / step));
            double tol = double.IsFinite(tolM) ? Math.Max(0.0, tolM) : 0.05;
            for (int ia = 0; ia <= angSteps; ++ia) {
                double th = blk.ThetaLo + (blk.ThetaHi - blk.ThetaLo) * ia / angSteps;
                double ux = Math.Cos(th), uy = Math.Sin(th);
                for (int ir = 0; ir <= radSteps; ++ir) {
                    double d = blk.DLo + (blk.DHi - blk.DLo) * ir / radSteps;
                    if (!(sd0 < d)) continue;
                    double lo = 0.0, hi = Design.Floor.MaxVertexDistance + Math.Max(0.0, d) + 10.0;
                    for (int it = 0; it < 24; ++it) {
                        double mid = 0.5 * (lo + hi);
                        if (Design.Floor.SignedDistance(Design.Floor.Cx + mid * ux, Design.Floor.Cy + mid * uy) < d) lo = mid; else hi = mid;
                    }
                    double r = 0.5 * (lo + hi);
                    double x = bx + r * ux, y = by + r * uy;
                    double cur = current(x, y);
                    double tgt = Design.TargetZ(x, y);
                    if (!double.IsFinite(cur) || !double.IsFinite(tgt)) continue;
                    double slabHi = isTopBench ? cur : Math.Min(cur, bn.CrestZ);
                    double slabLo = Math.Max(tgt, bn.ToeZ);
                    if (slabHi - slabLo > tol) return true;
                }
            }
            return false;
        }

        /// <summary>
        /// Re-checks whether a pending block still has ground above <see cref="Design"/> before dispatching a machine.
        /// If empty and currently <see cref="CutToDesignBlockState.Pending"/>, marks it
        /// <see cref="CutToDesignBlockState.SkippedEmpty"/> and increments <see cref="SkippedEmptyCount"/>.
        /// </summary>
        public bool HasRemainingCut(CutToDesignBlock blk, Func<double, double, double> current, double tolM = 0.05)
        {
            if (EvaluateRemainingCut(blk, current, tolM)) return true;
            if (blk != null && blk.State == CutToDesignBlockState.Pending) {
                blk.RemainingCutM3 = 0.0;
                blk.State = CutToDesignBlockState.SkippedEmpty;
                blk.Note = "already at or below target";
            }
            return false;
        }

        // ---------------------------------------------------------------- cut-to-design floor clipping helpers

        /// <summary>
        /// Computes a conservative flat cutter floor over the plan polygon <paramref name="poly"/>: the maximum of
        /// <paramref name="targetZ"/> across the polygon's corners, sampled edges, and sampled interior.
        /// If ANY sampled point is non-finite (<c>NaN</c> or <c>+Infinity</c>), returns <c>+Infinity</c> so the caller
        /// conservatively refuses to cut through undefined or keep-out zones.
        /// </summary>
        public static double TargetFloorForFootprint(
            IReadOnlyList<Vector2d> poly,
            Func<double, double, double> targetZ,
            double sampleStepM = 2.0)
        {
            if (poly == null || poly.Count < 3 || targetZ == null) return double.PositiveInfinity;
            double step = double.IsFinite(sampleStepM) ? Math.Max(0.5, sampleStepM) : 2.0;
            double xmin = double.MaxValue, xmax = double.MinValue, ymin = double.MaxValue, ymax = double.MinValue;
            double maxZ = double.NegativeInfinity;
            int n = poly.Count;

            for (int i = 0; i < n; ++i) {
                Vector2d a = poly[i];
                if (a.x < xmin) xmin = a.x;
                if (a.x > xmax) xmax = a.x;
                if (a.y < ymin) ymin = a.y;
                if (a.y > ymax) ymax = a.y;
                double z = targetZ(a.x, a.y);
                if (!double.IsFinite(z)) return double.PositiveInfinity;
                if (z > maxZ) maxZ = z;

                Vector2d b = poly[(i + 1) % n];
                double len = (b - a).Length;
                int segs = (int)Math.Ceiling(len / step);
                for (int k = 1; k < segs; ++k) {
                    double t = (double)k / segs;
                    double zx = targetZ(a.x + t * (b.x - a.x), a.y + t * (b.y - a.y));
                    if (!double.IsFinite(zx)) return double.PositiveInfinity;
                    if (zx > maxZ) maxZ = zx;
                }
            }

            // Interior samples on a fixed spacing (handles curved/ridged custom target surfaces)
            int nx = (int)Math.Ceiling((xmax - xmin) / step);
            int ny = (int)Math.Ceiling((ymax - ymin) / step);
            double interiorStep = Math.Max(step, Math.Max(xmax - xmin, ymax - ymin) / 96.0);
            if (nx > 0 && ny > 0) {
                for (double y = ymin + 0.5 * interiorStep; y < ymax; y += interiorStep) {
                    for (double x = xmin + 0.5 * interiorStep; x < xmax; x += interiorStep) {
                        var p = new Vector2d(x, y);
                        if (!PointInPoly(poly, p)) continue;
                        double z = targetZ(x, y);
                        if (!double.IsFinite(z)) return double.PositiveInfinity;
                        if (z > maxZ) maxZ = z;
                    }
                }
            }
            return maxZ;
        }

        /// <summary>
        /// Evaluates whether the cutter footprint <paramref name="poly"/> still has material above
        /// <paramref name="targetZ"/> (within <paramref name="tolM"/>) and returns the safe flat cutter floor
        /// <c>max(nominalFloorZ, max targetZ in footprint)</c>.
        /// Returns false (do not carve) when <paramref name="poly"/> is null/invalid, any target sample is non-finite,
        /// or every sampled point inside <paramref name="poly"/> is already at/below the clipped floor + tolerance.
        /// </summary>
        public static bool ClipFloorToDesign(
            DgmTileStore store,
            IReadOnlyList<Vector2d> poly,
            Func<double, double, double> targetZ,
            double nominalFloorZ,
            double tolM,
            out double clippedFloorZ,
            out double footprintMaxCurrentZ,
            out double footprintMaxTargetZ,
            ExactDigWorld gridWorld = null)
        {
            clippedFloorZ = nominalFloorZ;
            footprintMaxCurrentZ = double.NegativeInfinity;
            footprintMaxTargetZ = double.NegativeInfinity;
            if (store == null || targetZ == null) return true;
            if (poly == null || poly.Count < 3) return false;

            footprintMaxTargetZ = TargetFloorForFootprint(poly, targetZ);
            if (!double.IsFinite(footprintMaxTargetZ)) return false;

            clippedFloorZ = Math.Max(nominalFloorZ, footprintMaxTargetZ);
            footprintMaxCurrentZ = CutBlockPlan.FootprintMaxZ(store, poly, gridWorld);
            if (!double.IsFinite(footprintMaxCurrentZ)) return false;

            double tol = double.IsFinite(tolM) ? Math.Max(0.0, tolM) : 0.0;
            // Air / slope-floor check: nothing above the clipped flat floor (beyond tolerance) -> do not carve
            return footprintMaxCurrentZ > clippedFloorZ + tol;
        }

        static bool PointInPoly(IReadOnlyList<Vector2d> poly, Vector2d p)
        {
            bool inside = false;
            for (int i = 0, j = poly.Count - 1; i < poly.Count; j = i++) {
                Vector2d a = poly[i], c = poly[j];
                if ((a.y > p.y) != (c.y > p.y) && p.x < (c.x - a.x) * (p.y - a.y) / (c.y - a.y) + a.x)
                    inside = !inside;
            }
            return inside;
        }
    }
}
