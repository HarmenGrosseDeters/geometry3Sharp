using System;
using System.Collections.Generic;
using System.Linq;
using System.Numerics;
using G3Demos.Demos;

namespace LigniteDesktop
{
    /// <summary> coal of one column slab: thickness and the quality at its middle (callers integrate over the slab) </summary>
    public readonly struct PitCoalSample
    {
        public readonly double ThicknessM, CalorificMJPerKg, AshPercent, SulphurPercent;
        public PitCoalSample(double thickness, double cal, double ash, double sul) { ThicknessM = thickness; CalorificMJPerKg = cal; AshPercent = ash; SulphurPercent = sul; }
    }

    /// <summary> One block of the extraction sequence: a bench slab (between the bench's toe and crest levels), one angular sector, one advance band </summary>
    public sealed class PitBlock
    {
        public int Id, Bench, Sector, Band;
        public double ThetaLo, ThetaHi, DLo, DHi;
        public double VolumeBankM3;
        public double[] ClassBankM3 = new double[5];
        public double CoalBankM3 => ClassBankM3[3];
        public double OverburdenBankM3 => VolumeBankM3 - ClassBankM3[3];
        public double CoalTonnes, TotalTonnes;
        public double CalMJPerKgTimesT, AshPctTimesT, SulPctTimesT;   // tonnage-weighted sums (divide by CoalTonnes)
        public bool RampConflict;
        public List<int> Predecessors = new List<int>();
    }

    /// <summary>
    /// Splits the volume between the terrain and a <see cref="PitDesign"/> into blocks (bench slab x sector x advance band) with the precedence rules of a
    /// top-down benched pit: the bench above leads by one cycle, a band follows the band before it and a sector follows its neighbour.
    /// Blocks also record the classes (overburden/coal) and the coal quality, when callbacks are given.
    /// </summary>
    public sealed class PitBlockModel
    {
        public PitDesign Design { get; private set; }
        public double CellM { get; private set; }
        public double X0 { get; private set; }
        public double Y0 { get; private set; }
        public int Nx { get; private set; }
        public int Ny { get; private set; }
        public int SectorCount { get; private set; }
        public double BandM { get; private set; }
        public double DOrigin { get; private set; }
        public List<PitBlock> Blocks { get; } = new List<PitBlock>();
        /// <summary> per bench (index b-1) and cell (ix + iy * Nx): the block that removes that column's slab, -1 where there is none </summary>
        public int[][] CellBlock { get; private set; }
        /// <summary> per cell: terrain height, signed distance to the floor outline and the final stair height (the independent reference of the tests) </summary>
        public double[] Terrain { get; private set; }
        public double[] SignedDistance { get; private set; }
        public double TotalVolumeBankM3 { get; private set; }
        /// <summary> sum of max(0, terrain - stair) x cell area, computed without the slabs: the reference the block volumes are conserved against </summary>
        public double ReferenceExcavationM3 { get; private set; }

        public double[] ClassTotals() { var t = new double[5]; foreach (var b in Blocks) for (int c = 0; c < 5; ++c) t[c] += b.ClassBankM3[c]; return t; }

        public static PitBlockModel Build(PitDesign design, Func<double, double, double> terrain,
            double x0, double y0, double x1, double y1, double cellM, double bandM, double sectorLengthM,
            Action<double, double, double, double, double[]> classify = null, Func<double, double, double, double, PitCoalSample?> coalSample = null)
        {
            if (design == null || !design.Valid) throw new ArgumentException("the design is not valid");
            var m = new PitBlockModel { Design = design, CellM = cellM, X0 = x0, Y0 = y0, BandM = bandM };
            m.Nx = Math.Max(1, (int)Math.Floor((x1 - x0) / cellM));
            m.Ny = Math.Max(1, (int)Math.Floor((y1 - y0) / cellM));
            double rRef = Math.Max(50.0, 0.5 * (design.Floor.MaxVertexDistance + design.Benches.Count * design.CycleM * 0.5));
            m.SectorCount = Math.Clamp((int)Math.Round(2 * Math.PI * rRef / Math.Max(10.0, sectorLengthM)), 4, 64);
            double sd0 = design.Floor.SignedDistance(design.Floor.Cx, design.Floor.Cy);
            m.DOrigin = -(Math.Ceiling(-sd0 / bandM) + 1) * bandM;

            int cells = m.Nx * m.Ny, nb = design.Benches.Count;
            m.Terrain = new double[cells]; m.SignedDistance = new double[cells];
            m.CellBlock = new int[nb][];
            for (int b = 0; b < nb; ++b) { m.CellBlock[b] = new int[cells]; Array.Fill(m.CellBlock[b], -1); }
            var index = new Dictionary<(int b, int s, int k), int>();
            double area = cellM * cellM;
            var cls = new double[5];
            double sectorW = 2 * Math.PI / m.SectorCount;
            double[] ramp0 = new double[nb], ramp1 = new double[nb];
            for (int i = 0; i < nb; ++i) { ramp0[i] = design.Ramps[i].StartTheta; ramp1[i] = design.Ramps[i].EndTheta; }

            for (int iy = 0; iy < m.Ny; ++iy) {
                for (int ix = 0; ix < m.Nx; ++ix) {
                    double x = x0 + (ix + 0.5) * cellM, y = y0 + (iy + 0.5) * cellM;
                    int c = ix + iy * m.Nx;
                    double t = terrain(x, y);
                    double d = design.Floor.SignedDistance(x, y);
                    double stair = design.StairZ(d);
                    m.Terrain[c] = t; m.SignedDistance[c] = d;
                    if (t > stair) m.ReferenceExcavationM3 += (t - stair) * area;
                    double th = Math.Atan2(y - design.Floor.Cy, x - design.Floor.Cx); if (th < 0) th += 2 * Math.PI;
                    int s = Math.Min(m.SectorCount - 1, (int)(th / sectorW));
                    int k = Math.Max(0, (int)Math.Floor((d - m.DOrigin) / bandM));
                    for (int b = 0; b < nb; ++b) {
                        var bench = design.Benches[b];
                        double hi = b == nb - 1 ? t : Math.Min(t, bench.CrestZ);
                        double lo = Math.Max(stair, bench.ToeZ);
                        double thick = hi - lo;
                        if (!(thick > 0)) continue;
                        if (!index.TryGetValue((b + 1, s, k), out int id)) {
                            id = m.Blocks.Count;
                            index[(b + 1, s, k)] = id;
                            m.Blocks.Add(new PitBlock { Id = id, Bench = b + 1, Sector = s, Band = k, ThetaLo = s * sectorW, ThetaHi = (s + 1) * sectorW, DLo = m.DOrigin + k * bandM, DHi = m.DOrigin + (k + 1) * bandM });
                        }
                        var blk = m.Blocks[id];
                        m.CellBlock[b][c] = id;
                        double vol = thick * area;
                        blk.VolumeBankM3 += vol;
                        m.TotalVolumeBankM3 += vol;
                        if (classify != null) {
                            Array.Clear(cls, 0, 5);
                            classify(x, y, hi, lo, cls);
                            for (int q = 0; q < 5; ++q) blk.ClassBankM3[q] += cls[q] * area;
                        }
                        if (coalSample != null) {
                            var cs = coalSample(x, y, hi, lo);
                            if (cs.HasValue && cs.Value.ThicknessM > 0) {   // with a sample but no classifier the coal volume stays 0: pass both
                                double tonnes = cs.Value.ThicknessM * area * DgmTileStore.ClassDensity[3];
                                blk.CoalTonnes += tonnes;
                                blk.CalMJPerKgTimesT += cs.Value.CalorificMJPerKg * tonnes;
                                blk.AshPctTimesT += cs.Value.AshPercent * tonnes;
                                blk.SulPctTimesT += cs.Value.SulphurPercent * tonnes;
                            }
                        }
                    }
                }
            }
            foreach (var blk in m.Blocks) {
                if (classify != null) {
                    double tt = 0;
                    for (int c = 0; c < 5; ++c) tt += blk.ClassBankM3[c] * DgmTileStore.ClassDensity[c];
                    blk.TotalTonnes = tt;
                    if (coalSample == null) blk.CoalTonnes = blk.ClassBankM3[3] * DgmTileStore.ClassDensity[3];
                }
            }
            m.LinkPrecedence(index, ramp0, ramp1);
            return m;
        }

        void LinkPrecedence(Dictionary<(int b, int s, int k), int> index, double[] ramp0, double[] ramp1)
        {
            int lead = (int)Math.Ceiling(Design.CycleM / BandM);
            int nb = Design.Benches.Count;
            // last existing band per (bench, sector), to clamp the lead where the bench above ends earlier
            var maxBand = new Dictionary<(int b, int s), int>();
            foreach (var blk in Blocks) {
                var key = (blk.Bench, blk.Sector);
                if (!maxBand.TryGetValue(key, out int mk) || blk.Band > mk) maxBand[key] = blk.Band;
            }
            double w = Design.P.RampWidthM * 0.5;
            foreach (var blk in Blocks) {
                if (index.TryGetValue((blk.Bench, blk.Sector, blk.Band - 1), out int prevBand)) blk.Predecessors.Add(prevBand);
                if (blk.Sector > 0 && index.TryGetValue((blk.Bench, blk.Sector - 1, blk.Band), out int prevSector)) blk.Predecessors.Add(prevSector);
                if (blk.Bench < nb && maxBand.TryGetValue((blk.Bench + 1, blk.Sector), out int top)) {
                    int kk = Math.Min(top, blk.Band + lead);
                    // the nearest existing block of the bench above at or below kk
                    for (; kk >= 0; --kk) if (index.TryGetValue((blk.Bench + 1, blk.Sector, kk), out int above)) { blk.Predecessors.Add(above); break; }
                }
                // a block that lies in the footprint of its bench's ramp is mined after the other blocks of its bench with a lower band (the ramp is the way in)
                var ramp = Design.Ramps[blk.Bench - 1];
                var bench = Design.Benches[blk.Bench - 1];
                bool angle = ArcsOverlap(blk.ThetaLo, blk.ThetaHi, ramp.StartTheta, ramp.EndTheta);
                bool radial = blk.DHi > bench.ToeD - w && blk.DLo < bench.CrestD + w;
                blk.RampConflict = angle && radial;
            }
            foreach (var blk in Blocks.Where(b => b.RampConflict)) {
                foreach (var o in Blocks)
                    if (o.Bench == blk.Bench && !o.RampConflict && o.Band < blk.Band) blk.Predecessors.Add(o.Id);
                blk.Predecessors = blk.Predecessors.Distinct().ToList();
            }
        }

        static bool ArcsOverlap(double lo, double hi, double s, double e)
        {
            if (e - s >= 2 * Math.PI) return true;
            int k0 = (int)Math.Floor((lo - e) / (2 * Math.PI)), k1 = (int)Math.Ceiling((hi - s) / (2 * Math.PI));
            for (int k = k0; k <= k1; ++k) {
                double a = s + k * 2 * Math.PI, b = e + k * 2 * Math.PI;
                if (hi > a && lo < b) return true;
            }
            return false;
        }

        // ---------------------------------------------------------------- hand-off to the demo's machines

        /// <summary>
        /// The block as a bench candidate of the demo (<see cref="AutoMineCoordinator.StartOptimized"/> takes a list of these): the face line at the block's
        /// inner band edge over its sector, one pass per slice of the band. Null if the block has no reachable face line.
        /// </summary>
        public BenchCandidatePlan ToBenchCandidate(PitBlock b)
        {
            // the innermost bands reach below the floor's deepest point, where no face line exists: start the line 1 m inside the reachable level set
            double sd0 = Design.Floor.SignedDistance(Design.Floor.Cx, Design.Floor.Cy);
            double d = Math.Max(b.DLo, sd0 + 1.0);
            if (d >= b.DHi) return null;
            var line = Design.BenchLine(d, b.ThetaLo, b.ThetaHi);
            if (line.Count < 2) return null;
            int slices = Math.Max(1, (int)Math.Round(BandM / Design.P.SliceDepthM));
            var opts = PitDesign.OptionsFor(Design.P, slices);
            var passes = MiningPlan.Build(line, opts);
            var stations = new List<Station>();
            foreach (var p in passes) stations.AddRange(p.Stations);
            return new BenchCandidatePlan {
                BenchLine = line, Stations = stations, Options = opts,
                CoalBankM3 = b.CoalBankM3, OverburdenBankM3 = b.OverburdenBankM3, Score = b.CoalBankM3 - b.OverburdenBankM3 * 0.1
            };
        }
    }

    public sealed class ExtractionMachine
    {
        public string Id = "";
        /// <summary> bank m3 per productive hour (the operating-time model of the demo gives the factor; this class only divides volume by it) </summary>
        public double RateBankM3PerHour = 5000;
    }

    public sealed class ScheduledBlock
    {
        public int Block, Machine;
        public double StartH, EndH;
    }

    public sealed class ExtractionPeriod
    {
        public int Index;
        public double StartH, EndH;
        public double OverburdenBankM3, CoalBankM3, CoalTonnes;
        public double CalorificMJPerKg, AshPercent, SulphurPercent;   // tonnage weighted, 0 when no coal
        /// <summary> overburden bank m3 per tonne of coal (the public Hambach figure is about 6.2 m3/t), NaN without coal </summary>
        public double StrippingRatioM3PerT => CoalTonnes > 0 ? OverburdenBankM3 / CoalTonnes : double.NaN;
    }

    public sealed class ExtractionSchedule
    {
        public List<ScheduledBlock> Items { get; } = new List<ScheduledBlock>();
        public double MakespanH;
        public double[] MachineBusyH;
        public List<ExtractionPeriod> Periods { get; } = new List<ExtractionPeriod>();
        public double TotalOverburdenBankM3, TotalCoalBankM3, TotalCoalTonnes;
        public double OverallStrippingRatioM3PerT => TotalCoalTonnes > 0 ? TotalOverburdenBankM3 / TotalCoalTonnes : double.NaN;
    }

    /// <summary>
    /// Greedy dispatch of the blocks on the machines: the machine that is free first takes the ready block with the highest priority (same bench as before, then
    /// the higher bench, then the lower sector and band). Every block starts after all its predecessors have ended. This is a plausible order, not an optimum.
    /// </summary>
    public static class ExtractionScheduler
    {
        public static ExtractionSchedule Run(PitBlockModel model, IReadOnlyList<ExtractionMachine> machines, double periodHours = 24.0)
        {
            var blocks = model.Blocks;
            int n = blocks.Count, nm = machines.Count;
            var sched = new ExtractionSchedule { MachineBusyH = new double[nm] };
            if (n == 0 || nm == 0) return sched;
            var end = new double[n]; var assigned = new bool[n];
            var free = new double[nm]; var lastBench = new int[nm]; Array.Fill(lastBench, -1);
            int left = n;
            while (left > 0) {
                int m = 0;
                for (int i = 1; i < nm; ++i) if (free[i] < free[m]) m = i;
                double t = free[m];
                int best = -1; double bestReady = double.MaxValue; bool bestNow = false;
                for (int i = 0; i < n; ++i) {
                    if (assigned[i]) continue;
                    double ready = 0; bool ok = true;
                    foreach (int p in blocks[i].Predecessors) { if (!assigned[p]) { ok = false; break; } if (end[p] > ready) ready = end[p]; }
                    if (!ok) continue;
                    bool now = ready <= t + 1e-12;
                    if (best < 0) { best = i; bestReady = ready; bestNow = now; continue; }
                    if (now != bestNow) { if (now) { best = i; bestReady = ready; bestNow = true; } continue; }
                    if (!now) { if (ready < bestReady - 1e-12 || (Math.Abs(ready - bestReady) <= 1e-12 && Better(blocks[i], blocks[best], lastBench[m]))) { best = i; bestReady = ready; } continue; }
                    if (Better(blocks[i], blocks[best], lastBench[m])) { best = i; bestReady = ready; }
                }
                if (best < 0) throw new InvalidOperationException("the precedence graph has a cycle");
                double start = Math.Max(t, bestReady);
                if (!(machines[m].RateBankM3PerHour > 0)) throw new ArgumentException("machine rates must be positive");
                double dur = blocks[best].VolumeBankM3 / machines[m].RateBankM3PerHour;
                end[best] = start + dur; assigned[best] = true; --left;
                free[m] = end[best]; lastBench[m] = blocks[best].Bench;
                sched.MachineBusyH[m] += dur;
                sched.Items.Add(new ScheduledBlock { Block = best, Machine = m, StartH = start, EndH = end[best] });
                if (end[best] > sched.MakespanH) sched.MakespanH = end[best];
            }
            Accumulate(model, sched, periodHours);
            return sched;
        }

        static bool Better(PitBlock a, PitBlock b, int machineBench)
        {
            bool sa = a.Bench == machineBench, sb = b.Bench == machineBench;
            if (sa != sb) return sa;
            if (a.Bench != b.Bench) return a.Bench > b.Bench;
            if (a.Sector != b.Sector) return a.Sector < b.Sector;
            if (a.Band != b.Band) return a.Band < b.Band;
            return a.Id < b.Id;
        }

        static void Accumulate(PitBlockModel model, ExtractionSchedule s, double periodHours)
        {
            int np = Math.Max(1, (int)Math.Ceiling(s.MakespanH / periodHours - 1e-12));
            var cal = new double[np]; var ash = new double[np]; var sul = new double[np];
            for (int i = 0; i < np; ++i) s.Periods.Add(new ExtractionPeriod { Index = i, StartH = i * periodHours, EndH = Math.Min((i + 1) * periodHours, s.MakespanH) });
            foreach (var it in s.Items) {
                var b = model.Blocks[it.Block];
                double dur = it.EndH - it.StartH;
                s.TotalOverburdenBankM3 += b.OverburdenBankM3; s.TotalCoalBankM3 += b.CoalBankM3; s.TotalCoalTonnes += b.CoalTonnes;
                if (dur <= 0) { var p0 = s.Periods[Math.Min(np - 1, (int)(it.StartH / periodHours))]; Add(p0, b, 1.0, cal, ash, sul, p0.Index); continue; }
                int i0 = Math.Min(np - 1, (int)Math.Floor(it.StartH / periodHours)), i1 = Math.Min(np - 1, (int)Math.Floor((it.EndH - 1e-12) / periodHours));
                for (int i = i0; i <= i1; ++i) {
                    double lo = Math.Max(it.StartH, i * periodHours), hi = Math.Min(it.EndH, (i + 1) * periodHours);
                    if (hi > lo) Add(s.Periods[i], b, (hi - lo) / dur, cal, ash, sul, i);
                }
            }
            foreach (var p in s.Periods) {
                if (p.CoalTonnes > 0) { p.CalorificMJPerKg = cal[p.Index] / p.CoalTonnes; p.AshPercent = ash[p.Index] / p.CoalTonnes; p.SulphurPercent = sul[p.Index] / p.CoalTonnes; }
            }
        }

        static void Add(ExtractionPeriod p, PitBlock b, double f, double[] cal, double[] ash, double[] sul, int i)
        {
            p.OverburdenBankM3 += b.OverburdenBankM3 * f; p.CoalBankM3 += b.CoalBankM3 * f; p.CoalTonnes += b.CoalTonnes * f;
            cal[i] += b.CalMJPerKgTimesT * f; ash[i] += b.AshPctTimesT * f; sul[i] += b.SulPctTimesT * f;
        }
    }

    /// <summary> hand-off of a schedule to the demo's machines: an <see cref="OptimizationResult"/> that <see cref="AutoMineCoordinator.StartOptimized"/> takes as it is </summary>
    public static class PitPlanAdapter
    {
        /// <summary> the first scheduled block of each machine (earliest start) as a bench candidate; blocks without a reachable face line are skipped </summary>
        public static OptimizationResult ToOptimizationResult(PitBlockModel model, ExtractionSchedule schedule, int machines)
        {
            var res = new OptimizationResult { Summary = "Pit design (generic, non-certified)", SensitivityShiftM = 0 };
            for (int m = 0; m < machines; ++m) {
                foreach (var it in schedule.Items.Where(i => i.Machine == m).OrderBy(i => i.StartH)) {
                    var cand = model.ToBenchCandidate(model.Blocks[it.Block]);
                    if (cand == null) continue;
                    res.SelectedBenches.Add(cand);
                    res.CoalBankM3 += cand.CoalBankM3; res.OverburdenBankM3 += cand.OverburdenBankM3;
                    break;
                }
            }
            res.P10CoalM3 = res.P50CoalM3 = res.P90CoalM3 = res.CoalBankM3;
            return res;
        }
    }

    /// <summary> Adapters from the demo's geology to the callbacks of <see cref="PitBlockModel.Build"/> </summary>
    public static class PitGeology
    {
        /// <summary> material classes from the store's layer table (same table the machines book their removed volume with) </summary>
        public static Action<double, double, double, double, double[]> Classifier(DgmTileStore store) => (x, y, zTop, zBot, dst) => store.AccumulateClasses(x, y, zTop, zBot, dst);

        /// <summary> height of the base of the deepest coal layer of the store's layer table at (x, y): where a pit that mines the seam has to put its floor </summary>
        public static Func<double, double, double> SeamBaseZ(DgmTileStore store) => (x, y) => {
            double d = 0;
            foreach (var l in DgmTileStore.LayerTable) if (l.cls == 3 && l.d1 < 1e8) d = Math.Max(d, l.d1);
            return d > 0 ? store.LocalHorizonZRef(x, y) - d : double.NaN;
        };

        /// <summary> coal quality of the synthetic seam block model: one sample at the middle of every coal interval of the column slab, thickness weighted </summary>
        public static Func<double, double, double, double, PitCoalSample?> CoalFromBlockModel(DgmTileStore store, SeamTetBlockModel model)
        {
            return (x, y, zTop, zBot) => {
                double zref = store.LocalHorizonZRef(x, y);
                double dTop = zref - zTop, dBot = zref - zBot;
                double thick = 0, cal = 0, ash = 0, sul = 0;
                foreach (var l in DgmTileStore.LayerTable) {
                    if (l.cls != 3) continue;
                    double a = Math.Max(dTop, l.d0), b = Math.Min(dBot, l.d1);
                    if (b <= a) continue;
                    double zMid = zref - 0.5 * (a + b);
                    var q = model.EvaluateAt(new g3.Vector3d(x, y, zMid));
                    thick += b - a; cal += q.Calorific * (b - a); ash += q.Ash * (b - a); sul += q.Sulphur * (b - a);
                }
                return thick > 0 ? new PitCoalSample(thick, cal / thick, ash / thick, sul / thick) : (PitCoalSample?)null;
            };
        }
    }
}

namespace LigniteDesktop
{
    /// <summary> berm of a final wall from the demo's 3D Simplified Bishop solver (non-certified): the smallest berm whose critical factor of safety reaches the target </summary>
    public static class PitSlopeSizing
    {
        /// <summary> lowest Bishop Fs over nine deep ellipsoids (an upper bound on the true critical Fs: no toe, inter-ramp or single-bench surfaces) of the family for the wall of a design with this berm; classAtZ gives the layer class at a height, ru the pore pressure ratio </summary>
        public static double CriticalFs(PitDesignParameters p, double berm, double floorZ, double wallHeightM, Func<double, int> classAtZ, double ru, int columns = 24)
            => CriticalFs(p, berm, floorZ, wallHeightM, classAtZ, ru, out _, columns);

        /// <summary> as above, and the factors of the nine surfaces (NaN where not converged) </summary>
        public static double CriticalFs(PitDesignParameters p, double berm, double floorZ, double wallHeightM, Func<double, int> classAtZ, double ru, out double[] perSurface, int columns = 24)
        {
            perSurface = new double[9]; int k = 0;
            var q = p.Clone();                           // all of the caller's parameters (belt grade, clearances, ramp, slice), then the ones the sizing sets
            q.FinalWall = true; q.BermWidthM = berm; q.FloorZ = floorZ;
            q.BenchCount = Math.Max(1, (int)Math.Ceiling(wallHeightM / p.BenchHeightM));
            q.VertexSpacingM = 80;                       // the sizing looks at the wall profile only: coarse ramp and belt vertices
            double R = Math.Max(1200.0, 4.0 * wallHeightM);   // large against the wall height: the wall is nearly straight
            var d = PitDesign.Create(PitFloor.Ellipse(0, 0, R, R, 64), q);
            if (!d.Valid) { for (int i = 0; i < 9; ++i) perSurface[i] = double.NaN; return double.NaN; }
            double H = q.BenchCount * q.BenchHeightM, rimZ = floorZ + H;
            double run = (q.BenchCount - 1) * d.CycleM + d.WallRunM;
            double xMid = R + 0.5 * run;
            double ZTop(double x, double y) => Math.Min(rimZ, d.DesignZ(x, y));
            double best = double.MaxValue;
            foreach (double hx in new[] { 0.75, 1.0, 1.5 })
                foreach (double hz in new[] { 0.6, 0.8, 1.0 }) {
                    double rx = hx * H, rz = hz * H, cz = floorZ - 0.1 * H + rz;
                    double SlipZ(double x, double y) { double nx = (x - xMid) / rx, ny = y / rx, r2 = nx * nx + ny * ny; return r2 >= 1.0 ? rimZ + 500.0 : cz - rz * Math.Sqrt(Math.Max(0.0, 1.0 - r2)); }
                    (double, double, double) Strength(double x, double y, double z) { var g = SlopeStability3D.LayerPropsForClass(classAtZ(z)); return (g.UnitWeightKNPerM3, g.CohesionKPa, g.FrictionDeg); }
                    double U(double x, double y, double z) { var g = SlopeStability3D.LayerPropsForClass(classAtZ(z)); return ru * g.UnitWeightKNPerM3 * Math.Max(0.0, ZTop(x, y) - z); }
                    var r = SlopeStability3D.EvaluateColumns3D(xMid - rx, -rx, xMid + rx, rx, columns, columns, ZTop, SlipZ, Math.PI, Strength, U, DesignSituation.Permanent_BS_P);
                    perSurface[k++] = r.BishopConverged && r.BishopFs > 0 ? r.BishopFs : double.NaN;
                    if (r.BishopConverged && r.BishopFs > 0 && r.BishopFs < best) best = r.BishopFs;
                }
            return best == double.MaxValue ? double.NaN : best;
        }

        /// <summary>
        /// Factor of safety of one bench face (height h, batter beta) by the planar (Culmann) failure through the toe, minimised over the plane angle:
        /// Fs = (c L + (W cos(psi) - U) tan(phi)) / (W sin(psi)), W = gamma h^2 (cot psi - cot beta) / 2, L = h / sin(psi), U = ru gamma L (h / 2)(1 - tan(psi)/tan(beta)) (the depth below the ground along the plane is triangular, mean half its maximum).
        /// The slope itself is dry above and has pore ratio ru. Non-certified.
        /// </summary>
        public static double BenchFs(double heightM, double batterDeg, double gammaKNm3, double cohesionKPa, double frictionDeg, double ru)
        {
            double beta = batterDeg * Math.PI / 180.0, phi = frictionDeg * Math.PI / 180.0, best = double.MaxValue;
            for (int i = 1; i < 400; ++i) {
                double psi = beta * i / 400.0;
                double cotP = 1.0 / Math.Tan(psi), cotB = 1.0 / Math.Tan(beta);
                double W = gammaKNm3 * heightM * heightM * 0.5 * (cotP - cotB);
                if (W <= 0) continue;
                double L = heightM / Math.Sin(psi), U = ru * gammaKNm3 * 0.5 * heightM * (1.0 - Math.Tan(psi) / Math.Tan(beta)) * L;   // depth below the ground along the plane is triangular: mean = half its maximum
                double fs = (cohesionKPa * L + Math.Max(0.0, W * Math.Cos(psi) - U) * Math.Tan(phi)) / (W * Math.Sin(psi));
                if (fs < best) best = fs;
            }
            return best == double.MaxValue ? double.PositiveInfinity : best;
        }

        /// <summary> the default bench check: the least favourable in-situ class (0 to 3 of the layer table), pore ratio 0.25 </summary>
        public static Func<double, double, double> DefaultBenchFs(PitDesignParameters p)
        {
            double h = p.BenchHeightM;
            return (toeZ, batterDeg) => {
                double m = double.PositiveInfinity;
                for (int c = 0; c <= 3; ++c) { var g = SlopeStability3D.LayerPropsForClass(c); m = Math.Min(m, BenchFs(h, batterDeg, g.UnitWeightKNPerM3, g.CohesionKPa, g.FrictionDeg, 0.25)); }
                return m;
            };
        }

        /// <summary> class of dump, reclaimed fill and other made ground in the demo's layer table (also the class above the geology column, see GeologyColumn) </summary>
        public const int DumpClass = 4;

        /// <summary> bench check for faces standing on dump or fill material: its own strength (class 4: c 6 kPa, phi 27 deg), pore ratio ru. The in-situ default does not cover it (Fs 1.249 at 26 degrees). </summary>
        public static Func<double, double, double> DumpBenchFs(PitDesignParameters p, double ru = 0.25) => BenchFsFunction(p, z => DumpClass, ru);

        /// <summary> steepest stable face angle of a dump or fill face of the given height (0.5 degree steps); the angle a spreader or a design on made ground must not exceed </summary>
        public static double DumpFaceDeg(double heightM, double ru = 0.25, double targetFs = 1.25) => StableFaceDeg(heightM, 0, z => DumpClass, ru, targetFs);

        /// <summary> the delegate for <see cref="PitDesignParameters.BenchFs"/>: layer strengths at the middle of each bench from the class lookup </summary>
        public static Func<double, double, double> BenchFsFunction(PitDesignParameters p, Func<double, int> classAtZ, double ru)
        {
            double h = p.BenchHeightM;
            return (toeZ, batterDeg) => { var g = SlopeStability3D.LayerPropsForClass(classAtZ(toeZ + 0.5 * h)); return BenchFs(h, batterDeg, g.UnitWeightKNPerM3, g.CohesionKPa, g.FrictionDeg, ru); };
        }

        /// <summary> the steepest face angle (degrees, 0.5 degree steps) at which a single face of the given height standing on toeZ holds the target factor of safety in the layers of classAtZ; 0 if none does.
        /// The hook for cut faces of any machine (the excavator batter, a twin invariant): the same planar check the pit design applies to its benches. </summary>
        public static double StableFaceDeg(double heightM, double toeZ, Func<double, int> classAtZ, double ru, double targetFs, double fromDeg = 85)
        {
            var g = SlopeStability3D.LayerPropsForClass(classAtZ(toeZ + 0.5 * heightM));
            for (double a = fromDeg; a >= 10; a -= 0.5)
                if (BenchFs(heightM, a, g.UnitWeightKNPerM3, g.CohesionKPa, g.FrictionDeg, ru) >= targetFs) return a;
            return 0;
        }

        /// <summary> the largest batter (degrees, 1 degree steps down from the given one) at which every bench of the stair holds the target; 0 if none does </summary>
        public static double MaxStableBatter(PitDesignParameters p, double floorZ, int benchCount, Func<double, int> classAtZ, double ru, double targetFs, double fromDeg = 60)
        {
            var f = BenchFsFunction(p, classAtZ, ru);
            for (double a = fromDeg; a >= 10; a -= 1)
            {
                bool ok = true;
                for (int b = 0; b < benchCount && ok; ++b) ok = f(floorZ + b * p.BenchHeightM, a) >= targetFs;
                if (ok) return a;
            }
            return 0;
        }

        /// <summary> smallest VALID berm in [ramp width, working berm] with critical Fs >= target (a berm whose design is refused, e.g. by the belt grade, has no Fs and counts as not reached); the ramp width if it already holds; NaN if even the working berm does not give a converged Fs >= target, or if a bench face of the batter is unstable (the design is refused; a batter derived dry cannot be sized wet) </summary>
        public static double MinBerm(PitDesignParameters p, double floorZ, double wallHeightM, Func<double, int> classAtZ, double targetFs, double ru, out double fsAtResult, int columns = 24)
        {
            double lo = p.RampWidthM, hi = PitDesign.WorkingBerm(p, out _, out _);
            double fHi = CriticalFs(p, hi, floorZ, wallHeightM, classAtZ, ru, columns);
            fsAtResult = fHi;
            if (!(fHi >= targetFs)) return double.NaN;
            double fLo = CriticalFs(p, lo, floorZ, wallHeightM, classAtZ, ru, columns);
            if (fLo >= targetFs) { fsAtResult = fLo; return lo; }
            for (int i = 0; i < 14; ++i) {
                double mid = 0.5 * (lo + hi), f = CriticalFs(p, mid, floorZ, wallHeightM, classAtZ, ru, columns);
                if (f >= targetFs) { hi = mid; fHi = f; } else lo = mid;
            }
            fsAtResult = fHi; return hi;
        }
    }
}

namespace LigniteDesktop
{
    /// <summary> reconstruction of the pre-mining surface of a pit as a plane fitted to the ground around it (non-certified): the reference for life-of-mine figures </summary>
    public sealed class PitOriginalSurface
    {
        public double A, B, C;                 // z = A x + B y + C
        public double Rms, TiltDeg, RimLevel;
        public int AnnulusSamples, RegionCells;
        public double HullFitShare;            // pit region cells (connected to the deepest cell, deeper than the threshold below the plane) over the hull's area in cells
        public List<(double X, double Y)> Hull;
        public double DeepestX, DeepestY;
        public string Note = "";
        public double ZAt(double x, double y) => A * x + B * y + C;

        public static PitOriginalSurface Reconstruct(Func<double, double, double> terrain, double x0, double y0, double x1, double y1, double cellM, double depthThresholdM = 30.0, double trim = 0.2)
        {
            int nx = (int)Math.Floor((x1 - x0) / cellM), ny = (int)Math.Floor((y1 - y0) / cellM);
            var z = new double[nx * ny]; double zmin = double.MaxValue; int seed = -1;
            for (int j = 0; j < ny; ++j) for (int i = 0; i < nx; ++i) {
                double v = terrain(x0 + (i + 0.5) * cellM, y0 + (j + 0.5) * cellM);
                if (double.IsNaN(v) || double.IsInfinity(v)) v = double.MaxValue;
                z[i + j * nx] = v; if (v < zmin) { zmin = v; seed = i + j * nx; }
            }
            var res = new PitOriginalSurface();
            if (seed < 0) { res.Note = "no data"; return res; }
            double sx = x0 + (seed % nx + 0.5) * cellM, sy = y0 + (seed / nx + 0.5) * cellM;
            res.DeepestX = sx; res.DeepestY = sy;
            double radius = 1500.0; bool havePlane = false;
            var region = new List<int>();
            for (int round = 0; round < 4; ++round) {
                // plane from the annulus [radius + 300, radius + 2300] around the deepest cell (trimmed least squares)
                var pts = new List<(double x, double y, double z)>();
                for (int j = 0; j < ny; ++j) for (int i = 0; i < nx; ++i) {
                    double zz = z[i + j * nx]; if (zz == double.MaxValue) continue;
                    double px = x0 + (i + 0.5) * cellM, py = y0 + (j + 0.5) * cellM, r = Math.Sqrt((px - sx) * (px - sx) + (py - sy) * (py - sy));
                    if (r >= radius + 300 && r <= radius + 2300) pts.Add((px, py, zz));
                }
                res.AnnulusSamples = pts.Count;
                { // the ring must be covered all around: 12 sectors of 30 degrees, each with samples
                  var sec = new int[12]; foreach (var p in pts) { double ang = Math.Atan2(p.y - sy, p.x - sx); sec[Math.Min(11, (int)((ang + Math.PI) / (2 * Math.PI) * 12))]++; }
                  if (sec.Count(c => c > 0) < 12) { res.AnnulusSamples = pts.Count; res.Note = "the fit ring is cut by the window edge (not all sectors sampled): the pit is too close to the window edge"; return res; } }
                if (pts.Count < 200) { res.Note = $"annulus has only {pts.Count} samples: the pit is too close to the window edge"; return res; }
                var keep = pts;
                for (int pass = 0; pass < 2; ++pass) {
                    FitPlane(keep, out double a, out double b, out double c);
                    res.A = a; res.B = b; res.C = c;
                    var resid = pts.Select(p => (p, e: p.z - (a * p.x + b * p.y + c))).OrderBy(t => t.e).ToList();
                    int cut = (int)(trim * resid.Count);
                    keep = resid.Skip(cut).Take(resid.Count - 2 * cut).Select(t => t.p).ToList();
                }
                FitPlane(keep, out double a2, out double b2, out double c2); res.A = a2; res.B = b2; res.C = c2;
                res.Rms = Math.Sqrt(keep.Sum(p => { double e = p.z - (a2 * p.x + b2 * p.y + c2); return e * e; }) / keep.Count);
                res.TiltDeg = Math.Atan(Math.Sqrt(a2 * a2 + b2 * b2)) * 180.0 / Math.PI;
                havePlane = true;
                // no pit: the deepest cell must lie more than the threshold below the plane
                if (a2 * sx + b2 * sy + c2 - zmin <= depthThresholdM) { res.Note = "no pit: the deepest cell is not more than the depth threshold below the fitted plane"; return res; }
                // the pit region: connected to the deepest cell, more than the threshold below the plane
                var inRegion = new bool[nx * ny]; var q = new Queue<int>(); q.Enqueue(seed); inRegion[seed] = true; region.Clear(); double rmax = 0;
                while (q.Count > 0) {
                    int cidx = q.Dequeue(); int i = cidx % nx, j = cidx / nx; region.Add(cidx);
                    double px = x0 + (i + 0.5) * cellM, py = y0 + (j + 0.5) * cellM; rmax = Math.Max(rmax, Math.Sqrt((px - sx) * (px - sx) + (py - sy) * (py - sy)));
                    for (int k = 0; k < 4; ++k) {
                        int ii = i + (k == 0 ? 1 : k == 1 ? -1 : 0), jj = j + (k == 2 ? 1 : k == 3 ? -1 : 0);
                        if (ii < 0 || jj < 0 || ii >= nx || jj >= ny) continue;
                        int cc = ii + jj * nx; double zz = z[cc]; if (inRegion[cc] || zz == double.MaxValue) continue;
                        double qx = x0 + (ii + 0.5) * cellM, qy = y0 + (jj + 0.5) * cellM;
                        if (a2 * qx + b2 * qy + c2 - zz > depthThresholdM) { inRegion[cc] = true; q.Enqueue(cc); }
                    }
                }
                if (region.Any(c => { int i = c % nx, j = c / nx; return i == 0 || j == 0 || i == nx - 1 || j == ny - 1; })) { res.Note = "the pit region reaches the window edge"; return res; }
                if (Math.Abs(rmax - radius) < cellM) break;
                radius = rmax;
            }
            if (!havePlane) return res;
            res.RegionCells = region.Count;
            var cells = region.Select(c => (x0 + (c % nx + 0.5) * cellM, y0 + (c / nx + 0.5) * cellM)).ToList();
            res.Hull = PitFit.HullOf(cells);
            if (res.Hull.Count < 3) { res.Note = "the pit region is too small for a hull"; return res; }
            res.RimLevel = res.ZAt(sx, sy);
            // hull fit: share of the hull's cells that are in the pit (hull cell count by the area formula)
            double area2 = 0; for (int i = 0; i < res.Hull.Count; ++i) { var u = res.Hull[i]; var v = res.Hull[(i + 1) % res.Hull.Count]; area2 += u.X * v.Y - v.X * u.Y; }
            double hullCells = 0.5 * Math.Abs(area2) / (cellM * cellM);
            res.HullFitShare = hullCells > 0 ? Math.Min(1.0, res.RegionCells / hullCells) : 0;
            return res;
        }

        static void FitPlane(List<(double x, double y, double z)> p, out double a, out double b, out double c)
        {
            double mx = p.Average(t => t.x), my = p.Average(t => t.y), mz = p.Average(t => t.z);
            double sxx = 0, sxy = 0, syy = 0, sxz = 0, syz = 0;
            foreach (var t in p) { double dx = t.x - mx, dy = t.y - my, dz = t.z - mz; sxx += dx * dx; sxy += dx * dy; syy += dy * dy; sxz += dx * dz; syz += dy * dz; }
            double det = sxx * syy - sxy * sxy;
            a = det > 1e-12 ? (sxz * syy - syz * sxy) / det : 0; b = det > 1e-12 ? (syz * sxx - sxz * sxy) / det : 0; c = mz - a * mx - b * my;
        }
    }
}
