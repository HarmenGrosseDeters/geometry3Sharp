using System;
using System.Collections.Generic;
using System.Globalization;

namespace LigniteDesktop
{
    /// <summary> One precedence-feasible, volume-capped pushback / period phase carved out of nested pit shells. </summary>
    public sealed class PushbackPhase
    {
        public int PhaseIndex { get; init; }
        public int SourceShellIndex { get; init; }
        public double RevenueFactor { get; init; }
        public int Nx { get; init; }
        public int Ny { get; init; }
        public int Nz { get; init; }
        public double X0 { get; init; }
        public double Y0 { get; init; }
        public double Z0 { get; init; }
        public double CellM { get; init; }
        public double BenchHeightM { get; init; }
        public string BaseEpochName { get; init; } = "";
        public bool[] CumulativeSelected { get; init; }
        public bool[] PhaseSelected { get; init; }
        public double[] ShellZ { get; init; }
        public double[] ExistingZ { get; init; }
        public int PhaseBlocks { get; init; }
        public int CumulativeBlocks { get; init; }
        public double PhaseCutVolumeM3 { get; init; }
        public double CumulativeCutVolumeM3 { get; init; }
        public double PhaseCoalVolumeM3 { get; init; }
        public double PhaseWasteVolumeM3 { get; init; }
        public double PhaseValue { get; init; }
        public bool ClosureFeasible { get; init; }
        public double PhaseStrippingRatio => PhaseCoalVolumeM3 > 0.0 ? PhaseWasteVolumeM3 / PhaseCoalVolumeM3 : double.PositiveInfinity;

        int TryColIndex(double x, double y)
        {
            if (!double.IsFinite(x) || !double.IsFinite(y)) return -1;
            double fx = Math.Floor((x - X0) / CellM);
            double fy = Math.Floor((y - Y0) / CellM);
            if (!double.IsFinite(fx) || !double.IsFinite(fy) || fx < 0.0 || fy < 0.0 || fx >= Nx || fy >= Ny) return -1;
            return (int)fx + (int)fy * Nx;
        }

        public double SampleShellZ(double x, double y)
        {
            int col = TryColIndex(x, y);
            return col >= 0 ? ShellZ[col] : double.NaN;
        }

        /// <summary> Wraps this cumulative phase surface as a non-circular <see cref="DesignSurface"/>. </summary>
        public DesignSurface ToDesignSurface(Func<double, double, double> existingZ = null, string name = null)
        {
            var ex = existingZ ?? ((x, y) => {
                int col = TryColIndex(x, y);
                return col >= 0 ? ExistingZ[col] : double.NaN;
            });
            return DesignSurface.FromFunction(
                SampleShellZ,
                DesignSurfaceKind.CutOnly,
                ex,
                name: name ?? string.Format(CultureInfo.InvariantCulture, "Pushback_P{0}_rf{1:F2}", PhaseIndex, RevenueFactor),
                baseEpochName: BaseEpochName,
                floorZ: Z0);
        }

        public string Summary()
            => string.Format(CultureInfo.InvariantCulture,
                "Phase {0} (shell {1}, rf={2:F2}): blocks={3} (cum={4}), cut={5:F0} m3 (cum={6:F0} m3), coal={7:F0} m3, waste={8:F0} m3, SR={9:F2}, val={10:F0}, feasible={11}",
                PhaseIndex, SourceShellIndex, RevenueFactor, PhaseBlocks, CumulativeBlocks,
                PhaseCutVolumeM3, CumulativeCutVolumeM3, PhaseCoalVolumeM3, PhaseWasteVolumeM3,
                PhaseStrippingRatio, PhaseValue, ClosureFeasible);
    }

    public sealed class PushbackScheduleResult
    {
        public IReadOnlyList<UltimatePitShellResult> Shells { get; init; }
        public IReadOnlyList<PushbackPhase> Phases { get; init; }
        public IReadOnlyList<ConeOffset> Offsets { get; init; }
        public double PeriodCutBudgetM3 { get; init; }
        public int MonotonicityClampedBlocks { get; init; }
        public bool AllPhasesFeasible { get; init; }
        /// <summary> True when scheduling stopped early because <c>maxPhases</c> was reached before all outer-shell blocks were mined. </summary>
        public bool Truncated { get; init; }
        public double TotalScheduledCutM3 { get; init; }
    }

    /// <summary>
    /// Precedence-feasible pushback / period phase scheduler bridging nested Lerchs–Grossmann ultimate pit shells
    /// (<see cref="UltimatePitShellSolver.SolveNested"/>) to volume-capped epoch slices (e.g. a 3-year cut budget).
    /// All outputs are non-certified engineering planning diagnostics built strictly from pre-dig inputs.
    /// </summary>
    public static class PushbackScheduler
    {
        public const int MaxPhasesLimit = 1000;

        /// <summary>
        /// Solves nested shells across <paramref name="revenueFactors"/> (must be strictly ascending and finite)
        /// and partitions them top-down into slope-feasible phases, each capped at <paramref name="periodCutBudgetM3"/>.
        /// Set <paramref name="maxPhases"/> to extract only the leading phase(s) (e.g. <c>1</c> for a single 3-year slice).
        /// </summary>
        public static PushbackScheduleResult Schedule(
            BlockModel3D model,
            PitSlopeRule slope,
            IReadOnlyList<double> revenueFactors,
            double periodCutBudgetM3,
            int maxConeLevels = 4,
            int maxPhases = 200)
        {
            if (model == null) throw new ArgumentNullException(nameof(model));
            if (slope == null) throw new ArgumentNullException(nameof(slope));
            if (revenueFactors == null || revenueFactors.Count == 0)
                throw new ArgumentException("At least one revenue factor is required.", nameof(revenueFactors));
            if (!double.IsFinite(periodCutBudgetM3) || !(periodCutBudgetM3 > 0.0))
                throw new ArgumentOutOfRangeException(nameof(periodCutBudgetM3));
            if (maxPhases < 1 || maxPhases > MaxPhasesLimit)
                throw new ArgumentOutOfRangeException(nameof(maxPhases), $"maxPhases must be in [1, {MaxPhasesLimit}].");

            for (int i = 0; i < revenueFactors.Count; ++i) {
                double rf = revenueFactors[i];
                if (!double.IsFinite(rf) || rf < 0.0)
                    throw new ArgumentOutOfRangeException(nameof(revenueFactors), $"Invalid revenue factor {rf} at index {i}.");
                if (i > 0 && !(rf > revenueFactors[i - 1]))
                    throw new ArgumentException("Revenue factors must be strictly ascending.", nameof(revenueFactors));
            }

            var shells = UltimatePitShellSolver.SolveNested(model, slope, revenueFactors, maxConeLevels);
            var offsets = shells[0].Offsets;
            return ScheduleFromShells(model, shells, offsets, periodCutBudgetM3, maxPhases);
        }

        /// <summary>
        /// Schedules precedence-feasible volume-capped phases from precomputed nested shells.
        /// </summary>
        public static PushbackScheduleResult ScheduleFromShells(
            BlockModel3D model,
            IReadOnlyList<UltimatePitShellResult> shells,
            IReadOnlyList<ConeOffset> offsets,
            double periodCutBudgetM3,
            int maxPhases = 200)
        {
            if (model == null) throw new ArgumentNullException(nameof(model));
            if (shells == null || shells.Count == 0) throw new ArgumentException("At least one shell is required.", nameof(shells));
            if (offsets == null || offsets.Count == 0) throw new ArgumentException("Cone offsets are required.", nameof(offsets));
            if (!double.IsFinite(periodCutBudgetM3) || !(periodCutBudgetM3 > 0.0))
                throw new ArgumentOutOfRangeException(nameof(periodCutBudgetM3));
            if (maxPhases < 1 || maxPhases > MaxPhasesLimit)
                throw new ArgumentOutOfRangeException(nameof(maxPhases));

            int nx = model.Nx, ny = model.Ny, nz = model.Nz;
            int total = checked(nx * ny * nz);
            double area = model.CellM * model.CellM;
            double blockVol = area * model.BenchHeightM;
            if (periodCutBudgetM3 < blockVol * 1e-6)
                throw new ArgumentOutOfRangeException(nameof(periodCutBudgetM3), "Budget is tiny relative to block volume.");

            // Enforce monotonic shell nesting (handles rare integer rounding tie-breaks honestly and counts them).
            var nestedMasks = new bool[shells.Count][];
            int clamped = 0;
            for (int s = 0; s < shells.Count; ++s) {
                var sh = shells[s];
                if (sh == null || !sh.SolverSelfCheckPassed)
                    throw new InvalidOperationException($"Shell {s} failed solver self-check.");
                if (sh.Nx != nx || sh.Ny != ny || sh.Nz != nz || sh.Selected.Length != total)
                    throw new ArgumentException($"Shell {s} dimensions do not match BlockModel3D.");
                var mask = (bool[])sh.Selected.Clone();
                if (s > 0) {
                    var prev = nestedMasks[s - 1];
                    for (int i = 0; i < total; ++i) {
                        if (prev[i] && !mask[i]) { mask[i] = true; clamped++; }
                    }
                }
                nestedMasks[s] = mask;
            }

            // Precompute active block volumes and economic values across the model.
            var mined = new bool[total];
            var blkCut = new double[total];
            var blkCoal = new double[total];
            var blkWaste = new double[total];
            var blkVal = new double[total];
            var active = new bool[total];

            for (int iz = 0; iz < nz; ++iz) {
                double bz0 = model.Z0 + iz * model.BenchHeightM;
                double bz1 = bz0 + model.BenchHeightM;
                for (int iy = 0; iy < ny; ++iy) {
                    for (int ix = 0; ix < nx; ++ix) {
                        int col = ix + iy * nx;
                        int idx = ix + nx * (iy + ny * iz);
                        double ex = model.ExistingZ[col];
                        if (!double.IsFinite(ex) || ex <= bz0) continue;
                        if (model.ForbiddenColumn != null && model.ForbiddenColumn[col]) continue;
                        active[idx] = true;
                        double top = Math.Min(ex, bz1);
                        blkCut[idx] = (top - bz0) * area;
                        double c = model.CoalM3 != null ? model.CoalM3[idx] : 0.0;
                        double w = model.WasteM3 != null ? model.WasteM3[idx] : 0.0;
                        blkCoal[idx] = double.IsFinite(c) ? c : 0.0;
                        blkWaste[idx] = double.IsFinite(w) ? w : 0.0;
                        double v = model.ValueAt(idx, shells[shells.Count - 1].RevenueFactor);
                        blkVal[idx] = double.IsFinite(v) ? v : 0.0;
                    }
                }
            }

            // Build upward prerequisite count (inDeg) and reverse downward dependents inside each shell as we progress.
            var phases = new List<PushbackPhase>();
            int cumBlocks = 0;
            double cumCut = 0.0;
            bool allFeasible = true;

            // Current shell membership priority: deterministic top-down bench (iz desc), then value/m3 desc, then (iy, ix).
            int CompareBlocks(int a, int b)
            {
                int az = a / (nx * ny), bz = b / (nx * ny);
                if (az != bz) return bz.CompareTo(az); // higher bench first (top-down)
                double da = blkCut[a] > 0.0 ? blkVal[a] / blkCut[a] : 0.0;
                double db = blkCut[b] > 0.0 ? blkVal[b] / blkCut[b] : 0.0;
                int vc = db.CompareTo(da);
                if (vc != 0) return vc;
                return a.CompareTo(b);
            }

            for (int s = 0; s < shells.Count && phases.Count < maxPhases; ++s) {
                var mask = nestedMasks[s];
                var inShell = new bool[total];
                int remaining = 0;
                for (int i = 0; i < total; ++i) {
                    if (mask[i] && active[i] && !mined[i]) {
                        inShell[i] = true;
                        remaining++;
                    }
                }
                if (remaining == 0) continue;

                // Track upward unmined active predecessors inside inShell (air cells pass through transitively).
                var inDeg = new int[total];
                var revAdj = new List<int>[total];
                var qPass = new Queue<int>();
                var readySet = new SortedSet<int>(Comparer<int>.Create(CompareBlocks));

                // Compute exact direct active prerequisites for every block in inShell.
                // Note: UltimatePitShellResult guarantees closure over active + air pass-through cells, so
                // expanding through non-active cells finds all active blocking ancestors cleanly.
                for (int i = 0; i < total; ++i) {
                    if (!inShell[i]) continue;
                    var seen = new HashSet<int>();
                    qPass.Clear();
                    qPass.Enqueue(i);
                    while (qPass.Count > 0) {
                        int u = qPass.Dequeue();
                        int ix = u % nx, tmp = u / nx, iy = tmp % ny, iz = tmp / ny;
                        for (int k = 0; k < offsets.Count; ++k) {
                            var o = offsets[k];
                            int qx = ix + o.Dx, qy = iy + o.Dy, qz = iz + o.Dk;
                            if (qx < 0 || qx >= nx || qy < 0 || qy >= ny || qz < 0 || qz >= nz) continue;
                            int v = qx + nx * (qy + ny * qz);
                            if (mined[v] || !seen.Add(v)) continue;
                            if (inShell[v]) {
                                inDeg[i]++;
                                (revAdj[v] ??= new List<int>()).Add(i);
                            } else if (!active[v]) {
                                qPass.Enqueue(v); // pass through open air to reach higher bench active blocks
                            }
                        }
                    }
                    if (inDeg[i] == 0) readySet.Add(i);
                }

                while (remaining > 0 && phases.Count < maxPhases) {
                    var phaseMask = new bool[total];
                    int phaseBlocks = 0;
                    double phaseCut = 0.0, phaseCoal = 0.0, phaseWaste = 0.0, phaseVal = 0.0;
                    bool progressed = false;

                    // Pick highest-priority ready blocks that fit inside periodCutBudgetM3.
                    // Defer blocks that exceed the remaining budget so a single large bench block doesn't stall smaller blocks.
                    double budgetTol = periodCutBudgetM3 * 1e-9;
                    var skipped = new List<int>();
                    while (readySet.Count > 0) {
                        int u = readySet.Min;
                        readySet.Remove(u);
                        double cutU = blkCut[u];
                        if (phaseCut + cutU > periodCutBudgetM3 + budgetTol && phaseBlocks > 0) {
                            skipped.Add(u);
                            continue;
                        }
                        mined[u] = true;
                        inShell[u] = false;
                        phaseMask[u] = true;
                        phaseBlocks++;
                        phaseCut += cutU;
                        phaseCoal += blkCoal[u];
                        phaseWaste += blkWaste[u];
                        phaseVal += model.ValueAt(u, shells[s].RevenueFactor);
                        remaining--;
                        progressed = true;

                        var deps = revAdj[u];
                        if (deps != null) {
                            for (int d = 0; d < deps.Count; ++d) {
                                int w = deps[d];
                                if (!inShell[w]) continue;
                                if (--inDeg[w] == 0) readySet.Add(w);
                            }
                        }
                        if (phaseCut >= periodCutBudgetM3 - budgetTol) break;
                    }
                    for (int i = 0; i < skipped.Count; ++i) readySet.Add(skipped[i]);

                    if (!progressed)
                        throw new InvalidOperationException($"Pushback scheduler stalled on shell {s} with {remaining} blocks remaining (precedence cycle or non-closed input shell).");

                    cumBlocks += phaseBlocks;
                    cumCut += phaseCut;

                    // Build cumulative surface elevation (lowering columns to bottom of deepest mined block).
                    var cumMask = (bool[])mined.Clone();
                    var shellZ = new double[nx * ny];
                    for (int iy = 0; iy < ny; ++iy) {
                        for (int ix = 0; ix < nx; ++ix) {
                            int col = ix + iy * nx;
                            double z = model.ExistingZ[col];
                            for (int iz = nz - 1; iz >= 0; --iz) {
                                if (!cumMask[ix + nx * (iy + ny * iz)]) continue;
                                double bz0 = model.Z0 + iz * model.BenchHeightM;
                                if (bz0 < z) z = bz0;
                            }
                            shellZ[col] = z;
                        }
                    }

                    // Verify transitive closure feasibility across active blocks (air cells pass through).
                    bool feas = CheckActiveClosure(nx, ny, nz, cumMask, active, offsets);
                    if (!feas) allFeasible = false;

                    phases.Add(new PushbackPhase {
                        PhaseIndex = phases.Count,
                        SourceShellIndex = s,
                        RevenueFactor = shells[s].RevenueFactor,
                        Nx = nx, Ny = ny, Nz = nz,
                        X0 = model.X0, Y0 = model.Y0, Z0 = model.Z0,
                        CellM = model.CellM, BenchHeightM = model.BenchHeightM,
                        BaseEpochName = model.BaseEpochName,
                        CumulativeSelected = cumMask,
                        PhaseSelected = phaseMask,
                        ShellZ = shellZ,
                        ExistingZ = (double[])model.ExistingZ.Clone(),
                        PhaseBlocks = phaseBlocks,
                        CumulativeBlocks = cumBlocks,
                        PhaseCutVolumeM3 = phaseCut,
                        CumulativeCutVolumeM3 = cumCut,
                        PhaseCoalVolumeM3 = phaseCoal,
                        PhaseWasteVolumeM3 = phaseWaste,
                        PhaseValue = phaseVal,
                        ClosureFeasible = feas
                    });
                }
            }

            var finalMask = nestedMasks[shells.Count - 1];
            bool truncated = false;
            for (int i = 0; i < total; ++i) {
                if (finalMask[i] && active[i] && !mined[i]) { truncated = true; break; }
            }

            return new PushbackScheduleResult {
                Shells = shells,
                Phases = phases,
                Offsets = offsets,
                PeriodCutBudgetM3 = periodCutBudgetM3,
                MonotonicityClampedBlocks = clamped,
                AllPhasesFeasible = allFeasible,
                Truncated = truncated,
                TotalScheduledCutM3 = cumCut
            };
        }

        static bool CheckActiveClosure(int nx, int ny, int nz, bool[] mined, bool[] active, IReadOnlyList<ConeOffset> offsets)
        {
            int total = nx * ny * nz;
            var q = new Queue<int>();
            var seen = new HashSet<int>();
            for (int i = 0; i < total; ++i) {
                if (!mined[i]) continue;
                seen.Clear();
                q.Clear();
                q.Enqueue(i);
                while (q.Count > 0) {
                    int u = q.Dequeue();
                    int ix = u % nx, tmp = u / nx, iy = tmp % ny, iz = tmp / ny;
                    for (int k = 0; k < offsets.Count; ++k) {
                        var o = offsets[k];
                        int qx = ix + o.Dx, qy = iy + o.Dy, qz = iz + o.Dk;
                        if (qx < 0 || qx >= nx || qy < 0 || qy >= ny || qz < 0 || qz >= nz) continue;
                        int v = qx + nx * (qy + ny * qz);
                        if (mined[v] || !seen.Add(v)) continue;
                        if (active[v]) return false;
                        q.Enqueue(v);
                    }
                }
            }
            return true;
        }
    }
}
