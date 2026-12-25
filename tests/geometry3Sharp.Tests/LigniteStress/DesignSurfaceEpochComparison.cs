using System;
using System.Collections.Generic;
using System.Globalization;
using System.Text;
using System.Text.RegularExpressions;
using LigniteDesktop;

namespace geometry3Sharp.Tests
{
    /// <summary> Quantile and RMS summary of signed height differences (<c>a - b</c>) over valid cells. </summary>
    public sealed class DzSummary
    {
        public int Count;
        public double P05M, P50M, P95M, MeanM, RmsM, MaxAbsM, WithinNoiseBandShare;
        public override string ToString()
            => string.Format(CultureInfo.InvariantCulture,
                "n={0} p05={1:F2} p50={2:F2} p95={3:F2} mean={4:F2} rms={5:F2} max|dz|={6:F2} m (within noise band: {7:F1}%)",
                Count, P05M, P50M, P95M, MeanM, RmsM, MaxAbsM, WithinNoiseBandShare * 100.0);

        /// <summary> Linearly interpolated quantile on a sorted non-empty list (strictly monotonic and symmetric). </summary>
        public static double Quantile(IReadOnlyList<double> sorted, double q)
        {
            if (sorted == null || sorted.Count == 0) return double.NaN;
            double pos = Math.Clamp(q, 0.0, 1.0) * (sorted.Count - 1);
            int lo = (int)Math.Floor(pos);
            int hi = Math.Min(sorted.Count - 1, lo + 1);
            double f = pos - lo;
            return sorted[lo] * (1.0 - f) + sorted[hi] * f;
        }

        public static DzSummary FromGrid(CutFillGrid grid, double noiseBandM)
        {
            if (grid == null) throw new ArgumentNullException(nameof(grid));
            if (!double.IsFinite(noiseBandM) || noiseBandM < 0.0) throw new ArgumentOutOfRangeException(nameof(noiseBandM));

            var vals = new List<double>();
            double sum = 0.0, maxAbs = 0.0;
            int within = 0;
            for (int i = 0; i < grid.DeltaZ.Length; ++i) {
                double d = grid.DeltaZ[i];
                if (!double.IsFinite(d)) continue;
                vals.Add(d);
                sum += d;
                double a = Math.Abs(d);
                if (a > maxAbs) maxAbs = a;
                if (a <= noiseBandM) within++;
            }
            if (vals.Count == 0) return new DzSummary();
            // Scale-safe RMS to avoid overflow on extreme finite inputs
            double sumSqScaled = 0.0;
            if (maxAbs > 0.0) {
                for (int i = 0; i < vals.Count; ++i) {
                    double s = vals[i] / maxAbs;
                    sumSqScaled += s * s;
                }
            }
            vals.Sort();
            int n = vals.Count;
            return new DzSummary {
                Count = n,
                P05M = Quantile(vals, 0.05),
                P50M = Quantile(vals, 0.50),
                P95M = Quantile(vals, 0.95),
                MeanM = sum / n,
                RmsM = maxAbs > 0.0 ? maxAbs * Math.Sqrt(sumSqScaled / n) : 0.0,
                MaxAbsM = maxAbs,
                WithinNoiseBandShare = (double)within / n
            };
        }
    }

    /// <summary>
    /// Non-circular 3-way error decomposition comparing a rule-based <see cref="DesignSurface"/> (<c>D</c>),
    /// simulated terrain (<c>S</c>), starting terrain (<c>E0</c>), and held-out check epoch (<c>E2</c>, e.g. 2025).
    /// All six grids share one exact finite mask (<c>finite(E0) &amp;&amp; finite(D) &amp;&amp; finite(S) &amp;&amp; finite(E2)</c>),
    /// sampled once per cell. Applies the owner's pivot rule (<c>IoU &lt; PivotIoUThreshold</c> or no RMS improvement over <c>E0</c>).
    /// All outputs are NON-CERTIFIED diagnostics.
    /// </summary>
    public sealed class EpochThreeWayReport
    {
        public double CellM { get; init; }
        public double NoiseBandM { get; init; }
        public double PivotIoUThreshold { get; init; }
        /// <summary> True when declared provenance of the design surface contains no future-epoch reference (declared metadata, not a runtime proof). </summary>
        public bool NonCircular { get; init; }
        public string DesignEpochName { get; init; } = "";
        public int MissingE0Cells { get; init; }
        public int MissingDesignCells { get; init; }
        public int MissingSimCells { get; init; }
        public int MissingE2Cells { get; init; }

        public CutFillGrid BaselineE0VsE2 { get; init; }
        public CutFillGrid DesignCutE0VsD { get; init; }
        public CutFillGrid DesignVsE2 { get; init; }
        public CutFillGrid SimVsDesign { get; init; }
        public CutFillGrid SimCutE0VsS { get; init; }
        public CutFillGrid SimVsE2 { get; init; }

        public DzSummary BaselineDz { get; init; }
        public DzSummary DesignVsE2Dz { get; init; }
        public DzSummary SimVsDesignDz { get; init; }
        public DzSummary SimVsE2Dz { get; init; }

        /// <summary> Volumetric cut IoU between predicted cut (<c>E0 - D</c>) and actual cut (<c>E0 - E2</c>) using <see cref="NoiseBandM"/> threshold. NaN when no valid cells exist. </summary>
        public double DesignCutIoU { get; init; }
        /// <summary> Raw volumetric cut IoU with threshold 0 m. NaN when no valid cells exist. </summary>
        public double DesignCutIoURaw { get; init; }
        /// <summary> Volumetric cut IoU between simulated cut (<c>E0 - S</c>) and actual cut (<c>E0 - E2</c>). NaN when no valid cells exist. </summary>
        public double SimCutIoU { get; init; }

        /// <summary> Relative RMS change of <c>D vs E2</c> compared to do-nothing <c>E0 vs E2</c> (positive = better than doing nothing). </summary>
        public double DesignRmsImprovementOverE0 { get; init; }
        /// <summary> Relative RMS change of <c>S vs E2</c> compared to do-nothing <c>E0 vs E2</c>. </summary>
        public double SimRmsImprovementOverE0 { get; init; }

        public bool TriggerPivotToPitShell { get; init; }
        public string Verdict { get; init; } = "";
        public string Reason { get; init; } = "";

        public string Summary()
        {
            var ci = CultureInfo.InvariantCulture;
            var sb = new StringBuilder();
            sb.AppendLine(string.Format(ci, "Phase 2 three-way comparison (cell {0:F1} m, noise band +-{1:F2} m, pivot IoU < {2:F2}, base={3}, declaredNonCircular={4}):",
                CellM, NoiseBandM, PivotIoUThreshold, DesignEpochName, NonCircular));
            sb.AppendLine("  E0 vs E2 (do-nothing): " + BaselineDz + string.Format(ci, " | cut {0:F0} m3, fill {1:F0} m3", BaselineE0VsE2.CutM3, BaselineE0VsE2.FillM3));
            sb.AppendLine("  D  vs E2 (design gap): " + DesignVsE2Dz + string.Format(ci, " | predCut {0:F0} m3, IoU {1:F3} (raw {2:F3}), RMS gain vs E0 {3:F1}%",
                DesignCutE0VsD.CutM3, DesignCutIoU, DesignCutIoURaw, DesignRmsImprovementOverE0 * 100.0));
            sb.AppendLine("  S  vs D  (exec gap):   " + SimVsDesignDz + string.Format(ci, " | under {0:F0} m3, over {1:F0} m3", SimVsDesign.CutM3, SimVsDesign.FillM3));
            sb.AppendLine("  S  vs E2 (net error):  " + SimVsE2Dz + string.Format(ci, " | simCut {0:F0} m3, IoU {1:F3}, RMS gain vs E0 {2:F1}%",
                SimCutE0VsS.CutM3, SimCutIoU, SimRmsImprovementOverE0 * 100.0));
            sb.Append(string.Format(ci, "  Verdict: {0} (pivot={1}) — {2}", Verdict, TriggerPivotToPitShell, Reason));
            return sb.ToString();
        }
    }

    public static class DesignSurfaceEpochComparison
    {
        /// <summary> Published survey noise band (95 % half-width, m) for Hambach E2 - E0 (docs/internal/design/LIGNITE_STRESS_TEST.md §4). </summary>
        public const double HambachNoiseBandM = 0.7;

        /// <summary> Owner-approved Phase 2 pivot threshold (docs/internal/design/LIGNITE_DESIGN_SURFACE.md §4). </summary>
        public const double DefaultPivotIoUThreshold = 0.3;

        /// <summary> Maximum cell count permitted in <see cref="Compare"/>. </summary>
        public const long MaxCells = 25_000_000L;

        // Word-bounded e1/e2/e3 (allows benign names like "phase2", "zone2", "stage3"), standalone 2023-2025 years, and bdom/ndom sensors.
        static readonly Regex ForbiddenEpochPattern = new Regex(
            @"(?<![a-z0-9])e[123](?![a-z0-9])|(?<!\d)(?:2023|2024|2025)(?!\d)|bdom|ndom",
            RegexOptions.IgnoreCase | RegexOptions.Compiled);

        /// <summary>
        /// Runs the non-circular 3-way comparison over [x0, y0]..[x1, y1].
        /// Each surface is sampled once per cell and masked to the single shared finite domain of <c>(E0, D, S, E2)</c>.
        /// Throws <see cref="InvalidOperationException"/> if <paramref name="design"/> has null provenance, declares
        /// <c>UsesFutureEpoch = true</c>, or names a held-out/future epoch token.
        /// </summary>
        public static EpochThreeWayReport Compare(
            Func<double, double, double> e0,
            DesignSurface design,
            Func<double, double, double> simulated,
            Func<double, double, double> e2,
            double x0, double y0, double x1, double y1,
            double cellM,
            double noiseBandM = HambachNoiseBandM,
            double pivotIoUThreshold = DefaultPivotIoUThreshold)
        {
            if (e0 == null) throw new ArgumentNullException(nameof(e0));
            if (design == null) throw new ArgumentNullException(nameof(design));
            if (simulated == null) throw new ArgumentNullException(nameof(simulated));
            if (e2 == null) throw new ArgumentNullException(nameof(e2));
            if (!double.IsFinite(cellM) || !(cellM > 0.0)) throw new ArgumentOutOfRangeException(nameof(cellM));
            if (!double.IsFinite(x0) || !double.IsFinite(y0) || !double.IsFinite(x1) || !double.IsFinite(y1) || !(x1 > x0) || !(y1 > y0))
                throw new ArgumentException("comparison window must be finite and have positive extent");
            if (!double.IsFinite(noiseBandM) || noiseBandM < 0.0) throw new ArgumentOutOfRangeException(nameof(noiseBandM));
            if (!double.IsFinite(pivotIoUThreshold) || pivotIoUThreshold < 0.0 || pivotIoUThreshold > 1.0)
                throw new ArgumentOutOfRangeException(nameof(pivotIoUThreshold));

            if (design.Provenance == null)
                throw new InvalidOperationException($"Circular validation refused: design surface '{design.Name}' has null provenance.");
            string baseEpoch = design.Provenance.BaseEpochName ?? "";
            bool badEpoch = ForbiddenEpochPattern.IsMatch(baseEpoch);
            if (design.Provenance.UsesFutureEpoch || badEpoch)
                throw new InvalidOperationException($"Circular validation refused: design surface '{design.Name}' declares base epoch '{baseEpoch}' / UsesFutureEpoch={design.Provenance.UsesFutureEpoch}.");

            // Sample every surface once into shared arrays and build one common finite mask
            long nxL = Math.Max(1L, (long)Math.Floor((x1 - x0) / cellM));
            long nyL = Math.Max(1L, (long)Math.Floor((y1 - y0) / cellM));
            if (nxL > MaxCells || nyL > MaxCells || nxL > MaxCells / nyL)
                throw new ArgumentOutOfRangeException(nameof(cellM), $"grid cell count ({nxL} x {nyL}) exceeds MaxCells ({MaxCells})");
            int nx = (int)nxL, ny = (int)nyL;
            int total = checked(nx * ny);

            var aE0 = new double[total];
            var aD = new double[total];
            var aS = new double[total];
            var aE2 = new double[total];
            int missE0 = 0, missD = 0, missS = 0, missE2 = 0;

            for (int iy = 0; iy < ny; ++iy) {
                double y = y0 + (iy + 0.5) * cellM;
                for (int ix = 0; ix < nx; ++ix) {
                    double x = x0 + (ix + 0.5) * cellM;
                    int idx = ix + iy * nx;
                    double vE0 = e0(x, y), vD = design.TargetZ(x, y), vS = simulated(x, y), vE2 = e2(x, y);
                    bool fE0 = double.IsFinite(vE0), fD = double.IsFinite(vD), fS = double.IsFinite(vS), fE2 = double.IsFinite(vE2);
                    if (!fE0) missE0++;
                    if (!fD) missD++;
                    if (!fS) missS++;
                    if (!fE2) missE2++;
                    if (fE0 && fD && fS && fE2) {
                        aE0[idx] = vE0; aD[idx] = vD; aS[idx] = vS; aE2[idx] = vE2;
                    } else {
                        aE0[idx] = aD[idx] = aS[idx] = aE2[idx] = double.NaN;
                    }
                }
            }

            Func<double, double, double> Sample(double[] arr) => (x, y) => {
                int ix = (int)Math.Floor((x - x0) / cellM);
                int iy = (int)Math.Floor((y - y0) / cellM);
                if (ix < 0 || ix >= nx || iy < 0 || iy >= ny) return double.NaN;
                return arr[ix + iy * nx];
            };
            var fE0Fn = Sample(aE0);
            var fDFn = Sample(aD);
            var fSFn = Sample(aS);
            var fE2Fn = Sample(aE2);

            var gE0E2 = CutFillGrid.Compute(fE0Fn, fE2Fn, x0, y0, x1, y1, cellM, noiseBandM);
            var gE0D = CutFillGrid.Compute(fE0Fn, fDFn, x0, y0, x1, y1, cellM, noiseBandM);
            var gDE2 = CutFillGrid.Compute(fDFn, fE2Fn, x0, y0, x1, y1, cellM, noiseBandM);
            var gSD = CutFillGrid.Compute(fSFn, fDFn, x0, y0, x1, y1, cellM, noiseBandM);
            var gE0S = CutFillGrid.Compute(fE0Fn, fSFn, x0, y0, x1, y1, cellM, noiseBandM);
            var gSE2 = CutFillGrid.Compute(fSFn, fE2Fn, x0, y0, x1, y1, cellM, noiseBandM);

            var dzBase = DzSummary.FromGrid(gE0E2, noiseBandM);
            var dzDE2 = DzSummary.FromGrid(gDE2, noiseBandM);
            var dzSD = DzSummary.FromGrid(gSD, noiseBandM);
            var dzSE2 = DzSummary.FromGrid(gSE2, noiseBandM);

            double iou, iouRaw, simIou, dGain, sGain;
            bool pivot;
            string verdict, reason;

            if (dzBase.Count == 0) {
                iou = iouRaw = simIou = dGain = sGain = double.NaN;
                pivot = false;
                verdict = "NO_VALID_DATA";
                reason = string.Format(CultureInfo.InvariantCulture,
                    "no cells finite across all four surfaces (missing: E0={0}, D={1}, S={2}, E2={3})",
                    missE0, missD, missS, missE2);
            } else {
                iou = CutFillGrid.CutVolumeIoU(gE0D, gE0E2, thresholdM: noiseBandM);
                iouRaw = CutFillGrid.CutVolumeIoU(gE0D, gE0E2, thresholdM: 0.0);
                simIou = CutFillGrid.CutVolumeIoU(gE0S, gE0E2, thresholdM: noiseBandM);

                dGain = dzBase.RmsM > 0.0 && double.IsFinite(dzBase.RmsM) && double.IsFinite(dzDE2.RmsM)
                    ? 1.0 - dzDE2.RmsM / dzBase.RmsM
                    : double.NaN;
                sGain = dzBase.RmsM > 0.0 && double.IsFinite(dzBase.RmsM) && double.IsFinite(dzSE2.RmsM)
                    ? 1.0 - dzSE2.RmsM / dzBase.RmsM
                    : double.NaN;

                // Fail closed on NaN comparisons
                bool lowIoU = !(iou >= pivotIoUThreshold);
                bool noImprovement = !(dzDE2.RmsM < dzBase.RmsM);
                pivot = lowIoU || noImprovement;

                if (pivot) {
                    verdict = "PIVOT_TO_PIT_SHELL";
                    reason = lowIoU && noImprovement
                        ? string.Format(CultureInfo.InvariantCulture, "design cut IoU {0:F3} < {1:F2} and D vs E2 RMS {2:F2} m >= E0 vs E2 RMS {3:F2} m", iou, pivotIoUThreshold, dzDE2.RmsM, dzBase.RmsM)
                        : lowIoU
                            ? string.Format(CultureInfo.InvariantCulture, "design cut IoU {0:F3} < {1:F2}", iou, pivotIoUThreshold)
                            : string.Format(CultureInfo.InvariantCulture, "D vs E2 RMS {0:F2} m does not improve over E0 vs E2 RMS {1:F2} m", dzDE2.RmsM, dzBase.RmsM);
                } else if (dzSD.RmsM > dzDE2.RmsM || !(dzSE2.RmsM < dzBase.RmsM)) {
                    verdict = "EXECUTION_LIMITED";
                    reason = string.Format(CultureInfo.InvariantCulture, "design passes (IoU {0:F3}, RMS gain {1:F1}%), but execution gap RMS {2:F2} m / net S vs E2 RMS {3:F2} m lags", iou, dGain * 100.0, dzSD.RmsM, dzSE2.RmsM);
                } else {
                    verdict = "RULE_DESIGN_VIABLE";
                    reason = string.Format(CultureInfo.InvariantCulture, "design passes (IoU {0:F3} >= {1:F2}, RMS gain {2:F1}%) and S improves over E0 (net RMS gain {3:F1}%)", iou, pivotIoUThreshold, dGain * 100.0, sGain * 100.0);
                }
            }

            return new EpochThreeWayReport {
                CellM = cellM,
                NoiseBandM = noiseBandM,
                PivotIoUThreshold = pivotIoUThreshold,
                NonCircular = true,
                DesignEpochName = baseEpoch,
                MissingE0Cells = missE0,
                MissingDesignCells = missD,
                MissingSimCells = missS,
                MissingE2Cells = missE2,
                BaselineE0VsE2 = gE0E2,
                DesignCutE0VsD = gE0D,
                DesignVsE2 = gDE2,
                SimVsDesign = gSD,
                SimCutE0VsS = gE0S,
                SimVsE2 = gSE2,
                BaselineDz = dzBase,
                DesignVsE2Dz = dzDE2,
                SimVsDesignDz = dzSD,
                SimVsE2Dz = dzSE2,
                DesignCutIoU = iou,
                DesignCutIoURaw = iouRaw,
                SimCutIoU = simIou,
                DesignRmsImprovementOverE0 = dGain,
                SimRmsImprovementOverE0 = sGain,
                TriggerPivotToPitShell = pivot,
                Verdict = verdict,
                Reason = reason
            };
        }
    }
}
