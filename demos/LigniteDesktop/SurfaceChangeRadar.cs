using System;
using System.Collections.Generic;
using System.Globalization;

namespace LigniteDesktop
{
    /// <summary> Per-cell classification emitted by <see cref="SurfaceChangeRadar"/>. </summary>
    public enum RadarChangeClass : byte
    {
        /// <summary> Excluded due to non-finite epoch/mask data, vegetation/building mask, or explicit caller mask. </summary>
        Masked = 0,
        /// <summary> Within the change threshold (<c>|DeltaZ| &lt;= ThresholdM</c>). </summary>
        Stable = 1,
        /// <summary> Surface lowered beyond the threshold (<c>DeltaZ &lt; -ThresholdM</c>). </summary>
        Cut = 2,
        /// <summary> Surface raised beyond the threshold (<c>DeltaZ &gt; +ThresholdM</c>). </summary>
        Fill = 3
    }

    /// <summary> Pre-registered verdict of vegetation/building masking on known-stable ground (#3133). </summary>
    public enum RadarMaskVerdict
    {
        NotEvaluated = 0,
        Pass = 1,
        Partial = 2,
        Miss = 3
    }

    /// <summary> Exact sorted-sample robust statistics (no approximation, deterministic). </summary>
    public sealed class RadarRobustStats
    {
        public int Count { get; init; }
        public double Min { get; init; }
        public double Max { get; init; }
        public double P5 { get; init; }
        public double Median { get; init; }
        public double P95 { get; init; }
        /// <summary> Scaled median absolute deviation: <c>1.4826 * median(|x - median|)</c>. </summary>
        public double MadSigma { get; init; }
        /// <summary> 95th percentile of <c>|x|</c>. </summary>
        public double P95Abs { get; init; }
        public double NoiseBandM { get; init; }
        public double ShareWithinNoiseBand { get; init; }

        public string Summary()
            => Count == 0
                ? "n=0"
                : string.Format(CultureInfo.InvariantCulture,
                    "n={0}, med={1:F3} m, MADs={2:F3} m, p5={3:F3} m, p95={4:F3} m, p95|dz|={5:F3} m, within±{6:F2}={7:F1}%",
                    Count, Median, MadSigma, P5, P95, P95Abs, NoiseBandM, ShareWithinNoiseBand * 100.0);

        public static RadarRobustStats Compute(IReadOnlyList<double> finiteValues, double noiseBandM = 0.7)
        {
            if (finiteValues == null) throw new ArgumentNullException(nameof(finiteValues));
            if (!double.IsFinite(noiseBandM) || noiseBandM < 0.0)
                throw new ArgumentOutOfRangeException(nameof(noiseBandM));
            int n = finiteValues.Count;
            if (n == 0) {
                return new RadarRobustStats {
                    Count = 0,
                    Min = double.NaN, Max = double.NaN,
                    P5 = double.NaN, Median = double.NaN, P95 = double.NaN,
                    MadSigma = double.NaN, P95Abs = double.NaN,
                    NoiseBandM = noiseBandM, ShareWithinNoiseBand = double.NaN
                };
            }

            var sorted = new double[n];
            var absSorted = new double[n];
            int within = 0;
            for (int i = 0; i < n; ++i) {
                double v = finiteValues[i];
                if (!double.IsFinite(v))
                    throw new ArgumentException($"Non-finite value at index {i}.", nameof(finiteValues));
                sorted[i] = v;
                double av = Math.Abs(v);
                absSorted[i] = av;
                if (av <= noiseBandM) within++;
            }
            Array.Sort(sorted);
            Array.Sort(absSorted);

            double med = QuantileSorted(sorted, 0.50);
            var dev = new double[n];
            for (int i = 0; i < n; ++i) {
                double d = Math.Abs(sorted[i] - med);
                if (!double.IsFinite(d))
                    throw new OverflowException($"MAD deviation overflowed double at index {i}.");
                dev[i] = d;
            }
            Array.Sort(dev);
            double mad = QuantileSorted(dev, 0.50) * 1.4826;
            if (!double.IsFinite(mad))
                throw new OverflowException("MadSigma overflowed double.");

            return new RadarRobustStats {
                Count = n,
                Min = sorted[0],
                Max = sorted[n - 1],
                P5 = QuantileSorted(sorted, 0.05),
                Median = med,
                P95 = QuantileSorted(sorted, 0.95),
                MadSigma = mad,
                P95Abs = QuantileSorted(absSorted, 0.95),
                NoiseBandM = noiseBandM,
                ShareWithinNoiseBand = (double)within / n
            };
        }

        static double QuantileSorted(double[] s, double p)
        {
            int n = s.Length;
            if (n == 1) return s[0];
            double pos = p * (n - 1);
            int lo = (int)Math.Floor(pos);
            int hi = Math.Min(n - 1, lo + 1);
            double t = pos - lo;
            if (lo == hi || s[lo] == s[hi]) return s[lo];
            return (1.0 - t) * s[lo] + t * s[hi];
        }
    }

    /// <summary> Configuration for <see cref="SurfaceChangeRadar.Compare"/>. </summary>
    public sealed class SurfaceChangeRadarOptions
    {
        public string EpochAName { get; init; } = "EpochA";
        public string EpochBName { get; init; } = "EpochB";
        public string MaskName { get; init; } = "none";
        /// <summary>
        /// Threshold (m) above ground above which the vegetation/building mask excludes a cell
        /// (e.g. <c>DOM1_2022 - DGM1_2022 &gt; 1.0 m</c> or <c>nDOM50_2023 &gt; 1.0 m</c>).
        /// </summary>
        public double VegBuildingThresholdM { get; init; } = 1.0;
        /// <summary> Minimum sensor noise floor (m) used for both fixed-band reporting and <c>tau = max(MinNoiseM, p95|dz|_stable)</c>. </summary>
        public double MinNoiseM { get; init; } = 0.7;
        /// <summary> Optional explicit change threshold (m). When null, derives <c>max(MinNoiseM, StableStats.P95Abs)</c>. </summary>
        public double? FixedThresholdM { get; init; }
        /// <summary> Maximum slope (degrees) allowed on Epoch A for automatic known-stable ground selection. </summary>
        public double MaxStableSlopeDeg { get; init; } = 5.0;
        /// <summary> Border exclusion margin (m) for automatic known-stable ground selection. </summary>
        public double StableBorderMarginM { get; init; } = 50.0;
        /// <summary> Pre-registered pass bar for masking effectiveness on stable ground (#3133). </summary>
        public double PassMaxP95AbsM { get; init; } = 1.5;
        /// <summary> Upper bound (m) on stable-ground <c>P95Abs</c> for a <see cref="RadarMaskVerdict.Partial"/> verdict when median passes and only one pass criterion is met. </summary>
        public double PartialMaxP95AbsM { get; init; } = 3.0;
        public double PassMaxAbsMedianM { get; init; } = 0.25;
        public double PassMinShareWithinNoise { get; init; } = 0.75;
    }

    /// <summary> Full output of <see cref="SurfaceChangeRadar.Compare"/>. </summary>
    public sealed class SurfaceChangeRadarResult
    {
        public string EpochAName { get; init; } = "";
        public string EpochBName { get; init; } = "";
        public string MaskName { get; init; } = "";
        public int Nx { get; init; }
        public int Ny { get; init; }
        public double X0 { get; init; }
        public double Y0 { get; init; }
        public double CellM { get; init; }
        public double CellAreaM2 => CellM * CellM;
        public int TotalCells => Nx * Ny;

        /// <summary> Signed elevation change <c>EpochB - EpochA</c> per cell (<c>iy * Nx + ix</c>); <c>NaN</c> when non-finite or excluded by veg/building or explicit caller mask. </summary>
        public double[] DeltaZ { get; init; }
        /// <summary> Per-cell classification under <see cref="ThresholdM"/>. </summary>
        public RadarChangeClass[] Classes { get; init; }
        /// <summary> True for cells included in the known-stable ground evaluation mask. </summary>
        public bool[] StableGroundMask { get; init; }

        public int ValidUnmaskedCells { get; init; }
        public int MaskedNonFiniteCells { get; init; }
        public int MaskedVegBuildingCells { get; init; }
        public int MaskedExplicitCells { get; init; }
        public int StableCells { get; init; }
        public int CutCells { get; init; }
        public int FillCells { get; init; }

        public double ThresholdM { get; init; }
        public double FixedBandM { get; init; }
        public double CutVolumeM3 { get; init; }
        public double FillVolumeM3 { get; init; }
        public double NetVolumeM3 { get; init; }
        public double FixedBandCutVolumeM3 { get; init; }
        public double FixedBandFillVolumeM3 { get; init; }
        public double FixedBandNetVolumeM3 { get; init; }
        public double MaskedAreaM2 { get; init; }
        public double MaskedFraction { get; init; }

        public RadarRobustStats AllValidStats { get; init; }
        public RadarRobustStats StableGroundStats { get; init; }
        public RadarMaskVerdict MaskVerdict { get; init; }

        public string Summary()
            => string.Format(CultureInfo.InvariantCulture,
                "Radar {0}->{1} (mask={2}): {3}x{4} @{5:F1}m | valid={6}, maskedVeg={7}, maskedExp={8}, maskedNaN={9} ({10:F1}%) | tau={11:F3}m | cut={12:F0} m3 ({13} cells), fill={14:F0} m3 ({15} cells), net={16:F0} m3 | fixed±{17:F2}m: cut={18:F0}, fill={19:F0} | stable=[{20}] verdict={21}",
                EpochAName, EpochBName, MaskName, Nx, Ny, CellM,
                ValidUnmaskedCells, MaskedVegBuildingCells, MaskedExplicitCells, MaskedNonFiniteCells, MaskedFraction * 100.0,
                ThresholdM, CutVolumeM3, CutCells, FillVolumeM3, FillCells, NetVolumeM3,
                FixedBandM, FixedBandCutVolumeM3, FixedBandFillVolumeM3,
                StableGroundStats?.Summary() ?? "n=0", MaskVerdict);
    }

    /// <summary>
    /// Demo-layer surface change radar comparing two aligned elevation rasters (<c>EpochB - EpochA</c>) with
    /// non-circular vegetation/building masking (e.g. <c>DOM1_2022 - DGM1_2022</c> or <c>nDOM50_2023</c>),
    /// exact sorted-sample robust statistics, and Neumaier-compensated cut/fill volume totals.
    /// Zero changes to library <c>math/</c> or <c>mesh_ops/</c>.
    /// </summary>
    public static class SurfaceChangeRadar
    {
        public const long MaxCells = 25_000_000L;

        /// <summary>
        /// Compares <paramref name="epochA"/> and <paramref name="epochB"/> over <c>[x0, x0+widthM) x [y0, y0+heightM)</c>
        /// sampled at cell centers <c>x0 + (ix + 0.5) * cellM</c>.
        /// </summary>
        /// <param name="epochA">Baseline elevation sampler (e.g. 2022 DGM1).</param>
        /// <param name="epochB">Target elevation sampler (e.g. 2025 bDOM50 surface proxy).</param>
        /// <param name="aboveGroundMask">Optional height-above-ground sampler (<c>surface - ground</c>) used to mask vegetation/buildings; non-finite values fail closed as Masked.</param>
        /// <param name="excludeFromStableMask">Optional predicate returning true for cells excluded from known-stable evaluation (e.g. 2022 pit + 100 m rim buffer).</param>
        /// <param name="explicitExcludeMask">Optional predicate returning true for cells excluded entirely from radar output and volumes.</param>
        public static SurfaceChangeRadarResult Compare(
            Func<double, double, double> epochA,
            Func<double, double, double> epochB,
            double x0,
            double y0,
            double widthM,
            double heightM,
            double cellM,
            SurfaceChangeRadarOptions options = null,
            Func<double, double, double> aboveGroundMask = null,
            Func<double, double, bool> excludeFromStableMask = null,
            Func<double, double, bool> explicitExcludeMask = null)
        {
            if (epochA == null) throw new ArgumentNullException(nameof(epochA));
            if (epochB == null) throw new ArgumentNullException(nameof(epochB));
            if (!double.IsFinite(x0) || !double.IsFinite(y0))
                throw new ArgumentOutOfRangeException(nameof(x0), "Origin coordinates must be finite.");
            if (!double.IsFinite(widthM) || !(widthM > 0.0))
                throw new ArgumentOutOfRangeException(nameof(widthM));
            if (!double.IsFinite(heightM) || !(heightM > 0.0))
                throw new ArgumentOutOfRangeException(nameof(heightM));
            if (!double.IsFinite(cellM) || !(cellM > 0.0))
                throw new ArgumentOutOfRangeException(nameof(cellM));

            options ??= new SurfaceChangeRadarOptions();
            if (!double.IsFinite(options.VegBuildingThresholdM) || !(options.VegBuildingThresholdM > 0.0))
                throw new ArgumentOutOfRangeException(nameof(options), "VegBuildingThresholdM must be finite and > 0.");
            if (!double.IsFinite(options.MinNoiseM) || options.MinNoiseM < 0.0)
                throw new ArgumentOutOfRangeException(nameof(options), "MinNoiseM must be finite and >= 0.");
            if (options.FixedThresholdM.HasValue && (!double.IsFinite(options.FixedThresholdM.Value) || options.FixedThresholdM.Value < 0.0))
                throw new ArgumentOutOfRangeException(nameof(options), "FixedThresholdM must be finite and >= 0.");
            if (!double.IsFinite(options.MaxStableSlopeDeg) || options.MaxStableSlopeDeg <= 0.0 || options.MaxStableSlopeDeg >= 90.0)
                throw new ArgumentOutOfRangeException(nameof(options), "MaxStableSlopeDeg must be in (0, 90).");
            if (!double.IsFinite(options.StableBorderMarginM) || options.StableBorderMarginM < 0.0)
                throw new ArgumentOutOfRangeException(nameof(options), "StableBorderMarginM must be finite and >= 0.");
            if (!double.IsFinite(options.PassMaxP95AbsM) || options.PassMaxP95AbsM < 0.0)
                throw new ArgumentOutOfRangeException(nameof(options), "PassMaxP95AbsM must be finite and >= 0.");
            if (!double.IsFinite(options.PartialMaxP95AbsM) || options.PartialMaxP95AbsM < 0.0)
                throw new ArgumentOutOfRangeException(nameof(options), "PartialMaxP95AbsM must be finite and >= 0.");
            if (!double.IsFinite(options.PassMaxAbsMedianM) || options.PassMaxAbsMedianM < 0.0)
                throw new ArgumentOutOfRangeException(nameof(options), "PassMaxAbsMedianM must be finite and >= 0.");
            if (!double.IsFinite(options.PassMinShareWithinNoise) || options.PassMinShareWithinNoise < 0.0 || options.PassMinShareWithinNoise > 1.0)
                throw new ArgumentOutOfRangeException(nameof(options), "PassMinShareWithinNoise must be in [0, 1].");

            double twoCellM = 2.0 * cellM;
            double area = cellM * cellM;
            if (!double.IsFinite(twoCellM) || !double.IsFinite(area))
                throw new OverflowException($"Cell size {cellM} overflows double geometry calculations.");

            double nxD = SnapFloorGridCount(widthM, cellM);
            double nyD = SnapFloorGridCount(heightM, cellM);
            if (!double.IsFinite(nxD) || !double.IsFinite(nyD) || nxD < 1.0 || nyD < 1.0)
                throw new ArgumentOutOfRangeException(nameof(cellM), "Grid dimensions must be at least 1x1.");
            double totalD = nxD * nyD;
            if (!double.IsFinite(totalD) || totalD > MaxCells)
                throw new ArgumentOutOfRangeException(nameof(cellM), $"Cell count {totalD:F0} exceeds MaxCells ({MaxCells}).");
            int nx = (int)nxD;
            int ny = (int)nyD;
            int total = checked(nx * ny);

            var zA = new double[total];
            var deltaZ = new double[total];
            var classes = new RadarChangeClass[total];
            var validUnmasked = new List<double>();

            int maskedNonFinite = 0, maskedVeg = 0, maskedExplicit = 0;

            for (int iy = 0; iy < ny; ++iy) {
                double y = y0 + (iy + 0.5) * cellM;
                for (int ix = 0; ix < nx; ++ix) {
                    int idx = ix + iy * nx;
                    double x = x0 + (ix + 0.5) * cellM;

                    if (explicitExcludeMask != null && explicitExcludeMask(x, y)) {
                        zA[idx] = double.NaN;
                        deltaZ[idx] = double.NaN;
                        maskedExplicit++;
                        continue;
                    }

                    double a = epochA(x, y);
                    double b = epochB(x, y);
                    zA[idx] = a;
                    if (!double.IsFinite(a) || !double.IsFinite(b)) {
                        deltaZ[idx] = double.NaN;
                        maskedNonFinite++;
                        continue;
                    }

                    if (aboveGroundMask != null) {
                        double ag = aboveGroundMask(x, y);
                        if (!double.IsFinite(ag)) {
                            deltaZ[idx] = double.NaN;
                            maskedNonFinite++;
                            continue;
                        }
                        if (ag > options.VegBuildingThresholdM) {
                            deltaZ[idx] = double.NaN;
                            maskedVeg++;
                            continue;
                        }
                    }

                    double dz = b - a;
                    if (!double.IsFinite(dz)) {
                        deltaZ[idx] = double.NaN;
                        maskedNonFinite++;
                        continue;
                    }
                    deltaZ[idx] = dz;
                    validUnmasked.Add(dz);
                }
            }

            // Build known-stable ground mask strictly from Epoch A slope, border margin, veg/building mask, and caller exclusion.
            double maxSlopeTan = Math.Tan(options.MaxStableSlopeDeg * Math.PI / 180.0);
            var stableMask = new bool[total];
            var stableVals = new List<double>();
            double margin = options.StableBorderMarginM;

            for (int iy = 0; iy < ny; ++iy) {
                double y = y0 + (iy + 0.5) * cellM;
                bool yIn = (iy + 0.5) * cellM >= margin && (ny - 0.5 - iy) * cellM >= margin;
                for (int ix = 0; ix < nx; ++ix) {
                    int idx = ix + iy * nx;
                    // Masked cells (veg/building, explicit, non-finite) always have non-finite deltaZ.
                    if (!yIn || !double.IsFinite(deltaZ[idx])) continue;
                    if ((ix + 0.5) * cellM < margin || (nx - 0.5 - ix) * cellM < margin) continue;
                    double x = x0 + (ix + 0.5) * cellM;
                    if (excludeFromStableMask != null && excludeFromStableMask(x, y)) continue;

                    // Central-difference slope on Epoch A (requires valid finite neighbours).
                    if (ix == 0 || ix + 1 == nx || iy == 0 || iy + 1 == ny) continue;
                    double ax0 = zA[idx - 1], ax1 = zA[idx + 1];
                    double ay0 = zA[idx - nx], ay1 = zA[idx + nx];
                    if (!double.IsFinite(ax0) || !double.IsFinite(ax1) || !double.IsFinite(ay0) || !double.IsFinite(ay1))
                        continue;
                    double gx = (ax1 - ax0) / twoCellM;
                    double gy = (ay1 - ay0) / twoCellM;
                    double agx = Math.Abs(gx), agy = Math.Abs(gy);
                    double m = Math.Max(agx, agy);
                    double slope;
                    if (!double.IsFinite(m)) {
                        slope = double.NaN;
                    } else if (m == 0.0) {
                        slope = 0.0;
                    } else {
                        double rx = agx / m, ry = agy / m;
                        slope = m * Math.Sqrt(rx * rx + ry * ry);
                    }
                    if (!(slope <= maxSlopeTan)) continue;

                    stableMask[idx] = true;
                    stableVals.Add(deltaZ[idx]);
                }
            }

            var allStats = RadarRobustStats.Compute(validUnmasked, options.MinNoiseM);
            var stableStats = RadarRobustStats.Compute(stableVals, options.MinNoiseM);

            double thresholdM;
            if (options.FixedThresholdM.HasValue) {
                thresholdM = options.FixedThresholdM.Value;
            } else {
                if (stableStats.Count == 0)
                    throw new InvalidOperationException("Cannot auto-derive change threshold: known-stable ground mask has 0 valid cells. Supply FixedThresholdM explicitly or relax StableBorderMarginM/MaxStableSlopeDeg.");
                thresholdM = Math.Max(options.MinNoiseM, stableStats.P95Abs);
            }

            double fixedBand = options.MinNoiseM;
            int stableCount = 0, cutCount = 0, fillCount = 0;
            double cutSum = 0.0, cutC = 0.0, fillSum = 0.0, fillC = 0.0;
            double fCutSum = 0.0, fCutC = 0.0, fFillSum = 0.0, fFillC = 0.0;

            for (int idx = 0; idx < total; ++idx) {
                double dz = deltaZ[idx];
                if (!double.IsFinite(dz)) {
                    classes[idx] = RadarChangeClass.Masked;
                    continue;
                }

                if (dz < -thresholdM) {
                    classes[idx] = RadarChangeClass.Cut;
                    cutCount++;
                    NeumaierAdd(ref cutSum, ref cutC, (-dz) * area);
                } else if (dz > thresholdM) {
                    classes[idx] = RadarChangeClass.Fill;
                    fillCount++;
                    NeumaierAdd(ref fillSum, ref fillC, dz * area);
                } else {
                    classes[idx] = RadarChangeClass.Stable;
                    stableCount++;
                }

                if (dz < -fixedBand) NeumaierAdd(ref fCutSum, ref fCutC, (-dz) * area);
                else if (dz > fixedBand) NeumaierAdd(ref fFillSum, ref fFillC, dz * area);
            }

            double cutVol = cutSum + cutC;
            double fillVol = fillSum + fillC;
            double netVol = fillVol - cutVol;
            double fCutVol = fCutSum + fCutC;
            double fFillVol = fFillSum + fFillC;
            double fNetVol = fFillVol - fCutVol;
            int totalMasked = maskedNonFinite + maskedVeg + maskedExplicit;
            double maskedArea = totalMasked * area;
            if (!double.IsFinite(cutVol) || !double.IsFinite(fillVol) || !double.IsFinite(netVol)
                || !double.IsFinite(fCutVol) || !double.IsFinite(fFillVol) || !double.IsFinite(fNetVol)
                || !double.IsFinite(maskedArea))
                throw new OverflowException("Volume or masked area total overflowed double.");

            RadarMaskVerdict verdict = RadarMaskVerdict.NotEvaluated;
            if (stableStats.Count > 0) {
                bool okP95 = stableStats.P95Abs < options.PassMaxP95AbsM;
                bool okMed = Math.Abs(stableStats.Median) <= options.PassMaxAbsMedianM;
                bool okShare = stableStats.ShareWithinNoiseBand >= options.PassMinShareWithinNoise;
                int hits = (okP95 ? 1 : 0) + (okMed ? 1 : 0) + (okShare ? 1 : 0);
                if (hits == 3) verdict = RadarMaskVerdict.Pass;
                else if (hits >= 2 || (stableStats.P95Abs < options.PartialMaxP95AbsM && okMed)) verdict = RadarMaskVerdict.Partial;
                else verdict = RadarMaskVerdict.Miss;
            }

            return new SurfaceChangeRadarResult {
                EpochAName = options.EpochAName ?? "EpochA",
                EpochBName = options.EpochBName ?? "EpochB",
                MaskName = options.MaskName ?? "none",
                Nx = nx, Ny = ny,
                X0 = x0, Y0 = y0,
                CellM = cellM,
                DeltaZ = deltaZ,
                Classes = classes,
                StableGroundMask = stableMask,
                ValidUnmaskedCells = validUnmasked.Count,
                MaskedNonFiniteCells = maskedNonFinite,
                MaskedVegBuildingCells = maskedVeg,
                MaskedExplicitCells = maskedExplicit,
                StableCells = stableCount,
                CutCells = cutCount,
                FillCells = fillCount,
                ThresholdM = thresholdM,
                FixedBandM = fixedBand,
                CutVolumeM3 = cutVol,
                FillVolumeM3 = fillVol,
                NetVolumeM3 = netVol,
                FixedBandCutVolumeM3 = fCutVol,
                FixedBandFillVolumeM3 = fFillVol,
                FixedBandNetVolumeM3 = fNetVol,
                MaskedAreaM2 = maskedArea,
                MaskedFraction = (double)totalMasked / total,
                AllValidStats = allStats,
                StableGroundStats = stableStats,
                MaskVerdict = verdict
            };
        }

        /// <summary> Convenience overload taking separate mask surface and mask ground samplers (<c>maskSurfaceZ - maskGroundZ</c>). </summary>
        public static SurfaceChangeRadarResult CompareWithSurfaceMask(
            Func<double, double, double> epochA,
            Func<double, double, double> epochB,
            Func<double, double, double> maskSurfaceZ,
            Func<double, double, double> maskGroundZ,
            double x0,
            double y0,
            double widthM,
            double heightM,
            double cellM,
            SurfaceChangeRadarOptions options = null,
            Func<double, double, bool> excludeFromStableMask = null,
            Func<double, double, bool> explicitExcludeMask = null)
        {
            if (maskSurfaceZ == null) throw new ArgumentNullException(nameof(maskSurfaceZ));
            if (maskGroundZ == null) throw new ArgumentNullException(nameof(maskGroundZ));
            return Compare(
                epochA, epochB, x0, y0, widthM, heightM, cellM, options,
                aboveGroundMask: (x, y) => {
                    double s = maskSurfaceZ(x, y);
                    double g = maskGroundZ(x, y);
                    return double.IsFinite(s) && double.IsFinite(g) ? s - g : double.NaN;
                },
                excludeFromStableMask: excludeFromStableMask,
                explicitExcludeMask: explicitExcludeMask);
        }

        static double SnapFloorGridCount(double extent, double cellM)
        {
            const double MachineEps = 2.2204460492503131e-16;
            double q = extent / cellM;
            if (!double.IsFinite(q)) return q;
            double r = Math.Round(q);
            // Snap exact integer ratios rounded down by a few ulps (e.g. 0.3 / 0.1 or (100 * s) / (10 * s))
            // so non-dyadic scales do not silently drop an entire column or row.
            if (r >= 1.0 && Math.Abs(q - r) <= 8.0 * MachineEps * r)
                return r;
            return Math.Floor(q);
        }

        static void NeumaierAdd(ref double sum, ref double c, double x)
        {
            if (!double.IsFinite(x))
                throw new OverflowException("Volume term overflowed double.");
            double t = sum + x;
            if (!double.IsFinite(t))
                throw new OverflowException("Volume sum overflowed double.");
            if (Math.Abs(sum) >= Math.Abs(x)) c += (sum - t) + x;
            else c += (x - t) + sum;
            sum = t;
        }
    }
}
