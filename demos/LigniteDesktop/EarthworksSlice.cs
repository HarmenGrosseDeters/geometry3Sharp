using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Globalization;
using System.Numerics;

namespace LigniteDesktop
{
    public enum EarthworksOverlayMode
    {
        ChangeClass = 0,
        SignedDelta = 1,
        PlannedVsActual = 2
    }

    /// <summary>
    /// Options for the generic, NON-CERTIFIED earthworks vertical slice combining
    /// <see cref="DesignSurface"/>, <see cref="PushbackScheduler"/>, and <see cref="SurfaceChangeRadar"/>.
    /// All design rules depend strictly on E0 (never E2) to avoid circular validation.
    /// </summary>
    public sealed class EarthworksSliceOptions
    {
        public string EpochE0Name { get; set; } = "E0";
        public string EpochE2Name { get; set; } = "E2";
        public string MaskName { get; set; } = "none";
        /// <summary> Credit the data of an epoch asks for; the report carries it on (null = none). </summary>
        public string DataCredit { get; set; }

        public double CellM { get; set; } = 50.0;
        public int MaxGridCells { get; set; } = 100_000;
        /// <summary> Coarse horizontal cell size (m) for the PushbackScheduler block model (0 = auto-derived). </summary>
        public double PushbackCellM { get; set; } = 0.0;
        public int MaxPushbackColumns { get; set; } = 400;

        // Rule-based synthetic design surface parameters (never read from E2)
        public double BenchHeightM { get; set; } = 25.0;
        public int BenchCount { get; set; } = 3;
        public double BatterDeg { get; set; } = 26.0;
        public double BermWidthM { get; set; } = 0.0;
        public double FinalWallBermM { get; set; } = 0.0;
        public double MiningDirectionDeg { get; set; } = 0.0;
        /// <summary> Target pit floor Z (m). NaN = auto-set to minFinite(E0) - 0.5 * BenchHeightM. </summary>
        public double FloorZ { get; set; } = double.NaN;
        public double FloorRadiusFraction { get; set; } = 0.14;
        /// <summary> Synthetic seam thickness (m) used by the PushbackScheduler block model (#3000: synthetic geology). </summary>
        public double SyntheticSeamThicknessM { get; set; } = 30.0;
        public double SyntheticSeamBaseOffsetM { get; set; } = 0.0;
        public double PeriodCutBudgetM3 { get; set; } = 0.0;
        public double[] RevenueFactors { get; set; } = new[] { 0.7, 1.0 };
        public double PushbackSlopeDeg { get; set; } = 26.0;
        public int MaxPushbackPhases { get; set; } = 8;

        // Radar options
        public double NoiseBandM { get; set; } = 0.7;
        /// <summary> Height change (m) from which a cell counts as cut or fill, also in the planned-vs-actual IoU. Null: derived from the ground taken as stable, which is far too high if much of that ground was dug or filled too. </summary>
        public double? FixedChangeThresholdM { get; set; }
        public double VegBuildingThresholdM { get; set; } = 2.0;
        public double MaxStableSlopeDeg { get; set; } = 5.0;
        public double StableBorderMarginM { get; set; } = 200.0;
        public double PassMaxP95AbsM { get; set; } = 1.5;
        public double PartialMaxP95AbsM { get; set; } = 3.0;
        public double OnTargetTolM { get; set; } = 0.05;

        // Viewport drape options
        public double OverlayLiftM { get; set; } = 1.5;
        public EarthworksOverlayMode OverlayMode { get; set; } = EarthworksOverlayMode.PlannedVsActual;
        public bool BuildOverlays { get; set; } = true;
    }

    public sealed class EarthworksPhaseSummary
    {
        public int PhaseIndex { get; init; }
        public double RevenueFactor { get; init; }
        public int PhaseBlocks { get; init; }
        public double CutVolumeM3 { get; init; }
        public double CoalVolumeM3 { get; init; }
        public double WasteVolumeM3 { get; init; }
        public double CumulativeCutVolumeM3 { get; init; }
        public double StrippingRatio { get; init; }
        public bool ClosureFeasible { get; init; }
    }

    /// <summary>
    /// Full generic output of <see cref="EarthworksSliceRunner.Evaluate"/>.
    /// Explicitly marked non-certified and synthetic geology (#3000).
    /// </summary>
    public sealed class EarthworksSliceReport
    {
        public bool Certified => false;
        public bool NonCertified => true;
        public bool SyntheticGeology => true;
        public string Disclaimer { get; init; } =
            "NON-CERTIFIED / synthetic geology demo slice. Design surface comes strictly from E0 rules (never E2); "
            + "pushback seam horizons are synthetic placeholders (#3000), not surveyed Hambach geology.";

        public double X0 { get; init; }
        public double Y0 { get; init; }
        public double WidthM { get; init; }
        public double HeightM { get; init; }
        public double CellM { get; init; }
        public int Nx { get; init; }
        public int Ny { get; init; }

        public string DesignName { get; init; } = "";
        public double DesignFloorZ { get; init; }
        public bool DesignOk { get; init; }
        public IReadOnlyList<string> DesignIssues { get; init; } = Array.Empty<string>();
        public double PlannedCutM3 { get; init; }
        public double PlannedFillM3 { get; init; }
        public double PlannedNetM3 { get; init; }

        public int PushbackCount { get; init; }
        public double PushbackTotalCutM3 { get; init; }
        public bool PushbackAllClosureFeasible { get; init; }
        public IReadOnlyList<EarthworksPhaseSummary> Phases { get; init; } = Array.Empty<EarthworksPhaseSummary>();

        public bool HasActualEpoch { get; init; }
        public bool UsedFixedThresholdFallback { get; init; }
        public string EpochE0Name { get; init; } = "";
        public string EpochE2Name { get; init; } = "";
        public string MaskName { get; init; } = "";
        public string DataCredit { get; init; }
        public double ActualCutM3 { get; init; }
        public double ActualFillM3 { get; init; }
        public double ActualNetM3 { get; init; }
        public double RadarThresholdM { get; init; }
        public double RadarMaskedFraction { get; init; }
        public double RadarStableP5M { get; init; }
        public double RadarStableP95M { get; init; }
        public double RadarStableP95AbsM { get; init; }
        public string RadarVerdict { get; init; } = "NotEvaluated";
        public double PlannedVsActualCutIoU { get; init; } = double.NaN;

        public EarthworksOverlayMode OverlayMode { get; init; }
        public double OverlayLiftM { get; init; }
        public double OverlayBuildMs { get; init; }
        public double TotalMs { get; init; }

        public double[] E0Grid { get; init; }
        /// <summary> Heights the pushback and radar overlays are draped on: the overlay ground if one was given, else <see cref="E0Grid"/>. </summary>
        public double[] DrapeGrid { get; init; }
        public CutFillGrid PlannedCutFill { get; init; }
        public CutFillGrid ActualCutFill { get; init; }
        public SurfaceChangeRadarResult RadarResult { get; init; }
        public PushbackScheduleResult PushbackResult { get; init; }
        public DesignSurface Design { get; init; }

        public SubsurfaceMesh DesignSurfaceOverlay { get; init; }
        public SubsurfaceMesh PushbackPhasesOverlay { get; init; }
        public SubsurfaceMesh RadarOverlay { get; init; }

        public string Summary()
            => string.Format(CultureInfo.InvariantCulture,
                "EarthworksSlice [NON-CERTIFIED / synthetic]: {0}x{1} @{2:F1}m | planned cut={3:F0} m3, fill={4:F0} m3 | phases={5} (cut={6:F0} m3, feasible={7}) | actual={8}",
                Nx, Ny, CellM, PlannedCutM3, PlannedFillM3, PushbackCount, PushbackTotalCutM3, PushbackAllClosureFeasible,
                HasActualEpoch
                    ? string.Format(CultureInfo.InvariantCulture, "cut={0:F0} m3, fill={1:F0} m3, p95|dz|={2:F3} m, verdict={3}, cutIoU={4:F3}{5}",
                        ActualCutM3, ActualFillM3, RadarStableP95AbsM, RadarVerdict, PlannedVsActualCutIoU,
                        UsedFixedThresholdFallback ? " [fixed-threshold-fallback]" : "")
                    : "none");
    }

    public static class EarthworksSliceRunner
    {
        static readonly Vector3[] PushbackPalette = {
            new Vector3(0.16f, 0.62f, 0.98f),
            new Vector3(0.18f, 0.80f, 0.56f),
            new Vector3(0.95f, 0.80f, 0.20f),
            new Vector3(0.98f, 0.52f, 0.16f),
            new Vector3(0.92f, 0.28f, 0.34f),
            new Vector3(0.70f, 0.42f, 0.94f),
            new Vector3(0.24f, 0.84f, 0.88f),
            new Vector3(0.88f, 0.44f, 0.72f)
        };

        /// <summary>
        /// Slice against an older survey of the same area: the older surface is E0 (the design, the pushbacks and the
        /// change start from it) and the loaded terrain is E2, so ground dug since the survey counts as cut.
        /// The epoch names in <paramref name="options"/> must follow the same order. Overlays are draped on the loaded terrain.
        /// </summary>
        public static EarthworksSliceReport EvaluateSinceOlderSurvey(
            Func<double, double, double> loadedTerrain,
            Func<double, double, double> olderSurvey,
            double x0, double y0, double widthM, double heightM,
            EarthworksSliceOptions options = null)
        {
            if (loadedTerrain == null) throw new ArgumentNullException(nameof(loadedTerrain));
            if (olderSurvey == null) throw new ArgumentNullException(nameof(olderSurvey));
            return Evaluate(olderSurvey, x0, y0, widthM, heightM, options, epochE2: loadedTerrain, overlayGround: loadedTerrain);
        }

        /// <summary>
        /// <see cref="EvaluateSinceOlderSurvey"/> against Copernicus GLO-30 heights (same coordinates as <paramref name="loadedTerrain"/>).
        /// Sets the epoch names, the data credit and the change threshold in <paramref name="options"/>: the one of
        /// <see cref="EpochDifference"/>, or the noise band if that is larger.
        /// </summary>
        public static EarthworksSliceReport EvaluateSinceCopernicus(
            Func<double, double, double> loadedTerrain,
            Func<double, double, double> copernicus,
            double x0, double y0, double widthM, double heightM,
            EarthworksSliceOptions options = null)
        {
            options ??= new EarthworksSliceOptions();
            options.EpochE0Name = "Copernicus_GLO30";
            options.EpochE2Name = "LoadedTerrain";
            options.DataCredit = CopernicusDem.Credit;
            options.FixedChangeThresholdM = Math.Max(EpochDifference.DefaultThresholdM, options.NoiseBandM);
            return EvaluateSinceOlderSurvey(loadedTerrain, copernicus, x0, y0, widthM, heightM, options);
        }

        /// <summary> Evaluates the slice from E0 (the older epoch) to the optional E2 (the newer one). <paramref name="overlayGround"/>: terrain the pushback and radar overlays are draped on (null = E0). </summary>
        public static EarthworksSliceReport Evaluate(
            Func<double, double, double> epochE0,
            double x0,
            double y0,
            double widthM,
            double heightM,
            EarthworksSliceOptions options = null,
            Func<double, double, double> epochE2 = null,
            Func<double, double, double> aboveGroundMask = null,
            Func<double, double, bool> excludeFromStableMask = null,
            Func<double, double, bool> explicitExcludeMask = null,
            Func<double, double, double> overlayGround = null)
        {
            if (epochE0 == null) throw new ArgumentNullException(nameof(epochE0));
            if (!double.IsFinite(x0) || !double.IsFinite(y0))
                throw new ArgumentOutOfRangeException(nameof(x0), "Origin coordinates must be finite.");
            if (!double.IsFinite(widthM) || !(widthM > 0.0))
                throw new ArgumentOutOfRangeException(nameof(widthM), "widthM must be finite and > 0.");
            if (!double.IsFinite(heightM) || !(heightM > 0.0))
                throw new ArgumentOutOfRangeException(nameof(heightM), "heightM must be finite and > 0.");

            options ??= new EarthworksSliceOptions();
            ValidateOptions(options);

            int nx = ComputeCellCount(widthM, options.CellM, options.MaxGridCells, nameof(widthM));
            int ny = ComputeCellCount(heightM, options.CellM, options.MaxGridCells, nameof(heightM));
            if ((long)nx * ny > options.MaxGridCells)
                throw new ArgumentOutOfRangeException(nameof(options), $"Grid {nx}x{ny} exceeds MaxGridCells ({options.MaxGridCells}).");

            var swTotal = Stopwatch.StartNew();

            // 1. Sample E0 stats strictly without reading E2 (non-circularity)
            double minE0 = double.PositiveInfinity, maxE0 = double.NegativeInfinity;
            var e0Grid = new double[checked(nx * ny)];
            for (int iy = 0; iy < ny; ++iy) {
                double cy = y0 + (iy + 0.5) * options.CellM;
                int row = iy * nx;
                for (int ix = 0; ix < nx; ++ix) {
                    double cx = x0 + (ix + 0.5) * options.CellM;
                    double z = epochE0(cx, cy);
                    e0Grid[row + ix] = z;
                    if (double.IsFinite(z)) {
                        if (z < minE0) minE0 = z;
                        if (z > maxE0) maxE0 = z;
                    }
                }
            }
            if (!double.IsFinite(minE0))
                throw new InvalidOperationException("E0 terrain contains no finite elevation samples in the requested window.");

            double floorZ = double.IsFinite(options.FloorZ)
                ? options.FloorZ
                : minE0 - 0.5 * options.BenchHeightM;
            if (!double.IsFinite(floorZ))
                throw new ArgumentOutOfRangeException(nameof(options), "Computed DesignFloorZ is not finite.");

            // 2. Build rule-based directional DesignSurface strictly from E0 rules
            double cxMid = x0 + 0.5 * widthM;
            double cyMid = y0 + 0.5 * heightM;
            double rx = Math.Max(options.CellM, options.FloorRadiusFraction * widthM);
            double ry = Math.Max(options.CellM, options.FloorRadiusFraction * heightM);
            double dirRad = options.MiningDirectionDeg * (Math.PI / 180.0);
            var floor = PitFloor.Ellipse(cxMid, cyMid, rx, ry, n: 48, rotationRad: dirRad);
            var pitBase = new PitDesignParameters {
                BenchHeightM = options.BenchHeightM,
                BenchCount = options.BenchCount,
                BatterDeg = options.BatterDeg,
                BermWidthM = options.BermWidthM,
                FloorZ = floorZ
            };
            var dp = new DirectionalPitParameters {
                Base = pitBase,
                MiningDirectionRad = dirRad,
                FinalWallBermM = options.FinalWallBermM
            };
            var design = DesignSurface.FromDirectionalRules(
                floor, dp, epochE0, DesignSurfaceKind.CutOnly, options.EpochE0Name, "EarthworksSliceDesign");

            var plannedCutFill = CutFillGrid.Compute(
                epochE0, design.TargetZ,
                x0, y0, x0 + nx * options.CellM, y0 + ny * options.CellM,
                options.CellM, options.OnTargetTolM);

            // 3. Overflow-safe, aspect-ratio-safe coarse pushback grid strictly inside [x0, x0+widthM] x [y0, y0+heightM]
            double pushCellM = options.PushbackCellM > 0.0
                ? options.PushbackCellM
                : Math.Max(options.CellM, Math.Sqrt(widthM) * Math.Sqrt(heightM) / Math.Sqrt(Math.Max(4, options.MaxPushbackColumns)));
            // Also ensure the long axis alone never exceeds MaxPushbackColumns
            double minAxisCell = Math.Max(widthM, heightM) / options.MaxPushbackColumns;
            if (pushCellM < minAxisCell) pushCellM = minAxisCell;
            if (!double.IsFinite(pushCellM) || !(pushCellM > 0.0))
                throw new ArgumentOutOfRangeException(nameof(options), "Computed PushbackCellM is not finite and positive.");

            int pnx = ComputeClampedAxisCount(widthM, pushCellM);
            int pny = ComputeClampedAxisCount(heightM, pushCellM);
            int guard = 0;
            while ((long)pnx * pny > options.MaxPushbackColumns) {
                double next = pushCellM * 1.15;
                if (!double.IsFinite(next) || next <= pushCellM || ++guard > 1000)
                    throw new ArgumentOutOfRangeException(nameof(options), "Unable to fit pushback grid within MaxPushbackColumns.");
                pushCellM = next;
                pnx = ComputeClampedAxisCount(widthM, pushCellM);
                pny = ComputeClampedAxisCount(heightM, pushCellM);
            }
            double pushWidth = Math.Min(widthM, pnx * pushCellM);
            double pushHeight = Math.Min(heightM, pny * pushCellM);

            double seamBaseZ = floorZ - options.SyntheticSeamBaseOffsetM;
            double seamTopZ = seamBaseZ + options.SyntheticSeamThicknessM;
            double CoalThick(double x, double y, double top, double bot)
            {
                double lo = Math.Max(bot, seamBaseZ);
                double hi = Math.Min(top, seamTopZ);
                return hi > lo ? hi - lo : 0.0;
            }
            var econ = new PitEconomics { ReferenceZ = maxE0 };
            var blockModel = BlockModel3D.FromCallbacks(
                epochE0, CoalThick, (x, y) => seamBaseZ,
                x0, y0, x0 + pushWidth, y0 + pushHeight,
                pushCellM, options.BenchHeightM, econ,
                baseEpochName: options.EpochE0Name);

            double budgetM3 = options.PeriodCutBudgetM3 > 0.0
                ? options.PeriodCutBudgetM3
                : Math.Max(pushCellM * pushCellM * options.BenchHeightM, plannedCutFill.CutM3 * 0.25);

            var slopeRule = PitSlopeRule.Uniform(options.PushbackSlopeDeg);
            var schedule = PushbackScheduler.Schedule(
                blockModel, slopeRule, options.RevenueFactors, budgetM3,
                maxConeLevels: 3, maxPhases: options.MaxPushbackPhases);

            var phaseSummaries = new List<EarthworksPhaseSummary>(schedule.Phases.Count);
            double pushTotalCut = 0.0;
            bool allFeasible = true;
            foreach (var ph in schedule.Phases) {
                pushTotalCut += ph.PhaseCutVolumeM3;
                if (!ph.ClosureFeasible) allFeasible = false;
                phaseSummaries.Add(new EarthworksPhaseSummary {
                    PhaseIndex = ph.PhaseIndex,
                    RevenueFactor = ph.RevenueFactor,
                    PhaseBlocks = ph.PhaseBlocks,
                    CutVolumeM3 = ph.PhaseCutVolumeM3,
                    CoalVolumeM3 = ph.PhaseCoalVolumeM3,
                    WasteVolumeM3 = ph.PhaseWasteVolumeM3,
                    CumulativeCutVolumeM3 = ph.CumulativeCutVolumeM3,
                    StrippingRatio = ph.PhaseStrippingRatio,
                    ClosureFeasible = ph.ClosureFeasible
                });
            }

            // 4. Optional actual E0 -> E2 SurfaceChangeRadar & CutVolumeIoU
            SurfaceChangeRadarResult radar = null;
            CutFillGrid actualCutFill = null;
            double cutIoU = double.NaN;
            bool usedFallback = false;
            if (epochE2 != null) {
                Func<double, double, bool> stableExclude = excludeFromStableMask;
                if (stableExclude == null) {
                    stableExclude = (x, y) => {
                        double fx = Math.Floor((x - x0) / options.CellM);
                        double fy = Math.Floor((y - y0) / options.CellM);
                        if (!double.IsFinite(fx) || !double.IsFinite(fy) || fx < 0.0 || fy < 0.0 || fx >= plannedCutFill.Nx || fy >= plannedCutFill.Ny)
                            return false;
                        double d = plannedCutFill.DeltaAt((int)fx, (int)fy);
                        return double.IsFinite(d) && d > options.OnTargetTolM;
                    };
                }
                var radarOpts = new SurfaceChangeRadarOptions {
                    EpochAName = options.EpochE0Name,
                    EpochBName = options.EpochE2Name,
                    MaskName = options.MaskName,
                    VegBuildingThresholdM = options.VegBuildingThresholdM,
                    MinNoiseM = options.NoiseBandM,
                    FixedThresholdM = options.FixedChangeThresholdM,
                    MaxStableSlopeDeg = options.MaxStableSlopeDeg,
                    StableBorderMarginM = options.StableBorderMarginM,
                    PassMaxP95AbsM = options.PassMaxP95AbsM,
                    PartialMaxP95AbsM = options.PartialMaxP95AbsM
                };
                try {
                    radar = SurfaceChangeRadar.Compare(
                        epochE0, epochE2, x0, y0, nx * options.CellM, ny * options.CellM, options.CellM,
                        radarOpts, aboveGroundMask, stableExclude, explicitExcludeMask);
                } catch (InvalidOperationException) {
                    usedFallback = true;
                    var fallbackOpts = new SurfaceChangeRadarOptions {
                        EpochAName = options.EpochE0Name,
                        EpochBName = options.EpochE2Name,
                        MaskName = options.MaskName,
                        VegBuildingThresholdM = options.VegBuildingThresholdM,
                        MinNoiseM = options.NoiseBandM,
                        FixedThresholdM = options.NoiseBandM,
                        MaxStableSlopeDeg = options.MaxStableSlopeDeg,
                        StableBorderMarginM = options.StableBorderMarginM,
                        PassMaxP95AbsM = options.PassMaxP95AbsM,
                        PartialMaxP95AbsM = options.PartialMaxP95AbsM
                    };
                    radar = SurfaceChangeRadar.Compare(
                        epochE0, epochE2, x0, y0, nx * options.CellM, ny * options.CellM, options.CellM,
                        fallbackOpts, aboveGroundMask, stableExclude, explicitExcludeMask);
                }

                actualCutFill = CutFillGrid.Compute(
                    epochE0, epochE2,
                    x0, y0, x0 + nx * options.CellM, y0 + ny * options.CellM,
                    options.CellM, options.OnTargetTolM);

                double iouThresholdM = Math.Max(options.OnTargetTolM, options.FixedChangeThresholdM ?? 0.0);
                // (CutVolumeIoU gives 1 when neither side has a cut above the threshold: with a plan that lies below it there is nothing to compare, not a match)
                bool planBelowThreshold = plannedCutFill.CutM3 > 0.0 && plannedCutFill.MaxCutM <= iouThresholdM && !(actualCutFill.MaxCutM > iouThresholdM);
                cutIoU = planBelowThreshold ? double.NaN : CutFillGrid.CutVolumeIoU(plannedCutFill, actualCutFill, iouThresholdM);
            }

            // 5. Build viewport SubsurfaceMesh overlays
            double[] drapeGrid = e0Grid;
            if (overlayGround != null) {
                drapeGrid = new double[e0Grid.Length];
                for (int iy = 0; iy < ny; ++iy)
                    for (int ix = 0; ix < nx; ++ix)
                        drapeGrid[iy * nx + ix] = overlayGround(x0 + (ix + 0.5) * options.CellM, y0 + (iy + 0.5) * options.CellM);
            }
            var swOv = Stopwatch.StartNew();
            SubsurfaceMesh designOv = null, pushOv = null, radarOv = null;
            if (options.BuildOverlays) {
                designOv = BuildDesignSurfaceOverlay(design, e0Grid, x0, y0, nx, ny, options.CellM, options.OverlayLiftM);
                pushOv = BuildPushbackOverlay(schedule, overlayGround ?? epochE0, options.OverlayLiftM);
                if (radar != null)
                    radarOv = BuildRadarOverlay(radar, plannedCutFill, drapeGrid, options.OverlayMode, options.OverlayLiftM);
            }
            swOv.Stop();
            swTotal.Stop();

            return new EarthworksSliceReport {
                X0 = x0,
                Y0 = y0,
                WidthM = nx * options.CellM,
                HeightM = ny * options.CellM,
                CellM = options.CellM,
                Nx = nx,
                Ny = ny,
                DesignName = design.Name,
                DesignFloorZ = floorZ,
                DesignOk = design.Valid,
                DesignIssues = design.Issues,
                PlannedCutM3 = plannedCutFill.CutM3,
                PlannedFillM3 = plannedCutFill.FillM3,
                PlannedNetM3 = plannedCutFill.NetM3,
                PushbackCount = schedule.Phases.Count,
                PushbackTotalCutM3 = pushTotalCut,
                PushbackAllClosureFeasible = allFeasible,
                Phases = phaseSummaries,
                HasActualEpoch = radar != null,
                UsedFixedThresholdFallback = usedFallback,
                EpochE0Name = options.EpochE0Name,
                EpochE2Name = options.EpochE2Name,
                MaskName = options.MaskName,
                DataCredit = options.DataCredit,
                ActualCutM3 = radar?.CutVolumeM3 ?? 0.0,
                ActualFillM3 = radar?.FillVolumeM3 ?? 0.0,
                ActualNetM3 = radar?.NetVolumeM3 ?? 0.0,
                RadarThresholdM = radar?.ThresholdM ?? 0.0,
                RadarMaskedFraction = radar?.MaskedFraction ?? 0.0,
                RadarStableP5M = radar?.StableGroundStats?.P5 ?? double.NaN,
                RadarStableP95M = radar?.StableGroundStats?.P95 ?? double.NaN,
                RadarStableP95AbsM = radar?.StableGroundStats?.P95Abs ?? double.NaN,
                RadarVerdict = radar?.MaskVerdict.ToString() ?? "NotEvaluated",
                PlannedVsActualCutIoU = cutIoU,
                OverlayMode = options.OverlayMode,
                OverlayLiftM = options.OverlayLiftM,
                OverlayBuildMs = swOv.Elapsed.TotalMilliseconds,
                TotalMs = swTotal.Elapsed.TotalMilliseconds,
                E0Grid = e0Grid,
                DrapeGrid = drapeGrid,
                PlannedCutFill = plannedCutFill,
                ActualCutFill = actualCutFill,
                RadarResult = radar,
                PushbackResult = schedule,
                Design = design,
                DesignSurfaceOverlay = designOv,
                PushbackPhasesOverlay = pushOv,
                RadarOverlay = radarOv
            };
        }

        public static SubsurfaceMesh BuildDesignSurfaceOverlay(
            DesignSurface design,
            double[] e0Grid,
            double x0, double y0, int nx, int ny, double cellM,
            double liftM = 1.5)
        {
            if (design == null || e0Grid == null || nx <= 0 || ny <= 0) return new SubsurfaceMesh();
            if (!double.IsFinite(x0) || !double.IsFinite(y0) || !double.IsFinite(cellM) || !(cellM > 0.0) || !double.IsFinite(liftM))
                throw new ArgumentOutOfRangeException(nameof(cellM), "Overlay domain parameters must be finite with cellM > 0.");
            int cellCount = checked(nx * ny);
            if (e0Grid.Length < cellCount)
                throw new ArgumentException($"e0Grid length {e0Grid.Length} is smaller than {nx}x{ny} ({cellCount}).", nameof(e0Grid));
            int vertCap = checked(cellCount * 4);
            int idxCap = checked(cellCount * 12);

            var pos = new List<Vector3>(vertCap);
            var col = new List<Vector3>(vertCap);
            var idx = new List<uint>(idxCap);
            double half = 0.5 * cellM;

            for (int iy = 0; iy < ny; ++iy) {
                double cy = y0 + (iy + 0.5) * cellM;
                int row = iy * nx;
                for (int ix = 0; ix < nx; ++ix) {
                    double e0 = e0Grid[row + ix];
                    double cx = x0 + (ix + 0.5) * cellM;
                    double tz = design.TargetZ(cx, cy);
                    if (!double.IsFinite(e0) || !double.IsFinite(tz)) continue;
                    double dz = e0 - tz;
                    double tol = 1e-12 * Math.Max(1.0, Math.Abs(e0));
                    if (Math.Abs(dz) <= tol) continue;
                    Vector3 c = dz > 0.0
                        ? new Vector3(0.10f, 0.72f, 0.96f)
                        : new Vector3(0.96f, 0.72f, 0.15f);
                    EmitQuad(pos, col, idx, cx - half, cy - half, cx + half, cy + half, tz + liftM, c);
                }
            }
            return new SubsurfaceMesh { Positions = pos.ToArray(), Colors = col.ToArray(), Indices = idx.ToArray() };
        }

        public static SubsurfaceMesh BuildPushbackOverlay(
            PushbackScheduleResult schedule,
            Func<double, double, double> ground,
            double liftM = 2.0)
        {
            if (schedule == null || ground == null || schedule.Phases.Count == 0) return new SubsurfaceMesh();
            if (!double.IsFinite(liftM)) throw new ArgumentOutOfRangeException(nameof(liftM));
            var p0 = schedule.Phases[0];
            int nx = p0.Nx, ny = p0.Ny, nz = p0.Nz;
            if (nx <= 0 || ny <= 0 || nz <= 0) return new SubsurfaceMesh();
            int colCount = checked(nx * ny);
            int totalCells = checked(colCount * nz);
            var colPhase = new int[colCount];
            Array.Fill(colPhase, -1);

            for (int pIdx = 0; pIdx < schedule.Phases.Count; ++pIdx) {
                var ph = schedule.Phases[pIdx];
                if (ph.Nx != nx || ph.Ny != ny || ph.Nz != nz)
                    throw new ArgumentException($"Phase {pIdx} dimensions ({ph.Nx}x{ph.Ny}x{ph.Nz}) do not match phase 0 ({nx}x{ny}x{nz}).", nameof(schedule));
                var sel = ph.PhaseSelected;
                if (sel == null) continue;
                if (sel.Length < totalCells)
                    throw new ArgumentException($"Phase {pIdx} PhaseSelected length {sel.Length} is smaller than {totalCells}.", nameof(schedule));
                for (int iy = 0; iy < ny; ++iy) {
                    for (int ix = 0; ix < nx; ++ix) {
                        int ci = ix + iy * nx;
                        if (colPhase[ci] >= 0) continue;
                        for (int iz = 0; iz < nz; ++iz) {
                            if (sel[ix + nx * (iy + ny * iz)]) {
                                colPhase[ci] = pIdx;
                                break;
                            }
                        }
                    }
                }
            }

            var pos = new List<Vector3>();
            var col = new List<Vector3>();
            var idx = new List<uint>();
            double cell = p0.CellM;
            double half = 0.5 * cell;

            for (int iy = 0; iy < ny; ++iy) {
                double cy = p0.Y0 + (iy + 0.5) * cell;
                for (int ix = 0; ix < nx; ++ix) {
                    int phaseIdx = colPhase[ix + iy * nx];
                    if (phaseIdx < 0) continue;
                    double cx = p0.X0 + (ix + 0.5) * cell;
                    double z = ground(cx, cy);
                    if (!double.IsFinite(z)) continue;
                    EmitQuad(pos, col, idx, cx - half, cy - half, cx + half, cy + half, z + liftM, PushbackPalette[phaseIdx % PushbackPalette.Length]);
                }
            }
            return new SubsurfaceMesh { Positions = pos.ToArray(), Colors = col.ToArray(), Indices = idx.ToArray() };
        }

        public static SubsurfaceMesh BuildRadarOverlay(
            SurfaceChangeRadarResult radar,
            CutFillGrid plannedCutFill,
            double[] groundGrid,
            EarthworksOverlayMode mode,
            double liftM = 2.5)
        {
            if (radar == null || groundGrid == null || radar.Nx <= 0 || radar.Ny <= 0) return new SubsurfaceMesh();
            if (!double.IsFinite(liftM)) throw new ArgumentOutOfRangeException(nameof(liftM));
            int nx = radar.Nx, ny = radar.Ny;
            int cellCount = checked(nx * ny);
            if (groundGrid.Length < cellCount)
                throw new ArgumentException($"groundGrid length {groundGrid.Length} is smaller than {nx}x{ny} ({cellCount}).", nameof(groundGrid));
            if (radar.Classes == null || radar.Classes.Length < cellCount || radar.DeltaZ == null || radar.DeltaZ.Length < cellCount)
                throw new ArgumentException("Radar result arrays do not match Nx*Ny.", nameof(radar));
            if (mode == EarthworksOverlayMode.PlannedVsActual && plannedCutFill != null) {
                double tol = 1e-6 * Math.Max(1.0, radar.CellM);
                if (plannedCutFill.Nx != nx || plannedCutFill.Ny != ny
                    || Math.Abs(plannedCutFill.X0 - radar.X0) > tol
                    || Math.Abs(plannedCutFill.Y0 - radar.Y0) > tol
                    || Math.Abs(plannedCutFill.CellM - radar.CellM) > tol)
                    throw new ArgumentException("plannedCutFill grid origin, cell size, and dimensions must match radar in PlannedVsActual mode.", nameof(plannedCutFill));
            }

            int vertCap = checked(cellCount * 4);
            int idxCap = checked(cellCount * 12);
            double cell = radar.CellM;
            double half = 0.5 * cell;
            double p5 = radar.AllValidStats != null && double.IsFinite(radar.AllValidStats.P5) ? Math.Abs(radar.AllValidStats.P5) : 0.0;
            double p95 = radar.AllValidStats != null && double.IsFinite(radar.AllValidStats.P95) ? Math.Abs(radar.AllValidStats.P95) : 0.0;
            double maxAbsScale = Math.Max(radar.ThresholdM, Math.Max(p5, p95));
            if (!(maxAbsScale > 0.0)) maxAbsScale = 1.0;

            var pos = new List<Vector3>(vertCap);
            var col = new List<Vector3>(vertCap);
            var idx = new List<uint>(idxCap);

            for (int iy = 0; iy < ny; ++iy) {
                double cy = radar.Y0 + (iy + 0.5) * cell;
                int row = iy * nx;
                for (int ix = 0; ix < nx; ++ix) {
                    int i = row + ix;
                    double z = groundGrid[i];
                    if (!double.IsFinite(z)) continue;
                    RadarChangeClass cls = radar.Classes[i];
                    double dz = radar.DeltaZ[i];
                    Vector3 c;
                    bool isMasked = cls == RadarChangeClass.Masked;

                    if (mode == EarthworksOverlayMode.ChangeClass) {
                        c = cls switch {
                            RadarChangeClass.Cut => new Vector3(0.92f, 0.22f, 0.18f),
                            RadarChangeClass.Fill => new Vector3(0.18f, 0.82f, 0.36f),
                            RadarChangeClass.Stable => new Vector3(0.55f, 0.58f, 0.62f),
                            _ => new Vector3(0.55f, 0.24f, 0.72f)
                        };
                    } else if (mode == EarthworksOverlayMode.SignedDelta) {
                        if (isMasked || !double.IsFinite(dz)) {
                            c = new Vector3(0.55f, 0.24f, 0.72f);
                        } else {
                            float t = (float)Math.Clamp(dz / maxAbsScale, -1.0, 1.0);
                            c = t < 0f
                                ? new Vector3(0.92f, 0.92f * (1f + t), 0.92f * (1f + t))
                                : new Vector3(0.92f * (1f - t), 0.92f * (1f - 0.5f * t), 0.92f);
                        }
                    } else {
                        if (isMasked) {
                            c = new Vector3(0.55f, 0.24f, 0.72f);
                        } else {
                            bool actualCut = cls == RadarChangeClass.Cut;
                            bool actualFill = cls == RadarChangeClass.Fill;
                            bool plannedCut = plannedCutFill != null
                                && double.IsFinite(plannedCutFill.DeltaAt(ix, iy))
                                && plannedCutFill.DeltaAt(ix, iy) > plannedCutFill.OnTargetTolM;
                            if (actualCut && plannedCut) c = new Vector3(0.12f, 0.86f, 0.38f);
                            else if (actualCut) c = new Vector3(0.94f, 0.22f, 0.18f);
                            else if (plannedCut) c = new Vector3(0.16f, 0.52f, 0.96f);
                            else if (actualFill) c = new Vector3(0.96f, 0.68f, 0.14f);
                            else c = new Vector3(0.52f, 0.55f, 0.58f);
                        }
                    }

                    double cx = radar.X0 + (ix + 0.5) * cell;
                    EmitQuad(pos, col, idx, cx - half, cy - half, cx + half, cy + half, z + liftM, c);
                }
            }
            return new SubsurfaceMesh { Positions = pos.ToArray(), Colors = col.ToArray(), Indices = idx.ToArray() };
        }

        static void EmitQuad(List<Vector3> pos, List<Vector3> col, List<uint> idx,
            double x0, double y0, double x1, double y1, double z, Vector3 color)
        {
            if (pos.Count > int.MaxValue - 4)
                throw new OverflowException("Overlay vertex count exceeded Int32 capacity.");
            float fx0 = (float)x0, fy0 = (float)y0, fx1 = (float)x1, fy1 = (float)y1, fz = (float)z;
            if (!float.IsFinite(fx0) || !float.IsFinite(fy0) || !float.IsFinite(fx1) || !float.IsFinite(fy1) || !float.IsFinite(fz))
                return;
            Vector3 c = new Vector3(
                Math.Clamp(float.IsFinite(color.X) ? color.X : 0f, 0f, 1f),
                Math.Clamp(float.IsFinite(color.Y) ? color.Y : 0f, 0f, 1f),
                Math.Clamp(float.IsFinite(color.Z) ? color.Z : 0f, 0f, 1f));
            uint b = (uint)pos.Count;
            pos.Add(new Vector3(fx0, fy0, fz));
            pos.Add(new Vector3(fx1, fy0, fz));
            pos.Add(new Vector3(fx1, fy1, fz));
            pos.Add(new Vector3(fx0, fy1, fz));
            col.Add(c); col.Add(c); col.Add(c); col.Add(c);
            idx.Add(b); idx.Add(b + 1); idx.Add(b + 2);
            idx.Add(b); idx.Add(b + 2); idx.Add(b + 3);
            idx.Add(b); idx.Add(b + 2); idx.Add(b + 1);
            idx.Add(b); idx.Add(b + 3); idx.Add(b + 2);
        }

        static int ComputeClampedAxisCount(double spanM, double cellM)
        {
            double q = spanM / cellM;
            if (!double.IsFinite(q) || q <= 0.0) return 1;
            double rounded = Math.Round(q);
            double nD = Math.Abs(q - rounded) <= 1e-9 * Math.Max(1.0, rounded) ? rounded : Math.Floor(q);
            if (!double.IsFinite(nD) || nD < 1.0) return 1;
            if (nD > int.MaxValue) return int.MaxValue;
            return (int)nD;
        }

        static void ValidateOptions(EarthworksSliceOptions o)
        {
            if (!double.IsFinite(o.CellM) || !(o.CellM > 0.0)) throw new ArgumentOutOfRangeException(nameof(o), "CellM must be finite and > 0.");
            if (o.MaxGridCells < 1 || o.MaxGridCells > 1_000_000) throw new ArgumentOutOfRangeException(nameof(o), "MaxGridCells must be in [1, 1000000].");
            if (!double.IsFinite(o.PushbackCellM) || o.PushbackCellM < 0.0) throw new ArgumentOutOfRangeException(nameof(o), "PushbackCellM must be finite and >= 0.");
            if (o.MaxPushbackColumns < 4 || o.MaxPushbackColumns > 5000) throw new ArgumentOutOfRangeException(nameof(o), "MaxPushbackColumns must be in [4, 5000].");
            if (!double.IsFinite(o.BenchHeightM) || !(o.BenchHeightM > 0.0)) throw new ArgumentOutOfRangeException(nameof(o), "BenchHeightM must be finite and > 0.");
            if (o.BenchCount < 1 || o.BenchCount > 20) throw new ArgumentOutOfRangeException(nameof(o), "BenchCount must be in [1, 20].");
            if (!double.IsFinite(o.BatterDeg) || !(o.BatterDeg > 5.0 && o.BatterDeg < 80.0)) throw new ArgumentOutOfRangeException(nameof(o), "BatterDeg must be in (5, 80).");
            if (!double.IsFinite(o.BermWidthM) || o.BermWidthM < 0.0) throw new ArgumentOutOfRangeException(nameof(o), "BermWidthM must be finite and >= 0.");
            if (!double.IsFinite(o.FinalWallBermM) || o.FinalWallBermM < 0.0) throw new ArgumentOutOfRangeException(nameof(o), "FinalWallBermM must be finite and >= 0.");
            if (!double.IsFinite(o.MiningDirectionDeg)) throw new ArgumentOutOfRangeException(nameof(o), "MiningDirectionDeg must be finite.");
            if (double.IsInfinity(o.FloorZ)) throw new ArgumentOutOfRangeException(nameof(o), "FloorZ must not be infinite.");
            if (!double.IsFinite(o.FloorRadiusFraction) || o.FloorRadiusFraction <= 0.0 || o.FloorRadiusFraction >= 0.45)
                throw new ArgumentOutOfRangeException(nameof(o), "FloorRadiusFraction must be in (0, 0.45).");
            if (!double.IsFinite(o.SyntheticSeamThicknessM) || !(o.SyntheticSeamThicknessM > 0.0))
                throw new ArgumentOutOfRangeException(nameof(o), "SyntheticSeamThicknessM must be finite and > 0.");
            if (!double.IsFinite(o.SyntheticSeamBaseOffsetM) || o.SyntheticSeamBaseOffsetM < 0.0)
                throw new ArgumentOutOfRangeException(nameof(o), "SyntheticSeamBaseOffsetM must be finite and >= 0.");
            if (!double.IsFinite(o.PeriodCutBudgetM3) || o.PeriodCutBudgetM3 < 0.0)
                throw new ArgumentOutOfRangeException(nameof(o), "PeriodCutBudgetM3 must be finite and >= 0.");
            if (o.RevenueFactors == null || o.RevenueFactors.Length == 0)
                throw new ArgumentException("RevenueFactors must be non-empty.", nameof(o));
            if (!double.IsFinite(o.PushbackSlopeDeg) || !(o.PushbackSlopeDeg > 5.0 && o.PushbackSlopeDeg < 80.0))
                throw new ArgumentOutOfRangeException(nameof(o), "PushbackSlopeDeg must be in (5, 80).");
            if (o.MaxPushbackPhases < 1 || o.MaxPushbackPhases > PushbackScheduler.MaxPhasesLimit)
                throw new ArgumentOutOfRangeException(nameof(o), "MaxPushbackPhases out of range.");
            if (!double.IsFinite(o.NoiseBandM) || o.NoiseBandM < 0.0) throw new ArgumentOutOfRangeException(nameof(o), "NoiseBandM must be finite and >= 0.");
            if (o.FixedChangeThresholdM.HasValue && (!double.IsFinite(o.FixedChangeThresholdM.Value) || o.FixedChangeThresholdM.Value < 0.0))
                throw new ArgumentOutOfRangeException(nameof(o), "FixedChangeThresholdM must be finite and >= 0.");
            if (!double.IsFinite(o.VegBuildingThresholdM) || !(o.VegBuildingThresholdM > 0.0)) throw new ArgumentOutOfRangeException(nameof(o), "VegBuildingThresholdM must be finite and > 0.");
            if (!double.IsFinite(o.MaxStableSlopeDeg) || o.MaxStableSlopeDeg <= 0.0 || o.MaxStableSlopeDeg >= 90.0)
                throw new ArgumentOutOfRangeException(nameof(o), "MaxStableSlopeDeg must be in (0, 90).");
            if (!double.IsFinite(o.StableBorderMarginM) || o.StableBorderMarginM < 0.0) throw new ArgumentOutOfRangeException(nameof(o), "StableBorderMarginM must be finite and >= 0.");
            if (!double.IsFinite(o.PassMaxP95AbsM) || o.PassMaxP95AbsM < 0.0) throw new ArgumentOutOfRangeException(nameof(o), "PassMaxP95AbsM must be finite and >= 0.");
            if (!double.IsFinite(o.PartialMaxP95AbsM) || o.PartialMaxP95AbsM < o.PassMaxP95AbsM) throw new ArgumentOutOfRangeException(nameof(o), "PartialMaxP95AbsM must be finite and >= PassMaxP95AbsM.");
            if (!double.IsFinite(o.OnTargetTolM) || o.OnTargetTolM < 0.0) throw new ArgumentOutOfRangeException(nameof(o), "OnTargetTolM must be finite and >= 0.");
            if (!double.IsFinite(o.OverlayLiftM) || o.OverlayLiftM < 0.0) throw new ArgumentOutOfRangeException(nameof(o), "OverlayLiftM must be finite and >= 0.");
        }

        static int ComputeCellCount(double spanM, double cellM, int maxCells, string paramName)
        {
            double q = spanM / cellM;
            if (!double.IsFinite(q) || q <= 0.0)
                throw new ArgumentOutOfRangeException(paramName, "Invalid grid span/cell ratio.");
            double rounded = Math.Round(q);
            double nD = Math.Abs(q - rounded) <= 1e-9 * Math.Max(1.0, rounded) ? rounded : Math.Floor(q);
            if (!double.IsFinite(nD) || nD < 1.0 || nD > maxCells)
                throw new ArgumentOutOfRangeException(paramName, $"Grid dimension {nD} is outside [1, {maxCells}].");
            return (int)nD;
        }
    }
}
