using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Globalization;
using System.IO;
using System.Linq;
using System.Text;
using System.Text.Json;
using System.Text.Json.Serialization;
using System.Text.RegularExpressions;
using g3;
using gs;

namespace LigniteDesktop
{
    /// <summary> Options for headless <see cref="LigniteEvalRunner"/> scorecard evaluation. </summary>
    public sealed class LigniteEvalOptions
    {
        public string Mode { get; init; } = "eval";
        public string Label { get; init; } = "lignite-eval";
        public string GeologyBasis { get; init; } = "synthetic geology (not a real-world mine-plan benchmark)";
        public string EpochAName { get; init; } = "E0";
        public string EpochBName { get; init; } = "E2";
        public double X0 { get; init; }
        public double Y0 { get; init; }
        public double WidthM { get; init; }
        public double HeightM { get; init; }
        public double CellM { get; init; } = 25.0;
        public double NoiseBandM { get; init; } = 0.7;
        public double BulkingFactor { get; init; } = 1.0;
        public int MaxHaulZonesPerSide { get; init; } = 12;
        public bool IncludeHausdorff { get; init; } = true;
        public int HausdorffMaxGridSide { get; init; } = 101;
        public double HausdorffToleranceM { get; init; } = 1e-2;
        public int HausdorffMaxSubdivisions { get; init; } = 200_000;
        public double MaxStableSlopeDeg { get; init; } = 5.0;
        public double StableBorderMarginM { get; init; } = 50.0;
        public double VegBuildingThresholdM { get; init; } = 1.0;
        public double? RadarFixedThresholdM { get; init; }
        public double RadarPassMaxP95AbsM { get; init; } = 1.5;
        public double RadarPartialMaxP95AbsM { get; init; } = 3.0;
        public double RadarPassMaxAbsMedianM { get; init; } = 0.25;
        public double RadarPassMinShareWithinNoise { get; init; } = 0.75;
        public long MaxCells { get; init; } = 25_000_000L;
        public bool RequireNonCircularDesign { get; init; } = true;

        /// <summary> Optional exact-dig counters from a simulation run or <see cref="BooleanHealthLog"/>. </summary>
        public int ExactDigTotalCuts { get; init; }
        public int ExactDigFallbacks { get; init; }
        public string ExactDigSource { get; init; } = "not-run";
        public int HealthCalls { get; init; }
        public int HealthClean { get; init; }
        public int HealthRefused { get; init; }
        public int HealthNotClean { get; init; }
    }

    public sealed class EvalDomainInfo
    {
        public double X0 { get; init; }
        public double Y0 { get; init; }
        public double WidthM { get; init; }
        public double HeightM { get; init; }
        public double CellM { get; init; }
        public int Nx { get; init; }
        public int Ny { get; init; }
        public int TotalCells { get; init; }
        public int ValidSharedCells { get; init; }
        public int MissingE0Cells { get; init; }
        public int MissingDesignCells { get; init; }
        public int MissingE2Cells { get; init; }
    }

    public sealed class EvalVolumeSummary
    {
        /// <summary> Material removed (<c>E0 &gt; target</c>), m³. </summary>
        public double CutM3 { get; init; }
        /// <summary> Material added (<c>target &gt; E0</c>), m³. </summary>
        public double FillM3 { get; init; }
        /// <summary> Net volume change (<c>FillM3 - CutM3</c>), m³ (matches <c>target - E0</c>). </summary>
        public double NetM3 { get; init; }
        public double MaxCutM { get; init; }
        public double MaxFillM { get; init; }
    }

    public sealed class EvalComparisonMetrics
    {
        public double NoiseBandM { get; init; }
        public double DesignCutIoU { get; init; }
        public double DesignCutIoURaw { get; init; }
        public double BaselineE0VsE2RmsM { get; init; }
        public double DesignVsE2RmsM { get; init; }
        public double DesignVsE2MaxAbsM { get; init; }
        public double RmsGainVsE0Fraction { get; init; }
        public bool HausdorffComputed { get; init; }
        public string HausdorffMethod { get; init; } = "";
        public int HausdorffGridNx { get; init; }
        public int HausdorffGridNy { get; init; }
        public double HausdorffCellM { get; init; }
        public double HausdorffLowerM { get; init; }
        public double HausdorffUpperM { get; init; }
        public bool HausdorffConverged { get; init; }
        public int HausdorffSubdivisions { get; init; }
    }

    public sealed class EvalRadarMetrics
    {
        public string MaskName { get; init; } = "none";
        public double ThresholdM { get; init; }
        public double MaskedFraction { get; init; }
        public string Verdict { get; init; } = "";
        public int AllValidCount { get; init; }
        public double AllValidP5M { get; init; }
        public double AllValidMedianM { get; init; }
        public double AllValidP95M { get; init; }
        public double AllValidP95AbsM { get; init; }
        public double AllValidMadSigmaM { get; init; }
        public int StableCount { get; init; }
        public double StableP5M { get; init; }
        public double StableMedianM { get; init; }
        public double StableP95M { get; init; }
        public double StableP95AbsM { get; init; }
        public double StableMadSigmaM { get; init; }
        public double RadarCutM3 { get; init; }
        public double RadarFillM3 { get; init; }
        public double RadarNetM3 { get; init; }
    }

    public sealed class EvalHaulMetrics
    {
        public int GroupCells { get; init; }
        public double BulkingFactor { get; init; }
        public double EffectiveCutM3 { get; init; }
        public double FillDemandM3 { get; init; }
        public double AllocatedM3 { get; init; }
        public double SpoilM3 { get; init; }
        public double BorrowM3 { get; init; }
        public double PureHaulWork { get; init; }
        public double SpoilCost { get; init; }
        public double BorrowCost { get; init; }
        public double TotalHaulWork { get; init; }
        public double MeanHaulDistanceM { get; init; }
        public int AugmentationCount { get; init; }
        public long TotalRelaxations { get; init; }
    }

    public sealed class EvalExactDigMetrics
    {
        public string Source { get; init; } = "not-run";
        public int TotalCuts { get; init; }
        public int Fallbacks { get; init; }
        public double FallbackRate { get; init; }
        public int HealthCalls { get; init; }
        public int HealthClean { get; init; }
        public int HealthRefused { get; init; }
        public int HealthNotClean { get; init; }
    }

    public sealed class EvalRuntimeMs
    {
        public double DesignCutFillMs { get; init; }
        public double ComparisonIoUMs { get; init; }
        public double HausdorffMs { get; init; }
        public double RadarMs { get; init; }
        public double MassHaulMs { get; init; }
        public double TotalMs { get; init; }
    }

    public sealed class EvalCanaryCheck
    {
        public bool Executed { get; init; }
        public bool Passed { get; init; }
        public string Detail { get; init; } = "";
        public double CutErrorM3 { get; init; }
        public double FillErrorM3 { get; init; }
        public double IoU { get; init; }
        public double HausdorffUpperM { get; init; }
        public double StableP95AbsM { get; init; }
        public double HaulWorkError { get; init; }
    }

    /// <summary>
    /// Deterministic headless evaluation scorecard for the Lignite demo (JSON + Markdown).
    /// All outputs are non-certified diagnostics; subsurface geology defaults to synthetic geology.
    /// </summary>
    public sealed class LigniteEvalScorecard
    {
        public string SchemaVersion { get; init; } = "1.0";
        public string Mode { get; init; } = "eval";
        public string Label { get; init; } = "";
        public string GeologyBasis { get; init; } = "";
        public string Disclaimer { get; init; } = "NON-CERTIFIED diagnostic scorecard; default subsurface geology is synthetic geology.";
        public string EpochAName { get; init; } = "E0";
        public string EpochBName { get; init; } = "E2";
        public bool DeclaredNonCircular { get; init; }
        public EvalDomainInfo Domain { get; init; }
        public EvalVolumeSummary DesignVolumes { get; init; }
        public EvalVolumeSummary ActualVolumes { get; init; }
        public EvalComparisonMetrics VsEpochB { get; init; }
        public EvalRadarMetrics Radar { get; init; }
        public EvalHaulMetrics MassHaul { get; init; }
        public EvalExactDigMetrics ExactDig { get; init; }
        public EvalRuntimeMs RuntimeMs { get; init; }
        public EvalCanaryCheck Canary { get; init; }

        static readonly JsonSerializerOptions JsonOpts = new JsonSerializerOptions
        {
            WriteIndented = true,
            NumberHandling = JsonNumberHandling.AllowNamedFloatingPointLiterals,
            PropertyNamingPolicy = JsonNamingPolicy.CamelCase
        };

        public string ToJson() => JsonSerializer.Serialize(this, JsonOpts);

        public string ToMarkdown()
        {
            var ci = CultureInfo.InvariantCulture;
            var sb = new StringBuilder();
            sb.AppendLine($"# Lignite Eval Scorecard — {Label}");
            sb.AppendLine();
            sb.AppendLine($"- **Schema:** `{SchemaVersion}` · **Mode:** `{Mode}` · **Epochs:** `{EpochAName}` → `{EpochBName}`");
            sb.AppendLine($"- **Geology:** {GeologyBasis}");
            sb.AppendLine($"- **Non-circular design declared:** `{DeclaredNonCircular}`");
            sb.AppendLine($"- **Domain:** `{Domain.Nx}×{Domain.Ny}` @ `{Domain.CellM.ToString("F2", ci)} m` (origin `{Domain.X0.ToString("F1", ci)}, {Domain.Y0.ToString("F1", ci)}`, size `{Domain.WidthM.ToString("F1", ci)}×{Domain.HeightM.ToString("F1", ci)} m`, valid shared `{Domain.ValidSharedCells}/{Domain.TotalCells}`)");
            sb.AppendLine($"- **Disclaimer:** {Disclaimer}");
            if (Canary != null && Canary.Executed)
            {
                sb.AppendLine($"- **Canary:** **{(Canary.Passed ? "PASS" : "FAIL")}** — {Canary.Detail}");
            }
            sb.AppendLine();

            sb.AppendLine("## Metrics");
            sb.AppendLine();
            sb.AppendLine("| Metric | Value |");
            sb.AppendLine("|---|---|");
            sb.AppendLine(string.Format(ci, "| Design cut / fill / net (`E0→D`) | `{0:F0}` / `{1:F0}` / `{2:F0}` m³ |", DesignVolumes.CutM3, DesignVolumes.FillM3, DesignVolumes.NetM3));
            sb.AppendLine(string.Format(ci, "| Actual cut / fill / net (`{0}→{1}`) | `{2:F0}` / `{3:F0}` / `{4:F0}` m³ |", EpochAName, EpochBName, ActualVolumes.CutM3, ActualVolumes.FillM3, ActualVolumes.NetM3));
            sb.AppendLine(string.Format(ci, "| Cut IoU vs `{0}` (±`{1:F2}` m) | `{2:F4}` (raw `{3:F4}`) |", EpochBName, VsEpochB.NoiseBandM, VsEpochB.DesignCutIoU, VsEpochB.DesignCutIoURaw));
            sb.AppendLine(string.Format(ci, "| RMS `D vs {0}` / `{1} vs {0}` | `{2:F3}` m / `{3:F3}` m (gain `{4:F1}%`) |", EpochBName, EpochAName, VsEpochB.DesignVsE2RmsM, VsEpochB.BaselineE0VsE2RmsM, VsEpochB.RmsGainVsE0Fraction * 100.0));
            sb.AppendLine(string.Format(ci, "| Vertical max \\|dz\\| `D vs {0}` | `{1:F3}` m |", EpochBName, VsEpochB.DesignVsE2MaxAbsM));
            if (VsEpochB.HausdorffComputed)
                sb.AppendLine(string.Format(ci, "| Hausdorff `D vs {0}` (`{1}`, `{2}×{3}` @ `{4:F1}` m) | `[{5:F4}, {6:F4}]` m (converged=`{7}`) |", EpochBName, VsEpochB.HausdorffMethod, VsEpochB.HausdorffGridNx, VsEpochB.HausdorffGridNy, VsEpochB.HausdorffCellM, VsEpochB.HausdorffLowerM, VsEpochB.HausdorffUpperM, VsEpochB.HausdorffConverged));
            else
                sb.AppendLine(string.Format(ci, "| Hausdorff `D vs {0}` | not computed (`{1}`) |", EpochBName, VsEpochB.HausdorffMethod));
            sb.AppendLine(string.Format(ci, "| Radar all-valid `p5` / `p95` / `p95\\|dz\\|` | `{0:F3}` / `{1:F3}` / `{2:F3}` m (`n={3}`) |", Radar.AllValidP5M, Radar.AllValidP95M, Radar.AllValidP95AbsM, Radar.AllValidCount));
            sb.AppendLine(string.Format(ci, "| Radar stable `p5` / `p95` / `p95\\|dz\\|` | `{0:F3}` / `{1:F3}` / `{2:F3}` m (`n={3}`, verdict=`{4}`) |", Radar.StableP5M, Radar.StableP95M, Radar.StableP95AbsM, Radar.StableCount, Radar.Verdict));
            sb.AppendLine(string.Format(ci, "| Mass haul work (pure / total) | `{0:F0}` / `{1:F0}` (mean `{2:F1}` m, alloc `{3:F0}` m³, spoil `{4:F0}` m³, borrow `{5:F0}` m³) |", MassHaul.PureHaulWork, MassHaul.TotalHaulWork, MassHaul.MeanHaulDistanceM, MassHaul.AllocatedM3, MassHaul.SpoilM3, MassHaul.BorrowM3));
            sb.AppendLine(string.Format(ci, "| Exact-dig fallbacks (`{0}`) | `{1}` / `{2}` (`{3:F2}%`) |", ExactDig.Source, ExactDig.Fallbacks, ExactDig.TotalCuts, ExactDig.FallbackRate * 100.0));
            sb.AppendLine(string.Format(ci, "| Runtime total | `{0:F1}` ms (cutFill `{1:F1}`, IoU `{2:F1}`, Hausdorff `{3:F1}`, radar `{4:F1}`, haul `{5:F1}`) |", RuntimeMs.TotalMs, RuntimeMs.DesignCutFillMs, RuntimeMs.ComparisonIoUMs, RuntimeMs.HausdorffMs, RuntimeMs.RadarMs, RuntimeMs.MassHaulMs));
            sb.AppendLine();
            sb.AppendLine("*Sign convention:* `CutM3` = material removed (`E0 > target`), `FillM3` = material added (`target > E0`), `NetM3 = FillM3 - CutM3`.");
            return sb.ToString();
        }

        public void WriteOutputs(string jsonPath, string markdownPath)
        {
            if (!string.IsNullOrWhiteSpace(jsonPath))
                WriteTextAtomic(jsonPath, ToJson());
            if (!string.IsNullOrWhiteSpace(markdownPath))
                WriteTextAtomic(markdownPath, ToMarkdown());
        }

        static void WriteTextAtomic(string path, string content)
        {
            string full = Path.GetFullPath(path);
            string dir = Path.GetDirectoryName(full);
            if (!string.IsNullOrEmpty(dir))
                Directory.CreateDirectory(dir);
            string tmp = $"{full}.tmp.{Environment.ProcessId}.{Guid.NewGuid():N}";
            try
            {
                File.WriteAllText(tmp, content, new UTF8Encoding(encoderShouldEmitUTF8Identifier: false));
                File.Move(tmp, full, overwrite: true);
            }
            catch
            {
                try { if (File.Exists(tmp)) File.Delete(tmp); } catch { }
                throw;
            }
        }
    }

    /// <summary> Procedural canary scenario with exact analytical expected values. </summary>
    public sealed class LigniteEvalCanaryScenario
    {
        public double X0 { get; init; }
        public double Y0 { get; init; }
        public double Z0 { get; init; }
        public double WidthM { get; init; } = 1000.0;
        public double HeightM { get; init; } = 1000.0;
        public double CellM { get; init; } = 25.0;
        public Func<double, double, double> E0 { get; init; }
        public DesignSurface Design { get; init; }
        public Func<double, double, double> E2 { get; init; }
        public double ExpectedCutM3 { get; init; }
        public double ExpectedFillM3 { get; init; }
        public double ExpectedNetM3 { get; init; }
        public double ExpectedIoU { get; init; } = 1.0;
        public double ExpectedHausdorffM { get; init; }
        public double ExpectedStableP95AbsM { get; init; }
        public double ExpectedPureHaulWork { get; init; }
    }

    /// <summary> Headless runner producing <see cref="LigniteEvalScorecard"/> results. </summary>
    public static class LigniteEvalRunner
    {
        static readonly Regex ForbiddenEpochPattern = new Regex(
            @"(?<![a-z0-9])e[123](?![a-z0-9])|(?<!\d)(?:2023|2024|2025)(?!\d)|bdom|ndom",
            RegexOptions.IgnoreCase | RegexOptions.Compiled);

        /// <summary>
        /// Builds the canonical 1×1 km flat terrain canary with a 400×400×10 m cut box and 200×200×5 m fill pad.
        /// <paramref name="cellM"/> must divide 100 m cleanly and align macro-haul blocks to 100 m (20, 25, or 50 m).
        /// </summary>
        public static LigniteEvalCanaryScenario BuildCanaryScenario(double x0 = 0.0, double y0 = 0.0, double z0 = 100.0, double cellM = 25.0)
        {
            if (!double.IsFinite(x0) || !double.IsFinite(y0) || !double.IsFinite(z0))
                throw new ArgumentOutOfRangeException(nameof(x0), "Canary origin must be finite.");
            if (!double.IsFinite(cellM) || !(cellM > 0.0))
                throw new ArgumentOutOfRangeException(nameof(cellM));

            const double w = 1000.0, h = 1000.0;
            double per100 = 100.0 / cellM;
            double per100Rounded = Math.Round(per100);
            if (cellM > 50.0 || Math.Abs(per100 - per100Rounded) > 1e-9)
                throw new ArgumentOutOfRangeException(nameof(cellM), $"Canary cellM={cellM} must divide 100 m cleanly and be <= 50 m (e.g. 20, 25, or 50).");
            int nxCanary = checked((int)Math.Round(w / cellM));
            int nyCanary = checked((int)Math.Round(h / cellM));
            int groupCells = ChooseGroupCells(nxCanary, nyCanary, 12);
            double blockM = groupCells * cellM;
            if (Math.Abs(blockM - 100.0) > 1e-9)
                throw new ArgumentOutOfRangeException(nameof(cellM), $"Canary cellM={cellM} produces {blockM:F2} m haul blocks; expected 100 m alignment (use 20, 25, or 50).");

            Func<double, double, double> e0 = (x, y) => z0;
            Func<double, double, double> target = (x, y) =>
            {
                double lx = x - x0, ly = y - y0;
                if (lx >= 200.0 && lx < 600.0 && ly >= 200.0 && ly < 600.0)
                    return z0 - 10.0; // 400 * 400 * 10 = 1,600,000 m3 cut
                if (lx >= 700.0 && lx < 900.0 && ly >= 200.0 && ly < 400.0)
                    return z0 + 5.0;  // 200 * 200 * 5 = 200,000 m3 fill
                return z0;
            };
            var design = DesignSurface.FromFunction(
                target,
                kind: DesignSurfaceKind.Mixed,
                existingZ: e0,
                name: "Canary_BoxCutAndPad",
                baseEpochName: "E0",
                floorZ: z0 - 10.0);

            double expectedCut = 400.0 * 400.0 * 10.0;
            double expectedFill = 200.0 * 200.0 * 5.0;
            // Independent analytical transportation optimum for 100x100 m macro-blocks:
            // Two closest cut blocks (550,250) and (550,350), each 100,000 m3, supply the four 50,000 m3 fill blocks
            // at (750,250), (850,250) (distances 200 m, 300 m) and (750,350), (850,350) (distances 200 m, 300 m).
            double expectedHaulWork = 2.0 * (50_000.0 * 200.0 + 50_000.0 * 300.0); // 50,000,000.0 (mean 250.0 m)

            return new LigniteEvalCanaryScenario
            {
                X0 = x0,
                Y0 = y0,
                Z0 = z0,
                WidthM = w,
                HeightM = h,
                CellM = cellM,
                E0 = e0,
                Design = design,
                E2 = target,
                ExpectedCutM3 = expectedCut,
                ExpectedFillM3 = expectedFill,
                ExpectedNetM3 = expectedFill - expectedCut,
                ExpectedIoU = 1.0,
                ExpectedHausdorffM = 0.0,
                ExpectedStableP95AbsM = 0.0,
                ExpectedPureHaulWork = expectedHaulWork
            };
        }

        /// <summary> Evaluates the scorecard on arbitrary epoch callbacks and a rule-based <see cref="DesignSurface"/>. </summary>
        public static LigniteEvalScorecard Evaluate(
            Func<double, double, double> e0,
            DesignSurface design,
            Func<double, double, double> e2,
            LigniteEvalOptions options,
            Func<double, double, double> aboveGroundMask = null,
            Func<double, double, bool> excludeFromStableMask = null,
            BooleanHealthLog healthLog = null,
            EvalCanaryCheck canary = null)
        {
            if (e0 == null) throw new ArgumentNullException(nameof(e0));
            if (design == null) throw new ArgumentNullException(nameof(design));
            if (e2 == null) throw new ArgumentNullException(nameof(e2));
            if (options == null) throw new ArgumentNullException(nameof(options));
            ValidateOptions(options);

            if (healthLog != null && (options.ExactDigTotalCuts > 0 || options.ExactDigFallbacks > 0))
                throw new ArgumentException("Pass either healthLog or non-zero ExactDigTotalCuts/ExactDigFallbacks, not both.", nameof(healthLog));

            bool declaredNonCircular = CheckNonCircularity(design, options.RequireNonCircularDesign);
            var swTotal = Stopwatch.StartNew();

            double x0 = options.X0, y0 = options.Y0;
            double x1 = x0 + options.WidthM, y1 = y0 + options.HeightM;
            double cellM = options.CellM;
            int nx = ComputeCellCount(options.WidthM, cellM, options.MaxCells);
            int ny = ComputeCellCount(options.HeightM, cellM, options.MaxCells);
            long totalCellsL = (long)nx * ny;
            if (totalCellsL > options.MaxCells)
                throw new ArgumentOutOfRangeException(nameof(options), $"Grid {nx}×{ny} ({totalCellsL}) exceeds MaxCells ({options.MaxCells}).");
            int totalCells = (int)totalCellsL;

            // Sample once on the exact shared finite mask of (E0, D, E2).
            var sw = Stopwatch.StartNew();
            var e0Arr = new double[totalCells];
            var dArr = new double[totalCells];
            var e2Arr = new double[totalCells];
            int missE0 = 0, missD = 0, missE2 = 0, validShared = 0;

            for (int iy = 0; iy < ny; ++iy)
            {
                double y = y0 + (iy + 0.5) * cellM;
                int row = iy * nx;
                for (int ix = 0; ix < nx; ++ix)
                {
                    double x = x0 + (ix + 0.5) * cellM;
                    int idx = row + ix;
                    double v0 = e0(x, y);
                    double vd = design.TargetZ(x, y);
                    double v2 = e2(x, y);
                    bool f0 = double.IsFinite(v0), fd = double.IsFinite(vd), f2 = double.IsFinite(v2);
                    if (!f0) ++missE0;
                    if (!fd) ++missD;
                    if (!f2) ++missE2;
                    if (f0 && fd && f2)
                    {
                        e0Arr[idx] = v0;
                        dArr[idx] = vd;
                        e2Arr[idx] = v2;
                        ++validShared;
                    }
                    else
                    {
                        e0Arr[idx] = double.NaN;
                        dArr[idx] = double.NaN;
                        e2Arr[idx] = double.NaN;
                    }
                }
            }

            CutFillGrid MakeGrid(double[] cur, double[] tgt)
            {
                double SampleArr(double[] arr, double x, double y)
                {
                    int ix = Math.Clamp((int)Math.Floor((x - x0) / cellM), 0, nx - 1);
                    int iy = Math.Clamp((int)Math.Floor((y - y0) / cellM), 0, ny - 1);
                    return arr[iy * nx + ix];
                }
                // Pad upper bound by a quarter cell so floating-point rounding never truncates nx or ny inside CutFillGrid.Compute.
                double x1Pad = x0 + (nx + 0.25) * cellM;
                double y1Pad = y0 + (ny + 0.25) * cellM;
                return CutFillGrid.Compute(
                    (x, y) => SampleArr(cur, x, y),
                    (x, y) => SampleArr(tgt, x, y),
                    x0, y0, x1Pad, y1Pad, cellM, options.NoiseBandM);
            }

            var designGrid = MakeGrid(e0Arr, dArr);
            var actualGrid = MakeGrid(e0Arr, e2Arr);
            double cutFillMs = sw.Elapsed.TotalMilliseconds;

            // IoU and RMS vs EpochB (2025)
            sw.Restart();
            double iouBand = CutFillGrid.CutVolumeIoU(designGrid, actualGrid, options.NoiseBandM);
            double iouRaw = CutFillGrid.CutVolumeIoU(designGrid, actualGrid, 0.0);
            var (baseRms, _) = ComputeRmsAndMaxAbs(e0Arr, e2Arr);
            var (desRms, desMaxAbs) = ComputeRmsAndMaxAbs(dArr, e2Arr);
            double rmsGain = (double.IsFinite(baseRms) && baseRms > 0.0 && double.IsFinite(desRms))
                ? (baseRms - desRms) / baseRms
                : (baseRms == 0.0 && desRms == 0.0 ? 0.0 : double.NaN);
            double iouMs = sw.Elapsed.TotalMilliseconds;

            // Hausdorff vs EpochB (2025) on triangulated heightfields (deterministically downsampled when large)
            sw.Restart();
            bool hComputed = false;
            string hMethod = options.IncludeHausdorff ? "MeshHausdorffDistance" : "disabled";
            int hNx = 0, hNy = 0, hSubs = 0;
            double hCellM = 0.0, hLo = double.NaN, hHi = double.NaN;
            bool hConv = false;
            if (options.IncludeHausdorff)
            {
                int stride = 1;
                int maxSide = Math.Max(2, options.HausdorffMaxGridSide);
                while ((nx + stride - 1) / stride > maxSide || (ny + stride - 1) / stride > maxSide)
                    ++stride;

                var meshD = BuildHeightfieldMesh(dArr, nx, ny, x0, y0, cellM, stride, out hNx, out hNy, out hCellM);
                var meshE2 = BuildHeightfieldMesh(e2Arr, nx, ny, x0, y0, cellM, stride, out _, out _, out _);
                if (meshD.TriangleCount > 0 && meshE2.TriangleCount > 0)
                {
                    var hd = new MeshHausdorffDistance(meshD, meshE2)
                    {
                        Symmetric = true,
                        Tolerance = options.HausdorffToleranceM,
                        MaxSubdivisions = options.HausdorffMaxSubdivisions
                    };
                    if (hd.Compute())
                    {
                        hComputed = true;
                        hLo = hd.LowerBound;
                        hHi = hd.UpperBound;
                        hConv = hd.Converged;
                        hSubs = hd.Subdivisions;
                        hMethod = stride == 1 ? "MeshHausdorffDistance" : $"MeshHausdorffDistance(stride={stride})";
                    }
                    else
                    {
                        hMethod = "compute-failed";
                    }
                }
                else
                {
                    hMethod = "no-valid-triangles";
                }
            }
            double hausdorffMs = sw.Elapsed.TotalMilliseconds;

            // Radar p5 / p95 / p95|dz| on EpochA -> EpochB (via SurfaceChangeRadar)
            sw.Restart();
            SurfaceChangeRadarOptions BuildRadarOpts(double? fixedThresholdM) => new SurfaceChangeRadarOptions
            {
                EpochAName = options.EpochAName,
                EpochBName = options.EpochBName,
                MaskName = aboveGroundMask != null ? "bdom-above-ground" : "none",
                MinNoiseM = options.NoiseBandM,
                FixedThresholdM = fixedThresholdM,
                MaxStableSlopeDeg = options.MaxStableSlopeDeg,
                StableBorderMarginM = options.StableBorderMarginM,
                VegBuildingThresholdM = options.VegBuildingThresholdM,
                PassMaxP95AbsM = options.RadarPassMaxP95AbsM,
                PartialMaxP95AbsM = options.RadarPartialMaxP95AbsM,
                PassMaxAbsMedianM = options.RadarPassMaxAbsMedianM,
                PassMinShareWithinNoise = options.RadarPassMinShareWithinNoise
            };
            double? initialFixed = options.RadarFixedThresholdM ?? (validShared == 0 ? options.NoiseBandM : (double?)null);
            SurfaceChangeRadarResult radar;
            try
            {
                radar = SurfaceChangeRadar.Compare(
                    e0, e2, x0, y0, options.WidthM, options.HeightM, cellM,
                    options: BuildRadarOpts(initialFixed),
                    aboveGroundMask: aboveGroundMask,
                    excludeFromStableMask: excludeFromStableMask);
            }
            catch (InvalidOperationException ex) when (initialFixed == null && ex.Message.Contains("0 valid cells", StringComparison.Ordinal))
            {
                // Finite domain with no qualifying stable-ground cells (e.g. narrow window or steep uniform slope):
                // fall back to NoiseBandM so radar reports honest NotEvaluated / StableCount=0 instead of crashing.
                radar = SurfaceChangeRadar.Compare(
                    e0, e2, x0, y0, options.WidthM, options.HeightM, cellM,
                    options: BuildRadarOpts(options.NoiseBandM),
                    aboveGroundMask: aboveGroundMask,
                    excludeFromStableMask: excludeFromStableMask);
            }
            double radarMs = sw.Elapsed.TotalMilliseconds;

            // Mass haul work from design cut/fill grid
            sw.Restart();
            int groupCells = ChooseGroupCells(nx, ny, options.MaxHaulZonesPerSide);
            var haul = MassHaulBalance.FromCutFillGrid(designGrid, groupCells: groupCells, bulkingFactor: options.BulkingFactor);
            double haulMs = sw.Elapsed.TotalMilliseconds;

            // Exact-dig fallback accounting (either supplied health log or CLI/caller counts, never mixed)
            int digTotal = options.ExactDigTotalCuts;
            int digFallbacks = options.ExactDigFallbacks;
            string digSource = options.ExactDigSource;
            int hCalls = options.HealthCalls, hClean = options.HealthClean, hRefused = options.HealthRefused, hNotClean = options.HealthNotClean;
            if (healthLog != null)
            {
                var hs = healthLog.Summarize();
                hCalls = hs.Calls;
                hClean = hs.Clean;
                hRefused = hs.Refused;
                hNotClean = hs.NotClean;
                digTotal = hs.Calls;
                digFallbacks = hs.Refused + hs.NotClean;
                digSource = "health-log";
            }

            double totalMs = swTotal.Elapsed.TotalMilliseconds;
            var allStats = radar.AllValidStats;
            var stStats = radar.StableGroundStats;

            return new LigniteEvalScorecard
            {
                Mode = options.Mode,
                Label = options.Label,
                GeologyBasis = options.GeologyBasis,
                EpochAName = options.EpochAName,
                EpochBName = options.EpochBName,
                DeclaredNonCircular = declaredNonCircular,
                Domain = new EvalDomainInfo
                {
                    X0 = x0, Y0 = y0, WidthM = options.WidthM, HeightM = options.HeightM, CellM = cellM,
                    Nx = nx, Ny = ny, TotalCells = totalCells, ValidSharedCells = validShared,
                    MissingE0Cells = missE0, MissingDesignCells = missD, MissingE2Cells = missE2
                },
                DesignVolumes = new EvalVolumeSummary
                {
                    CutM3 = designGrid.CutM3,
                    FillM3 = designGrid.FillM3,
                    NetM3 = designGrid.FillM3 - designGrid.CutM3,
                    MaxCutM = designGrid.MaxCutM,
                    MaxFillM = designGrid.MaxFillM
                },
                ActualVolumes = new EvalVolumeSummary
                {
                    CutM3 = actualGrid.CutM3,
                    FillM3 = actualGrid.FillM3,
                    NetM3 = actualGrid.FillM3 - actualGrid.CutM3,
                    MaxCutM = actualGrid.MaxCutM,
                    MaxFillM = actualGrid.MaxFillM
                },
                VsEpochB = new EvalComparisonMetrics
                {
                    NoiseBandM = options.NoiseBandM,
                    DesignCutIoU = iouBand,
                    DesignCutIoURaw = iouRaw,
                    BaselineE0VsE2RmsM = baseRms,
                    DesignVsE2RmsM = desRms,
                    DesignVsE2MaxAbsM = desMaxAbs,
                    RmsGainVsE0Fraction = rmsGain,
                    HausdorffComputed = hComputed,
                    HausdorffMethod = hMethod,
                    HausdorffGridNx = hNx,
                    HausdorffGridNy = hNy,
                    HausdorffCellM = hCellM,
                    HausdorffLowerM = hLo,
                    HausdorffUpperM = hHi,
                    HausdorffConverged = hConv,
                    HausdorffSubdivisions = hSubs
                },
                Radar = new EvalRadarMetrics
                {
                    MaskName = radar.MaskName,
                    ThresholdM = radar.ThresholdM,
                    MaskedFraction = radar.MaskedFraction,
                    Verdict = radar.MaskVerdict.ToString(),
                    AllValidCount = allStats.Count,
                    AllValidP5M = allStats.P5,
                    AllValidMedianM = allStats.Median,
                    AllValidP95M = allStats.P95,
                    AllValidP95AbsM = allStats.P95Abs,
                    AllValidMadSigmaM = allStats.MadSigma,
                    StableCount = stStats.Count,
                    StableP5M = stStats.P5,
                    StableMedianM = stStats.Median,
                    StableP95M = stStats.P95,
                    StableP95AbsM = stStats.P95Abs,
                    StableMadSigmaM = stStats.MadSigma,
                    RadarCutM3 = radar.CutVolumeM3,
                    RadarFillM3 = radar.FillVolumeM3,
                    RadarNetM3 = radar.NetVolumeM3
                },
                MassHaul = new EvalHaulMetrics
                {
                    GroupCells = groupCells,
                    BulkingFactor = haul.BulkingFactor,
                    EffectiveCutM3 = haul.TotalEffectiveCutM3,
                    FillDemandM3 = haul.TotalFillM3,
                    AllocatedM3 = haul.AllocatedM3,
                    SpoilM3 = haul.SpoilM3,
                    BorrowM3 = haul.BorrowM3,
                    PureHaulWork = haul.PureHaulWork,
                    SpoilCost = haul.SpoilCost,
                    BorrowCost = haul.BorrowCost,
                    TotalHaulWork = haul.TotalHaulWork,
                    MeanHaulDistanceM = haul.MeanHaulDistance,
                    AugmentationCount = haul.AugmentationCount,
                    TotalRelaxations = haul.TotalRelaxations
                },
                ExactDig = new EvalExactDigMetrics
                {
                    Source = digSource,
                    TotalCuts = digTotal,
                    Fallbacks = digFallbacks,
                    FallbackRate = digTotal > 0 ? (double)digFallbacks / digTotal : 0.0,
                    HealthCalls = hCalls,
                    HealthClean = hClean,
                    HealthRefused = hRefused,
                    HealthNotClean = hNotClean
                },
                RuntimeMs = new EvalRuntimeMs
                {
                    DesignCutFillMs = cutFillMs,
                    ComparisonIoUMs = iouMs,
                    HausdorffMs = hausdorffMs,
                    RadarMs = radarMs,
                    MassHaulMs = haulMs,
                    TotalMs = totalMs
                },
                Canary = canary
            };
        }

        /// <summary> Runs the built-in procedural canary and verifies all metrics against exact analytical values. </summary>
        public static (LigniteEvalScorecard Scorecard, EvalCanaryCheck Check) RunCanary(
            double x0 = 0.0, double y0 = 0.0, double z0 = 100.0, double cellM = 25.0,
            double volTolM3 = 1e-3, double metricTol = 1e-2)
        {
            var c = BuildCanaryScenario(x0, y0, z0, cellM);
            var opts = new LigniteEvalOptions
            {
                Mode = "canary",
                Label = "procedural-canary-box-and-pad",
                GeologyBasis = "procedural canary (flat terrain, analytical cut box + fill pad)",
                EpochAName = "E0_Canary",
                EpochBName = "E2_Canary",
                X0 = c.X0,
                Y0 = c.Y0,
                WidthM = c.WidthM,
                HeightM = c.HeightM,
                CellM = c.CellM,
                NoiseBandM = 0.0,
                HausdorffToleranceM = 1e-3,
                ExactDigSource = "canary-none"
            };

            // Exclude the known active cut/fill boxes from the stable-ground mask so stable ground is strictly undisturbed.
            Func<double, double, bool> excludeActive = (x, y) =>
            {
                double lx = x - c.X0, ly = y - c.Y0;
                bool inCut = lx >= 175.0 && lx <= 625.0 && ly >= 175.0 && ly <= 625.0;
                bool inFill = lx >= 675.0 && lx <= 925.0 && ly >= 175.0 && ly <= 425.0;
                return inCut || inFill;
            };

            var card = Evaluate(c.E0, c.Design, c.E2, opts, excludeFromStableMask: excludeActive);
            double cutErr = Math.Abs(card.DesignVolumes.CutM3 - c.ExpectedCutM3);
            double fillErr = Math.Abs(card.DesignVolumes.FillM3 - c.ExpectedFillM3);
            double haulErr = Math.Abs(card.MassHaul.PureHaulWork - c.ExpectedPureHaulWork);
            double hUpper = card.VsEpochB.HausdorffUpperM;
            double p95Abs = card.Radar.StableP95AbsM;

            var reasons = new List<string>();
            if (cutErr > volTolM3) reasons.Add($"cutErr={cutErr:F4} > {volTolM3}");
            if (fillErr > volTolM3) reasons.Add($"fillErr={fillErr:F4} > {volTolM3}");
            if (Math.Abs(card.VsEpochB.DesignCutIoU - c.ExpectedIoU) > 1e-9) reasons.Add($"IoU={card.VsEpochB.DesignCutIoU:F6}");
            if (!card.VsEpochB.HausdorffComputed || !double.IsFinite(hUpper) || hUpper > metricTol) reasons.Add($"Hausdorff={hUpper:F4}");
            if (!double.IsFinite(p95Abs) || p95Abs > metricTol) reasons.Add($"stableP95Abs={p95Abs:F4}");
            if (haulErr > volTolM3) reasons.Add($"haulErr={haulErr:F4}");

            var check = new EvalCanaryCheck
            {
                Executed = true,
                Passed = reasons.Count == 0,
                Detail = reasons.Count == 0
                    ? "Exact match to analytical cut/fill/net, IoU=1.0, Hausdorff=0.0, stable p95|dz|=0.0, haul work."
                    : string.Join("; ", reasons),
                CutErrorM3 = cutErr,
                FillErrorM3 = fillErr,
                IoU = card.VsEpochB.DesignCutIoU,
                HausdorffUpperM = hUpper,
                StableP95AbsM = p95Abs,
                HaulWorkError = haulErr
            };

            var withCanary = new LigniteEvalScorecard
            {
                SchemaVersion = card.SchemaVersion,
                Mode = card.Mode,
                Label = card.Label,
                GeologyBasis = card.GeologyBasis,
                Disclaimer = card.Disclaimer,
                EpochAName = card.EpochAName,
                EpochBName = card.EpochBName,
                DeclaredNonCircular = card.DeclaredNonCircular,
                Domain = card.Domain,
                DesignVolumes = card.DesignVolumes,
                ActualVolumes = card.ActualVolumes,
                VsEpochB = card.VsEpochB,
                Radar = card.Radar,
                MassHaul = card.MassHaul,
                ExactDig = card.ExactDig,
                RuntimeMs = card.RuntimeMs,
                Canary = check
            };
            return (withCanary, check);
        }

        static void ValidateOptions(LigniteEvalOptions o)
        {
            if (!double.IsFinite(o.X0) || !double.IsFinite(o.Y0))
                throw new ArgumentOutOfRangeException(nameof(o.X0), "Origin must be finite.");
            if (!double.IsFinite(o.WidthM) || !(o.WidthM > 0.0) || !double.IsFinite(o.HeightM) || !(o.HeightM > 0.0))
                throw new ArgumentOutOfRangeException(nameof(o.WidthM), "Domain width and height must be positive finite numbers.");
            if (!double.IsFinite(o.CellM) || !(o.CellM > 0.0))
                throw new ArgumentOutOfRangeException(nameof(o.CellM), "Cell size must be positive and finite.");
            if (!double.IsFinite(o.NoiseBandM) || o.NoiseBandM < 0.0)
                throw new ArgumentOutOfRangeException(nameof(o.NoiseBandM));
            if (!double.IsFinite(o.BulkingFactor) || !(o.BulkingFactor > 0.0))
                throw new ArgumentOutOfRangeException(nameof(o.BulkingFactor));
            if (o.MaxHaulZonesPerSide < 2)
                throw new ArgumentOutOfRangeException(nameof(o.MaxHaulZonesPerSide));
            if (o.HausdorffMaxGridSide < 2)
                throw new ArgumentOutOfRangeException(nameof(o.HausdorffMaxGridSide));
            if (!double.IsFinite(o.HausdorffToleranceM) || !(o.HausdorffToleranceM > 0.0))
                throw new ArgumentOutOfRangeException(nameof(o.HausdorffToleranceM));
            if (o.HausdorffMaxSubdivisions <= 0)
                throw new ArgumentOutOfRangeException(nameof(o.HausdorffMaxSubdivisions));
            if (!double.IsFinite(o.MaxStableSlopeDeg) || o.MaxStableSlopeDeg < 0.0 || o.MaxStableSlopeDeg >= 90.0)
                throw new ArgumentOutOfRangeException(nameof(o.MaxStableSlopeDeg));
            if (!double.IsFinite(o.StableBorderMarginM) || o.StableBorderMarginM < 0.0)
                throw new ArgumentOutOfRangeException(nameof(o.StableBorderMarginM));
            if (!double.IsFinite(o.VegBuildingThresholdM) || o.VegBuildingThresholdM < 0.0)
                throw new ArgumentOutOfRangeException(nameof(o.VegBuildingThresholdM));
            if (o.RadarFixedThresholdM.HasValue && (!double.IsFinite(o.RadarFixedThresholdM.Value) || o.RadarFixedThresholdM.Value < 0.0))
                throw new ArgumentOutOfRangeException(nameof(o.RadarFixedThresholdM));
            if (!double.IsFinite(o.RadarPassMaxP95AbsM) || o.RadarPassMaxP95AbsM < 0.0)
                throw new ArgumentOutOfRangeException(nameof(o.RadarPassMaxP95AbsM));
            if (!double.IsFinite(o.RadarPartialMaxP95AbsM) || o.RadarPartialMaxP95AbsM < 0.0)
                throw new ArgumentOutOfRangeException(nameof(o.RadarPartialMaxP95AbsM));
            if (!double.IsFinite(o.RadarPassMaxAbsMedianM) || o.RadarPassMaxAbsMedianM < 0.0)
                throw new ArgumentOutOfRangeException(nameof(o.RadarPassMaxAbsMedianM));
            if (!double.IsFinite(o.RadarPassMinShareWithinNoise) || o.RadarPassMinShareWithinNoise < 0.0 || o.RadarPassMinShareWithinNoise > 1.0)
                throw new ArgumentOutOfRangeException(nameof(o.RadarPassMinShareWithinNoise));
            if (o.MaxCells <= 0 || o.MaxCells > int.MaxValue)
                throw new ArgumentOutOfRangeException(nameof(o.MaxCells), "MaxCells must be in [1, int.MaxValue].");
            if (o.ExactDigTotalCuts < 0 || o.ExactDigFallbacks < 0 || o.ExactDigFallbacks > o.ExactDigTotalCuts)
                throw new ArgumentOutOfRangeException(nameof(o.ExactDigFallbacks), "ExactDigFallbacks must be in [0, ExactDigTotalCuts].");
        }

        static bool CheckNonCircularity(DesignSurface design, bool require)
        {
            var prov = design.Provenance;
            if (prov == null)
            {
                if (require)
                    throw new InvalidOperationException("DesignSurface.Provenance is required for non-circular evaluation.");
                return false;
            }
            bool bad = prov.UsesFutureEpoch
                || (!string.IsNullOrEmpty(prov.BaseEpochName) && ForbiddenEpochPattern.IsMatch(prov.BaseEpochName))
                || (!string.IsNullOrEmpty(design.Name) && ForbiddenEpochPattern.IsMatch(design.Name));
            if (bad && require)
                throw new InvalidOperationException($"DesignSurface '{design.Name}' (base '{prov.BaseEpochName}') declares or names a future/held-out epoch.");
            return !bad;
        }

        static int ComputeCellCount(double spanM, double cellM, long maxCells)
        {
            double q = spanM / cellM;
            if (!double.IsFinite(q) || q < 1.0)
                throw new ArgumentOutOfRangeException(nameof(cellM), $"Domain span ({spanM}) must be at least one finite cell ({cellM}).");
            if (q > maxCells + 1.0)
                throw new ArgumentOutOfRangeException(nameof(cellM), $"Dimension {spanM} / {cellM} exceeds MaxCells ({maxCells}).");
            double rounded = Math.Round(q);
            long n = Math.Abs(q - rounded) <= 1e-9 * Math.Max(1.0, Math.Abs(rounded))
                ? (long)rounded
                : (long)Math.Floor(q);
            if (n < 1L || n > maxCells)
                throw new ArgumentOutOfRangeException(nameof(cellM), $"Computed cell count {n} is outside [1, {maxCells}].");
            return (int)n;
        }

        static int ChooseGroupCells(int nx, int ny, int maxPerSide)
        {
            int cap = Math.Max(2, maxPerSide);
            int gx = (nx + cap - 1) / cap;
            int gy = (ny + cap - 1) / cap;
            return Math.Max(1, Math.Max(gx, gy));
        }

        static (double rms, double maxAbs) ComputeRmsAndMaxAbs(double[] a, double[] b)
        {
            double maxAbs = 0.0;
            int count = 0;
            for (int i = 0; i < a.Length; ++i)
            {
                double va = a[i], vb = b[i];
                if (!double.IsFinite(va) || !double.IsFinite(vb)) continue;
                double d = Math.Abs(va - vb);
                if (d > maxAbs) maxAbs = d;
                ++count;
            }
            if (count == 0) return (double.NaN, double.NaN);
            if (maxAbs == 0.0) return (0.0, 0.0);
            double sumSq = 0.0;
            for (int i = 0; i < a.Length; ++i)
            {
                double va = a[i], vb = b[i];
                if (!double.IsFinite(va) || !double.IsFinite(vb)) continue;
                double s = (va - vb) / maxAbs;
                sumSq += s * s;
            }
            return (maxAbs * Math.Sqrt(sumSq / count), maxAbs);
        }

        static DMesh3 BuildHeightfieldMesh(
            double[] grid, int nx, int ny, double x0, double y0, double cellM, int stride,
            out int outNx, out int outNy, out double outCellM)
        {
            var xs = new List<int>();
            for (int i = 0; i < nx; i += stride) xs.Add(i);
            if (xs[xs.Count - 1] != nx - 1) xs.Add(nx - 1);
            var ys = new List<int>();
            for (int j = 0; j < ny; j += stride) ys.Add(j);
            if (ys[ys.Count - 1] != ny - 1) ys.Add(ny - 1);

            outNx = xs.Count;
            outNy = ys.Count;
            outCellM = cellM * stride;

            var mesh = new DMesh3();
            var vid = new int[outNx * outNy];
            for (int i = 0; i < vid.Length; ++i) vid[i] = -1;

            for (int j = 0; j < outNy; ++j)
            {
                int iy = ys[j];
                double y = y0 + (iy + 0.5) * cellM;
                for (int i = 0; i < outNx; ++i)
                {
                    int ix = xs[i];
                    double z = grid[iy * nx + ix];
                    if (!double.IsFinite(z)) continue;
                    double x = x0 + (ix + 0.5) * cellM;
                    vid[j * outNx + i] = mesh.AppendVertex(new Vector3d(x, y, z));
                }
            }

            for (int j = 0; j < outNy - 1; ++j)
            {
                for (int i = 0; i < outNx - 1; ++i)
                {
                    int v00 = vid[j * outNx + i];
                    int v10 = vid[j * outNx + i + 1];
                    int v01 = vid[(j + 1) * outNx + i];
                    int v11 = vid[(j + 1) * outNx + i + 1];
                    if (v00 < 0 || v10 < 0 || v01 < 0 || v11 < 0) continue;
                    mesh.AppendTriangle(v00, v10, v11);
                    mesh.AppendTriangle(v00, v11, v01);
                }
            }
            return mesh;
        }
    }

    /// <summary> Minimal reader for packed 1000×1000 float32 <c>.f32</c> epoch tiles (<c>{prefix}_{eKm}_{nKm}.f32</c>). </summary>
    public sealed class EvalTileRaster
    {
        public const int MaxTiles = 10_000;
        readonly float[][] _tiles;
        readonly int _nx, _ny;
        public int LoadedTiles { get; }

        public EvalTileRaster(string dir, string prefix, int e0Km, int n0Km, int nx, int ny)
        {
            if (string.IsNullOrWhiteSpace(dir)) throw new ArgumentException("Epoch directory is empty.", nameof(dir));
            if (string.IsNullOrWhiteSpace(prefix)) throw new ArgumentException("Tile prefix is empty.", nameof(prefix));
            if (prefix.Contains("..", StringComparison.Ordinal)
                || prefix.IndexOfAny(new[] { '/', '\\', '\0' }) >= 0
                || Path.IsPathRooted(prefix)
                || !string.Equals(Path.GetFileName(prefix), prefix, StringComparison.Ordinal))
                throw new ArgumentException($"Invalid tile prefix '{prefix}'. Must be a single filename segment without path separators or '..'.", nameof(prefix));
            if (nx < 1 || ny < 1 || (long)nx * ny > MaxTiles)
                throw new ArgumentOutOfRangeException(nameof(nx), $"Tile grid {nx}×{ny} is outside [1, {MaxTiles}].");

            _nx = nx;
            _ny = ny;
            _tiles = new float[nx * ny][];
            int n = DgmTileStore.TileSize;
            int expectedBytes = checked(4 * n * n);
            int loaded = 0;

            for (int ty = 0; ty < ny; ++ty)
            {
                for (int tx = 0; tx < nx; ++tx)
                {
                    string path = Path.Combine(dir, $"{prefix}_{checked(e0Km + tx)}_{checked(n0Km + ty)}.f32");
                    if (!File.Exists(path)) continue;
                    var fi = new FileInfo(path);
                    if (fi.Length != expectedBytes)
                        throw new InvalidDataException($"{path}: expected {expectedBytes} bytes, got {fi.Length}.");
                    byte[] raw = File.ReadAllBytes(path);
                    var vals = new float[n * n];
                    Buffer.BlockCopy(raw, 0, vals, 0, raw.Length);
                    _tiles[ty * nx + tx] = vals;
                    ++loaded;
                }
            }
            LoadedTiles = loaded;
        }

        public double Sample(double x, double y)
        {
            if (!double.IsFinite(x) || !double.IsFinite(y)) return double.NaN;
            double fx = Math.Floor(x);
            double fy = Math.Floor(y);
            int n = DgmTileStore.TileSize;
            long maxX = checked((long)_nx * n);
            long maxY = checked((long)_ny * n);
            if (fx < 0.0 || fy < 0.0 || fx >= maxX || fy >= maxY) return double.NaN;
            int gx = (int)fx;
            int gy = (int)fy;
            int tx = gx / n, ty = gy / n;
            var t = _tiles[ty * _nx + tx];
            return t == null ? double.NaN : t[(n - 1 - (gy - ty * n)) * n + (gx - tx * n)];
        }
    }
}
