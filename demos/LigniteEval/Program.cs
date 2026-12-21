using System;
using System.Globalization;
using System.IO;
using System.Threading.Tasks;
using LigniteDesktop;

namespace LigniteEval
{
    public static class Program
    {
        public static async Task<int> Main(string[] args)
        {
            string mode = "canary";
            string outJson = "lignite-eval.json";
            string outMd = "lignite-eval.md";
            string epochDir = "";
            string e0Prefix = "dgm2022";
            string e2Prefix = "bdom2025";
            string maskPrefix = "";
            int e0Km = 322, n0Km = 5637, km = 10;
            double cellM = 25.0, noiseBandM = 0.7, budgetM3 = 272_500_000.0;
            double blockCellM = 200.0, benchHeightM = 30.0, slopeDeg = 26.0, stripRatio = 2.5;
            int exactDigCuts = 0, exactDigFallbacks = 0;
            string exactDigSource = "not-run";
            bool skipCanary = false;
            bool noHausdorff = false;

            try
            {
                for (int i = 0; i < args.Length; ++i)
                {
                    string a = args[i];
                    string Next() => i + 1 < args.Length ? args[++i] : throw new ArgumentException($"Missing value for {a}");
                    switch (a)
                    {
                        case "-h":
                        case "--help":
                            PrintUsage();
                            return 0;
                        case "--mode": mode = Next().ToLowerInvariant(); break;
                        case "--out-json": outJson = Next(); break;
                        case "--out-md": outMd = Next(); break;
                        case "--epoch-dir": epochDir = Next(); break;
                        case "--e0-prefix": e0Prefix = Next(); break;
                        case "--e2-prefix": e2Prefix = Next(); break;
                        case "--mask-prefix": maskPrefix = Next(); break;
                        case "--e0-km": e0Km = ParseInt(Next(), a); break;
                        case "--n0-km": n0Km = ParseInt(Next(), a); break;
                        case "--km": km = ParseInt(Next(), a); break;
                        case "--cell-m": cellM = ParseDouble(Next(), a); break;
                        case "--noise-band-m": noiseBandM = ParseDouble(Next(), a); break;
                        case "--budget-m3": budgetM3 = ParseDouble(Next(), a); break;
                        case "--block-cell-m": blockCellM = ParseDouble(Next(), a); break;
                        case "--bench-height-m": benchHeightM = ParseDouble(Next(), a); break;
                        case "--slope-deg": slopeDeg = ParseDouble(Next(), a); break;
                        case "--strip-ratio": stripRatio = ParseDouble(Next(), a); break;
                        case "--exact-dig-cuts": exactDigCuts = ParseInt(Next(), a); exactDigSource = "cli-flag"; break;
                        case "--exact-dig-fallbacks": exactDigFallbacks = ParseInt(Next(), a); exactDigSource = "cli-flag"; break;
                        case "--skip-canary": skipCanary = true; break;
                        case "--no-hausdorff": noHausdorff = true; break;
                        default:
                            throw new ArgumentException($"Unknown option: {a}");
                    }
                }

                if (mode != "canary" && mode != "pushback" && mode != "tiles")
                    throw new ArgumentException($"Unknown mode '{mode}'. Expected canary, pushback, or tiles.");
                if (km < 1 || km > 100)
                    throw new ArgumentOutOfRangeException(nameof(km), $"--km {km} must be in [1, 100].");
                if (!(cellM > 0.0))
                    throw new ArgumentOutOfRangeException(nameof(cellM), "--cell-m must be positive.");
                if (noiseBandM < 0.0)
                    throw new ArgumentOutOfRangeException(nameof(noiseBandM), "--noise-band-m must be >= 0.");
                if (!(budgetM3 > 0.0))
                    throw new ArgumentOutOfRangeException(nameof(budgetM3), "--budget-m3 must be positive.");
                if (!(blockCellM > 0.0) || !(benchHeightM > 0.0) || !(stripRatio > 0.0))
                    throw new ArgumentOutOfRangeException(nameof(blockCellM), "Block cell size, bench height, and strip ratio must be positive.");
                if (!(slopeDeg > 0.0) || !(slopeDeg < 90.0))
                    throw new ArgumentOutOfRangeException(nameof(slopeDeg), "--slope-deg must be in (0, 90).");
                if (exactDigCuts < 0 || exactDigFallbacks < 0 || exactDigFallbacks > exactDigCuts)
                    throw new ArgumentOutOfRangeException(nameof(exactDigFallbacks), "Exact-dig fallback count must be in [0, --exact-dig-cuts].");

                EvalCanaryCheck canary = null;
                if (mode == "canary" || !skipCanary)
                {
                    var (canaryCard, check) = LigniteEvalRunner.RunCanary(cellM: mode == "canary" ? cellM : 25.0);
                    canary = check;
                    if (mode == "canary")
                    {
                        canaryCard.WriteOutputs(outJson, outMd);
                        Console.WriteLine(canaryCard.ToMarkdown());
                        Console.WriteLine($"Wrote JSON: {Path.GetFullPath(outJson)}");
                        Console.WriteLine($"Wrote Markdown: {Path.GetFullPath(outMd)}");
                        return check.Passed ? 0 : 2;
                    }
                    if (!check.Passed)
                    {
                        Console.Error.WriteLine($"Canary FAILED: {check.Detail}");
                        return 2;
                    }
                }

                if (string.IsNullOrWhiteSpace(epochDir) || !Directory.Exists(epochDir))
                    throw new DirectoryNotFoundException($"--epoch-dir '{epochDir}' does not exist.");

                var e2Raster = new EvalTileRaster(epochDir, e2Prefix, e0Km, n0Km, km, km);
                if (e2Raster.LoadedTiles == 0)
                    throw new InvalidDataException($"No '{e2Prefix}_*.f32' tiles found in {epochDir}.");

                Func<double, double, double> e0Fn;
                DgmTileStore store = null;
                if (mode == "pushback")
                {
                    int cxKm = e0Km + km / 2;
                    int cyKm = n0Km + km / 2;
                    store = await DgmTileStore.DownloadHambach1mAsync(km, centreEastingKm: cxKm, centreNorthingKm: cyKm).ConfigureAwait(false);
                    e0Fn = (x, y) => store.CellHeight((int)Math.Floor(x), (int)Math.Floor(y));
                }
                else
                {
                    var e0Raster = new EvalTileRaster(epochDir, e0Prefix, e0Km, n0Km, km, km);
                    if (e0Raster.LoadedTiles == 0)
                        throw new InvalidDataException($"No '{e0Prefix}_*.f32' tiles found in {epochDir}.");
                    e0Fn = e0Raster.Sample;
                }

                Func<double, double, double> maskFn = null;
                if (!string.IsNullOrWhiteSpace(maskPrefix))
                {
                    var maskRaster = new EvalTileRaster(epochDir, maskPrefix, e0Km, n0Km, km, km);
                    if (maskRaster.LoadedTiles == 0)
                        throw new InvalidDataException($"No '{maskPrefix}_*.f32' tiles found in {epochDir} for --mask-prefix.");
                    maskFn = (x, y) => maskRaster.Sample(x, y) - e0Fn(x, y);
                }

                double widthM = km * DgmTileStore.TileSize;
                double heightM = km * DgmTileStore.TileSize;
                DesignSurface design;
                string label;
                string geologyBasis;

                if (mode == "pushback")
                {
                    var econ = PitEconomics.FromBreakEvenStripRatio(stripRatio, wasteCostPerM3: 1.0);
                    var model = BlockModel3D.FromStore(store, cellM: blockCellM, benchHeightM: benchHeightM, econ, baseEpochName: "E0");
                    var slope = PitSlopeRule.Uniform(slopeDeg);
                    var res = PushbackScheduler.Schedule(model, slope, new[] { 0.50, 0.75, 1.00 }, periodCutBudgetM3: budgetM3, maxConeLevels: 6, maxPhases: 1);
                    if (!res.AllPhasesFeasible || res.Phases.Count == 0)
                        throw new InvalidOperationException($"PushbackScheduler produced no feasible phase (feasible={res.AllPhasesFeasible}, phases={res.Phases.Count}).");
                    design = res.Phases[0].ToDesignSurface(e0Fn, name: $"Pushback_P0_{budgetM3 / 1e6:F0}M");
                    label = $"pushback-{e0Km}-{n0Km}-{km}km";
                    geologyBasis = DgmTileStore.SeamBasis;
                }
                else
                {
                    design = DesignSurface.FromFunction(
                        e0Fn,
                        kind: DesignSurfaceKind.Mixed,
                        existingZ: e0Fn,
                        name: "DoNothing_E0",
                        baseEpochName: "E0",
                        floorZ: -500.0);
                    label = $"tiles-baseline-{e0Km}-{n0Km}-{km}km";
                    geologyBasis = "synthetic geology (baseline E0 vs E2; no subsurface model evaluated)";
                }

                var evalOpts = new LigniteEvalOptions
                {
                    Mode = mode,
                    Label = label,
                    GeologyBasis = geologyBasis,
                    EpochAName = e0Prefix,
                    EpochBName = e2Prefix,
                    X0 = 0.0,
                    Y0 = 0.0,
                    WidthM = widthM,
                    HeightM = heightM,
                    CellM = cellM,
                    NoiseBandM = noiseBandM,
                    IncludeHausdorff = !noHausdorff,
                    ExactDigTotalCuts = exactDigCuts,
                    ExactDigFallbacks = exactDigFallbacks,
                    ExactDigSource = exactDigSource
                };

                var scorecard = LigniteEvalRunner.Evaluate(e0Fn, design, e2Raster.Sample, evalOpts, aboveGroundMask: maskFn, canary: canary);
                scorecard.WriteOutputs(outJson, outMd);
                Console.WriteLine(scorecard.ToMarkdown());
                Console.WriteLine($"Wrote JSON: {Path.GetFullPath(outJson)}");
                Console.WriteLine($"Wrote Markdown: {Path.GetFullPath(outMd)}");
                return 0;
            }
            catch (Exception ex)
            {
                Console.Error.WriteLine($"lignite-eval error: {ex.Message}");
                return 1;
            }
        }

        static int ParseInt(string s, string flag)
        {
            if (!int.TryParse(s, NumberStyles.Integer, CultureInfo.InvariantCulture, out int v))
                throw new ArgumentException($"Invalid integer '{s}' for {flag}.");
            return v;
        }

        static double ParseDouble(string s, string flag)
        {
            if (!double.TryParse(s, NumberStyles.Float, CultureInfo.InvariantCulture, out double v) || !double.IsFinite(v))
                throw new ArgumentException($"Invalid number '{s}' for {flag}.");
            return v;
        }

        static void PrintUsage()
        {
            Console.WriteLine(
                "lignite-eval — headless JSON+Markdown scorecard for the Lignite demo\n" +
                "Usage:\n" +
                "  lignite-eval --mode canary [--out-json path] [--out-md path] [--cell-m 25]\n" +
                "  lignite-eval --mode pushback --epoch-dir <dir> [--e2-prefix bdom2025] [--mask-prefix dom2022]\n" +
                "               [--e0-km 322 --n0-km 5637 --km 10] [--cell-m 25] [--budget-m3 272500000]\n" +
                "               [--exact-dig-cuts N --exact-dig-fallbacks M] [--out-json path] [--out-md path]\n" +
                "  lignite-eval --mode tiles --epoch-dir <dir> [--e0-prefix dgm2022] [--e2-prefix bdom2025]\n" +
                "               [--mask-prefix dom2022] [--no-hausdorff] [--skip-canary]\n");
        }
    }
}
