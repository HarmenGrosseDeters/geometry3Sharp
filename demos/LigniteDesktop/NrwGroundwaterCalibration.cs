using System;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using System.IO.Compression;
using System.Linq;
using System.Net.Http;
using System.Text;
using System.Text.Json;
using System.Threading.Tasks;
using g3;

namespace LigniteDesktop
{
    /// <summary>
    /// Official NRW groundwater monitoring gauge (OpenHygrisC / OpenGeodata.NRW, dl-de/zero-2.0) in UTM 32N (EPSG:25832)
    /// and local DGM store metres, with its latest measured groundwater head (m NHN). Data is cached in LocalAppData and never committed.
    /// </summary>
    public sealed class NrwGroundwaterGauge
    {
        public string StationId { get; set; } = "";
        public string Name { get; set; } = "";
        public string Operator { get; set; } = "";
        public string Horizon { get; set; } = "";
        public string Stockwerk { get; set; } = "";
        public double EastingM { get; set; }
        public double NorthingM { get; set; }
        public double LocalX { get; set; }
        public double LocalY { get; set; }
        public double GroundZ { get; set; }
        public double FilterTopZ { get; set; }
        public double FilterBotZ { get; set; }
        public string LatestDate { get; set; } = "";
        public double ObservedHeadZ { get; set; }
        public double DepthBelowGroundM { get; set; }
        public double FilterMidZ => double.IsFinite(FilterTopZ) && double.IsFinite(FilterBotZ)
            ? 0.5 * (FilterTopZ + FilterBotZ)
            : ObservedHeadZ - 5.0;
    }

    public sealed class GaugeResidual
    {
        public NrwGroundwaterGauge Gauge { get; set; }
        public double SimulatedHeadZ { get; set; }
        public double ResidualM => SimulatedHeadZ - Gauge.ObservedHeadZ;
    }

    public sealed class StoreyCalibrationStats
    {
        public string Label { get; set; } = "";
        public int Count { get; set; }
        public double ObservedMedianZ { get; set; }
        public double SimulatedMedianZ { get; set; }
        public double RmseM { get; set; }
        public double BiasM { get; set; }
    }

    public sealed class GaugeCalibrationReport
    {
        public int Count { get; set; }
        public double MeanBiasM { get; set; }
        public double MaeM { get; set; }
        public double RmseM { get; set; }
        public double MaxAbsErrM { get; set; }
        public double ObservedMinZ { get; set; }
        public double ObservedMedianZ { get; set; }
        public double ObservedMaxZ { get; set; }
        public double OuterRimMedianHeadZ { get; set; }
        public StoreyCalibrationStats Shallow { get; set; }
        public StoreyCalibrationStats Mid { get; set; }
        public StoreyCalibrationStats Deep { get; set; }
        public List<GaugeResidual> Residuals { get; } = new List<GaugeResidual>();
    }

    public sealed class StratifiedDarcyResult
    {
        public DarcyResult Darcy { get; set; }
        public int Nx { get; set; }
        public int Ny { get; set; }
        public int Nz { get; set; }
        public double WidthM { get; set; }
        public double HeightM { get; set; }
        public double ShallowOuterHeadZ { get; set; }
        public double MidOuterHeadZ { get; set; }
        public double DeepOuterHeadZ { get; set; }
        public bool[] ActiveNode { get; set; }
    }

    public sealed class GroundwaterScenarioRow
    {
        public string Name { get; set; } = "";
        public double KSand { get; set; }
        public double KClay { get; set; }
        public double KCoal { get; set; }
        public bool FaultBarrier { get; set; }
        public double PumpingScale { get; set; }
        public double FarFieldHeadZ { get; set; }
        public double MaxDrawdownM { get; set; }
        public double SeepageMm3PerYr { get; set; }
        public double WellPumpMm3PerYr { get; set; }
        public double GaugeRmseM { get; set; }
        public double GaugeBiasM { get; set; }
        public double ShallowRmseM { get; set; }
        public double DeepRmseM { get; set; }
        public bool Converged { get; set; }
    }

    public sealed class GroundwaterSensitivityReport
    {
        public int GaugeCount { get; set; }
        public double RegionalHeadZ { get; set; }
        public string BestScenarioByRmse { get; set; } = "";
        public List<GroundwaterScenarioRow> Rows { get; } = new List<GroundwaterScenarioRow>();
    }

    public sealed class HydroEconomicPhase
    {
        public string PhaseName { get; set; } = "";
        public double VolumeMm3PerYr { get; set; }
        public double WellVolumeMm3PerYr { get; set; }
        public double SeepageVolumeMm3PerYr { get; set; }
        public double MeanLiftM { get; set; }
        public double EnergyGWhPerYr { get; set; }
        public double PowerCostLowMEurPerYr { get; set; }   // @ 0.10 EUR/kWh
        public double PowerCostBaseMEurPerYr { get; set; }  // @ configured EUR/kWh (default 0.14)
        public double PowerCostHighMEurPerYr { get; set; }  // @ 0.20 EUR/kWh
        public double IndicativeTotalOmMEurPerYr { get; set; } // ~3x power proxy (wells, rehab, staff, monitoring)
    }

    public sealed class HydroEconomicReport
    {
        public bool Certified => false;
        public string Disclaimer => "NON-CERTIFIED / indicative order-of-magnitude hydro-economic model (not financial advice or RWE internal data).";
        public double PumpEfficiency { get; set; }
        public double ElectricityEurPerKWh { get; set; }
        public double PitLakeTargetZ { get; set; } = 65.0;
        public double PitLakeVolumeBillionM3 { get; set; }
        public double RhineFillYearsAt100Mm3Yr { get; set; }
        public double RhineFeeEurPerM3 { get; set; }
        public double RhineWaterFeeTotalMEur { get; set; }
        public double DynamicDispatch10PctSavingsMEurPerYr { get; set; }
        public List<HydroEconomicPhase> Phases { get; } = new List<HydroEconomicPhase>();
    }

    public sealed class LakeFillingStep
    {
        public double Year { get; set; }
        public double LakeLevelZ { get; set; }
        public double LakeVolumeBillionM3 { get; set; }
        public double FillPercent { get; set; }
        public double LakeAreaKm2 { get; set; }
        public double RhineInflowMm3PerYr { get; set; }
        public double DrySeepageMm3PerYr { get; set; }
        public double SubmergedExchangeMm3PerYr { get; set; } // + into lake, - recharging deep aquifer
        public double WellPumpMm3PerYr { get; set; }
        public double MeanWellLiftM { get; set; }
        public double PowerMEurPerYr { get; set; }
        public double MaxDrawdownM { get; set; }
        public int SubmergedPitNodes { get; set; }
        public int ActiveDrySeepNodes { get; set; }
        public double SlopeBishopFs { get; set; }
        public double SlopeMeanPoreKPa { get; set; }
        public double ReslopedBishopFs { get; set; }
        public double ReslopedMeanPoreKPa { get; set; }
        [System.Text.Json.Serialization.JsonIgnore]
        public SubsurfaceMesh WaterTableSurface { get; set; }
        [System.Text.Json.Serialization.JsonIgnore]
        public SubsurfaceMesh DrawdownMapSurface { get; set; }
    }

    public sealed class CoupledLakeFillingReport
    {
        public bool Certified => false;
        public string Disclaimer => "NON-CERTIFIED / synthetic coupled lake-filling & dewatering rebound demo estimate only.";
        public double TargetLakeZ { get; set; } = 65.0;
        public double TotalBasinVolumeBillionM3 { get; set; }
        public double RhineInflowMm3PerYr { get; set; } = 100.0;
        public double YearsSimulated { get; set; }
        public double YearsToTarget { get; set; }
        public double TotalRhineWaterBillionM3 { get; set; }
        public double TotalRhineFeeMEur { get; set; }
        public double CumulativePowerMEur { get; set; }
        public double MinSlopeBishopFs { get; set; }
        public double MinSlopeYear { get; set; }
        public double MinReslopedBishopFs { get; set; }
        public double MinReslopedYear { get; set; }
        public double RimRefZ { get; set; }
        public int TetCount { get; set; }
        public int DegenerateTetCount { get; set; }
        public bool Converged { get; set; }
        public double SolveMs { get; set; }
        public List<LakeFillingStep> Steps { get; } = new List<LakeFillingStep>();
        [System.Text.Json.Serialization.JsonIgnore]
        public StratifiedDarcyResult FinalStratified { get; set; }
    }

    public sealed class WellDispatchRankRow
    {
        public int Rank { get; set; }
        public int WellIndex { get; set; }
        public string Name { get; set; } = "";
        public double X { get; set; }
        public double Y { get; set; }
        public double VolumeMm3PerYr { get; set; }
        public double ScreenHeadZ { get; set; }
        public double LiftM { get; set; }
        public double EnergyGWhPerYr { get; set; }
        public double PowerCostMEurPerYr { get; set; }
        public double SeepageInterceptedMm3PerYr { get; set; }
        public double SeepageInterceptRatio { get; set; }
        public double SeepageM3PerKWh { get; set; }
        public double DeepDrawdownLeverageM { get; set; }
        public string DispatchTier { get; set; } = "";
    }

    public sealed class WellDispatchReport
    {
        public bool Certified => false;
        public string Disclaimer => "NON-CERTIFIED / linearized 3D FEM marginal well-dispatch ranking for synthetic demo optimization only.";
        public double ElectricityEurPerKWh { get; set; } = 0.14;
        public double TotalWellEnergyGWhPerYr { get; set; }
        public double TotalWellPowerMEurPerYr { get; set; }
        public double Bottom20PctCurtailSavingsMEurPerYr { get; set; }
        public double Bottom20PctExtraSeepageMm3PerYr { get; set; }
        public double SolveMs { get; set; }
        public List<WellDispatchRankRow> Wells { get; } = new List<WellDispatchRankRow>();
    }

    public sealed class OptimalDispatchComparisonReport
    {
        public bool Certified => false;
        public string Disclaimer => "NON-CERTIFIED / full nonlinear 3D stratified Darcy & slope A/B verification of well curtailment.";
        public double CurtailFraction { get; set; }
        public List<string> CurtailedWellNames { get; } = new List<string>();
        public List<int> CurtailedWellIndices { get; } = new List<int>();
        public double BeforeWellMm3PerYr { get; set; }
        public double AfterWellMm3PerYr { get; set; }
        public double BeforeSeepageMm3PerYr { get; set; }
        public double AfterSeepageMm3PerYr { get; set; }
        public double LinearPredictedExtraSeepageMm3PerYr { get; set; }
        public double ActualExtraSeepageMm3PerYr { get; set; }
        public double BeforeWellPowerMEurPerYr { get; set; }
        public double AfterWellPowerMEurPerYr { get; set; }
        public double GrossWellPowerSavingsMEurPerYr { get; set; }
        public double ExtraSumpPowerMEurPerYr { get; set; }
        public double NetPowerSavingsMEurPerYr { get; set; }
        public double BeforeSlopeBishopFs { get; set; }
        public double AfterSlopeBishopFs { get; set; }
        public double BeforeGaugeRmseM { get; set; }
        public double AfterGaugeRmseM { get; set; }
        public double SolveMs { get; set; }
        [System.Text.Json.Serialization.JsonIgnore]
        public StratifiedDarcyResult AfterStratified { get; set; }
    }

    public sealed class SulfateTransportStep
    {
        public double Year { get; set; }
        public double LakeVolumeBillionM3 { get; set; }
        public double LakeSulfateMgPerL { get; set; }
        public double LakeIronMgPerL { get; set; }
        public double AnnualSulfateLoadKt { get; set; }
        public bool ExceedsEu250Limit { get; set; }
    }

    public sealed class SulfateTransportReport
    {
        public bool Certified => false;
        public string Disclaimer => "NON-CERTIFIED / synthetic mass-balance solute transport estimate (pyrite oxidation spoil leaching + Rhine dilution).";
        public double RhineSulfateMgPerL { get; set; } = 60.0;
        public double SpoilSeepSulfateMgPerL { get; set; } = 1400.0;
        public double EuLimitMgPerL { get; set; } = 250.0;
        public double PeakSulfateMgPerL { get; set; }
        public double PeakSulfateYear { get; set; }
        public double FinalSulfateMgPerL { get; set; }
        public double FinalIronMgPerL { get; set; }
        public double CumulativeSulfateLoadKt { get; set; }
        public double IndicativeLimeKt { get; set; }
        public double IndicativeTreatmentCostMEur { get; set; }
        public List<SulfateTransportStep> Steps { get; } = new List<SulfateTransportStep>();
    }

    public sealed class EpexHourSlot
    {
        public int Hour { get; set; }
        public double PriceEurPerKWh { get; set; }
        public double FlatPowerMW { get; set; }
        public double ShiftOnlyPowerMW { get; set; }
        public double ShiftAndShavePowerMW { get; set; }
    }

    public sealed class EpexDispatchReport
    {
        public bool Certified => false;
        public string Disclaimer => "NON-CERTIFIED / synthetic 24h German wind+solar EPEX Spot tariff load-shifting optimization.";
        public double MeanTariffEurPerKWh { get; set; }
        public double EffectiveShiftTariffEurPerKWh { get; set; }
        public double FlatAnnualPowerMEur { get; set; }
        public double ShiftOnlyAnnualPowerMEur { get; set; }
        public double ShiftAndShaveAnnualPowerMEur { get; set; }
        public double PureShiftSavingsMEurPerYr { get; set; }
        public double CombinedShiftShaveSavingsMEurPerYr { get; set; }
        public double EssentialSharePct { get; set; }
        public double FlexibleSharePct { get; set; }
        public double ShaveSharePct { get; set; }
        public List<EpexHourSlot> HourlyProfile { get; } = new List<EpexHourSlot>();
    }

    public sealed class InspectedGaugeInfo
    {
        public string StationId { get; set; } = "";
        public string Name { get; set; } = "";
        public string Stockwerk { get; set; } = "";
        public double LocalX { get; set; }
        public double LocalY { get; set; }
        public double GroundZ { get; set; }
        public double FilterTopZ { get; set; }
        public double FilterBotZ { get; set; }
        public double ObservedHeadZ { get; set; }
        public double SimulatedHeadZ { get; set; }
        public double ResidualM { get; set; }
        public double DistanceM { get; set; }
        public string LatestDate { get; set; } = "";
    }

    public static class NrwGroundwaterCalibration
    {
        public const string StationZipUrl = "https://www.opengeodata.nrw.de/produkte/umwelt_klima/wasser/grundwasser/hygrisc/OpenHygrisC_gw-messstelle_EPSG25832_CSV.zip";
        public const string WaterLevelZipUrl = "https://www.opengeodata.nrw.de/produkte/umwelt_klima/wasser/grundwasser/hygrisc/OpenHygrisC_gw-wasserstand_2020-2029_EPSG25832_CSV.zip";

        static readonly HttpClient Http = CreateHttp();
        static HttpClient CreateHttp()
        {
            var c = new HttpClient { Timeout = TimeSpan.FromMinutes(10) };
            c.DefaultRequestHeaders.UserAgent.ParseAdd("geometry3Sharp-LigniteDemo/1.0");
            return c;
        }

        public static string DefaultCacheDir =>
            Path.Combine(Environment.GetFolderPath(Environment.SpecialFolder.LocalApplicationData), "G3Lignite", "nrw_gw");

        static async Task EnsureFileAsync(string url, string destPath, Action<string> progress)
        {
            if (File.Exists(destPath) && new FileInfo(destPath).Length > 1000) return;
            Directory.CreateDirectory(Path.GetDirectoryName(destPath)!);
            string tmp = destPath + "." + Guid.NewGuid().ToString("N") + ".tmp";
            try {
                progress?.Invoke($"Downloading {Path.GetFileName(destPath)} (OpenGeodata.NRW, dl-de/zero-2.0) ...");
                using var resp = await Http.GetAsync(url, HttpCompletionOption.ResponseHeadersRead);
                resp.EnsureSuccessStatusCode();
                long? totalLen = resp.Content.Headers.ContentLength;
                using (var src = await resp.Content.ReadAsStreamAsync())
                using (var dst = File.Create(tmp)) {
                    var buf = new byte[131072];
                    int r; long done = 0;
                    while ((r = await src.ReadAsync(buf, 0, buf.Length)) > 0) {
                        await dst.WriteAsync(buf, 0, r);
                        done += r;
                        if (totalLen.HasValue && totalLen.Value > 0 && (done % (10 * 1024 * 1024)) < buf.Length)
                            progress?.Invoke($"Downloading {Path.GetFileName(destPath)}: {done / (1024.0 * 1024.0):F0} / {totalLen.Value / (1024.0 * 1024.0):F0} MB ...");
                    }
                }
                File.Move(tmp, destPath, true);
            } finally {
                try { if (File.Exists(tmp)) File.Delete(tmp); } catch { }
            }
        }

        static double ParseDeDouble(string s, double fallback = double.NaN)
        {
            if (string.IsNullOrWhiteSpace(s)) return fallback;
            s = s.Trim().Replace(',', '.');
            return double.TryParse(s, NumberStyles.Float, CultureInfo.InvariantCulture, out double v) ? v : fallback;
        }

        /// <summary>
        /// Parses OpenHygrisC station and water-level CSV streams, keeping public stations inside the given UTM 32N bounding box
        /// that have a valid measured groundwater head (m NHN). Pure stream parser (unit-testable with no network).
        /// </summary>
        public static List<NrwGroundwaterGauge> ParseOpenHygrisC(
            Stream stationCsvStream,
            Stream waterLevelCsvStream,
            double originE, double originN, double widthM, double heightM)
        {
            var stations = new Dictionary<string, NrwGroundwaterGauge>(StringComparer.Ordinal);
            double eMin = originE, eMax = originE + widthM, nMin = originN, nMax = originN + heightM;

            using (var sr = new StreamReader(stationCsvStream, Encoding.UTF8, detectEncodingFromByteOrderMarks: true, bufferSize: 65536, leaveOpen: true)) {
                string header = sr.ReadLine();
                if (header == null) return new List<NrwGroundwaterGauge>();
                while (!sr.EndOfStream) {
                    string line = sr.ReadLine();
                    if (string.IsNullOrWhiteSpace(line)) continue;
                    string[] p = line.Split(';');
                    if (p.Length < 40) continue;
                    if (!string.Equals(p[20].Trim(), "ja", StringComparison.OrdinalIgnoreCase)) continue; // freigabe_wstd
                    if (!double.TryParse(p[3].Trim(), NumberStyles.Float, CultureInfo.InvariantCulture, out double e32)) continue;
                    if (!double.TryParse(p[4].Trim(), NumberStyles.Float, CultureInfo.InvariantCulture, out double n32)) continue;
                    if (e32 < eMin || e32 > eMax || n32 < nMin || n32 > nMax) continue;

                    string id = p[1].Trim();
                    if (string.IsNullOrEmpty(id)) continue;
                    double fTopCm = ParseDeDouble(p[38]);
                    double fBotCm = ParseDeDouble(p[39]);
                    stations[id] = new NrwGroundwaterGauge {
                        StationId = id,
                        Name = p[2].Trim(),
                        Stockwerk = p[5].Trim(),
                        Horizon = p[10].Trim().Trim('"'),
                        Operator = p[32].Trim(),
                        EastingM = e32,
                        NorthingM = n32,
                        LocalX = e32 - originE,
                        LocalY = n32 - originN,
                        FilterTopZ = double.IsFinite(fTopCm) ? fTopCm / 100.0 : double.NaN,
                        FilterBotZ = double.IsFinite(fBotCm) ? fBotCm / 100.0 : double.NaN,
                        ObservedHeadZ = double.NaN,
                        GroundZ = double.NaN
                    };
                }
            }

            if (stations.Count == 0 || waterLevelCsvStream == null) return new List<NrwGroundwaterGauge>();

            using (var sr = new StreamReader(waterLevelCsvStream, Encoding.UTF8, detectEncodingFromByteOrderMarks: true, bufferSize: 131072, leaveOpen: true)) {
                string header = sr.ReadLine();
                if (header != null) {
                    while (!sr.EndOfStream) {
                        string line = sr.ReadLine();
                        if (string.IsNullOrEmpty(line)) continue;
                        // Fast pre-check on messstelle_id (column 1) before full Split
                        int s1 = line.IndexOf(';');
                        if (s1 < 0) continue;
                        int s2 = line.IndexOf(';', s1 + 1);
                        if (s2 < 0) continue;
                        string id = line.Substring(s1 + 1, s2 - s1 - 1).Trim();
                        if (!stations.TryGetValue(id, out var g)) continue;

                        string[] p = line.Split(';');
                        if (p.Length < 10) continue;
                        string date = p[3].Trim();
                        double head = ParseDeDouble(p[6]); // wasserstd_m (m NHN)
                        if (!double.IsFinite(head)) continue;
                        if (string.CompareOrdinal(date, g.LatestDate) >= 0) {
                            g.LatestDate = date;
                            g.ObservedHeadZ = head;
                            double flur = ParseDeDouble(p[7]);
                            double gok = ParseDeDouble(p[9]);
                            if (double.IsFinite(flur)) g.DepthBelowGroundM = flur;
                            if (double.IsFinite(gok)) g.GroundZ = gok;
                        }
                    }
                }
            }

            return stations.Values
                .Where(g => double.IsFinite(g.ObservedHeadZ))
                .OrderBy(g => g.StationId, StringComparer.Ordinal)
                .ToList();
        }

        /// <summary> Loads (or downloads & caches) all public NRW OpenHygrisC monitoring gauges inside the loaded DGM block. </summary>
        public static async Task<List<NrwGroundwaterGauge>> LoadGaugesForBlockAsync(
            DgmTileStore store, string cacheDir = null, Action<string> progress = null)
        {
            if (store == null || store.OriginEasting <= 0 || store.OriginNorthing <= 0)
                return new List<NrwGroundwaterGauge>();

            cacheDir ??= DefaultCacheDir;
            Directory.CreateDirectory(cacheDir);
            string filteredCache = Path.Combine(cacheDir,
                string.Format(CultureInfo.InvariantCulture, "gauges_e{0:F0}_n{1:F0}_w{2:F0}_h{3:F0}_v1.json",
                    store.OriginEasting, store.OriginNorthing, store.WidthMetres, store.HeightMetres));
            if (File.Exists(filteredCache)) {
                try {
                    var cached = JsonSerializer.Deserialize<List<NrwGroundwaterGauge>>(await File.ReadAllTextAsync(filteredCache));
                    if (cached != null && cached.Count > 0) return cached;
                } catch { }
            }

            string stationZip = Path.Combine(cacheDir, "OpenHygrisC_gw-messstelle_EPSG25832_CSV.zip");
            string levelZip = Path.Combine(cacheDir, "OpenHygrisC_gw-wasserstand_2020-2029_EPSG25832_CSV.zip");
            await EnsureFileAsync(StationZipUrl, stationZip, progress);
            await EnsureFileAsync(WaterLevelZipUrl, levelZip, progress);

            progress?.Invoke("Filtering OpenHygrisC groundwater gauges for Hambach block ...");
            var gauges = await Task.Run(() => {
                using var zSt = ZipFile.OpenRead(stationZip);
                using var zLv = ZipFile.OpenRead(levelZip);
                var eSt = zSt.Entries.FirstOrDefault(e => e.FullName.EndsWith(".csv", StringComparison.OrdinalIgnoreCase));
                var eLv = zLv.Entries.FirstOrDefault(e => e.FullName.EndsWith(".csv", StringComparison.OrdinalIgnoreCase));
                if (eSt == null || eLv == null) return new List<NrwGroundwaterGauge>();
                using var sSt = eSt.Open();
                using var sLv = eLv.Open();
                var list = ParseOpenHygrisC(sSt, sLv, store.OriginEasting, store.OriginNorthing, store.WidthMetres, store.HeightMetres);
                foreach (var g in list) {
                    if (!double.IsFinite(g.GroundZ))
                        g.GroundZ = store.SampleHeight(Math.Clamp(g.LocalX, 0, store.WidthMetres - 1), Math.Clamp(g.LocalY, 0, store.HeightMetres - 1));
                }
                return list;
            });

            try {
                string tmp = filteredCache + "." + Guid.NewGuid().ToString("N") + ".tmp";
                await File.WriteAllTextAsync(tmp, JsonSerializer.Serialize(gauges));
                File.Move(tmp, filteredCache, true);
            } catch { }
            return gauges;
        }

        /// <summary>
        /// Computes a realistic regional far-field groundwater head (m NHN) that is NOT biased upward by Sophienhoehe:
        /// uses the median observed head of outer NRW monitoring gauges when available, else the median outer-border ground elevation minus water-table depth.
        /// </summary>
        public static double ComputeRegionalHeadBaseline(DgmTileStore store, IReadOnlyList<NrwGroundwaterGauge> gauges, PlanWater water)
        {
            double wtDepth = water?.WaterTableDepthM ?? 12.0;
            if (store == null) return 70.0;
            double cx = store.WidthMetres * 0.5, cy = store.HeightMetres * 0.5;
            double outerRadius = Math.Min(store.WidthMetres, store.HeightMetres) * 0.30;

            if (gauges != null && gauges.Count >= 5) {
                var outerHeads = gauges
                    .Where(g => Math.Sqrt((g.LocalX - cx) * (g.LocalX - cx) + (g.LocalY - cy) * (g.LocalY - cy)) >= outerRadius && double.IsFinite(g.ObservedHeadZ))
                    .Select(g => g.ObservedHeadZ)
                    .OrderBy(v => v)
                    .ToList();
                if (outerHeads.Count >= 3) return outerHeads[outerHeads.Count / 2];
                var allHeads = gauges.Where(g => double.IsFinite(g.ObservedHeadZ)).Select(g => g.ObservedHeadZ).OrderBy(v => v).ToList();
                if (allHeads.Count > 0) return allHeads[allHeads.Count / 2];
            }

            // Terrain-only fallback: median of outer map boundary elevations (immune to interior dump hills like Sophienhoehe)
            var rimZ = new List<double>();
            const int n = 48;
            double w = store.WidthMetres, h = store.HeightMetres;
            for (int i = 0; i <= n; ++i) {
                double t = (double)i / n;
                rimZ.Add(store.SampleHeight(t * (w - 1), 1));
                rimZ.Add(store.SampleHeight(t * (w - 1), h - 2));
                rimZ.Add(store.SampleHeight(1, t * (h - 1)));
                rimZ.Add(store.SampleHeight(w - 2, t * (h - 1)));
            }
            rimZ.Sort();
            double medRim = rimZ[rimZ.Count / 2];
            return medRim - wtDepth;
        }

        /// <summary> Samples the 3D Darcy head field at (x, y, z): exact vertical column trilinear interpolation when stratified, else sharp IDW^4. </summary>
        public static double SampleDarcyHead3D(DarcyResult darcy, double x, double y, double z, StratifiedDarcyResult stratified = null)
        {
            if (stratified != null && stratified.Darcy?.HeadM != null && stratified.Darcy.Mesh != null) {
                int nx = stratified.Nx, ny = stratified.Ny, nz = stratified.Nz;
                int sx = nx + 1, sy = ny + 1;
                double fx = Math.Clamp(x / Math.Max(1.0, stratified.WidthM) * nx, 0.0, nx);
                double fy = Math.Clamp(y / Math.Max(1.0, stratified.HeightM) * ny, 0.0, ny);
                int ix0 = Math.Min(nx - 1, (int)Math.Floor(fx)), ix1 = ix0 + 1;
                int iy0 = Math.Min(ny - 1, (int)Math.Floor(fy)), iy1 = iy0 + 1;
                double tx = fx - ix0, ty = fy - iy0;
                var verts = stratified.Darcy.Mesh.Vertices;
                var heads = stratified.Darcy.HeadM;
                var active = stratified.ActiveNode;

                double ColumnHead(int ix, int iy)
                {
                    int colBase = (iy * sx + ix) * (nz + 1);
                    int topK = nz;
                    if (active != null) {
                        while (topK > 0 && !active[colBase + topK]) topK--;
                    }
                    if (z <= verts[colBase].z) return heads[colBase];
                    if (z >= verts[colBase + topK].z) return heads[colBase + topK];
                    for (int k = 0; k < topK; ++k) {
                        double z0 = verts[colBase + k].z, z1 = verts[colBase + k + 1].z;
                        if (z <= z1 || k == topK - 1) {
                            double tz = z1 > z0 + 1e-6 ? Math.Clamp((z - z0) / (z1 - z0), 0.0, 1.0) : 0.5;
                            return heads[colBase + k] * (1.0 - tz) + heads[colBase + k + 1] * tz;
                        }
                    }
                    return heads[colBase + topK];
                }

                double h00 = ColumnHead(ix0, iy0), h10 = ColumnHead(ix1, iy0);
                double h01 = ColumnHead(ix0, iy1), h11 = ColumnHead(ix1, iy1);
                return (h00 * (1 - tx) + h10 * tx) * (1 - ty) + (h01 * (1 - tx) + h11 * tx) * ty;
            }

            if (darcy?.Mesh == null || darcy.HeadM == null || darcy.Mesh.Vertices.Count == 0)
                return double.NaN;
            int nv = darcy.Mesh.Vertices.Count;
            double wSum = 0.0, hSum = 0.0;
            for (int i = 0; i < nv; ++i) {
                var v = darcy.Mesh.Vertices[i];
                double dx = v.x - x, dy = v.y - y, dz = (v.z - z) * 4.0;
                double d2 = dx * dx + dy * dy + dz * dz;
                if (d2 < 1.0) return darcy.HeadM[i];
                double wt = 1.0 / (d2 * d2);
                wSum += wt;
                hSum += wt * darcy.HeadM[i];
            }
            return wSum > 0.0 ? hSum / wSum : darcy.FarFieldHeadZ;
        }

        static int ClassifyGaugeStorey(NrwGroundwaterGauge g)
        {
            if (int.TryParse(g.Stockwerk, out int stw)) {
                if (stw <= 2) return 0; // Shallow (Stockwerk 1-2)
                if (stw <= 4) return 1; // Mid (Stockwerk 3-4)
                return 2;               // Deep (Stockwerk 5-6)
            }
            double fm = g.FilterMidZ;
            if (fm >= 20.0) return 0;
            if (fm >= -120.0) return 1;
            return 2;
        }

        static StoreyCalibrationStats BuildStoreyStats(string label, List<GaugeResidual> items)
        {
            var st = new StoreyCalibrationStats { Label = label, Count = items.Count };
            if (items.Count == 0) return st;
            var obs = items.Select(r => r.Gauge.ObservedHeadZ).OrderBy(v => v).ToList();
            var sim = items.Select(r => r.SimulatedHeadZ).OrderBy(v => v).ToList();
            st.ObservedMedianZ = obs[obs.Count / 2];
            st.SimulatedMedianZ = sim[sim.Count / 2];
            double sErr = 0, sSq = 0;
            foreach (var r in items) { double e = r.ResidualM; sErr += e; sSq += e * e; }
            st.BiasM = sErr / items.Count;
            st.RmseM = Math.Sqrt(sSq / items.Count);
            return st;
        }

        /// <summary> Compares a solved 3D Darcy groundwater head field against observed NRW monitoring gauges (overall + shallow/mid/deep storey split). </summary>
        public static GaugeCalibrationReport EvaluateAgainstGauges(
            DgmTileStore store, DarcyResult darcy, IReadOnlyList<NrwGroundwaterGauge> gauges, StratifiedDarcyResult stratified = null)
        {
            var rep = new GaugeCalibrationReport();
            if (gauges == null || gauges.Count == 0) return rep;

            var obsSorted = gauges.Select(g => g.ObservedHeadZ).OrderBy(v => v).ToList();
            rep.ObservedMinZ = obsSorted[0];
            rep.ObservedMedianZ = obsSorted[obsSorted.Count / 2];
            rep.ObservedMaxZ = obsSorted[obsSorted.Count - 1];
            rep.OuterRimMedianHeadZ = ComputeRegionalHeadBaseline(store, gauges, null);

            if (darcy?.HeadM == null) {
                rep.Count = gauges.Count;
                return rep;
            }

            var byStorey = new[] { new List<GaugeResidual>(), new List<GaugeResidual>(), new List<GaugeResidual>() };
            double sumErr = 0.0, sumAbs = 0.0, sumSq = 0.0, maxAbs = 0.0;
            foreach (var g in gauges) {
                double sim = SampleDarcyHead3D(darcy, g.LocalX, g.LocalY, g.FilterMidZ, stratified);
                if (!double.IsFinite(sim)) continue;
                var r = new GaugeResidual { Gauge = g, SimulatedHeadZ = sim };
                rep.Residuals.Add(r);
                byStorey[ClassifyGaugeStorey(g)].Add(r);
                double e = r.ResidualM;
                double ae = Math.Abs(e);
                sumErr += e; sumAbs += ae; sumSq += e * e;
                if (ae > maxAbs) maxAbs = ae;
            }
            int m = rep.Residuals.Count;
            rep.Count = m;
            if (m > 0) {
                rep.MeanBiasM = sumErr / m;
                rep.MaeM = sumAbs / m;
                rep.RmseM = Math.Sqrt(sumSq / m);
                rep.MaxAbsErrM = maxAbs;
            }
            rep.Shallow = BuildStoreyStats("Shallow (Stw 1-2)", byStorey[0]);
            rep.Mid = BuildStoreyStats("Mid (Stw 3-4)", byStorey[1]);
            rep.Deep = BuildStoreyStats("Deep (Stw 5-6)", byStorey[2]);
            return rep;
        }

        /// <summary>
        /// Builds and solves a layer-conforming multi-storey 3D tetrahedral Darcy FEM model (8 geological layers / 3 explicit clay aquitards,
        /// Kuhn 5-tet conformal hex decomposition, depth-aware regional boundary heads, Erftsprung fault barrier, and pit seepage drains).
        /// Every clay aquitard has its own dedicated conformal tet sheet so shallow perched terraces and deep drained aquifers separate cleanly.
        /// </summary>
        public static StratifiedDarcyResult SolveStratifiedDarcy(
            DgmTileStore store,
            PlanWater water,
            IReadOnlyList<NrwGroundwaterGauge> gauges,
            double kSand = 5e-5,
            double kClay = 1e-7,
            double kCoal = 5e-6,
            bool useFaultBarrier = true,
            int nx = 22,
            int ny = 22,
            bool useShallowInfiltrationRim = true)
        {
            var built = BuildStratifiedProblem(store, water, gauges, kSand, kClay, kCoal, useFaultBarrier, nx, ny, useShallowInfiltrationRim);
            var outRes = built.Result;
            var darcy = outRes.Darcy;
            if (built.Mesh == null) return outRes;

            var swSolve = System.Diagnostics.Stopwatch.StartNew();
            double[] head = DarcyGroundwater.SolveSteadyDarcy(
                built.Mesh, built.TetK, built.DirNodes, built.DirHeads, built.TotalSources, built.SeepNodes, built.SeepZ,
                maxSeepageIter: 12, seepageTolM: 0.25,
                out double[] flux, out bool[] activeSeep, out int iters, out bool conv, out int degTets, darcy.Diagnostics);
            swSolve.Stop();

            darcy.SolveMs = swSolve.Elapsed.TotalMilliseconds;
            darcy.DegenerateTetCount = degTets;
            darcy.NodalFluxM3PerS = flux;
            darcy.ActiveSeepage = activeSeep;
            darcy.SeepageIterations = iters;
            darcy.Converged = conv;
            darcy.HeadM = head;
            if (head == null) {
                darcy.FactorizationFailed = true;
                darcy.Ok = false;
                return outRes;
            }

            darcy.DrawdownM = new double[head.Length];
            double maxDd = 0.0;
            for (int i = 0; i < head.Length; ++i) {
                if (!built.ActiveNode[i]) continue;
                double dd = Math.Max(0.0, built.ShallowHead - head[i]);
                darcy.DrawdownM[i] = dd;
                if (dd > maxDd) maxDd = dd;
            }
            darcy.MaxDrawdownM = maxDd;

            double seepS = 0.0;
            int activeCnt = 0;
            double pitHeadSum = 0.0;
            for (int s = 0; s < built.SeepNodes.Count; ++s) {
                int vid = built.SeepNodes[s];
                if (activeSeep[vid]) {
                    activeCnt++;
                    pitHeadSum += head[vid];
                    if (flux[vid] < 0.0) seepS += -flux[vid];
                }
            }
            darcy.ActiveSeepageCount = activeCnt;
            darcy.TotalSeepageM3PerDay = seepS * 86400.0;
            darcy.PitWaterLevelZ = activeCnt > 0 ? pitHeadSum / activeCnt : built.MinPitZ;
            darcy.Ok = true;
            darcy.CustomHeadSampler3D = (x, y, z) => SampleDarcyHead3D(darcy, x, y, z, outRes);

            BuildStratifiedWaterSurfaces(built, head, maxDd, out var wtSurf, out var ddSurf);
            darcy.WaterTableSurface = wtSurf;
            darcy.DrawdownMapSurface = ddSurf;
            return outRes;
        }

        /// <summary>
        /// Solves transient 3D multi-storey Darcy flow (backward Euler with specific storage) on the same borehole-calibrated
        /// 8-layer conformal tetrahedral mesh. Supports active dewatering spin-up or post-2030 dewatering ramp-down rebound.
        /// </summary>
        public static (DarcyTransientResult Transient, StratifiedDarcyResult Stratified) SolveStratifiedTransientDarcy(
            DgmTileStore store,
            PlanWater water,
            IReadOnlyList<NrwGroundwaterGauge> gauges,
            double kSand = 5e-5,
            double kClay = 1e-7,
            double kCoal = 5e-6,
            bool useFaultBarrier = true,
            double totalDays = 365.0,
            int timeSteps = 12,
            double specificStoragePerM = 1e-4,
            bool post2030Rebound = false,
            int nx = 22,
            int ny = 22,
            bool useShallowInfiltrationRim = true)
        {
            var tRes = new DarcyTransientResult();
            var built = BuildStratifiedProblem(store, water, gauges, kSand, kClay, kCoal, useFaultBarrier, nx, ny, useShallowInfiltrationRim);
            var strat = built.Result;
            if (built.Mesh == null) {
                tRes.Error = "No terrain loaded.";
                return (tRes, strat);
            }

            tRes.Mesh = built.Mesh;
            tRes.TetMs = strat.Darcy.TetMs;
            tRes.MinPitFloorZ = built.MinPitZ;
            tRes.FarFieldHeadZ = built.ShallowHead;
            tRes.TotalWellSinkM3PerDay = strat.Darcy.TotalWellSinkM3PerDay;

            int n = built.Mesh.Vertices.Count;
            int steps = Math.Clamp(timeSteps, 2, 60);
            double dtDays = Math.Max(1.0, totalDays) / steps;
            double dtSec = dtDays * 86400.0;

            // Initial head: for post-2030 rebound, start from the active dewatered steady-state; otherwise start from undisturbed storey heads.
            double[] hInit;
            if (post2030Rebound) {
                var steady = SolveStratifiedDarcy(store, water, gauges, kSand, kClay, kCoal, useFaultBarrier, nx, ny, useShallowInfiltrationRim);
                hInit = steady.Darcy.Ok && steady.Darcy.HeadM != null && steady.Darcy.HeadM.Length == n
                    ? (double[])steady.Darcy.HeadM.Clone()
                    : (double[])built.InitialUndisturbedHead.Clone();
            } else {
                hInit = (double[])built.InitialUndisturbedHead.Clone();
            }

            double[] SourceAtStep(int stepIdx)
            {
                double pumpScale = 1.0;
                if (post2030Rebound) {
                    // Ramp pumping smoothly down from 100% -> 10% (post-2030 after-care dewatering -> flooding transition)
                    double frac = steps > 1 ? (double)stepIdx / (steps - 1) : 1.0;
                    pumpScale = Math.Max(0.10, 1.0 - 0.90 * Math.Min(1.0, frac * 1.5));
                }
                var s = new double[n];
                for (int i = 0; i < n; ++i)
                    s[i] = built.RechargeSources[i] + built.WellSources[i] * pumpScale;
                return s;
            }

            var swSolve = System.Diagnostics.Stopwatch.StartNew();
            double[][] stepHeads = DarcyGroundwater.SolveTransientDarcy(
                built.Mesh, built.TetK, specificStoragePerM, hInit,
                built.DirNodes, built.DirHeads, SourceAtStep,
                built.SeepNodes, built.SeepZ, dtSec, steps,
                maxSeepageIter: 10, seepageTolM: 0.25,
                out double[][] stepFluxes, out bool[][] stepActiveSeep, out bool conv, out int degTets, tRes.Diagnostics);
            swSolve.Stop();

            tRes.SolveMs = swSolve.Elapsed.TotalMilliseconds;
            tRes.DegenerateTetCount = degTets;
            tRes.Converged = conv;
            if (stepHeads == null || stepHeads.Length == 0 || stepHeads[^1] == null) {
                tRes.FactorizationFailed = true;
                tRes.Ok = false;
                tRes.Error = "Stratified transient Darcy Cholesky factorization failed.";
                return (tRes, strat);
            }

            double lastMaxDd = 0.0;
            for (int st = 0; st < stepHeads.Length; ++st) {
                double[] h = stepHeads[st];
                double[] fl = stepFluxes[st];
                bool[] ac = stepActiveSeep[st];
                double maxDd = 0.0;
                for (int i = 0; i < n; ++i) {
                    if (!built.ActiveNode[i]) continue;
                    double dd = Math.Max(0.0, built.ShallowHead - h[i]);
                    if (dd > maxDd) maxDd = dd;
                }
                lastMaxDd = maxDd;
                double seepS = 0.0, pitSum = 0.0;
                int acCnt = 0;
                for (int s = 0; s < built.SeepNodes.Count; ++s) {
                    int vid = built.SeepNodes[s];
                    if (ac[vid]) {
                        acCnt++;
                        pitSum += h[vid];
                        if (fl[vid] < 0.0) seepS += -fl[vid];
                    }
                }
                double pumpScale = post2030Rebound
                    ? Math.Max(0.10, 1.0 - 0.90 * Math.Min(1.0, (steps > 1 ? (double)st / (steps - 1) : 1.0) * 1.5))
                    : 1.0;
                tRes.Steps.Add(new DarcyTransientStep {
                    Day = (st + 1) * dtDays,
                    PitWaterLevelZ = acCnt > 0 ? pitSum / acCnt : built.MinPitZ,
                    TotalSeepageM3PerDay = seepS * 86400.0,
                    TotalWellSinkM3PerDay = tRes.TotalWellSinkM3PerDay * pumpScale,
                    MaxDrawdownM = maxDd,
                    ActiveSeepageCount = acCnt
                });
            }

            double[] finalH = stepHeads[^1];
            var finalDd = new double[n];
            for (int i = 0; i < n; ++i)
                finalDd[i] = built.ActiveNode[i] ? Math.Max(0.0, built.ShallowHead - finalH[i]) : 0.0;

            tRes.FinalHeadM = finalH;
            tRes.FinalDrawdownM = finalDd;
            tRes.MaxDrawdownM = lastMaxDd;
            tRes.FinalPitWaterLevelZ = tRes.Steps[^1].PitWaterLevelZ;
            tRes.Ok = true;

            // Populate strat.Darcy so downstream gauge calibration and 3D slope stability use exact stratified 3D sampling
            var d = strat.Darcy;
            d.HeadM = finalH;
            d.DrawdownM = finalDd;
            d.NodalFluxM3PerS = stepFluxes[^1];
            d.ActiveSeepage = stepActiveSeep[^1];
            d.MaxDrawdownM = lastMaxDd;
            d.PitWaterLevelZ = tRes.FinalPitWaterLevelZ;
            d.TotalSeepageM3PerDay = tRes.Steps[^1].TotalSeepageM3PerDay;
            d.TotalWellSinkM3PerDay = tRes.Steps[^1].TotalWellSinkM3PerDay;
            d.ActiveSeepageCount = tRes.Steps[^1].ActiveSeepageCount;
            d.SeepageIterations = steps;
            d.DegenerateTetCount = degTets;
            d.Converged = conv;
            d.SolveMs = tRes.SolveMs;
            d.Ok = true;
            d.CustomHeadSampler3D = (x, y, z) => SampleDarcyHead3D(d, x, y, z, strat);
            tRes.CustomHeadSampler3D = d.CustomHeadSampler3D;

            BuildStratifiedWaterSurfaces(built, finalH, lastMaxDd, out var wtSurf, out var ddSurf);
            tRes.WaterTableSurface = wtSurf;
            tRes.DrawdownMapSurface = ddSurf;
            d.WaterTableSurface = wtSurf;
            d.DrawdownMapSurface = ddSurf;
            return (tRes, strat);
        }

        sealed class StratifiedProblemData
        {
            public DgmTileStore Store;
            public StratifiedDarcyResult Result;
            public TetMesh3 Mesh;
            public double[] TetK;
            public bool[] ActiveNode;
            public double[] SurfGrid;
            public double[] RechargeSources;
            public double[] WellSources;
            public double[] TotalSources;
            public double[] InitialUndisturbedHead;
            public List<int> DirNodes;
            public List<double> DirHeads;
            public List<int> SeepNodes;
            public List<double> SeepZ;
            public double ShallowHead;
            public double MinPitZ;
            public int Nx, Ny, Nz, Sx, Sy, Sz;
        }

        static void BuildStratifiedWaterSurfaces(StratifiedProblemData b, double[] head, double maxDd, out SubsurfaceMesh wtSurf, out SubsurfaceMesh ddSurf)
        {
            // Keep the 3D FEM solve fast on (nx x ny x 8), but resample display surfaces onto a fine terrain-hugging grid
            // (up to 160x160) so drawdown drapes follow stepped open-pit benches smoothly instead of poking through with 900 m triangles.
            int sx = b.Sx, sy = b.Sy, sz = b.Sz, nx = b.Nx, ny = b.Ny, nz = b.Nz;
            var coarseHead = new double[sx * sy];
            for (int j = 0; j <= ny; ++j)
                for (int i = 0; i <= nx; ++i) {
                    int cIdx = j * sx + i;
                    int topK = nz;
                    while (topK > 0 && !b.ActiveNode[cIdx * sz + topK]) topK--;
                    coarseHead[cIdx] = head[cIdx * sz + topK];
                }

            int dispN = b.Store != null && b.Store.Tiles != null ? Math.Clamp(Math.Max(nx * 4, 160), nx, 160) : nx;
            int dsx = dispN + 1, dsy = dispN + 1;
            double wM = b.Result.WidthM, hM = b.Result.HeightM;
            var posWT = new System.Numerics.Vector3[dsx * dsy];
            var colWT = new System.Numerics.Vector3[dsx * dsy];
            var posDD = new System.Numerics.Vector3[dsx * dsy];
            var colDD = new System.Numerics.Vector3[dsx * dsy];
            double normDd = Math.Max(1.0, maxDd);

            for (int j = 0; j <= dispN; ++j) {
                double fy = (double)j / dispN * ny;
                int iy0 = Math.Min(ny - 1, (int)Math.Floor(fy)), iy1 = iy0 + 1;
                double ty = fy - iy0;
                double y = hM * j / dispN;
                for (int i = 0; i <= dispN; ++i) {
                    double fx = (double)i / dispN * nx;
                    int ix0 = Math.Min(nx - 1, (int)Math.Floor(fx)), ix1 = ix0 + 1;
                    double tx = fx - ix0;
                    double x = wM * i / dispN;

                    double h00 = coarseHead[iy0 * sx + ix0], h10 = coarseHead[iy0 * sx + ix1];
                    double h01 = coarseHead[iy1 * sx + ix0], h11 = coarseHead[iy1 * sx + ix1];
                    double hTop = (h00 * (1.0 - tx) + h10 * tx) * (1.0 - ty) + (h01 * (1.0 - tx) + h11 * tx) * ty;
                    double zSurf = b.Store != null && b.Store.Tiles != null
                        ? b.Store.SampleHeight(Math.Clamp(x, 0.0, wM - 1.0), Math.Clamp(y, 0.0, hM - 1.0))
                        : (b.SurfGrid[iy0 * sx + ix0] * (1.0 - tx) + b.SurfGrid[iy0 * sx + ix1] * tx) * (1.0 - ty)
                          + (b.SurfGrid[iy1 * sx + ix0] * (1.0 - tx) + b.SurfGrid[iy1 * sx + ix1] * tx) * ty;

                    int dIdx = j * dsx + i;
                    double dd = Math.Max(0.0, b.ShallowHead - hTop);
                    float u = (float)Math.Clamp(dd / normDd, 0.0, 1.0);
                    posWT[dIdx] = new System.Numerics.Vector3((float)x, (float)y, (float)hTop);
                    colWT[dIdx] = new System.Numerics.Vector3(0.08f, 0.55f + 0.30f * (1f - u), 0.95f);
                    posDD[dIdx] = new System.Numerics.Vector3((float)x, (float)y, (float)zSurf + 2.5f);
                    colDD[dIdx] = u < 0.5f
                        ? System.Numerics.Vector3.Lerp(new System.Numerics.Vector3(0.10f, 0.78f, 0.45f), new System.Numerics.Vector3(0.95f, 0.80f, 0.15f), u * 2f)
                        : System.Numerics.Vector3.Lerp(new System.Numerics.Vector3(0.95f, 0.80f, 0.15f), new System.Numerics.Vector3(0.92f, 0.18f, 0.18f), (u - 0.5f) * 2f);
                }
            }
            var idx = new List<uint>(dispN * dispN * 6);
            for (int j = 0; j < dispN; ++j)
                for (int i = 0; i < dispN; ++i) {
                    uint a = (uint)(j * dsx + i), bIdx = a + 1, c = a + (uint)dsx, d = c + 1;
                    idx.Add(a); idx.Add(bIdx); idx.Add(d);
                    idx.Add(a); idx.Add(d); idx.Add(c);
                }
            uint[] idxArr = idx.ToArray();
            wtSurf = new SubsurfaceMesh { Positions = posWT, Colors = colWT, Indices = idxArr };
            ddSurf = new SubsurfaceMesh { Positions = posDD, Colors = colDD, Indices = idxArr };
        }

        static StratifiedProblemData BuildStratifiedProblem(
            DgmTileStore store,
            PlanWater water,
            IReadOnlyList<NrwGroundwaterGauge> gauges,
            double kSand,
            double kClay,
            double kCoal,
            bool useFaultBarrier,
            int nx,
            int ny,
            bool useShallowInfiltrationRim)
        {
            var outRes = new StratifiedDarcyResult { Nx = nx, Ny = ny, Nz = 8 };
            var darcy = new DarcyResult();
            outRes.Darcy = darcy;
            var prob = new StratifiedProblemData { Store = store, Result = outRes, Nx = nx, Ny = ny, Nz = 8, Sx = nx + 1, Sy = ny + 1, Sz = 9 };
            if (store == null || store.Tiles == null) return prob;
            water ??= new PlanWater();

            double w = store.WidthMetres, hSpan = store.HeightMetres;
            outRes.WidthM = w; outRes.HeightM = hSpan;

            // Depth-aware regional outer boundary head from NRW gauges (shallow perched vs deep drained Erft-Scholle)
            double shallowHead = ComputeRegionalHeadBaseline(store, gauges, water);
            double midHead = shallowHead - 40.0;
            double deepHead = shallowHead - 140.0;
            double shPlaneA = shallowHead, shPlaneBx = 0.0, shPlaneBy = 0.0;
            double shMin = shallowHead - 80.0, shMax = shallowHead + 40.0;
            double midMin = midHead - 60.0, midMax = midHead + 50.0;
            if (gauges != null && gauges.Count >= 5) {
                var shGauges = gauges.Where(g => ClassifyGaugeStorey(g) == 0 && double.IsFinite(g.ObservedHeadZ)).ToList();
                var sh = shGauges.Select(g => g.ObservedHeadZ).OrderBy(v => v).ToList();
                var md = gauges.Where(g => ClassifyGaugeStorey(g) == 1 && double.IsFinite(g.ObservedHeadZ)).Select(g => g.ObservedHeadZ).OrderBy(v => v).ToList();
                var dp = gauges.Where(g => ClassifyGaugeStorey(g) == 2 && double.IsFinite(g.ObservedHeadZ)).Select(g => g.ObservedHeadZ).OrderBy(v => v).ToList();
                if (sh.Count >= 3) {
                    shallowHead = sh[sh.Count / 2];
                    shPlaneA = shallowHead;
                    shMin = sh[0];
                    shMax = sh[sh.Count - 1];
                }
                if (md.Count >= 2) {
                    midHead = md[md.Count / 2];
                    midMin = md[0];
                    midMax = md[md.Count - 1];
                }
                if (dp.Count >= 2) deepHead = dp[dp.Count / 2];

                // Fit a 3-parameter regional hydraulic gradient plane h(x,y) = a + bx*u + by*v on shallow gauges
                // to represent the natural SSW->NNE regional water-table slope across the 20 km box (Eifel foreland -> Erft valley)
                if (shGauges.Count >= 6) {
                    double s00 = 0, s01 = 0, s02 = 0, s11 = 0, s12 = 0, s22 = 0;
                    double r0 = 0, r1 = 0, r2 = 0;
                    foreach (var g in shGauges) {
                        double u = (g.LocalX - w * 0.5) / Math.Max(1.0, w);
                        double v = (g.LocalY - hSpan * 0.5) / Math.Max(1.0, hSpan);
                        double hv = g.ObservedHeadZ;
                        s00 += 1.0; s01 += u; s02 += v;
                        s11 += u * u; s12 += u * v; s22 += v * v;
                        r0 += hv; r1 += u * hv; r2 += v * hv;
                    }
                    double det = s00 * (s11 * s22 - s12 * s12)
                               - s01 * (s01 * s22 - s12 * s02)
                               + s02 * (s01 * s12 - s11 * s02);
                    if (Math.Abs(det) > 1e-9) {
                        double da = r0 * (s11 * s22 - s12 * s12) - s01 * (r1 * s22 - s12 * r2) + s02 * (r1 * s12 - s11 * r2);
                        double db = s00 * (r1 * s22 - s12 * r2) - r0 * (s01 * s22 - s12 * s02) + s02 * (s01 * r2 - r1 * s02);
                        double dc = s00 * (s11 * r2 - r1 * s12) - s01 * (s01 * r2 - r1 * s02) + r0 * (s01 * s12 - s11 * s02);
                        shPlaneA = da / det;
                        shPlaneBx = db / det;
                        shPlaneBy = dc / det;
                    }
                }
            }
            outRes.ShallowOuterHeadZ = shallowHead;
            outRes.MidOuterHeadZ = midHead;
            outRes.DeepOuterHeadZ = deepHead;
            darcy.FarFieldHeadZ = shallowHead;
            prob.ShallowHead = shallowHead;

            // Borehole-calibrated 8-layer depths below undisturbed natural ground (zero overlap with NRW OpenHygrisC screen depths):
            // 0=sub-seam sand (Stw 6: 323m), 1=coal seam, 2=deep clay, 3=Hauptkies sand (Stw 5: 238-266m),
            // 4=mid clay (Indener Ton: 185-225m), 5=mid sand (Stw 3-4: 69-181m), 6=upper clay (Reuverton/Rotton: 60-85m),
            // 7=shallow Quaternary/Pliocene sand (Stw 1-2: 3-58m)
            double[] layerDepths = { 470.0, 395.0, 330.0, 300.0, 225.0, 185.0, 85.0, 60.0, 0.0 };
            int[] layerClass = { 0, 3, 2, 0, 2, 0, 2, 0 }; // 0=sand, 2=clay aquitard, 3=coal
            int nz = 8;
            int sx = nx + 1, sy = ny + 1, sz = nz + 1;

            var swMesh = System.Diagnostics.Stopwatch.StartNew();
            var mesh = new TetMesh3();
            var surfGrid = new double[sx * sy];
            double minPitZ = double.PositiveInfinity;

            double rimRefZ = shallowHead + (water.WaterTableDepthM > 0 ? water.WaterTableDepthM : 12.0);
            var targetZGrid = new double[sx * sy * sz];
            var activeNode = new bool[sx * sy * sz];
            for (int j = 0; j <= ny; ++j) {
                double y = hSpan * j / ny;
                for (int i = 0; i <= nx; ++i) {
                    double x = w * i / nx;
                    double zSurf = store.SampleHeight(Math.Clamp(x, 0, w - 1), Math.Clamp(y, 0, hSpan - 1));
                    surfGrid[j * sx + i] = zSurf;
                    if (zSurf < minPitZ) minPitZ = zSurf;
                    double natGroundZ = zSurf < rimRefZ - 45.0
                        ? rimRefZ
                        : Math.Min(zSurf, rimRefZ + 25.0);

                    int colBase = (j * sx + i) * sz;
                    for (int k = 0; k < sz; ++k) {
                        double zHor = k == nz
                            ? Math.Max(zSurf, natGroundZ)
                            : (natGroundZ - layerDepths[k]);
                        targetZGrid[colBase + k] = zHor;
                        mesh.Vertices.Add(new Vector3d(x, y, zHor));
                    }
                    for (int k = 1; k < sz; ++k) {
                        var vPrev = mesh.Vertices[colBase + k - 1];
                        var vCur = mesh.Vertices[colBase + k];
                        if (vCur.z < vPrev.z + 1.0)
                            mesh.Vertices[colBase + k] = new Vector3d(vCur.x, vCur.y, vPrev.z + 1.0);
                    }
                }
            }
            darcy.MinPitFloorZ = minPitZ;
            prob.MinPitZ = minPitZ;
            prob.SurfGrid = surfGrid;

            var tetK = new List<double>(nx * ny * nz * 5);
            void AddTet(int a, int b, int c, int d, double kVal)
            {
                Vector3d va = mesh.Vertices[a], vb = mesh.Vertices[b], vc = mesh.Vertices[c], vd = mesh.Vertices[d];
                double v6 = (vb - va).Dot((vc - va).Cross(vd - va));
                if (Math.Abs(v6) < 1e-6) return;
                if (v6 < 0.0) (c, d) = (d, c);
                mesh.Tets.Add(new Index4i(a, b, c, d));
                tetK.Add(kVal);
                activeNode[a] = activeNode[b] = activeNode[c] = activeNode[d] = true;
            }

            double midX = w * 0.5, midY = hSpan * 0.5;
            var hexActive = new bool[nx * ny * nz];
            for (int j = 0; j < ny; ++j) {
                for (int i = 0; i < nx; ++i) {
                    int b00 = (j * sx + i) * sz;
                    int b10 = (j * sx + (i + 1)) * sz;
                    int b01 = ((j + 1) * sx + i) * sz;
                    int b11 = ((j + 1) * sx + (i + 1)) * sz;
                    double cellX = w * (i + 0.5) / nx;
                    double cellY = hSpan * (j + 0.5) / ny;
                    double avgSurf = 0.25 * (surfGrid[j * sx + i] + surfGrid[j * sx + i + 1] + surfGrid[(j + 1) * sx + i] + surfGrid[(j + 1) * sx + i + 1]);
                    double faultCoord = (cellX - midX) * 0.7 - (cellY - midY) * 0.7 - 1200.0;
                    bool inFault = useFaultBarrier && Math.Abs(faultCoord) <= Math.Max(220.0, w / nx * 0.75);

                    for (int k = 0; k < nz; ++k) {
                        int v000 = b00 + k, v100 = b10 + k, v010 = b01 + k, v110 = b11 + k;
                        int v001 = v000 + 1, v101 = v100 + 1, v011 = v010 + 1, v111 = v110 + 1;
                        double avgMidHor = 0.125 * (targetZGrid[v000] + targetZGrid[v100] + targetZGrid[v010] + targetZGrid[v110]
                                                  + targetZGrid[v001] + targetZGrid[v101] + targetZGrid[v011] + targetZGrid[v111]);
                        bool hexIsPit = avgSurf < rimRefZ - 45.0;
                        if (k > 0 && hexIsPit && avgMidHor > avgSurf) continue;

                        double avgThick = 0.25 * ((mesh.Vertices[v001].z - mesh.Vertices[v000].z)
                                                + (mesh.Vertices[v101].z - mesh.Vertices[v100].z)
                                                + (mesh.Vertices[v011].z - mesh.Vertices[v010].z)
                                                + (mesh.Vertices[v111].z - mesh.Vertices[v110].z));
                        if (avgThick < 0.8) continue;

                        hexActive[(j * nx + i) * nz + k] = true;
                        int cls = layerClass[k];
                        // Deep coarse Hauptkies / sub-seam gravels (k=0, k=3) have ~2.5x higher conductivity than finer upper terrace sands
                        double sandK = (k == 0 || k == 3) ? (kSand * 2.5) : kSand;
                        double kv = cls == 2 ? (kClay * 0.02) : cls == 3 ? kCoal : sandK;
                        if (inFault && cls != 2) kv = Math.Min(kv, Math.Max(kClay * 0.5, kv * 0.02));

                        if (((i + j + k) & 1) == 0) {
                            AddTet(v000, v100, v010, v001, kv);
                            AddTet(v100, v110, v010, v111, kv);
                            AddTet(v100, v001, v101, v111, kv);
                            AddTet(v010, v011, v001, v111, kv);
                            AddTet(v100, v010, v001, v111, kv);
                        } else {
                            AddTet(v100, v110, v000, v101, kv);
                            AddTet(v000, v110, v010, v011, kv);
                            AddTet(v000, v001, v101, v011, kv);
                            AddTet(v110, v101, v111, v011, kv);
                            AddTet(v000, v110, v011, v101, kv);
                        }
                    }
                }
            }
            swMesh.Stop();
            darcy.TetMs = swMesh.Elapsed.TotalMilliseconds;
            darcy.Mesh = mesh;
            outRes.ActiveNode = activeNode;
            prob.Mesh = mesh;
            prob.TetK = tetK.ToArray();
            prob.ActiveNode = activeNode;

            double OuterHeadAt(double x, double y, int k)
            {
                double u = (x - w * 0.5) / Math.Max(1.0, w);
                double v = (y - hSpan * 0.5) / Math.Max(1.0, hSpan);
                double shLocal = Math.Clamp(shPlaneA + shPlaneBx * u + shPlaneBy * v, shMin, shMax);
                double midLocal = Math.Clamp(midHead + 0.45 * (shPlaneBx * u + shPlaneBy * v), midMin, midMax);
                if (k >= 7) return shLocal;                        // Shallow perched terraces (Stockwerk 1-2)
                if (k == 6) return 0.5 * (shLocal + midLocal);     // Upper clay aquitard transition
                if (k == 5) return midLocal;                       // Mid aquifer (Stockwerk 3-4)
                if (k == 4) return 0.5 * (midLocal + deepHead);    // Mid clay aquitard transition
                return deepHead;                                   // Deep drained Erft-Scholle (Stockwerk 5-6)
            }

            bool IsExposedToExcavatedAir(int i, int j, int k)
            {
                for (int dj = -1; dj <= 0; ++dj) {
                    int hj = j + dj;
                    if (hj < 0 || hj >= ny) continue;
                    for (int di = -1; di <= 0; ++di) {
                        int hi = i + di;
                        if (hi < 0 || hi >= nx) continue;
                        if (k < nz && !hexActive[(hj * nx + hi) * nz + k]) return true;
                    }
                }
                return false;
            }

            var dirNodes = new List<int>();
            var dirHeads = new List<double>();
            var seepNodes = new List<int>();
            var seepZ = new List<double>();
            var initHead = new double[mesh.Vertices.Count];

            for (int j = 0; j <= ny; ++j) {
                for (int i = 0; i <= nx; ++i) {
                    int colBase = (j * sx + i) * sz;
                    bool onBorder = (i == 0 || i == nx || j == 0 || j == ny);
                    double zSurf = surfGrid[j * sx + i];
                    bool isExcavatedPit = zSurf < rimRefZ - 45.0;

                    int topActiveK = -1;
                    for (int k = nz; k >= 0; --k)
                        if (activeNode[colBase + k]) { topActiveK = k; break; }

                    for (int k = 0; k < sz; ++k) {
                        int vid = colBase + k;
                        var pt = mesh.Vertices[vid];
                        initHead[vid] = activeNode[vid] ? OuterHeadAt(pt.x, pt.y, k) : zSurf;
                        if (!activeNode[vid]) {
                            dirNodes.Add(vid);
                            dirHeads.Add(zSurf);
                            continue;
                        }
                        if (onBorder) {
                            dirNodes.Add(vid);
                            dirHeads.Add(OuterHeadAt(pt.x, pt.y, k));
                        } else {
                            // When Hambach's shallow infiltration/cutoff rim is active, upper bench faces in Stockwerk 1-2 (k >= 7)
                            // are protected from free lateral pit-wall drainage; deeper storeys (k <= 6) and the pit floor drain freely.
                            bool allowSeepHere = !useShallowInfiltrationRim || k <= 6;
                            if (allowSeepHere && ((isExcavatedPit && k == topActiveK) || (k < nz && IsExposedToExcavatedAir(i, j, k)))) {
                                seepNodes.Add(vid);
                                seepZ.Add(pt.z);
                            }
                        }
                    }
                }
            }

            var rechargeSources = new double[mesh.Vertices.Count];
            var wellSources = new double[mesh.Vertices.Count];
            var totalSources = new double[mesh.Vertices.Count];
            double cellAreaM2 = (w / nx) * (hSpan / ny);
            double rechargeMps = 0.20 / (365.25 * 86400.0);
            for (int j = 1; j < ny; ++j)
                for (int i = 1; i < nx; ++i) {
                    if (surfGrid[j * sx + i] >= rimRefZ - 45.0) {
                        int colBase = (j * sx + i) * sz;
                        for (int k = nz; k >= 0; --k) {
                            if (activeNode[colBase + k]) {
                                double q = rechargeMps * cellAreaM2;
                                rechargeSources[colBase + k] += q;
                                totalSources[colBase + k] += q;
                                break;
                            }
                        }
                    }
                }

            // Distribute each replacement gallery well across a 5-column Peaceman-scale footprint (representing ~20 real rim wells per node)
            // so single-node FEM singularities do not pull well head below the pump intake while conserving 100% of total pumping mass.
            var stencil = new (int dx, int dy, double wt)[] { (0, 0, 0.50), (-1, 0, 0.125), (1, 0, 0.125), (0, -1, 0.125), (0, 1, 0.125) };
            double totalWellS = 0.0;
            for (int wi = 0; wi < water.Wells.Count; ++wi) {
                double qH = MineWater.EffectiveWellRateM3PerH(water, wi);
                if (qH <= 0.0) continue;
                var well = water.Wells[wi];
                int ix0 = Math.Clamp((int)Math.Round(well.X / w * nx), 1, nx - 1);
                int iy0 = Math.Clamp((int)Math.Round(well.Y / hSpan * ny), 1, ny - 1);
                double zSurf0 = surfGrid[iy0 * sx + ix0];
                double zTop = zSurf0 - well.ScreenTopM;
                double zBot = zSurf0 - well.ScreenBottomM;

                var weightedHits = new List<(int vid, double wt)>();
                double wSum = 0.0;
                foreach (var st in stencil) {
                    int cx = ix0 + st.dx, cy = iy0 + st.dy;
                    if (cx < 1 || cx >= nx || cy < 1 || cy >= ny) continue;
                    int colBase = (cy * sx + cx) * sz;
                    var colHits = new List<int>();
                    for (int k = 0; k <= Math.Min(4, nz); ++k) {
                        if (!activeNode[colBase + k]) continue;
                        double vz = mesh.Vertices[colBase + k].z;
                        if (vz <= zTop + 20.0 && vz >= zBot - 20.0) colHits.Add(colBase + k);
                    }
                    if (colHits.Count == 0) {
                        for (int k = Math.Min(3, nz); k >= 0; --k)
                            if (activeNode[colBase + k]) { colHits.Add(colBase + k); break; }
                    }
                    if (colHits.Count > 0) {
                        double eachW = st.wt / colHits.Count;
                        foreach (int vid in colHits) {
                            weightedHits.Add((vid, eachW));
                            wSum += eachW;
                        }
                    }
                }
                if (weightedHits.Count > 0 && wSum > 0.0) {
                    double qS = qH / 3600.0;
                    totalWellS += qS;
                    foreach (var (vid, wt) in weightedHits) {
                        double share = qS * (wt / wSum);
                        wellSources[vid] -= share;
                        totalSources[vid] -= share;
                    }
                }
            }
            darcy.TotalWellSinkM3PerDay = totalWellS * 86400.0;

            prob.DirNodes = dirNodes;
            prob.DirHeads = dirHeads;
            prob.SeepNodes = seepNodes;
            prob.SeepZ = seepZ;
            prob.RechargeSources = rechargeSources;
            prob.WellSources = wellSources;
            prob.TotalSources = totalSources;
            prob.InitialUndisturbedHead = initHead;
            return prob;
        }

        /// <summary>
        /// Generates a distributed replacement well gallery (e.g. 24 wells, ~245 Mm3/yr total matching published Hambach dewatering scale)
        /// evenly spaced around the OSM Tagebau Hambach outline (or a fallback pit ring), inset onto the mining rim.
        /// </summary>
        public static (List<WaterWell> wells, List<WaterPump> pumps) BuildOsmRimWellGallery(
            DgmTileStore store,
            IReadOnlyList<IReadOnlyList<(double X, double Y)>> osmRings,
            int wellCount = 20,
            double totalRateM3PerH = 28000.0)
        {
            var wells = new List<WaterWell>();
            var pumps = new List<WaterPump>();
            if (store == null || wellCount <= 0) return (wells, pumps);
            wellCount = Math.Clamp(wellCount, 4, 20); // PlanWater.Validate caps pumps/wells at 20

            // Pick the largest closed ring (Tagebau Hambach outer boundary)
            IReadOnlyList<(double X, double Y)> ring = null;
            if (osmRings != null && osmRings.Count > 0) {
                ring = osmRings.OrderByDescending(r => r.Count).FirstOrDefault(r => r.Count >= 4);
            }
            if (ring == null) {
                // Fallback circle around central pit
                double cx0 = store.WidthMetres * 0.5, cy0 = store.HeightMetres * 0.5, rad = Math.Min(store.WidthMetres, store.HeightMetres) * 0.25;
                var fb = new List<(double X, double Y)>();
                for (int i = 0; i < 64; ++i) {
                    double a = 2.0 * Math.PI * i / 64.0;
                    fb.Add((cx0 + rad * Math.Cos(a), cy0 + rad * Math.Sin(a)));
                }
                ring = fb;
            }

            // Compute ring centroid and cumulative arc length
            double rcx = 0, rcy = 0;
            foreach (var pt in ring) { rcx += pt.X; rcy += pt.Y; }
            rcx /= ring.Count; rcy /= ring.Count;

            var cum = new double[ring.Count + 1];
            for (int i = 0; i < ring.Count; ++i) {
                var a = ring[i];
                var b = ring[(i + 1) % ring.Count];
                cum[i + 1] = cum[i] + Math.Sqrt((b.X - a.X) * (b.X - a.X) + (b.Y - a.Y) * (b.Y - a.Y));
            }
            double perim = cum[ring.Count];
            if (perim < 10.0) return (wells, pumps);

            double qEach = totalRateM3PerH / wellCount;
            double pumpCap = Math.Ceiling(qEach * 1.15 / 50.0) * 50.0;
            for (int k = 0; k < wellCount; ++k) {
                double target = perim * k / wellCount;
                int seg = 0;
                while (seg + 1 < ring.Count && cum[seg + 1] < target) seg++;
                double segLen = Math.Max(1e-6, cum[seg + 1] - cum[seg]);
                double t = Math.Clamp((target - cum[seg]) / segLen, 0.0, 1.0);
                var a = ring[seg];
                var b = ring[(seg + 1) % ring.Count];
                double wx = a.X + (b.X - a.X) * t;
                double wy = a.Y + (b.Y - a.Y) * t;
                // Step 120 m inward toward pit centre so replacement sink sits right along the active quarry rim
                double dx = rcx - wx, dy = rcy - wy, dl = Math.Sqrt(dx * dx + dy * dy);
                if (dl > 200.0) { wx += dx / dl * 120.0; wy += dy / dl * 120.0; }
                wx = Math.Clamp(wx, 50.0, store.WidthMetres - 50.0);
                wy = Math.Clamp(wy, 50.0, store.HeightMetres - 50.0);

                wells.Add(new WaterWell {
                    Name = $"RimSink_{k + 1:D2}",
                    X = wx,
                    Y = wy,
                    DepthM = 310.0,
                    ScreenTopM = 120.0,
                    ScreenBottomM = 300.0,
                    QM3PerH = Math.Round(qEach, 1),
                    StartDay = -365.0
                });
                pumps.Add(new WaterPump {
                    Name = $"RimPump_{k + 1:D2}",
                    CapacityM3PerH = pumpCap,
                    WellIndex = k,
                    Enabled = true
                });
            }
            return (wells, pumps);
        }

        /// <summary>
        /// Runs a deterministic 6-scenario hydrogeological sensitivity sweep (varying K_sand, K_clay, Erftsprung fault barrier,
        /// and pumping rate) against real NRW monitoring gauges.
        /// </summary>
        public static GroundwaterSensitivityReport RunSensitivitySweep(
            DgmTileStore store,
            PlanWater baseWater,
            IReadOnlyList<NrwGroundwaterGauge> gauges,
            double baseKSand = 5e-5,
            double baseKClay = 1e-7,
            double baseKCoal = 5e-6)
        {
            double regionalHead = ComputeRegionalHeadBaseline(store, gauges, baseWater);
            var report = new GroundwaterSensitivityReport {
                GaugeCount = gauges?.Count ?? 0,
                RegionalHeadZ = regionalHead
            };
            if (store == null) return report;

            var scenarios = new (string name, double ksMult, double kcMult, bool fault, double pumpScale, bool infilRim)[] {
                ("Baseline (calibrated rim)",      1.00, 1.0, true,  1.0, true),
                ("Low K_sand (0.25x)",             0.25, 1.0, true,  1.0, true),
                ("High K_sand (4.0x)",             4.00, 1.0, true,  1.0, true),
                ("Tight clay aquitard (0.1x)",     1.00, 0.1, true,  1.0, true),
                ("No Erftsprung fault barrier",    1.00, 1.0, false, 1.0, true),
                ("No shallow infiltration rim",    1.00, 1.0, true,  1.0, false),
                ("Post-2030 reduced pump (0.5x)",  1.00, 1.0, true,  0.5, true),
            };

            double bestRmse = double.PositiveInfinity;
            foreach (var sc in scenarios) {
                var wCopy = new PlanWater {
                    WaterTableDepthM = baseWater?.WaterTableDepthM ?? 12.0,
                    PitMinDepthM = baseWater?.PitMinDepthM ?? 20.0,
                    PumpEfficiency = baseWater?.PumpEfficiency ?? 0.65,
                    HorizonDays = baseWater?.HorizonDays ?? 365
                };
                if (baseWater != null) {
                    foreach (var wl in baseWater.Wells)
                        wCopy.Wells.Add(new WaterWell {
                            Name = wl.Name, X = wl.X, Y = wl.Y, DepthM = wl.DepthM,
                            ScreenTopM = wl.ScreenTopM, ScreenBottomM = wl.ScreenBottomM,
                            QM3PerH = wl.QM3PerH * sc.pumpScale, StartDay = wl.StartDay
                        });
                    foreach (var pm in baseWater.Pumps)
                        wCopy.Pumps.Add(new WaterPump {
                            Name = pm.Name, CapacityM3PerH = pm.CapacityM3PerH * sc.pumpScale,
                            WellIndex = pm.WellIndex, Enabled = pm.Enabled
                        });
                }

                // Solve on the borehole-calibrated multi-storey 3D tetrahedral mesh (3 explicit clay aquitards)
                var strat = SolveStratifiedDarcy(
                    store, wCopy, gauges,
                    kSand: baseKSand * sc.ksMult,
                    kClay: baseKClay * sc.kcMult,
                    kCoal: baseKCoal,
                    useFaultBarrier: sc.fault,
                    useShallowInfiltrationRim: sc.infilRim);
                var cal = EvaluateAgainstGauges(store, strat.Darcy, gauges, strat);
                double seepYr = strat.Darcy.TotalSeepageM3PerDay * 365.25 / 1e6;
                double wellYr = strat.Darcy.TotalWellSinkM3PerDay * 365.25 / 1e6;

                var row = new GroundwaterScenarioRow {
                    Name = sc.name,
                    KSand = baseKSand * sc.ksMult,
                    KClay = baseKClay * sc.kcMult,
                    KCoal = baseKCoal,
                    FaultBarrier = sc.fault,
                    PumpingScale = sc.pumpScale,
                    FarFieldHeadZ = strat.ShallowOuterHeadZ,
                    MaxDrawdownM = strat.Darcy.MaxDrawdownM,
                    SeepageMm3PerYr = seepYr,
                    WellPumpMm3PerYr = wellYr,
                    GaugeRmseM = cal.Count > 0 ? cal.RmseM : double.NaN,
                    GaugeBiasM = cal.Count > 0 ? cal.MeanBiasM : double.NaN,
                    ShallowRmseM = cal.Shallow != null && cal.Shallow.Count > 0 ? cal.Shallow.RmseM : double.NaN,
                    DeepRmseM = cal.Deep != null && cal.Deep.Count > 0 ? cal.Deep.RmseM : double.NaN,
                    Converged = strat.Darcy.Converged
                };
                report.Rows.Add(row);
                if (cal.Count > 0 && cal.RmseM < bestRmse) {
                    bestRmse = cal.RmseM;
                    report.BestScenarioByRmse = sc.name;
                }
            }
            return report;
        }

        /// <summary>Physical hydraulic lifting energy in GWh: E = (rho * g * V * H) / (eta * 3.6e12). For 1 Mm3 and 100 m @ eta=0.70 -> ~0.3893 GWh.</summary>
        public static double ComputeLiftingEnergyGWh(double volumeMm3, double meanLiftM, double efficiency)
        {
            if (volumeMm3 <= 0.0 || meanLiftM <= 0.0) return 0.0;
            double eta = Math.Clamp(efficiency, 0.1, 1.0);
            return (volumeMm3 * 1e9 * 9.81 * meanLiftM) / (eta * 3.6e12);
        }

        /// <summary>
        /// Evaluates indicative hydro-economic pumping energy and multi-phase lifecycle costs (Active -> Post-2030 Transition Rebound
        /// -> Long-Term Erftaue Management + Rhine Pipeline Lake-Filling) directly from solved 3D stratified Darcy heads and pit volume.
        /// NON-CERTIFIED / indicative demo estimate only.
        /// </summary>
        public static HydroEconomicReport EvaluateHydroEconomics(
            DgmTileStore store,
            PlanWater water,
            IReadOnlyList<NrwGroundwaterGauge> gauges,
            StratifiedDarcyResult steadyStrat,
            DarcyTransientResult reboundTransient = null,
            double electricityEurPerKWh = 0.14,
            double rhineFeeEurPerM3 = 0.08,
            double erftaueLongTermMm3PerYr = 90.0,
            double erftaueLiftM = 45.0,
            double pitLakeTargetZ = 65.0)
        {
            water ??= new PlanWater();
            double eta = Math.Clamp(water.PumpEfficiency > 0.05 ? water.PumpEfficiency : 0.70, 0.1, 1.0);
            double price = Math.Clamp(electricityEurPerKWh, 0.01, 2.0);
            var rep = new HydroEconomicReport {
                PumpEfficiency = eta,
                ElectricityEurPerKWh = price,
                PitLakeTargetZ = pitLakeTargetZ,
                RhineFeeEurPerM3 = rhineFeeEurPerM3
            };
            if (store == null || store.Tiles == null) return rep;

            var strat = steadyStrat ?? SolveStratifiedDarcy(store, water, gauges);
            var darcy = strat.Darcy;
            double rimRefZ = strat.ShallowOuterHeadZ + (water.WaterTableDepthM > 0 ? water.WaterTableDepthM : 12.0);

            HydroEconomicPhase BuildPhase(string name, double wellMm3, double wellLiftM, double seepMm3, double seepLiftM)
            {
                double eWell = ComputeLiftingEnergyGWh(wellMm3, wellLiftM, eta);
                double eSeep = ComputeLiftingEnergyGWh(seepMm3, seepLiftM, eta);
                double eTot = eWell + eSeep;
                double vTot = wellMm3 + seepMm3;
                double wLift = vTot > 1e-6 ? (wellMm3 * wellLiftM + seepMm3 * seepLiftM) / vTot : 0.0;
                return new HydroEconomicPhase {
                    PhaseName = name,
                    VolumeMm3PerYr = vTot,
                    WellVolumeMm3PerYr = wellMm3,
                    SeepageVolumeMm3PerYr = seepMm3,
                    MeanLiftM = wLift,
                    EnergyGWhPerYr = eTot,
                    PowerCostLowMEurPerYr = eTot * 0.10,   // 1 GWh * 0.10 EUR/kWh = 0.10 MEUR
                    PowerCostBaseMEurPerYr = eTot * price,
                    PowerCostHighMEurPerYr = eTot * 0.20,
                    IndicativeTotalOmMEurPerYr = eTot * price * 3.0
                };
            }

            // Phase 1: Active Dewatering (Present) — exact per-well lift from solved 3D stratified Darcy head!
            double activeWellMm3 = 0.0, activeWellLiftWeighted = 0.0;
            for (int i = 0; i < water.Wells.Count; ++i) {
                double qH = MineWater.EffectiveWellRateM3PerH(water, i);
                if (qH <= 0.0) continue;
                var wl = water.Wells[i];
                double vYr = qH * 8766.0 / 1e6;
                double zSurf = store.SampleHeight(Math.Clamp(wl.X, 0, store.WidthMetres - 1), Math.Clamp(wl.Y, 0, store.HeightMetres - 1));
                double screenMidZ = zSurf - 0.5 * (wl.ScreenTopM + wl.ScreenBottomM);
                double hWell = SampleDarcyHead3D(darcy, wl.X, wl.Y, screenMidZ, strat);
                double lift = Math.Clamp(double.IsFinite(hWell) ? (zSurf - hWell) : 220.0, 15.0, 420.0);
                activeWellMm3 += vYr;
                activeWellLiftWeighted += vYr * lift;
            }
            double meanWellLift = activeWellMm3 > 1e-6 ? activeWellLiftWeighted / activeWellMm3 : 220.0;
            double activeSeepMm3 = darcy.TotalSeepageM3PerDay * 365.25 / 1e6;
            double activeSeepLift = Math.Clamp(rimRefZ - darcy.PitWaterLevelZ, 20.0, 420.0);
            var phActive = BuildPhase("1. Active Dewatering (Present)", activeWellMm3, meanWellLift, activeSeepMm3, activeSeepLift);
            rep.Phases.Add(phActive);
            rep.DynamicDispatch10PctSavingsMEurPerYr = phActive.PowerCostBaseMEurPerYr * 0.10;

            // Phase 2: Post-2030 Transition (10-year stratified rebound trajectory)
            var reb = reboundTransient;
            if (reb == null || !reb.Ok || reb.Steps.Count == 0) {
                reb = SolveStratifiedTransientDarcy(store, water, gauges, totalDays: 3650.0, timeSteps: 8, post2030Rebound: true).Transient;
            }
            if (reb != null && reb.Ok && reb.Steps.Count > 0) {
                double avgWellMm3 = reb.Steps.Average(s => s.TotalWellSinkM3PerDay) * 365.25 / 1e6;
                double avgSeepMm3 = reb.Steps.Average(s => s.TotalSeepageM3PerDay) * 365.25 / 1e6;
                double avgPitZ = reb.Steps.Average(s => s.PitWaterLevelZ);
                // As deep heads recover during pump ramp-down, average well lift drops proportionally with drawdown recovery
                double ddRatio = darcy.MaxDrawdownM > 1.0 ? Math.Clamp(reb.Steps.Average(s => s.MaxDrawdownM) / darcy.MaxDrawdownM, 0.35, 1.0) : 0.70;
                double transWellLift = Math.Clamp(meanWellLift * ddRatio, 40.0, 350.0);
                double transSeepLift = Math.Clamp(rimRefZ - avgPitZ, 20.0, 350.0);
                rep.Phases.Add(BuildPhase("2. Post-2030 Transition (10yr avg)", avgWellMm3, transWellLift, avgSeepMm3, transSeepLift));
            }

            // Phase 3: Long-Term Erftaue Groundwater Management (post-filling)
            rep.Phases.Add(BuildPhase("3. Long-Term Erftaue Management", erftaueLongTermMm3PerYr, erftaueLiftM, 0.0, 0.0));

            // Pit Lake volume below +65 m NHN inside the excavated pit basin (100 m coarse integration)
            double volM3 = 0.0;
            const double stepM = 100.0;
            double cellA = stepM * stepM;
            for (double y = stepM * 0.5; y < store.HeightMetres; y += stepM) {
                for (double x = stepM * 0.5; x < store.WidthMetres; x += stepM) {
                    double z = store.SampleHeight(x, y);
                    // Only count excavated pit depression (excludes northern plain sitting naturally at 55-65 m NHN)
                    if (z < rimRefZ - 45.0 && z < pitLakeTargetZ)
                        volM3 += (pitLakeTargetZ - z) * cellA;
                }
            }
            rep.PitLakeVolumeBillionM3 = volM3 / 1e9;
            rep.RhineFillYearsAt100Mm3Yr = rep.PitLakeVolumeBillionM3 * 1000.0 / 100.0;
            rep.RhineWaterFeeTotalMEur = (volM3 * rhineFeeEurPerM3) / 1e6;
            return rep;
        }

        /// <summary>
        /// Simulates coupled multi-decade pit-lake filling (Rhine inflow + groundwater seepage - evaporation) with rising hydrostatic
        /// backpressure on submerged pit-floor/wall nodes, after-care dewatering ramp-down, power cost, and coupled 3D slope stability Fs(t).
        /// </summary>
        public static CoupledLakeFillingReport SolveCoupledLakeFillingRebound(
            DgmTileStore store,
            PlanWater water,
            IReadOnlyList<NrwGroundwaterGauge> gauges,
            double kSand = 5e-5,
            double kClay = 1e-7,
            double kCoal = 5e-6,
            bool useFaultBarrier = true,
            double targetLakeZ = 65.0,
            double rhineInflowMm3PerYr = 100.0,
            double totalYears = 40.0,
            int timeSteps = 16,
            double electricityEurPerKWh = 0.14,
            double rhineFeeEurPerM3 = 0.08,
            int nx = 22,
            int ny = 22)
        {
            var rep = new CoupledLakeFillingReport {
                TargetLakeZ = targetLakeZ,
                RhineInflowMm3PerYr = rhineInflowMm3PerYr,
                YearsSimulated = totalYears,
                YearsToTarget = totalYears,
                MinSlopeBishopFs = double.PositiveInfinity,
                MinReslopedBishopFs = double.PositiveInfinity
            };
            if (store == null || store.Tiles == null) return rep;
            water ??= new PlanWater();
            double eta = Math.Clamp(water.PumpEfficiency > 0.05 ? water.PumpEfficiency : 0.70, 0.1, 1.0);

            var swAll = System.Diagnostics.Stopwatch.StartNew();
            var built = BuildStratifiedProblem(store, water, gauges, kSand, kClay, kCoal, useFaultBarrier, nx, ny, useShallowInfiltrationRim: true);
            if (built.Mesh == null) return rep;

            var steady = SolveStratifiedDarcy(store, water, gauges, kSand, kClay, kCoal, useFaultBarrier, nx, ny, useShallowInfiltrationRim: true);
            if (!steady.Darcy.Ok || steady.Darcy.HeadM == null) return rep;

            double rimRefZ = built.ShallowHead + (water.WaterTableDepthM > 0 ? water.WaterTableDepthM : 12.0);
            rep.RimRefZ = rimRefZ;
            int n = built.Mesh.Vertices.Count;
            rep.TetCount = built.Mesh.Tets.Count;

            // 1. Precompute hypsometric curve V(z) and A(z) of the excavated pit basin (minPitZ .. targetLakeZ in 2 m slices)
            double zMinBasin = Math.Floor(built.MinPitZ);
            int nSlices = Math.Max(10, (int)Math.Ceiling((targetLakeZ - zMinBasin) / 2.0));
            double dzSlice = (targetLakeZ - zMinBasin) / nSlices;
            var sliceVol = new double[nSlices + 1];
            var sliceArea = new double[nSlices + 1];
            double gridStep = Math.Clamp(Math.Min(store.WidthMetres, store.HeightMetres) / 160.0, 20.0, 100.0);
            double cellArea = gridStep * gridStep;
            var pitCellZ = new List<double>();
            for (double y = gridStep * 0.5; y < store.HeightMetres; y += gridStep) {
                for (double x = gridStep * 0.5; x < store.WidthMetres; x += gridStep) {
                    double z = store.SampleHeight(x, y);
                    if (z < rimRefZ - 45.0 && z < targetLakeZ) pitCellZ.Add(z);
                }
            }
            for (int k = 0; k <= nSlices; ++k) {
                double zl = zMinBasin + k * dzSlice;
                double v = 0.0, a = 0.0;
                for (int c = 0; c < pitCellZ.Count; ++c) {
                    if (pitCellZ[c] < zl) {
                        v += (zl - pitCellZ[c]) * cellArea;
                        a += cellArea;
                    }
                }
                sliceVol[k] = v;
                sliceArea[k] = a;
            }
            double totalBasinVolM3 = Math.Max(1.0, sliceVol[nSlices]);
            rep.TotalBasinVolumeBillionM3 = totalBasinVolM3 / 1e9;

            (double zLake, double areaM2) LevelForVolume(double volM3)
            {
                if (volM3 <= 0.0) return (zMinBasin, 0.0);
                if (volM3 >= totalBasinVolM3) return (targetLakeZ, sliceArea[nSlices]);
                int lo = 0, hi = nSlices;
                while (hi - lo > 1) {
                    int mid = (lo + hi) >> 1;
                    if (sliceVol[mid] <= volM3) lo = mid; else hi = mid;
                }
                double dv = Math.Max(1e-6, sliceVol[hi] - sliceVol[lo]);
                double t = Math.Clamp((volM3 - sliceVol[lo]) / dv, 0.0, 1.0);
                return (zMinBasin + (lo + t) * dzSlice, sliceArea[lo] * (1.0 - t) + sliceArea[hi] * t);
            }

            // 2. Assemble FEM stiffness + lumped storage ONCE for all coupled steps
            var rows = DarcyGroundwater.AssembleDarcyMatrix(built.Mesh, built.TetK, 1e-4, out double[] lumpedStorage, out int degTets);
            rep.DegenerateTetCount = degTets;

            int steps = Math.Clamp(timeSteps, 2, 40);
            double dtYears = Math.Max(0.5, totalYears) / steps;
            double dtSec = dtYears * 365.25 * 86400.0;
            var mOverDt = new double[n];
            for (int i = 0; i < n; ++i) mOverDt[i] = lumpedStorage[i] / dtSec;

            var baseFixedMask = new bool[n];
            var baseFixedVal = new double[n];
            for (int i = 0; i < built.DirNodes.Count; ++i) {
                int vid = built.DirNodes[i];
                baseFixedMask[vid] = true;
                baseFixedVal[vid] = built.DirHeads[i];
            }

            // Locate the critical upper/mid pit bench once so Fs(t) tracks the exact same slope across all filling stages
            var slopeInit = SlopeStability3D.EvaluateCriticalSlopeForTerrain(store, water, steady.Darcy, DesignSituation.Transient_BS_T);
            double slopeX = slopeInit.CenterX, slopeY = slopeInit.CenterY;

            double EvalStepSlope(StratifiedDarcyResult curStrat, double curLakeZ, bool resloped, out double meanU)
            {
                // Buoyancy-adjusted pore pressure: external lake hydrostatic load above submerged slope crest offsets internal pore pressure.
                // When resloped == true, models an engineered 1:4 (~14 deg) backfilled closure shore (Verkippung) on the same bench under the same 3D Darcy head field.
                double wM = store.WidthMetres, hM = store.HeightMetres;
                double halfSpan = Math.Clamp(Math.Min(wM, hM) * 0.025, 75.0, 140.0);
                double zMid = store.SampleHeight(slopeX, slopeY);
                double rz = Math.Clamp(halfSpan * (resloped ? 0.30 : 0.45), 24.0, 65.0);
                double stepD = Math.Max(15.0, Math.Min(wM, hM) / 60.0);
                double gx = (store.SampleHeight(Math.Min(wM - 1, slopeX + stepD), slopeY) - store.SampleHeight(Math.Max(0, slopeX - stepD), slopeY)) / (2.0 * stepD);
                double gy = (store.SampleHeight(slopeX, Math.Min(hM - 1, slopeY + stepD)) - store.SampleHeight(slopeX, Math.Max(0, slopeY - stepD))) / (2.0 * stepD);
                double az = Math.Atan2(-gy, -gx);
                double dirX = Math.Cos(az), dirY = Math.Sin(az);
                double cx = slopeX + dirX * halfSpan * 0.15;
                double cy = slopeY + dirY * halfSpan * 0.15;
                double cz = zMid + rz * 0.65;
                double x0 = Math.Max(0.0, cx - halfSpan), x1 = Math.Min(wM, cx + halfSpan);
                double y0 = Math.Max(0.0, cy - halfSpan), y1 = Math.Min(hM, cy + halfSpan);
                double ZTop(double x, double y)
                {
                    if (!resloped) return store.SampleHeight(Math.Clamp(x, 0, wM - 1), Math.Clamp(y, 0, hM - 1));
                    // Flattened 1:4 (~14 deg) engineered closure shore (Verkippung) centered on the bench midpoint
                    double sDown = (x - slopeX) * dirX + (y - slopeY) * dirY;
                    return zMid - 0.25 * sDown;
                }
                double SlipZ(double x, double y)
                {
                    double nx0 = (x - cx) / halfSpan, ny0 = (y - cy) / halfSpan;
                    double r2 = nx0 * nx0 + ny0 * ny0;
                    return r2 >= 1.0 ? zMid + 500.0 : cz - rz * Math.Sqrt(Math.Max(0.0, 1.0 - r2));
                }
                (double, double, double) StrFn(double x, double y, double z)
                {
                    var p = SlopeStability3D.SampleLayerAt(store, x, y, z);
                    // Exact submerged-slope buoyancy: portion of slice below external lake surface curLakeZ uses buoyant unit weight gamma' = gamma - 9.81 kN/m3
                    double zt = ZTop(x, y);
                    double colH = Math.Max(0.0, zt - z);
                    double subH = Math.Clamp(curLakeZ - z, 0.0, colH);
                    double subFrac = colH > 1e-3 ? subH / colH : 0.0;
                    double gammaEff = Math.Max(4.0, p.UnitWeightKNPerM3 - 9.81 * subFrac);
                    return (gammaEff, p.CohesionKPa, p.FrictionDeg);
                }
                double PoreFn(double x, double y, double z)
                {
                    // Excess seepage pore pressure above external lake level (when curLakeZ < z, equals full phreatic head above slip base z;
                    // when fully submerged in hydrostatic equilibrium h <= curLakeZ, excess seepage head drops to 0 as external lake water stabilizes the face).
                    double zt = ZTop(x, y);
                    double hRaw = SampleDarcyHead3D(curStrat.Darcy, x, y, z, curStrat);
                    double hCap = Math.Min(Math.Max(zt - 1.5, curLakeZ), double.IsFinite(hRaw) ? hRaw : zt - 2.0);
                    double refZ = Math.Max(z, curLakeZ);
                    return 9.81 * Math.Max(0.0, hCap - refZ);
                }
                var lem = SlopeStability3D.EvaluateColumns3D(x0, y0, x1, y1, 12, 12, ZTop, SlipZ, az, StrFn, PoreFn, DesignSituation.Transient_BS_T);
                meanU = lem.MeanPorePressureKPa;
                return lem.BishopFs;
            }

            // Record Year 0 baseline
            double curVolM3 = 0.0;
            double curLakeZ = zMinBasin;
            double[] hPrev = (double[])steady.Darcy.HeadM.Clone();
            double prevDrySeepMm3Yr = steady.Darcy.TotalSeepageM3PerDay * 365.25 / 1e6;
            double prevSubExchMm3Yr = 0.0;
            double baseWellMm3Yr = steady.Darcy.TotalWellSinkM3PerDay * 365.25 / 1e6;

            double ComputeWellPower(StratifiedDarcyResult curStrat, double pumpScale, out double meanLiftM)
            {
                double vTot = 0.0, lSum = 0.0;
                for (int wi = 0; wi < water.Wells.Count; ++wi) {
                    double qH = MineWater.EffectiveWellRateM3PerH(water, wi) * pumpScale;
                    if (qH <= 0.0) continue;
                    var wl = water.Wells[wi];
                    double vYr = qH * 8766.0 / 1e6;
                    double zSurf = store.SampleHeight(Math.Clamp(wl.X, 0, store.WidthMetres - 1), Math.Clamp(wl.Y, 0, store.HeightMetres - 1));
                    double midZ = zSurf - 0.5 * (wl.ScreenTopM + wl.ScreenBottomM);
                    double hW = SampleDarcyHead3D(curStrat.Darcy, wl.X, wl.Y, midZ, curStrat);
                    double lift = Math.Clamp(double.IsFinite(hW) ? (zSurf - hW) : 220.0, 15.0, 420.0);
                    vTot += vYr;
                    lSum += vYr * lift;
                }
                meanLiftM = vTot > 1e-6 ? lSum / vTot : 0.0;
                double eGWh = ComputeLiftingEnergyGWh(vTot, meanLiftM, eta);
                return eGWh * electricityEurPerKWh;
            }

            double fs0 = EvalStepSlope(steady, curLakeZ, resloped: false, out double u0);
            double rfs0 = EvalStepSlope(steady, curLakeZ, resloped: true, out double ru0);
            double pwr0 = ComputeWellPower(steady, 1.0, out double lift0);
            rep.MinSlopeBishopFs = fs0;
            rep.MinSlopeYear = 0.0;
            rep.MinReslopedBishopFs = rfs0;
            rep.MinReslopedYear = 0.0;
            rep.Steps.Add(new LakeFillingStep {
                Year = 0.0,
                LakeLevelZ = curLakeZ,
                LakeVolumeBillionM3 = 0.0,
                FillPercent = 0.0,
                LakeAreaKm2 = 0.0,
                RhineInflowMm3PerYr = 0.0,
                DrySeepageMm3PerYr = prevDrySeepMm3Yr,
                SubmergedExchangeMm3PerYr = 0.0,
                WellPumpMm3PerYr = baseWellMm3Yr,
                MeanWellLiftM = lift0,
                PowerMEurPerYr = pwr0,
                MaxDrawdownM = steady.Darcy.MaxDrawdownM,
                SubmergedPitNodes = 0,
                ActiveDrySeepNodes = steady.Darcy.ActiveSeepageCount,
                SlopeBishopFs = fs0,
                SlopeMeanPoreKPa = u0,
                ReslopedBishopFs = rfs0,
                ReslopedMeanPoreKPa = ru0,
                WaterTableSurface = steady.Darcy.WaterTableSurface,
                DrawdownMapSurface = steady.Darcy.DrawdownMapSurface
            });

            bool allConv = true;
            bool reachedTarget = false;
            var curStratRes = built.Result;
            double[] lastFlux = steady.Darcy.NodalFluxM3PerS;
            bool[] lastActiveSeep = steady.Darcy.ActiveSeepage;
            // Track outer boundary deep nodes so post-2030 regional Erft-Scholle recovery (Garzweiler/Hambach cessation)
            // smoothly lifts deep far-field head from -165 m toward regional post-mining equilibrium (~targetLakeZ - 5 m, tau = 22 yr).
            var outerBorderDeepVids = new List<(int vid, double h0, double hTarget)>();
            double eqDeepZ = Math.Min(targetLakeZ - 5.0, built.ShallowHead - 20.0);
            for (int i = 0; i < built.DirNodes.Count; ++i) {
                int vid = built.DirNodes[i];
                if (!built.ActiveNode[vid]) continue;
                double h0 = built.DirHeads[i];
                if (h0 < eqDeepZ - 5.0) outerBorderDeepVids.Add((vid, h0, eqDeepZ));
            }

            for (int st = 1; st <= steps; ++st) {
                double year = st * dtYears;
                double fillFracPrev = Math.Clamp(curVolM3 / totalBasinVolM3, 0.0, 1.0);
                // Rhine inflow runs until lake reaches target +65 m NHN
                double rhineNowMm3Yr = curVolM3 < totalBasinVolM3 * 0.999 ? rhineInflowMm3PerYr : 0.0;
                // Net open-water evaporation ~200 mm/yr on current lake area
                var (_, curAreaM2) = LevelForVolume(curVolM3);
                double evapMm3Yr = (0.20 * curAreaM2) / 1e6;
                // Damp explicit submerged-exchange step to prevent overshoot when lake rises rapidly over steep lower pit floor
                double dampedSubExch = st == 1 ? Math.Max(0.0, prevSubExchMm3Yr) : prevSubExchMm3Yr;
                double netInflowMm3Yr = rhineNowMm3Yr + Math.Max(0.0, prevDrySeepMm3Yr) + dampedSubExch - evapMm3Yr;
                // Clamp single-step outflow so lake level cannot violently oscillate backward in coarse steps
                double nextVolM3 = Math.Clamp(curVolM3 + Math.Max(-0.08 * curVolM3 / 1e6, netInflowMm3Yr * dtYears) * 1e6, 0.0, totalBasinVolM3);
                double actualRhineUsedMm3 = Math.Max(0.0, Math.Min(rhineNowMm3Yr * dtYears, Math.Max(0.0, (totalBasinVolM3 - curVolM3) / 1e6)));
                rep.TotalRhineWaterBillionM3 += actualRhineUsedMm3 / 1000.0;
                curVolM3 = nextVolM3;

                var (newLakeZ, newAreaM2) = LevelForVolume(curVolM3);
                curLakeZ = newLakeZ;
                if (!reachedTarget && curVolM3 >= totalBasinVolM3 * 0.995) {
                    reachedTarget = true;
                    rep.YearsToTarget = year;
                }

                // After-care dewatering schedule: ramps 100% -> 10% over first 15 yr, then 5% once lake > 60% full
                double pumpScale = year <= 15.0
                    ? Math.Max(0.10, 1.0 - 0.90 * (year / 15.0))
                    : (fillFracPrev > 0.60 ? 0.05 : 0.10);

                // Update outer regional Erft-Scholle recovery + hydrostatic lake backpressure Dirichlet BCs on submerged pit nodes
                var stepFixedMask = (bool[])baseFixedMask.Clone();
                var stepFixedVal = (double[])baseFixedVal.Clone();
                double recFrac = 1.0 - Math.Exp(-year / 22.0);
                foreach (var (vid, h0, hTgt) in outerBorderDeepVids) {
                    stepFixedVal[vid] = h0 + (hTgt - h0) * recFrac;
                }
                var stepSeepList = new List<int>();
                var stepSeepZ = new double[n];
                var stepActiveSeep = new bool[n];
                var submergedList = new List<int>();

                for (int s = 0; s < built.SeepNodes.Count; ++s) {
                    int vid = built.SeepNodes[s];
                    if (stepFixedMask[vid]) continue;
                    double vz = built.Mesh.Vertices[vid].z;
                    if (vz <= curLakeZ + 0.5) {
                        // Submerged by rising pit lake -> hydrostatic backpressure head h = curLakeZ
                        stepFixedMask[vid] = true;
                        stepFixedVal[vid] = curLakeZ;
                        submergedList.Add(vid);
                    } else {
                        stepSeepList.Add(vid);
                        stepSeepZ[vid] = vz;
                        stepActiveSeep[vid] = hPrev[vid] > vz - 1.0;
                    }
                }

                var stepSources = new double[n];
                for (int i = 0; i < n; ++i)
                    stepSources[i] = built.RechargeSources[i] + built.WellSources[i] * pumpScale;

                double[] hNext = DarcyGroundwater.SolveDarcyStep(
                    n, rows, stepFixedMask, stepFixedVal, stepSources, mOverDt, hPrev,
                    stepSeepList, stepSeepZ, stepActiveSeep, 10, 0.25,
                    out double[] flux, out _, out bool conv);
                if (hNext == null) { allConv = false; break; }
                allConv &= conv;
                hPrev = hNext;
                lastFlux = flux;
                lastActiveSeep = stepActiveSeep;

                double drySeepS = 0.0;
                int dryActCnt = 0;
                foreach (int vid in stepSeepList) {
                    if (stepActiveSeep[vid]) {
                        dryActCnt++;
                        if (flux[vid] < 0.0) drySeepS += -flux[vid];
                    }
                }
                double subExchS = 0.0;
                foreach (int vid in submergedList) subExchS += -flux[vid]; // negative reaction = outflow from rock INTO lake

                double maxDd = 0.0;
                for (int i = 0; i < n; ++i) {
                    if (!built.ActiveNode[i]) continue;
                    double dd = Math.Max(0.0, built.ShallowHead - hNext[i]);
                    if (dd > maxDd) maxDd = dd;
                }

                curStratRes.Darcy.HeadM = hNext;
                curStratRes.Darcy.MaxDrawdownM = maxDd;
                curStratRes.Darcy.Ok = true;

                prevDrySeepMm3Yr = drySeepS * 86400.0 * 365.25 / 1e6;
                prevSubExchMm3Yr = subExchS * 86400.0 * 365.25 / 1e6;
                double wellNowMm3Yr = baseWellMm3Yr * pumpScale;
                double pwrNow = ComputeWellPower(curStratRes, pumpScale, out double liftNow);
                rep.CumulativePowerMEur += pwrNow * dtYears;
                double fsNow = EvalStepSlope(curStratRes, curLakeZ, resloped: false, out double uNow);
                double rfsNow = EvalStepSlope(curStratRes, curLakeZ, resloped: true, out double ruNow);
                if (fsNow < rep.MinSlopeBishopFs) {
                    rep.MinSlopeBishopFs = fsNow;
                    rep.MinSlopeYear = year;
                }
                if (rfsNow < rep.MinReslopedBishopFs) {
                    rep.MinReslopedBishopFs = rfsNow;
                    rep.MinReslopedYear = year;
                }
                BuildStratifiedWaterSurfaces(built, hNext, Math.Max(1.0, maxDd), out var stepWT, out var stepDD);

                rep.Steps.Add(new LakeFillingStep {
                    Year = year,
                    LakeLevelZ = curLakeZ,
                    LakeVolumeBillionM3 = curVolM3 / 1e9,
                    FillPercent = 100.0 * curVolM3 / totalBasinVolM3,
                    LakeAreaKm2 = newAreaM2 / 1e6,
                    RhineInflowMm3PerYr = rhineNowMm3Yr,
                    DrySeepageMm3PerYr = prevDrySeepMm3Yr,
                    SubmergedExchangeMm3PerYr = prevSubExchMm3Yr,
                    WellPumpMm3PerYr = wellNowMm3Yr,
                    MeanWellLiftM = liftNow,
                    PowerMEurPerYr = pwrNow,
                    MaxDrawdownM = maxDd,
                    SubmergedPitNodes = submergedList.Count,
                    ActiveDrySeepNodes = dryActCnt,
                    SlopeBishopFs = fsNow,
                    SlopeMeanPoreKPa = uNow,
                    ReslopedBishopFs = rfsNow,
                    ReslopedMeanPoreKPa = ruNow,
                    WaterTableSurface = stepWT,
                    DrawdownMapSurface = stepDD
                });
            }

            swAll.Stop();
            rep.SolveMs = swAll.Elapsed.TotalMilliseconds;
            rep.Converged = allConv;
            rep.TotalRhineFeeMEur = rep.TotalRhineWaterBillionM3 * 1e9 * rhineFeeEurPerM3 / 1e6;

            // Populate final stratified result for live 3D water-table visualization
            var d = curStratRes.Darcy;
            d.HeadM = hPrev;
            d.NodalFluxM3PerS = lastFlux;
            d.ActiveSeepage = lastActiveSeep;
            d.PitWaterLevelZ = curLakeZ;
            d.TotalSeepageM3PerDay = prevDrySeepMm3Yr * 1e6 / 365.25;
            d.TotalWellSinkM3PerDay = rep.Steps[^1].WellPumpMm3PerYr * 1e6 / 365.25;
            d.ActiveSeepageCount = rep.Steps[^1].ActiveDrySeepNodes;
            d.DegenerateTetCount = degTets;
            d.Converged = allConv;
            d.SolveMs = rep.SolveMs;
            d.Ok = allConv;
            d.DrawdownM = new double[n];
            for (int i = 0; i < n; ++i)
                d.DrawdownM[i] = built.ActiveNode[i] ? Math.Max(0.0, built.ShallowHead - hPrev[i]) : 0.0;
            d.CustomHeadSampler3D = (x, y, z) => SampleDarcyHead3D(d, x, y, z, curStratRes);
            BuildStratifiedWaterSurfaces(built, hPrev, Math.Max(1.0, d.MaxDrawdownM), out var wtSurf, out var ddSurf);
            d.WaterTableSurface = wtSurf;
            d.DrawdownMapSurface = ddSurf;
            rep.FinalStratified = curStratRes;
            return rep;
        }

        /// <summary>
        /// Computes exact linearized 3D FEM marginal sensitivity for every active dewatering well using a single sparse Cholesky factorization:
        /// quantifies how much pit-wall seepage each well intercepts per kWh of electricity spent, ranking wells into Essential / Flexible / Curtail tiers.
        /// </summary>
        public static WellDispatchReport RankWellDispatchValue(
            DgmTileStore store,
            PlanWater water,
            IReadOnlyList<NrwGroundwaterGauge> gauges,
            double kSand = 5e-5,
            double kClay = 1e-7,
            double kCoal = 5e-6,
            bool useFaultBarrier = true,
            double electricityEurPerKWh = 0.14,
            int nx = 22,
            int ny = 22)
        {
            var rep = new WellDispatchReport { ElectricityEurPerKWh = electricityEurPerKWh };
            if (store == null || store.Tiles == null || water == null || water.Wells.Count == 0) return rep;

            var sw = System.Diagnostics.Stopwatch.StartNew();
            var built = BuildStratifiedProblem(store, water, gauges, kSand, kClay, kCoal, useFaultBarrier, nx, ny, useShallowInfiltrationRim: true);
            if (built.Mesh == null) return rep;

            var steady = SolveStratifiedDarcy(store, water, gauges, kSand, kClay, kCoal, useFaultBarrier, nx, ny, useShallowInfiltrationRim: true);
            if (!steady.Darcy.Ok || steady.Darcy.HeadM == null) return rep;

            int n = built.Mesh.Vertices.Count;
            double eta = Math.Clamp(water.PumpEfficiency > 0.05 ? water.PumpEfficiency : 0.70, 0.1, 1.0);
            var rows = DarcyGroundwater.AssembleDarcyMatrix(built.Mesh, built.TetK, 0.0, out _);

            // Pin the baseline Dirichlet + active seepage nodes and factorize K_free ONCE (< 150 ms)
            var pinned = new bool[n];
            foreach (int vid in built.DirNodes) pinned[vid] = true;
            var activeSeepVids = new List<int>();
            foreach (int vid in built.SeepNodes) {
                if (steady.Darcy.ActiveSeepage != null && vid < steady.Darcy.ActiveSeepage.Length && steady.Darcy.ActiveSeepage[vid]) {
                    pinned[vid] = true;
                    activeSeepVids.Add(vid);
                }
            }
            var freeIdx = new int[n];
            int freeCount = 0;
            for (int i = 0; i < n; ++i) freeIdx[i] = pinned[i] ? -1 : freeCount++;
            if (freeCount == 0) return rep;

            var chol = new SparseCholesky(freeCount);
            for (int r = 0; r < n; ++r) {
                if (freeIdx[r] < 0) continue;
                foreach (var kv in rows[r]) {
                    if (freeIdx[kv.Key] >= 0) chol.Add(freeIdx[r], freeIdx[kv.Key], kv.Value);
                }
            }
            if (!chol.Factorize()) return rep;

            // Rebuild each individual well's nodal extraction vector and solve K * dh = +q_well_i (exact response to shutting well i off!)
            int sx = built.Sx, sz = built.Sz, nz = built.Nz;
            double wM = store.WidthMetres, hSpan = store.HeightMetres;
            var stencil = new (int dx, int dy, double wt)[] { (0, 0, 0.50), (-1, 0, 0.125), (1, 0, 0.125), (0, -1, 0.125), (0, 1, 0.125) };
            var activeSeepSet = new HashSet<int>(activeSeepVids);

            for (int wi = 0; wi < water.Wells.Count; ++wi) {
                double qH = MineWater.EffectiveWellRateM3PerH(water, wi);
                if (qH <= 0.0) continue;
                var wl = water.Wells[wi];
                double qS = qH / 3600.0;
                double volMm3Yr = qH * 8766.0 / 1e6;

                int ix0 = Math.Clamp((int)Math.Round(wl.X / wM * nx), 1, nx - 1);
                int iy0 = Math.Clamp((int)Math.Round(wl.Y / hSpan * ny), 1, ny - 1);
                double zSurf0 = built.SurfGrid[iy0 * sx + ix0];
                double zTop = zSurf0 - wl.ScreenTopM;
                double zBot = zSurf0 - wl.ScreenBottomM;

                var weightedHits = new List<(int vid, double wt)>();
                double wSum = 0.0;
                foreach (var st in stencil) {
                    int cx = ix0 + st.dx, cy = iy0 + st.dy;
                    if (cx < 1 || cx >= nx || cy < 1 || cy >= ny) continue;
                    int colBase = (cy * sx + cx) * sz;
                    var colHits = new List<int>();
                    for (int k = 0; k <= Math.Min(4, nz); ++k) {
                        if (!built.ActiveNode[colBase + k]) continue;
                        double vz = built.Mesh.Vertices[colBase + k].z;
                        if (vz <= zTop + 20.0 && vz >= zBot - 20.0) colHits.Add(colBase + k);
                    }
                    if (colHits.Count == 0) {
                        for (int k = Math.Min(3, nz); k >= 0; --k)
                            if (built.ActiveNode[colBase + k]) { colHits.Add(colBase + k); break; }
                    }
                    if (colHits.Count > 0) {
                        double eachW = st.wt / colHits.Count;
                        foreach (int vid in colHits) { weightedHits.Add((vid, eachW)); wSum += eachW; }
                    }
                }
                if (weightedHits.Count == 0 || wSum <= 0.0) continue;

                var rhs = new double[freeCount];
                foreach (var (vid, wt) in weightedHits) {
                    if (freeIdx[vid] >= 0) rhs[freeIdx[vid]] += qS * (wt / wSum);
                }
                var dhFree = new double[freeCount];
                chol.Solve(rhs, dhFree);

                // Compute exact extra seepage entering the pit wall when well wi is shut off: dFlux = K * dh at activeSeep nodes
                var dh = new double[n];
                for (int i = 0; i < n; ++i) dh[i] = freeIdx[i] >= 0 ? dhFree[freeIdx[i]] : 0.0;

                double extraSeepS = 0.0;
                for (int r = 0; r < n; ++r) {
                    bool rSeep = activeSeepSet.Contains(r);
                    foreach (var kv in rows[r]) {
                        int c = kv.Key;
                        double v = kv.Value;
                        if (rSeep) extraSeepS += -v * dh[c];
                        if (c != r && activeSeepSet.Contains(c)) extraSeepS += -v * dh[r];
                    }
                }
                extraSeepS = Math.Clamp(extraSeepS, 0.0, qS);
                double extraSeepMm3Yr = extraSeepS * 86400.0 * 365.25 / 1e6;

                // Measure local deep drawdown leverage at the well screen
                double screenMidZ = zSurf0 - 0.5 * (wl.ScreenTopM + wl.ScreenBottomM);
                double hWell = SampleDarcyHead3D(steady.Darcy, wl.X, wl.Y, screenMidZ, steady);
                double liftM = Math.Clamp(double.IsFinite(hWell) ? (zSurf0 - hWell) : 220.0, 15.0, 420.0);
                double eGWh = ComputeLiftingEnergyGWh(volMm3Yr, liftM, eta);
                double costMEur = eGWh * electricityEurPerKWh;

                double ddLev = 0.0;
                foreach (var (vid, wt) in weightedHits) ddLev += dh[vid] * (wt / wSum);

                rep.Wells.Add(new WellDispatchRankRow {
                    WellIndex = wi,
                    Name = string.IsNullOrWhiteSpace(wl.Name) ? $"Well_{wi + 1:D2}" : wl.Name,
                    X = wl.X,
                    Y = wl.Y,
                    VolumeMm3PerYr = volMm3Yr,
                    ScreenHeadZ = hWell,
                    LiftM = liftM,
                    EnergyGWhPerYr = eGWh,
                    PowerCostMEurPerYr = costMEur,
                    SeepageInterceptedMm3PerYr = extraSeepMm3Yr,
                    SeepageInterceptRatio = volMm3Yr > 1e-6 ? extraSeepMm3Yr / volMm3Yr : 0.0,
                    SeepageM3PerKWh = eGWh > 1e-6 ? (extraSeepMm3Yr * 1e6) / (eGWh * 1e6) : 0.0,
                    DeepDrawdownLeverageM = ddLev
                });
            }

            // Rank from highest pit-seepage prevention per kWh (Essential 24/7) to lowest (Peak-Curtail / Early-Retire)
            rep.Wells.Sort((a, b) => b.SeepageM3PerKWh.CompareTo(a.SeepageM3PerKWh));
            int nw = rep.Wells.Count;
            int cutLow = Math.Max(1, (int)Math.Round(nw * 0.20));
            for (int i = 0; i < nw; ++i) {
                var row = rep.Wells[i];
                row.Rank = i + 1;
                row.DispatchTier = i < nw / 2 ? "Essential (24/7)"
                    : (i >= nw - cutLow ? "Curtail / Retire first" : "Flexible (EPEX shift)");
                rep.TotalWellEnergyGWhPerYr += row.EnergyGWhPerYr;
                rep.TotalWellPowerMEurPerYr += row.PowerCostMEurPerYr;
                if (i >= nw - cutLow) {
                    rep.Bottom20PctCurtailSavingsMEurPerYr += row.PowerCostMEurPerYr;
                    rep.Bottom20PctExtraSeepageMm3PerYr += row.SeepageInterceptedMm3PerYr;
                }
            }
            sw.Stop();
            rep.SolveMs = sw.Elapsed.TotalMilliseconds;
            return rep;
        }

        /// <summary>
        /// Full nonlinear A/B verification of curtailing the lowest-efficiency fraction of dewatering wells (e.g. bottom 20%):
        /// re-solves the complete 3D stratified Darcy FEM, 80-gauge NRW RMSE, sump-pumping offset, and coupled 3D slope stability Fs.
        /// </summary>
        public static OptimalDispatchComparisonReport EvaluateOptimalDispatchComparison(
            DgmTileStore store,
            PlanWater water,
            IReadOnlyList<NrwGroundwaterGauge> gauges,
            double curtailFraction = 0.20,
            double kSand = 5e-5,
            double kClay = 1e-7,
            double kCoal = 5e-6,
            bool useFaultBarrier = true,
            double electricityEurPerKWh = 0.14,
            int nx = 22,
            int ny = 22)
        {
            var rep = new OptimalDispatchComparisonReport { CurtailFraction = Math.Clamp(curtailFraction, 0.05, 0.50) };
            if (store == null || store.Tiles == null || water == null || water.Wells.Count < 2) return rep;

            var sw = System.Diagnostics.Stopwatch.StartNew();
            double eta = Math.Clamp(water.PumpEfficiency > 0.05 ? water.PumpEfficiency : 0.70, 0.1, 1.0);

            var ranking = RankWellDispatchValue(store, water, gauges, kSand, kClay, kCoal, useFaultBarrier, electricityEurPerKWh, nx, ny);
            if (ranking.Wells.Count < 2) return rep;

            int nCurtail = Math.Clamp((int)Math.Round(ranking.Wells.Count * rep.CurtailFraction), 1, ranking.Wells.Count - 1);
            var curtailRows = ranking.Wells.Skip(ranking.Wells.Count - nCurtail).ToList();
            var curtailIdxSet = new HashSet<int>();
            foreach (var r in curtailRows) {
                curtailIdxSet.Add(r.WellIndex);
                rep.CurtailedWellIndices.Add(r.WellIndex);
                rep.CurtailedWellNames.Add(r.Name);
                rep.LinearPredictedExtraSeepageMm3PerYr += r.SeepageInterceptedMm3PerYr;
            }

            var beforeStrat = SolveStratifiedDarcy(store, water, gauges, kSand, kClay, kCoal, useFaultBarrier, nx, ny, useShallowInfiltrationRim: true);
            var waterAfter = new PlanWater {
                WaterTableDepthM = water.WaterTableDepthM,
                PitMinDepthM = water.PitMinDepthM,
                PumpEfficiency = water.PumpEfficiency,
                HorizonDays = water.HorizonDays
            };
            for (int i = 0; i < water.Wells.Count; ++i) {
                var wl = water.Wells[i];
                waterAfter.Wells.Add(new WaterWell {
                    Name = wl.Name, X = wl.X, Y = wl.Y, DepthM = wl.DepthM,
                    ScreenTopM = wl.ScreenTopM, ScreenBottomM = wl.ScreenBottomM,
                    QM3PerH = curtailIdxSet.Contains(i) ? 0.0 : wl.QM3PerH,
                    StartDay = wl.StartDay
                });
            }
            foreach (var pm in water.Pumps) {
                waterAfter.Pumps.Add(new WaterPump {
                    Name = pm.Name, CapacityM3PerH = pm.CapacityM3PerH,
                    WellIndex = pm.WellIndex,
                    Enabled = pm.Enabled && !curtailIdxSet.Contains(pm.WellIndex)
                });
            }

            var afterStrat = SolveStratifiedDarcy(store, waterAfter, gauges, kSand, kClay, kCoal, useFaultBarrier, nx, ny, useShallowInfiltrationRim: true);
            rep.AfterStratified = afterStrat;

            double CalcWellPowerMEur(PlanWater wCfg, StratifiedDarcyResult st)
            {
                double eTot = 0.0;
                for (int i = 0; i < wCfg.Wells.Count; ++i) {
                    double qH = MineWater.EffectiveWellRateM3PerH(wCfg, i);
                    if (qH <= 0.0) continue;
                    var wl = wCfg.Wells[i];
                    double vYr = qH * 8766.0 / 1e6;
                    double zSurf = store.SampleHeight(Math.Clamp(wl.X, 0, store.WidthMetres - 1), Math.Clamp(wl.Y, 0, store.HeightMetres - 1));
                    double midZ = zSurf - 0.5 * (wl.ScreenTopM + wl.ScreenBottomM);
                    double hW = SampleDarcyHead3D(st.Darcy, wl.X, wl.Y, midZ, st);
                    double lift = Math.Clamp(double.IsFinite(hW) ? (zSurf - hW) : 220.0, 15.0, 420.0);
                    eTot += ComputeLiftingEnergyGWh(vYr, lift, eta);
                }
                return eTot * electricityEurPerKWh;
            }

            rep.BeforeWellMm3PerYr = beforeStrat.Darcy.TotalWellSinkM3PerDay * 365.25 / 1e6;
            rep.AfterWellMm3PerYr = afterStrat.Darcy.TotalWellSinkM3PerDay * 365.25 / 1e6;
            rep.BeforeSeepageMm3PerYr = beforeStrat.Darcy.TotalSeepageM3PerDay * 365.25 / 1e6;
            rep.AfterSeepageMm3PerYr = afterStrat.Darcy.TotalSeepageM3PerDay * 365.25 / 1e6;
            rep.ActualExtraSeepageMm3PerYr = Math.Max(0.0, rep.AfterSeepageMm3PerYr - rep.BeforeSeepageMm3PerYr);

            rep.BeforeWellPowerMEurPerYr = CalcWellPowerMEur(water, beforeStrat);
            rep.AfterWellPowerMEurPerYr = CalcWellPowerMEur(waterAfter, afterStrat);
            rep.GrossWellPowerSavingsMEurPerYr = rep.BeforeWellPowerMEurPerYr - rep.AfterWellPowerMEurPerYr;

            double rimRefZ = beforeStrat.ShallowOuterHeadZ + (water.WaterTableDepthM > 0 ? water.WaterTableDepthM : 12.0);
            double sumpLiftM = Math.Clamp(rimRefZ - afterStrat.Darcy.PitWaterLevelZ, 40.0, 420.0);
            rep.ExtraSumpPowerMEurPerYr = ComputeLiftingEnergyGWh(rep.ActualExtraSeepageMm3PerYr, sumpLiftM, eta) * electricityEurPerKWh;
            rep.NetPowerSavingsMEurPerYr = rep.GrossWellPowerSavingsMEurPerYr - rep.ExtraSumpPowerMEurPerYr;

            var slBefore = SlopeStability3D.EvaluateCriticalSlopeForTerrain(store, water, beforeStrat.Darcy, DesignSituation.Transient_BS_T);
            var slAfter = SlopeStability3D.EvaluateSlopeAtPoint(store, waterAfter, afterStrat.Darcy, slBefore.CenterX, slBefore.CenterY, DesignSituation.Transient_BS_T);
            rep.BeforeSlopeBishopFs = slBefore.PumpedLem.BishopFs;
            rep.AfterSlopeBishopFs = slAfter.PumpedLem.BishopFs;

            if (gauges != null && gauges.Count > 0) {
                var cBefore = EvaluateAgainstGauges(store, beforeStrat.Darcy, gauges, beforeStrat);
                var cAfter = EvaluateAgainstGauges(store, afterStrat.Darcy, gauges, afterStrat);
                rep.BeforeGaugeRmseM = cBefore.RmseM;
                rep.AfterGaugeRmseM = cAfter.RmseM;
            }
            sw.Stop();
            rep.SolveMs = sw.Elapsed.TotalMilliseconds;
            return rep;
        }

        /// <summary>
        /// Simulates 40-year sulfate (SO4^2-) and dissolved iron (Fe) transport from pyrite-oxidizing overburden spoil dumps
        /// into the filling pit lake, diluted by Rhine water, using a mass-conserving mixed-lake balance coupled to the 3D Darcy inflows.
        /// </summary>
        public static SulfateTransportReport SimulateLakeSulfateTransport(
            CoupledLakeFillingReport fillReport,
            double rhineSulfateMgPerL = 60.0,
            double spoilSeepSulfateMgPerL = 1400.0,
            double spoilSeepIronMgPerL = 55.0,
            double submergedInflowSulfateMgPerL = 650.0,
            double euLimitMgPerL = 250.0)
        {
            var rep = new SulfateTransportReport {
                RhineSulfateMgPerL = rhineSulfateMgPerL,
                SpoilSeepSulfateMgPerL = spoilSeepSulfateMgPerL,
                EuLimitMgPerL = euLimitMgPerL
            };
            if (fillReport == null || fillReport.Steps.Count == 0) return rep;

            double massSo4Kg = 0.0;
            double massFeKg = 0.0;
            double prevYear = fillReport.Steps[0].Year;

            for (int i = 0; i < fillReport.Steps.Count; ++i) {
                var s = fillReport.Steps[i];
                double dtYr = i == 0 ? 0.0 : Math.Max(0.0, s.Year - prevYear);
                prevYear = s.Year;
                double volM3 = Math.Max(0.0, s.LakeVolumeBillionM3 * 1e9);

                // 1 mg/L = 1 g/m3 = 1e-3 kg/m3; 1 Mm3 * (mg/L) = 1000 kg = 1 tonne
                double loadSo4KgYr = (s.RhineInflowMm3PerYr * rhineSulfateMgPerL
                                    + s.DrySeepageMm3PerYr * spoilSeepSulfateMgPerL
                                    + Math.Max(0.0, s.SubmergedExchangeMm3PerYr) * submergedInflowSulfateMgPerL) * 1000.0;
                double loadFeKgYr = (s.RhineInflowMm3PerYr * 0.2
                                   + s.DrySeepageMm3PerYr * spoilSeepIronMgPerL
                                   + Math.Max(0.0, s.SubmergedExchangeMm3PerYr) * 12.0) * 1000.0;

                if (dtYr > 0.0) {
                    double prevCSo4 = volM3 > 1e5 ? (massSo4Kg / volM3 * 1000.0) : spoilSeepSulfateMgPerL;
                    double prevCFe = volM3 > 1e5 ? (massFeKg / volM3 * 1000.0) : spoilSeepIronMgPerL;
                    double outVolMm3Yr = Math.Max(0.0, -s.SubmergedExchangeMm3PerYr);

                    // Outflow from lake into deep aquifer exports solute at current lake concentration
                    double outSo4KgYr = outVolMm3Yr * prevCSo4 * 1000.0;
                    double outFeKgYr = outVolMm3Yr * prevCFe * 1000.0;

                    massSo4Kg = Math.Max(0.0, massSo4Kg + (loadSo4KgYr - outSo4KgYr) * dtYr);
                    // Dissolved Fe oxidizes & precipitates as ferric hydroxide ochre in aerated lake water (~55%/yr settling)
                    massFeKg = Math.Max(0.0, (massFeKg + (loadFeKgYr - outFeKgYr) * dtYr) * Math.Exp(-0.55 * dtYr));
                    rep.CumulativeSulfateLoadKt += (loadSo4KgYr * dtYr) / 1e6;
                }

                double cSo4 = volM3 > 1e5 ? (massSo4Kg / volM3 * 1000.0) : (i == 0 ? spoilSeepSulfateMgPerL : 0.0);
                double cFe = volM3 > 1e5 ? (massFeKg / volM3 * 1000.0) : (i == 0 ? spoilSeepIronMgPerL : 0.0);
                if (i > 0 && cSo4 > rep.PeakSulfateMgPerL) {
                    rep.PeakSulfateMgPerL = cSo4;
                    rep.PeakSulfateYear = s.Year;
                }

                rep.Steps.Add(new SulfateTransportStep {
                    Year = s.Year,
                    LakeVolumeBillionM3 = s.LakeVolumeBillionM3,
                    LakeSulfateMgPerL = cSo4,
                    LakeIronMgPerL = cFe,
                    AnnualSulfateLoadKt = loadSo4KgYr / 1e6,
                    ExceedsEu250Limit = cSo4 > euLimitMgPerL
                });
            }

            var last = rep.Steps[^1];
            rep.FinalSulfateMgPerL = last.LakeSulfateMgPerL;
            rep.FinalIronMgPerL = last.LakeIronMgPerL;
            // Indicative neutralization / conditioning estimate (~0.35 kg CaCO3 per kg excess sulfate-acidity equivalent @ ~95 EUR/t lime + plant)
            double excessSo4Kt = Math.Max(0.0, (last.LakeSulfateMgPerL - euLimitMgPerL) * last.LakeVolumeBillionM3 * 1e9 * 1e-3 / 1e6);
            double acidityKt = rep.CumulativeSulfateLoadKt * 0.12 + excessSo4Kt * 0.50;
            rep.IndicativeLimeKt = acidityKt * 0.35;
            rep.IndicativeTreatmentCostMEur = rep.IndicativeLimeKt * 0.095; // ~95 EUR/t delivered & dosed
            return rep;
        }

        /// <summary>
        /// Optimizes 24-hour pumping dispatch across an hourly German wind+solar EPEX Spot tariff curve using the 3D FEM well-dispatch tiers:
        /// Essential wells run flat 24/7; Flexible wells shift 100% of volume out of the 6 peak hours into 18 off-peak hours (zero drawdown loss);
        /// Curtail-tier wells shave the 8 highest-price hours.
        /// </summary>
        public static EpexDispatchReport OptimizeEpexHourlyDispatch(
            WellDispatchReport ranking,
            double meanTariffEurPerKWh = 0.14,
            double[] customHourlyPrices24 = null)
        {
            var rep = new EpexDispatchReport { MeanTariffEurPerKWh = meanTariffEurPerKWh };
            if (ranking == null || ranking.Wells.Count == 0) return rep;

            // Default German industrial wind+solar duck curve (relative weights normalized to meanTariffEurPerKWh)
            double[] baseShape = {
                0.62, 0.55, 0.52, 0.50, 0.56, 0.75, 1.15, 1.45,
                1.52, 1.32, 0.95, 0.68, 0.50, 0.45, 0.55, 0.85,
                1.25, 1.62, 1.75, 1.68, 1.42, 1.15, 0.92, 0.74
            };
            var prices = new double[24];
            if (customHourlyPrices24 != null && customHourlyPrices24.Length == 24) {
                Array.Copy(customHourlyPrices24, prices, 24);
                rep.MeanTariffEurPerKWh = prices.Average();
            } else {
                double avgShape = baseShape.Average();
                for (int h = 0; h < 24; ++h) prices[h] = meanTariffEurPerKWh * (baseShape[h] / avgShape);
            }

            // Aggregate average electrical load (MW) per dispatch tier: 1 GWh/yr = 1000 / 8766 MW
            double essMW = 0.0, flexMW = 0.0, shaveMW = 0.0;
            foreach (var w in ranking.Wells) {
                double mw = w.EnergyGWhPerYr * 1000.0 / 8766.0;
                if (w.DispatchTier.StartsWith("Essential", StringComparison.OrdinalIgnoreCase)) essMW += mw;
                else if (w.DispatchTier.StartsWith("Flexible", StringComparison.OrdinalIgnoreCase)) flexMW += mw;
                else shaveMW += mw;
            }
            double totMW = Math.Max(1e-6, essMW + flexMW + shaveMW);
            rep.EssentialSharePct = 100.0 * essMW / totMW;
            rep.FlexibleSharePct = 100.0 * flexMW / totMW;
            rep.ShaveSharePct = 100.0 * shaveMW / totMW;

            // Rank hours from highest to lowest price to select peak-avoidance windows
            var hoursByPriceDesc = Enumerable.Range(0, 24).OrderByDescending(h => prices[h]).ToList();
            var peak6 = new HashSet<int>(hoursByPriceDesc.Take(6));
            var peak8 = new HashSet<int>(hoursByPriceDesc.Take(8));

            double flatDayEur = 0.0, shiftDayEur = 0.0, combDayEur = 0.0;
            double shiftDayMWh = 0.0;
            for (int h = 0; h < 24; ++h) {
                double p = prices[h];
                double flatH = essMW + flexMW + shaveMW;
                // Flexible wells shift 100% of volume out of top-6 peak hours into the 18 cheaper hours (24/18 = 1.3333x off-peak)
                double flexShiftH = peak6.Contains(h) ? 0.0 : flexMW * (24.0 / 18.0);
                // Shift-only mode also shifts shave-tier wells without reducing total daily volume
                double shaveShiftOnlyH = peak6.Contains(h) ? 0.0 : shaveMW * (24.0 / 18.0);
                // Combined mode shaves bottom-tier wells during top-8 peak hours (33% curtailment during expensive peaks)
                double shaveCurtailH = peak8.Contains(h) ? 0.0 : shaveMW;

                double shiftOnlyH = essMW + flexShiftH + shaveShiftOnlyH;
                double combH = essMW + flexShiftH + shaveCurtailH;

                // 1 MW for 1 hour = 1000 kWh
                flatDayEur += flatH * 1000.0 * p;
                shiftDayEur += shiftOnlyH * 1000.0 * p;
                combDayEur += combH * 1000.0 * p;
                shiftDayMWh += shiftOnlyH;

                rep.HourlyProfile.Add(new EpexHourSlot {
                    Hour = h,
                    PriceEurPerKWh = p,
                    FlatPowerMW = flatH,
                    ShiftOnlyPowerMW = shiftOnlyH,
                    ShiftAndShavePowerMW = combH
                });
            }

            const double daysPerYr = 365.25;
            rep.FlatAnnualPowerMEur = flatDayEur * daysPerYr / 1e6;
            rep.ShiftOnlyAnnualPowerMEur = shiftDayEur * daysPerYr / 1e6;
            rep.ShiftAndShaveAnnualPowerMEur = combDayEur * daysPerYr / 1e6;
            rep.PureShiftSavingsMEurPerYr = rep.FlatAnnualPowerMEur - rep.ShiftOnlyAnnualPowerMEur;
            rep.CombinedShiftShaveSavingsMEurPerYr = rep.FlatAnnualPowerMEur - rep.ShiftAndShaveAnnualPowerMEur;
            rep.EffectiveShiftTariffEurPerKWh = shiftDayMWh > 1e-6 ? shiftDayEur / (shiftDayMWh * 1000.0) : rep.MeanTariffEurPerKWh;
            return rep;
        }

        /// <summary>Exports the active well gallery and pump settings to a portable UTF-8 CSV (UTM + local coords).</summary>
        public static string ExportWellsToCsv(DgmTileStore store, PlanWater water)
        {
            var sb = new StringBuilder();
            sb.AppendLine("name,easting_utm32,northing_utm32,local_x,local_y,depth_m,screen_top_m,screen_bot_m,q_m3_per_h,pump_cap_m3_per_h,enabled");
            if (water == null) return sb.ToString();
            double ox = store?.OriginEasting ?? 0.0, oy = store?.OriginNorthing ?? 0.0;
            for (int i = 0; i < water.Wells.Count; ++i) {
                var w = water.Wells[i];
                var p = water.Pumps.FirstOrDefault(pm => pm.WellIndex == i);
                double cap = p != null ? p.CapacityM3PerH : w.QM3PerH;
                bool en = p == null || p.Enabled;
                string safeName = (w.Name ?? $"Well_{i + 1:D2}").Replace(',', '_');
                sb.AppendLine(string.Format(CultureInfo.InvariantCulture,
                    "{0},{1:F1},{2:F1},{3:F1},{4:F1},{5:F1},{6:F1},{7:F1},{8:F1},{9:F1},{10}",
                    safeName, ox + w.X, oy + w.Y, w.X, w.Y, w.DepthM, w.ScreenTopM, w.ScreenBottomM, w.QM3PerH, cap, en ? "1" : "0"));
            }
            return sb.ToString();
        }

        /// <summary>Imports a well schedule from CSV (supporting either local_x/local_y or UTM32 easting/northing; capped at PlanWater's 20-well limit).</summary>
        public static (List<WaterWell> Wells, List<WaterPump> Pumps) ImportWellsFromCsv(DgmTileStore store, string csvText)
        {
            var wells = new List<WaterWell>();
            var pumps = new List<WaterPump>();
            if (string.IsNullOrWhiteSpace(csvText)) return (wells, pumps);

            double ox = store?.OriginEasting ?? 0.0, oy = store?.OriginNorthing ?? 0.0;
            double maxX = store != null ? store.WidthMetres : 1e7, maxY = store != null ? store.HeightMetres : 1e7;
            var lines = csvText.Split(new[] { '\r', '\n' }, StringSplitOptions.RemoveEmptyEntries);
            if (lines.Length < 2) return (wells, pumps);

            char sep = lines[0].Contains(';') && !lines[0].Contains(',') ? ';' : ',';
            var hdr = lines[0].Split(sep).Select(h => h.Trim().ToLowerInvariant()).ToArray();
            int Col(params string[] names)
            {
                foreach (var n in names) {
                    int idx = Array.IndexOf(hdr, n);
                    if (idx >= 0) return idx;
                }
                return -1;
            }
            int iName = Col("name", "id", "well");
            int iLx = Col("local_x", "x");
            int iLy = Col("local_y", "y");
            int iEast = Col("easting_utm32", "easting", "e32");
            int iNorth = Col("northing_utm32", "northing", "n32");
            int iDepth = Col("depth_m", "depth");
            int iTop = Col("screen_top_m", "screen_top");
            int iBot = Col("screen_bot_m", "screen_bot");
            int iQ = Col("q_m3_per_h", "q", "rate");
            int iCap = Col("pump_cap_m3_per_h", "capacity");
            int iEn = Col("enabled", "active");

            static double ParseD(string[] f, int idx, double fb)
            {
                if (idx < 0 || idx >= f.Length) return fb;
                return double.TryParse(f[idx].Trim().Replace(',', '.'), NumberStyles.Float, CultureInfo.InvariantCulture, out double v) && double.IsFinite(v) ? v : fb;
            }

            for (int li = 1; li < lines.Length && wells.Count < 20; ++li) {
                var f = lines[li].Split(sep);
                if (f.Length < 3) continue;
                double lx = double.NaN, ly = double.NaN;
                if (iLx >= 0 && iLy >= 0) { lx = ParseD(f, iLx, double.NaN); ly = ParseD(f, iLy, double.NaN); }
                if ((!double.IsFinite(lx) || !double.IsFinite(ly)) && iEast >= 0 && iNorth >= 0) {
                    lx = ParseD(f, iEast, double.NaN) - ox;
                    ly = ParseD(f, iNorth, double.NaN) - oy;
                }
                if (!double.IsFinite(lx) || !double.IsFinite(ly)) continue;
                lx = Math.Clamp(lx, 0.0, Math.Max(1.0, maxX));
                ly = Math.Clamp(ly, 0.0, Math.Max(1.0, maxY));

                double depth = Math.Clamp(ParseD(f, iDepth, 320.0), 10.0, 600.0);
                double sTop = Math.Clamp(ParseD(f, iTop, 120.0), 0.0, depth - 5.0);
                double sBot = Math.Clamp(ParseD(f, iBot, Math.Min(depth - 5.0, 300.0)), sTop + 5.0, depth);
                double qH = Math.Clamp(ParseD(f, iQ, 1200.0), 0.0, 10000.0);
                double cap = Math.Max(qH, ParseD(f, iCap, Math.Ceiling(qH * 1.15 / 50.0) * 50.0));
                bool en = iEn < 0 || iEn >= f.Length || (f[iEn].Trim() != "0" && !f[iEn].Trim().Equals("false", StringComparison.OrdinalIgnoreCase));
                string name = iName >= 0 && iName < f.Length && !string.IsNullOrWhiteSpace(f[iName]) ? f[iName].Trim() : $"ImpWell_{wells.Count + 1:D2}";

                int wi = wells.Count;
                wells.Add(new WaterWell { Name = name, X = lx, Y = ly, DepthM = depth, ScreenTopM = sTop, ScreenBottomM = sBot, QM3PerH = qH, StartDay = -365.0 });
                pumps.Add(new WaterPump { Name = $"ImpPump_{wi + 1:D2}", CapacityM3PerH = Math.Max(50.0, cap), WellIndex = wi, Enabled = en });
            }
            return (wells, pumps);
        }

        /// <summary>Exports active extraction wells as a standard MODFLOW-2005/6 .wel stress-period package (1-based LAYER ROW COL Q_m3_per_day).</summary>
        public static string ExportModflowWelPackage(DgmTileStore store, PlanWater water, int gridN = 22)
        {
            var sb = new StringBuilder();
            double wM = store?.WidthMetres ?? 20000.0, hM = store?.HeightMetres ?? 20000.0;
            int n = Math.Clamp(gridN, 4, 200);
            var activeEntries = new List<(int lay, int row, int col, double qDay, string name)>();
            if (water != null) {
                for (int i = 0; i < water.Wells.Count; ++i) {
                    double qH = MineWater.EffectiveWellRateM3PerH(water, i);
                    if (qH <= 0.0) continue;
                    var wl = water.Wells[i];
                    int col = Math.Clamp((int)Math.Floor(wl.X / Math.Max(1.0, wM) * n) + 1, 1, n);
                    int row = Math.Clamp(n - (int)Math.Floor(wl.Y / Math.Max(1.0, hM) * n), 1, n); // MODFLOW row 1 = North
                    // Map screen midpoint depth to 8-layer MODFLOW index (1=top shallow .. 8=deepest sub-seam)
                    double midDepth = 0.5 * (wl.ScreenTopM + wl.ScreenBottomM);
                    int lay = midDepth < 60 ? 1 : midDepth < 185 ? 3 : midDepth < 300 ? 5 : 8;
                    activeEntries.Add((lay, row, col, -qH * 24.0, wl.Name ?? $"Well_{i + 1:D2}"));
                }
            }
            sb.AppendLine("# MODFLOW WEL Package exported by geometry3Sharp LigniteDesktop (NON-CERTIFIED)");
            sb.AppendLine(string.Format(CultureInfo.InvariantCulture, "# Grid: 8 layers x {0} rows x {0} cols | Domain: {1:F0}x{2:F0} m | UTM32 origin ({3:F0}, {4:F0})",
                n, wM, hM, store?.OriginEasting ?? 0.0, store?.OriginNorthing ?? 0.0));
            sb.AppendLine(string.Format(CultureInfo.InvariantCulture, "{0,10}{1,10}  # MXACTW IWELCB", activeEntries.Count, 0));
            sb.AppendLine(string.Format(CultureInfo.InvariantCulture, "{0,10}{1,10}  # ITMP NP (Stress Period 1)", activeEntries.Count, 0));
            foreach (var e in activeEntries) {
                sb.AppendLine(string.Format(CultureInfo.InvariantCulture, "{0,10}{1,10}{2,10}{3,15:F2}  # {4}", e.lay, e.row, e.col, e.qDay, e.name));
            }
            return sb.ToString();
        }

        /// <summary>Finds the nearest NRW gauge pin to (x, y) within maxDistM plus any co-located multi-storey gauges at the same station.</summary>
        public static List<InspectedGaugeInfo> InspectNearestGauge(
            DgmTileStore store, DarcyResult darcy, StratifiedDarcyResult strat,
            IReadOnlyList<NrwGroundwaterGauge> gauges, double x, double y, double maxDistM = 450.0)
        {
            var result = new List<InspectedGaugeInfo>();
            if (gauges == null || gauges.Count == 0) return result;

            NrwGroundwaterGauge nearest = null;
            double bestD2 = maxDistM * maxDistM;
            foreach (var g in gauges) {
                double dx = g.LocalX - x, dy = g.LocalY - y;
                double d2 = dx * dx + dy * dy;
                if (d2 < bestD2) { bestD2 = d2; nearest = g; }
            }
            if (nearest == null) return result;

            // Collect nearest gauge plus any co-located multi-storey wells (within 60 m, e.g. Schloss Paffendorf Stw 1/5/6)
            foreach (var g in gauges) {
                double dColoc = Math.Sqrt((g.LocalX - nearest.LocalX) * (g.LocalX - nearest.LocalX) + (g.LocalY - nearest.LocalY) * (g.LocalY - nearest.LocalY));
                if (dColoc > 60.0) continue;
                double sim = darcy?.HeadM != null ? SampleDarcyHead3D(darcy, g.LocalX, g.LocalY, g.FilterMidZ, strat) : double.NaN;
                result.Add(new InspectedGaugeInfo {
                    StationId = g.StationId,
                    Name = g.Name,
                    Stockwerk = g.Stockwerk,
                    LocalX = g.LocalX,
                    LocalY = g.LocalY,
                    GroundZ = g.GroundZ,
                    FilterTopZ = g.FilterTopZ,
                    FilterBotZ = g.FilterBotZ,
                    ObservedHeadZ = g.ObservedHeadZ,
                    SimulatedHeadZ = sim,
                    ResidualM = double.IsFinite(sim) ? (sim - g.ObservedHeadZ) : double.NaN,
                    DistanceM = Math.Sqrt((g.LocalX - x) * (g.LocalX - x) + (g.LocalY - y) * (g.LocalY - y)),
                    LatestDate = g.LatestDate
                });
            }
            result.Sort((a, b) => string.Compare(a.Stockwerk, b.Stockwerk, StringComparison.Ordinal));
            return result;
        }
    }
}
