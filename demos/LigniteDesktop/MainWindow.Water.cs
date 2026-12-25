using System;
using System.Collections.Generic;
using System.Globalization;
using System.Linq;
using System.Numerics;
using System.Text.Json;
using System.Text.Json.Nodes;
using System.Threading.Tasks;
using System.Windows;
using System.Windows.Controls;

namespace LigniteDesktop
{
    public partial class MainWindow
    {
        int _selectedWellIndex = -1;
        int _selectedPumpIndex = -1;
        int _draggingWellIndex = -1;
        bool _syncingWaterUi;
        WaterMetrics _lastWaterMetrics;
        DarcyResult _lastDarcyResult;
        DarcyTransientResult _lastTransientResult;
        SlopeStabilityReport _lastSlopeReport;
        bool _solvingDarcy;
        List<NrwGroundwaterGauge> _nrwGauges;
        GaugeCalibrationReport _lastGaugeCalibration;
        StratifiedDarcyResult _lastStratifiedDarcy;
        CoupledLakeFillingReport _lastLakeFillReport;
        List<List<(double X, double Y)>> _osmHambachRings;

        GaugePinInfo[] BuildGaugePinSnapshot()
        {
            if (_nrwGauges == null || _nrwGauges.Count == 0 || ShowNrwGaugesCheck?.IsChecked == false)
                return Array.Empty<GaugePinInfo>();
            var resByStation = new Dictionary<string, double>(StringComparer.Ordinal);
            if (_lastGaugeCalibration?.Residuals != null)
                foreach (var r in _lastGaugeCalibration.Residuals)
                    resByStation[r.Gauge.StationId] = r.ResidualM;
            var pins = new GaugePinInfo[_nrwGauges.Count];
            for (int i = 0; i < _nrwGauges.Count; ++i) {
                var g = _nrwGauges[i];
                double err = resByStation.TryGetValue(g.StationId, out double v) ? v : double.NaN;
                pins[i] = new GaugePinInfo(g.LocalX, g.LocalY, g.ObservedHeadZ, err);
            }
            return pins;
        }

        void ShowNrwGauges_Changed(object sender, RoutedEventArgs e)
        {
            if (_init) RefreshOverlay();
        }

        void UpdateGaugeCalibrationSummary()
        {
            if (_store == null || _nrwGauges == null || _nrwGauges.Count == 0) return;
            _lastGaugeCalibration = NrwGroundwaterCalibration.EvaluateAgainstGauges(_store, _lastDarcyResult, _nrwGauges, _lastStratifiedDarcy);
            if (GwCalibrationText == null) return;
            if (_lastDarcyResult?.HeadM != null && _lastGaugeCalibration.Count > 0) {
                var c = _lastGaugeCalibration;
                string storeyLine = "";
                if (c.Shallow != null && c.Shallow.Count > 0)
                    storeyLine += string.Format(CultureInfo.InvariantCulture, "\n  Shallow (Stw 1-2, n={0}): obs {1:F1}m vs sim {2:F1}m · RMSE {3:F1}m · Bias {4:+0.0;-0.0}m", c.Shallow.Count, c.Shallow.ObservedMedianZ, c.Shallow.SimulatedMedianZ, c.Shallow.RmseM, c.Shallow.BiasM);
                if (c.Mid != null && c.Mid.Count > 0)
                    storeyLine += string.Format(CultureInfo.InvariantCulture, "\n  Mid     (Stw 3-4, n={0}): obs {1:F1}m vs sim {2:F1}m · RMSE {3:F1}m · Bias {4:+0.0;-0.0}m", c.Mid.Count, c.Mid.ObservedMedianZ, c.Mid.SimulatedMedianZ, c.Mid.RmseM, c.Mid.BiasM);
                if (c.Deep != null && c.Deep.Count > 0)
                    storeyLine += string.Format(CultureInfo.InvariantCulture, "\n  Deep    (Stw 5-6, n={0}): obs {1:F1}m vs sim {2:F1}m · RMSE {3:F1}m · Bias {4:+0.0;-0.0}m", c.Deep.Count, c.Deep.ObservedMedianZ, c.Deep.SimulatedMedianZ, c.Deep.RmseM, c.Deep.BiasM);
                var paff = c.Residuals.Where(r => r.Gauge.Name.IndexOf("Paffendorf", StringComparison.OrdinalIgnoreCase) >= 0)
                    .OrderBy(r => r.Gauge.Stockwerk, StringComparer.Ordinal).ToList();
                if (paff.Count >= 2) {
                    storeyLine += "\n  Schloss Paffendorf stack: " + string.Join(" | ", paff.Select(r =>
                        string.Format(CultureInfo.InvariantCulture, "Stw {0} obs {1:F1}m vs sim {2:F1}m", r.Gauge.Stockwerk, r.Gauge.ObservedHeadZ, r.SimulatedHeadZ)));
                }
                GwCalibrationText.Text = string.Format(CultureInfo.InvariantCulture,
                    "NRW OpenHygrisC ({0} gauges, obs {1:F1}..{2:F1} m NHN): Total RMSE = {3:F1} m · MAE = {4:F1} m · Bias = {5:+0.0;-0.0} m{6}",
                    c.Count, c.ObservedMinZ, c.ObservedMaxZ, c.RmseM, c.MaeM, c.MeanBiasM, storeyLine);
            } else {
                GwCalibrationText.Text = string.Format(CultureInfo.InvariantCulture,
                    "NRW OpenHygrisC loaded: {0} public gauges (obs {1:F1}..{2:F1} m, outer rim med {3:F1} m NHN). Run Solve Darcy 3D or 7-Scenario Sweep to compare.",
                    _nrwGauges.Count, _lastGaugeCalibration.ObservedMinZ, _lastGaugeCalibration.ObservedMaxZ, _lastGaugeCalibration.OuterRimMedianHeadZ);
            }
        }

        async Task<GaugeCalibrationReport> LoadNrwGaugesAsync()
        {
            if (_store == null) return null;
            if (LoadNrwGaugesBtn != null) LoadNrwGaugesBtn.IsEnabled = false;
            try {
                var liveStore = _store;
                var store = CloneLiveStore();
                if (store == null) return null;
                var loadedGauges = await NrwGroundwaterCalibration.LoadGaugesForBlockAsync(
                    store, progress: msg => Dispatcher.BeginInvoke(() => { if (ReferenceEquals(_store, liveStore)) Say(msg); }));
                if (!ReferenceEquals(_store, liveStore)) return null;
                _nrwGauges = loadedGauges;
                UpdateGaugeCalibrationSummary();
                RefreshOverlay();
                Say($"Loaded {_nrwGauges.Count} official NRW OpenHygrisC groundwater gauges (dl-de/zero-2.0).");
                return _lastGaugeCalibration;
            } catch (Exception ex) {
                if (GwCalibrationText != null) GwCalibrationText.Text = "NRW gauge load error: " + ex.Message;
                Say("NRW gauge load error: " + ex.Message);
                return null;
            } finally {
                if (LoadNrwGaugesBtn != null) LoadNrwGaugesBtn.IsEnabled = true;
            }
        }

        async void LoadNrwGauges_Click(object sender, RoutedEventArgs e)
        {
            if (_store == null) { Say("Load terrain first."); return; }
            await LoadNrwGaugesAsync();
        }

        async Task<(int wells, double totalRateM3PerH)> GenerateOsmRimWellGalleryAsync(int wellCount = 20, double totalRateM3PerH = 28000.0)
        {
            if (_store == null) return (0, 0);
            if (_osmHambachRings == null || _osmHambachRings.Count == 0) {
                string osmJson = await LoadOrDownloadOsmHambachJsonAsync();
                if (!string.IsNullOrEmpty(osmJson))
                    _osmHambachRings = OsmFootprints.LoadRelationOuterRings(osmJson, _store.OriginEasting, _store.OriginNorthing);
            }
            var (wells, pumps) = NrwGroundwaterCalibration.BuildOsmRimWellGallery(_store, _osmHambachRings, wellCount, totalRateM3PerH);
            var w = EnsureWater();
            using (AcquireSimExclusive()) {
                w.Wells.Clear();
                w.Pumps.Clear();
                w.Wells.AddRange(wells);
                w.Pumps.AddRange(pumps);
                _selectedWellIndex = w.Wells.Count > 0 ? 0 : -1;
                _selectedPumpIndex = w.Pumps.Count > 0 ? 0 : -1;
            }
            SyncWaterUi();
            EvaluateWaterLive(updateStatus: false);
            RefreshOverlay();
            double mm3Yr = totalRateM3PerH * 8766.0 / 1e6;
            Say($"Placed {wells.Count} distributed OSM rim replacement wells ({totalRateM3PerH:N0} m³/h ≈ {mm3Yr:F0} Mm³/yr). Click Solve Darcy 3D or Run 7-Scenario Sweep.");
            return (wells.Count, totalRateM3PerH);
        }

        async void OsmWellGallery_Click(object sender, RoutedEventArgs e)
        {
            if (_store == null) { Say("Load terrain first."); return; }
            await GenerateOsmRimWellGalleryAsync();
        }

        async Task<GroundwaterSensitivityReport> RunGroundwaterSweepAsync()
        {
            if (_store == null || _solvingDarcy) return null;
            _solvingDarcy = true;
            if (RunGwSweepBtn != null) RunGwSweepBtn.IsEnabled = false;
            try {
                if (_nrwGauges == null || _nrwGauges.Count == 0)
                    await LoadNrwGaugesAsync();
                var w = EnsureWater();
                if (w.Wells.Count == 0)
                    await GenerateOsmRimWellGalleryAsync();
                double kSand = Math.Clamp(ParseDoubleInvariant(DarcyKSandBox?.Text, 5e-5), 1e-10, 1e-1);
                double kClay = Math.Clamp(ParseDoubleInvariant(DarcyKClayBox?.Text, 1e-7), 1e-12, 1e-2);
                double kCoal = Math.Clamp(ParseDoubleInvariant(DarcyKCoalBox?.Text, 5e-6), 1e-11, 1e-2);
                if (GwCalibrationText != null) GwCalibrationText.Text = "Running 7-scenario hydrogeological sensitivity sweep against NRW gauges ...";
                var store = CloneLiveStore();
                var gauges = _nrwGauges;
                var rep = await Task.Run(() => NrwGroundwaterCalibration.RunSensitivitySweep(store, w, gauges, kSand, kClay, kCoal));

                var sb = new System.Text.StringBuilder();
                sb.AppendLine(string.Format(CultureInfo.InvariantCulture,
                    "7-Scenario Sweep ({0} NRW gauges · Regional Head {1:F1} m NHN · Best RMSE: {2}):",
                    rep.GaugeCount, rep.RegionalHeadZ, string.IsNullOrEmpty(rep.BestScenarioByRmse) ? "n/a" : rep.BestScenarioByRmse));
                sb.AppendLine("Scenario                        | Seep  | Wells | TotRMSE | ShRMSE | DpRMSE | Bias");
                foreach (var r in rep.Rows) {
                    string rmseStr = double.IsFinite(r.GaugeRmseM) ? $"{r.GaugeRmseM,6:F1}m" : "   n/a ";
                    string shStr = double.IsFinite(r.ShallowRmseM) ? $"{r.ShallowRmseM,5:F1}m" : "  n/a ";
                    string dpStr = double.IsFinite(r.DeepRmseM) ? $"{r.DeepRmseM,5:F1}m" : "  n/a ";
                    string biasStr = double.IsFinite(r.GaugeBiasM) ? $"{r.GaugeBiasM,+5:F1}" : "  n/a";
                    sb.AppendLine(string.Format(CultureInfo.InvariantCulture,
                        "{0,-31} | {1,5:F0} | {2,5:F0} | {3} | {4} | {5} | {6}",
                        r.Name.Length > 31 ? r.Name.Substring(0, 31) : r.Name,
                        r.SeepageMm3PerYr, r.WellPumpMm3PerYr, rmseStr, shStr, dpStr, biasStr));
                }
                sb.Append("(Seep & Wells in Mm³/yr; RMSE & Bias in m vs OpenHygrisC gauges; NON-CERTIFIED)");
                if (GwCalibrationText != null) GwCalibrationText.Text = sb.ToString();
                Say($"Groundwater 7-scenario sweep complete (best RMSE: {rep.BestScenarioByRmse}).");
                return rep;
            } catch (Exception ex) {
                if (GwCalibrationText != null) GwCalibrationText.Text = "Sweep error: " + ex.Message;
                Say("Groundwater sweep error: " + ex.Message);
                return null;
            } finally {
                _solvingDarcy = false;
                if (RunGwSweepBtn != null) RunGwSweepBtn.IsEnabled = true;
            }
        }

        async void RunGwSweep_Click(object sender, RoutedEventArgs e)
        {
            if (_store == null) { Say("Load terrain first."); return; }
            await RunGroundwaterSweepAsync();
        }

        async Task<HydroEconomicReport> EvaluateHydroEconomicsAsync(
            double electricityEurPerKWh = 0.14,
            double rhineFeeEurPerM3 = 0.08,
            double erftaueMm3PerYr = 90.0,
            double erftaueLiftM = 45.0,
            double pitLakeTargetZ = 65.0)
        {
            if (_store == null || _solvingDarcy) return null;
            _solvingDarcy = true;
            if (RunHydroEconBtn != null) RunHydroEconBtn.IsEnabled = false;
            try {
                if (_nrwGauges == null || _nrwGauges.Count == 0)
                    await LoadNrwGaugesAsync();
                var w = EnsureWater();
                if (w.Wells.Count == 0)
                    await GenerateOsmRimWellGalleryAsync();
                if (_lastStratifiedDarcy == null || !_lastStratifiedDarcy.Darcy.Ok) {
                    _solvingDarcy = false;
                    await SolveDarcyAsync(showWaterTable: true, showDrawdownMap: true);
                    _solvingDarcy = true;
                }
                var store = CloneLiveStore();
                var gauges = _nrwGauges;
                var steady = _lastStratifiedDarcy;
                var rep = await Task.Run(() => NrwGroundwaterCalibration.EvaluateHydroEconomics(
                    store, w, gauges, steady, null,
                    electricityEurPerKWh, rhineFeeEurPerM3, erftaueMm3PerYr, erftaueLiftM, pitLakeTargetZ));

                var sb = new System.Text.StringBuilder();
                sb.AppendLine(string.Format(CultureInfo.InvariantCulture,
                    "Hydro-Economics (eta={0:F2} · base {1:F2} EUR/kWh · NON-CERTIFIED indicative):",
                    rep.PumpEfficiency, rep.ElectricityEurPerKWh));
                sb.AppendLine("Phase                              | Mm3/yr | Lift | GWh/yr | Power MEUR/yr (0.10-0.20) | ~3x O&M");
                foreach (var ph in rep.Phases) {
                    sb.AppendLine(string.Format(CultureInfo.InvariantCulture,
                        "{0,-34} | {1,6:F1} | {2,3:F0}m | {3,6:F1} | {4,5:F1} ({5:F1}-{6:F1})        | {7,5:F1} M",
                        ph.PhaseName.Length > 34 ? ph.PhaseName.Substring(0, 34) : ph.PhaseName,
                        ph.VolumeMm3PerYr, ph.MeanLiftM, ph.EnergyGWhPerYr,
                        ph.PowerCostBaseMEurPerYr, ph.PowerCostLowMEurPerYr, ph.PowerCostHighMEurPerYr,
                        ph.IndicativeTotalOmMEurPerYr));
                }
                sb.AppendLine(string.Format(CultureInfo.InvariantCulture,
                    "Pit Lake (+{0:F0}m NHN): {1:F2} Bn m³ (~{2:F0} yr @ 100 Mm³/yr) · Rhine fee @ {3:F2} EUR/m³ ≈ {4:F0} MEUR",
                    rep.PitLakeTargetZ, rep.PitLakeVolumeBillionM3, rep.RhineFillYearsAt100Mm3Yr, rep.RhineFeeEurPerM3, rep.RhineWaterFeeTotalMEur));
                sb.Append(string.Format(CultureInfo.InvariantCulture,
                    "10% dynamic tariff/pump dispatch lever (Active): ~{0:F1} MEUR/yr power savings.",
                    rep.DynamicDispatch10PctSavingsMEurPerYr));
                if (GwCalibrationText != null) GwCalibrationText.Text = sb.ToString();
                Say($"Hydro-economics computed: Active {rep.Phases[0].EnergyGWhPerYr:F0} GWh/yr ({rep.Phases[0].PowerCostBaseMEurPerYr:F1} MEUR/yr), Pit Lake {rep.PitLakeVolumeBillionM3:F2} Bn m³.");
                return rep;
            } catch (Exception ex) {
                if (GwCalibrationText != null) GwCalibrationText.Text = "Hydro-economics error: " + ex.Message;
                Say("Hydro-economics error: " + ex.Message);
                return null;
            } finally {
                _solvingDarcy = false;
                if (RunHydroEconBtn != null) RunHydroEconBtn.IsEnabled = true;
            }
        }

        async void RunHydroEcon_Click(object sender, RoutedEventArgs e)
        {
            if (_store == null) { Say("Load terrain first."); return; }
            await EvaluateHydroEconomicsAsync();
        }

        async Task<CoupledLakeFillingReport> RunCoupledLakeFillingAsync(
            double targetLakeZ = 65.0,
            double rhineInflowMm3PerYr = 100.0,
            double totalYears = 40.0,
            int timeSteps = 16,
            double electricityEurPerKWh = 0.14,
            double rhineFeeEurPerM3 = 0.08)
        {
            if (_store == null || _solvingDarcy) return null;
            _solvingDarcy = true;
            if (RunLakeFillBtn != null) RunLakeFillBtn.IsEnabled = false;
            try {
                if (_nrwGauges == null || _nrwGauges.Count == 0)
                    await LoadNrwGaugesAsync();
                var w = EnsureWater();
                if (w.Wells.Count == 0)
                    await GenerateOsmRimWellGalleryAsync();
                double kSand = Math.Clamp(ParseDoubleInvariant(DarcyKSandBox?.Text, 5e-5), 1e-10, 1e-1);
                double kClay = Math.Clamp(ParseDoubleInvariant(DarcyKClayBox?.Text, 1e-7), 1e-12, 1e-2);
                double kCoal = Math.Clamp(ParseDoubleInvariant(DarcyKCoalBox?.Text, 5e-6), 1e-11, 1e-2);
                bool useFault = TransientFaultCheck?.IsChecked == true;
                if (GwCalibrationText != null) GwCalibrationText.Text = $"Simulating {totalYears:F0}-yr coupled lake filling with hydrostatic backpressure & 3D slope Fs(t)...";
                var store = CloneLiveStore();
                var gauges = _nrwGauges;
                var rep = await Task.Run(() => NrwGroundwaterCalibration.SolveCoupledLakeFillingRebound(
                    store, w, gauges, kSand, kClay, kCoal, useFault,
                    targetLakeZ, rhineInflowMm3PerYr, totalYears, timeSteps, electricityEurPerKWh, rhineFeeEurPerM3));

                _lastLakeFillReport = rep;
                if (rep.FinalStratified?.Darcy != null && rep.FinalStratified.Darcy.Ok) {
                    _lastStratifiedDarcy = rep.FinalStratified;
                    _lastDarcyResult = rep.FinalStratified.Darcy;
                }
                if (LakeFillScrubPanel != null && LakeFillSlider != null && rep.Steps.Count > 0) {
                    LakeFillScrubPanel.Visibility = Visibility.Visible;
                    LakeFillSlider.Minimum = 0;
                    LakeFillSlider.Maximum = rep.Steps.Count - 1;
                    LakeFillSlider.Value = rep.Steps.Count - 1;
                    ApplyLakeFillStepVisual(rep.Steps.Count - 1);
                }

                var sb = new System.Text.StringBuilder();
                sb.AppendLine(string.Format(CultureInfo.InvariantCulture,
                    "Coupled Lake Filling (+{0:F0}m NHN, {1:F2} Bn m³, Rhine {2:F0} Mm³/yr · {3:F0} ms · NON-CERTIFIED):",
                    rep.TargetLakeZ, rep.TotalBasinVolumeBillionM3, rep.RhineInflowMm3PerYr, rep.SolveMs));
                sb.AppendLine("Yr   | LakeZ  | Fill | DrySeep | SubExch | Wells | PwrM | SteepFs | Reslope1:4");
                foreach (var s in rep.Steps) {
                    sb.AppendLine(string.Format(CultureInfo.InvariantCulture,
                        "{0,4:F1} | {1,6:F1} | {2,3:F0}% | {3,7:F1} | {4,7:+0.0;-0.0} | {5,5:F1} | {6,4:F1} | {7,7:F2} | {8,10:F2}",
                        s.Year, s.LakeLevelZ, s.FillPercent, s.DrySeepageMm3PerYr, s.SubmergedExchangeMm3PerYr,
                        s.WellPumpMm3PerYr, s.PowerMEurPerYr, s.SlopeBishopFs, s.ReslopedBishopFs));
                }
                sb.Append(string.Format(CultureInfo.InvariantCulture,
                    "Cumul. power {0:F0} MEUR · Rhine {1:F2} Bn m³ (~{2:F0} MEUR) · Min Steep Fs={3:F2} (yr {4:F0}) vs Resloped 1:4 Fs={5:F2} (yr {6:F0})",
                    rep.CumulativePowerMEur, rep.TotalRhineWaterBillionM3, rep.TotalRhineFeeMEur,
                    rep.MinSlopeBishopFs, rep.MinSlopeYear, rep.MinReslopedBishopFs, rep.MinReslopedYear));
                if (GwCalibrationText != null) GwCalibrationText.Text = sb.ToString();
                RefreshOverlay();
                Say($"Coupled {totalYears:F0}-yr lake filling solved ({rep.SolveMs:F0} ms): final lake {rep.Steps[^1].LakeLevelZ:F1} m NHN ({rep.Steps[^1].FillPercent:F0}%), steep min Fs={rep.MinSlopeBishopFs:F2} vs resloped 1:4 min Fs={rep.MinReslopedBishopFs:F2}.");
                return rep;
            } catch (Exception ex) {
                if (GwCalibrationText != null) GwCalibrationText.Text = "Coupled lake-filling error: " + ex.Message;
                Say("Coupled lake-filling error: " + ex.Message);
                return null;
            } finally {
                _solvingDarcy = false;
                if (RunLakeFillBtn != null) RunLakeFillBtn.IsEnabled = true;
            }
        }

        void ApplyLakeFillStepVisual(int stepIdx)
        {
            if (_lastLakeFillReport == null || _lastLakeFillReport.Steps.Count == 0 || _store == null) return;
            int idx = Math.Clamp(stepIdx, 0, _lastLakeFillReport.Steps.Count - 1);
            var s = _lastLakeFillReport.Steps[idx];
            if (s.WaterTableSurface != null && s.WaterTableSurface.Indices.Length > 0)
                Viewport.SetWaterTable(s.WaterTableSurface);
            if (s.DrawdownMapSurface != null && s.DrawdownMapSurface.Indices.Length > 0)
                Viewport.SetDrawdownMap(s.DrawdownMapSurface);
            Viewport.ShowWaterTable = true;
            Viewport.ShowDrawdownMap = true;
            if (ShowWaterTableCheck != null) ShowWaterTableCheck.IsChecked = true;
            if (ShowDrawdownMapCheck != null) ShowDrawdownMapCheck.IsChecked = true;

            // Render actual 3D Pit Lake surface at the coupled lake elevation for this year (gridN=200 + Z-buffer bank clipping = razor-sharp 1 m shoreline)
            // plus optional engineered 3D shore backfill wedge (Verkippung: 1:4 slope + 1:25 wave beach) placed bottom-up over years 0..15 ahead of the lake.
            bool showBackfill = ShowLakeFillBackfillCheck?.IsChecked != false;
            if (showBackfill && _lastLakeFillReport.YearsSimulated > 0.0) {
                double fillProgress = Math.Clamp(s.Year / Math.Min(15.0, Math.Max(1.0, _lastLakeFillReport.YearsSimulated)), 0.0, 1.0);
                double floorZ = _lastLakeFillReport.Steps[0].LakeLevelZ;
                double wedgeZ = floorZ + (_lastLakeFillReport.TargetLakeZ + 10.0 - floorZ) * fillProgress;
                if (fillProgress > 0.01) {
                    var bfMesh = MineLifecycleEvaluator.BuildPitLakeBackfillSurface(
                        _store, _lastLakeFillReport.RimRefZ, _lastLakeFillReport.TargetLakeZ, wedgeZ, s.LakeLevelZ, new ShoreDesign(), gridN: 160);
                    Viewport.SetPitLakeBackfill(bfMesh);
                    Viewport.ShowPitLakeBackfill = true;
                } else {
                    Viewport.ShowPitLakeBackfill = false;
                }
            } else {
                Viewport.ShowPitLakeBackfill = false;
            }

            if (s.FillPercent > 0.5) {
                var lakeMesh = MineLifecycleEvaluator.BuildPitLakeSurface(_store, s.LakeLevelZ, gridN: 200);
                Viewport.SetPitLake(lakeMesh);
                Viewport.ShowPitLake = true;
                Viewport.ShowWaterTable = false;
                Viewport.ShowDrawdownMap = false;
                if (ShowWaterTableCheck != null) ShowWaterTableCheck.IsChecked = false;
                if (ShowDrawdownMapCheck != null) ShowDrawdownMapCheck.IsChecked = false;
            } else {
                Viewport.ShowPitLake = false;
                Viewport.ShowWaterTable = true;
                Viewport.ShowDrawdownMap = true;
                if (ShowWaterTableCheck != null) ShowWaterTableCheck.IsChecked = true;
                if (ShowDrawdownMapCheck != null) ShowDrawdownMapCheck.IsChecked = true;
            }
            if (LakeFillScrubLabel != null) {
                LakeFillScrubLabel.Text = string.Format(CultureInfo.InvariantCulture,
                    "Coupled Lake Fill · Yr {0:F1}: Lake {1:F1}m ({2:F0}%, {3:F1} km²) · Steep Fs={4:F2} vs Resloped 1:4 Fs={5:F2}",
                    s.Year, s.LakeLevelZ, s.FillPercent, s.LakeAreaKm2, s.SlopeBishopFs, s.ReslopedBishopFs);
            }
        }

        void LakeFillSlider_ValueChanged(object sender, RoutedPropertyChangedEventArgs<double> e)
        {
            if (!_init || _lastLakeFillReport == null) return;
            ApplyLakeFillStepVisual((int)Math.Round(e.NewValue));
        }

        void LakeFillBackfillCheck_Changed(object sender, RoutedEventArgs e)
        {
            if (!_init || _lastLakeFillReport == null || LakeFillSlider == null) return;
            ApplyLakeFillStepVisual((int)Math.Round(LakeFillSlider.Value));
        }

        bool TryInspectNrwGaugeAtClick(Vector3 hit)
        {
            if (_store == null || _nrwGauges == null || _nrwGauges.Count == 0 || ShowNrwGaugesCheck?.IsChecked == false)
                return false;
            double maxPickDist = Math.Clamp(_store.WidthMetres * 0.025, 140.0, 500.0);
            var list = NrwGroundwaterCalibration.InspectNearestGauge(_store, _lastDarcyResult, _lastStratifiedDarcy, _nrwGauges, hit.X, hit.Y, maxPickDist);
            if (list.Count == 0) return false;

            var sb = new System.Text.StringBuilder();
            sb.AppendLine($"NRW Piezometer Inspection — {list[0].Name} ({list[0].LocalX:F0}, {list[0].LocalY:F0} m, Ground {list[0].GroundZ:F1} m NHN):");
            foreach (var g in list) {
                string simStr = double.IsFinite(g.SimulatedHeadZ) ? $"sim {g.SimulatedHeadZ:F1}m (err {g.ResidualM:+0.0;-0.0}m)" : "no Darcy run yet";
                sb.AppendLine(string.Format(CultureInfo.InvariantCulture,
                    "  [{0}] Stw {1,-1} | Filter {2:F1}..{3:F1}m | obs {4:F1}m ({5}) | {6}",
                    g.StationId, string.IsNullOrEmpty(g.Stockwerk) ? "?" : g.Stockwerk, g.FilterTopZ, g.FilterBotZ, g.ObservedHeadZ, g.LatestDate, simStr));
            }
            if (GwCalibrationText != null) GwCalibrationText.Text = sb.ToString().TrimEnd();
            var top = list[0];
            string resTxt = double.IsFinite(top.ResidualM) ? $", sim {top.SimulatedHeadZ:F1} m (err {top.ResidualM:+0.0;-0.0} m)" : "";
            Say($"NRW Gauge {top.Name} (Stw {top.Stockwerk}): obs {top.ObservedHeadZ:F1} m NHN{resTxt}" + (list.Count > 1 ? $" (+{list.Count - 1} co-located storey pin(s))" : ""));
            return true;
        }

        async Task<SulfateTransportReport> RunSulfateTransportAsync(double rhineSulfateMgPerL = 60.0, double spoilSeepSulfateMgPerL = 1400.0)
        {
            if (_store == null || _solvingDarcy) return null;
            if (_lastLakeFillReport == null || _lastLakeFillReport.Steps.Count == 0)
                await RunCoupledLakeFillingAsync();
            if (_lastLakeFillReport == null || _lastLakeFillReport.Steps.Count == 0) return null;

            var rep = await Task.Run(() => NrwGroundwaterCalibration.SimulateLakeSulfateTransport(
                _lastLakeFillReport, rhineSulfateMgPerL, spoilSeepSulfateMgPerL));

            var sb = new System.Text.StringBuilder();
            sb.AppendLine(string.Format(CultureInfo.InvariantCulture,
                "Sulfate & Iron Transport (40 yr · Rhine {0:F0} vs Spoil {1:F0} mg/L · EU limit {2:F0} mg/L · NON-CERTIFIED):",
                rep.RhineSulfateMgPerL, rep.SpoilSeepSulfateMgPerL, rep.EuLimitMgPerL));
            sb.AppendLine("Yr   | Vol Bn m3 | SO4 mg/L | Fe mg/L | Load kt/yr | EU 250");
            foreach (var s in rep.Steps.Where(x => ((int)Math.Round(x.Year * 2)) % 10 == 0 || x == rep.Steps[^1])) {
                sb.AppendLine(string.Format(CultureInfo.InvariantCulture,
                    "{0,4:F1} | {1,9:F2} | {2,8:F0} | {3,7:F1} | {4,10:F1} | {5}",
                    s.Year, s.LakeVolumeBillionM3, s.LakeSulfateMgPerL, s.LakeIronMgPerL, s.AnnualSulfateLoadKt,
                    s.ExceedsEu250Limit ? "EXCEEDED" : "OK"));
            }
            sb.Append(string.Format(CultureInfo.InvariantCulture,
                "Peak SO4 {0:F0} mg/L (yr {1:F1}) -> Final {2:F0} mg/L (Fe {3:F1} mg/L) · Total load {4:F0} kt · Indic. lime {5:F0} kt (~{6:F1} MEUR)",
                rep.PeakSulfateMgPerL, rep.PeakSulfateYear, rep.FinalSulfateMgPerL, rep.FinalIronMgPerL,
                rep.CumulativeSulfateLoadKt, rep.IndicativeLimeKt, rep.IndicativeTreatmentCostMEur));
            if (GwCalibrationText != null) GwCalibrationText.Text = sb.ToString();
            Say($"Sulfate transport solved: peak {rep.PeakSulfateMgPerL:F0} mg/L (yr {rep.PeakSulfateYear:F1}) -> yr 40 {rep.FinalSulfateMgPerL:F0} mg/L (~{rep.IndicativeTreatmentCostMEur:F1} MEUR lime).");
            return rep;
        }

        async void RunSulfateTransport_Click(object sender, RoutedEventArgs e)
        {
            if (_store == null) { Say("Load terrain first."); return; }
            await RunSulfateTransportAsync();
        }

        async Task<EpexDispatchReport> RunEpexDispatchAsync(double meanTariffEurPerKWh = 0.14)
        {
            if (_store == null || _solvingDarcy) return null;
            var ranking = await RankWellDispatchAsync(meanTariffEurPerKWh);
            if (ranking == null || ranking.Wells.Count == 0) return null;

            var rep = await Task.Run(() => NrwGroundwaterCalibration.OptimizeEpexHourlyDispatch(ranking, meanTariffEurPerKWh));
            if (GwCalibrationText != null) {
                GwCalibrationText.Text = string.Format(CultureInfo.InvariantCulture,
                    "EPEX Spot 24h Wind+Solar Tariff Optimization (mean {0:F3} EUR/kWh · NON-CERTIFIED):\n" +
                    "  Tier mix: Essential {1:F0}% (24/7) · Flexible {2:F0}% (shift out of 6 peak hrs) · Shave {3:F0}% (cut 8 peak hrs)\n" +
                    "  Flat 24/7 power cost            : {4:F2} MEUR/yr (eff. {0:F3} EUR/kWh)\n" +
                    "  Pure load-shift (100% vol kept) : {5:F2} MEUR/yr (eff. {6:F3} EUR/kWh -> saves {7:F2} MEUR/yr)\n" +
                    "  Shift + peak-shave bottom 20%   : {8:F2} MEUR/yr (saves {9:F2} MEUR/yr total)",
                    rep.MeanTariffEurPerKWh, rep.EssentialSharePct, rep.FlexibleSharePct, rep.ShaveSharePct,
                    rep.FlatAnnualPowerMEur, rep.ShiftOnlyAnnualPowerMEur, rep.EffectiveShiftTariffEurPerKWh, rep.PureShiftSavingsMEurPerYr,
                    rep.ShiftAndShaveAnnualPowerMEur, rep.CombinedShiftShaveSavingsMEurPerYr);
            }
            Say($"EPEX hourly dispatch: pure load-shift saves {rep.PureShiftSavingsMEurPerYr:F2} MEUR/yr (100% volume), shift+shave saves {rep.CombinedShiftShaveSavingsMEurPerYr:F2} MEUR/yr.");
            return rep;
        }

        async void RunEpexDispatch_Click(object sender, RoutedEventArgs e)
        {
            if (_store == null) { Say("Load terrain first."); return; }
            await RunEpexDispatchAsync();
        }

        void ImportWellsCsv_Click(object sender, RoutedEventArgs e)
        {
            if (_store == null) { Say("Load terrain first."); return; }
            var dlg = new Microsoft.Win32.OpenFileDialog {
                Title = "Import dewatering wells (CSV)",
                Filter = "CSV files (*.csv)|*.csv|All files (*.*)|*.*"
            };
            if (dlg.ShowDialog() != true) return;
            try {
                var fi = new System.IO.FileInfo(dlg.FileName);
                if (fi.Length > 2 * 1024 * 1024) {
                    Say("Well CSV import refused: file exceeds 2 MB safety limit.");
                    return;
                }
                string txt = System.IO.File.ReadAllText(dlg.FileName);
                int count = ImportWellScheduleCsv(txt, out int truncated, out int skipped);
                string extra = (truncated > 0 ? $" ({truncated} truncated at 20-well cap)" : "")
                    + (skipped > 0 ? $" ({skipped} malformed row(s) skipped)" : "");
                Say($"Imported {count} dewatering well(s) from {System.IO.Path.GetFileName(dlg.FileName)}{extra}.");
            } catch (Exception ex) {
                Say("Well CSV import error: " + ex.Message);
            }
        }

        int ImportWellScheduleCsv(string csvText) => ImportWellScheduleCsv(csvText, out _, out _);

        int ImportWellScheduleCsv(string csvText, out int truncated, out int skipped)
        {
            var (wells, pumps) = NrwGroundwaterCalibration.ImportWellsFromCsv(_store, csvText, out truncated, out skipped);
            if (wells.Count == 0) return 0;
            var w = EnsureWater();
            using (AcquireSimExclusive()) {
                w.Wells.Clear();
                w.Pumps.Clear();
                w.Wells.AddRange(wells);
                w.Pumps.AddRange(pumps);
                _selectedWellIndex = 0;
                _selectedPumpIndex = 0;
            }
            SyncWaterUi();
            EvaluateWaterLive(updateStatus: false);
            RefreshOverlay();
            return wells.Count;
        }

        void ExportWells_Click(object sender, RoutedEventArgs e)
        {
            if (_store == null || _water == null || _water.Wells.Count == 0) {
                Say("No wells to export. Place wells or generate OSM Rim Gallery first.");
                return;
            }
            var dlg = new Microsoft.Win32.SaveFileDialog {
                Title = "Export well schedule (CSV + MODFLOW .wel)",
                FileName = "hambach_wells.csv",
                Filter = "CSV well schedule (*.csv)|*.csv|MODFLOW WEL package (*.wel)|*.wel"
            };
            if (dlg.ShowDialog() != true) return;
            try {
                string path = dlg.FileName;
                if (path.EndsWith(".wel", StringComparison.OrdinalIgnoreCase)) {
                    System.IO.File.WriteAllText(path, NrwGroundwaterCalibration.ExportModflowWelPackage(_store, _water));
                    Say($"Exported MODFLOW .wel package to {System.IO.Path.GetFileName(path)}.");
                } else {
                    System.IO.File.WriteAllText(path, NrwGroundwaterCalibration.ExportWellsToCsv(_store, _water));
                    string welPath = System.IO.Path.ChangeExtension(path, ".wel");
                    System.IO.File.WriteAllText(welPath, NrwGroundwaterCalibration.ExportModflowWelPackage(_store, _water));
                    Say($"Exported CSV + MODFLOW .wel to {System.IO.Path.GetFileName(path)} and {System.IO.Path.GetFileName(welPath)}.");
                }
            } catch (Exception ex) {
                Say("Well export error: " + ex.Message);
            }
        }

        async Task<OptimalDispatchComparisonReport> ApplyOptimalDispatchAsync(double curtailFraction = 0.20, bool applyToPumps = true, double electricityEurPerKWh = 0.14)
        {
            if (_store == null || _solvingDarcy) return null;
            _solvingDarcy = true;
            if (ApplyCurtailBtn != null) ApplyCurtailBtn.IsEnabled = false;
            try {
                if (_nrwGauges == null || _nrwGauges.Count == 0)
                    await LoadNrwGaugesAsync();
                var w = EnsureWater();
                if (w.Wells.Count == 0)
                    await GenerateOsmRimWellGalleryAsync();
                double kSand = Math.Clamp(ParseDoubleInvariant(DarcyKSandBox?.Text, 5e-5), 1e-10, 1e-1);
                double kClay = Math.Clamp(ParseDoubleInvariant(DarcyKClayBox?.Text, 1e-7), 1e-12, 1e-2);
                double kCoal = Math.Clamp(ParseDoubleInvariant(DarcyKCoalBox?.Text, 5e-6), 1e-11, 1e-2);
                bool useFault = TransientFaultCheck?.IsChecked == true;
                if (GwCalibrationText != null) GwCalibrationText.Text = $"Running full nonlinear A/B verification of curtailing bottom {curtailFraction * 100:F0}% wells...";
                var store = CloneLiveStore();
                var gauges = _nrwGauges;
                var rep = await Task.Run(() => NrwGroundwaterCalibration.EvaluateOptimalDispatchComparison(
                    store, w, gauges, curtailFraction, kSand, kClay, kCoal, useFault, electricityEurPerKWh));

                if (applyToPumps && rep.CurtailedWellIndices.Count > 0) {
                    var idxSet = new HashSet<int>(rep.CurtailedWellIndices);
                    using (AcquireSimExclusive()) {
                        foreach (var pm in w.Pumps)
                            if (idxSet.Contains(pm.WellIndex)) pm.Enabled = false;
                        if (rep.AfterStratified?.Darcy != null && rep.AfterStratified.Darcy.Ok) {
                            _lastStratifiedDarcy = rep.AfterStratified;
                            _lastDarcyResult = rep.AfterStratified.Darcy;
                        }
                    }
                    if (_lastDarcyResult != null) {
                        Viewport.SetWaterTable(_lastDarcyResult.WaterTableSurface);
                        Viewport.SetDrawdownMap(_lastDarcyResult.DrawdownMapSurface);
                    }
                    SyncWaterUi();
                    RefreshOverlay();
                }

                if (GwCalibrationText != null) {
                    GwCalibrationText.Text = string.Format(CultureInfo.InvariantCulture,
                        "Nonlinear Curtailment A/B ({0} wells OFF: {1} · {2:F0} ms · NON-CERTIFIED):\n" +
                        "  Well pumping: {3:F1} -> {4:F1} Mm³/yr · Well power: {5:F2} -> {6:F2} MEUR/yr (Gross save {7:F2} MEUR/yr)\n" +
                        "  Pit seepage : {8:F1} -> {9:F1} Mm³/yr (+{10:F1} Mm³/yr actual vs +{11:F1} linear · Extra sump {12:F2} MEUR/yr)\n" +
                        "  NET SAVINGS : {13:+0.00;-0.00} MEUR/yr · Critical Slope Fs: {14:F2} -> {15:F2} · 80-Gauge RMSE: {16:F1} -> {17:F1} m",
                        rep.CurtailedWellNames.Count, string.Join(", ", rep.CurtailedWellNames), rep.SolveMs,
                        rep.BeforeWellMm3PerYr, rep.AfterWellMm3PerYr, rep.BeforeWellPowerMEurPerYr, rep.AfterWellPowerMEurPerYr, rep.GrossWellPowerSavingsMEurPerYr,
                        rep.BeforeSeepageMm3PerYr, rep.AfterSeepageMm3PerYr, rep.ActualExtraSeepageMm3PerYr, rep.LinearPredictedExtraSeepageMm3PerYr, rep.ExtraSumpPowerMEurPerYr,
                        rep.NetPowerSavingsMEurPerYr, rep.BeforeSlopeBishopFs, rep.AfterSlopeBishopFs, rep.BeforeGaugeRmseM, rep.AfterGaugeRmseM);
                }
                Say($"Nonlinear curtailment A/B done: NET {rep.NetPowerSavingsMEurPerYr:+0.00;-0.00} MEUR/yr savings (Gross {rep.GrossWellPowerSavingsMEurPerYr:F2}, extra sump {rep.ExtraSumpPowerMEurPerYr:F2}), Slope Fs {rep.BeforeSlopeBishopFs:F2} -> {rep.AfterSlopeBishopFs:F2}.");
                return rep;
            } catch (Exception ex) {
                if (GwCalibrationText != null) GwCalibrationText.Text = "Curtailment A/B error: " + ex.Message;
                Say("Curtailment A/B error: " + ex.Message);
                return null;
            } finally {
                _solvingDarcy = false;
                if (ApplyCurtailBtn != null) ApplyCurtailBtn.IsEnabled = true;
            }
        }

        async void ApplyCurtail_Click(object sender, RoutedEventArgs e)
        {
            if (_store == null) { Say("Load terrain first."); return; }
            await ApplyOptimalDispatchAsync(curtailFraction: 0.20, applyToPumps: true);
        }

        async void RunLakeFill_Click(object sender, RoutedEventArgs e)
        {
            if (_store == null) { Say("Load terrain first."); return; }
            await RunCoupledLakeFillingAsync();
        }

        async Task<WellDispatchReport> RankWellDispatchAsync(double electricityEurPerKWh = 0.14)
        {
            if (_store == null || _solvingDarcy) return null;
            _solvingDarcy = true;
            if (RankWellDispatchBtn != null) RankWellDispatchBtn.IsEnabled = false;
            try {
                if (_nrwGauges == null || _nrwGauges.Count == 0)
                    await LoadNrwGaugesAsync();
                var w = EnsureWater();
                if (w.Wells.Count == 0)
                    await GenerateOsmRimWellGalleryAsync();
                double kSand = Math.Clamp(ParseDoubleInvariant(DarcyKSandBox?.Text, 5e-5), 1e-10, 1e-1);
                double kClay = Math.Clamp(ParseDoubleInvariant(DarcyKClayBox?.Text, 1e-7), 1e-12, 1e-2);
                double kCoal = Math.Clamp(ParseDoubleInvariant(DarcyKCoalBox?.Text, 5e-6), 1e-11, 1e-2);
                bool useFault = TransientFaultCheck?.IsChecked == true;
                if (GwCalibrationText != null) GwCalibrationText.Text = "Computing single-factorization 3D FEM marginal dispatch ranking for all wells...";
                var store = CloneLiveStore();
                var gauges = _nrwGauges;
                var rep = await Task.Run(() => NrwGroundwaterCalibration.RankWellDispatchValue(
                    store, w, gauges, kSand, kClay, kCoal, useFault, electricityEurPerKWh));

                var sb = new System.Text.StringBuilder();
                sb.AppendLine(string.Format(CultureInfo.InvariantCulture,
                    "Well Dispatch Ranking ({0} wells · {1:F0} ms · Total {2:F1} GWh/yr = {3:F1} MEUR/yr · NON-CERTIFIED):",
                    rep.Wells.Count, rep.SolveMs, rep.TotalWellEnergyGWhPerYr, rep.TotalWellPowerMEurPerYr));
                sb.AppendLine("#  | Well   | Lift | MEUR | SeepPrev | m3/kWh | Tier");
                foreach (var r in rep.Wells.Take(5).Concat(rep.Wells.Skip(Math.Max(5, rep.Wells.Count - 5)))) {
                    sb.AppendLine(string.Format(CultureInfo.InvariantCulture,
                        "{0,2} | {1,-6} | {2,3:F0}m | {3,4:F2} | {4,5:F1} Mm3 | {5,6:F3} | {6}",
                        r.Rank, r.Name.Length > 6 ? r.Name.Substring(0, 6) : r.Name, r.LiftM, r.PowerCostMEurPerYr,
                        r.SeepageInterceptedMm3PerYr, r.SeepageM3PerKWh, r.DispatchTier));
                }
                sb.Append(string.Format(CultureInfo.InvariantCulture,
                    "Curtailing bottom 20% wells saves {0:F2} MEUR/yr power for +{1:F1} Mm³/yr pit seepage.",
                    rep.Bottom20PctCurtailSavingsMEurPerYr, rep.Bottom20PctExtraSeepageMm3PerYr));
                if (GwCalibrationText != null) GwCalibrationText.Text = sb.ToString();
                Say($"Well dispatch ranked ({rep.Wells.Count} wells in {rep.SolveMs:F0} ms): curtailing bottom 20% saves {rep.Bottom20PctCurtailSavingsMEurPerYr:F2} MEUR/yr.");
                return rep;
            } catch (Exception ex) {
                if (GwCalibrationText != null) GwCalibrationText.Text = "Well dispatch error: " + ex.Message;
                Say("Well dispatch error: " + ex.Message);
                return null;
            } finally {
                _solvingDarcy = false;
                if (RankWellDispatchBtn != null) RankWellDispatchBtn.IsEnabled = true;
            }
        }

        async void RankWellDispatch_Click(object sender, RoutedEventArgs e)
        {
            if (_store == null) { Say("Load terrain first."); return; }
            await RankWellDispatchAsync();
        }

        PlanWater EnsureWater()
        {
            if (_water == null) {
                _water = new PlanWater {
                    HorizonDays = 365,
                    PumpEfficiency = 0.65
                };
            }
            return _water;
        }

        static double ParseDoubleInvariant(string text, double fallback)
        {
            if (string.IsNullOrWhiteSpace(text)) return fallback;
            string norm = text.Trim().Replace(',', '.');
            return double.TryParse(norm, NumberStyles.Float, CultureInfo.InvariantCulture, out double v) && double.IsFinite(v)
                ? v
                : fallback;
        }

        void SyncWaterUi()
        {
            if (WellListBox == null || PumpListBox == null || PumpAssignCombo == null) return;
            _syncingWaterUi = true;
            try {
                var w = _water;
                int wellCount = w?.Wells.Count ?? 0;
                int pumpCount = w?.Pumps.Count ?? 0;

                if (_selectedWellIndex >= wellCount) _selectedWellIndex = wellCount - 1;
                if (_selectedWellIndex < 0 && wellCount > 0) _selectedWellIndex = 0;
                if (_selectedPumpIndex >= pumpCount) _selectedPumpIndex = pumpCount - 1;
                if (_selectedPumpIndex < 0 && pumpCount > 0) _selectedPumpIndex = 0;

                var wellItems = new List<string>(wellCount);
                if (w != null) {
                    for (int i = 0; i < w.Wells.Count; ++i) {
                        var well = w.Wells[i];
                        string label = string.IsNullOrWhiteSpace(well.Name) ? $"Well {i + 1}" : well.Name;
                        double effRate = MineWater.EffectiveWellRateM3PerH(w, i);
                        bool hasPump = w.Pumps.Any(p => p.WellIndex == i);
                        string rateStr = hasPump ? $"Q={effRate:F0}/{well.QM3PerH:F0}" : $"Q={effRate:F0}";
                        wellItems.Add($"{label} ({well.X:F0}, {well.Y:F0}) D={well.DepthM:F0}m [{well.ScreenTopM:F0}-{well.ScreenBottomM:F0}m] {rateStr} m³/h");
                    }
                }
                WellListBox.ItemsSource = wellItems;
                WellListBox.SelectedIndex = _selectedWellIndex;

                var assignItems = new List<string>(wellCount + 1) { "Pit sump (free drainage)" };
                if (w != null) {
                    for (int i = 0; i < w.Wells.Count; ++i) {
                        string label = string.IsNullOrWhiteSpace(w.Wells[i].Name) ? $"Well {i + 1}" : w.Wells[i].Name;
                        assignItems.Add($"Well {i + 1}: {label}");
                    }
                }
                PumpAssignCombo.ItemsSource = assignItems;

                var pumpItems = new List<string>(pumpCount);
                if (w != null) {
                    for (int i = 0; i < w.Pumps.Count; ++i) {
                        var p = w.Pumps[i];
                        string label = string.IsNullOrWhiteSpace(p.Name) ? $"Pump {i + 1}" : p.Name;
                        string state = p.Enabled ? "ON" : "OFF";
                        string target = p.WellIndex >= 0 && p.WellIndex < wellCount
                            ? $"Well {p.WellIndex + 1}"
                            : "Pit sump";
                        pumpItems.Add($"{label} [{state}] {p.CapacityM3PerH:F0} m³/h -> {target}");
                    }
                }
                PumpListBox.ItemsSource = pumpItems;
                PumpListBox.SelectedIndex = _selectedPumpIndex;

                PopulateSelectedWellFields();
                PopulateSelectedPumpFields();

                if (w != null) {
                    WaterEffBox.Text = w.PumpEfficiency.ToString("0.##", CultureInfo.InvariantCulture);
                    WaterHorizonBox.Text = w.HorizonDays.ToString("0", CultureInfo.InvariantCulture);
                }
            } finally {
                _syncingWaterUi = false;
            }
        }

        void PopulateSelectedWellFields()
        {
            if (_water == null || _selectedWellIndex < 0 || _selectedWellIndex >= _water.Wells.Count) return;
            var well = _water.Wells[_selectedWellIndex];
            WellDepthBox.Text = well.DepthM.ToString("0.#", CultureInfo.InvariantCulture);
            WellScreenTopBox.Text = well.ScreenTopM.ToString("0.#", CultureInfo.InvariantCulture);
            WellScreenBotBox.Text = well.ScreenBottomM.ToString("0.#", CultureInfo.InvariantCulture);
            WellRateBox.Text = well.QM3PerH.ToString("0.#", CultureInfo.InvariantCulture);
            WellStartDayBox.Text = well.StartDay.ToString("0.#", CultureInfo.InvariantCulture);
        }

        void PopulateSelectedPumpFields()
        {
            if (_water == null || _selectedPumpIndex < 0 || _selectedPumpIndex >= _water.Pumps.Count) {
                if (PumpAssignCombo.Items.Count > 0 && PumpAssignCombo.SelectedIndex < 0) PumpAssignCombo.SelectedIndex = 0;
                return;
            }
            var pump = _water.Pumps[_selectedPumpIndex];
            PumpCapBox.Text = pump.CapacityM3PerH.ToString("0.#", CultureInfo.InvariantCulture);
            PumpEnabledCheck.IsChecked = pump.Enabled;
            int comboIdx = pump.WellIndex >= 0 && pump.WellIndex < _water.Wells.Count ? pump.WellIndex + 1 : 0;
            PumpAssignCombo.SelectedIndex = comboIdx;
        }

        bool HandleTerrainLeftDown(Vector3 hit)
        {
            if (_mode != Mode.Well || _store == null || _running || _loading || _water == null || _water.Wells.Count == 0)
                return false;

            int bestIdx = -1;
            double bestDistSq = 120.0 * 120.0;
            for (int i = 0; i < _water.Wells.Count; ++i) {
                double dx = _water.Wells[i].X - hit.X;
                double dy = _water.Wells[i].Y - hit.Y;
                double d2 = dx * dx + dy * dy;
                if (d2 <= bestDistSq) {
                    bestDistSq = d2;
                    bestIdx = i;
                }
            }
            if (bestIdx < 0) return false;

            _draggingWellIndex = bestIdx;
            _selectedWellIndex = bestIdx;
            SyncWaterUi();
            RefreshOverlay();
            Say($"Dragging well {bestIdx + 1} — release left mouse button to drop.");
            return true;
        }

        void HandleTerrainDrag(Vector3 hit)
        {
            if (_draggingWellIndex < 0 || _water == null || _draggingWellIndex >= _water.Wells.Count) return;
            var w = _water.Wells[_draggingWellIndex];
            w.X = Math.Clamp(hit.X, -1e7, 1e7);
            w.Y = Math.Clamp(hit.Y, -1e7, 1e7);
            RefreshOverlay();
        }

        void HandleTerrainDragEnd()
        {
            if (_draggingWellIndex < 0) return;
            int idx = _draggingWellIndex;
            _draggingWellIndex = -1;
            if (_water != null && idx < _water.Wells.Count) {
                var w = _water.Wells[idx];
                SyncWaterUi();
                if (_waterContour != null) EvaluateWaterLive(updateStatus: false);
                else RefreshOverlay();
                Say($"Well {idx + 1} moved to ({w.X:F0}, {w.Y:F0}) m.");
            }
        }

        void PlaceWellAt(Vector2 p)
        {
            if (_running || _loading) return;
            var w = EnsureWater();
            if (w.Wells.Count >= 100) {
                Say("Maximum of 100 wells reached.");
                return;
            }
            double depth = Math.Clamp(ParseDoubleInvariant(WellDepthBox.Text, 120.0), 5.0, 1000.0);
            double top = Math.Clamp(ParseDoubleInvariant(WellScreenTopBox.Text, 40.0), 0.0, depth - 1.0);
            double bot = Math.Clamp(ParseDoubleInvariant(WellScreenBotBox.Text, Math.Min(depth, 110.0)), top + 1.0, depth);
            double rate = Math.Clamp(ParseDoubleInvariant(WellRateBox.Text, 350.0), 0.0, 20000.0);
            double start = Math.Clamp(ParseDoubleInvariant(WellStartDayBox.Text, -365.0), -36500.0, 36500.0);

            int num;
            using (AcquireSimExclusive()) {
                num = w.Wells.Count + 1;
                w.Wells.Add(new WaterWell {
                    Name = $"W{num}",
                    X = Math.Clamp(p.X, -1e7, 1e7),
                    Y = Math.Clamp(p.Y, -1e7, 1e7),
                    DepthM = depth,
                    ScreenTopM = top,
                    ScreenBottomM = bot,
                    QM3PerH = rate,
                    StartDay = start
                });
                _selectedWellIndex = w.Wells.Count - 1;
            }
            SyncWaterUi();
            if (_waterContour != null) EvaluateWaterLive(updateStatus: false);
            else RefreshOverlay();
            Say($"Placed well W{num} at ({p.X:F0}, {p.Y:F0}) m (depth {depth:F0} m, screen {top:F0}-{bot:F0} m).");
        }

        void WellList_SelectionChanged(object sender, SelectionChangedEventArgs e)
        {
            if (_syncingWaterUi || WellListBox == null) return;
            _selectedWellIndex = WellListBox.SelectedIndex;
            PopulateSelectedWellFields();
            RefreshOverlay();
        }

        void ApplyWell_Click(object sender, RoutedEventArgs e)
        {
            if (_running || _loading) return;
            if (_water == null || _selectedWellIndex < 0 || _selectedWellIndex >= _water.Wells.Count) {
                Say("Select a well first (or switch to Well mode and click the terrain to place one).");
                return;
            }
            using (AcquireSimExclusive()) {
                var well = _water.Wells[_selectedWellIndex];
                double depth = Math.Clamp(ParseDoubleInvariant(WellDepthBox.Text, well.DepthM), 5.0, 1000.0);
                double top = Math.Clamp(ParseDoubleInvariant(WellScreenTopBox.Text, well.ScreenTopM), 0.0, depth - 1.0);
                double bot = Math.Clamp(ParseDoubleInvariant(WellScreenBotBox.Text, well.ScreenBottomM), top + 1.0, depth);
                well.DepthM = depth;
                well.ScreenTopM = top;
                well.ScreenBottomM = bot;
                well.QM3PerH = Math.Clamp(ParseDoubleInvariant(WellRateBox.Text, well.QM3PerH), 0.0, 20000.0);
                well.StartDay = Math.Clamp(ParseDoubleInvariant(WellStartDayBox.Text, well.StartDay), -36500.0, 36500.0);
            }
            SyncWaterUi();
            if (_waterContour != null) EvaluateWaterLive(updateStatus: false);
            else RefreshOverlay();
            Say($"Updated well {_selectedWellIndex + 1}.");
        }

        void DeleteWell_Click(object sender, RoutedEventArgs e)
        {
            if (_running || _loading) return;
            if (_water == null || _selectedWellIndex < 0 || _selectedWellIndex >= _water.Wells.Count) return;
            int removed = _selectedWellIndex;
            using (AcquireSimExclusive()) {
                _water.Wells.RemoveAt(removed);
                foreach (var p in _water.Pumps) {
                    if (p.WellIndex == removed) p.WellIndex = -1;
                    else if (p.WellIndex > removed) p.WellIndex--;
                }
                _selectedWellIndex = Math.Min(removed, _water.Wells.Count - 1);
            }
            SyncWaterUi();
            if (_waterContour != null) EvaluateWaterLive(updateStatus: false);
            else RefreshOverlay();
            Say($"Deleted well {removed + 1}.");
        }

        void PumpList_SelectionChanged(object sender, SelectionChangedEventArgs e)
        {
            if (_syncingWaterUi || PumpListBox == null) return;
            _selectedPumpIndex = PumpListBox.SelectedIndex;
            PopulateSelectedPumpFields();
        }

        void AddPump_Click(object sender, RoutedEventArgs e)
        {
            if (_running || _loading) return;
            var w = EnsureWater();
            if (w.Pumps.Count >= 20) {
                Say("Maximum of 20 pumps reached.");
                return;
            }
            double cap = Math.Clamp(ParseDoubleInvariant(PumpCapBox.Text, 800.0), 0.0, 20000.0);
            bool on = PumpEnabledCheck.IsChecked == true;
            int rawWellIdx = PumpAssignCombo.SelectedIndex > 0 ? PumpAssignCombo.SelectedIndex - 1 : -1;
            int wellIdx = Math.Clamp(rawWellIdx, -1, w.Wells.Count - 1);
            int num;
            using (AcquireSimExclusive()) {
                num = w.Pumps.Count + 1;
                w.Pumps.Add(new WaterPump {
                    Name = $"P{num}",
                    CapacityM3PerH = cap,
                    Enabled = on,
                    WellIndex = wellIdx
                });
                _selectedPumpIndex = w.Pumps.Count - 1;
            }
            SyncWaterUi();
            if (_waterContour != null) EvaluateWaterLive(updateStatus: false);
            Say($"Added pump P{num} ({cap:F0} m³/h, {(on ? "ON" : "OFF")}).");
        }

        void ApplyPump_Click(object sender, RoutedEventArgs e)
        {
            if (_running || _loading) return;
            if (_water == null || _selectedPumpIndex < 0 || _selectedPumpIndex >= _water.Pumps.Count) {
                Say("Select or add a pump first.");
                return;
            }
            using (AcquireSimExclusive()) {
                var pump = _water.Pumps[_selectedPumpIndex];
                pump.CapacityM3PerH = Math.Clamp(ParseDoubleInvariant(PumpCapBox.Text, pump.CapacityM3PerH), 0.0, 20000.0);
                pump.Enabled = PumpEnabledCheck.IsChecked == true;
                int rawWellIdx = PumpAssignCombo.SelectedIndex > 0 ? PumpAssignCombo.SelectedIndex - 1 : -1;
                pump.WellIndex = Math.Clamp(rawWellIdx, -1, _water.Wells.Count - 1);
            }
            SyncWaterUi();
            if (_waterContour != null) EvaluateWaterLive(updateStatus: false);
            Say($"Updated pump {_selectedPumpIndex + 1}.");
        }

        void DeletePump_Click(object sender, RoutedEventArgs e)
        {
            if (_running || _loading) return;
            if (_water == null || _selectedPumpIndex < 0 || _selectedPumpIndex >= _water.Pumps.Count) return;
            int removed = _selectedPumpIndex;
            using (AcquireSimExclusive()) {
                _water.Pumps.RemoveAt(removed);
                _selectedPumpIndex = Math.Min(removed, _water.Pumps.Count - 1);
            }
            SyncWaterUi();
            if (_waterContour != null) EvaluateWaterLive(updateStatus: false);
            Say($"Deleted pump {removed + 1}.");
        }

        void EvaluateWater_Click(object sender, RoutedEventArgs e) => EvaluateWaterLive(updateStatus: true);

        async void SolveDarcy_Click(object sender, RoutedEventArgs e)
        {
            if (_store == null) { Say("Load terrain before solving 3D Darcy groundwater flow."); return; }
            if (_solvingDarcy) return;
            await SolveDarcyAsync(showWaterTable: ShowWaterTableCheck?.IsChecked == true, showDrawdownMap: ShowDrawdownMapCheck?.IsChecked == true);
        }

        async void SolveTransientDarcy_Click(object sender, RoutedEventArgs e)
        {
            if (_store == null) { Say("Load terrain before solving transient 3D Darcy groundwater flow."); return; }
            if (_solvingDarcy) return;
            await SolveTransientDarcyAsync(
                totalDays: ParseDoubleInvariant(WaterHorizonBox?.Text, 365.0),
                timeSteps: 12,
                showWaterTable: ShowWaterTableCheck?.IsChecked == true,
                showDrawdownMap: ShowDrawdownMapCheck?.IsChecked == true);
        }

        void DarcyOverlay_Changed(object sender, RoutedEventArgs e)
        {
            if (!_init) return;
            bool hasSurface = _lastDarcyResult != null || _lastTransientResult != null;
            Viewport.ShowWaterTable = ShowWaterTableCheck?.IsChecked == true && hasSurface;
            Viewport.ShowDrawdownMap = ShowDrawdownMapCheck?.IsChecked == true && hasSurface;
        }

        void ClearWater_Click(object sender, RoutedEventArgs e)
        {
            _waterContour = null;
            _lastDarcyResult = null;
            _lastTransientResult = null;
            Viewport.ShowWaterTable = false;
            Viewport.ShowDrawdownMap = false;
            if (ShowWaterTableCheck != null) ShowWaterTableCheck.IsChecked = false;
            if (ShowDrawdownMapCheck != null) ShowDrawdownMapCheck.IsChecked = false;
            RefreshOverlay();
            WaterMetricsText.Text = "Water overlay cleared (wells & pumps kept).";
            if (DarcyMetricsText != null) DarcyMetricsText.Text = "";
            WaterPerWellText.Text = "";
        }

        async void EvaluateSlope_Click(object sender, RoutedEventArgs e)
        {
            if (_store == null) { Say("Load terrain before evaluating 3D slope stability."); return; }
            if (_solvingDarcy) return;
            var sit = (DesignSituation)Math.Clamp(SlopeSituationCombo?.SelectedIndex ?? 1, 0, 2);
            await EvaluateSlopeAsync(sit, showSlip: true);
        }

        void SlopeOverlay_Changed(object sender, RoutedEventArgs e)
        {
            if (!_init) return;
            Viewport.ShowSlipSurface = ShowSlipSurfaceCheck?.IsChecked == true && _lastSlopeReport != null;
        }

        async Task<SlopeStabilityReport> EvaluateSlopeAsync(DesignSituation situation, bool showSlip)
        {
            _solvingDarcy = true;
            if (EvaluateSlopeBtn != null) EvaluateSlopeBtn.IsEnabled = false;
            try {
                if (SlopeMetricsText != null) SlopeMetricsText.Text = "Evaluating 3D columns (Bishop/Janbu/Hovland GEO-3) & FEM SSR...";
                var w = EnsureWater();
                var store = CloneLiveStore();
                if (store == null) return null;
                var darcy = _lastDarcyResult;
                var report = await Task.Run(() => SlopeStability3D.EvaluateCriticalSlopeForTerrain(store, w, darcy, situation));
                _lastSlopeReport = report;
                Viewport.SetSlipSurface(report.SlipSurfaceMesh);
                if (ShowSlipSurfaceCheck != null) ShowSlipSurfaceCheck.IsChecked = showSlip;
                Viewport.ShowSlipSurface = showSlip;
                UpdateSlopeUi(report);
                if (MainTabs != null && TabGeotech != null) MainTabs.SelectedItem = TabGeotech;
                if (SlopeExpander != null) SlopeExpander.IsExpanded = true;
                SlopeExpander?.BringIntoView();
                Say($"Slope 3D (NON-CERTIFIED): pumped Bishop Fs={report.PumpedLem.BishopFs:F2} vs unpumped {report.UnpumpedLem.BishopFs:F2} (delta {report.DeltaFsFromPumping:+0.000;-0.000}).");
                return report;
            } catch (Exception ex) {
                if (SlopeMetricsText != null) SlopeMetricsText.Text = "Slope evaluation error: " + ex.Message;
                Say("Slope evaluation error: " + ex.Message);
                return null;
            } finally {
                _solvingDarcy = false;
                if (EvaluateSlopeBtn != null) EvaluateSlopeBtn.IsEnabled = true;
            }
        }

        async Task<SlopeStabilityReport> InspectSlopeAtPointAsync(Vector2 point, DesignSituation situation, bool showSlip)
        {
            if (_store == null) { Say("Load terrain before inspecting a slope."); return null; }
            if (_solvingDarcy) return null;
            _solvingDarcy = true;
            if (EvaluateSlopeBtn != null) EvaluateSlopeBtn.IsEnabled = false;
            try {
                if (SlopeMetricsText != null) SlopeMetricsText.Text = $"Evaluating 3D slope & FEM SSR at ({point.X:F0}, {point.Y:F0}) m...";
                var w = EnsureWater();
                var store = CloneLiveStore();
                if (store == null) return null;
                var darcy = _lastDarcyResult;
                var report = await Task.Run(() => SlopeStability3D.EvaluateSlopeAtPoint(store, w, darcy, point.X, point.Y, situation));
                _lastSlopeReport = report;
                Viewport.SetSlipSurface(report.SlipSurfaceMesh);
                if (ShowSlipSurfaceCheck != null) ShowSlipSurfaceCheck.IsChecked = showSlip;
                Viewport.ShowSlipSurface = showSlip;
                UpdateSlopeUi(report);
                if (MainTabs != null && TabGeotech != null) MainTabs.SelectedItem = TabGeotech;
                if (SlopeExpander != null) SlopeExpander.IsExpanded = true;
                SlopeExpander?.BringIntoView();
                Say($"Slope at ({point.X:F0}, {point.Y:F0}) m (NON-CERTIFIED): Bishop Fs={report.PumpedLem.BishopFs:F2}, mu={report.PumpedLem.Geo3Utilization:F2}.");
                return report;
            } catch (Exception ex) {
                if (SlopeMetricsText != null) SlopeMetricsText.Text = "Slope evaluation error: " + ex.Message;
                Say("Slope evaluation error: " + ex.Message);
                return null;
            } finally {
                _solvingDarcy = false;
                if (EvaluateSlopeBtn != null) EvaluateSlopeBtn.IsEnabled = true;
            }
        }

        void SlopeInspectBtn_Click(object sender, RoutedEventArgs e)
        {
            if (ModeSlopeInspect != null) ModeSlopeInspect.IsChecked = true;
            Say(UiStrings.Current == UiLanguage.De
                ? "Böschung prüfen: Klicke auf eine beliebige Böschung im 3D-Gelände."
                : "Inspect slope: click any bench wall in the 3D terrain.");
        }

        async Task<McpToolResult> ExecuteSlopeAtPointMcpToolAsync(JsonObject args)
        {
            if (_store == null) return new McpToolResult { Text = "Terrain not loaded yet.", IsError = true };
            if (args["x"] == null || args["y"] == null)
                return new McpToolResult { Text = "Both 'x' and 'y' coordinates (metres) are required.", IsError = true };
            double x = args["x"].GetValue<double>();
            double y = args["y"].GetValue<double>();
            string sitStr = args["situation"]?.GetValue<string>() ?? "Transient_BS_T";
            if (!SlopeStability3D.TryParseDesignSituation(sitStr, out DesignSituation sit))
                return new McpToolResult {
                    Text = $"Invalid design situation '{sitStr}'. Allowed values: Permanent_BS_P (BS-P), Transient_BS_T (BS-T), Accidental_BS_A (BS-A).",
                    IsError = true
                };
            if (SlopeSituationCombo != null) SlopeSituationCombo.SelectedIndex = (int)sit;
            bool showSlip = args["showSlipSurface"]?.GetValue<bool>() ?? true;
            var r = await InspectSlopeAtPointAsync(new Vector2((float)x, (float)y), sit, showSlip);
            if (r == null) return new McpToolResult { Text = "Point slope evaluation failed.", IsError = true };
            return new McpToolResult {
                IsError = !r.PumpedFemSsr.Ok,
                Text = JsonSerializer.Serialize(new {
                    certified = r.Certified,
                    nonCertified = true,
                    synthetic = r.Synthetic,
                    disclaimer = r.Disclaimer,
                    janbuNote = "Simplified Janbu with the empirical correction factor f0 (Janbu 1973; d/L from the slip base chord).",
                    x,
                    y,
                    centerX = r.CenterX,
                    centerY = r.CenterY,
                    localSlopeDeg = r.LocalSlopeDeg,
                    dominantLayer = r.DominantLayerName,
                    darcyCoupled = r.DarcyCoupled,
                    situation = r.Situation.ToString(),
                    pumped = new {
                        r.PumpedLem.BishopFs, r.PumpedLem.JanbuFs, r.PumpedLem.HovlandFs,
                        r.PumpedLem.BishopConverged, r.PumpedLem.JanbuConverged,
                        r.PumpedLem.FsClamped, r.PumpedLem.ZeroDrivingForce,
                        r.PumpedLem.Geo3PartialFactor, r.PumpedLem.Geo3Utilization,
                        r.PumpedLem.ActiveColumns, r.PumpedLem.SlidingVolumeM3, r.PumpedLem.MeanPorePressureKPa
                    },
                    unpumped = new {
                        r.UnpumpedLem.BishopFs, r.UnpumpedLem.JanbuFs, r.UnpumpedLem.HovlandFs,
                        r.UnpumpedLem.BishopConverged, r.UnpumpedLem.JanbuConverged,
                        r.UnpumpedLem.FsClamped, r.UnpumpedLem.ZeroDrivingForce,
                        r.UnpumpedLem.Geo3Utilization, r.UnpumpedLem.MeanPorePressureKPa
                    },
                    deltaFsFromPumping = r.DeltaFsFromPumping,
                    femSsr = new {
                        ok = r.PumpedFemSsr.Ok,
                        factorizationFailed = r.PumpedFemSsr.FactorizationFailed,
                        degenerateTetCount = r.PumpedFemSsr.DegenerateTetCount,
                        error = r.PumpedFemSsr.Error,
                        method = r.PumpedFemSsr.Method, note = "index: fixed yield-fraction rule, about 0.66x a limit-analysis reference on a vertical cut (docs/internal/design/GEOTECH_ORACLES.md); not a limit-state factor",
                        pumpedSsr = r.PumpedFemSsr.StrengthReductionFactor,
                        unpumpedSsr = r.UnpumpedFemSsr.StrengthReductionFactor,
                        r.PumpedFemSsr.YieldedTets, r.PumpedFemSsr.TotalTets, r.PumpedFemSsr.SolveMs
                    },
                    diagnostics = r.Diagnostics
                }, MetricsJson)
            };
        }

        void UpdateSlopeUi(SlopeStabilityReport r)
        {
            if (SlopeMetricsText == null) return;
            bool de = UiStrings.Current == UiLanguage.De;
            if (r == null) {
                SlopeMetricsText.Text = UiStrings.Get("SlopeEmptyText");
                return;
            }
            string status = r.PumpedLem.Geo3Utilization <= 1.0
                ? (de ? "GEO-3 OK (mu<=1)" : "GEO-3 OK (mu<=1)")
                : (de ? "GEO-3 ÜBERSCHRITTEN (mu>1)" : "GEO-3 EXCEEDED (mu>1)");
            var flags = new List<string>();
            if (!r.PumpedLem.BishopConverged || !r.PumpedLem.JanbuConverged) flags.Add("LEM non-converged");
            if (r.PumpedLem.FsClamped) flags.Add("Fs clamped");
            if (r.PumpedLem.ZeroDrivingForce) flags.Add("zero driving force");
            if (!r.PumpedFemSsr.Ok) flags.Add("FEM SSR failed");
            if (r.PumpedFemSsr.DegenerateTetCount > 0) flags.Add($"{r.PumpedFemSsr.DegenerateTetCount} degen tets");
            string flagLine = flags.Count > 0 ? "\nFlags: " + string.Join(" · ", flags) : "";
            string locLine = de
                ? $"Ort: ({r.CenterX:F0}, {r.CenterY:F0}) m · Neigung {r.LocalSlopeDeg:F1}° · Hauptschicht: {r.DominantLayerName}"
                : $"Spot: ({r.CenterX:F0}, {r.CenterY:F0}) m · Slope {r.LocalSlopeDeg:F1}° · Governing layer: {r.DominantLayerName}";
            string waterNote = !r.DarcyCoupled
                ? (de
                    ? $"\nPorenwasserdruck u={r.PumpedLem.MeanPorePressureKPa:F0} kPa (Ohne Darcy-3D-Lauf: konservativer Wasserspiegel ~2 m unter Böschung angenommen -> zuerst 'Darcy 3D lösen' für entwässerte Porenwasserdrücke)."
                    : $"\nPore pressure u={r.PumpedLem.MeanPorePressureKPa:F0} kPa (No Darcy 3D run yet: assumes conservative water table ~2 m below face -> run 'Solve Darcy 3D' for dewatered pore pressures).")
                : $"\nPore pressure u={r.PumpedLem.MeanPorePressureKPa:F0} kPa (Darcy 3D coupled).";
            SlopeMetricsText.Text =
                $"{r.Disclaimer}\n" +
                locLine + waterNote + "\n" +
                $"Pumped  ({r.Situation}): Bishop {r.PumpedLem.BishopFs:F2} · Janbu(f0) {r.PumpedLem.JanbuFs:F2} · Hovland {r.PumpedLem.HovlandFs:F2} | mu={r.PumpedLem.Geo3Utilization:F2} ({status})\n" +
                $"Unpumped           : Bishop {r.UnpumpedLem.BishopFs:F2} · Janbu(f0) {r.UnpumpedLem.JanbuFs:F2} | DeltaFs pumping = {r.DeltaFsFromPumping:+0.000;-0.000}\n" +
                $"3D FEM SSR (index, not a limit-state factor): Pumped F={r.PumpedFemSsr.StrengthReductionFactor:F2} vs Unpumped F={r.UnpumpedFemSsr.StrengthReductionFactor:F2} ({r.PumpedFemSsr.SolveMs:F0} ms, u={r.PumpedLem.MeanPorePressureKPa:F0} kPa)" + flagLine;
            SlopeMetricsText.BringIntoView();
        }

        async Task<McpToolResult> ExecuteSlopeMcpToolAsync(JsonObject args)
        {
            if (_store == null) return new McpToolResult { Text = "Terrain not loaded yet.", IsError = true };
            string sitStr = args["situation"]?.GetValue<string>() ?? "Transient_BS_T";
            if (!SlopeStability3D.TryParseDesignSituation(sitStr, out DesignSituation sit))
                return new McpToolResult {
                    Text = $"Invalid design situation '{sitStr}'. Allowed values: Permanent_BS_P (BS-P), Transient_BS_T (BS-T), Accidental_BS_A (BS-A).",
                    IsError = true
                };
            if (SlopeSituationCombo != null) SlopeSituationCombo.SelectedIndex = (int)sit;
            bool showSlip = args["showSlipSurface"]?.GetValue<bool>() ?? true;
            var r = await EvaluateSlopeAsync(sit, showSlip);
            if (r == null) return new McpToolResult { Text = "Slope evaluation failed.", IsError = true };
            return new McpToolResult {
                IsError = !r.PumpedFemSsr.Ok,
                Text = JsonSerializer.Serialize(new {
                    certified = r.Certified,
                    nonCertified = true,
                    synthetic = r.Synthetic,
                    disclaimer = r.Disclaimer,
                    janbuNote = "Simplified Janbu with the empirical correction factor f0 (Janbu 1973; d/L from the slip base chord).",
                    centerX = r.CenterX,
                    centerY = r.CenterY,
                    localSlopeDeg = r.LocalSlopeDeg,
                    dominantLayer = r.DominantLayerName,
                    darcyCoupled = r.DarcyCoupled,
                    situation = r.Situation.ToString(),
                    pumped = new {
                        r.PumpedLem.BishopFs, r.PumpedLem.JanbuFs, r.PumpedLem.HovlandFs,
                        r.PumpedLem.BishopConverged, r.PumpedLem.JanbuConverged,
                        r.PumpedLem.BishopIterations, r.PumpedLem.JanbuIterations,
                        r.PumpedLem.FsClamped, r.PumpedLem.ZeroDrivingForce,
                        r.PumpedLem.Geo3PartialFactor, r.PumpedLem.Geo3Utilization,
                        r.PumpedLem.ActiveColumns, r.PumpedLem.SlidingVolumeM3, r.PumpedLem.MeanPorePressureKPa
                    },
                    unpumped = new {
                        r.UnpumpedLem.BishopFs, r.UnpumpedLem.JanbuFs, r.UnpumpedLem.HovlandFs,
                        r.UnpumpedLem.BishopConverged, r.UnpumpedLem.JanbuConverged,
                        r.UnpumpedLem.FsClamped, r.UnpumpedLem.ZeroDrivingForce,
                        r.UnpumpedLem.Geo3Utilization, r.UnpumpedLem.MeanPorePressureKPa
                    },
                    deltaFsFromPumping = r.DeltaFsFromPumping,
                    femSsr = new {
                        ok = r.PumpedFemSsr.Ok,
                        factorizationFailed = r.PumpedFemSsr.FactorizationFailed,
                        degenerateTetCount = r.PumpedFemSsr.DegenerateTetCount,
                        error = r.PumpedFemSsr.Error,
                        method = r.PumpedFemSsr.Method, note = "index: fixed yield-fraction rule, about 0.66x a limit-analysis reference on a vertical cut (docs/internal/design/GEOTECH_ORACLES.md); not a limit-state factor",
                        pumpedSsr = r.PumpedFemSsr.StrengthReductionFactor,
                        unpumpedSsr = r.UnpumpedFemSsr.StrengthReductionFactor,
                        r.PumpedFemSsr.YieldedTets, r.PumpedFemSsr.TotalTets, r.PumpedFemSsr.SolveMs
                    },
                    diagnostics = r.Diagnostics
                }, MetricsJson)
            };
        }

        void EvaluateWaterLive(bool updateStatus)
        {
            if (_store == null) {
                if (updateStatus) Say("Load terrain before evaluating water.");
                return;
            }
            try {
                var w = EnsureWater();
                w.PumpEfficiency = Math.Clamp(ParseDoubleInvariant(WaterEffBox.Text, w.PumpEfficiency), 0.05, 1.0);
                w.HorizonDays = (int)Math.Clamp(Math.Round(ParseDoubleInvariant(WaterHorizonBox.Text, w.HorizonDays)), 1, 3650);
                w.Validate();
                var metrics = MineWater.EvaluateLive(_store, w, out var contour);
                _lastWaterMetrics = metrics;
                _waterContour = contour;
                SyncWaterUi();
                UpdateWaterMetricsDisplay(metrics);
                RefreshOverlay();
                if (updateStatus) {
                    bool hasDarcy = _lastDarcyResult != null;
                    string pitText = (hasDarcy || metrics.PitFootprintM2 > 0.0)
                        ? $"pit level {(hasDarcy ? _lastDarcyResult.PitWaterLevelZ : metrics.WaterLevelEndZ):F2} m NHN"
                        : "no pit detected";
                    Say($"Water evaluated ({pitText}), energy {metrics.TotalEnergyKWh:N0} kWh.");
                }
            } catch (Exception ex) {
                WaterMetricsText.Text = "Water calculation error: " + ex.Message;
                if (updateStatus) Say("Water calculation error: " + ex.Message);
            }
        }

        async Task<DarcyResult> SolveDarcyAsync(bool showWaterTable, bool showDrawdownMap)
        {
            _solvingDarcy = true;
            if (SolveDarcyBtn != null) SolveDarcyBtn.IsEnabled = false;
            try {
                var w = EnsureWater();
                w.PumpEfficiency = Math.Clamp(ParseDoubleInvariant(WaterEffBox.Text, w.PumpEfficiency), 0.05, 1.0);
                w.HorizonDays = (int)Math.Clamp(Math.Round(ParseDoubleInvariant(WaterHorizonBox.Text, w.HorizonDays)), 1, 3650);
                w.Validate();

                var store = CloneLiveStore();
                if (store == null) return null;
                double kSand = Math.Clamp(ParseDoubleInvariant(DarcyKSandBox?.Text, 5e-5), 1e-10, 1e-1);
                double kClay = Math.Clamp(ParseDoubleInvariant(DarcyKClayBox?.Text, 1e-7), 1e-12, 1e-2);
                double kCoal = Math.Clamp(ParseDoubleInvariant(DarcyKCoalBox?.Text, 5e-6), 1e-11, 1e-2);
                bool multiStorey = MultiStoreyDarcyCheck?.IsChecked != false;
                DarcyResult result;
                StratifiedDarcyResult stratRes = null;
                if (multiStorey) {
                    bool useFault = TransientFaultCheck?.IsChecked == true;
                    if (DarcyMetricsText != null) DarcyMetricsText.Text = "Solving layer-conforming multi-storey 3D Darcy flow (19,360 conformal tets)...";
                    var gauges = _nrwGauges;
                    stratRes = await Task.Run(() => NrwGroundwaterCalibration.SolveStratifiedDarcy(store, w, gauges, kSand, kClay, kCoal, useFault));
                    result = stratRes.Darcy;
                } else {
                    double regionalHead = NrwGroundwaterCalibration.ComputeRegionalHeadBaseline(store, _nrwGauges, w);
                    var opts = new DarcyOptions {
                        KSandMps = kSand, KClayMps = kClay, KCoalMps = kCoal,
                        FarFieldHeadZOverride = regionalHead
                    };
                    if (DarcyMetricsText != null) DarcyMetricsText.Text = $"Solving 3D steady Darcy flow (regional head {regionalHead:F1} m NHN)...";
                    result = await Task.Run(() => DarcyGroundwater.SolveDarcyForTerrain(store, w, opts));
                }
                using (AcquireSimExclusive()) {
                    _lastStratifiedDarcy = stratRes;
                    _lastDarcyResult = result;
                    _lastWaterMetrics = MineWater.EvaluateLive(_store, w, out var contour);
                    _waterContour = contour;
                }

                Viewport.SetWaterTable(result.WaterTableSurface);
                Viewport.SetDrawdownMap(result.DrawdownMapSurface);
                if (ShowWaterTableCheck != null) ShowWaterTableCheck.IsChecked = showWaterTable;
                if (ShowDrawdownMapCheck != null) ShowDrawdownMapCheck.IsChecked = showDrawdownMap;
                Viewport.ShowWaterTable = showWaterTable;
                Viewport.ShowDrawdownMap = showDrawdownMap;

                SyncWaterUi();
                UpdateWaterMetricsDisplay(_lastWaterMetrics);
                UpdateGaugeCalibrationSummary();
                RefreshOverlay();
                if (SectionCheck?.IsChecked == true) Section_Changed(null, null);
                Say($"Darcy 3D solved ({result.Mesh?.Tets.Count ?? 0} tets, {result.SeepageIterations} iter, far-field {result.FarFieldHeadZ:F1} m): pit water level {result.PitWaterLevelZ:F2} m NHN.");
                return result;
            } catch (Exception ex) {
                if (DarcyMetricsText != null) DarcyMetricsText.Text = "Darcy error: " + ex.Message;
                Say("Darcy error: " + ex.Message);
                return null;
            } finally {
                _solvingDarcy = false;
                if (SolveDarcyBtn != null) SolveDarcyBtn.IsEnabled = true;
            }
        }

        async Task<DarcyTransientResult> SolveTransientDarcyAsync(double totalDays, int timeSteps, bool showWaterTable, bool showDrawdownMap, bool? post2030ReboundOverride = null)
        {
            _solvingDarcy = true;
            if (SolveDarcyBtn != null) SolveDarcyBtn.IsEnabled = false;
            if (SolveTransientBtn != null) SolveTransientBtn.IsEnabled = false;
            try {
                var w = EnsureWater();
                w.PumpEfficiency = Math.Clamp(ParseDoubleInvariant(WaterEffBox.Text, w.PumpEfficiency), 0.05, 1.0);
                w.HorizonDays = (int)Math.Clamp(Math.Round(totalDays), 1, 3650);
                w.Validate();

                var store = CloneLiveStore();
                if (store == null) return null;
                double kSand = Math.Clamp(ParseDoubleInvariant(DarcyKSandBox?.Text, 5e-5), 1e-10, 1e-1);
                double kClay = Math.Clamp(ParseDoubleInvariant(DarcyKClayBox?.Text, 1e-7), 1e-12, 1e-2);
                double kCoal = Math.Clamp(ParseDoubleInvariant(DarcyKCoalBox?.Text, 5e-6), 1e-11, 1e-2);
                bool multiStorey = MultiStoreyDarcyCheck?.IsChecked != false;
                bool useFault = TransientFaultCheck?.IsChecked == true;
                bool post2030 = post2030ReboundOverride ?? (Post2030ReboundCheck?.IsChecked == true);
                DarcyTransientResult result;
                StratifiedDarcyResult stratRes = null;

                if (multiStorey) {
                    if (DarcyMetricsText != null) DarcyMetricsText.Text = post2030
                        ? $"Solving stratified post-2030 rebound ({w.HorizonDays} d, {Math.Clamp(timeSteps, 2, 60)} steps)..."
                        : $"Solving stratified multi-storey transient Darcy ({w.HorizonDays} d, {Math.Clamp(timeSteps, 2, 60)} steps)...";
                    var gauges = _nrwGauges;
                    var pair = await Task.Run(() => NrwGroundwaterCalibration.SolveStratifiedTransientDarcy(
                        store, w, gauges, kSand, kClay, kCoal, useFault,
                        totalDays: w.HorizonDays, timeSteps: Math.Clamp(timeSteps, 2, 60),
                        post2030Rebound: post2030));
                    result = pair.Transient;
                    stratRes = pair.Stratified;
                } else {
                    double regionalHead = NrwGroundwaterCalibration.ComputeRegionalHeadBaseline(store, _nrwGauges, w);
                    var opts = new DarcyTransientOptions {
                        KSandMps = kSand,
                        KClayMps = kClay,
                        KCoalMps = kCoal,
                        FarFieldHeadZOverride = regionalHead,
                        TotalDays = w.HorizonDays,
                        TimeSteps = Math.Clamp(timeSteps, 2, 60),
                        UseFaultBarrier = useFault,
                        UsePumpCurve = TransientPumpCurveCheck?.IsChecked == true
                    };
                    if (DarcyMetricsText != null) DarcyMetricsText.Text = $"Solving transient 3D Darcy flow (regional head {regionalHead:F1} m NHN)...";
                    result = await Task.Run(() => DarcyGroundwater.SolveTransientForTerrain(store, w, opts));
                }
                using (AcquireSimExclusive()) {
                    _lastTransientResult = result;
                    _lastStratifiedDarcy = stratRes;
                    // Keep _lastDarcyResult synced with the final transient state for downstream couplings & Water Panel pit level
                    _lastDarcyResult = stratRes?.Darcy != null && stratRes.Darcy.Ok
                        ? stratRes.Darcy
                        : new DarcyResult {
                            Mesh = result.Mesh,
                            HeadM = result.FinalHeadM,
                            DrawdownM = result.FinalDrawdownM,
                            PitWaterLevelZ = result.FinalPitWaterLevelZ,
                            MinPitFloorZ = result.MinPitFloorZ,
                            FarFieldHeadZ = result.FarFieldHeadZ,
                            MaxDrawdownM = result.MaxDrawdownM,
                            TotalSeepageM3PerDay = result.Steps.LastOrDefault()?.TotalSeepageM3PerDay ?? 0.0,
                            TotalWellSinkM3PerDay = result.TotalWellSinkM3PerDay,
                            SeepageIterations = result.Steps.Count,
                            ActiveSeepageCount = result.Steps.LastOrDefault()?.ActiveSeepageCount ?? 0,
                            Converged = result.Converged,
                            FactorizationFailed = result.FactorizationFailed,
                            DegenerateTetCount = result.DegenerateTetCount,
                            Ok = result.Ok,
                            Error = result.Error,
                            TetMs = result.TetMs,
                            SolveMs = result.SolveMs,
                            MinDihedralDeg = result.MinDihedralDeg,
                            MaxDihedralDeg = result.MaxDihedralDeg,
                            WaterTableSurface = result.WaterTableSurface,
                            DrawdownMapSurface = result.DrawdownMapSurface,
                            CustomHeadSampler3D = result.CustomHeadSampler3D
                        };
                    if (!result.Ok) {
                        _lastDarcyResult.Diagnostics.AddRange(result.Diagnostics);
                        UpdateWaterMetricsDisplay(_lastWaterMetrics);
                        Say($"Transient Darcy failed: {result.Error}");
                        return result;
                    }
                    _lastWaterMetrics = MineWater.EvaluateLive(_store, w, out var contour);
                    _waterContour = contour;
                }

                Viewport.SetWaterTable(result.WaterTableSurface);
                Viewport.SetDrawdownMap(result.DrawdownMapSurface);
                if (ShowWaterTableCheck != null) ShowWaterTableCheck.IsChecked = showWaterTable;
                if (ShowDrawdownMapCheck != null) ShowDrawdownMapCheck.IsChecked = showDrawdownMap;
                Viewport.ShowWaterTable = showWaterTable;
                Viewport.ShowDrawdownMap = showDrawdownMap;

                SyncWaterUi();
                UpdateWaterMetricsDisplay(_lastWaterMetrics);
                UpdateGaugeCalibrationSummary();
                RefreshOverlay();
                if (SectionCheck?.IsChecked == true) Section_Changed(null, null);
                Say($"Transient Darcy (NON-CERTIFIED / synthetic demo, {result.Steps.Count} steps, {result.TotalWellSinkM3PerDay:N0} m³/d sinks): end pit level {result.FinalPitWaterLevelZ:F2} m NHN.");
                return result;
            } catch (Exception ex) {
                if (DarcyMetricsText != null) DarcyMetricsText.Text = "Transient Darcy error: " + ex.Message;
                Say("Transient Darcy error: " + ex.Message);
                return null;
            } finally {
                _solvingDarcy = false;
                if (SolveDarcyBtn != null) SolveDarcyBtn.IsEnabled = true;
                if (SolveTransientBtn != null) SolveTransientBtn.IsEnabled = true;
            }
        }

        async Task<McpToolResult> ExecuteTransientDarcyMcpToolAsync(JsonObject args)
        {
            if (_store == null) return new McpToolResult { Text = "Terrain not loaded yet.", IsError = true };
            if (args["kSandMps"] != null && DarcyKSandBox != null) DarcyKSandBox.Text = args["kSandMps"].GetValue<double>().ToString("G4", CultureInfo.InvariantCulture);
            if (args["kClayMps"] != null && DarcyKClayBox != null) DarcyKClayBox.Text = args["kClayMps"].GetValue<double>().ToString("G4", CultureInfo.InvariantCulture);
            if (args["kCoalMps"] != null && DarcyKCoalBox != null) DarcyKCoalBox.Text = args["kCoalMps"].GetValue<double>().ToString("G4", CultureInfo.InvariantCulture);
            if (args["useFaultBarrier"] != null && TransientFaultCheck != null) TransientFaultCheck.IsChecked = args["useFaultBarrier"].GetValue<bool>();
            if (args["usePumpCurve"] != null && TransientPumpCurveCheck != null) TransientPumpCurveCheck.IsChecked = args["usePumpCurve"].GetValue<bool>();
            double totalDays = args["totalDays"]?.GetValue<double>() ?? ParseDoubleInvariant(WaterHorizonBox?.Text, 365.0);
            int timeSteps = args["timeSteps"]?.GetValue<int>() ?? 12;
            bool showWT = args["showWaterTable"]?.GetValue<bool>() ?? true;
            bool showDD = args["showDrawdownMap"]?.GetValue<bool>() ?? true;
            bool? post2030 = args["post2030Rebound"]?.GetValue<bool>();

            var r = await SolveTransientDarcyAsync(totalDays, timeSteps, showWT, showDD, post2030);
            if (r == null || !r.Ok) return new McpToolResult { Text = r?.Error ?? "Transient Darcy solver failed.", IsError = true };
            return new McpToolResult {
                Text = JsonSerializer.Serialize(new {
                    certified = r.Certified,
                    nonCertified = true,
                    synthetic = r.Synthetic,
                    disclaimer = r.Disclaimer,
                    syntheticFaultBarrier = TransientFaultCheck?.IsChecked == true,
                    converged = r.Converged,
                    factorizationFailed = r.FactorizationFailed,
                    degenerateTetCount = r.DegenerateTetCount,
                    tetCount = r.Mesh?.Tets.Count ?? 0,
                    finalPitWaterLevelZ = r.FinalPitWaterLevelZ,
                    minPitFloorZ = r.MinPitFloorZ,
                    farFieldHeadZ = r.FarFieldHeadZ,
                    maxDrawdownM = r.MaxDrawdownM,
                    totalWellSinkM3PerDay = r.TotalWellSinkM3PerDay,
                    tetMs = r.TetMs,
                    solveMs = r.SolveMs,
                    steps = r.Steps,
                    diagnostics = r.Diagnostics
                }, MetricsJson)
            };
        }

        async Task<McpToolResult> ExecuteDarcyMcpToolAsync(JsonObject args)
        {
            if (_store == null) return new McpToolResult { Text = "Terrain not loaded yet.", IsError = true };
            if (args["kSandMps"] != null && DarcyKSandBox != null) DarcyKSandBox.Text = args["kSandMps"].GetValue<double>().ToString("G4", CultureInfo.InvariantCulture);
            if (args["kClayMps"] != null && DarcyKClayBox != null) DarcyKClayBox.Text = args["kClayMps"].GetValue<double>().ToString("G4", CultureInfo.InvariantCulture);
            if (args["kCoalMps"] != null && DarcyKCoalBox != null) DarcyKCoalBox.Text = args["kCoalMps"].GetValue<double>().ToString("G4", CultureInfo.InvariantCulture);
            bool showWT = args["showWaterTable"]?.GetValue<bool>() ?? true;
            bool showDD = args["showDrawdownMap"]?.GetValue<bool>() ?? true;
            var r = await SolveDarcyAsync(showWT, showDD);
            if (r == null || !r.Ok) return new McpToolResult { Text = r?.Error ?? "Darcy solver failed.", IsError = true };
            return new McpToolResult {
                Text = JsonSerializer.Serialize(new {
                    certified = r.Certified,
                    nonCertified = true,
                    synthetic = r.Synthetic,
                    disclaimer = r.Disclaimer,
                    converged = r.Converged,
                    factorizationFailed = r.FactorizationFailed,
                    degenerateTetCount = r.DegenerateTetCount,
                    iterations = r.SeepageIterations,
                    tetCount = r.Mesh?.Tets.Count ?? 0,
                    vertexCount = r.Mesh?.Vertices.Count ?? 0,
                    activeSeepageNodes = r.ActiveSeepageCount,
                    pitWaterLevelZ = r.PitWaterLevelZ,
                    minPitFloorZ = r.MinPitFloorZ,
                    farFieldHeadZ = r.FarFieldHeadZ,
                    maxDrawdownM = r.MaxDrawdownM,
                    totalSeepageM3PerDay = r.TotalSeepageM3PerDay,
                    totalWellSinkM3PerDay = r.TotalWellSinkM3PerDay,
                    tetMs = r.TetMs,
                    solveMs = r.SolveMs,
                    minDihedralDeg = r.MinDihedralDeg,
                    maxDihedralDeg = r.MaxDihedralDeg,
                    diagnostics = r.Diagnostics
                }, MetricsJson)
            };
        }

        void UpdateWaterMetricsDisplay(WaterMetrics m)
        {
            if (WaterMetricsText == null || WaterPerWellText == null) return;
            if (m == null) {
                WaterMetricsText.Text = "No water calculation yet.";
                if (DarcyMetricsText != null) DarcyMetricsText.Text = "";
                WaterPerWellText.Text = "";
                return;
            }
            double totalPumped = m.WellPumpedM3 + m.SumpPumpedM3;
            double effPct = (_water?.PumpEfficiency ?? 0.65) * 100.0;
            bool hasDarcy = _lastDarcyResult != null;
            double pitLevelZ = hasDarcy ? _lastDarcyResult.PitWaterLevelZ : m.WaterLevelEndZ;
            double depthM = hasDarcy ? Math.Max(0.0, _lastDarcyResult.PitWaterLevelZ - _lastDarcyResult.MinPitFloorZ) : m.PeakDepthOnFloorM;
            double drawdownM = hasDarcy ? _lastDarcyResult.MaxDrawdownM : m.DrawdownAtPitM;
            string levelTag = hasDarcy ? "Darcy 3D" : "Theis fallback";
            string pitLine = (hasDarcy || m.PitFootprintM2 > 0.0)
                ? $"Pit water level ({levelTag}): {pitLevelZ:F2} m NHN (depth {depthM:F2} m)"
                : "Pit water level: n/a (no pit detected in terrain state)";

            WaterMetricsText.Text =
                "NON-CERTIFIED / synthetic demo water balance\n" +
                $"Total pumped: {totalPumped:N0} m³ (wells {m.WellPumpedM3:N0} · sump {m.SumpPumpedM3:N0})\n" +
                $"Energy: {m.TotalEnergyKWh:N0} kWh ({effPct:F0}% eff.)\n" +
                $"{pitLine}\n" +
                $"Max drawdown: {drawdownM:F2} m · Permit area: {m.PermitAreaKm2:F2} km²";

            if (DarcyMetricsText != null) {
                if (hasDarcy) {
                    var d = _lastDarcyResult;
                    string diag = d.Diagnostics.Count > 0 ? "\nNotes: " + string.Join(" | ", d.Diagnostics) : "";
                    string transNote = _lastTransientResult != null && _lastTransientResult.Steps.Count > 0
                        ? $"\nTransient (NON-CERTIFIED / synthetic): {_lastTransientResult.Steps.Count} steps (d{_lastTransientResult.Steps[0].Day:F0}={_lastTransientResult.Steps[0].MaxDrawdownM:F1}m -> d{_lastTransientResult.Steps[^1].Day:F0}={_lastTransientResult.Steps[^1].MaxDrawdownM:F1}m dd)"
                        : "";
                    string degen = d.DegenerateTetCount > 0 ? $" · {d.DegenerateTetCount} degenerate tets skipped" : "";
                    DarcyMetricsText.Text =
                        $"{d.Disclaimer}\n" +
                        $"Darcy 3D: {(d.Ok ? "converged" : (d.FactorizationFailed ? "FAILED (Cholesky)" : "stopped"))} ({d.SeepageIterations} iter, {d.ActiveSeepageCount} seepage nodes{degen})\n" +
                        $"Seepage: {d.TotalSeepageM3PerDay:N0} m³/d · Well sinks: {d.TotalWellSinkM3PerDay:N0} m³/d\n" +
                        $"Tet mesh: {d.Mesh?.Tets.Count ?? 0} tets ({d.TetMs:F0} ms) · Cholesky: {d.SolveMs:F0} ms" + transNote + diag;
                } else {
                    DarcyMetricsText.Text = "NON-CERTIFIED / synthetic demo — Click 'Solve Darcy 3D' to replace fixed pit level with 3D FEM solution.";
                }
            }

            if (m.PerWell != null && m.PerWell.Count > 0) {
                var lines = m.PerWell.Select(pw =>
                    $"{pw.Name,-6} Q={pw.EffectiveQM3PerH,5:F0} m³/h  V={pw.PumpedM3,10:N0} m³  H={pw.MeanHeadM,5:F1}m  E={pw.EnergyKWh,9:N0} kWh");
                WaterPerWellText.Text = string.Join("\n", lines);
            } else {
                WaterPerWellText.Text = "No active wells (place wells in Well mode or add via JSON/MCP).";
            }
            if (MainTabs != null && TabGeotech != null) MainTabs.SelectedItem = TabGeotech;
            WaterExpander?.BringIntoView();
        }
    }
}
