using System;
using System.Globalization;
using System.Linq;
using System.Text;
using System.Text.Json;
using System.Text.Json.Nodes;
using System.Threading.Tasks;
using System.Windows;

namespace LigniteDesktop
{
    public partial class MainWindow
    {
        MineLifecycleReport _lastLifecycleReport;

        void EvaluateLifecycle_Click(object sender, RoutedEventArgs e)
        {
            if (_store == null) { Say("Load terrain before evaluating the mine lifecycle."); return; }
            var rep = MineLifecycleEvaluator.Evaluate(_store, EnsureWater(), _lastDarcyResult);
            _lastLifecycleReport = rep;
            UpdateLifecycleUi(rep);
            RefreshLifecycleOverlays();
            if (MainTabs != null && TabDeposit != null) MainTabs.SelectedItem = TabDeposit;
            LifecycleExpander?.BringIntoView();
            Say($"Lifecycle evaluated (NON-CERTIFIED / synthetic): {rep.TotalCoalTonnes / 1e6:F1} Mt coal (OB:Coal {rep.OverallStrippingRatio:F1}:1), toy subsidence peak {rep.PeakSubsidenceM:F2} m, synthetic lake eq. {rep.EquilibriumLakeZ:F1} m NHN.");
        }

        void LifecycleOverlay_Changed(object sender, RoutedEventArgs e) => RefreshLifecycleOverlays();

        void PitLakeYear_Changed(object sender, RoutedPropertyChangedEventArgs<double> e)
        {
            if (_init) {
                if (PitLakeYearLabelText != null)
                    PitLakeYearLabelText.Text = UiStrings.Format("PitLakeYearFmt", PitLakeYearSlider.Value);
                if (ShowPitLakeCheck?.IsChecked == true || ShowPitLakeBackfillCheck?.IsChecked == true) RefreshLifecycleOverlays();
            }
        }

        void RefreshLifecycleOverlays()
        {
            if (_store == null) {
                Viewport.ShowPitLake = false;
                Viewport.ShowPitLakeBackfill = false;
                Viewport.ShowSubsidenceMap = false;
                return;
            }
            bool showLake = ShowPitLakeCheck?.IsChecked == true;
            bool showBackfill = ShowPitLakeBackfillCheck?.IsChecked == true && showLake;
            bool showSub = ShowSubsidenceCheck?.IsChecked == true;
            if ((showLake || showSub) && _lastLifecycleReport == null) {
                _lastLifecycleReport = MineLifecycleEvaluator.Evaluate(_store, EnsureWater(), _lastDarcyResult);
                UpdateLifecycleUi(_lastLifecycleReport);
            }
            if (showLake && _lastLifecycleReport != null && _lastLifecycleReport.LakeSteps.Count > 0) {
                int yr = Math.Clamp((int)Math.Round(PitLakeYearSlider?.Value ?? 40.0), 0, _lastLifecycleReport.LakeSteps.Count);
                var step = yr == 0 ? null : _lastLifecycleReport.LakeSteps[Math.Min(yr - 1, _lastLifecycleReport.LakeSteps.Count - 1)];
                double levelZ = step?.LakeLevelZ ?? _lastLifecycleReport.PitFloorZ;
                double wedgeZ = step?.WedgeLevelZ ?? _lastLifecycleReport.PitFloorZ;
                double finalZ = _lastLifecycleReport.Lake?.FinalLevelZ ?? _lastLifecycleReport.EquilibriumLakeZ;
                if (PitLakeYearLabelText != null)
                    PitLakeYearLabelText.Text = string.Format(System.Globalization.CultureInfo.InvariantCulture,
                        UiStrings.Get("PitLakeYearDetailFmt"), yr, levelZ, wedgeZ, (step?.WedgeVolumePlacedM3 ?? 0.0) / 1e6);
                Viewport.SetPitLake(MineLifecycleEvaluator.BuildPitLakeSurface(_store, levelZ, gridN: 160));
                Viewport.ShowPitLake = true;
                if (showBackfill) {
                    Viewport.SetPitLakeBackfill(MineLifecycleEvaluator.BuildPitLakeBackfillSurface(
                        _store, _lastLifecycleReport.PitRimZ, finalZ, wedgeZ, levelZ, new ShoreDesign(), gridN: 160));
                    Viewport.ShowPitLakeBackfill = true;
                } else {
                    Viewport.ShowPitLakeBackfill = false;
                }
            } else {
                Viewport.ShowPitLake = false;
                Viewport.ShowPitLakeBackfill = false;
            }

            if (showSub) {
                Viewport.SetSubsidenceMap(MineLifecycleEvaluator.BuildSubsidenceSurface(_store, EnsureWater(), _lastDarcyResult));
                Viewport.ShowSubsidenceMap = true;
            } else {
                Viewport.ShowSubsidenceMap = false;
            }
        }

        McpToolResult ExecuteSetLifecycleOverlayTool(JsonObject args)
        {
            if (_store == null) return new McpToolResult { Text = "Terrain not loaded yet.", IsError = true };
            if (args["lakeYear"] != null && PitLakeYearSlider != null)
                PitLakeYearSlider.Value = Math.Clamp(args["lakeYear"].GetValue<int>(), 0, 80);
            if (args["showPitLake"] != null && ShowPitLakeCheck != null)
                ShowPitLakeCheck.IsChecked = args["showPitLake"].GetValue<bool>();
            if (args["showBackfill"] != null && ShowPitLakeBackfillCheck != null)
                ShowPitLakeBackfillCheck.IsChecked = args["showBackfill"].GetValue<bool>();
            if (args["showSubsidence"] != null && ShowSubsidenceCheck != null)
                ShowSubsidenceCheck.IsChecked = args["showSubsidence"].GetValue<bool>();
            RefreshLifecycleOverlays();
            int yr = (int)Math.Round(PitLakeYearSlider?.Value ?? 40.0);
            var step = (_lastLifecycleReport != null && _lastLifecycleReport.LakeSteps.Count > 0 && yr > 0)
                ? _lastLifecycleReport.LakeSteps[Math.Min(yr - 1, _lastLifecycleReport.LakeSteps.Count - 1)]
                : null;
            double lakeZ = step?.LakeLevelZ ?? (_lastLifecycleReport?.PitFloorZ ?? _store.ZRef);
            double wedgeZ = step?.WedgeLevelZ ?? (_lastLifecycleReport?.PitFloorZ ?? _store.ZRef);
            return new McpToolResult {
                Text = JsonSerializer.Serialize(new {
                    showPitLake = Viewport.ShowPitLake,
                    showPitLakeBackfill = Viewport.ShowPitLakeBackfill,
                    lakeYear = yr,
                    pitFloorZ = _lastLifecycleReport?.PitFloorZ ?? 0.0,
                    pitRimZ = _lastLifecycleReport?.PitRimZ ?? 0.0,
                    lakeLevelZ = lakeZ,
                    wedgeLevelZ = wedgeZ,
                    wedgeVolumePlacedM3 = step?.WedgeVolumePlacedM3 ?? 0.0,
                    showSubsidence = Viewport.ShowSubsidenceMap,
                    peakSubsidenceM = _lastLifecycleReport?.PeakSubsidenceM ?? 0.0
                }, MetricsJson)
            };
        }

        void UpdateLifecycleUi(MineLifecycleReport rep)
        {
            if (LifecycleSummaryText == null) return;
            if (rep == null) {
                LifecycleSummaryText.Text = "No mine lifecycle evaluation yet (NON-CERTIFIED / synthetic).";
                return;
            }
            var sb = new StringBuilder();
            sb.AppendLine(rep.Disclaimer);
            sb.AppendLine($"Sequencing (synthetic, {rep.Periods.Count} periods): {(rep.TotalCoalTonnes / 1e6):F1} Mt coal, {(rep.TotalOverburdenM3 / 1e6):F1} Mm³ OB (ratio {rep.OverallStrippingRatio:F1}:1)");
            sb.AppendLine($"Subsidence (toy linear model without reference): peak {rep.PeakSubsidenceM:F3} m · mean {rep.MeanSubsidenceM:F3} m");
            sb.AppendLine($"Pit lake (NON-CERTIFIED, {rep.LakeSteps.Count} yrs): {rep.PitFloorZ:F1} -> {rep.EquilibriumLakeZ:F1} m NHN ({rep.FinalLakeVolumeM3 / 1e6:F1} Mm³, 95% in yr {rep.YearsTo95PctFill})");
            if (rep.Lake != null) {
                var l = rep.Lake;
                sb.Append($"Shore: dump {l.WedgeVolumeM3 / 1e6:F0} Mm³ in {l.Dump.Count} yr of spreader work · filled in {(l.Filled ? l.FillYears.ToString() : ">" + l.FillYears)} yr · Fs filling {l.MinFsFilling:F2} / final {l.FsFinal:F2} / drawdown {l.FsDrawdown:F2}{(l.Violations.Count > 0 ? " · CHECK FAILED: " + string.Join("; ", l.Violations) : "")}");
            }
            LifecycleSummaryText.Text = sb.ToString();
        }

        McpToolResult ExecuteSetWaterWellTool(JsonObject args)
        {
            var w = EnsureWater();
            string action = (args["action"]?.GetValue<string>() ?? "add").Trim().ToLowerInvariant();
            int index = args["index"]?.GetValue<int>() ?? _selectedWellIndex;

            switch (action) {
                case "add": {
                    double x = args["x"]?.GetValue<double>() ?? (_store != null ? _store.WidthMetres * 0.5 : 500.0);
                    double y = args["y"]?.GetValue<double>() ?? (_store != null ? _store.HeightMetres * 0.5 : 500.0);
                    double depth = Math.Clamp(args["depthM"]?.GetValue<double>() ?? 150.0, 5.0, 1000.0);
                    double sTop = Math.Clamp(args["screenTopM"]?.GetValue<double>() ?? 45.0, 0.0, depth - 1.0);
                    double sBot = Math.Clamp(args["screenBottomM"]?.GetValue<double>() ?? Math.Min(depth, 140.0), sTop + 1.0, depth);
                    var well = new WaterWell {
                        Name = args["name"]?.GetValue<string>() ?? $"W{w.Wells.Count + 1}",
                        X = x, Y = y, DepthM = depth, ScreenTopM = sTop, ScreenBottomM = sBot,
                        QM3PerH = Math.Max(0.0, args["qM3PerH"]?.GetValue<double>() ?? 350.0),
                        StartDay = args["startDay"]?.GetValue<double>() ?? -365.0
                    };
                    w.Wells.Add(well);
                    w.Validate();
                    _selectedWellIndex = w.Wells.Count - 1;
                    break;
                }
                case "update":
                case "move": {
                    if (index < 0 || index >= w.Wells.Count)
                        return new McpToolResult { Text = $"Invalid well index {index}.", IsError = true };
                    var well = w.Wells[index];
                    if (args["name"] != null) well.Name = args["name"].GetValue<string>();
                    if (args["x"] != null) well.X = args["x"].GetValue<double>();
                    if (args["y"] != null) well.Y = args["y"].GetValue<double>();
                    if (args["depthM"] != null) well.DepthM = Math.Clamp(args["depthM"].GetValue<double>(), 5.0, 1000.0);
                    if (args["screenTopM"] != null) well.ScreenTopM = Math.Clamp(args["screenTopM"].GetValue<double>(), 0.0, well.DepthM - 1.0);
                    if (args["screenBottomM"] != null) well.ScreenBottomM = Math.Clamp(args["screenBottomM"].GetValue<double>(), well.ScreenTopM + 1.0, well.DepthM);
                    if (args["qM3PerH"] != null) well.QM3PerH = Math.Max(0.0, args["qM3PerH"].GetValue<double>());
                    if (args["startDay"] != null) well.StartDay = args["startDay"].GetValue<double>();
                    w.Validate();
                    _selectedWellIndex = index;
                    break;
                }
                case "delete": {
                    if (index < 0 || index >= w.Wells.Count)
                        return new McpToolResult { Text = $"Invalid well index {index}.", IsError = true };
                    w.Wells.RemoveAt(index);
                    foreach (var p in w.Pumps) {
                        if (p.WellIndex == index) p.WellIndex = -1;
                        else if (p.WellIndex > index) p.WellIndex--;
                    }
                    _selectedWellIndex = Math.Min(index, w.Wells.Count - 1);
                    break;
                }
                default:
                    return new McpToolResult { Text = $"Unknown well action: {action}", IsError = true };
            }
            SyncWaterUi();
            if (_store != null) EvaluateWaterLive(updateStatus: false);
            else RefreshOverlay();
            return new McpToolResult { Text = JsonSerializer.Serialize(new { wellCount = w.Wells.Count, wells = w.Wells }, MetricsJson) };
        }

        McpToolResult ExecuteSetWaterPumpTool(JsonObject args)
        {
            var w = EnsureWater();
            string action = (args["action"]?.GetValue<string>() ?? "add").Trim().ToLowerInvariant();
            int index = args["index"]?.GetValue<int>() ?? _selectedPumpIndex;

            switch (action) {
                case "add": {
                    int wellIdx = args["wellIndex"]?.GetValue<int>() ?? -1;
                    if (wellIdx < -1 || wellIdx >= w.Wells.Count)
                        return new McpToolResult { Text = $"wellIndex must be -1..{w.Wells.Count - 1}", IsError = true };
                    w.Pumps.Add(new WaterPump {
                        Name = args["name"]?.GetValue<string>() ?? $"P{w.Pumps.Count + 1}",
                        CapacityM3PerH = Math.Max(0.0, args["capacityM3PerH"]?.GetValue<double>() ?? 500.0),
                        Enabled = args["enabled"]?.GetValue<bool>() ?? true,
                        WellIndex = wellIdx
                    });
                    w.Validate();
                    _selectedPumpIndex = w.Pumps.Count - 1;
                    break;
                }
                case "update": {
                    if (index < 0 || index >= w.Pumps.Count)
                        return new McpToolResult { Text = $"Invalid pump index {index}.", IsError = true };
                    var p = w.Pumps[index];
                    if (args["name"] != null) p.Name = args["name"].GetValue<string>();
                    if (args["capacityM3PerH"] != null) p.CapacityM3PerH = Math.Max(0.0, args["capacityM3PerH"].GetValue<double>());
                    if (args["enabled"] != null) p.Enabled = args["enabled"].GetValue<bool>();
                    if (args["wellIndex"] != null) p.WellIndex = args["wellIndex"].GetValue<int>();
                    w.Validate();
                    _selectedPumpIndex = index;
                    break;
                }
                case "delete": {
                    if (index < 0 || index >= w.Pumps.Count)
                        return new McpToolResult { Text = $"Invalid pump index {index}.", IsError = true };
                    w.Pumps.RemoveAt(index);
                    _selectedPumpIndex = Math.Min(index, w.Pumps.Count - 1);
                    break;
                }
                default:
                    return new McpToolResult { Text = $"Unknown pump action: {action}", IsError = true };
            }
            SyncWaterUi();
            if (_store != null) EvaluateWaterLive(updateStatus: false);
            return new McpToolResult { Text = JsonSerializer.Serialize(new { pumpCount = w.Pumps.Count, pumps = w.Pumps }, MetricsJson) };
        }

        McpToolResult ExecuteSetSectionOverlayTool(JsonObject args)
        {
            if (_store == null) return new McpToolResult { Text = "Terrain not loaded yet.", IsError = true };
            if (args["field"] != null && Enum.TryParse<QualityOverlayField>(args["field"].GetValue<string>(), true, out var fld) && QualityFieldCombo != null)
                QualityFieldCombo.SelectedIndex = (int)fld;
            if (args["alongY"] != null && SectionAlongYCheck != null)
                SectionAlongYCheck.IsChecked = args["alongY"].GetValue<bool>();
            if (args["posPct"] != null && SectionSlider != null)
                SectionSlider.Value = Math.Clamp(args["posPct"].GetValue<double>(), 0.0, 100.0);
            bool show = args["show"]?.GetValue<bool>() ?? true;
            if (SectionCheck != null) SectionCheck.IsChecked = show;
            Section_Changed(null, null);
            return new McpToolResult {
                Text = JsonSerializer.Serialize(new {
                    show = SectionCheck?.IsChecked == true,
                    field = CurrentQualityField().ToString(),
                    alongY = SectionAlongYCheck?.IsChecked == true,
                    posPct = SectionSlider?.Value ?? 50.0,
                    hasQualityModel = _qualityModel != null,
                    hasDarcyPhreaticRibbon = _lastDarcyResult != null,
                    nonCertified = true,
                    synthetic = true,
                    phreaticRibbonNote = "Cyan Darcy phreatic ribbon on section view is a NON-CERTIFIED / synthetic demo estimate only."
                })
            };
        }

        McpToolResult ExecuteEvaluateLifecycleTool(JsonObject args)
        {
            if (_store == null) return new McpToolResult { Text = "Terrain not loaded yet.", IsError = true };
            var opts = new MineLifecycleOptions {
                Periods = Math.Clamp(args["periods"]?.GetValue<int>() ?? 10, 1, 60),
                PeriodDays = Math.Clamp(args["periodDays"]?.GetValue<int>() ?? 180, 1, 3650),
                LakeRecoveryYears = Math.Clamp(args["lakeRecoveryYears"]?.GetValue<int>() ?? new MineLifecycleOptions().LakeRecoveryYears, 1, 200),
                RiverFeedM3PerYear = Math.Max(0.0, args["riverFeedM3PerYear"]?.GetValue<double>() ?? new MineLifecycleOptions().RiverFeedM3PerYear),
                SkeletalStorageCoeff = Math.Max(0.0, args["skeletalStorageCoeff"]?.GetValue<double>() ?? 1.5e-3)
            };
            var rep = MineLifecycleEvaluator.Evaluate(_store, EnsureWater(), _lastDarcyResult, opts);
            _lastLifecycleReport = rep;
            UpdateLifecycleUi(rep);
            RefreshLifecycleOverlays();
            if (MainTabs != null && TabDeposit != null) MainTabs.SelectedItem = TabDeposit;
            LifecycleExpander?.BringIntoView();
            return new McpToolResult { Text = JsonSerializer.Serialize(rep, MetricsJson) };
        }

        async void EvaluateCoupledSchedule_Click(object sender, RoutedEventArgs e)
        {
            if (_store == null) { Say("Load terrain before evaluating coupled schedule."); return; }
            if (EvaluateCoupledScheduleBtn != null) EvaluateCoupledScheduleBtn.IsEnabled = false;
            try {
                if (LifecycleSummaryText != null) LifecycleSummaryText.Text = "Evaluating coupled hydro-geomechanical schedule (Darcy + Bishop + Subsidence)...";
                var copy = CloneLiveStore();
                var water = EnsureWater();
                var sit = (DesignSituation)Math.Clamp(SlopeSituationCombo?.SelectedIndex ?? 1, 0, 2);
                var rep = await Task.Run(() => MineLifecycleEvaluator.EvaluateCoupledSchedule(copy, water, periods: 4, periodDays: 90.0, sit));
                UpdateCoupledScheduleUi(rep);
                if (MainTabs != null && TabDeposit != null) MainTabs.SelectedItem = TabDeposit;
            LifecycleExpander?.BringIntoView();
                Say($"Coupled schedule (NON-CERTIFIED / synthetic): {rep.Note}");
            } catch (Exception ex) {
                if (LifecycleSummaryText != null) LifecycleSummaryText.Text = "Coupled schedule error: " + ex.Message;
                Say("Coupled schedule error: " + ex.Message);
            } finally {
                if (EvaluateCoupledScheduleBtn != null) EvaluateCoupledScheduleBtn.IsEnabled = true;
            }
        }

        void UpdateCoupledScheduleUi(CoupledScheduleReport rep)
        {
            if (LifecycleSummaryText == null) return;
            if (rep == null || !rep.Ok) {
                LifecycleSummaryText.Text = rep?.Note ?? "Coupled schedule evaluation failed.";
                return;
            }
            var sb = new StringBuilder();
            sb.AppendLine(rep.Disclaimer);
            sb.AppendLine($"Critical P{rep.CriticalPeriodIndex} ({rep.Situation}): min Bishop Fs={rep.MinPumpedBishopFs:F2}, max mu={rep.MaxGeo3Utilization:F2}, max sub={rep.MaxSubsidenceM:F3} m");
            foreach (var p in rep.Periods)
                sb.AppendLine($"  P{p.PeriodIndex} (d{p.EndDay:F0}, cut {p.CutDepthM:F0}m): wells={p.ActiveWells}, pitZ={p.PitWaterLevelZ:F1}m, Fs={p.PumpedBishopFs:F2} (unp {p.UnpumpedBishopFs:F2}), mu={p.Geo3Utilization:F2}");
            LifecycleSummaryText.Text = sb.ToString().TrimEnd();
        }

        async Task<McpToolResult> ExecuteEvaluateCoupledScheduleMcpToolAsync(JsonObject args)
        {
            if (_store == null) return new McpToolResult { Text = "Terrain not loaded yet.", IsError = true };
            int periods = Math.Clamp(args["periods"]?.GetValue<int>() ?? 4, 1, 12);
            double periodDays = Math.Clamp(args["periodDays"]?.GetValue<double>() ?? 90.0, 1.0, 730.0);
            string sitStr = args["situation"]?.GetValue<string>() ?? "Transient_BS_T";
            if (!SlopeStability3D.TryParseDesignSituation(sitStr, out DesignSituation sit))
                return new McpToolResult {
                    Text = $"Invalid design situation '{sitStr}'. Allowed values: Permanent_BS_P (BS-P), Transient_BS_T (BS-T), Accidental_BS_A (BS-A).",
                    IsError = true
                };
            var copy = CloneLiveStore();
            var water = EnsureWater();
            var rep = await Task.Run(() => MineLifecycleEvaluator.EvaluateCoupledSchedule(copy, water, periods, periodDays, sit));
            UpdateCoupledScheduleUi(rep);
            if (MainTabs != null && TabDeposit != null) MainTabs.SelectedItem = TabDeposit;
            LifecycleExpander?.BringIntoView();
            return new McpToolResult { Text = JsonSerializer.Serialize(rep, MetricsJson), IsError = !rep.Ok };
        }
    }
}
