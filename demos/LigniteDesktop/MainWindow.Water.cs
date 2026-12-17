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
                        method = r.PumpedFemSsr.Method, note = "index: fixed yield-fraction rule, about 0.66x a limit-analysis reference on a vertical cut (docs/design/GEOTECH_ORACLES.md); not a limit-state factor",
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
                        method = r.PumpedFemSsr.Method, note = "index: fixed yield-fraction rule, about 0.66x a limit-analysis reference on a vertical cut (docs/design/GEOTECH_ORACLES.md); not a limit-state factor",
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

                var opts = new DarcyOptions {
                    KSandMps = Math.Clamp(ParseDoubleInvariant(DarcyKSandBox?.Text, 2e-4), 1e-10, 1e-1),
                    KClayMps = Math.Clamp(ParseDoubleInvariant(DarcyKClayBox?.Text, 1e-7), 1e-12, 1e-2),
                    KCoalMps = Math.Clamp(ParseDoubleInvariant(DarcyKCoalBox?.Text, 5e-6), 1e-11, 1e-2)
                };
                if (DarcyMetricsText != null) DarcyMetricsText.Text = "Solving 3D steady Darcy flow on tet mesh...";
                var store = CloneLiveStore();
                if (store == null) return null;
                var result = await Task.Run(() => DarcyGroundwater.SolveDarcyForTerrain(store, w, opts));
                using (AcquireSimExclusive()) {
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
                RefreshOverlay();
                if (SectionCheck?.IsChecked == true) Section_Changed(null, null);
                Say($"Darcy 3D solved ({result.Mesh?.Tets.Count ?? 0} tets, {result.SeepageIterations} iter): pit water level {result.PitWaterLevelZ:F2} m NHN.");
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

        async Task<DarcyTransientResult> SolveTransientDarcyAsync(double totalDays, int timeSteps, bool showWaterTable, bool showDrawdownMap)
        {
            _solvingDarcy = true;
            if (SolveDarcyBtn != null) SolveDarcyBtn.IsEnabled = false;
            if (SolveTransientBtn != null) SolveTransientBtn.IsEnabled = false;
            try {
                var w = EnsureWater();
                w.PumpEfficiency = Math.Clamp(ParseDoubleInvariant(WaterEffBox.Text, w.PumpEfficiency), 0.05, 1.0);
                w.HorizonDays = (int)Math.Clamp(Math.Round(totalDays), 1, 3650);
                w.Validate();

                var opts = new DarcyTransientOptions {
                    KSandMps = Math.Clamp(ParseDoubleInvariant(DarcyKSandBox?.Text, 2e-4), 1e-10, 1e-1),
                    KClayMps = Math.Clamp(ParseDoubleInvariant(DarcyKClayBox?.Text, 1e-7), 1e-12, 1e-2),
                    KCoalMps = Math.Clamp(ParseDoubleInvariant(DarcyKCoalBox?.Text, 5e-6), 1e-11, 1e-2),
                    TotalDays = w.HorizonDays,
                    TimeSteps = Math.Clamp(timeSteps, 2, 60),
                    UseFaultBarrier = TransientFaultCheck?.IsChecked == true,
                    UsePumpCurve = TransientPumpCurveCheck?.IsChecked == true
                };
                if (DarcyMetricsText != null) DarcyMetricsText.Text = "Solving transient 3D Darcy flow (backward Euler + SparseCholesky)...";
                var store = CloneLiveStore();
                if (store == null) return null;
                var result = await Task.Run(() => DarcyGroundwater.SolveTransientForTerrain(store, w, opts));
                _lastTransientResult = result;
                // Keep _lastDarcyResult synced with the final transient state for downstream couplings & Water Panel pit level
                _lastDarcyResult = new DarcyResult {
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
                    DrawdownMapSurface = result.DrawdownMapSurface
                };
                if (!result.Ok) {
                    _lastDarcyResult.Diagnostics.AddRange(result.Diagnostics);
                    UpdateWaterMetricsDisplay(_lastWaterMetrics);
                    Say($"Transient Darcy failed: {result.Error}");
                    return result;
                }
                _lastWaterMetrics = MineWater.EvaluateLive(_store, w, out var contour);
                _waterContour = contour;

                Viewport.SetWaterTable(result.WaterTableSurface);
                Viewport.SetDrawdownMap(result.DrawdownMapSurface);
                if (ShowWaterTableCheck != null) ShowWaterTableCheck.IsChecked = showWaterTable;
                if (ShowDrawdownMapCheck != null) ShowDrawdownMapCheck.IsChecked = showDrawdownMap;
                Viewport.ShowWaterTable = showWaterTable;
                Viewport.ShowDrawdownMap = showDrawdownMap;

                SyncWaterUi();
                UpdateWaterMetricsDisplay(_lastWaterMetrics);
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

            var r = await SolveTransientDarcyAsync(totalDays, timeSteps, showWT, showDD);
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
