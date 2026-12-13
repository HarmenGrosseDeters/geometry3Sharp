using System;
using System.Collections.Generic;
using System.Globalization;
using System.Linq;
using System.Numerics;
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

            int num = w.Wells.Count + 1;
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
            var well = _water.Wells[_selectedWellIndex];
            double depth = Math.Clamp(ParseDoubleInvariant(WellDepthBox.Text, well.DepthM), 5.0, 1000.0);
            double top = Math.Clamp(ParseDoubleInvariant(WellScreenTopBox.Text, well.ScreenTopM), 0.0, depth - 1.0);
            double bot = Math.Clamp(ParseDoubleInvariant(WellScreenBotBox.Text, well.ScreenBottomM), top + 1.0, depth);
            well.DepthM = depth;
            well.ScreenTopM = top;
            well.ScreenBottomM = bot;
            well.QM3PerH = Math.Clamp(ParseDoubleInvariant(WellRateBox.Text, well.QM3PerH), 0.0, 20000.0);
            well.StartDay = Math.Clamp(ParseDoubleInvariant(WellStartDayBox.Text, well.StartDay), -36500.0, 36500.0);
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
            _water.Wells.RemoveAt(removed);
            foreach (var p in _water.Pumps) {
                if (p.WellIndex == removed) p.WellIndex = -1;
                else if (p.WellIndex > removed) p.WellIndex--;
            }
            _selectedWellIndex = Math.Min(removed, _water.Wells.Count - 1);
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
            int num = w.Pumps.Count + 1;
            w.Pumps.Add(new WaterPump {
                Name = $"P{num}",
                CapacityM3PerH = cap,
                Enabled = on,
                WellIndex = wellIdx
            });
            _selectedPumpIndex = w.Pumps.Count - 1;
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
            var pump = _water.Pumps[_selectedPumpIndex];
            pump.CapacityM3PerH = Math.Clamp(ParseDoubleInvariant(PumpCapBox.Text, pump.CapacityM3PerH), 0.0, 20000.0);
            pump.Enabled = PumpEnabledCheck.IsChecked == true;
            int rawWellIdx = PumpAssignCombo.SelectedIndex > 0 ? PumpAssignCombo.SelectedIndex - 1 : -1;
            pump.WellIndex = Math.Clamp(rawWellIdx, -1, _water.Wells.Count - 1);
            SyncWaterUi();
            if (_waterContour != null) EvaluateWaterLive(updateStatus: false);
            Say($"Updated pump {_selectedPumpIndex + 1}.");
        }

        void DeletePump_Click(object sender, RoutedEventArgs e)
        {
            if (_running || _loading) return;
            if (_water == null || _selectedPumpIndex < 0 || _selectedPumpIndex >= _water.Pumps.Count) return;
            int removed = _selectedPumpIndex;
            _water.Pumps.RemoveAt(removed);
            _selectedPumpIndex = Math.Min(removed, _water.Pumps.Count - 1);
            SyncWaterUi();
            if (_waterContour != null) EvaluateWaterLive(updateStatus: false);
            Say($"Deleted pump {removed + 1}.");
        }

        void EvaluateWater_Click(object sender, RoutedEventArgs e) => EvaluateWaterLive(updateStatus: true);

        void ClearWater_Click(object sender, RoutedEventArgs e)
        {
            _waterContour = null;
            RefreshOverlay();
            WaterMetricsText.Text = "Water overlay cleared (wells & pumps kept).";
            WaterPerWellText.Text = "";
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
                _waterContour = contour;
                SyncWaterUi();
                UpdateWaterMetricsDisplay(metrics);
                RefreshOverlay();
                if (updateStatus) {
                    string pitText = metrics.PitFootprintM2 > 0.0 ? $"pit level {metrics.WaterLevelEndZ:F2} m NHN" : "no pit detected";
                    Say($"Water evaluated ({pitText}), energy {metrics.TotalEnergyKWh:N0} kWh.");
                }
            } catch (Exception ex) {
                WaterMetricsText.Text = "Water calculation error: " + ex.Message;
                if (updateStatus) Say("Water calculation error: " + ex.Message);
            }
        }

        void UpdateWaterMetricsDisplay(WaterMetrics m)
        {
            if (WaterMetricsText == null || WaterPerWellText == null) return;
            if (m == null) {
                WaterMetricsText.Text = "No water calculation yet.";
                WaterPerWellText.Text = "";
                return;
            }
            double totalPumped = m.WellPumpedM3 + m.SumpPumpedM3;
            double effPct = (_water?.PumpEfficiency ?? 0.65) * 100.0;
            string pitLine = m.PitFootprintM2 > 0.0
                ? $"Pit water level: {m.WaterLevelEndZ:F2} m NHN (depth {m.PeakDepthOnFloorM:F2} m)"
                : "Pit water level: n/a (no pit detected in terrain state)";
            WaterMetricsText.Text =
                $"Total pumped: {totalPumped:N0} m³ (wells {m.WellPumpedM3:N0} · sump {m.SumpPumpedM3:N0})\n" +
                $"Energy: {m.TotalEnergyKWh:N0} kWh ({effPct:F0}% eff.)\n" +
                $"{pitLine}\n" +
                $"Drawdown at pit: {m.DrawdownAtPitM:F2} m · Permit area: {m.PermitAreaKm2:F2} km²";

            if (m.PerWell != null && m.PerWell.Count > 0) {
                var lines = m.PerWell.Select(pw =>
                    $"{pw.Name,-6} Q={pw.EffectiveQM3PerH,5:F0} m³/h  V={pw.PumpedM3,10:N0} m³  H={pw.MeanHeadM,5:F1}m  E={pw.EnergyKWh,9:N0} kWh");
                WaterPerWellText.Text = string.Join("\n", lines);
            } else {
                WaterPerWellText.Text = "No active wells (place wells in Well mode or add via JSON/MCP).";
            }
            WaterExpander?.BringIntoView();
        }
    }
}
