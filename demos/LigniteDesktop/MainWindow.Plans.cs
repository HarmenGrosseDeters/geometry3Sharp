using System;
using System.Collections.Generic;
using System.Linq;
using System.Numerics;
using System.Text.Json;
using System.Text.Json.Nodes;
using System.Threading.Tasks;
using System.Windows;
using System.Windows.Controls;
using G3Demos.Demos;

namespace LigniteDesktop
{
    // Saved plannings: the UI buttons and the MCP tools list_plans / save_plan / load_plan / evaluate_plan share this code.
    public partial class MainWindow
    {
        readonly MinePlanStore _plans = new MinePlanStore();
        // water layout of the loaded plan (wells, pumps, aquifer; edited through the plan JSON / MCP) and the last evaluated permit line, drawn as overlay
        PlanWater _water;
        List<float[]> _waterContour;

        void RefreshPlanList()
        {
            if (PlanListCombo == null) return;
            var names = _plans.List();
            PlanListCombo.ItemsSource = names;
            if (names.Count > 0 && PlanListCombo.SelectedIndex < 0) PlanListCombo.SelectedIndex = 0;
        }

        MinePlan CapturePlan(string name)
        {
            var o = ReadOptions();
            return new MinePlan {
                Name = name,
                Terrain = MinePlan.TerrainRefOf(_store),
                Mode = "auto",
                Excavators = (int)AutoExcCountSlider.Value,
                Spreaders = (int)AutoSpreaderCountSlider.Value,
                Options = PlanOptions.From(o),
                PathMarks = MinePlan.FromVectors(_marks),
                DumpMarks = MinePlan.FromVectors(_dumpMarks),
                ExcavationZone = MinePlan.FromVectors(_excZone),
                DumpZone = MinePlan.FromVectors(_dumpZone),
                Water = _water
            };
        }

        /// <summary> returns a warning if the plan was made on another terrain </summary>
        string ApplyPlan(MinePlan p)
        {
            var o = p.Options;
            int preset = Array.FindIndex(ExcavatorSpec.Presets, s => s.Name == o.ExcavatorPreset);
            ExcavatorCombo.SelectedIndex = preset < 0 ? 0 : preset;
            _spec = ExcavatorSpec.Presets[preset < 0 ? 0 : preset];
            MethodCombo.SelectedIndex = (int)o.Method;
            KindCombo.SelectedIndex = (int)o.Kind;
            SideCombo.SelectedIndex = o.FaceRight ? 0 : 1;
            OrderCombo.SelectedIndex = o.TopDown ? 1 : 0;
            SlicesSlider.Value = o.Slices; PendelCheck.IsChecked = o.Pendel; SweepSlider.Value = o.SweepTotalDeg; DepthSlider.Value = o.CutDepth;
            HighSlider.Value = o.HighWindow; DeepSlider.Value = o.DeepWindow; BatterSlider.Value = o.BatterDeg; TerraceSlider.Value = o.Terraces;
            BothCheck.IsChecked = o.BothDirections;
            AutoExcCountSlider.Value = p.Excavators; AutoSpreaderCountSlider.Value = p.Spreaders;
            _marks.Clear(); _marks.AddRange(MinePlan.ToVectors(p.PathMarks));
            _dumpMarks.Clear(); _dumpMarks.AddRange(MinePlan.ToVectors(p.DumpMarks));
            _excZone.Clear(); _excZone.AddRange(MinePlan.ToVectors(p.ExcavationZone));
            _dumpZone.Clear(); _dumpZone.AddRange(MinePlan.ToVectors(p.DumpZone));
            _water = p.Water; _waterContour = null;
            _lastDarcyResult = null; _lastWaterMetrics = null;
            Viewport.ShowWaterTable = false; Viewport.ShowDrawdownMap = false;
            _selectedWellIndex = (_water?.Wells.Count ?? 0) > 0 ? 0 : -1;
            _selectedPumpIndex = (_water?.Pumps.Count ?? 0) > 0 ? 0 : -1;
            SyncWaterUi();
            UpdateWaterMetricsDisplay(null);
            RebuildPlan();
            RefreshOverlay();
            if (_store == null || string.IsNullOrEmpty(p.Terrain.Id)) return "";
            return MinePlan.TerrainRefOf(_store).Id == p.Terrain.Id ? "" : "The plan was made on a different terrain (" + p.Terrain.Summary + "); points may lie outside the loaded area.";
        }

        void SavePlan_Click(object sender, RoutedEventArgs e)
        {
            try {
                string name = PlanNameBox.Text.Trim();
                _plans.Save(CapturePlan(name));
                RefreshPlanList();
                Say($"Plan '{name}' saved ({_plans.Folder}).");
            } catch (Exception ex) { Say("Saving failed: " + ex.Message); }
        }

        void LoadPlan_Click(object sender, RoutedEventArgs e)
        {
            try {
                string name = PlanListCombo.SelectedItem as string;
                if (name == null) { Say("No plan selected."); return; }
                var p = _plans.Load(name);
                string warn = ApplyPlan(p);
                PlanNameBox.Text = name;
                Say($"Plan '{name}' loaded." + (warn.Length > 0 ? " " + warn : ""));
            } catch (Exception ex) { Say("Loading failed: " + ex.Message); }
        }

        void ReloadPlans_Click(object sender, RoutedEventArgs e) => RefreshPlanList();

        static JsonSerializerOptions MetricsJson { get; } = new JsonSerializerOptions { WriteIndented = true, PropertyNamingPolicy = JsonNamingPolicy.CamelCase };

        async Task<McpToolResult> ExecutePlanToolAsync(string name, JsonObject args)
        {
            try {
                switch (name) {
                    case "list_plans":
                        return new McpToolResult { Text = JsonSerializer.Serialize(new { folder = _plans.Folder, plans = _plans.List() }) };

                    case "save_plan": {
                        string n = args["name"]?.GetValue<string>() ?? "";
                        MinePlan p = args["plan"] is JsonObject po ? MinePlan.FromJson(po.ToJsonString()) : CapturePlan(n);
                        p.Name = n;
                        _plans.Save(p);
                        RefreshPlanList();
                        return new McpToolResult { Text = $"saved {n}" };
                    }

                    case "load_plan": {
                        var p = _plans.Load(args["name"]?.GetValue<string>() ?? "");
                        string warn = (args["apply"]?.GetValue<bool>() ?? true) ? ApplyPlan(p) : "";
                        return new McpToolResult { Text = p.ToJson() + (warn.Length > 0 ? "\n// " + warn : "") };
                    }

                    case "clear_water_overlay":
                        _waterContour = null; _lastDarcyResult = null;
                        Viewport.ShowWaterTable = false; Viewport.ShowDrawdownMap = false;
                        RefreshOverlay(); UpdateWaterMetricsDisplay(null);
                        return new McpToolResult { Text = "cleared" };

                    case "evaluate_plan": {
                        if (_store == null) return new McpToolResult { Text = "Terrain not loaded yet.", IsError = true };
                        MinePlan p = args["plan"] is JsonObject po ? MinePlan.FromJson(po.ToJsonString()) : _plans.Load(args["name"]?.GetValue<string>() ?? "");
                        if (args["steps"] != null) p.Simulation.Steps = Math.Clamp(args["steps"].GetValue<int>(), 1, 43200);
                        var copy = _store.Clone();   // on the UI thread: the live terrain is not changed by the run
                        var m = await Task.Run(() => PlanEvaluator.EvaluateInPlace(copy, p));
                        if (p.Water != null && (args["showOverlay"]?.GetValue<bool>() ?? true)) {
                            _water = p.Water;
                            _waterContour = m.WaterContour;
                            SyncWaterUi();
                            UpdateWaterMetricsDisplay(m.Water);
                            RefreshOverlay();
                        }
                        return new McpToolResult { Text = JsonSerializer.Serialize(m, MetricsJson) };
                    }
                }
            } catch (Exception ex) when (ex is System.IO.InvalidDataException || ex is System.IO.FileNotFoundException || ex is InvalidOperationException || ex is ArgumentException || ex is FormatException) {
                return new McpToolResult { Text = ex.Message, IsError = true };
            }
            return new McpToolResult { Text = $"Unknown tool: {name}", IsError = true };
        }
    }
}
