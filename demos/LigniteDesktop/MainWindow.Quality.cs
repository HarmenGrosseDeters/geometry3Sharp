using System;
using System.Globalization;
using System.Linq;
using System.Text;
using System.Text.Json;
using System.Text.Json.Nodes;
using System.Threading.Tasks;
using System.Windows;
using System.Windows.Controls;

namespace LigniteDesktop
{
    public partial class MainWindow
    {
        SeamTetBlockModel _qualityModel;
        bool _buildingQuality;

        QualityOverlayField CurrentQualityField() =>
            QualityFieldCombo == null ? QualityOverlayField.Lithology : (QualityOverlayField)Math.Clamp(QualityFieldCombo.SelectedIndex, 0, 4);

        async void BuildQualityModel_Click(object sender, RoutedEventArgs e)
        {
            if (_store == null) { Say("Load terrain first before building the tet block model."); return; }
            if (_buildingQuality) return;
            int seed = int.TryParse(QualitySeedBox.Text.Trim(), NumberStyles.Integer, CultureInfo.InvariantCulture, out int s) ? s : 42;
            int bh = int.TryParse(QualityBoreholesBox.Text.Trim(), NumberStyles.Integer, CultureInfo.InvariantCulture, out int b) ? Math.Clamp(b, 3, 100) : 16;
            await BuildQualityModelAsync(seed, bh, CurrentQualityField(), showSection: true);
        }

        async Task<SeamTetBlockModel> BuildQualityModelAsync(int seed, int boreholes, QualityOverlayField? field, bool showSection)
        {
            _buildingQuality = true;
            if (BuildQualityModelBtn != null) BuildQualityModelBtn.IsEnabled = false;
            try {
                if (QualitySummaryText != null) QualitySummaryText.Text = "Building constrained tet block model & exact boolean pit cut...";
                var store = _store;
                var model = await Task.Run(() => SeamBlockModelBuilder.BuildForTerrain(store, seed, boreholes));
                _qualityModel = model;
                if (field.HasValue && QualityFieldCombo != null)
                    QualityFieldCombo.SelectedIndex = (int)field.Value;
                if (showSection && SectionCheck != null)
                    SectionCheck.IsChecked = true;
                Section_Changed(null, null);
                UpdateQualityUi(model);
                QualityExpander?.BringIntoView();
                Say($"Tet block model ready: {model.RemainingTotalTonnes / 1e6:F1} Mt remaining in ground ({model.RemainingRecords.Count} tets).");
                return model;
            } catch (Exception ex) {
                if (QualitySummaryText != null) QualitySummaryText.Text = "Block model failed: " + ex.Message;
                Say("Tet block model failed: " + ex.Message);
                return null;
            } finally {
                _buildingQuality = false;
                if (BuildQualityModelBtn != null) BuildQualityModelBtn.IsEnabled = true;
            }
        }

        void QualityField_Changed(object sender, SelectionChangedEventArgs e)
        {
            if (!_init || _store == null) return;
            if (_qualityModel != null && CurrentQualityField() != QualityOverlayField.Lithology && SectionCheck != null && SectionCheck.IsChecked != true)
                SectionCheck.IsChecked = true;
            else
                Section_Changed(null, null);
        }

        void UpdateQualityUi(SeamTetBlockModel m)
        {
            if (QualitySummaryText == null) return;
            if (m == null) {
                QualitySummaryText.Text = "No tet block model built yet.";
                return;
            }
            var sb = new StringBuilder();
            sb.AppendLine($"Seed {m.Seed} · Boreholes {m.Boreholes.Count} · Density {m.DensityTPerM3.ToString("F2", CultureInfo.InvariantCulture)} t/m³");
            sb.AppendLine($"Whole seam: {(m.WholeTotalTonnes / 1e6).ToString("F2", CultureInfo.InvariantCulture)} Mt ({m.WholeRecords.Count} tets)");
            sb.AppendLine($"In ground : {(m.RemainingTotalTonnes / 1e6).ToString("F2", CultureInfo.InvariantCulture)} Mt ({m.RemainingRecords.Count} tets)");
            sb.AppendLine($"Removed   : {(m.MinedOutTonnes / 1e6).ToString("F2", CultureInfo.InvariantCulture)} Mt");
            sb.AppendLine("Class       Whole(Mt) Rem(Mt)   MJ/kg  Ash%");
            foreach (var c in m.ByClass) {
                string name = c.Class.ToString().PadRight(10).Substring(0, 10);
                sb.AppendLine($"{name} {(c.WholeTonnes / 1e6),9:F2} {(c.RemainingTonnes / 1e6),8:F2} {c.MeanCalorificMJPerKg,6:F1} {c.MeanAshPercent,5:F1}");
            }
            sb.AppendLine($"Timing: bool {m.BooleanMs:F0} ms · tet {m.TetMs:F0} ms · clean={m.BooleanClean}");
            sb.Append($"Quality: minDih {m.MinDihedralDeg:F1}° · maxDih {m.MaxDihedralDeg:F1}° · R/e {m.WorstRadiusEdge:F2}");
            if (m.Diagnostics.Count > 0)
                sb.AppendLine().Append("Notes: " + string.Join(" | ", m.Diagnostics));
            QualitySummaryText.Text = sb.ToString();
        }

        async Task<McpToolResult> ExecuteQualityMcpToolAsync(JsonObject args)
        {
            if (_store == null) return new McpToolResult { Text = "Terrain not loaded yet.", IsError = true };
            int seed = args["seed"]?.GetValue<int>() ?? 42;
            int bh = Math.Clamp(args["boreholes"]?.GetValue<int>() ?? 16, 3, 100);
            string fieldStr = args["field"]?.GetValue<string>() ?? "QualityClass";
            QualityOverlayField field = Enum.TryParse<QualityOverlayField>(fieldStr, true, out var parsed) ? parsed : QualityOverlayField.QualityClass;
            if (args["sectionAlongY"] != null && SectionAlongYCheck != null)
                SectionAlongYCheck.IsChecked = args["sectionAlongY"].GetValue<bool>();
            if (args["sectionPosPct"] != null && SectionSlider != null)
                SectionSlider.Value = Math.Clamp(args["sectionPosPct"].GetValue<double>(), 0.0, 100.0);
            bool showSection = args["showSection"]?.GetValue<bool>() ?? true;

            var m = await BuildQualityModelAsync(seed, bh, field, showSection);
            if (m == null) return new McpToolResult { Text = "Tet block model failed.", IsError = true };
            return new McpToolResult {
                Text = JsonSerializer.Serialize(new {
                    seed = m.Seed,
                    boreholes = m.Boreholes.Count,
                    wholeVolumeM3 = m.WholeTotalVolumeM3,
                    wholeTonnes = m.WholeTotalTonnes,
                    remainingVolumeM3 = m.RemainingTotalVolumeM3,
                    remainingTonnes = m.RemainingTotalTonnes,
                    minedOutTonnes = m.MinedOutTonnes,
                    wholeTetCount = m.WholeRecords.Count,
                    remainingTetCount = m.RemainingRecords.Count,
                    booleanMs = m.BooleanMs,
                    tetMs = m.TetMs,
                    booleanClean = m.BooleanClean,
                    minDihedralDeg = m.MinDihedralDeg,
                    maxDihedralDeg = m.MaxDihedralDeg,
                    worstRadiusEdge = m.WorstRadiusEdge,
                    byClass = m.ByClass.Select(c => new {
                        @class = c.Class.ToString(),
                        c.WholeVolumeM3, c.WholeTonnes, c.WholeTetCount,
                        c.RemainingVolumeM3, c.RemainingTonnes, c.RemainingTetCount,
                        c.MeanCalorificMJPerKg, c.MeanAshPercent, c.MeanSulphurPercent
                    }),
                    validityIssues = m.ValidityIssues,
                    diagnostics = m.Diagnostics
                }, MetricsJson)
            };
        }
    }
}
