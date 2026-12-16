using System;
using System.Collections.Generic;
using System.Globalization;
using System.Linq;
using System.Numerics;
using System.Text;
using System.Text.Json;
using System.Text.Json.Nodes;
using System.Threading.Tasks;
using System.Windows;

namespace LigniteDesktop
{
    public partial class MainWindow
    {
        CertifiedSlopeReport _lastCertSlope;
        readonly TerrainEditHistory _terrainEdits = new TerrainEditHistory(16);

        /// <summary> bakes a design into the live DEM, keeps the undo record and updates the viewport; the message says what changed </summary>
        string BakeDesign(CertifiedSlopeReport rep)
        {
            using (AcquireSimExclusive()) {
                var r = TerrainBake.Bake(_store, rep, rep.IsMixed ? "mixed platform" : (rep.IsCut ? "certified cut" : "certified fill"));
                if (r.Tiles.Count > 0) {
                    _terrainEdits.Push(r.Edit);
                    _simWorker?.DiscardPendingTileSlices();
                    Viewport.UpdateTileSlices(r.Tiles);
                    PublishImmediateSnapshot();
                }
                return r.Summary();
            }
        }

        void UndoTerrainEdit_Click(object sender, RoutedEventArgs e) => Say(UndoTerrainEdit());

        string UndoTerrainEdit()
        {
            using (AcquireSimExclusive()) {
                if (_store == null) return "Load terrain first.";
                if (_running || _auto.IsActive) return "Stop simulation before modifying terrain.";
                var tiles = _terrainEdits.UndoLast(_store, out string label);
                if (tiles == null) return "Nothing to undo.";
                _simWorker?.DiscardPendingTileSlices();
                Viewport.UpdateTileSlices(tiles);
                PublishImmediateSnapshot();
                return $"Undid {label}.";
            }
        }

        McpToolResult ExecuteUndoTerrainEditTool()
        {
            string msg = UndoTerrainEdit();
            return new McpToolResult { Text = JsonSerializer.Serialize(new { message = msg }, MetricsJson) };
        }

        async void DesignCertifiedSlope_Click(object sender, RoutedEventArgs e)
        {
            if (_store == null) { Say("Load terrain before running certified terrain design."); return; }
            int dirIdx = CertDirCombo?.SelectedIndex ?? 0;
            bool isCut = dirIdx == 0, auto = dirIdx == 2;
            var req = new CertifiedSlopeRequest {
                IsCut = isCut,
                Auto = auto,
                ToePolygon = ((isCut || (auto && _excZone.Count >= 3)) ? _excZone : _dumpZone).ToList(),
                FaceSlopeDeg = Math.Clamp(ParseDoubleInvariant(CertSlopeDegBox?.Text, 38.0), 10.0, 70.0),
                BenchHeightM = Math.Clamp(ParseDoubleInvariant(CertBenchHBox?.Text, 40.0), 0.0, 200.0),
                BermWidthM = Math.Clamp(ParseDoubleInvariant(CertBermWBox?.Text, 35.0), 0.0, 150.0),
                IncludeRamp = CertRampCheck?.IsChecked == true,
                RampGradePct = Math.Clamp(ParseDoubleInvariant(CertRampGradeBox?.Text, 8.0), 2.0, 20.0),
                SafetyDistanceM = Math.Clamp(ParseDoubleInvariant(CertSafetyDistBox?.Text, 25.0), 0.0, 250.0)
            };
            await DesignCertifiedSlopeAsync(req, applyToTerrain: false);
        }

        void ApplyCertifiedSlope_Click(object sender, RoutedEventArgs e)
        {
            if (_store == null || _lastCertSlope == null || _lastCertSlope.CompositeTin == null) {
                Say("Compute a certified terrain design first.");
                return;
            }
            if (_running || _auto.IsActive) { Say("Stop simulation before modifying terrain."); return; }
            Say(BakeDesign(_lastCertSlope));
        }

        void ClearCertifiedSlope_Click(object sender, RoutedEventArgs e)
        {
            using (AcquireSimExclusive()) {
                _lastCertSlope = null;
                Viewport.SetCertifiedSlope(null);
                Viewport.ShowCertifiedSlope = false;
                UpdateCertifiedTerrainUi(null);
                PublishImmediateSnapshot(includeOverlay: true);
            }
        }

        async Task<CertifiedSlopeReport> DesignCertifiedSlopeAsync(CertifiedSlopeRequest req, bool applyToTerrain)
        {
            if (CertDesignBtn != null) CertDesignBtn.IsEnabled = false;
            try {
                if (CertTerrainSummaryText != null) CertTerrainSummaryText.Text = "Running TerrainGridTin + TerrainSlopeDesign + TerrainCellVolumes + TerrainSafetyLines...";
                var store = CloneLiveStore();
                if (store == null) return null;
                string bakedMsg = null;
                var rep = await Task.Run(() => CertifiedTerrainDesigner.Design(store, req));
                using (AcquireSimExclusive()) {
                    _lastCertSlope = rep;
                    Viewport.SetCertifiedSlope(rep.SlopeMesh);
                    Viewport.ShowCertifiedSlope = rep.Ok;

                    if (applyToTerrain && rep.Ok && rep.CompositeTin != null && _store != null) {
                        bakedMsg = BakeDesign(rep);
                    }

                    UpdateCertifiedTerrainUi(rep);
                    PublishImmediateSnapshot(includeOverlay: true);
                }
                if (MainTabs != null && TabGeotech != null) MainTabs.SelectedItem = TabGeotech;
                CertTerrainExpander?.BringIntoView();
                Say(bakedMsg == null ? rep.Message : rep.Message + " " + bakedMsg);
                return rep;
            } catch (Exception ex) {
                if (CertTerrainSummaryText != null) CertTerrainSummaryText.Text = "Certified design error: " + ex.Message;
                Say("Certified design error: " + ex.Message);
                return null;
            } finally {
                if (CertDesignBtn != null) CertDesignBtn.IsEnabled = true;
            }
        }

        void UpdateCertifiedTerrainUi(CertifiedSlopeReport rep)
        {
            if (CertTerrainSummaryText == null) return;
            if (rep == null) {
                CertTerrainSummaryText.Text = UiStrings.Get("CertEmptyText");
                return;
            }
            var sb = new StringBuilder();
            sb.AppendLine($"Status: {rep.Status} ({rep.StatusKind}) · GeometryCertified={rep.Certified} (slope angle and tolerance only; not a stability proof) · LocalFrame={rep.LocalFrameUsed}");
            sb.AppendLine($"TIN: {rep.TinTriangles} tris (err<={rep.TinSurfaceErrorM:F2} m) · Shell: {rep.SlopeTriangles} tris");
            sb.AppendLine($"Geometry: {rep.BenchCount} bench(es), face {rep.FaceSlopeDeg:F1}°, inter-ramp {rep.InterRampAngleDeg:F1}°, min berm {rep.MinBermWidthM:F1} m, R1 ramp={rep.RampBuilt}");
            sb.AppendLine($"Volumes (3D bands): Cut {rep.CutVolumeM3:N0} m³ (Coal {rep.CoalCutTonnes:N0} t, OB {rep.OverburdenCutM3:N0} m³) · Fill {rep.FillVolumeM3:N0} m³");
            sb.Append($"Catch lines: {rep.CatchLineCount} · Safety lines ({(rep.SafetyLineCertified ? "certified" : "unverified")}): {rep.SafetyLineCount}");
            CertTerrainSummaryText.Text = sb.ToString();
        }

        async Task<McpToolResult> ExecuteDesignCertifiedSlopeMcpToolAsync(JsonObject args)
        {
            if (_store == null) return new McpToolResult { Text = "Terrain not loaded yet.", IsError = true };
            bool isCut = args["isCut"]?.GetValue<bool>() ?? true;
            bool auto = args["auto"]?.GetValue<bool>() ?? false;
            var poly = new List<Vector2>();
            if (args["toePolygon"] is JsonArray arr) {
                foreach (var item in arr) {
                    if (item is JsonArray pair && pair.Count >= 2)
                        poly.Add(new Vector2(pair[0].GetValue<float>(), pair[1].GetValue<float>()));
                    else if (item is JsonObject obj && obj["x"] != null && obj["y"] != null)
                        poly.Add(new Vector2(obj["x"].GetValue<float>(), obj["y"].GetValue<float>()));
                }
            }
            if (poly.Count < 3) poly = ((isCut || (auto && _excZone.Count >= 3)) ? _excZone : _dumpZone).ToList();

            var req = new CertifiedSlopeRequest {
                IsCut = isCut,
                Auto = auto,
                ToePolygon = poly,
                FaceSlopeDeg = Math.Clamp(args["faceSlopeDeg"]?.GetValue<double>() ?? ParseDoubleInvariant(CertSlopeDegBox?.Text, 38.0), 10.0, 70.0),
                ToeElevationZ = args["toeElevationZ"] != null ? args["toeElevationZ"].GetValue<double>() : double.NaN,
                ToeElevationOffsetM = args["toeElevationOffsetM"] != null ? args["toeElevationOffsetM"].GetValue<double>() : double.NaN,
                BenchHeightM = Math.Clamp(args["benchHeightM"]?.GetValue<double>() ?? ParseDoubleInvariant(CertBenchHBox?.Text, 40.0), 0.0, 200.0),
                BermWidthM = Math.Clamp(args["bermWidthM"]?.GetValue<double>() ?? ParseDoubleInvariant(CertBermWBox?.Text, 35.0), 0.0, 150.0),
                IncludeRamp = args["includeRamp"]?.GetValue<bool>() ?? (CertRampCheck?.IsChecked == true),
                RampGradePct = Math.Clamp(args["rampGradePct"]?.GetValue<double>() ?? ParseDoubleInvariant(CertRampGradeBox?.Text, 8.0), 2.0, 20.0),
                SafetyDistanceM = Math.Clamp(args["safetyDistanceM"]?.GetValue<double>() ?? ParseDoubleInvariant(CertSafetyDistBox?.Text, 25.0), 0.0, 250.0)
            };
            bool applyToTerrain = args["applyToTerrain"]?.GetValue<bool>() ?? false;

            if (CertDirCombo != null) CertDirCombo.SelectedIndex = auto ? 2 : (isCut ? 0 : 1);
            if (CertSlopeDegBox != null) CertSlopeDegBox.Text = req.FaceSlopeDeg.ToString("G4", CultureInfo.InvariantCulture);
            if (CertBenchHBox != null) CertBenchHBox.Text = req.BenchHeightM.ToString("G4", CultureInfo.InvariantCulture);
            if (CertBermWBox != null) CertBermWBox.Text = req.BermWidthM.ToString("G4", CultureInfo.InvariantCulture);
            if (CertRampCheck != null) CertRampCheck.IsChecked = req.IncludeRamp;
            if (CertRampGradeBox != null) CertRampGradeBox.Text = req.RampGradePct.ToString("G4", CultureInfo.InvariantCulture);
            if (CertSafetyDistBox != null) CertSafetyDistBox.Text = req.SafetyDistanceM.ToString("G4", CultureInfo.InvariantCulture);

            var r = await DesignCertifiedSlopeAsync(req, applyToTerrain);
            if (r == null) return new McpToolResult { Text = "Certified slope design failed.", IsError = true };
            return new McpToolResult {
                IsError = !r.Ok,
                Text = JsonSerializer.Serialize(new {
                    ok = r.Ok,
                    certified = r.Certified,
                    isComplete = r.IsComplete,
                    isCut = r.IsCut,
                    isMixed = r.IsMixed,
                    status = r.Status,
                    statusKind = r.StatusKind,
                    message = r.Message,
                    tinTriangles = r.TinTriangles,
                    tinSurfaceErrorM = r.TinSurfaceErrorM,
                    slopeTriangles = r.SlopeTriangles,
                    faceSlopeDeg = r.FaceSlopeDeg,
                    benchCount = r.BenchCount,
                    interRampAngleDeg = r.InterRampAngleDeg,
                    minBermWidthM = r.MinBermWidthM,
                    rampBuilt = r.RampBuilt,
                    cutVolumeM3 = r.CutVolumeM3,
                    fillVolumeM3 = r.FillVolumeM3,
                    slopeAreaM2 = r.SlopeAreaM2,
                    stratumCutM3 = r.StratumCutM3,
                    stratumFillM3 = r.StratumFillM3,
                    coalCutTonnes = r.CoalCutTonnes,
                    overburdenCutM3 = r.OverburdenCutM3,
                    strippingRatio = r.StrippingRatio,
                    catchLineCount = r.CatchLineCount,
                    safetyLineCount = r.SafetyLineCount,
                    safetyLineCertified = r.SafetyLineCertified,
                    coordinateRatio = r.CoordinateRatio,
                    localFrameUsed = r.LocalFrameUsed
                }, MetricsJson)
            };
        }

        McpToolResult ExecuteClearCertifiedSlopeTool()
        {
            ClearCertifiedSlope_Click(null, null);
            return new McpToolResult { Text = JsonSerializer.Serialize(new { cleared = true }, MetricsJson) };
        }
    }
}
