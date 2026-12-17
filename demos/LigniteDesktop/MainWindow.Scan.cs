using System;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using System.Linq;
using System.Text.Json;
using System.Text.Json.Nodes;
using System.Threading.Tasks;
using System.Windows;

namespace LigniteDesktop
{
    /// <summary>
    /// Point cloud to surface (issue 2959, docs/design/LIGNITE_POINT_CLOUD_SURFACE.md): a drone scan of the current ground is simulated in real UTM coordinates, or a thinned NRW
    /// laser scan is read, and the surface paths (alpha wrap solid, dual contouring, greedy TIN, grid TIN) are run on it and compared with an independent volume; button and MCP tool <c>scan_surface</c>.
    /// </summary>
    public partial class MainWindow
    {
        bool _scanRunning;
        /// <summary> set by Stop and stop_simulation: the scan to surface stops between and inside its paths </summary>
        volatile bool _scanCancel;

        /// <summary> the run on a copy of the ground (the simulation keeps running): window size and cell as given, centred on the map centre unless a centre is given </summary>
        async Task<ScanSurvey.Report> RunScanAsync(double? centreX, double? centreY, double size, double cell, double noiseM, int seed, string file, double[] utmWindow, string[] paths)
        {
            DgmTileStore snapshot;
            using (AcquireSimExclusive()) snapshot = _store?.Clone();
            if (snapshot == null) return null;
            _scanCancel = false;
            Func<bool> cancel = () => _scanCancel;
            return await Task.Run(() => {
                if (file != null) {
                    var pts = ScanVolume.ReadXyzF64(file);
                    return ScanSurvey.Run(null, 0, 0, utmWindow[0], utmWindow[1], utmWindow[2], utmWindow[3], 0, 0, pts, paths, cancel);
                }
                double cx = centreX ?? snapshot.WidthMetres / 2, cy = centreY ?? snapshot.HeightMetres / 2;
                double x0 = Math.Round((cx - size / 2) / cell) * cell, y0 = Math.Round((cy - size / 2) / cell) * cell;
                return ScanSurvey.Run((x, y) => snapshot.SampleHeight(x, y), snapshot.OriginEasting, snapshot.OriginNorthing, x0, y0, size, cell, noiseM, seed, null, paths, cancel);
            });
        }

        static object ScanReportJson(ScanSurvey.Report rep) => new {
            source = rep.Source, windowEasting = rep.EastingOfWindow, windowNorthing = rep.NorthingOfWindow, sizeM = rep.SizeM, cellM = rep.CellM, points = rep.Points,
            cancelled = rep.Cancelled,
            referenceKind = rep.ReferenceIsGrid ? "grid of the scan points themselves (a file has no independent ground): volumeVsReference is a consistency check of the paths, NOT a validation against the ground" : "the ground function on a 1 m lattice (independent of the scan points)",
            datumZ = rep.DatumZ, referenceVolumeM3 = rep.ReferenceVolumeM3, gridVolumeM3 = rep.GridVolumeM3, gapAreaM2 = rep.GapAreaM2,
            note = "NON-CERTIFIED demo measurement. Volumes are above the datum plane. The wrap volume is of a solid with a datum base and walls; the TIN rows are height fields scaled to the window area. rawP99M is the 99th percentile vertical distance from the points.",
            rows = rep.Rows.Select(r => new { path = r.Path, status = r.Status, triangles = r.Triangles, seconds = r.Seconds, volumeM3 = r.VolumeM3, volumeVsReference = r.VolumeVsReference, rawP99M = r.RawP99M, note = r.Note })
        };

        async void ScanSurface_Click(object sender, RoutedEventArgs e)
        {
            if (_scanRunning) return;
            _scanRunning = true;
            try {
                Say("Scan to surface running ...");
                var rep = await RunScanAsync(null, null, 256, 4, 0.05, 1, null, null, new[] { "wrap", "dual", "greedy", "gridtin" });
                if (rep == null) { Say("Scan to surface: terrain not loaded yet."); return; }
                Say(string.Format(CultureInfo.InvariantCulture, "Scan to surface (simulated, UTM E {0:F0} N {1:F0}, {2} points, gap {3:F0} m2): ", rep.EastingOfWindow, rep.NorthingOfWindow, rep.Points, rep.GapAreaM2)
                    + (rep.Cancelled ? " [stopped] " : "") + string.Join("; ", rep.Rows.Select(r => string.Format(CultureInfo.InvariantCulture, "{0} {1}, {2} tris, {3:+0.00;-0.00}% vs ground, {4:F1} s", r.Path, r.Status, r.Triangles, r.VolumeVsReference * 100, r.Seconds))));
            } catch (Exception ex) { Say("Scan to surface failed: " + ex.Message); }
            finally { _scanRunning = false; }
        }

        async Task<McpToolResult> ExecuteScanMcpToolAsync(JsonObject args)
        {
            if (_store == null) return new McpToolResult { Text = "Terrain not loaded yet.", IsError = true };
            if (_scanRunning) return new McpToolResult { Text = "A scan to surface is already running.", IsError = true };
            _scanRunning = true;
            try {
                double size = Math.Clamp(args["sizeM"]?.GetValue<double>() ?? 256, 16, 2000), cell = Math.Clamp(args["cellM"]?.GetValue<double>() ?? 4, 0.5, 64);
                string[] paths = args["paths"]?.AsArray().Select(n => n.GetValue<string>()).ToArray() ?? new[] { "wrap", "dual", "greedy", "gridtin" };
                string file = args["file"]?.GetValue<string>();
                double[] win = null;
                if (file != null) {
                    if (!File.Exists(file)) return new McpToolResult { Text = "File not found.", IsError = true };
                    if (args["windowEasting"] == null || args["windowNorthing"] == null) return new McpToolResult { Text = "A file needs windowEasting and windowNorthing (the south-west corner in UTM 32N metres; sizeM and cellM as the window).", IsError = true };
                    win = new[] { args["windowEasting"].GetValue<double>(), args["windowNorthing"].GetValue<double>(), size, cell };
                }
                var rep = await RunScanAsync(args["centreX"]?.GetValue<double>(), args["centreY"]?.GetValue<double>(), size, cell, args["noiseM"]?.GetValue<double>() ?? 0.05, args["seed"]?.GetValue<int>() ?? 1, file, win, paths);
                if (rep == null) return new McpToolResult { Text = "Terrain not loaded yet.", IsError = true };
                return new McpToolResult { Text = JsonSerializer.Serialize(ScanReportJson(rep)) };
            } catch (ArgumentException ex) { return new McpToolResult { Text = ex.Message, IsError = true };
            } catch (Exception ex) { return new McpToolResult { Text = "Scan to surface failed: " + ex.Message, IsError = true };
            } finally { _scanRunning = false; }
        }
    }
}
