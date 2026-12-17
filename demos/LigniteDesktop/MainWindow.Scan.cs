using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Globalization;
using System.IO;
using System.Linq;
using System.Net.Http;
using System.Text.Json;
using System.Text.Json.Nodes;
using System.Text.RegularExpressions;
using System.Threading.Tasks;
using System.Windows;

namespace LigniteDesktop
{
    /// <summary>
    /// Downloads NRW 3D-Messdaten Laserscanning (3dm_l_las, OpenGeodata.NRW, dl-de/zero-2-0) .laz tiles into the
    /// LocalAppData cache (%LocalAppData%/G3Lignite/nrw_lidar, never committed) and extracts class-2 ground points
    /// into a cached .f64 file using tools/lidar_ground_points.py (laspy + lazrs).
    /// </summary>
    internal static class NrwLidarTileDownloader
    {
        public const string IndexUrl = "https://www.opengeodata.nrw.de/produkte/geobasis/hm/3dm_l_las/3dm_l_las/index.json";
        public const string TileUrlBase = "https://www.opengeodata.nrw.de/produkte/geobasis/hm/3dm_l_las/3dm_l_las/";

        static readonly HttpClient Http = new HttpClient { Timeout = TimeSpan.FromMinutes(10) };

        public static string DefaultCacheDir =>
            Path.Combine(Environment.GetFolderPath(Environment.SpecialFolder.LocalApplicationData), "G3Lignite", "nrw_lidar");

        public static async Task<(string f64Path, string tileName, double x0, double y0)> DownloadAndThinWindowAsync(
            double utmCentreEasting,
            double utmCentreNorthing,
            double sizeM,
            double cellM,
            int seed,
            Action<string> progress = null,
            Func<bool> cancel = null)
        {
            string cacheDir = DefaultCacheDir;
            Directory.CreateDirectory(cacheDir);

            // Clamp window inside a single 1 km NRW tile containing the requested UTM centre
            int eKm = (int)Math.Floor(utmCentreEasting / 1000.0);
            int nKm = (int)Math.Floor(utmCentreNorthing / 1000.0);
            double tileMinX = eKm * 1000.0, tileMinY = nKm * 1000.0;
            double clampedSize = Math.Min(1000.0, Math.Max(cellM * 4.0, Math.Floor(sizeM / cellM) * cellM));
            double x0 = Math.Clamp(Math.Round((utmCentreEasting - clampedSize * 0.5) / cellM) * cellM, tileMinX, tileMinX + 1000.0 - clampedSize);
            double y0 = Math.Clamp(Math.Round((utmCentreNorthing - clampedSize * 0.5) / cellM) * cellM, tileMinY, tileMinY + 1000.0 - clampedSize);

            string tileName = $"3dm_32_{eKm}_{nKm}_1_nw.laz";
            string lazPath = Path.Combine(cacheDir, tileName);
            if (!File.Exists(lazPath)) {
                progress?.Invoke($"Checking NRW 3dm_l_las index for tile {eKm}_{nKm} ...");
                string indexCache = Path.Combine(cacheDir, "index.json");
                string indexJson = null;
                if (File.Exists(indexCache) && DateTime.UtcNow - File.GetLastWriteTimeUtc(indexCache) < TimeSpan.FromDays(7)) {
                    indexJson = await File.ReadAllTextAsync(indexCache);
                } else {
                    try {
                        indexJson = await Http.GetStringAsync(IndexUrl);
                        await File.WriteAllTextAsync(indexCache, indexJson);
                    } catch { /* fall back to canonical tileName */ }
                }
                if (!string.IsNullOrEmpty(indexJson)) {
                    var m = Regex.Match(indexJson, $"\"name\"\\s*:\\s*\"(3dm_32_{eKm}_{nKm}_1_nw[^\"]*\\.laz)\"");
                    if (m.Success) {
                        tileName = m.Groups[1].Value;
                        lazPath = Path.Combine(cacheDir, tileName);
                    }
                }
                if (cancel?.Invoke() == true) throw new OperationCanceledException("Download cancelled.");
                if (!File.Exists(lazPath)) {
                    progress?.Invoke($"Downloading NRW 3D laser tile {tileName} (~50 MB) ...");
                    string tmp = lazPath + "." + Guid.NewGuid().ToString("N") + ".tmp";
                    try {
                        using var resp = await Http.GetAsync(TileUrlBase + tileName, HttpCompletionOption.ResponseHeadersRead);
                        resp.EnsureSuccessStatusCode();
                        using (var src = await resp.Content.ReadAsStreamAsync())
                        using (var dst = File.Create(tmp)) {
                            var buf = new byte[81920];
                            int r;
                            long total = 0;
                            long? len = resp.Content.Headers.ContentLength;
                            while ((r = await src.ReadAsync(buf, 0, buf.Length)) > 0) {
                                if (cancel?.Invoke() == true) throw new OperationCanceledException("Download cancelled.");
                                await dst.WriteAsync(buf, 0, r);
                                total += r;
                                if (len.HasValue && len.Value > 0 && (total % (5 * 1024 * 1024)) < buf.Length)
                                    progress?.Invoke($"Downloading {tileName}: {total / (1024.0 * 1024.0):F1} / {len.Value / (1024.0 * 1024.0):F1} MB ...");
                            }
                        }
                        File.Move(tmp, lazPath, overwrite: true);
                    } finally {
                        try { if (File.Exists(tmp)) File.Delete(tmp); } catch { }
                    }
                }
            }

            string f64Name = string.Format(CultureInfo.InvariantCulture, "3dm_32_{0}_{1}_x{2:F0}_y{3:F0}_s{4:F0}_c{5:F2}_seed{6}.f64",
                eKm, nKm, x0, y0, clampedSize, cellM, seed);
            string f64Path = Path.Combine(cacheDir, f64Name);
            if (!File.Exists(f64Path)) {
                string script = FindLidarScript();
                if (script == null)
                    throw new FileNotFoundException("Could not find tools/lidar_ground_points.py next to LigniteDesktop.");
                progress?.Invoke($"Extracting NRW class-2 ground points from {tileName} ...");
                string tmpF64 = f64Path + "." + Guid.NewGuid().ToString("N") + ".tmp";
                try {
                    var psi = new ProcessStartInfo {
                        FileName = "python",
                        UseShellExecute = false,
                        RedirectStandardOutput = true,
                        RedirectStandardError = true,
                        CreateNoWindow = true
                    };
                    psi.ArgumentList.Add(script);
                    psi.ArgumentList.Add(lazPath);
                    psi.ArgumentList.Add(tmpF64);
                    psi.ArgumentList.Add(x0.ToString("R", CultureInfo.InvariantCulture));
                    psi.ArgumentList.Add(y0.ToString("R", CultureInfo.InvariantCulture));
                    psi.ArgumentList.Add(clampedSize.ToString("R", CultureInfo.InvariantCulture));
                    psi.ArgumentList.Add(cellM.ToString("R", CultureInfo.InvariantCulture));
                    psi.ArgumentList.Add(seed.ToString(CultureInfo.InvariantCulture));
                    using var p = Process.Start(psi) ?? throw new InvalidOperationException("Failed to start python.");
                    string stdout = await p.StandardOutput.ReadToEndAsync();
                    string stderr = await p.StandardError.ReadToEndAsync();
                    await p.WaitForExitAsync();
                    if (p.ExitCode != 0 || !File.Exists(tmpF64))
                        throw new InvalidOperationException($"lidar_ground_points.py failed (exit {p.ExitCode}): {stderr.Trim()} {stdout.Trim()}");
                    File.Move(tmpF64, f64Path, overwrite: true);
                } finally {
                    try { if (File.Exists(tmpF64)) File.Delete(tmpF64); } catch { }
                }
            }

            return (f64Path, tileName, x0, y0);
        }

        static string FindLidarScript()
        {
            string direct = Path.Combine(AppContext.BaseDirectory, "tools", "lidar_ground_points.py");
            if (File.Exists(direct)) return direct;
            var dir = new DirectoryInfo(AppContext.BaseDirectory);
            for (int i = 0; i < 6 && dir != null; ++i, dir = dir.Parent) {
                string cand = Path.Combine(dir.FullName, "demos", "LigniteDesktop", "tools", "lidar_ground_points.py");
                if (File.Exists(cand)) return cand;
                cand = Path.Combine(dir.FullName, "tools", "lidar_ground_points.py");
                if (File.Exists(cand)) return cand;
            }
            return null;
        }
    }

    /// <summary>
    /// Point cloud to surface (issue 2959, docs/design/LIGNITE_POINT_CLOUD_SURFACE.md): a drone scan of the current ground is simulated in real UTM coordinates, or a thinned NRW
    /// laser scan is downloaded/read, and the surface paths (alpha wrap solid, dual contouring, greedy TIN, grid TIN) are run on it and compared with an independent volume; button and MCP tool <c>scan_surface</c>.
    /// </summary>
    public partial class MainWindow
    {
        bool _scanRunning;
        /// <summary> set by Stop and stop_simulation: the scan to surface stops between and inside its paths </summary>
        volatile bool _scanCancel;
        ScanSurvey.Report _lastScanReport;

        string SelectedScanPath()
        {
            if (ScanPathCombo?.SelectedItem is System.Windows.Controls.ComboBoxItem item && item.Tag is string tag)
                return tag;
            return "dual";
        }

        void UpdateScanMeshOverlay(bool focusCamera)
        {
            if (_lastScanReport == null || _store == null || Viewport == null) return;
            string wanted = SelectedScanPath();
            var row = _lastScanReport.Rows.FirstOrDefault(r => string.Equals(r.Path, wanted, StringComparison.OrdinalIgnoreCase) && r.Mesh != null)
                   ?? _lastScanReport.Rows.FirstOrDefault(r => r.Mesh != null);
            if (row?.Mesh == null) {
                Viewport.SetScanSurface(null, 0, 0, null);
                Viewport.ShowScanSurface = false;
                return;
            }
            Viewport.SetScanSurface(row.Mesh, _store.OriginEasting, _store.OriginNorthing, _store);
            Viewport.ShowScanWireframe = ScanWireCheck?.IsChecked != false;
            Viewport.ShowScanSurface = ShowScanCheck?.IsChecked != false;
            if (focusCamera) FocusScanOverlay();
        }

        void FocusScanOverlay()
        {
            if (_lastScanReport == null || _store == null || Viewport == null) return;
            float cx = (float)(_lastScanReport.EastingOfWindow - _store.OriginEasting + _lastScanReport.SizeM * 0.5);
            float cy = (float)(_lastScanReport.NorthingOfWindow - _store.OriginNorthing + _lastScanReport.SizeM * 0.5);
            float cz = _store.SampleHeight(cx, cy);
            Viewport.CameraMode = ViewportCameraMode.Orbit;
            Viewport.Target = new System.Numerics.Vector3(cx, cy, cz);
            Viewport.OrbitDist = MathF.Max(220f, (float)_lastScanReport.SizeM * 1.45f);
        }

        void ScanOverlay_Changed(object sender, RoutedEventArgs e)
        {
            if (Viewport == null) return;
            Viewport.ShowScanSurface = ShowScanCheck?.IsChecked == true;
            Viewport.ShowScanWireframe = ScanWireCheck?.IsChecked != false;
        }

        void ScanPathCombo_Changed(object sender, System.Windows.Controls.SelectionChangedEventArgs e)
        {
            if (_lastScanReport != null) UpdateScanMeshOverlay(focusCamera: false);
        }

        void FocusScan_Click(object sender, RoutedEventArgs e) => FocusScanOverlay();

        void ClearScan_Click(object sender, RoutedEventArgs e)
        {
            _lastScanReport = null;
            if (Viewport != null) {
                Viewport.SetScanSurface(null, 0, 0, null);
                Viewport.ShowScanSurface = false;
            }
            if (ShowScanCheck != null) ShowScanCheck.IsChecked = false;
        }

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

        async Task<(ScanSurvey.Report rep, string tileName)> RunNrwLidarScanAsync(double? centreX, double? centreY, double size, double cell, int seed, string[] paths)
        {
            DgmTileStore snapshot;
            using (AcquireSimExclusive()) snapshot = _store?.Clone();
            if (snapshot == null) return (null, null);
            _scanCancel = false;
            Func<bool> cancel = () => _scanCancel;
            double cx = centreX ?? snapshot.WidthMetres * 0.5;
            double cy = centreY ?? snapshot.HeightMetres * 0.5;
            double utmE = snapshot.OriginEasting + cx;
            double utmN = snapshot.OriginNorthing + cy;
            var dl = await NrwLidarTileDownloader.DownloadAndThinWindowAsync(
                utmE, utmN, size, cell, seed,
                msg => Dispatcher.BeginInvoke(() => Say(msg)),
                cancel);
            var rep = await Task.Run(() => {
                var pts = ScanVolume.ReadXyzF64(dl.f64Path);
                return ScanSurvey.Run(null, 0, 0, dl.x0, dl.y0, size, cell, 0, 0, pts, paths, cancel);
            });
            return (rep, dl.tileName);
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
                _lastScanReport = rep;
                if (ShowScanCheck != null) ShowScanCheck.IsChecked = true;
                UpdateScanMeshOverlay(focusCamera: true);
                Say(string.Format(CultureInfo.InvariantCulture, "Scan to surface (simulated, UTM E {0:F0} N {1:F0}, {2} points, gap {3:F0} m2): ", rep.EastingOfWindow, rep.NorthingOfWindow, rep.Points, rep.GapAreaM2)
                    + (rep.Cancelled ? " [stopped] " : "") + string.Join("; ", rep.Rows.Select(r => string.Format(CultureInfo.InvariantCulture, "{0} {1}, {2} tris, {3:+0.00;-0.00}% vs ground, {4:F1} s", r.Path, r.Status, r.Triangles, r.VolumeVsReference * 100, r.Seconds))));
            } catch (Exception ex) { Say("Scan to surface failed: " + ex.Message); }
            finally { _scanRunning = false; }
        }

        async void ScanNrwLidar_Click(object sender, RoutedEventArgs e)
        {
            if (_scanRunning) return;
            _scanRunning = true;
            try {
                Say("Downloading NRW 3D laser tile (3dm_l_las) ...");
                var (rep, tileName) = await RunNrwLidarScanAsync(null, null, 256, 4, 1, new[] { "wrap", "dual", "greedy", "gridtin" });
                if (rep == null) { Say("NRW 3D LiDAR scan: terrain not loaded yet."); return; }
                _lastScanReport = rep;
                if (ShowScanCheck != null) ShowScanCheck.IsChecked = true;
                UpdateScanMeshOverlay(focusCamera: true);
                Say(string.Format(CultureInfo.InvariantCulture, "NRW 3D LiDAR ({0}, UTM E {1:F0} N {2:F0}, {3} pts, gap {4:F0} m2): ", tileName, rep.EastingOfWindow, rep.NorthingOfWindow, rep.Points, rep.GapAreaM2)
                    + (rep.Cancelled ? " [stopped] " : "") + string.Join("; ", rep.Rows.Select(r => string.Format(CultureInfo.InvariantCulture, "{0} {1}, {2} tris, {3:+0.00;-0.00}% vs grid, {4:F1} s", r.Path, r.Status, r.Triangles, r.VolumeVsReference * 100, r.Seconds))));
            } catch (Exception ex) { Say("NRW 3D LiDAR scan failed: " + ex.Message); }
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
                bool nrwLidar = args["nrwLidar"]?.GetValue<bool>() ?? false;
                if (nrwLidar) {
                    var (lrep, tileName) = await RunNrwLidarScanAsync(args["centreX"]?.GetValue<double>(), args["centreY"]?.GetValue<double>(), size, cell, args["seed"]?.GetValue<int>() ?? 1, paths);
                    if (lrep == null) return new McpToolResult { Text = "Terrain not loaded yet.", IsError = true };
                    _lastScanReport = lrep;
                    if (ShowScanCheck != null) ShowScanCheck.IsChecked = true;
                    UpdateScanMeshOverlay(focusCamera: true);
                    return new McpToolResult { Text = JsonSerializer.Serialize(new { tile = tileName, report = ScanReportJson(lrep) }) };
                }
                string file = args["file"]?.GetValue<string>();
                double[] win = null;
                if (file != null) {
                    if (!File.Exists(file)) return new McpToolResult { Text = "File not found.", IsError = true };
                    if (args["windowEasting"] == null || args["windowNorthing"] == null) return new McpToolResult { Text = "A file needs windowEasting and windowNorthing (the south-west corner in UTM 32N metres; sizeM and cellM as the window).", IsError = true };
                    win = new[] { args["windowEasting"].GetValue<double>(), args["windowNorthing"].GetValue<double>(), size, cell };
                }
                var rep = await RunScanAsync(args["centreX"]?.GetValue<double>(), args["centreY"]?.GetValue<double>(), size, cell, args["noiseM"]?.GetValue<double>() ?? 0.05, args["seed"]?.GetValue<int>() ?? 1, file, win, paths);
                if (rep == null) return new McpToolResult { Text = "Terrain not loaded yet.", IsError = true };
                _lastScanReport = rep;
                if (ShowScanCheck != null) ShowScanCheck.IsChecked = true;
                UpdateScanMeshOverlay(focusCamera: true);
                return new McpToolResult { Text = JsonSerializer.Serialize(ScanReportJson(rep)) };
            } catch (ArgumentException ex) { return new McpToolResult { Text = ex.Message, IsError = true };
            } catch (Exception ex) { return new McpToolResult { Text = "Scan to surface failed: " + ex.Message, IsError = true };
            } finally { _scanRunning = false; }
        }
    }
}
