using System;
using System.Collections.Generic;
using System.Linq;
using System.Numerics;
using System.Text.Json;
using System.Text.Json.Nodes;
using System.Threading;
using System.Threading.Tasks;
using System.Windows;
using System.Windows.Controls;
using System.Windows.Input;
using G3Demos.Demos;

namespace LigniteDesktop
{
    public partial class MainWindow : Window
    {
        enum Mode { Drive, Single, Path, Dump, ExcZone, DumpZone, Well, SlopeInspect, PlaceExcavator, PlaceSpreader }

        DgmTileStore _store;
        ExcavatorSpec _spec = ExcavatorSpec.Bagger288;
        Mode _mode = Mode.Drive;
        readonly List<Vector2> _marks = new List<Vector2>();
        readonly List<Vector2> _dumpMarks = new List<Vector2>();
        readonly List<Vector2> _excZone = new List<Vector2>();
        readonly List<Vector2> _dumpZone = new List<Vector2>();
        List<MiningPass> _plan = new List<MiningPass>();
        List<Vector2> _driveRoute;
        List<Vector2> _rampSegment;
        readonly ConveyorNetwork _conveyor = new ConveyorNetwork();
        readonly SpreaderAgent _spreader = new SpreaderAgent();
        readonly AutoMineCoordinator _auto = new AutoMineCoordinator();
        McpBridgeServer _mcp;
        double _overlayTimer;
        bool _init, _running, _cancel, _loading;
        Vector3? _lastCursor;
        int _lastFps;
        double _uiScale = 1.0;
        bool _sidebarVisible = true;
        double _savedSidebarWidth = 450.0;

        public MainWindow()
        {
            Environment.CurrentDirectory = AppContext.BaseDirectory;
            InitializeComponent();
            FitToScreen();
            Viewport.OnTerrainClicked += Viewport_OnTerrainClicked;
            Viewport.OnTerrainLeftDown += HandleTerrainLeftDown;
            Viewport.OnTerrainDrag += HandleTerrainDrag;
            Viewport.OnTerrainDragEnd += HandleTerrainDragEnd;
            Viewport.OnCursorMoved += hit => Dispatcher.BeginInvoke(() => { _lastCursor = hit; UpdateTelemetry(); });
            Viewport.OnFpsUpdated += fps => Dispatcher.BeginInvoke(() => { _lastFps = fps; UpdateFpsHudBadge(); });
            Viewport.OnFrameTick += Viewport_OnFrameTick;
            Viewport.OnEgoWheelToggle += () => Dispatcher.BeginInvoke(ToggleEgoWheel);
            Viewport.OnEgoCameraCycle += () => Dispatcher.BeginInvoke(CycleEgoCamera);
            Viewport.OnEgoReleaseRequested += () => Dispatcher.BeginInvoke(() => ReleaseEgoControl());
            Viewport.TimeScale = (float)TimeSlider.Value;
            _requestedTimeScale = MathF.Max(1f, Viewport.TimeScale);
            Viewport.MinTurnRadius = (float)RadiusSlider.Value;
            _init = true;
            InitSimulationWorker();
            ApplyLanguage(UiLanguage.En);
            UpdateMethodInfo();
            Loaded += MainWindow_Loaded;
            Deactivated += (_, __) => Viewport.ClearKeys();
            Closed += (_, __) => { _mcp?.Dispose(); _simWorker?.Dispose(); _cutAtlasWorker?.Dispose(); };
            RefreshPlanList();
            _mcp = new McpBridgeServer(DispatchMcpToolAsync);
            bool mcpOk = _mcp.TryStart();
            if (McpStatusText != null)
                McpStatusText.Text = mcpOk ? "MCP Server: http://127.0.0.1:5199/mcp" : "MCP Server: Port 5199 busy";
        }

        /// <summary>
        /// The XAML size (1600 x 980 device independent units) is larger than many screens at 125 % scaling and above, which put the title bar out of reach.
        /// The restore size is cut to the primary work area and the window starts maximized on whatever screen it opens on.
        /// </summary>
        void FitToScreen()
        {
            Rect work = SystemParameters.WorkArea;
            (Width, Height) = WindowFit.Size(Width, Height, work.Width, work.Height);
            WindowState = WindowState.Maximized;
        }

        async void MainWindow_Loaded(object sender, RoutedEventArgs e)
        {
            int? bestKm = DgmTileStore.FindLargestCachedKm();
            if (!bestKm.HasValue) return;
            RegionCombo.SelectedIndex = bestKm.Value == 20 ? 2 : bestKm.Value == 10 ? 1 : 0;
            await LoadRegionAsync(bestKm.Value);
        }

        // ------------------------------------------------------------------ helpers

        static float Wrap(float a) { while (a > MathF.PI) a -= 2 * MathF.PI; while (a < -MathF.PI) a += 2 * MathF.PI; return a; }

        (double cal, double ash, double sul)? ResolveCoalAssayAt(double x, double y, double z)
        {
            if (_qualityModel == null || !_qualityModel.Ok || _qualityModel.Boreholes.Count == 0)
                return null;
            if (SeamBlockModelBuilder.TryInterpolateIdw(_qualityModel.Boreholes, new g3.Vector3d(x, y, z),
                    out double cal, out double ash, out double sul, out _, out _))
                return (cal, ash, sul);
            return null;
        }

        string BuildMaterialTextCore(DgmTileStore store, bool conveyorEnabled)
        {
            if (store == null) return "";
            var sb = new System.Text.StringBuilder();
            double[] r = store.RemovedByClass;
            double total = r.Sum();
            bool de = UiStrings.Current == UiLanguage.De;
            sb.AppendLine(de ? "Material              m³ (Bank)         t" : "Material              m³ (bank)         t");
            for (int i = 0; i < r.Length; ++i)
                sb.AppendLine($"{DgmTileStore.ClassNames[i],-21}{r[i],11:N0}{r[i] * DgmTileStore.ClassDensity[i],11:N0}");
            double overburden = r[0] + r[1] + r[2] + r[4], coal = r[3];
            sb.AppendLine($"{(de ? "gesamt" : "total"),-21}{total,11:N0}");
            sb.AppendLine(de
                ? $"Abraum : Kohle = {(coal > 1 ? (overburden / coal).ToString("F1") : "-")} : 1"
                : $"OB : Coal = {(coal > 1 ? (overburden / coal).ToString("F1") : "-")} : 1");
            sb.AppendLine(de
                ? $"Kippe im Gelände (lose): {store.SpoilLooseM3:N0} m³"
                : $"Spoil placed in terrain (loose): {store.SpoilLooseM3:N0} m³");
            if (conveyorEnabled) {
                sb.AppendLine(de
                    ? $"Band unterwegs: {_conveyor.OverburdenInTransitBankM3 + _conveyor.CoalInTransitBankM3:N0} m³ ({_conveyor.CurrentThroughputM3PerHour:N0} m³/h)"
                    : $"In transit: {_conveyor.OverburdenInTransitBankM3 + _conveyor.CoalInTransitBankM3:N0} m³ ({_conveyor.CurrentThroughputM3PerHour:N0} m³/h)");
                sb.AppendLine(de
                    ? $"Kohle -> Kraftwerk: {_conveyor.CoalDeliveredBankM3:N0} m³ · Bunker {_conveyor.Bunker.StoredTonnes:N0} t ({_conveyor.Bunker.MeanCalorificMJPerKg:F1} MJ/kg, {_conveyor.Bunker.MeanAshPercent:F1}% Asche)"
                    : $"Coal -> Plant: {_conveyor.CoalDeliveredBankM3:N0} m³ · Bunker {_conveyor.Bunker.StoredTonnes:N0} t ({_conveyor.Bunker.MeanCalorificMJPerKg:F1} MJ/kg, {_conveyor.Bunker.MeanAshPercent:F1}% ash)");
                sb.AppendLine(de
                    ? $"Bandverteiler: {_conveyor.LastFlopGateState} ({_conveyor.FlopGateSwitchCount}x) · Verdünnung {_conveyor.CoalDilutionPercent:F1}%"
                    : $"Flop-gate: {_conveyor.LastFlopGateState} ({_conveyor.FlopGateSwitchCount} switches) · Dilution {_conveyor.CoalDilutionPercent:F1}%");
                var balance = CurrentMassBalance();
                sb.Append(string.Join("\n", balance.Lines(de)));
            }
            return sb.ToString();
        }

        void UpdateTelemetry()
        {
            // Render telemetry strictly from the worker's published snapshot (never enumerates live conveyor
            // packet/queue collections on the UI thread while the simulation worker mutates them).
            ApplySnapshotTelemetryToUi(_simWorker?.LatestSnapshot);
        }

        MiningOptions ReadOptions()
        {
            var opts = new MiningOptions {
                Method = (MiningMethod)Math.Max(0, MethodCombo.SelectedIndex),
                Kind = (CutKind)Math.Max(0, KindCombo.SelectedIndex),
                FaceRight = SideCombo.SelectedIndex == 0,
                Slices = (int)SlicesSlider.Value,
                Pendel = PendelCheck.IsChecked == true,
                SweepTotalDeg = (float)SweepSlider.Value,
                CutDepth = (float)DepthSlider.Value,
                HighWindow = (float)Math.Min(HighSlider.Value, _spec.MaxBench),
                DeepWindow = (float)DeepSlider.Value,
                BatterDeg = (float)BatterSlider.Value,
                Terraces = (int)TerraceSlider.Value,
                TopDown = OrderCombo.SelectedIndex == 1,
                BothDirections = BothCheck.IsChecked == true,
                Spec = _spec
            };
            System.Threading.Volatile.Write(ref _cachedManualOptions, opts);
            return opts;
        }

        float Lapse() => TimelapseCheck.IsChecked == true ? (float)TimelapseSlider.Value : 0f;

        Vector3 P3(Vector2 p, float lift) => new Vector3(p.X, p.Y, (_store?.SampleHeight(p.X, p.Y) ?? 0f) + lift);

        readonly Queue<string> _recentStatusLog = new Queue<string>(40);
        string[] SnapshotRecentStatusLog() { lock (_recentStatusLog) return _recentStatusLog.ToArray(); }
        void Say(string s)
        {
            StatusText.Text = s;
            lock (_recentStatusLog) {
                if (_recentStatusLog.Count >= 40) _recentStatusLog.Dequeue();
                _recentStatusLog.Enqueue(s ?? "");
            }
        }

        // ------------------------------------------------------------------ loading

        async void LoadNrw_Click(object sender, RoutedEventArgs e)
        {
            int km = int.Parse(((ComboBoxItem)RegionCombo.SelectedItem).Tag.ToString());
            await LoadRegionAsync(km);
        }

        async Task<(bool ok, string error)> LoadRegionAsync(int km)
        {
            if (_loading || _running) return (false, "Busy: terrain loading or simulation is already running.");
            _loading = true;
            LoadNrwBtn.IsEnabled = false;
            try {
                var loaded = await DgmTileStore.DownloadHambach1mAsync(km, msg => Dispatcher.BeginInvoke(() => Say(msg)));
                InstallStore(loaded);
                _ = LoadSurfaceTexturesAsync(loaded);
                return (true, null);
            } catch (Exception ex) {
                Say("Fehler: " + ex.Message);
                return (false, ex.Message);
            } finally {
                _loading = false;
                LoadNrwBtn.IsEnabled = true;
            }
        }

        /// <summary> picks one or more NRW DGM1 .tif tiles and loads them with the library's GeoTIFF reader; a refusal is shown in the status line </summary>
        async void OpenGeoTiff_Click(object sender, RoutedEventArgs e)
        {
            if (_loading || _running) return;
            var dlg = new Microsoft.Win32.OpenFileDialog {
                Title = "NRW DGM1 GeoTIFF",
                Filter = "GeoTIFF (*.tif;*.tiff)|*.tif;*.tiff|All files|*.*",
                Multiselect = true
            };
            if (dlg.ShowDialog(this) != true) return;
            string[] files = dlg.FileNames;
            _loading = true;
            LoadNrwBtn.IsEnabled = false; OpenGeoTiffBtn.IsEnabled = false;
            try {
                Say("Reading GeoTIFF ...");
                DgmGeoTiffImportResult res = await Task.Run(() => DgmGeoTiffImport.LoadFiles(files));
                if (!res.Ok) { Say("GeoTIFF refused: " + res.Refusal); return; }
                InstallStore(res.Store, res.NoDataSamples > 0 ? $" {res.NoDataSamples:N0} samples without a height were set to the lowest height." : "");
            } catch (Exception ex) {
                Say("Fehler: " + ex.Message);
            } finally {
                _loading = false;
                LoadNrwBtn.IsEnabled = true; OpenGeoTiffBtn.IsEnabled = true;
            }
        }

        /// <summary> the dig mode of every loaded terrain (MCP set_dig_mode); the exact Boolean is the default </summary>
        DigMode _digMode = DigMode.ExactBoolean;

        void DigMode_Changed(object sender, RoutedEventArgs e)
        {
            using (AcquireSimExclusive()) {
                _digMode = ExactDigCheck.IsChecked == true ? DigMode.ExactBoolean : DigMode.HeightGrid;
                if (_store != null) _store.DigMode = _digMode;   // applies to the next cuts; the ground already cut stays as it is
                PublishImmediateSnapshot();
            }
        }

        void InstallStore(DgmTileStore store, string extraNote = "")
        {
            using (AcquireSimExclusive()) {
                _simWorker?.ClearPendingUploads();
                _simWorker?.ClearError();
                ResetCutAtlasForNewTerrain();
                _appliedSimVersion = -1;
                _appliedOverlayVersion = -1;
                _store = store;
                _store.DigMode = _digMode;
                _store.CaptureOriginal();   // the surface of the cut/fill difference view
                _store.DeltaFromOriginal = Viewport.ViewMode == 3;
                SurveyOnStoreInstalled();
                _terrainEdits.Clear();
                Viewport.SetTileStore(_store);
                Viewport.SetExcavatorSpec(_spec);
                _auto.Clear();
                _marks.Clear(); _dumpMarks.Clear(); _plan.Clear(); _driveRoute = null;
                _lastDarcyResult = null; _lastWaterMetrics = null;
                _lastTransientResult = null; _lastSlopeReport = null; _lastLifecycleReport = null;
                _osmHambachRings = null; _nrwGauges = null; _lastGaugeCalibration = null;
                _lastStratifiedDarcy = null; _lastLakeFillReport = null; _lastScanReport = null;
                _aerialDerivedMaterials = null;
                Viewport.ShowWaterTable = false; Viewport.ShowDrawdownMap = false; Viewport.ShowSlipSurface = false;
                Viewport.ShowPitLake = false; Viewport.ShowPitLakeBackfill = false; Viewport.ShowSubsidenceMap = false;
                Viewport.ShowCertifiedSlope = false; Viewport.ShowScanSurface = false;
                if (LakeFillScrubPanel != null) LakeFillScrubPanel.Visibility = Visibility.Collapsed;
                if (ShowScanCheck != null) ShowScanCheck.IsChecked = false;
                if (GwCalibrationText != null) GwCalibrationText.Text = "";
                _qualityModel = null; UpdateQualityUi(null); UpdateLifecycleUi(null);
                _lastCertSlope = null; UpdateCertifiedTerrainUi(null);
                _lastEarthworksSlice = null;
                Viewport.SetDesignSurface(null); Viewport.SetPushbackPhases(null); Viewport.SetRadarOverlay(null);
                Viewport.ShowDesignSurface = false; Viewport.ShowPushbackPhases = false; Viewport.ShowRadarOverlay = false;
                _conveyorEnabled = ConveyorEnabledCheck?.IsChecked == true;
                ReadOptions();
                RebuildDumpConveyor();
                SyncWaterUi();
                Say(_store.Summary + $" Referenzfläche ca. {_store.ZRef:F0} m NHN (Schichten zählen von dort nach unten)." + extraNote + "\nModus „Fahren“: Klick ins Gelände fährt den Bagger dorthin.");
                PublishImmediateSnapshot(includeOverlay: true);
            }
        }

        // ------------------------------------------------------------------ clicks

        async void Viewport_OnTerrainClicked(Vector3 hit)
        {
            if (_store == null || _running || _loading) return;
            // Allow clicking any NRW piezometer pin in the 3D scene to inspect observed vs simulated head
            if ((_mode == Mode.Drive || _mode == Mode.Well) && TryInspectNrwGaugeAtClick(hit)) return;
            var p = new Vector2(hit.X, hit.Y);
            if (_mode != Mode.Drive) CancelDriveSearch();
            switch (_mode) {
                case Mode.Drive: await DriveToAsync(p); break;
                case Mode.Single: await SingleCutAsync(p); break;
                case Mode.Path:
                    _marks.Add(p);
                    RebuildPlan();
                    break;
                case Mode.Dump:
                    _dumpMarks.Add(p);
                    RebuildDumpConveyor();
                    RefreshOverlay();
                    break;
                case Mode.ExcZone:
                    _excZone.Add(p);
                    UpdateZoneInfo();
                    RefreshOverlay();
                    break;
                case Mode.DumpZone:
                    _dumpZone.Add(p);
                    UpdateZoneInfo();
                    RefreshOverlay();
                    break;
                case Mode.Well:
                    PlaceWellAt(p);
                    break;
                case Mode.SlopeInspect:
                    await InspectSlopeAtPointAsync(p, (DesignSituation)Math.Clamp(SlopeSituationCombo?.SelectedIndex ?? 1, 0, 2), showSlip: true);
                    break;
                case Mode.PlaceExcavator:
                    PlaceMachineAt(isSpreader: false, p);
                    break;
                case Mode.PlaceSpreader:
                    PlaceMachineAt(isSpreader: true, p);
                    break;
            }
        }

        string PlaceMachineAt(bool isSpreader, Vector2 point, DumpMode? mode = null)
        {
            using (AcquireSimExclusive()) {
                if (_store == null) return "Load terrain first.";
                var clamped = new Vector2(
                    Math.Clamp(point.X, 80f, (float)_store.WidthMetres - 80f),
                    Math.Clamp(point.Y, 80f, (float)_store.HeightMetres - 80f));
                bool de = UiStrings.Current == UiLanguage.De;
                string msg;
                if (!isSpreader) {
                    var (benchLine, faceRight) = _auto.RelocateExcavator(_store, _conveyor, clamped, ReadOptions());
                    if (!_auto.HasMachines) {
                        Vector2 dir = benchLine.Count >= 2 ? benchLine[benchLine.Count - 1] - benchLine[0] : Vector2.UnitX;
                        float yaw = dir.LengthSquared() > 1f ? MathF.Atan2(dir.Y, dir.X) : 0f;
                        Viewport.PlaceExcavator(clamped.X, clamped.Y, yaw);
                        _marks.Clear();
                        _marks.AddRange(benchLine);
                        if (SideCombo != null) SideCombo.SelectedIndex = faceRight ? 0 : 1;
                        RebuildDumpConveyor();
                    }
                    msg = de
                        ? $"Bagger & Strossenband auf ({clamped.X:F0}, {clamped.Y:F0}) m platziert."
                        : $"Excavator & bench conveyor placed at ({clamped.X:F0}, {clamped.Y:F0}) m.";
                } else {
                    var (dumpLine, dumpRight) = _auto.RelocateSpreader(_store, _conveyor, clamped, mode);
                    if (!_auto.HasMachines) {
                        _dumpMarks.Clear();
                        _dumpMarks.AddRange(dumpLine);
                        if (DumpSideCheck != null) DumpSideCheck.IsChecked = dumpRight;
                        if (mode.HasValue && DumpModeCombo != null) DumpModeCombo.SelectedIndex = (int)mode.Value;
                        RebuildDumpConveyor();
                    }
                    msg = de
                        ? $"Absetzer & Kippstrossenband auf ({clamped.X:F0}, {clamped.Y:F0}) m platziert."
                        : $"Spreader & dump bench conveyor placed at ({clamped.X:F0}, {clamped.Y:F0}) m.";
                }
                PublishImmediateSnapshot(includeOverlay: true);
                Say(msg);
                return msg;
            }
        }

        readonly TerrainRouteGrid _routeGrid = new TerrainRouteGrid();   // kept between clicks: only changed tiles are computed again
        CancellationTokenSource _driveSearch;                            // the route search that is running, if any
        (DgmTileStore Store, Vector2 Target, Vector2 From, float Limit)? _driveOffer;   // the last unreachable target for which the closest reachable point was offered

        bool CancelDriveSearch()
        {
            if (_driveSearch == null) return false;
            _driveSearch.Cancel();
            _driveSearch = null;
            Viewport.Cursor = null;
            Say(UiStrings.Current == UiLanguage.De ? "Routensuche abgebrochen." : "Route search cancelled.");
            return true;
        }

        async Task DriveToAsync(Vector2 target)
        {
            CancelDriveSearch();
            bool de = UiStrings.Current == UiLanguage.De;
            // a second click on a target that could not be reached accepts the offer; it is planned again, so a ramp built meanwhile is used
            bool acceptsOffer = _driveOffer is { } offer && offer.Store == _store && Vector2.Distance(offer.Target, target) < 30f
                && offer.Limit == (float)SlopeSlider.Value && Vector2.Distance(offer.From, new Vector2((float)Viewport.ExcX, (float)Viewport.ExcY)) <= 1f;
            _driveOffer = null;
            if (_auto.HasMachines && !_auto.IsActive) {
                using (AcquireSimExclusive()) {
                    _auto.Clear();
                    RebuildDumpConveyor();
                }
            }
            var store = _store;
            var from = new Vector2((float)Viewport.ExcX, (float)Viewport.ExcY);
            float limit = (float)SlopeSlider.Value;
            bool fleet = _auto.HasMachines, fleetActive = _auto.IsActive;
            var search = _driveSearch = new CancellationTokenSource();
            var ct = search.Token;
            _driveRoute = null; _rampSegment = null;
            RefreshOverlay();
            Say(de ? $"Suche Route ({Vector2.Distance(from, target):F0} m Luftlinie) … neuer Klick oder Esc bricht ab."
                   : $"Searching a route ({Vector2.Distance(from, target):F0} m straight line) … click again or press Esc to cancel.");
            Viewport.Cursor = System.Windows.Input.Cursors.AppStarting;
            DriveRoute found;
            try {
                found = await Task.Run(() => {
                    // planned on a copy, off the UI thread, while the simulation goes on; if its digging made the route too steep meanwhile, plan once more
                    var r = _routeGrid.Plan(CloneLiveStore(), from, target, limit, ct);
                    var path = r.Route ?? r.NearestRoute;
                    if (path != null) {
                        var now = CloneLiveStore();
                        if (TerrainPlanner.MaxGradeDeg(now, path) > limit + TerrainPlanner.GradeToleranceDeg)
                            r = _routeGrid.Plan(now, from, target, limit, ct);
                    }
                    return r;
                }, ct);
            } catch (OperationCanceledException) {
                return;
            }
            if (_driveSearch != search) return;   // a later click or Esc took over
            _driveSearch = null;
            Viewport.Cursor = null;
            // the window stayed usable meanwhile: drop the route if the terrain, the fleet or the machine is no longer what it was planned for
            if (_store != store || _running || _loading || _auto.HasMachines != fleet || _auto.IsActive != fleetActive || Viewport.EgoControlActive
                || Vector2.Distance(from, new Vector2((float)Viewport.ExcX, (float)Viewport.ExcY)) > 1f) {
                Say(de ? "Routensuche verworfen." : "Route search discarded.");
                return;
            }

            var route = found.Route ?? (acceptsOffer ? found.NearestRoute : null);
            if (route == null) {
                string rise = found.MissingRiseM >= 0 ? (de ? "höher" : "higher") : (de ? "tiefer" : "lower");
                string msg = de
                    ? $"Kein Weg mit höchstens {limit:F0}° Steigung: {found.MissingM:F0} m vor dem Ziel ist Schluss. Das Ziel liegt {Math.Abs(found.MissingRiseM):F0} m {rise}, dazwischen sind bis zu {found.BlockingGradeDeg:F0}°."
                    : $"No route within {limit:F0}°: the excavator gets to {found.MissingM:F0} m from the target. The target is {Math.Abs(found.MissingRiseM):F0} m {rise}, with slopes up to {found.BlockingGradeDeg:F0}° in between.";
                if (found.NearestRoute == null)
                    msg = de
                        ? $"Kein Weg mit höchstens {limit:F0}° Steigung, und näher als jetzt kommt der Bagger nicht an das Ziel ({found.MissingM:F0} m entfernt, {Math.Abs(found.MissingRiseM):F0} m {rise}, dazwischen bis zu {found.BlockingGradeDeg:F0}°)."
                        : $"No route within {limit:F0}°, and the excavator cannot get closer to the target than it is now ({found.MissingM:F0} m away, {Math.Abs(found.MissingRiseM):F0} m {rise}, slopes up to {found.BlockingGradeDeg:F0}° in between).";
                else {
                    _driveOffer = (store, target, from, limit);
                    _driveRoute = found.NearestRoute;   // shown, not driven
                    msg += de ? " Nochmal auf das Ziel klicken, um bis dorthin zu fahren." : " Click the target again to drive that far.";
                }
                RefreshOverlay();
                Say(msg);
                return;
            }
            // the last word is on the live terrain: the simulation may have dug since the search measured the route
            bool stillDrivable;
            using (AcquireSimExclusive())
                stillDrivable = TerrainPlanner.MaxGradeDeg(_store, route) <= limit + TerrainPlanner.GradeToleranceDeg;
            if (!stillDrivable) {
                Say(de ? "Das Gelände hat sich während der Suche geändert. Bitte noch einmal klicken." : "The terrain changed while searching. Please click again.");
                return;
            }
            _driveRoute = route;
            RefreshOverlay();
            Say(de ? $"Fahre: Route {found.LengthM:F0} m, max. Steigung {found.GradeDeg:F1}° (Grenze {limit:F0}°)"
                   : $"Driving: Route {found.LengthM:F0} m, max. grade {found.GradeDeg:F1}° (limit {limit:F0}°)");
            _running = true; _cancel = false;
            try { await Viewport.DriveAlongAsync(route, null, false, Lapse()); }
            finally {
                _running = false; _driveRoute = null; _rampSegment = null;
                RefreshOverlay();
                Say(_cancel
                    ? (UiStrings.Current == UiLanguage.De ? "Gestoppt." : "Stopped.")
                    : (UiStrings.Current == UiLanguage.De ? "Angekommen." : "Arrived."));
            }
        }

        async Task SingleCutAsync(Vector2 face)
        {
            var o = ReadOptions();
            var cur = new Vector2((float)Viewport.ExcX, (float)Viewport.ExcY);
            Vector2 d = face - cur;
            if (d.LengthSquared() < 25f) { Say("Zu nah am Bagger – einen Punkt an der Böschung wählen."); return; }
            d = Vector2.Normalize(d);
            float axis = MathF.Atan2(d.Y, d.X);
            float D = MiningPlan.StandOff(o);
            float userHalf = Math.Clamp(o.SweepTotalDeg * 0.5f, 2f, 85f) * MathF.PI / 180f;
            float heading = o.Method == MiningMethod.FrontalSickle ? axis : axis + (o.FaceRight ? MathF.PI / 2 : -MathF.PI / 2);
            float lo = userHalf, hi = userHalf;
            if (o.Method == MiningMethod.ContinuousParallel) lo = hi = 2.5f * MathF.PI / 180f;
            var st = new Station { Pivot = face - d * D, Axis = axis, Lo = lo, Hi = hi, TravelHeading = heading };
            _plan = new List<MiningPass> { new MiningPass { Name = "Einzelblock", Stations = { st } } };
            await RunPlanAsync(o);
        }

        // ------------------------------------------------------------------ plan

        void RebuildPlan()
        {
            if (_store == null) return;
            var o = ReadOptions();
            _plan = _marks.Count >= 2 ? MiningPlan.Build(_marks, o) : new List<MiningPass>();
            int stations = _plan.Sum(p => p.Stations.Count);
            if (_marks.Count == 0) PathInfo.Text = "Modus „Pfad markieren“: Punkte entlang der Böschung setzen (Pfadrichtung = Fahrtrichtung).";
            else if (_marks.Count == 1) PathInfo.Text = "1 Punkt gesetzt – weiteren Punkt setzen.";
            else {
                float pathLen = TerrainPlanner.PathLength(_marks);
                double swing = 0;
                int terraces = TerraceCount(o);
                foreach (var pass in _plan) foreach (var st in pass.Stations) swing += terraces * (st.Lo + st.Hi) / Dx11Viewport.SlewRate;
                double drive = _plan.Sum(p => p.Stations.Count > 1 ? TerrainPlanner.PathLength(p.Stations.Select(s => s.Pivot).ToList()) : 0) / Dx11Viewport.DriveSpeed;
                double sim = swing + drive;
                PathInfo.Text = $"{_marks.Count} Punkte, Linie {pathLen:F0} m · {_plan.Count} Durchgang/Durchgänge, {stations} Standorte, {terraces} Terrasse(n) je Schwenk\n" +
                                $"geschätzte Echtzeit ≈ {sim / 3600:F1} h (bei x{Viewport.TimeScale:F0} ≈ {sim / Viewport.TimeScale / 60:F1} min)";
            }
            RefreshOverlay();
        }

        int TerraceCount(MiningOptions o)
        {
            float high = o.Kind == CutKind.Deep ? 0 : o.HighWindow, deep = o.Kind == CutKind.High ? 0 : o.DeepWindow;
            if (o.Terraces > 0) return o.Terraces;
            return Math.Clamp((int)Math.Ceiling((high + deep) / (0.85 * o.Spec.Wheel)), 1, 4);
        }

        void RefreshOverlay()
        {
            if (_store == null) return;
            _conveyorEnabled = ConveyorEnabledCheck?.IsChecked == true;
            ReadOptions();
            PublishOverlayUiState();
            if (_simWorker != null && IsBackgroundSimActive()) {
                _simWorker.RequestOverlayRefresh();
                return;
            }
            PublishImmediateSnapshot(includeOverlay: true);
        }

        void BuildOverlayGeometryData(
            DgmTileStore store,
            bool conveyorEnabled,
            MiningOptions manualOpts,
            out List<OverlayRod> rods,
            out List<OverlayBox> boxes,
            out List<OverlaySector> sectors,
            out List<OverlayBox> volBoxes,
            out bool hasConveyorGeometry,
            out List<(List<Vector2> pts, bool isShiftable, bool isCoal)> conveyorFlights,
            out Vector3? bandverteilerPos,
            out bool hasConveyorFlow)
        {
            rods = new List<OverlayRod>();
            boxes = new List<OverlayBox>();
            sectors = new List<OverlaySector>();
            volBoxes = new List<OverlayBox>();
            hasConveyorGeometry = false;
            conveyorFlights = null;
            bandverteilerPos = null;
            hasConveyorFlow = false;
            if (store == null) return;

            var rodsRef = rods;
            Vector3 P3Store(Vector2 p, float lift) => new Vector3(p.X, p.Y, store.SampleHeight(p.X, p.Y) + lift);
            void AddLineStore(IList<Vector2> pts, float w, Vector3 col, float lift)
            {
                for (int i = 0; i + 1 < pts.Count; ++i) {
                    float len = Vector2.Distance(pts[i], pts[i + 1]);
                    int n = Math.Max(1, (int)Math.Ceiling(len / 25f));
                    for (int k = 0; k < n; ++k) {
                        var a = Vector2.Lerp(pts[i], pts[i + 1], (float)k / n);
                        var b = Vector2.Lerp(pts[i], pts[i + 1], (float)(k + 1) / n);
                        rodsRef.Add(new OverlayRod(P3Store(a, lift), P3Store(b, lift), w, col));
                    }
                }
            }

            var ui = Volatile.Read(ref _overlayUiState) ?? OverlayUiState.Empty;
            var marks = ui.Marks ?? Array.Empty<Vector2>();
            var yellow = new Vector3(1f, 0.88f, 0.1f);
            for (int i = 0; i + 1 < marks.Length; ++i)
                AddLineStore(new List<Vector2> { marks[i], marks[i + 1] }, 3.5f, yellow, 3f);
            for (int i = 0; i < marks.Length; ++i)
                boxes.Add(new OverlayBox(P3Store(marks[i], 25f), new Vector3(7, 7, 50), i == 0 ? new Vector3(0.1f, 0.8f, 0.3f) : new Vector3(0.9f, 0.15f, 0.12f)));
            var driveRoute = ui.DriveRoute;
            if (driveRoute != null) AddLineStore(driveRoute, 3.5f, new Vector3(0.1f, 0.6f, 1f), 3f);
            var rampSegment = ui.RampSegment;
            if (rampSegment != null && rampSegment.Length >= 2)
                AddLineStore(rampSegment, 5.0f, new Vector3(0.98f, 0.48f, 0.08f), 4.5f);
            var blue = new Vector3(0.35f, 0.55f, 0.95f);
            var planPasses = ui.PlanPassStations ?? Array.Empty<Station[]>();
            foreach (var passStations in planPasses) {
                var piv = passStations.Select(s => s.Pivot).ToList();
                if (piv.Count > 1) AddLineStore(piv, 2.5f, blue, 2.5f);
                int every = Math.Max(1, piv.Count / 60);
                for (int i = 0; i < piv.Count; i += every)
                    boxes.Add(new OverlayBox(P3Store(piv[i], 6f), new Vector3(6, 6, 12), new Vector3(0.4f, 0.7f, 1f)));
            }
            AppendZoneOutlineStore(rods, boxes, ui.ExcZone, new Vector3(0.15f, 0.85f, 0.95f), store);
            AppendZoneOutlineStore(rods, boxes, ui.DumpZone, new Vector3(0.35f, 0.90f, 0.45f), store);
            var certSlope = ui.CertSlope;
            if (certSlope != null) {
                var lime = new Vector3(0.25f, 0.96f, 0.35f);
                var safetyRed = new Vector3(0.95f, 0.20f, 0.16f);
                var contourGold = new Vector3(0.96f, 0.82f, 0.16f);
                foreach (var pl in certSlope.CatchLinePolylines)
                    if (pl.Count >= 2) AddLineStore(pl, 3.2f, lime, 3.2f);
                foreach (var pl in certSlope.SafetyLinePolylines)
                    if (pl.Count >= 2) AddLineStore(pl, 2.8f, safetyRed, 3.5f);
                foreach (var pl in certSlope.BenchContourPolylines)
                    if (pl.Count >= 2) AddLineStore(pl, 2.0f, contourGold, 2.5f);
            }
            if (conveyorEnabled || _auto.IsActive || _auto.HasMachines) {
                AppendConveyorAndSpreaderOverlayData(store, rods, boxes,
                    out hasConveyorGeometry, out conveyorFlights, out bandverteilerPos, out hasConveyorFlow);
            }
            AppendWaterOverlayStore(rods, boxes, store, ui);

            // Distinct palette for vertical terraces / slices (Monte Carlo & multi-slice plans)
            Vector3[] slicePalette = {
                new Vector3(0.15f, 0.80f, 0.96f), // Slice 0: cyan-blue
                new Vector3(0.20f, 0.86f, 0.56f), // Slice 1: emerald
                new Vector3(0.64f, 0.45f, 0.98f), // Slice 2: violet
                new Vector3(0.96f, 0.66f, 0.16f), // Slice 3: amber
                new Vector3(0.94f, 0.36f, 0.66f), // Slice 4: rose
            };
            var coalBenchCol = new Vector3(0.98f, 0.78f, 0.14f);
            var activeSliceCol = new Vector3(0.98f, 0.38f, 0.14f);

            void AppendSectorOutline(Vector2 piv, float axis, float lo, float hi, float rIn, float rOut, float floorZ, float topZ, Vector3 col, float radius = 0.70f)
            {
                const int arcSegs = 10;
                float aStart = axis - lo, aEnd = axis + hi;
                Vector3 prevOutTop = default, prevOutBot = default, prevInBot = default;
                for (int s = 0; s <= arcSegs; ++s) {
                    float a = aStart + (aEnd - aStart) * ((float)s / arcSegs);
                    float ca = MathF.Cos(a), sa = MathF.Sin(a);
                    var outTop = new Vector3(piv.X + ca * rOut, piv.Y + sa * rOut, topZ);
                    var outBot = new Vector3(piv.X + ca * rOut, piv.Y + sa * rOut, floorZ);
                    var inBot = new Vector3(piv.X + ca * rIn, piv.Y + sa * rIn, floorZ);
                    if (s > 0) {
                        rodsRef.Add(new OverlayRod(prevOutTop, outTop, radius, col));
                        rodsRef.Add(new OverlayRod(prevOutBot, outBot, radius * 0.85f, col));
                        rodsRef.Add(new OverlayRod(prevInBot, inBot, radius * 0.75f, col));
                    }
                    if (s == 0 || s == arcSegs) {
                        var inTop = new Vector3(piv.X + ca * rIn, piv.Y + sa * rIn, topZ);
                        rodsRef.Add(new OverlayRod(inBot, outBot, radius * 0.85f, col));
                        rodsRef.Add(new OverlayRod(inTop, outTop, radius * 0.85f, col));
                        rodsRef.Add(new OverlayRod(outBot, outTop, radius * 0.85f, col));
                    }
                    prevOutTop = outTop; prevOutBot = outBot; prevInBot = inBot;
                }
            }

            if (_auto.IsActive || _auto.HasMachines) {
                for (int exIdx = 0; exIdx < _auto.Excavators.Count; ++exIdx) {
                    var ex = _auto.Excavators[exIdx];
                    if (ex.Stations.Count == 0) continue;
                    var o = ex.Options;
                    float high = o.Kind == CutKind.Deep ? 0 : o.HighWindow;
                    float deep = o.Kind == CutKind.High ? 0 : o.DeepWindow;
                    float window = MathF.Max(2f, high + deep);
                    float tanB = MathF.Tan(o.BatterDeg * MathF.PI / 180f);
                    float rIn = (float)MiningPlan.InnerRadius(o), rOut = (float)MiningPlan.OuterRadius(o);
                    Vector3 benchCol = ex.IsCoalTargeted ? coalBenchCol : slicePalette[exIdx % slicePalette.Length];

                    int step = Math.Max(1, ex.Stations.Count / 6);
                    for (int i = 0; i < ex.Stations.Count; i += step) {
                        if (i == ex.StationIndex) continue;
                        var st = ex.Stations[i];
                        float standZ = store.SampleHeight(st.Pivot.X, st.Pivot.Y);
                        sectors.Add(new OverlaySector(st.Pivot, st.Axis, st.Lo, st.Hi, rIn, rOut, standZ - deep, window, tanB, benchCol));
                        if (i == 0 || i + step >= ex.Stations.Count)
                            AppendSectorOutline(st.Pivot, st.Axis, st.Lo, st.Hi, rIn, rOut, standZ - deep, standZ + high, benchCol, 0.55f);
                    }

                    var curSt = ex.Stations[Math.Clamp(ex.StationIndex, 0, ex.Stations.Count - 1)];
                    float curZ = store.SampleHeight(ex.Pos.X, ex.Pos.Y);
                    var floors = ex.StationTerraceFloors;
                    if (floors != null && floors.Count > 0) {
                        float baseFloor = curZ - deep;
                        for (int t = Math.Max(0, ex.TerraceIndex); t < floors.Count; ++t) {
                            float tFloor = (float)floors[t];
                            float tTop = t == 0 ? MathF.Max(tFloor + 2f, (float)ex.StationCrestZ) : (float)floors[t - 1];
                            float tWin = MathF.Max(2f, tTop - tFloor);
                            float tROut = tanB > 0.05f ? rOut + Math.Clamp((tFloor - baseFloor) / tanB, 0f, 65f) : rOut;
                            Vector3 tCol = t == ex.TerraceIndex
                                ? activeSliceCol
                                : slicePalette[(t + 1) % slicePalette.Length];
                            sectors.Add(new OverlaySector(curSt.Pivot, curSt.Axis, curSt.Lo, curSt.Hi, rIn, tROut, tFloor, tWin, tanB, tCol));
                            AppendSectorOutline(curSt.Pivot, curSt.Axis, curSt.Lo, curSt.Hi, rIn, tROut, tFloor, tTop, tCol,
                                t == ex.TerraceIndex ? 0.90f : 0.65f);
                        }
                    } else {
                        sectors.Add(new OverlaySector(curSt.Pivot, curSt.Axis, curSt.Lo, curSt.Hi, rIn, rOut, curZ - deep, window, tanB, activeSliceCol));
                        AppendSectorOutline(curSt.Pivot, curSt.Axis, curSt.Lo, curSt.Hi, rIn, rOut, curZ - deep, curZ + high, activeSliceCol, 0.85f);
                    }
                }

                foreach (var (_, _, agent, bench) in _auto.Spreaders) {
                    if (bench == null || bench.Points.Count < 2) continue;
                    var dumpCol = agent.Mode == DumpMode.Hochschuettung
                        ? new Vector3(0.25f, 0.85f, 0.35f)
                        : new Vector3(0.95f, 0.68f, 0.18f);
                    float sideSign = agent.DumpToRight ? -1f : 1f;
                    int segs = Math.Clamp((int)(bench.LengthM / 110.0), 2, 5);
                    for (int k = 0; k <= segs; ++k) {
                        double d = bench.LengthM * ((double)k / segs);
                        Vector2 p = bench.SamplePointAt(d);
                        Vector2 ahead = bench.SamplePointAt(Math.Min(bench.LengthM, d + 5.0));
                        Vector2 dir = ahead - p;
                        float hdg = dir.LengthSquared() > 1e-4f ? MathF.Atan2(dir.Y, dir.X) : agent.BswHeading;
                        float normal = hdg + sideSign * MathF.PI * 0.5f;
                        Vector2 spPos = p + new Vector2(MathF.Cos(normal), MathF.Sin(normal)) * (float)SpreaderAgent.BridgePerpOffsetM;
                        float lift = agent.Mode == DumpMode.Hochschuettung ? 8f : -4f;
                        float dumpFloor = store.SampleHeight(p.X, p.Y) + lift - 10f;
                        sectors.Add(new OverlaySector(spPos, normal, agent.SlewHalfArcRad, agent.SlewHalfArcRad,
                            35f, (float)SpreaderAgent.BoomLengthM + 20f,
                            dumpFloor, 18f, 0.45f, dumpCol));
                        if (k == 0 || k == segs)
                            AppendSectorOutline(spPos, normal, agent.SlewHalfArcRad, agent.SlewHalfArcRad,
                                35f, (float)SpreaderAgent.BoomLengthM + 20f, dumpFloor, dumpFloor + 18f, dumpCol, 0.60f);
                    }
                }
            } else if (planPasses.Length > 0 && manualOpts != null) {
                var o = manualOpts;
                float high = o.Kind == CutKind.Deep ? 0 : o.HighWindow;
                float deep = o.Kind == CutKind.High ? 0 : o.DeepWindow;
                float window = MathF.Max(2f, high + deep);
                float tanB = MathF.Tan(o.BatterDeg * MathF.PI / 180f);
                float rIn = (float)MiningPlan.InnerRadius(o), rOut = (float)MiningPlan.OuterRadius(o);
                for (int passIdx = 0; passIdx < planPasses.Length; ++passIdx) {
                    var passStations = planPasses[passIdx];
                    var passCol = slicePalette[passIdx % slicePalette.Length];
                    int step = Math.Max(1, passStations.Length / 10);
                    for (int i = 0; i < passStations.Length; i += step) {
                        var st = passStations[i];
                        float standZ = store.SampleHeight(st.Pivot.X, st.Pivot.Y);
                        sectors.Add(new OverlaySector(st.Pivot, st.Axis, st.Lo, st.Hi, rIn, rOut, standZ - deep, window, tanB, passCol));
                        if (i == 0 || i + step >= passStations.Length)
                            AppendSectorOutline(st.Pivot, st.Axis, st.Lo, st.Hi, rIn, rOut, standZ - deep, standZ + high, passCol, 0.65f);
                    }
                }
            }
        }

        void AppendZoneOutlineStore(List<OverlayRod> rods, List<OverlayBox> boxes, IReadOnlyList<Vector2> poly, Vector3 col, DgmTileStore store)
        {
            if (poly == null || poly.Count == 0 || store == null) return;
            for (int i = 0; i < poly.Count; ++i) {
                boxes.Add(new OverlayBox(new Vector3(poly[i].X, poly[i].Y, store.SampleHeight(poly[i].X, poly[i].Y) + 14f), new Vector3(8, 8, 28), col));
                if (poly.Count >= 2 && (i + 1 < poly.Count || poly.Count >= 3)) {
                    var next = poly[(i + 1) % poly.Count];
                    AddLineStoreHelper(rods, new[] { poly[i], next }, 3.2f, col, 4f, store);
                }
            }
        }

        static void AddLineStoreHelper(List<OverlayRod> rods, IList<Vector2> pts, float w, Vector3 col, float lift, DgmTileStore store)
        {
            for (int i = 0; i + 1 < pts.Count; ++i) {
                float len = Vector2.Distance(pts[i], pts[i + 1]);
                int n = Math.Max(1, (int)Math.Ceiling(len / 25f));
                for (int k = 0; k < n; ++k) {
                    var a = Vector2.Lerp(pts[i], pts[i + 1], (float)k / n);
                    var b = Vector2.Lerp(pts[i], pts[i + 1], (float)(k + 1) / n);
                    rods.Add(new OverlayRod(
                        new Vector3(a.X, a.Y, store.SampleHeight(a.X, a.Y) + lift),
                        new Vector3(b.X, b.Y, store.SampleHeight(b.X, b.Y) + lift), w, col));
                }
            }
        }

        /// <summary> the wells of the plan's water section (blue posts, selected well cyan, screen depth marker) and the drawdown permit line of the last evaluation (cyan, on the terrain) </summary>
        void AppendWaterOverlayStore(List<OverlayRod> rods, List<OverlayBox> boxes, DgmTileStore store, OverlayUiState ui)
        {
            if (store == null || ui == null) return;
            var wells = ui.Wells ?? Array.Empty<WellOverlayInfo>();
            for (int i = 0; i < wells.Length; ++i) {
                var w = wells[i];
                bool selected = i == ui.SelectedWellIndex;
                var col = selected ? new Vector3(0.2f, 0.95f, 1.0f) : new Vector3(0.1f, 0.45f, 0.95f);
                Vector2 wp = new Vector2((float)w.X, (float)w.Y);
                float surfZ = store.SampleHeight(wp.X, wp.Y);
                float headHeight = selected ? 52f : 40f;
                boxes.Add(new OverlayBox(new Vector3(wp.X, wp.Y, surfZ + headHeight * 0.5f), new Vector3(selected ? 12f : 8f, selected ? 12f : 8f, headHeight), col));
                float screenTopZ = surfZ - (float)w.ScreenTopM;
                float screenBotZ = surfZ - (float)Math.Max(w.ScreenTopM + 2.0, w.ScreenBottomM);
                rods.Add(new OverlayRod(new Vector3(wp.X, wp.Y, surfZ + 2f), new Vector3(wp.X, wp.Y, screenTopZ), 1.6f, col));
                rods.Add(new OverlayRod(new Vector3(wp.X, wp.Y, screenTopZ), new Vector3(wp.X, wp.Y, screenBotZ), 3.0f, new Vector3(0.15f, 0.85f, 0.55f)));
            }
            var gauges = ui.NrwGauges ?? Array.Empty<GaugePinInfo>();
            for (int i = 0; i < gauges.Length; ++i) {
                var g = gauges[i];
                float gx = (float)g.X, gy = (float)g.Y;
                float surfZ = store.SampleHeight(Math.Clamp(gx, 0f, (float)store.WidthMetres - 1f), Math.Clamp(gy, 0f, (float)store.HeightMetres - 1f));
                Vector3 capCol;
                if (!double.IsFinite(g.ResidualM))
                    capCol = new Vector3(0.15f, 0.92f, 0.78f); // loaded gauge, not yet solved
                else if (Math.Abs(g.ResidualM) <= 5.0)
                    capCol = new Vector3(0.18f, 0.92f, 0.35f); // green: within +/- 5 m
                else if (Math.Abs(g.ResidualM) <= 15.0)
                    capCol = new Vector3(0.96f, 0.80f, 0.16f); // amber: within +/- 15 m
                else if (g.ResidualM < 0.0)
                    capCol = new Vector3(0.20f, 0.48f, 0.98f); // blue: model head too low
                else
                    capCol = new Vector3(0.96f, 0.24f, 0.16f); // red: model head too high
                float mastH = 85f;
                rods.Add(new OverlayRod(new Vector3(gx, gy, (float)g.ObservedHeadZ), new Vector3(gx, gy, surfZ + mastH), 3.5f, new Vector3(0.85f, 0.92f, 0.96f)));
                boxes.Add(new OverlayBox(new Vector3(gx, gy, surfZ + mastH + 14f), new Vector3(26f, 26f, 28f), capCol));
            }
            if (ui.WaterContour == null) return;
            var cyan = new Vector3(0.1f, 0.9f, 0.95f);
            foreach (var seg in ui.WaterContour)
                AddLineStoreHelper(rods, new List<Vector2> { new Vector2(seg[0], seg[1]), new Vector2(seg[2], seg[3]) }, 4f, cyan, 4f, store);
        }

        void AddLine(List<OverlayRod> rods, IList<Vector2> pts, float w, Vector3 col, float lift)
        {
            for (int i = 0; i + 1 < pts.Count; ++i) {
                float len = Vector2.Distance(pts[i], pts[i + 1]);
                int n = Math.Max(1, (int)Math.Ceiling(len / 25f));
                for (int k = 0; k < n; ++k) {
                    var a = Vector2.Lerp(pts[i], pts[i + 1], (float)k / n);
                    var b = Vector2.Lerp(pts[i], pts[i + 1], (float)(k + 1) / n);
                    rods.Add(new OverlayRod(P3(a, lift), P3(b, lift), w, col));
                }
            }
        }

        // ------------------------------------------------------------------ execution

        async void Execute_Click(object sender, RoutedEventArgs e)
        {
            if (_running || _store == null) return;
            if (_mode != Mode.Path || _plan.Count == 0) { Say("Erst im Modus „Pfad markieren“ mindestens zwei Punkte setzen."); return; }
            await RunPlanAsync(ReadOptions());
        }

        void Stop_Click(object sender, RoutedEventArgs e)
        {
            CancelDriveSearch();
            _cancel = true;
            Viewport.AbortMotion();
        }

        async Task RunPlanAsync(MiningOptions o)
        {
            if (_running) return;
            using (AcquireSimExclusive()) {
                if (_auto.HasMachines && !_auto.IsActive) {
                    _auto.Clear();
                    RebuildDumpConveyor();
                }
                if (ConveyorEnabledCheck?.IsChecked == true && _marks.Count >= 2)
                    RebuildDumpConveyor();
            }
            _running = true; _cancel = false;
            double removed = 0; int done = 0, total = _plan.Sum(p => p.Stations.Count);
            try {
                foreach (var pass in _plan) {
                    if (_cancel || pass.Stations.Count == 0) break;
                    var first = pass.Stations[0];
                    var cur = new Vector2((float)Viewport.ExcX, (float)Viewport.ExcY);
                    List<Vector2> route;
                    if (Vector2.Distance(cur, first.Pivot) > 3f) {
                        bool usedRamp;
                        List<Vector2> rampSeg;
                        string msg;
                        using (AcquireSimExclusive())
                            route = TerrainPlanner.PlanWithRamp(_store, cur, first.Pivot, (float)SlopeSlider.Value, out usedRamp, out rampSeg, out msg);
                        if (route == null) { Say(msg); break; }
                        _rampSegment = usedRamp ? rampSeg : null;
                    } else { route = new List<Vector2> { cur, first.Pivot }; _rampSegment = null; }
                    _driveRoute = route; RefreshOverlay();
                    Say($"{pass.Name}: approach ({TerrainPlanner.PathLength(route):F0} m) ...");
                    if (!await Viewport.DriveAlongAsync(route, first.TravelHeading, false, Lapse())) break;
                    _driveRoute = null; _rampSegment = null; RefreshOverlay();

                    for (int i = 0; i < pass.Stations.Count; ++i) {
                        if (_cancel) break;
                        var st = pass.Stations[i];
                        if (i > 0) {
                            var c2 = new Vector2((float)Viewport.ExcX, (float)Viewport.ExcY);
                            if (!await Viewport.DriveAlongAsync(new List<Vector2> { c2, st.Pivot }, null, true)) break;
                        }
                        Say($"{pass.Name}: Standort {i + 1}/{pass.Stations.Count} – Schwenkbetrieb ({done}/{total} gesamt, {removed:N0} m³)");
                        double r = await CutAtStationAsync(st, o);
                        if (r < 0) break;
                        removed += r; ++done;
                    }
                }
            } finally {
                _running = false; _driveRoute = null;
                PublishImmediateSnapshot(includeOverlay: true);
                Say(_cancel ? $"Gestoppt nach {done} Standorten, {removed:N0} m³." : $"Fertig: {done} Standorte, {removed:N0} m³ abgetragen.");
            }
        }

        async Task<double> CutAtStationAsync(Station st, MiningOptions o)
        {
            float axisRel = Wrap(st.Axis - Viewport.ExcYaw);
            var segs = BuildSwings(axisRel, st, o);
            if (!await Viewport.PlaySwingsAsync(segs)) return -1;
            using (AcquireSimExclusive()) {
                double standZ = _store.SampleHeight(Viewport.ExcX, Viewport.ExcY);
                double high = o.Kind == CutKind.Deep ? 0 : o.HighWindow;
                double deep = o.Kind == CutKind.High ? 0 : o.DeepWindow;
                double floor = standZ - deep, window = Math.Max(2.0, high + deep);
                double[] before = (double[])_store.RemovedByClass.Clone();
                var touched = _store.Carve(Viewport.ExcX, Viewport.ExcY, st.Axis, st.Lo, st.Hi, MiningPlan.ClearanceRadius(o), MiningPlan.OuterRadius(o),
                    floor, window, Math.Tan(o.BatterDeg * Math.PI / 180.0), out double removed);
                var all = new HashSet<int>(touched);
                if (ConveyorEnabledCheck?.IsChecked == true && removed > 0.1) {
                    double[] delta = new double[before.Length];
                    for (int i = 0; i < delta.Length; ++i) delta[i] = Math.Max(0.0, _store.RemovedByClass[i] - before[i]);
                    // sample the coal quality where the wheel cut (volume centroid of the swept ring sector), not at the machine's stand
                    (double cal, double ash, double sul)? assay = null;
                    if (delta.Length > 3 && delta[3] > 0.01) {
                        var (wx, wy, wz) = AutoExcavatorUnit.WheelPoint(new System.Numerics.Vector2((float)Viewport.ExcX, (float)Viewport.ExcY),
                            st.Axis + 0.5 * (st.Hi - st.Lo), MiningPlan.ClearanceRadius(o), MiningPlan.OuterRadius(o), floor, window);
                        assay = ResolveCoalAssayAt(wx, wy, wz);
                    }
                    _conveyor.EnqueueCut(delta, null, null, assay?.cal, assay?.ash, assay?.sul);
                } else {
                    _store.NoteRemovedWithoutBelt(removed);
                }
                if (!(ConveyorEnabledCheck?.IsChecked == true && removed > 0.1) && DumpCheck.IsChecked == true && removed > 50) {
                    // loose material (swell 1.25) piled behind the machine, opposite to the face
                    double bx = Viewport.ExcX - Math.Cos(st.Axis) * 95.0, by = Viewport.ExcY - Math.Sin(st.Axis) * 95.0;
                    foreach (int t in _store.DumpHeap(bx, by, removed * 1.25, Math.Tan(35.0 * Math.PI / 180.0), out _)) all.Add(t);
                }
                _simWorker?.DiscardPendingTileSlices();
                Viewport.UpdateTileSlices(all.ToList());
                PublishImmediateSnapshot();
                return removed;
            }
        }

        List<SwingSeg> BuildSwings(float axisRel, Station st, MiningOptions o)
        {
            const float PitchRate = 0.01f;   // rad/s boom luffing
            float Rw = (float)o.Spec.Wheel * 0.5f;
            float boomLen = MathF.Sqrt(MathF.Pow((float)o.Spec.Reach - 4f, 2) + MathF.Pow(30f - (Rw + 1f), 2));
            int n = TerraceCount(o);
            float high = o.Kind == CutKind.Deep ? 0 : o.HighWindow, deep = o.Kind == CutKind.High ? 0 : o.DeepWindow;
            float window = Math.Max(2f, high + deep);
            var pitches = new List<float>();
            for (int k = 0; k < n; ++k) {
                float centre = -deep + (k + 0.5f) * window / n;         // wheel centre height relative to the standing level
                float delta = centre - (Rw + 1f);
                pitches.Add(-MathF.Asin(Math.Clamp(delta / boomLen, -0.6f, 0.6f)));
            }
            if (o.TopDown) pitches.Reverse();

            float a0 = axisRel - st.Lo, a1 = axisRel + st.Hi;
            float cur = Viewport.ExcSlew, curP = Viewport.ExcBoomPitch;
            bool startLow = MathF.Abs(cur - a0) <= MathF.Abs(cur - a1);
            float startA = startLow ? a0 : a1;
            var segs = new List<SwingSeg>();
            float Secs(float dSlew, float dPitch, float slewRate) => MathF.Max(1f, MathF.Max(MathF.Abs(dSlew) / slewRate, MathF.Abs(dPitch) / PitchRate));

            segs.Add(new SwingSeg { SlewFrom = cur, SlewTo = startA, PitchFrom = curP, PitchTo = pitches[0], Seconds = Secs(startA - cur, pitches[0] - curP, Dx11Viewport.SlewRate * 2f), Cutting = false });
            float pos = startA; bool fromLow = startLow;
            for (int k = 0; k < n; ++k) {
                float target = fromLow ? a1 : a0;
                segs.Add(new SwingSeg { SlewFrom = pos, SlewTo = target, PitchFrom = pitches[k], PitchTo = pitches[k], Seconds = Secs(target - pos, 0, Dx11Viewport.SlewRate), Cutting = true });
                pos = target;
                if (k < n - 1) {
                    if (o.BothDirections) {
                        segs.Add(new SwingSeg { SlewFrom = pos, SlewTo = pos, PitchFrom = pitches[k], PitchTo = pitches[k + 1], Seconds = Secs(0, pitches[k + 1] - pitches[k], 1f), Cutting = false });
                        fromLow = !fromLow;
                    } else {
                        segs.Add(new SwingSeg { SlewFrom = pos, SlewTo = startA, PitchFrom = pitches[k], PitchTo = pitches[k + 1], Seconds = Secs(startA - pos, pitches[k + 1] - pitches[k], Dx11Viewport.SlewRate * 2f), Cutting = false });
                        pos = startA;
                    }
                }
            }
            segs.Add(new SwingSeg { SlewFrom = pos, SlewTo = axisRel, PitchFrom = pitches[n - 1], PitchTo = 0, Seconds = Secs(axisRel - pos, pitches[n - 1], Dx11Viewport.SlewRate * 2f), Cutting = false });
            return segs;
        }

        // ------------------------------------------------------------------ UI events

        void Mode_Changed(object sender, RoutedEventArgs e)
        {
            if (!_init) return;
            _mode = ModeSingle.IsChecked == true ? Mode.Single
                : ModePath.IsChecked == true ? Mode.Path
                : ModeDump.IsChecked == true ? Mode.Dump
                : ModeExcZone.IsChecked == true ? Mode.ExcZone
                : ModeDumpZone.IsChecked == true ? Mode.DumpZone
                : ModeWell.IsChecked == true ? Mode.Well
                : ModeSlopeInspect?.IsChecked == true ? Mode.SlopeInspect
                : ModePlaceExcavator?.IsChecked == true ? Mode.PlaceExcavator
                : ModePlaceSpreader?.IsChecked == true ? Mode.PlaceSpreader
                : Mode.Drive;
            if (_store != null) Say(_mode switch {
                Mode.Drive => "Fahren: Klick ins Gelände – der Bagger fährt auf befahrbaren Wegen (Steigungsgrenze) dorthin, ohne zu schneiden.",
                Mode.Single => "Einzelschnitt: Klick auf die Böschung – der Bagger stellt sich parallel auf, schwenkt und schneidet einen Block.",
                Mode.Dump => "Kippstrosse setzen: Punkte entlang der Kippenseite setzen (ab 2 Punkten entsteht das Kippstrossenband).",
                Mode.ExcZone => "Abbau-Umring setzen: Eckpunkte (mind. 3) für das gewünschte Abbaugebiet im Gelände anklicken.",
                Mode.DumpZone => "Kipp-Umring setzen: Eckpunkte (mind. 3) für das gewünschte Verkippungsgebiet im Gelände anklicken.",
                Mode.Well => "Well mode: click terrain to place a well, or drag an existing well to move it.",
                Mode.SlopeInspect => UiStrings.Get("ModeSlopeInspect"),
                Mode.PlaceExcavator => UiStrings.Get("ModePlaceExcavator"),
                Mode.PlaceSpreader => UiStrings.Get("ModePlaceSpreader"),
                _ => "Pfad: Punkte entlang der Böschung setzen, Verfahren wählen, dann „Ausführen“."
            });
        }

        // ------------------------------------------------------------------ conveyor & spreader

        void Viewport_OnFrameTick(float sdt)
        {
            if (_store == null) return;
            if (SubsurfaceCheck.IsChecked == true && !ReferenceEquals(_subsurfaceFor, _store)) Subsurface_Changed(null, null); // new terrain loaded while the x-ray view is on
            if (SectionCheck.IsChecked == true && !ReferenceEquals(_sectionFor, _store)) Section_Changed(null, null);       // same for the section curtain
            RefreshGroundCut();

            float baseScale = MathF.Max(1f, Viewport.TimeScale);
            float timeScale = Viewport.EgoControlActive ? MathF.Max(1f, _egoFunSpeedScale) : baseScale;
            float realDt = sdt / baseScale;
            _requestedTimeScale = timeScale;
            if (Viewport.EgoControlActive) {
                var manualInput = Viewport.BuildManualControlInput(_egoWheelOn, 1f, _egoIgnoreBreakdowns, _egoReallyFunMode);
                PublishManualInputToWorker(manualInput);
                if (_egoEngine.IsActive && _store.LatestHeightSnapshot != null) {
                    // the sim worker owns the store and publishes the snapshot; the UI thread only reads the latest one (capturing here would race the worker's writes)
                    var hSnap = _store.LatestHeightSnapshot;
                    var livePose = _egoEngine.StepFrame(realDt, _egoFunSpeedScale, manualInput, hSnap);
                    Viewport.SetLiveEgoPose(livePose, hSnap);
                    Viewport.SetPendingEgoSweeps(_egoEngine.GetPendingOverlaySweeps());
                    ShowEgoReason(livePose);
                }
            }
            Volatile.Write(ref _heroPose, new HeroExcavatorPose((float)Viewport.ExcX, (float)Viewport.ExcY, Viewport.ExcYaw));

            // Feed frame timing to the background simulation worker (non-blocking, microseconds)
            _simWorker?.NotifyRenderFrame(realDt, timeScale);

            // Upload up to 12 precomputed tile slices per frame from the worker (zero live-store reads on render thread)
            if (_simWorker != null) {
                int uploaded = 0;
                while (uploaded < 12 && _simWorker.TryDequeueTileSlice(out var slice)) {
                    Viewport.UploadPreparedTileSlice(slice);
                    _simWorker.RecycleTileSlice(slice);
                    uploaded++;
                }

                // Apply latest machine poses snapshot (never blocks)
                var snap = _simWorker.LatestSnapshot;
                if (snap != null && snap.Version > _appliedSimVersion) {
                    _appliedSimVersion = snap.Version;
                    if (snap.HasTerrain && snap.Excavators != null)
                        Viewport.SetMachinePoses(snap.ShowHeroExcavator, snap.Excavators, snap.Spreaders, snap.Hoppers, snap.Bridges);
                }

                // Apply latest overlay snapshot from its independent atomic slot (never dropped by newer pose snapshots)
                var ov = _simWorker.LatestOverlay;
                if (ov != null && ov.OverlayVersion > _appliedOverlayVersion) {
                    _appliedOverlayVersion = ov.OverlayVersion;
                    ApplyOverlaySnapshotToViewport(ov);
                }

                // Apply latest batched UV-atlas exact-cut snapshot from CutAtlasWorker (non-blocking volatile read, epoch-checked)
                var cutSnap = _cutAtlasWorker?.LatestSnapshot;
                long curAtlasEpoch = _cutAtlasWorker?.Epoch ?? -1;
                if (cutSnap != null && cutSnap.Epoch == curAtlasEpoch
                    && (cutSnap.Epoch != _appliedCutAtlasEpoch || cutSnap.Version > _appliedCutAtlasVersion)) {
                    _appliedCutAtlasEpoch = cutSnap.Epoch;
                    _appliedCutAtlasVersion = cutSnap.Version;
                    Viewport.ApplyCutAtlasSnapshot(cutSnap);
                }

                // Refresh UI telemetry strictly from the worker's published snapshot (~5 Hz)
                _uiTelemetryTimer += realDt;
                if (_uiTelemetryTimer >= 0.20) {
                    _uiTelemetryTimer = 0.0;
                    ApplySnapshotTelemetryToUi(snap);
                }
            }
        }

        void RebuildDumpConveyor()
        {
            using (AcquireSimExclusive()) {
                if (_store == null) return;
                var exc = new Vector2((float)Viewport.ExcX, (float)Viewport.ExcY);
                bool faceOnRight = SideCombo == null || SideCombo.SelectedIndex == 0;
                _conveyor.BuildTopology(_store, exc, _dumpMarks, benchLine: _marks.Count >= 2 ? _marks : null, faceOnRight: faceOnRight);
                _conveyor.UpdateExcavatorTail(_store, exc, Viewport.ExcYaw);
                ApplySpreaderParams();
                _spreader.ResetToConveyor(_store, _conveyor.DumpBenchSegment);
                _conveyor.UpdateBswAndSpreader(_store, _spreader.BswPos, _spreader.Pos);
                PublishImmediateSnapshot();
            }
        }

        void ApplySpreaderParams()
        {
            if (DumpModeCombo == null) return;
            _conveyorEnabled = ConveyorEnabledCheck?.IsChecked == true;
            _spreader.Mode = (DumpMode)Math.Clamp(DumpModeCombo.SelectedIndex, 0, 2);
            _spreader.TargetLiftM = DumpLiftSlider.Value;
            _spreader.SlewHalfArcRad = (float)DumpArcSlider.Value * MathF.PI / 180f;
            _spreader.DumpToRight = DumpSideCheck.IsChecked == true;
        }

        void UpdateConveyorStatus()
        {
            var snap = _simWorker?.LatestSnapshot;
            if (ConveyorStatusText != null && snap?.ConveyorStatusText != null)
                ConveyorStatusText.Text = snap.ConveyorStatusText;
        }

        void AppendConveyorAndSpreaderOverlayData(
            DgmTileStore store,
            List<OverlayRod> rods,
            List<OverlayBox> boxes,
            out bool hasConveyorGeometry,
            out List<(List<Vector2> pts, bool isShiftable, bool isCoal)> flights,
            out Vector3? bvPos,
            out bool hasFlow)
        {
            if (store == null || _conveyor.Segments.Count == 0) {
                hasConveyorGeometry = false;
                flights = null;
                bvPos = null;
                hasFlow = false;
                return;
            }
            Vector3 P3Store(Vector2 p, float lift) => new Vector3(p.X, p.Y, store.SampleHeight(p.X, p.Y) + lift);
            flights = new List<(List<Vector2> pts, bool isShiftable, bool isCoal)>();

            foreach (var seg in _conveyor.Segments) {
                // Connecting bridges are rendered in 3D via Dx11Viewport._bridgeVB instead of conveyor flights
                if (seg.From == seg.To && (seg.Name.StartsWith("Beladegeraet") || seg.Name.StartsWith("BSW ->")))
                    continue;
                flights.Add((seg.Points.ToList(), seg.IsShiftable, seg.IsCoalBranch));
                foreach (var pkt in seg.Packets) {
                    Vector2 p = seg.SamplePointAt(pkt.DistanceM);
                    var pCol = pkt.MaterialClass == 3 ? new Vector3(0.08f, 0.08f, 0.10f) : new Vector3(0.85f, 0.62f, 0.22f);
                    boxes.Add(new OverlayBox(P3Store(p, 4.5f), new Vector3(5.5f, 5.5f, 3.5f), pCol));
                }
            }
            bvPos = _conveyor.Bandverteiler != null
                ? new Vector3(_conveyor.Bandverteiler.Position.X, _conveyor.Bandverteiler.Position.Y, store.SampleHeight(_conveyor.Bandverteiler.Position.X, _conveyor.Bandverteiler.Position.Y))
                : null;
            hasFlow = (_auto.IsActive || _running) && (_conveyor.OverburdenInTransitBankM3 + _conveyor.CoalInTransitBankM3 > 0.01 || _spreader.PendingBankM3 > 0.01);
            hasConveyorGeometry = true;

            // Drive & tension/tail stations on fixed Strossenbaender & Kippstrossenbaender + transfer towers (Uebergabestationen)
            foreach (var bench in _conveyor.FaceBenchByExcavatorId.Values) {
                if (bench.Points.Count < 2) continue;
                boxes.Add(new OverlayBox(P3Store(bench.Points[0], 5f), new Vector3(12f, 9f, 10f), new Vector3(0.32f, 0.35f, 0.40f)));
                Vector2 drv = bench.Points[bench.Points.Count - 1];
                boxes.Add(new OverlayBox(P3Store(drv, 6.5f), new Vector3(14f, 12f, 13f), new Vector3(0.95f, 0.62f, 0.10f)));
            }
            foreach (var dump in _conveyor.DumpBenchBySpreaderId.Values) {
                if (dump.Points.Count < 2) continue;
                boxes.Add(new OverlayBox(P3Store(dump.Points[0], 5f), new Vector3(12f, 9f, 10f), new Vector3(0.32f, 0.35f, 0.40f)));
                boxes.Add(new OverlayBox(P3Store(dump.Points[dump.Points.Count - 1], 5f), new Vector3(12f, 9f, 10f), new Vector3(0.32f, 0.35f, 0.40f)));
            }
            foreach (var ts in _conveyor.TransferStations) {
                boxes.Add(new OverlayBox(P3Store(ts, 5f), new Vector3(11f, 11f, 10f), new Vector3(0.32f, 0.35f, 0.40f)));
                boxes.Add(new OverlayBox(P3Store(ts, 11f), new Vector3(7f, 7f, 4f), new Vector3(0.92f, 0.56f, 0.14f)));
            }

            // Coal bunker / power plant feed
            if (_conveyor.CoalBunker != null) {
                var cb = _conveyor.CoalBunker.Position;
                boxes.Add(new OverlayBox(P3Store(cb, 12f), new Vector3(36f, 22f, 24f), new Vector3(0.14f, 0.14f, 0.17f)));
                boxes.Add(new OverlayBox(P3Store(cb, 25f), new Vector3(30f, 14f, 4f), new Vector3(0.9f, 0.72f, 0.1f)));
            }

            // Keep yellow planned bench lines and parked auto machines visible even when paused/stopped
            bool hasAutoFleet = _auto.IsActive || _auto.HasMachines;
            if (hasAutoFleet) {
                foreach (var ex in _auto.Excavators)
                    if (ex.BenchLine.Count >= 2)
                        AddLineStoreHelper(rods, ex.BenchLine, 2.0f, new Vector3(0.95f, 0.85f, 0.2f), 2.0f, store);
            }
        }

        void UpdateMachinePoses()
        {
            if (_store == null) return;
            PublishImmediateSnapshot();
        }

        void UpdateAutoStatus()
        {
            var snap = _simWorker?.LatestSnapshot;
            if (AutoStatusText != null && snap != null && snap.IsAutoActive && !string.IsNullOrEmpty(snap.AutoStatusText))
                AutoStatusText.Text = snap.AutoStatusText;
        }

        void AutoStart_Click(object sender, RoutedEventArgs e)
        {
            if (_store == null) { Say("Bitte zuerst das Gelände laden."); return; }
            if (_running) Stop_Click(sender, e);
            int nExc = (int)AutoExcCountSlider.Value;
            int nSp = (int)AutoSpreaderCountSlider.Value;
            string msg;
            using (AcquireSimExclusive()) {
                _simWorker?.ClearError();
                msg = _auto.BuildAndStart(_store, _conveyor, nExc, nSp, ReadOptions());
                PublishImmediateSnapshot(includeOverlay: true);
            }
            Say(msg);
        }

        void SemiAutoStart_Click(object sender, RoutedEventArgs e)
        {
            if (_store == null) { Say("Bitte zuerst das Gelände laden."); return; }
            if (_excZone.Count < 3 && _dumpZone.Count < 3) {
                Say("Für den Halbautomatik-Modus mindestens 3 Eckpunkte für Abbau- oder Kipp-Umring setzen.");
                return;
            }
            if (_running) Stop_Click(sender, e);
            int nExc = (int)AutoExcCountSlider.Value;
            int nSp = (int)AutoSpreaderCountSlider.Value;
            string msg;
            using (AcquireSimExclusive()) {
                _simWorker?.ClearError();
                msg = _auto.BuildAndStart(_store, _conveyor, nExc, nSp, ReadOptions(), _excZone, _dumpZone);
                PublishImmediateSnapshot(includeOverlay: true);
            }
            Say(msg);
        }

        void OptimizeCoal_Click(object sender, RoutedEventArgs e)
        {
            if (_store == null) { Say("Bitte zuerst das Gelände laden."); return; }
            if (_running) Stop_Click(sender, e);
            int nExc = (int)AutoExcCountSlider.Value;
            int nSp = (int)AutoSpreaderCountSlider.Value;
            var ez = _excZone.Count >= 3 ? _excZone : null;
            var dz = _dumpZone.Count >= 3 ? _dumpZone : null;
            string msg;
            using (AcquireSimExclusive()) {
                _simWorker?.ClearError();
                var opt = SliceOptimizer.Optimize(_store, nExc, ReadOptions(), rollouts: 80, excZone: ez);
                msg = _auto.StartOptimized(_store, _conveyor, opt, nSp, dz);
                PublishImmediateSnapshot(includeOverlay: true);
            }
            Say(msg);
        }

        void ClearZones_Click(object sender, RoutedEventArgs e)
        {
            _excZone.Clear();
            _dumpZone.Clear();
            UpdateZoneInfo();
            RefreshOverlay();
        }

        void UpdateZoneInfo()
        {
            if (ZoneInfoText != null)
                ZoneInfoText.Text = UiStrings.Format("ZoneInfoFmt", _excZone.Count, _dumpZone.Count);
        }

        void AppendZoneOutline(List<OverlayRod> rods, List<OverlayBox> boxes, IReadOnlyList<Vector2> poly, Vector3 col)
        {
            if (poly == null || poly.Count == 0) return;
            for (int i = 0; i < poly.Count; ++i) {
                boxes.Add(new OverlayBox(P3(poly[i], 14f), new Vector3(8, 8, 28), col));
                if (poly.Count >= 2 && (i + 1 < poly.Count || poly.Count >= 3)) {
                    var next = poly[(i + 1) % poly.Count];
                    AddLine(rods, new[] { poly[i], next }, 3.2f, col, 4f);
                }
            }
        }

        void AutoStop_Click(object sender, RoutedEventArgs e)
        {
            _scanCancel = true;
            using (AcquireSimExclusive()) {
                _auto.Stop();
                if (AutoStatusText != null) AutoStatusText.Text = UiStrings.Current == UiLanguage.De ? "Auto-Betrieb pausiert (Geräte auf Strossen geparkt)." : "Auto mode paused (machines parked on benches).";
                PublishImmediateSnapshot(includeOverlay: true);
            }
        }

        void ConveyorParam_Changed(object sender, RoutedEventArgs e)
        {
            if (!_init) return;
            using (AcquireSimExclusive()) {
                ApplySpreaderParams();
                if (_store != null) {
                    _spreader.SyncPoseFromBsw(_store, _conveyor.DumpBenchSegment);
                    _conveyor.UpdateBswAndSpreader(_store, _spreader.BswPos, _spreader.Pos);
                    PublishImmediateSnapshot(includeOverlay: true);
                }
            }
        }

        void ShiftConveyor_Click(object sender, RoutedEventArgs e)
        {
            if (_store == null || _running) return;
            using (AcquireSimExclusive()) {
                float offset = DumpSideCheck.IsChecked == true ? -30f : 30f;
                _conveyor.ShiftDumpConveyor(_store, offset);
                _spreader.RefreshBenchPlanum(_store, _conveyor.DumpBenchSegment);
                _spreader.SyncPoseFromBsw(_store, _conveyor.DumpBenchSegment);
                _conveyor.UpdateBswAndSpreader(_store, _spreader.BswPos, _spreader.Pos);
                PublishImmediateSnapshot(includeOverlay: true);
            }
            Say("Kippstrossenband um 30 m gerückt (Bandrücken).");
        }

        void ClearDump_Click(object sender, RoutedEventArgs e)
        {
            if (_running) return;
            using (AcquireSimExclusive()) {
                _dumpMarks.Clear();
                RebuildDumpConveyor();
                PublishImmediateSnapshot(includeOverlay: true);
            }
        }

        void Param_Changed(object sender, RoutedEventArgs e)
        {
            if (!_init) return;
            UpdateSliderLabels();
            UpdateMethodInfo();
            if (_mode == Mode.Path && _marks.Count >= 2) RebuildPlan();
        }

        void SliderLabel_ValueChanged(object sender, RoutedPropertyChangedEventArgs<double> e)
        {
            if (_init) UpdateSliderLabels();
        }

        void LanguageToggle_Click(object sender, RoutedEventArgs e)
        {
            ApplyLanguage(UiStrings.Current == UiLanguage.En ? UiLanguage.De : UiLanguage.En);
        }

        void UiZoomOut_Click(object sender, RoutedEventArgs e) => ApplyUiScale(_uiScale - 0.10);

        void UiZoomIn_Click(object sender, RoutedEventArgs e) => ApplyUiScale(_uiScale + 0.10);

        void ApplyUiScale(double scale)
        {
            _uiScale = Math.Clamp(Math.Round(scale, 2), 0.85, 1.50);
            if (UiScaleTransform != null) {
                UiScaleTransform.ScaleX = _uiScale;
                UiScaleTransform.ScaleY = _uiScale;
            }
            if (HudScaleTransform != null) {
                HudScaleTransform.ScaleX = _uiScale;
                HudScaleTransform.ScaleY = _uiScale;
            }
        }

        void SidebarToggle_Click(object sender, RoutedEventArgs e)
        {
            _sidebarVisible = !_sidebarVisible;
            if (_sidebarVisible) {
                if (SidebarHost != null) SidebarHost.Visibility = Visibility.Visible;
                if (SidebarSplitter != null) SidebarSplitter.Visibility = Visibility.Visible;
                if (SidebarColumn != null) {
                    SidebarColumn.MinWidth = 340;
                    SidebarColumn.Width = new GridLength(Math.Clamp(_savedSidebarWidth, 340, 780));
                }
            } else {
                if (SidebarColumn != null) {
                    if (SidebarColumn.ActualWidth >= 340) _savedSidebarWidth = SidebarColumn.ActualWidth;
                    SidebarColumn.MinWidth = 0;
                    SidebarColumn.Width = new GridLength(0);
                }
                if (SidebarHost != null) SidebarHost.Visibility = Visibility.Collapsed;
                if (SidebarSplitter != null) SidebarSplitter.Visibility = Visibility.Collapsed;
            }
            if (SidebarToggleBtn != null)
                SidebarToggleBtn.Content = UiStrings.Get(_sidebarVisible ? "SidebarHideBtn" : "SidebarShowBtn");
        }

        void LegendToggle_Changed(object sender, RoutedEventArgs e)
        {
            if (LegendPanel != null)
                LegendPanel.Visibility = LegendToggleBtn?.IsChecked == true ? Visibility.Visible : Visibility.Collapsed;
        }

        void UpdateSliderLabels()
        {
            if (!_init) return;
            if (AutoExcCountText != null) AutoExcCountText.Text = UiStrings.Format("AutoExcCountFmt", AutoExcCountSlider.Value);
            if (AutoSpreaderCountText != null) AutoSpreaderCountText.Text = UiStrings.Format("AutoSpreaderCountFmt", AutoSpreaderCountSlider.Value);
            if (VolumeAlphaLabelText != null && VolumeAlphaSlider != null) VolumeAlphaLabelText.Text = UiStrings.Format("VolumeAlphaFmt", VolumeAlphaSlider.Value);
            if (SweepLabelText != null) SweepLabelText.Text = UiStrings.Format("SweepFmt", SweepSlider.Value);
            if (DepthLabelText != null) DepthLabelText.Text = UiStrings.Format("DepthFmt", DepthSlider.Value);
            if (BatterLabelText != null) BatterLabelText.Text = UiStrings.Format("BatterFmt", BatterSlider.Value);
            if (HighLabelText != null) HighLabelText.Text = UiStrings.Format("HighFmt", HighSlider.Value);
            if (DeepLabelText != null) DeepLabelText.Text = UiStrings.Format("DeepFmt", DeepSlider.Value);
            if (SlicesLabelText != null) SlicesLabelText.Text = UiStrings.Format("SlicesFmt", SlicesSlider.Value);
            if (TerraceLabelText != null) TerraceLabelText.Text = UiStrings.Format("TerraceFmt", TerraceSlider.Value);
            if (DumpLiftLabelText != null) DumpLiftLabelText.Text = UiStrings.Format("DumpLiftFmt", DumpLiftSlider.Value);
            if (DumpArcLabelText != null) DumpArcLabelText.Text = UiStrings.Format("DumpArcFmt", DumpArcSlider.Value);
            if (MaxSlopeLabelText != null) MaxSlopeLabelText.Text = UiStrings.Format("MaxSlopeFmt", SlopeSlider.Value);
            if (MinRadiusLabelText != null) MinRadiusLabelText.Text = UiStrings.Format("MinRadiusFmt", RadiusSlider.Value);
            if (TimeScaleLabelText != null) TimeScaleLabelText.Text = UiStrings.Format("TimeScaleFmt", TimeSlider.Value);
            if (TimelapseDurLabelText != null) TimelapseDurLabelText.Text = UiStrings.Format("TimelapseDurFmt", TimelapseSlider.Value);
            if (PitLakeYearLabelText != null && PitLakeYearSlider != null) PitLakeYearLabelText.Text = UiStrings.Format("PitLakeYearFmt", PitLakeYearSlider.Value);
        }

        void ApplyLanguage(UiLanguage lang)
        {
            UiStrings.Current = lang;
            Title = UiStrings.Get("WindowTitle");
            if (HeaderTitleText != null) HeaderTitleText.Text = UiStrings.Get("HeaderTitle");
            if (HeaderSubtitleText != null) HeaderSubtitleText.Text = UiStrings.Get("HeaderSubtitle");
            if (LanguageToggleBtn != null) {
                LanguageToggleBtn.Content = UiStrings.Get("LangBtnEn");
                LanguageToggleBtn.ToolTip = UiStrings.Get("LangTooltip");
            }
            if (UiZoomInBtn != null) UiZoomInBtn.ToolTip = UiStrings.Get("UiZoomInTip");
            if (UiZoomOutBtn != null) UiZoomOutBtn.ToolTip = UiStrings.Get("UiZoomOutTip");
            if (SidebarToggleBtn != null) SidebarToggleBtn.Content = UiStrings.Get(_sidebarVisible ? "SidebarHideBtn" : "SidebarShowBtn");
            if (TabTerrain != null) TabTerrain.Header = UiStrings.Get("TabTerrain");
            if (TabMining != null) TabMining.Header = UiStrings.Get("TabMining");
            if (TabGeotech != null) TabGeotech.Header = UiStrings.Get("TabGeotech");
            if (TabDeposit != null) TabDeposit.Header = UiStrings.Get("TabDeposit");
            if (TabBalance != null) TabBalance.Header = UiStrings.Get("TabBalance");
            if (KpiExcavatedLabel != null) KpiExcavatedLabel.Text = UiStrings.Get("KpiExcavated");
            if (KpiCoalLabel != null) KpiCoalLabel.Text = UiStrings.Get("KpiCoal");
            if (KpiSpoilLabel != null) KpiSpoilLabel.Text = UiStrings.Get("KpiSpoil");
            if (KpiBeltLabel != null) KpiBeltLabel.Text = UiStrings.Get("KpiBelt");

            if (TerrainExpander != null) TerrainExpander.Header = UiStrings.Get("TerrainExpander");
            if (RegionItem6 != null) RegionItem6.Content = UiStrings.Get("Region6");
            if (RegionItem10 != null) RegionItem10.Content = UiStrings.Get("Region10");
            if (RegionItem20 != null) RegionItem20.Content = UiStrings.Get("Region20");
            if (LoadNrwBtn != null) LoadNrwBtn.Content = UiStrings.Get("LoadTerrainBtn");
            if (OpenGeoTiffBtn != null) OpenGeoTiffBtn.Content = UiStrings.Get("OpenGeoTiffBtn");
            if (ShaderLabelText != null) ShaderLabelText.Text = UiStrings.Get("ShaderLabel");
            if (ViewModeItem0 != null) ViewModeItem0.Content = UiStrings.Get("ShaderStrata");
            if (ViewModeItem1 != null) ViewModeItem1.Content = UiStrings.Get("ShaderSeam");
            if (ViewModeItem2 != null) ViewModeItem2.Content = UiStrings.Get("ShaderContours");
            if (ViewModeItem3 != null) ViewModeItem3.Content = UiStrings.Get("ShaderDelta");
            if (ViewModeItem4 != null) ViewModeItem4.Content = UiStrings.Get("ShaderSlope");
            if (TerrainAoShadowCheck != null) TerrainAoShadowCheck.Content = UiStrings.Get("TerrainAoShadowCheck");
            if (TexturesCheck != null) TexturesCheck.Content = UiStrings.Get("TexturesCheck");
            if (MaterialsCheck != null) MaterialsCheck.Content = UiStrings.Get("MaterialsCheck");
            if (DeriveMaterialsFromOrthoCheck != null) DeriveMaterialsFromOrthoCheck.Content = UiStrings.Get("DeriveMaterialsFromOrthoCheck");
            if (ClipOsmCheck != null) ClipOsmCheck.Content = UiStrings.Get("ClipOsmCheck");
            if (CutAtlasCheck != null) CutAtlasCheck.Content = UiStrings.Get("CutAtlasCheck");
            if (SubsurfaceCheck != null) SubsurfaceCheck.Content = UiStrings.Get("SubsurfaceCheck");
            if (SectionCheck != null) SectionCheck.Content = UiStrings.Get("SectionCheck");
            if (SectionAlongYCheck != null) SectionAlongYCheck.Content = UiStrings.Get("SectionYCheck");
            if (CutOpenCheck != null) CutOpenCheck.Content = UiStrings.Get("CutOpenCheck");
            if (_store == null && StatusText != null) StatusText.Text = UiStrings.Get("StatusReady");

            if (PlansExpander != null) PlansExpander.Header = UiStrings.Get("PlansExpander");
            if (PlanNameBox != null) PlanNameBox.ToolTip = UiStrings.Get("PlanNameTooltip");
            if (SavePlanBtn != null) SavePlanBtn.Content = UiStrings.Get("SavePlanBtn");
            if (LoadPlanBtn != null) LoadPlanBtn.Content = UiStrings.Get("LoadPlanBtn");
            if (RefreshPlansBtn != null) RefreshPlansBtn.Content = UiStrings.Get("RefreshPlansBtn");
            if (ComparePlansBtn != null) ComparePlansBtn.Content = UiStrings.Get("ComparePlansBtn");
            if (PlanStorageNoteText != null) PlanStorageNoteText.Text = UiStrings.Get("PlanStorageNote");

            if (AutoExpander != null) AutoExpander.Header = UiStrings.Get("AutoExpander");
            if (AutoStartBtn != null) AutoStartBtn.Content = UiStrings.Get("AutoStartBtn");
            if (SemiAutoStartBtn != null) SemiAutoStartBtn.Content = UiStrings.Get("SemiAutoStartBtn");
            if (OptimizeCoalBtn != null) OptimizeCoalBtn.Content = UiStrings.Get("OptimizeCoalBtn");
            if (ScanLidarBtn != null) ScanLidarBtn.Content = UiStrings.Get("ScanLidarBtn");
            if (ShowScanCheck != null) ShowScanCheck.Content = UiStrings.Get("ShowScanCheck");
            if (ScanWireCheck != null) ScanWireCheck.Content = UiStrings.Get("ScanWireCheck");
            if (FocusScanBtn != null) FocusScanBtn.Content = UiStrings.Get("FocusScanBtn");
            if (ClearScanBtn != null) ClearScanBtn.Content = UiStrings.Get("ClearScanBtn");
            if (AutoStopBtn != null) AutoStopBtn.Content = UiStrings.Get("AutoStopBtn");
            if (ClearZonesBtn != null) ClearZonesBtn.Content = UiStrings.Get("ClearZonesBtn");
            UpdateZoneInfo();
            if (!_auto.IsActive && AutoStatusText != null) AutoStatusText.Text = UiStrings.Get("AutoReadyText");

            if (EgoExpander != null) EgoExpander.Header = UiStrings.Get("EgoExpander");
            if (EgoTakeOverBtn != null) EgoTakeOverBtn.Content = UiStrings.Get("EgoTakeOverBtn");
            if (EgoReleaseBtn != null) EgoReleaseBtn.Content = UiStrings.Get("EgoReleaseBtn");
            if (EgoIgnoreBreakdownsCheck != null) EgoIgnoreBreakdownsCheck.Content = UiStrings.Get("EgoIgnoreBreakdownsCheck");
            if (EgoReallyFunCheck != null) EgoReallyFunCheck.Content = UiStrings.Get("EgoReallyFunCheck");
            if (EgoKeyHintText != null) EgoKeyHintText.Text = UiStrings.Get("EgoKeyHint");
            UpdateEgoButtonsUi();

            if (ModeExpander != null) ModeExpander.Header = UiStrings.Get("ModeExpander");
            if (ModeDrive != null) ModeDrive.Content = UiStrings.Get("ModeDrive");
            if (ModeSingle != null) ModeSingle.Content = UiStrings.Get("ModeSingle");
            if (ModePath != null) ModePath.Content = UiStrings.Get("ModePath");
            if (ModeDump != null) ModeDump.Content = UiStrings.Get("ModeDump");
            if (ModeExcZone != null) ModeExcZone.Content = UiStrings.Get("ModeExcZone");
            if (ModeDumpZone != null) ModeDumpZone.Content = UiStrings.Get("ModeDumpZone");
            if (ModeWell != null) ModeWell.Content = UiStrings.Get("ModeWell");
            if (ModeSlopeInspect != null) ModeSlopeInspect.Content = UiStrings.Get("ModeSlopeInspect");
            if (ModePlaceExcavator != null) ModePlaceExcavator.Content = UiStrings.Get("ModePlaceExcavator");
            if (ModePlaceSpreader != null) ModePlaceSpreader.Content = UiStrings.Get("ModePlaceSpreader");

            if (WaterExpander != null) WaterExpander.Header = UiStrings.Get("WaterExpander");
            if (WellsHeaderText != null) WellsHeaderText.Text = UiStrings.Get("WellsHeader");
            if (WellDepthLabelText != null) WellDepthLabelText.Text = UiStrings.Get("WellDepthLabel");
            if (WellScreenTopLabelText != null) WellScreenTopLabelText.Text = UiStrings.Get("WellScreenTopLabel");
            if (WellScreenBotLabelText != null) WellScreenBotLabelText.Text = UiStrings.Get("WellScreenBotLabel");
            if (WellQLabelText != null) WellQLabelText.Text = UiStrings.Get("WellQLabel");
            if (WellStartDayLabelText != null) WellStartDayLabelText.Text = UiStrings.Get("WellStartDayLabel");
            if (ApplyWellBtn != null) ApplyWellBtn.Content = UiStrings.Get("ApplyWellBtn");
            if (DeleteWellBtn != null) DeleteWellBtn.Content = UiStrings.Get("DeleteWellBtn");
            if (PumpsHeaderText != null) PumpsHeaderText.Text = UiStrings.Get("PumpsHeader");
            if (PumpCapLabelText != null) PumpCapLabelText.Text = UiStrings.Get("PumpCapLabel");
            if (PumpEnabledCheck != null) PumpEnabledCheck.Content = UiStrings.Get("PumpOnCheck");
            if (PumpAssignLabelText != null) PumpAssignLabelText.Text = UiStrings.Get("PumpAssignLabel");
            if (AddPumpBtn != null) AddPumpBtn.Content = UiStrings.Get("AddPumpBtn");
            if (ApplyPumpBtn != null) ApplyPumpBtn.Content = UiStrings.Get("ApplyPumpBtn");
            if (DeletePumpBtn != null) DeletePumpBtn.Content = UiStrings.Get("DeletePumpBtn");
            if (EffLabelText != null) EffLabelText.Text = UiStrings.Get("EffLabel");
            if (HorizonLabelText != null) HorizonLabelText.Text = UiStrings.Get("HorizonLabel");
            if (EvaluateWaterBtn != null) EvaluateWaterBtn.Content = UiStrings.Get("EvalWaterBtn");
            if (SolveDarcyBtn != null) SolveDarcyBtn.Content = UiStrings.Get("SolveDarcyBtn");
            if (SolveTransientBtn != null) SolveTransientBtn.Content = UiStrings.Get("SolveTransientBtn");
            if (ClearWaterBtn != null) ClearWaterBtn.Content = UiStrings.Get("ClearWaterBtn");
            if (KSandLabelText != null) KSandLabelText.Text = UiStrings.Get("KSandLabel");
            if (KClayLabelText != null) KClayLabelText.Text = UiStrings.Get("KClayLabel");
            if (KCoalLabelText != null) KCoalLabelText.Text = UiStrings.Get("KCoalLabel");
            if (ShowWaterTableCheck != null) ShowWaterTableCheck.Content = UiStrings.Get("WaterTableCheck");
            if (ShowDrawdownMapCheck != null) ShowDrawdownMapCheck.Content = UiStrings.Get("DrawdownCheck");
            if (TransientFaultCheck != null) TransientFaultCheck.Content = UiStrings.Get("FaultBarrierCheck");
            if (TransientPumpCurveCheck != null) TransientPumpCurveCheck.Content = UiStrings.Get("PumpCurveCheck");
            if (_lastWaterMetrics == null && WaterMetricsText != null) WaterMetricsText.Text = UiStrings.Get("WaterMetricsEmpty");

            if (SlopeExpander != null) SlopeExpander.Header = UiStrings.Get("SlopeExpander");
            if (SlopeHeaderText != null) SlopeHeaderText.Text = UiStrings.Get("SlopeHeader");
            if (SlopeSitLabelText != null) SlopeSitLabelText.Text = UiStrings.Get("SlopeSitLabel");
            if (SlopeSitItem0 != null) SlopeSitItem0.Content = UiStrings.Get("SlopeSitP");
            if (SlopeSitItem1 != null) SlopeSitItem1.Content = UiStrings.Get("SlopeSitT");
            if (SlopeSitItem2 != null) SlopeSitItem2.Content = UiStrings.Get("SlopeSitA");
            if (EvaluateSlopeBtn != null) EvaluateSlopeBtn.Content = UiStrings.Get("EvalSlopeBtn");
            if (SlopeInspectBtn != null) SlopeInspectBtn.Content = UiStrings.Get("SlopeInspectBtn");
            if (ShowSlipSurfaceCheck != null) ShowSlipSurfaceCheck.Content = UiStrings.Get("ShowSlipCheck");
            if (_lastSlopeReport == null && SlopeMetricsText != null) SlopeMetricsText.Text = UiStrings.Get("SlopeEmptyText");

            if (QualityExpander != null) QualityExpander.Header = UiStrings.Get("QualityExpander");
            if (SeedLabelText != null) SeedLabelText.Text = UiStrings.Get("SeedLabel");
            if (BoreholesLabelText != null) BoreholesLabelText.Text = UiStrings.Get("BoreholesLabel");
            if (BuildQualityModelBtn != null) BuildQualityModelBtn.Content = UiStrings.Get("BuildQualityBtn");
            if (QualityFieldLabelText != null) QualityFieldLabelText.Text = UiStrings.Get("QualityFieldLabel");
            if (QualityFieldItem0 != null) QualityFieldItem0.Content = UiStrings.Get("QualityFieldLitho");
            if (QualityFieldItem1 != null) QualityFieldItem1.Content = UiStrings.Get("QualityFieldCal");
            if (QualityFieldItem2 != null) QualityFieldItem2.Content = UiStrings.Get("QualityFieldAsh");
            if (QualityFieldItem3 != null) QualityFieldItem3.Content = UiStrings.Get("QualityFieldSul");
            if (QualityFieldItem4 != null) QualityFieldItem4.Content = UiStrings.Get("QualityFieldClass");
            if (_qualityModel == null && QualitySummaryText != null) QualitySummaryText.Text = UiStrings.Get("QualityEmptyText");

            if (LifecycleExpander != null) LifecycleExpander.Header = UiStrings.Get("LifecycleExpander");
            if (EvaluateLifecycleBtn != null) EvaluateLifecycleBtn.Content = UiStrings.Get("EvalLifecycleBtn");
            if (EvaluateCoupledScheduleBtn != null) EvaluateCoupledScheduleBtn.Content = UiStrings.Get("EvalCoupledBtn");
            if (ShowPitLakeCheck != null) ShowPitLakeCheck.Content = UiStrings.Get("ShowPitLakeCheck");
            if (ShowPitLakeBackfillCheck != null) ShowPitLakeBackfillCheck.Content = UiStrings.Get("ShowPitLakeBackfillCheck");
            if (ShowSubsidenceCheck != null) ShowSubsidenceCheck.Content = UiStrings.Get("ShowSubsidenceCheck");
            if (_lastLifecycleReport == null && LifecycleSummaryText != null) LifecycleSummaryText.Text = UiStrings.Get("LifecycleEmptyText");
            if (MultiStoreyDarcyCheck != null) MultiStoreyDarcyCheck.Content = UiStrings.Get("MultiStoreyDarcyCheck");
            if (Post2030ReboundCheck != null) Post2030ReboundCheck.Content = UiStrings.Get("Post2030ReboundCheck");
            if (ShowNrwGaugesCheck != null) ShowNrwGaugesCheck.Content = UiStrings.Get("ShowNrwGaugesCheck");
            if (LoadNrwGaugesBtn != null) LoadNrwGaugesBtn.Content = UiStrings.Get("LoadNrwGaugesBtn");
            if (OsmWellGalleryBtn != null) OsmWellGalleryBtn.Content = UiStrings.Get("OsmWellGalleryBtn");
            if (RunGwSweepBtn != null) RunGwSweepBtn.Content = UiStrings.Get("RunGwSweepBtn");
            if (RunHydroEconBtn != null) RunHydroEconBtn.Content = UiStrings.Get("RunHydroEconBtn");
            if (RunLakeFillBtn != null) RunLakeFillBtn.Content = UiStrings.Get("RunLakeFillBtn");
            if (RankWellDispatchBtn != null) RankWellDispatchBtn.Content = UiStrings.Get("RankWellDispatchBtn");
            if (ApplyCurtailBtn != null) ApplyCurtailBtn.Content = UiStrings.Get("ApplyCurtailBtn");
            if (RunEpexDispatchBtn != null) RunEpexDispatchBtn.Content = UiStrings.Get("RunEpexDispatchBtn");
            if (RunSulfateTransportBtn != null) RunSulfateTransportBtn.Content = UiStrings.Get("RunSulfateTransportBtn");
            if (ImportWellsCsvBtn != null) ImportWellsCsvBtn.Content = UiStrings.Get("ImportWellsCsvBtn");
            if (ExportWellsBtn != null) ExportWellsBtn.Content = UiStrings.Get("ExportWellsBtn");
            if (ShowLakeFillBackfillCheck != null) ShowLakeFillBackfillCheck.Content = UiStrings.Get("ShowLakeFillBackfillCheck");

            if (CertTerrainExpander != null) CertTerrainExpander.Header = UiStrings.Get("CertTerrainExpander");
            if (CertDirLabelText != null) CertDirLabelText.Text = UiStrings.Get("CertDirLabel");
            if (CertDirItem0 != null) CertDirItem0.Content = UiStrings.Get("CertDirCut");
            if (CertDirItem1 != null) CertDirItem1.Content = UiStrings.Get("CertDirFill");
            if (CertDirItem2 != null) CertDirItem2.Content = UiStrings.Get("CertDirAuto");
            if (CertUndoBtn != null) CertUndoBtn.Content = UiStrings.Get("CertUndoBtn");
            if (CertSlopeDegLabelText != null) CertSlopeDegLabelText.Text = UiStrings.Get("CertSlopeDegLabel");
            if (CertBenchHLabelText != null) CertBenchHLabelText.Text = UiStrings.Get("CertBenchHLabel");
            if (CertBermWLabelText != null) CertBermWLabelText.Text = UiStrings.Get("CertBermWLabel");
            if (CertRampCheck != null) CertRampCheck.Content = UiStrings.Get("CertRampCheck");
            if (CertRampGradeLabelText != null) CertRampGradeLabelText.Text = UiStrings.Get("CertRampGradeLabel");
            if (CertSafetyDistLabelText != null) CertSafetyDistLabelText.Text = UiStrings.Get("CertSafetyDistLabel");
            if (CertDesignBtn != null) CertDesignBtn.Content = UiStrings.Get("CertDesignBtn");
            if (CertApplyBtn != null) CertApplyBtn.Content = UiStrings.Get("CertApplyBtn");
            if (CertClearBtn != null) CertClearBtn.Content = UiStrings.Get("CertClearBtn");
            if (_lastCertSlope == null && CertTerrainSummaryText != null) CertTerrainSummaryText.Text = UiStrings.Get("CertEmptyText");

            if (BaggerExpander != null) BaggerExpander.Header = UiStrings.Get("BaggerExpander");
            if (MethodExpander != null) MethodExpander.Header = UiStrings.Get("MethodExpander");
            if (MethodLabelText != null) MethodLabelText.Text = UiStrings.Get("MethodLabel");
            if (MethodItem0 != null) MethodItem0.Content = UiStrings.Get("Method0");
            if (MethodItem1 != null) MethodItem1.Content = UiStrings.Get("Method1");
            if (MethodItem2 != null) MethodItem2.Content = UiStrings.Get("Method2");
            if (MethodItem3 != null) MethodItem3.Content = UiStrings.Get("Method3");
            if (KindLabelText != null) KindLabelText.Text = UiStrings.Get("KindLabel");
            if (KindItem0 != null) KindItem0.Content = UiStrings.Get("Kind0");
            if (KindItem1 != null) KindItem1.Content = UiStrings.Get("Kind1");
            if (KindItem2 != null) KindItem2.Content = UiStrings.Get("Kind2");
            if (SideLabelText != null) SideLabelText.Text = UiStrings.Get("SideLabel");
            if (SideItem0 != null) SideItem0.Content = UiStrings.Get("Side0");
            if (SideItem1 != null) SideItem1.Content = UiStrings.Get("Side1");
            if (OrderLabelText != null) OrderLabelText.Text = UiStrings.Get("OrderLabel");
            if (OrderItem0 != null) OrderItem0.Content = UiStrings.Get("Order0");
            if (OrderItem1 != null) OrderItem1.Content = UiStrings.Get("Order1");
            if (BothCheck != null) BothCheck.Content = UiStrings.Get("BothCheck");
            if (DumpCheck != null) DumpCheck.Content = UiStrings.Get("DumpFallbackCheck");
            if (PendelCheck != null) PendelCheck.Content = UiStrings.Get("PendelCheck");

            if (ConveyorExpander != null) ConveyorExpander.Header = UiStrings.Get("ConveyorExpander");
            if (ConveyorEnabledCheck != null) ConveyorEnabledCheck.Content = UiStrings.Get("ConveyorEnabledCheck");
            if (DumpModeLabelText != null) DumpModeLabelText.Text = UiStrings.Get("DumpModeLabel");
            if (DumpModeItem0 != null) DumpModeItem0.Content = UiStrings.Get("DumpMode0");
            if (DumpModeItem1 != null) DumpModeItem1.Content = UiStrings.Get("DumpMode1");
            if (DumpModeItem2 != null) DumpModeItem2.Content = UiStrings.Get("DumpMode2");
            if (DumpSideCheck != null) DumpSideCheck.Content = UiStrings.Get("DumpSideCheck");
            if (ShiftConveyorBtn != null) ShiftConveyorBtn.Content = UiStrings.Get("ShiftConveyorBtn");
            if (ClearDumpBtn != null) ClearDumpBtn.Content = UiStrings.Get("ClearDumpBtn");

            if (PathExpander != null) PathExpander.Header = UiStrings.Get("PathExpander");
            if (ExecuteBtn != null) ExecuteBtn.Content = UiStrings.Get("ExecuteBtn");
            if (StopBtn != null) StopBtn.Content = UiStrings.Get("StopBtn");
            if (UndoBtn != null) UndoBtn.Content = UiStrings.Get("UndoBtn");
            if (ClearPathBtn != null) ClearPathBtn.Content = UiStrings.Get("ClearPathBtn");
            if (_marks.Count == 0 && PathInfo != null) PathInfo.Text = UiStrings.Get("PathInit");

            if (TravelExpander != null) TravelExpander.Header = UiStrings.Get("TravelExpander");
            if (TimelapseCheck != null) TimelapseCheck.Content = UiStrings.Get("TimelapseCheck");

            if (CamExpander != null) CamExpander.Header = UiStrings.Get("CamExpander");
            if (CamOverviewBtn != null) CamOverviewBtn.Content = UiStrings.Get("CamOverview");
            if (CamPitBtn != null) CamPitBtn.Content = UiStrings.Get("CamPit");
            if (CamBaggerBtn != null) CamBaggerBtn.Content = UiStrings.Get("CamBagger");
            if (CamTopBtn != null) CamTopBtn.Content = UiStrings.Get("CamTop");
            if (FollowCheck != null) FollowCheck.Content = UiStrings.Get("FollowCheck");
            if (CamHelpText != null) CamHelpText.Text = UiStrings.Get("CamHelp");
            if (StatsExpander != null) StatsExpander.Header = UiStrings.Get("StatsExpander");

            if (BookmarkOverviewBtn != null) BookmarkOverviewBtn.Content = UiStrings.Get("BookmarkOverview");
            if (BookmarkBagger1Btn != null) BookmarkBagger1Btn.Content = UiStrings.Get("BookmarkBagger1");
            if (BookmarkBagger2Btn != null) BookmarkBagger2Btn.Content = UiStrings.Get("BookmarkBagger2");
            if (BookmarkAbsetzer1Btn != null) BookmarkAbsetzer1Btn.Content = UiStrings.Get("BookmarkAbsetzer1");
            if (BookmarkBandverteilerBtn != null) BookmarkBandverteilerBtn.Content = UiStrings.Get("BookmarkBandverteiler");
            if (BookmarkDeepestPitBtn != null) BookmarkDeepestPitBtn.Content = UiStrings.Get("BookmarkDeepestPit");
            if (LegendToggleBtn != null) LegendToggleBtn.Content = UiStrings.Get("LegendBtn");
            if (LegendTitleText != null) LegendTitleText.Text = UiStrings.Get("LegendTitle");
            if (LegendLoessText != null) LegendLoessText.Text = UiStrings.Get("LegendLoess");
            if (LegendSandText != null) LegendSandText.Text = UiStrings.Get("LegendSand");
            if (LegendClayText != null) LegendClayText.Text = UiStrings.Get("LegendClay");
            if (LegendCoalText != null) LegendCoalText.Text = UiStrings.Get("LegendCoal");
            if (LegendHighText != null) LegendHighText.Text = UiStrings.Get("LegendHigh");
            if (LegendStdText != null) LegendStdText.Text = UiStrings.Get("LegendStd");
            if (LegendLowText != null) LegendLowText.Text = UiStrings.Get("LegendLow");
            if (LegendWaterTableText != null) LegendWaterTableText.Text = UiStrings.Get("LegendWaterTable");
            if (LegendDrawdownText != null) LegendDrawdownText.Text = UiStrings.Get("LegendDrawdown");
            if (LegendPitLakeText != null) LegendPitLakeText.Text = UiStrings.Get("LegendPitLake");

            UpdateSliderLabels();
            PublishImmediateSnapshot();
        }

        void UpdateMethodInfo()
        {
            if (MethodInfo != null && MethodCombo.SelectedIndex >= 0) MethodInfo.Text = MiningPlan.Describe((MiningMethod)MethodCombo.SelectedIndex);
        }

        void Undo_Click(object sender, RoutedEventArgs e) { if (_running) return; if (_marks.Count > 0) _marks.RemoveAt(_marks.Count - 1); RebuildPlan(); }
        void Clear_Click(object sender, RoutedEventArgs e) { if (_running) return; _marks.Clear(); RebuildPlan(); }

        void Radius_Changed(object sender, RoutedPropertyChangedEventArgs<double> e) { if (_init) { Viewport.MinTurnRadius = (float)RadiusSlider.Value; UpdateSliderLabels(); } }
        void Time_Changed(object sender, RoutedPropertyChangedEventArgs<double> e) { if (_init) { Viewport.TimeScale = (float)TimeSlider.Value; _requestedTimeScale = MathF.Max(1f, Viewport.TimeScale); UpdateSliderLabels(); } }
        void VolumeAlpha_Changed(object sender, RoutedPropertyChangedEventArgs<double> e) { if (_init && VolumeAlphaSlider != null) { Viewport.VolumeOverlayAlpha = (float)(VolumeAlphaSlider.Value / 100.0); UpdateSliderLabels(); } }

        void CamOverview_Click(object sender, RoutedEventArgs e) => Viewport.SetPreset("overview");
        void CamPit_Click(object sender, RoutedEventArgs e) => Viewport.SetPreset("pit");
        void CamBagger_Click(object sender, RoutedEventArgs e) => Viewport.SetPreset("excavator");
        void CamTop_Click(object sender, RoutedEventArgs e) => Viewport.SetPreset("top");
        void Follow_Changed(object sender, RoutedEventArgs e) => Viewport.FollowExcavator = FollowCheck.IsChecked == true;

        void BookmarkOverview_Click(object sender, RoutedEventArgs e) => FocusCameraBookmark("overview");
        void BookmarkBagger1_Click(object sender, RoutedEventArgs e) => FocusCameraBookmark("bagger1");
        void BookmarkBagger2_Click(object sender, RoutedEventArgs e) => FocusCameraBookmark("bagger2");
        void BookmarkAbsetzer1_Click(object sender, RoutedEventArgs e) => FocusCameraBookmark("absetzer1");
        void BookmarkBandverteiler_Click(object sender, RoutedEventArgs e) => FocusCameraBookmark("bandverteiler");
        void BookmarkDeepestPit_Click(object sender, RoutedEventArgs e) => FocusCameraBookmark("deepest_pit");

        bool FocusCameraBookmark(string key)
        {
            using (AcquireSimExclusive()) {
                if (_store == null) return false;
                string k = (key ?? "").Trim().ToLowerInvariant();
                switch (k) {
                    case "overview":
                    case "pit":
                    case "top":
                    case "excavator":
                        Viewport.SetPreset(k);
                        return true;
                    case "bagger1":
                        if ((_auto.IsActive || _auto.HasMachines) && _auto.Excavators.Count >= 1) {
                            var b = _auto.Excavators[0];
                            Viewport.Target = new Vector3(b.Pos.X, b.Pos.Y, (float)b.Z + 18f);
                            Viewport.OrbitDist = 380f; Viewport.Pitch = -0.45f;
                        } else Viewport.SetPreset("excavator");
                        return true;
                    case "bagger2":
                        if ((_auto.IsActive || _auto.HasMachines) && _auto.Excavators.Count >= 2) {
                            var b = _auto.Excavators[1];
                            Viewport.Target = new Vector3(b.Pos.X, b.Pos.Y, (float)b.Z + 18f);
                            Viewport.OrbitDist = 380f; Viewport.Pitch = -0.45f;
                        } else FocusCameraBookmark("bagger1");
                        return true;
                    case "absetzer1":
                        if ((_auto.IsActive || _auto.HasMachines) && _auto.Spreaders.Count >= 1) {
                            var sp = _auto.Spreaders[0].agent;
                            Viewport.Target = new Vector3(sp.Pos.X, sp.Pos.Y, (float)sp.Z + 16f);
                            Viewport.OrbitDist = 420f; Viewport.Pitch = -0.45f;
                        } else {
                            Viewport.Target = new Vector3(_spreader.Pos.X, _spreader.Pos.Y, (float)_spreader.Z + 16f);
                            Viewport.OrbitDist = 420f; Viewport.Pitch = -0.45f;
                        }
                        return true;
                    case "bandverteiler":
                    case "distributor":
                        if (_conveyor.Bandverteiler != null) {
                            var bv = _conveyor.Bandverteiler;
                            Viewport.Target = new Vector3(bv.Position.X, bv.Position.Y, (float)bv.ElevationM + 15f);
                            Viewport.OrbitDist = 450f; Viewport.Pitch = -0.50f;
                        }
                        return true;
                    case "deepest_pit": {
                        double minZ = double.MaxValue;
                        double bx = _store.WidthMetres * 0.5, by = _store.HeightMetres * 0.5;
                        int samples = 40;
                        for (int j = 2; j < samples - 2; ++j) {
                            double y = _store.HeightMetres * j / samples;
                            for (int i = 2; i < samples - 2; ++i) {
                                double x = _store.WidthMetres * i / samples;
                                double z = _store.SampleHeight(x, y);
                                if (z < minZ) { minZ = z; bx = x; by = y; }
                            }
                        }
                        Viewport.Target = new Vector3((float)bx, (float)by, (float)minZ + 10f);
                        Viewport.OrbitDist = 750f; Viewport.Pitch = -0.52f;
                        return true;
                    }
                    default:
                        return false;
                }
            }
        }
        void Section_SliderChanged(object sender, RoutedPropertyChangedEventArgs<double> e) { if (_init) Section_Changed(null, null); }

        void Section_Changed(object sender, RoutedEventArgs e)
        {
            using (AcquireSimExclusive()) {
                UpdateGroundCut();
                bool on = SectionCheck.IsChecked == true;
                Viewport.ShowSection = on && _store != null && !CutOpen;   // the see-through curtain would cover the cut face
                if (!on || _store == null) return;
                float f = (float)(SectionSlider.Value / 100.0);
                float w = (float)_store.WidthMetres, h = (float)_store.HeightMetres;
                bool alongY = SectionAlongYCheck.IsChecked == true;
                Vector2 a = alongY ? new Vector2(f * w, 0f) : new Vector2(0f, f * h);
                Vector2 b = alongY ? new Vector2(f * w, h) : new Vector2(w, f * h);
                Viewport.SetSection(GeologySurfaces.BuildQualitySection(_store, a, b, _qualityModel, CurrentQualityField(), Math.Max(5.0, Math.Max(w, h) / 1500.0), 480.0, _lastDarcyResult));
                _sectionFor = _store;
            }
        }

        DgmTileStore _sectionFor;

        DgmTileStore _subsurfaceFor;

        void Subsurface_Changed(object sender, RoutedEventArgs e)
        {
            using (AcquireSimExclusive()) {
                bool on = SubsurfaceCheck.IsChecked == true;
                if (on && _store != null && !ReferenceEquals(_subsurfaceFor, _store)) {
                    Viewport.SetSubsurface(GeologySurfaces.Build(_store));
                    _subsurfaceFor = _store;
                }
                Viewport.ShowSubsurface = on;
            }
        }

        void VisualOptions_Changed(object sender, RoutedEventArgs e)
        {
            if (!_init) return;
            Viewport.EnableTerrainShadowsAndAo = TerrainAoShadowCheck?.IsChecked != false;
            bool atlasOn = CutAtlasCheck?.IsChecked != false;
            Viewport.ShowExactCutAtlas = atlasOn;
            System.Threading.Volatile.Write(ref _cutAtlasEnabled, atlasOn);
            if (atlasOn) _simWorker?.RequestOverlayRefresh();
            Viewport.OrthoPhotoEnabled = TexturesCheck?.IsChecked != false;
            Viewport.MaterialsEnabled = MaterialsCheck?.IsChecked != false;
            Viewport.ClipToOsmBoundary = ClipOsmCheck?.IsChecked == true;
        }

        void ViewMode_Changed(object sender, SelectionChangedEventArgs e)
        {
            if (_init && ViewModeCombo != null) SetViewMode(Math.Clamp(ViewModeCombo.SelectedIndex, 0, 4));
        }

        void SetViewMode(int mode)
        {
            Viewport.ViewMode = mode;
            // the difference view (3) measures from the loaded terrain, the others from the ground as it was when operation began
            bool fromOriginal = mode == 3;
            if (_store == null || _store.DeltaFromOriginal == fromOriginal) return;
            using (AcquireSimExclusive()) {
                _simWorker?.DiscardPendingTileSlices();   // they were measured the other way; every tile is uploaded again below
                _store.DeltaFromOriginal = fromOriginal;
                var all = new List<int>();
                for (int i = 0; i < _store.Tiles.Length; ++i)
                    if (_store.Tiles[i] != null) all.Add(i);
                Viewport.UpdateTileSlices(all);
            }
        }

        // ------------------------------------------------------------------ MCP AI bridge

        async Task<McpToolResult> DispatchMcpToolAsync(string name, JsonObject args)
        {
            args ??= new JsonObject();
            if (!McpHandlerArgs.TryValidateToolArgs(name, args, out string validationError))
                return new McpToolResult { Text = validationError, IsError = true };

            if (name == "evaluate_plan") {
                // the terrain copy is made on the UI thread, the run happens off it
                return await await Dispatcher.InvokeAsync(() => ExecutePlanToolAsync(name, args));
            }
            if (name == "compare_terrain_epoch") {
                var snapshot = await Dispatcher.InvokeAsync(CloneLiveStore);
                if (snapshot == null) return new McpToolResult { Text = "Terrain not loaded yet.", IsError = true };
                double thr = args["thresholdM"]?.GetValue<double>() ?? 8.0, cell = args["cellM"]?.GetValue<double>() ?? 30.0, yrs = args["intervalYears"]?.GetValue<double>() ?? 10.4;
                return new McpToolResult { Text = await EpochComparison.RunJsonAsync(snapshot, thr, cell, yrs) };
            }
            if (name == "solve_groundwater_darcy") {
                return await await Dispatcher.InvokeAsync(() => ExecuteDarcyMcpToolAsync(args));
            }
            if (name == "solve_groundwater_transient") {
                return await await Dispatcher.InvokeAsync(() => ExecuteTransientDarcyMcpToolAsync(args));
            }
            if (name == "load_nrw_gauges") {
                var cal = await await Dispatcher.InvokeAsync(() => LoadNrwGaugesAsync());
                if (cal == null) return new McpToolResult { Text = "Failed to load NRW gauges.", IsError = true };
                bool hasSim = cal.Count > 0 && _lastDarcyResult?.HeadM != null;
                var worst = hasSim
                    ? cal.Residuals.OrderByDescending(r => Math.Abs(r.ResidualM)).Take(8).Select(r => new {
                        name = r.Gauge.Name, stockwerk = r.Gauge.Stockwerk,
                        localX = Math.Round(r.Gauge.LocalX), localY = Math.Round(r.Gauge.LocalY),
                        filterMidZ = Math.Round(r.Gauge.FilterMidZ, 1),
                        obsZ = Math.Round(r.Gauge.ObservedHeadZ, 1),
                        simZ = Math.Round(r.SimulatedHeadZ, 1),
                        errM = Math.Round(r.ResidualM, 1)
                    }).ToList()
                    : null;
                var paff = hasSim
                    ? cal.Residuals.Where(r => r.Gauge.Name.IndexOf("Paffendorf", StringComparison.OrdinalIgnoreCase) >= 0)
                        .OrderBy(r => r.Gauge.Stockwerk, StringComparer.Ordinal).Select(r => new {
                            name = r.Gauge.Name, stockwerk = r.Gauge.Stockwerk,
                            filterMidZ = Math.Round(r.Gauge.FilterMidZ, 1),
                            obsZ = Math.Round(r.Gauge.ObservedHeadZ, 1),
                            simZ = Math.Round(r.SimulatedHeadZ, 1),
                            errM = Math.Round(r.ResidualM, 1)
                        }).ToList()
                    : null;
                return new McpToolResult { Text = JsonSerializer.Serialize(new {
                    count = _nrwGauges?.Count ?? 0,
                    observedMinZ = cal.ObservedMinZ,
                    observedMedianZ = cal.ObservedMedianZ,
                    observedMaxZ = cal.ObservedMaxZ,
                    outerRimMedianHeadZ = cal.OuterRimMedianHeadZ,
                    rmseM = hasSim ? cal.RmseM : (double?)null,
                    maeM = hasSim ? cal.MaeM : (double?)null,
                    biasM = hasSim ? cal.MeanBiasM : (double?)null,
                    shallow = hasSim ? cal.Shallow : null,
                    mid = hasSim ? cal.Mid : null,
                    deep = hasSim ? cal.Deep : null,
                    paffendorfStack = paff,
                    worstGauges = worst
                }) };
            }
            if (name == "generate_rim_well_gallery") {
                int wc = args["wellCount"]?.GetValue<int>() ?? 20;
                double qTot = args["totalRateM3PerH"]?.GetValue<double>() ?? 28000.0;
                var (nW, rate) = await await Dispatcher.InvokeAsync(() => GenerateOsmRimWellGalleryAsync(wc, qTot));
                return new McpToolResult { Text = JsonSerializer.Serialize(new { wells = nW, totalRateM3PerH = rate, approxMm3PerYr = rate * 8766.0 / 1e6 }) };
            }
            if (name == "run_groundwater_sweep") {
                var rep = await await Dispatcher.InvokeAsync(() => RunGroundwaterSweepAsync());
                if (rep == null) return new McpToolResult { Text = "Sweep failed.", IsError = true };
                return new McpToolResult { Text = JsonSerializer.Serialize(rep) };
            }
            if (name == "evaluate_hydro_economics") {
                double elec = args["electricityEurPerKWh"]?.GetValue<double>() ?? 0.14;
                double rf = args["rhineFeeEurPerM3"]?.GetValue<double>() ?? 0.08;
                double erfQ = args["erftaueMm3PerYr"]?.GetValue<double>() ?? 90.0;
                double erfH = args["erftaueLiftM"]?.GetValue<double>() ?? 45.0;
                double lakeZ = args["pitLakeTargetZ"]?.GetValue<double>() ?? 65.0;
                var rep = await await Dispatcher.InvokeAsync(() => EvaluateHydroEconomicsAsync(elec, rf, erfQ, erfH, lakeZ));
                if (rep == null) return new McpToolResult { Text = "Hydro-economics evaluation failed.", IsError = true };
                return new McpToolResult { Text = JsonSerializer.Serialize(rep) };
            }
            if (name == "run_coupled_lake_filling") {
                double targetZ = args["targetLakeZ"]?.GetValue<double>() ?? 65.0;
                double rhine = args["rhineInflowMm3PerYr"]?.GetValue<double>() ?? 100.0;
                double yrs = args["totalYears"]?.GetValue<double>() ?? 40.0;
                int steps = args["timeSteps"]?.GetValue<int>() ?? 16;
                double elec = args["electricityEurPerKWh"]?.GetValue<double>() ?? 0.14;
                double rf = args["rhineFeeEurPerM3"]?.GetValue<double>() ?? 0.08;
                var rep = await await Dispatcher.InvokeAsync(() => RunCoupledLakeFillingAsync(targetZ, rhine, yrs, steps, elec, rf));
                if (rep == null) return new McpToolResult { Text = "Coupled lake filling failed.", IsError = true };
                return new McpToolResult { Text = JsonSerializer.Serialize(rep) };
            }
            if (name == "rank_well_dispatch") {
                double elec = args["electricityEurPerKWh"]?.GetValue<double>() ?? 0.14;
                var rep = await await Dispatcher.InvokeAsync(() => RankWellDispatchAsync(elec));
                if (rep == null) return new McpToolResult { Text = "Well dispatch ranking failed.", IsError = true };
                return new McpToolResult { Text = JsonSerializer.Serialize(rep) };
            }
            if (name == "apply_optimal_dispatch") {
                double frac = args["curtailFraction"]?.GetValue<double>() ?? 0.20;
                bool apply = args["applyToPumps"]?.GetValue<bool>() ?? false;
                double elec = args["electricityEurPerKWh"]?.GetValue<double>() ?? 0.14;
                var rep = await await Dispatcher.InvokeAsync(() => ApplyOptimalDispatchAsync(frac, apply, elec));
                if (rep == null) return new McpToolResult { Text = "Optimal dispatch A/B failed.", IsError = true };
                return new McpToolResult { Text = JsonSerializer.Serialize(rep) };
            }
            if (name == "set_lake_fill_step") {
                int idx = args["stepIndex"]?.GetValue<int>() ?? 16;
                bool? showBf = args["showBackfill"]?.GetValue<bool>();
                string summary = await Dispatcher.InvokeAsync(() => {
                    if (_lastLakeFillReport == null || _lastLakeFillReport.Steps.Count == 0) return "No coupled lake filling run yet.";
                    if (showBf.HasValue && ShowLakeFillBackfillCheck != null) ShowLakeFillBackfillCheck.IsChecked = showBf.Value;
                    int c = Math.Clamp(idx, 0, _lastLakeFillReport.Steps.Count - 1);
                    if (LakeFillSlider != null) LakeFillSlider.Value = c;
                    ApplyLakeFillStepVisual(c);
                    var s = _lastLakeFillReport.Steps[c];
                    return $"Set lake fill step {c} (Yr {s.Year:F1}): LakeZ={s.LakeLevelZ:F1}m ({s.FillPercent:F0}%), SteepFs={s.SlopeBishopFs:F2}, ReslopedFs={s.ReslopedBishopFs:F2}";
                });
                return new McpToolResult { Text = summary };
            }
            if (name == "simulate_sulfate_transport") {
                double rh = args["rhineSulfateMgPerL"]?.GetValue<double>() ?? 60.0;
                double sp = args["spoilSeepSulfateMgPerL"]?.GetValue<double>() ?? 1400.0;
                var rep = await await Dispatcher.InvokeAsync(() => RunSulfateTransportAsync(rh, sp));
                if (rep == null) return new McpToolResult { Text = "Sulfate transport simulation failed.", IsError = true };
                return new McpToolResult { Text = JsonSerializer.Serialize(rep) };
            }
            if (name == "optimize_epex_dispatch") {
                double mean = args["meanTariffEurPerKWh"]?.GetValue<double>() ?? 0.14;
                var rep = await await Dispatcher.InvokeAsync(() => RunEpexDispatchAsync(mean));
                if (rep == null) return new McpToolResult { Text = "EPEX dispatch optimization failed.", IsError = true };
                return new McpToolResult { Text = JsonSerializer.Serialize(rep) };
            }
            if (name == "export_well_schedule") {
                string fmt = args["format"]?.GetValue<string>() ?? "both";
                string payload = await Dispatcher.InvokeAsync(() => {
                    var w = EnsureWater();
                    return JsonSerializer.Serialize(new {
                        wellCount = w.Wells.Count,
                        csv = (fmt == "csv" || fmt == "both") ? NrwGroundwaterCalibration.ExportWellsToCsv(_store, w) : null,
                        modflowWel = (fmt == "wel" || fmt == "both") ? NrwGroundwaterCalibration.ExportModflowWelPackage(_store, w) : null
                    });
                });
                return new McpToolResult { Text = payload };
            }
            if (name == "import_well_schedule") {
                string csv = args["csv"]?.GetValue<string>() ?? "";
                if (csv.Length > 2 * 1024 * 1024)
                    return new McpToolResult { Text = "CSV payload exceeds 2 MB safety limit.", IsError = true };
                var (loaded, cnt, trunc, skip) = await Dispatcher.InvokeAsync(() => {
                    if (_store == null) return (false, 0, 0, 0);
                    int c = ImportWellScheduleCsv(csv, out int tr, out int sk);
                    return (true, c, tr, sk);
                });
                if (!loaded) return new McpToolResult { Text = "Terrain not loaded yet.", IsError = true };
                return new McpToolResult { Text = JsonSerializer.Serialize(new { importedWells = cnt, truncatedWells = trunc, skippedRows = skip }) };
            }
            if (name == "inspect_nrw_gauge") {
                string qName = args["name"]?.GetValue<string>();
                double? qx = args["x"]?.GetValue<double>();
                double? qy = args["y"]?.GetValue<double>();
                string payload = await Dispatcher.InvokeAsync(() => {
                    if (_nrwGauges == null || _nrwGauges.Count == 0) return JsonSerializer.Serialize(new { count = 0, gauges = Array.Empty<InspectedGaugeInfo>() });
                    double tx = qx ?? 0.0, ty = qy ?? 0.0;
                    if (!string.IsNullOrWhiteSpace(qName)) {
                        var hitG = _nrwGauges.FirstOrDefault(g => g.Name.IndexOf(qName, StringComparison.OrdinalIgnoreCase) >= 0);
                        if (hitG != null) { tx = hitG.LocalX; ty = hitG.LocalY; }
                    }
                    var list = NrwGroundwaterCalibration.InspectNearestGauge(_store, _lastDarcyResult, _lastStratifiedDarcy, _nrwGauges, tx, ty, maxDistM: 1000.0);
                    return JsonSerializer.Serialize(new { count = list.Count, gauges = list });
                });
                return new McpToolResult { Text = payload };
            }
            if (name == "evaluate_slope_stability") {
                return await await Dispatcher.InvokeAsync(() => ExecuteSlopeMcpToolAsync(args));
            }
            if (name == "evaluate_slope_at_point") {
                return await await Dispatcher.InvokeAsync(() => ExecuteSlopeAtPointMcpToolAsync(args));
            }
            if (name == "evaluate_coupled_schedule") {
                return await await Dispatcher.InvokeAsync(() => ExecuteEvaluateCoupledScheduleMcpToolAsync(args));
            }
            if (name == "compare_plans") {
                return await await Dispatcher.InvokeAsync(() => ExecuteComparePlansMcpToolAsync(args));
            }
            if (name == "scan_surface") {
                return await await Dispatcher.InvokeAsync(() => ExecuteScanMcpToolAsync(args));
            }
            if (name == "load_hambach") {
                int km = args["km"]?.GetValue<int>() ?? 6;
                if (km != 6 && km != 10 && km != 20) km = 6;
                var (ok, err) = await await Dispatcher.InvokeAsync(async () => {
                    if (RegionCombo != null) RegionCombo.SelectedIndex = km == 20 ? 2 : km == 10 ? 1 : 0;
                    return await LoadRegionAsync(km);
                });
                if (!ok) return new McpToolResult { Text = "Failed to load Hambach region: " + (err ?? "unknown error"), IsError = true };
                return new McpToolResult { Text = $"Loaded Hambach {km}x{km} km region." };
            }
            if (name == "reconcile_survey") {
                return await await Dispatcher.InvokeAsync(() => ExecuteSurveyMcpToolAsync());
            }
            if (name == "build_tet_quality_model") {
                return await await Dispatcher.InvokeAsync(() => ExecuteQualityMcpToolAsync(args));
            }
            if (name == "design_certified_slope") {
                return await await Dispatcher.InvokeAsync(() => ExecuteDesignCertifiedSlopeMcpToolAsync(args));
            }
            if (name == "evaluate_earthworks_slice") {
                return await await Dispatcher.InvokeAsync(() => ExecuteEvaluateEarthworksSliceMcpToolAsync(args));
            }
            if (name == "set_earthworks_overlay") {
                return await Dispatcher.InvokeAsync(() => ExecuteSetEarthworksOverlayTool(args));
            }
            if (name == "list_plans" || name == "save_plan" || name == "load_plan")
                return await Dispatcher.InvokeAsync(() => ExecutePlanToolAsync(name, args).GetAwaiter().GetResult());
            return await Dispatcher.InvokeAsync(() => ExecuteMcpToolOnUiThread(name, args));
        }

        McpToolResult ExecuteMcpToolOnUiThread(string name, JsonObject args)
        {
            if (name == "capture_viewport_png") {
                byte[] png = Viewport.CapturePng();
                if (png == null) return new McpToolResult { Text = "Viewport not ready.", IsError = true };
                return new McpToolResult { Text = $"Captured {png.Length} bytes PNG", PngBytes = png };
            }
            if (name == "set_view_mode") {
                if (args["mode"] != null) {
                    int mode = Math.Clamp(args["mode"].GetValue<int>(), 0, 4);
                    SetViewMode(mode);
                    if (ViewModeCombo != null) ViewModeCombo.SelectedIndex = mode;
                }
                if (args["texturesEnabled"] != null) {
                    bool texOn = args["texturesEnabled"].GetValue<bool>();
                    Viewport.TexturesEnabled = texOn;
                    if (TexturesCheck != null) TexturesCheck.IsChecked = texOn;
                    if (MaterialsCheck != null) MaterialsCheck.IsChecked = texOn;
                }
                if (args["orthoPhotoEnabled"] != null) {
                    bool orthoOn = args["orthoPhotoEnabled"].GetValue<bool>();
                    Viewport.OrthoPhotoEnabled = orthoOn;
                    if (TexturesCheck != null) TexturesCheck.IsChecked = orthoOn;
                }
                if (args["materialsEnabled"] != null) {
                    bool matOn = args["materialsEnabled"].GetValue<bool>();
                    Viewport.MaterialsEnabled = matOn;
                    if (MaterialsCheck != null) MaterialsCheck.IsChecked = matOn;
                }
                if (args["aerialDerivedMaterials"] != null) {
                    bool useAerial = args["aerialDerivedMaterials"].GetValue<bool>();
                    if (DeriveMaterialsFromOrthoCheck != null) DeriveMaterialsFromOrthoCheck.IsChecked = useAerial;
                    ApplySelectedMaterialSource();
                }
                if (args["clipToOsm"] != null) {
                    bool clipOsm = args["clipToOsm"].GetValue<bool>();
                    Viewport.ClipToOsmBoundary = clipOsm;
                    if (ClipOsmCheck != null) ClipOsmCheck.IsChecked = clipOsm;
                }
                return new McpToolResult { Text = $"ViewMode={Viewport.ViewMode}, OrthoPhoto={Viewport.OrthoPhotoEnabled}, Materials={Viewport.MaterialsEnabled}, AerialDerivedMaterials={Viewport.AerialDerivedMaterials}, ClipToOsm={Viewport.ClipToOsmBoundary}" };
            }
            using (AcquireSimExclusive()) {
                return ExecuteMcpToolExclusive(name, args);
            }
        }

        McpToolResult ExecuteMcpToolExclusive(string name, JsonObject args)
        {
            switch (name) {
                case "get_simulation_state": {
                    var state = new {
                        terrainLoaded = _store != null,
                        language = UiStrings.Current == UiLanguage.De ? "de" : "en",
                        widthMetres = _store?.WidthMetres ?? 0,
                        heightMetres = _store?.HeightMetres ?? 0,
                        zRef = _store?.ZRef ?? 0,
                        autoModeActive = _auto.IsActive,
                        viewMode = Viewport.ViewMode,
                        texturesEnabled = Viewport.TexturesEnabled,
                        statusText = StatusText?.Text ?? "",
                        recentStatusLog = SnapshotRecentStatusLog(),
                        workerError = _simWorker?.LastError,
                        workerErrorCount = _simWorker?.ErrorCount ?? 0,
                        effectiveTimeScale = _simWorker?.LastEffectiveTimeScale ?? _requestedTimeScale,
                        visuals = new {
                            terrainShadowsAndAo = Viewport.EnableTerrainShadowsAndAo,
                            showExactCutAtlas = Viewport.ShowExactCutAtlas,
                            atlasChunks = Viewport.AtlasChunkCount,
                            atlasCharts = Viewport.AtlasChartCount,
                            atlasTriangles = Viewport.AtlasTriangleCount,
                            atlasBatches = Viewport.AtlasBatchCount,
                            atlasPendingChunks = _cutAtlasWorker?.PendingCount ?? 0
                        },
                        frameTime = ((Func<object>)(() => {
                            var ft = Viewport.GetFrameTimeSnapshot();
                            return new {
                                fps = Viewport.CurrentFps,
                                samples = ft.SampleCount,
                                p50Ms = Math.Round(ft.P50Ms, 2),
                                p95Ms = Math.Round(ft.P95Ms, 2),
                                maxMs = Math.Round(ft.MaxMs, 2),
                                cpuP50Ms = Math.Round(ft.CpuP50Ms, 2),
                                cpuP95Ms = Math.Round(ft.CpuP95Ms, 2),
                                viewportWidth = Viewport.ViewportWidth,
                                viewportHeight = Viewport.ViewportHeight
                            };
                        }))(),
                        excavatedBankM3 = _store?.ExcavatedM3 ?? 0,
                        dig = _store == null ? null : new {
                            mode = _store.DigMode.ToString(), exactCuts = _store.ExactCuts, gridCuts = _store.GridCuts,
                            fallbackCuts = _store.FallbackCuts, lastFallbackReason = _store.LastFallbackReason,
                            exactMeanMs = _store.ExactCuts > 0 ? _store.ExactCutMsTotal / _store.ExactCuts : 0, exactMaxMs = _store.ExactCutMsMax,
                            undercutCuts = _store.UndercutCuts, undercutColumns = _store.UndercutColumns, refusedCuts = _store.RefusedCuts, lastRefusalReason = _store.LastRefusalReason, unreachableStrips = _store.UnreachableStrips, pulledBackStrips = _store.PulledBackStrips, pullbackRetries = _store.PullbackRetries
                        },
                        coalDeliveredBankM3 = _conveyor.CoalDeliveredBankM3,
                        spoilLooseM3 = _store?.SpoilLooseM3 ?? 0,
                        massBalance = CurrentMassBalance().ToTelemetry(),
                        throughputM3PerHour = _conveyor.CurrentThroughputM3PerHour,
                        conveyor = new {
                            flopGateState = _conveyor.LastFlopGateState.ToString(),
                            flopGateSwitchCount = _conveyor.FlopGateSwitchCount,
                            coalDilutionPercent = _conveyor.CoalDilutionPercent,
                            bunker = new {
                                storedTonnes = _conveyor.Bunker.StoredTonnes,
                                totalDeliveredTonnes = _conveyor.Bunker.TotalDeliveredTonnes,
                                meanCalorificMJPerKg = _conveyor.Bunker.MeanCalorificMJPerKg,
                                meanAshPercent = _conveyor.Bunker.MeanAshPercent,
                                meanSulphurPercent = _conveyor.Bunker.MeanSulphurPercent,
                                qualityClass = _conveyor.Bunker.QualityClass.ToString()
                            }
                        },
                        removedByClass = _store?.RemovedByClass,
                        autoExcavators = _auto.Excavators.Select(e => new { e.Id, e.Label, status = e.StatusLabel, isDown = e.IsDown, isBlocked = e.IsBlockedDownstream, x = e.Pos.X, y = e.Pos.Y, e.Z, e.ExcavatedBankM3, e.CompletedPasses, e.BeltShiftCount }),
                        autoSpreaders = _auto.Spreaders.Select(s => new { s.id, s.label, mode = s.agent.Mode.ToString(), x = s.agent.Pos.X, y = s.agent.Pos.Y, z = s.agent.Z, s.agent.DumpedLooseM3, dumpShiftCount = _auto.GetSpreaderShiftCount(s.id) }),
                        water = _water == null ? null : new {
                            wells = _water.Wells.Count,
                            pumps = _water.Pumps.Count,
                            _water.PumpEfficiency,
                            _water.HorizonDays,
                            pitWaterLevelZ = _lastDarcyResult?.PitWaterLevelZ ?? _lastWaterMetrics?.WaterLevelEndZ,
                            totalEnergyKWh = _lastWaterMetrics?.TotalEnergyKWh,
                            wellPumpedM3 = _lastWaterMetrics?.WellPumpedM3
                        },
                        darcy = _lastDarcyResult == null ? null : new {
                            _lastDarcyResult.Converged,
                            tetCount = _lastDarcyResult.Mesh?.Tets.Count ?? 0,
                            _lastDarcyResult.PitWaterLevelZ,
                            _lastDarcyResult.TotalSeepageM3PerDay,
                            _lastDarcyResult.TotalWellSinkM3PerDay,
                            _lastDarcyResult.MaxDrawdownM
                        },
                        qualityModel = _qualityModel == null ? null : new {
                            ok = _qualityModel.Ok,
                            status = _qualityModel.Status.ToString(),
                            synthetic = _qualityModel.Synthetic,
                            _qualityModel.Seed,
                            boreholes = _qualityModel.Boreholes.Count,
                            _qualityModel.WholeTotalTonnes,
                            _qualityModel.RemainingTotalTonnes
                        },
                        slopeStability = _lastSlopeReport == null ? null : new {
                            certified = _lastSlopeReport.Certified,
                            disclaimer = _lastSlopeReport.Disclaimer,
                            situation = _lastSlopeReport.Situation.ToString(),
                            pumpedBishopFs = _lastSlopeReport.PumpedLem.BishopFs,
                            unpumpedBishopFs = _lastSlopeReport.UnpumpedLem.BishopFs,
                            _lastSlopeReport.DeltaFsFromPumping,
                            pumpedFemSsr = _lastSlopeReport.PumpedFemSsr.StrengthReductionFactor
                        },
                        lifecycle = _lastLifecycleReport == null ? null : new {
                            _lastLifecycleReport.TotalCoalTonnes,
                            _lastLifecycleReport.OverallStrippingRatio,
                            _lastLifecycleReport.PeakSubsidenceM,
                            _lastLifecycleReport.EquilibriumLakeZ,
                            _lastLifecycleReport.YearsTo95PctFill
                        }
                    };
                    return new McpToolResult { Text = JsonSerializer.Serialize(state) };
                }

                case "sample_terrain_and_geology": {
                    if (_store == null) return new McpToolResult { Text = "Terrain not loaded yet.", IsError = true };
                    float x0 = Math.Clamp(args["x0"]?.GetValue<float>() ?? 0f, 0f, (float)_store.WidthMetres);
                    float y0 = Math.Clamp(args["y0"]?.GetValue<float>() ?? 0f, 0f, (float)_store.HeightMetres);
                    float x1 = Math.Clamp(args["x1"]?.GetValue<float>() ?? (float)_store.WidthMetres, 0f, (float)_store.WidthMetres);
                    float y1 = Math.Clamp(args["y1"]?.GetValue<float>() ?? (float)_store.HeightMetres, 0f, (float)_store.HeightMetres);
                    float stepM = Math.Max(20f, args["stepM"]?.GetValue<float>() ?? 250f);
                    while ((x1 - x0) / stepM > 20 || (y1 - y0) / stepM > 20) stepM *= 1.5f;
                    var samples = new List<object>();
                    for (float y = y0; y <= y1; y += stepM) {
                        for (float x = x0; x <= x1; x += stepM) {
                            float z = _store.SampleHeight(x, y);
                            float slopeDeg = MathF.Atan(_store.Gradient(x, y, 8.0)) * 180f / MathF.PI;
                            double hz = _store.LocalHorizonZRef(x, y);
                            samples.Add(new { x, y, z, slopeDeg, horizonZRef = hz, depthBelowHorizon = hz - z });
                        }
                    }
                    return new McpToolResult { Text = JsonSerializer.Serialize(new { stepM, count = samples.Count, samples }) };
                }

                case "set_view_mode": {
                    int mode = Math.Clamp(args["mode"]?.GetValue<int>() ?? 0, 0, 4);
                    SetViewMode(mode);
                    if (ViewModeCombo != null) ViewModeCombo.SelectedIndex = mode;
                    return new McpToolResult { Text = $"ViewMode set to {mode}" };
                }

                case "set_visual_options": {
                    // Parse & validate all arguments before mutating any state (atomic validation)
                    bool? shadowsAo = args["terrainShadowsAndAo"] != null ? args["terrainShadowsAndAo"].GetValue<bool>() : null;
                    bool? showCutAtlas = args["showExactCutAtlas"] != null ? args["showExactCutAtlas"].GetValue<bool>() : null;
                    bool maximize = args["maximize"] != null && args["maximize"].GetValue<bool>();
                    float? timeScale = null;
                    if (args["timeScale"] != null) {
                        float rawTs = args["timeScale"].GetValue<float>();
                        if (!float.IsFinite(rawTs))
                            return new McpToolResult { Text = "timeScale must be a finite number.", IsError = true };
                        timeScale = Math.Clamp(rawTs, 1f, 3000f);
                    }
                    bool resetFrameStats = args["resetFrameStats"] != null && args["resetFrameStats"].GetValue<bool>();

                    if (shadowsAo.HasValue) {
                        Viewport.EnableTerrainShadowsAndAo = shadowsAo.Value;
                        if (TerrainAoShadowCheck != null) TerrainAoShadowCheck.IsChecked = shadowsAo.Value;
                    }
                    if (showCutAtlas.HasValue) {
                        Viewport.ShowExactCutAtlas = showCutAtlas.Value;
                        if (CutAtlasCheck != null) CutAtlasCheck.IsChecked = showCutAtlas.Value;
                        System.Threading.Volatile.Write(ref _cutAtlasEnabled, showCutAtlas.Value);
                        if (showCutAtlas.Value) _simWorker?.RequestOverlayRefresh();
                    }
                    if (maximize)
                        WindowState = WindowState.Maximized;
                    if (timeScale.HasValue) {
                        _requestedTimeScale = timeScale.Value;
                        Viewport.TimeScale = timeScale.Value;
                        if (TimeSlider != null) TimeSlider.Value = Math.Clamp(timeScale.Value, TimeSlider.Minimum, TimeSlider.Maximum);
                    }
                    if (resetFrameStats)
                        Viewport.ResetFrameTimeStats();
                    return new McpToolResult {
                        Text = JsonSerializer.Serialize(new {
                            terrainShadowsAndAo = Viewport.EnableTerrainShadowsAndAo,
                            showExactCutAtlas = Viewport.ShowExactCutAtlas,
                            viewportWidth = Viewport.ViewportWidth,
                            viewportHeight = Viewport.ViewportHeight
                        })
                    };
                }

                case "set_camera": {
                    string modeStr = (args["mode"]?.GetValue<string>() ?? "").Trim().ToLowerInvariant();
                    if (modeStr == "cab") { Viewport.CameraMode = ViewportCameraMode.Cab; Viewport.CabLookYaw = 0f; Viewport.CabLookPitch = 0f; UpdateEgoButtonsUi(); }
                    else if (modeStr == "chase") { Viewport.CameraMode = ViewportCameraMode.Chase; UpdateEgoButtonsUi(); }
                    else if (modeStr == "orbit") { Viewport.CameraMode = ViewportCameraMode.Orbit; UpdateEgoButtonsUi(); }
                    string preset = args["preset"]?.GetValue<string>();
                    if (!string.IsNullOrEmpty(preset)) FocusCameraBookmark(preset);
                    if (args["targetX"] != null && args["targetY"] != null) {
                        float tx = args["targetX"].GetValue<float>(), ty = args["targetY"].GetValue<float>();
                        float tz = args["targetZ"]?.GetValue<float>() ?? (_store?.SampleHeight(tx, ty) ?? 0f);
                        Viewport.Target = new Vector3(tx, ty, tz);
                    }
                    if (args["orbitDist"] != null) Viewport.OrbitDist = Math.Max(50f, args["orbitDist"].GetValue<float>());
                    return new McpToolResult { Text = $"Camera updated (mode={Viewport.CameraMode})" };
                }

                case "take_over_excavator": {
                    if (_store == null) return new McpToolResult { Text = "Terrain not loaded yet.", IsError = true };
                    string unitId = args["unitId"]?.GetValue<string>() ?? _auto.Excavators.FirstOrDefault()?.Id ?? "Bagger_1";
                    string camStr = (args["camera"]?.GetValue<string>() ?? "cab").Trim().ToLowerInvariant();
                    ViewportCameraMode camMode = camStr == "chase" ? ViewportCameraMode.Chase : camStr == "orbit" ? ViewportCameraMode.Orbit : ViewportCameraMode.Cab;
                    bool ok = TakeOverEgoControl(unitId, camMode);
                    return new McpToolResult { Text = JsonSerializer.Serialize(new { ok, unitId = _auto.ManualExcavatorId, camera = Viewport.CameraMode.ToString() }), IsError = !ok };
                }

                case "release_excavator": {
                    bool resumed = ReleaseEgoControl();
                    return new McpToolResult { Text = JsonSerializer.Serialize(new { released = true, resumedAuto = resumed, camera = Viewport.CameraMode.ToString() }) };
                }

                case "get_perf_trace": {
                    return new McpToolResult { Text = BuildPerfTraceJson() };
                }

                case "set_dig_mode": {
                    if (!McpArgValidation.TryGetOptionalString(args, "mode", "", out string msRaw, out string msErr))
                        return new McpToolResult { Text = msErr, IsError = true };
                    string ms = (msRaw ?? "").Trim().ToLowerInvariant();
                    if (ms == "exact" || ms == "boolean") _digMode = DigMode.ExactBoolean;
                    else if (ms == "grid" || ms == "heightgrid") _digMode = DigMode.HeightGrid;
                    else return new McpToolResult { Text = "Parameter 'mode' must be 'exact' or 'grid'.", IsError = true };
                    if (_store != null) _store.DigMode = _digMode;
                    if (ExactDigCheck != null) ExactDigCheck.IsChecked = _digMode == DigMode.ExactBoolean;
                    PublishImmediateSnapshot();
                    return new McpToolResult { Text = JsonSerializer.Serialize(new { mode = _digMode.ToString(), summary = _store?.DigSummary() }) };
                }

                case "get_dig_log": {
                    if (_store == null) return new McpToolResult { Text = "Terrain not loaded yet.", IsError = true };
                    int last = Math.Clamp(args["last"]?.GetValue<int>() ?? 50, 1, DgmTileStore.DigLogLimit);
                    var log = _store.DigLog;
                    var rows = new List<object>();
                    for (int i = Math.Max(0, log.Count - last); i < log.Count; ++i) {
                        var r = log[i];
                        rows.Add(new { seq = r.Seq, used = r.UsedMode.ToString(), fellBack = r.FellBack, reason = r.Reason, chunks = r.ChunksCut, ms = r.Ms,
                            trisBefore = r.TrisBefore, trisAfter = r.TrisAfter, exactM3 = r.ExactRemovedM3, analyticM3 = r.AnalyticSweepM3, gridM3 = r.GridRemovedM3,
                            overhangCells = r.OverhangCells, seamMismatches = r.SeamMismatches });
                    }
                    return new McpToolResult { Text = JsonSerializer.Serialize(new { summary = _store.DigSummary(), cuts = rows }) };
                }

                case "set_language": {
                    if (!McpArgValidation.TryGetOptionalString(args, "language", "", out string lsRaw, out string lsErr))
                        return new McpToolResult { Text = lsErr, IsError = true };
                    string ls = (lsRaw ?? "").Trim().ToLowerInvariant();
                    UiLanguage lang;
                    if (ls == "de" || ls == "german" || ls == "deutsch") lang = UiLanguage.De;
                    else if (ls == "en" || ls == "english") lang = UiLanguage.En;
                    else return new McpToolResult { Text = "Parameter 'language' must be 'en' or 'de'.", IsError = true };
                    ApplyLanguage(lang);
                    return new McpToolResult { Text = JsonSerializer.Serialize(new { language = lang == UiLanguage.De ? "de" : "en" }) };
                }

                case "start_auto_mode": {
                    if (_store == null) return new McpToolResult { Text = "Terrain not loaded yet.", IsError = true };
                    int nExc = Math.Clamp(args["excavators"]?.GetValue<int>() ?? AutoMineCoordinator.DefaultExcavators, 1, 4);
                    int nSp = Math.Clamp(args["spreaders"]?.GetValue<int>() ?? 3, 1, 3);
                    if (!McpArgValidation.TryGetOptionalPolygon(args, "excZone", out List<Vector2> ez, out string ezErr))
                        return new McpToolResult { Text = ezErr, IsError = true };
                    if (!McpArgValidation.TryGetOptionalPolygon(args, "dumpZone", out List<Vector2> dz, out string dzErr))
                        return new McpToolResult { Text = dzErr, IsError = true };
                    _simWorker?.ClearError();
                    string msg = _auto.BuildAndStart(_store, _conveyor, nExc, nSp, ReadOptions(), ez, dz);
                    PublishImmediateSnapshot(includeOverlay: true);
                    Say(msg);
                    return new McpToolResult { Text = msg };
                }

                case "stop_simulation": {
                    _scanCancel = true;
                    _auto.Stop();
                    Stop_Click(this, new RoutedEventArgs());
                    RefreshOverlay();
                    return new McpToolResult { Text = "Simulation stopped." };
                }

                case "shift_dump_conveyor": {
                    if (_store == null) return new McpToolResult { Text = "Terrain not loaded yet.", IsError = true };
                    float offset = args["offsetM"]?.GetValue<float>() ?? -30f;
                    _conveyor.ShiftDumpConveyor(_store, offset);
                    _spreader.RefreshBenchPlanum(_store, _conveyor.DumpBenchSegment);
                    _spreader.SyncPoseFromBsw(_store, _conveyor.DumpBenchSegment);
                    _conveyor.UpdateBswAndSpreader(_store, _spreader.BswPos, _spreader.Pos);
                    RefreshOverlay();
                    return new McpToolResult { Text = $"Shifted dump conveyor by {offset:F1} m" };
                }

                case "place_machine": {
                    if (_store == null) return new McpToolResult { Text = "Terrain not loaded yet.", IsError = true };
                    if (args["x"] == null || args["y"] == null)
                        return new McpToolResult { Text = "Both 'x' and 'y' coordinates (metres) are required.", IsError = true };
                    string kind = (args["kind"]?.GetValue<string>() ?? "").Trim().ToLowerInvariant();
                    if (kind != "excavator" && kind != "spreader")
                        return new McpToolResult { Text = "Parameter 'kind' must be 'excavator' or 'spreader'.", IsError = true };
                    float x = args["x"].GetValue<float>(), y = args["y"].GetValue<float>();
                    DumpMode? dm = null;
                    string ms = (args["mode"]?.GetValue<string>() ?? "").Trim().ToLowerInvariant();
                    if (ms == "low" || ms == "tief") dm = DumpMode.Tiefschuettung;
                    else if (ms == "high" || ms == "hoch") dm = DumpMode.Hochschuettung;
                    else if (ms == "fan" || ms == "schwenk") dm = DumpMode.Schwenkbetrieb;
                    string msg = PlaceMachineAt(kind == "spreader", new Vector2(x, y), dm);
                    return new McpToolResult { Text = msg };
                }

                case "capture_viewport_png": {
                    byte[] png = Viewport.CapturePng();
                    if (png == null) return new McpToolResult { Text = "Viewport not ready.", IsError = true };
                    return new McpToolResult { Text = $"Captured {png.Length} bytes PNG", PngBytes = png };
                }

                case "optimize_mining_plan": {
                    if (_store == null) return new McpToolResult { Text = "Terrain not loaded yet.", IsError = true };
                    int nExc = Math.Clamp(args["excavators"]?.GetValue<int>() ?? AutoMineCoordinator.DefaultExcavators, 1, 4);
                    int nSp = Math.Clamp(args["spreaders"]?.GetValue<int>() ?? 3, 1, 3);
                    int rollouts = Math.Clamp(args["rollouts"]?.GetValue<int>() ?? 80, 10, 300);
                    bool apply = args["apply"]?.GetValue<bool>() ?? true;
                    var opt = SliceOptimizer.Optimize(_store, nExc, ReadOptions(), rollouts, _excZone.Count >= 3 ? _excZone : null);
                    if (apply) {
                        _simWorker?.ClearError();
                        _auto.StartOptimized(_store, _conveyor, opt, nSp, _dumpZone.Count >= 3 ? _dumpZone : null);
                        PublishImmediateSnapshot(includeOverlay: true);
                        Say(opt.Summary);
                    }
                    return new McpToolResult {
                        Text = JsonSerializer.Serialize(new {
                            opt.Summary, opt.CoalBankM3, opt.OverburdenBankM3,
                            opt.P10CoalM3, opt.P50CoalM3, opt.P90CoalM3,
                            opt.SensitivityShiftM, sensitivityNote = DemoLabels.SensitivityStudyEn,
                            opt.RolloutsEvaluated, benches = opt.SelectedBenches.Count
                        })
                    };
                }

                case "set_water_well": return ExecuteSetWaterWellTool(args);
                case "set_water_pump": return ExecuteSetWaterPumpTool(args);
                case "set_section_overlay": return ExecuteSetSectionOverlayTool(args);
                case "evaluate_mine_lifecycle": return ExecuteEvaluateLifecycleTool(args);
                case "set_lifecycle_overlay": return ExecuteSetLifecycleOverlayTool(args);
                case "clear_certified_slope": return ExecuteClearCertifiedSlopeTool();
                case "undo_terrain_edit": return ExecuteUndoTerrainEditTool();

                default:
                    return new McpToolResult { Text = $"Unknown tool: {name}", IsError = true };
            }
        }

        void Excavator_Changed(object sender, SelectionChangedEventArgs e)
        {
            if (!_init) return;
            _spec = ExcavatorSpec.Presets[Math.Clamp(ExcavatorCombo.SelectedIndex, 0, ExcavatorSpec.Presets.Length - 1)];
            Viewport.SetExcavatorSpec(_spec);
            if (_mode == Mode.Path && _marks.Count >= 2) RebuildPlan();
        }

        static bool IsCameraKey(Key k) => k == Key.W || k == Key.A || k == Key.S || k == Key.D || k == Key.Q || k == Key.E || k == Key.F;

        static bool IsEgoControlKey(Key k)
            => k == Key.W || k == Key.A || k == Key.S || k == Key.D
            || k == Key.Left || k == Key.Right || k == Key.Up || k == Key.Down
            || k == Key.Space || k == Key.C || k == Key.Escape
            || k == Key.LeftShift || k == Key.RightShift;

        void Window_PreviewKeyDown(object sender, KeyEventArgs e)
        {
            if (Keyboard.FocusedElement is System.Windows.Controls.Primitives.TextBoxBase) return;
            Key k = e.Key == Key.System ? e.SystemKey : e.Key;
            if (k == Key.Escape && CancelDriveSearch()) {
                e.Handled = true;
                return;
            }
            if (!e.IsRepeat) Viewport.SetKey(k, true);
            if (Viewport.EgoControlActive && IsEgoControlKey(k)) e.Handled = true;
            else if (IsCameraKey(k)) e.Handled = true;
        }

        void Window_PreviewKeyUp(object sender, KeyEventArgs e)
        {
            if (Keyboard.FocusedElement is System.Windows.Controls.Primitives.TextBoxBase) return;
            Key k = e.Key == Key.System ? e.SystemKey : e.Key;
            Viewport.SetKey(k, false);
            if (Viewport.EgoControlActive && IsEgoControlKey(k)) e.Handled = true;
            else if (IsCameraKey(k)) e.Handled = true;
        }

        // ------------------------------------------------------------------ Ego Mode (Step 4)

        string SelectedEgoUnitId()
        {
            if (EgoUnitCombo?.SelectedItem is ComboBoxItem item && item.Tag is string tag && !string.IsNullOrEmpty(tag))
                return tag;
            return _auto.Excavators.FirstOrDefault()?.Id ?? "Bagger_1";
        }

        bool TakeOverEgoControl(string unitId, ViewportCameraMode initialCamera = ViewportCameraMode.Cab)
        {
            if (_store == null) { Say(UiStrings.Current == UiLanguage.De ? "Bitte zuerst das Gelände laden." : "Load terrain first."); return false; }
            bool ok;
            int unitIdx = -1;
            using (AcquireSimExclusive()) {
                if (!_auto.IsActive) {
                    if (!_auto.HasMachines) {
                        int nExc = (int)(AutoExcCountSlider?.Value ?? AutoMineCoordinator.DefaultExcavators);
                        int nSp = (int)(AutoSpreaderCountSlider?.Value ?? 2);
                        _simWorker?.ClearError();
                        _auto.BuildAndStart(_store, _conveyor, nExc, nSp, ReadOptions());
                    } else {
                        // Resume coordinator if parked with machines
                        _simWorker?.ClearError();
                        int nExc = (int)(AutoExcCountSlider?.Value ?? AutoMineCoordinator.DefaultExcavators);
                        int nSp = (int)(AutoSpreaderCountSlider?.Value ?? 2);
                        _auto.BuildAndStart(_store, _conveyor, nExc, nSp, ReadOptions());
                    }
                }
                if (_auto.Excavators.All(e => e.Id != unitId) && _auto.Excavators.Count > 0)
                    unitId = _auto.Excavators[0].Id;
                ok = _auto.TakeOverExcavator(unitId, _store, _conveyor);
                if (ok) {
                    unitIdx = _auto.Excavators.FindIndex(e => e.Id == unitId);
                    var hSnap = _store.CaptureHeightSnapshot();
                    _egoEngine.Attach(_auto.Excavators[unitIdx], unitIdx, hSnap);
                    Viewport.SetLiveEgoPose(_egoEngine.LatestPose, hSnap);
                }
                PublishImmediateSnapshot(includeOverlay: true);
            }
            if (!ok) return false;
            _egoWheelOn = false;
            Viewport.ControlledExcavatorIndex = unitIdx;
            Viewport.EgoControlActive = true;
            Viewport.CameraMode = initialCamera;
            Viewport.CabLookYaw = 0f;
            Viewport.CabLookPitch = 0f;
            Viewport.ChaseYawOffset = 0f;
            Viewport.ChasePitchRad = 0.36f;
            Viewport.ChaseDistM = 165f;
            Viewport.ClearKeys();
            Viewport.FocusViewport();
            PublishManualInputToWorker(default);
            UpdateEgoButtonsUi();
            Say(UiStrings.Current == UiLanguage.De
                ? $"Ego-Modus aktiv ({unitId}) · W/S Fahren, A/D Lenken, ←/→ Schwenken, ↑/↓ Ausleger, Leertaste Rad, C Kamera, Esc Freigeben."
                : $"Ego mode active ({unitId}) · W/S drive, A/D steer, ←/→ slew, ↑/↓ boom, Space wheel, C camera, Esc release.");
            return true;
        }

        bool ReleaseEgoControl()
        {
            if (!Viewport.EgoControlActive && string.IsNullOrEmpty(_auto.ManualExcavatorId)) return false;
            bool resumed;
            using (AcquireSimExclusive()) {
                var touched = new HashSet<int>();
                resumed = _auto.ReleaseExcavator(_store, _conveyor, touched);
                if (touched.Count > 0) Viewport.UpdateTileSlices(touched.ToList());
                PublishImmediateSnapshot(includeOverlay: true);
            }
            _egoWheelOn = false;
            Viewport.EgoControlActive = false;
            Viewport.SetLiveEgoPose(null, null);
            Viewport.SetPendingEgoSweeps(null);
            ClearEgoReason();
            Viewport.ResetEgoPoseSmoothing();
            Viewport.ControlledExcavatorIndex = -1;
            Viewport.CameraMode = ViewportCameraMode.Orbit;
            Viewport.ClearKeys();
            PublishManualInputToWorker(default);
            UpdateEgoButtonsUi();
            Say(resumed
                ? (UiStrings.Current == UiLanguage.De ? "Steuerung an Auto-Modus übergeben (Bagger fährt ohne Teleport zurück)." : "Control released to Auto mode (excavator drives back without teleport).")
                : (UiStrings.Current == UiLanguage.De ? "Steuerung übergeben: keine Strossen-Station im Steigungslimit erreichbar (Gerät blockiert)." : "Control released: no bench station reachable within grade limit (unit blocked)."));
            return resumed;
        }

        void CycleEgoCamera()
        {
            Viewport.CameraMode = Viewport.CameraMode switch {
                ViewportCameraMode.Orbit => ViewportCameraMode.Cab,
                ViewportCameraMode.Cab => ViewportCameraMode.Chase,
                _ => ViewportCameraMode.Orbit
            };
            if (Viewport.CameraMode == ViewportCameraMode.Cab) {
                Viewport.CabLookYaw = 0f;
                Viewport.CabLookPitch = 0f;
            }
            if (Viewport.EgoControlActive) Viewport.FocusViewport();
            UpdateEgoButtonsUi();
        }

        void ToggleEgoWheel()
        {
            if (!Viewport.EgoControlActive) return;
            _egoWheelOn = !_egoWheelOn;
            Viewport.FocusViewport();
            UpdateEgoButtonsUi();
        }

        void EgoFunSpeedSlider_PreviewMouseUp(object sender, MouseButtonEventArgs e)
        {
            if (Viewport.EgoControlActive) Viewport.FocusViewport();
        }

        void UpdateEgoButtonsUi()
        {
            bool ego = Viewport.EgoControlActive;
            if (EgoReleaseBtn != null) EgoReleaseBtn.IsEnabled = ego;
            if (EgoWheelBtn != null) {
                EgoWheelBtn.IsEnabled = ego;
                EgoWheelBtn.Content = UiStrings.Get(_egoWheelOn ? "EgoWheelOnBtn" : "EgoWheelOffBtn");
            }
            string camName = Viewport.CameraMode.ToString();
            if (EgoCameraBtn != null) EgoCameraBtn.Content = UiStrings.Format("EgoCameraBtnFmt", camName);
            if (EgoHudCamBtn != null) EgoHudCamBtn.Content = UiStrings.Format("EgoCameraBtnFmt", camName);
            if (EgoFunSpeedLabel != null) EgoFunSpeedLabel.Text = UiStrings.Format("EgoFunSpeedLabelFmt", _egoFunSpeedScale);
            if (EgoHudPanel != null) EgoHudPanel.Visibility = ego ? Visibility.Visible : Visibility.Collapsed;
        }

        void ApplyEgoHudToUi(EgoHudSnapshot hud, bool de)
        {
            if (EgoHudPanel == null) return;
            if (hud == null || !hud.IsActive) {
                EgoHudPanel.Visibility = Visibility.Collapsed;
                return;
            }
            EgoHudPanel.Visibility = Visibility.Visible;
            if (hud.UnitIndex >= 0) Viewport.ControlledExcavatorIndex = hud.UnitIndex;
            if (EgoHudTitleText != null) {
                string funBadge = hud.ReallyFunMode ? " [REALLY FUN]" : "";
                string titleTxt = $"EGO: {hud.UnitLabel} [{Viewport.CameraMode}]{funBadge}";
                if (EgoHudTitleText.Text != titleTxt) EgoHudTitleText.Text = titleTxt;
            }
            if (EgoHudMetricsText != null) {
                string wheelTxt = hud.WheelOn ? (de ? "AN" : "ON") : (de ? "AUS" : "OFF");
                string keysTxt = Viewport?.ActiveEgoKeysText ?? "none";
                string aheadTxt = string.IsNullOrEmpty(hud.LookaheadText) ? "" : $" · {hud.LookaheadText}";
                string mTxt = de
                    ? $"Tasten: [{keysTxt}] · Geschw.: {hud.SpeedMs:F2} m/s · Neigung: {hud.GroundSlopeDeg:F1}° (Quer {hud.CrossSlopeDeg:F1}° / Limit {hud.GradeLimitDeg:F1}°) · Ausleger: {hud.BoomPitchDeg:F1}° · Rad: {wheelTxt} · Band: {hud.BeltFillPct:F0}% · Abbau: {hud.ManualBankM3:N0} m³ · Zeit: {hud.FunSpeedTimeScale:F0}x{aheadTxt}"
                    : $"Keys: [{keysTxt}] · Speed: {hud.SpeedMs:F2} m/s · Slope: {hud.GroundSlopeDeg:F1}° (cross {hud.CrossSlopeDeg:F1}° / lim {hud.GradeLimitDeg:F1}°) · Pitch: {hud.BoomPitchDeg:F1}° · Wheel: {wheelTxt} · Belt: {hud.BeltFillPct:F0}% · Dug: {hud.ManualBankM3:N0} m³ · Time: {hud.FunSpeedTimeScale:F0}x{aheadTxt}";
                if (EgoHudMetricsText.Text != mTxt) EgoHudMetricsText.Text = mTxt;
            }
        }

        void UpdateFpsHudBadge()
        {
            if (HudFpsText == null || Viewport == null) return;
            var fp = Viewport.GetFramePerfSummary();
            var wp = SnapshotWorkerPerfTrace();
            HudFpsText.Text = FormattableString.Invariant(
                $"FPS: {fp.Fps} ({fp.Width}x{fp.Height}) | Frame p50/p95: {fp.GapP50Ms:F1}/{fp.GapP95Ms:F1} ms (Draw {fp.DrawP50Ms:F1}, Pres {fp.PresentP50Ms:F1}, Tick {fp.TickP50Ms:F1}) | Sim: {wp.p50:F1}/{wp.p95:F1} ms ({wp.hz:F0} Hz)");
            HudFpsText.Foreground = fp.Fps >= 45
                ? System.Windows.Media.Brushes.LightGreen
                : fp.Fps >= 20
                    ? System.Windows.Media.Brushes.Gold
                    : System.Windows.Media.Brushes.Salmon;
        }

        string BuildPerfTraceJson()
        {
            var fp = Viewport.GetFramePerfSummary();
            var wp = SnapshotWorkerPerfTrace();
            var spikes = Viewport.GetRecentFrameSpikes();
            var payload = new {
                fps = fp.Fps,
                viewport = new { fp.Width, fp.Height },
                egoActive = Viewport.EgoControlActive,
                cameraMode = Viewport.CameraMode.ToString(),
                activeKeys = Viewport.ActiveEgoKeysText,
                frameMs = new {
                    gapP50 = Math.Round(fp.GapP50Ms, 2),
                    gapP95 = Math.Round(fp.GapP95Ms, 2),
                    gapMax = Math.Round(fp.GapMaxMs, 2),
                    cpuP50 = Math.Round(fp.CpuP50Ms, 2),
                    cpuP95 = Math.Round(fp.CpuP95Ms, 2),
                    cpuMax = Math.Round(fp.CpuMaxMs, 2),
                    tickP50 = Math.Round(fp.TickP50Ms, 2),
                    tickP95 = Math.Round(fp.TickP95Ms, 2),
                    tickMax = Math.Round(fp.TickMaxMs, 2),
                    drawP50 = Math.Round(fp.DrawP50Ms, 2),
                    drawP95 = Math.Round(fp.DrawP95Ms, 2),
                    drawMax = Math.Round(fp.DrawMaxMs, 2),
                    presentP50 = Math.Round(fp.PresentP50Ms, 2),
                    presentP95 = Math.Round(fp.PresentP95Ms, 2),
                    presentMax = Math.Round(fp.PresentMaxMs, 2),
                    atlasMax = Math.Round(fp.AtlasMaxMs, 2),
                    spikeCount = fp.SpikeCount
                },
                workerMs = new {
                    p50 = Math.Round(wp.p50, 2),
                    p95 = Math.Round(wp.p95, 2),
                    max = Math.Round(wp.max, 2),
                    simHz = Math.Round(wp.hz, 1)
                },
                egoEngine = new {
                    active = _egoEngine.IsActive,
                    lastFrameStepMs = Math.Round(_egoEngine.LastFrameStepMs, 3),
                    maxFrameStepMs = Math.Round(_egoEngine.MaxFrameStepMs, 3),
                    enqueuedCuts = _egoEngine.EnqueuedCutCount,
                    pendingCuts = _egoEngine.PendingCutCount
                },
                backgroundJobs = new {
                    planSubmitted = _auto.BackgroundPlanner.JobsSubmitted,
                    planCommitted = _auto.BackgroundPlanner.JobsCommitted,
                    planRejectedStale = _auto.BackgroundPlanner.JobsRejectedStale,
                    beltRegrades = _conveyor.BeltRegrades,
                    settledUnreducibleBelts = _conveyor.SettledUnreducibleBelts,
                    faceLimitCacheHits = _store?.FaceLimitCacheHits ?? 0,
                    faceLimitCacheMisses = _store?.FaceLimitCacheMisses ?? 0
                },
                recentFrameSpikes = spikes,
                recentEgoSteps = wp.egoEvents
            };
            return JsonSerializer.Serialize(payload, new JsonSerializerOptions { WriteIndented = true });
        }

        void CopyPerfTrace_Click(object sender, RoutedEventArgs e)
        {
            try {
                System.Windows.Clipboard.SetText(BuildPerfTraceJson());
                Say("Copied live FPS + frame/sim/ego trace JSON to clipboard.");
            } catch (Exception ex) {
                Say("Clipboard copy failed: " + ex.Message);
            }
            if (Viewport.EgoControlActive) Viewport.FocusViewport();
        }

        void EgoTakeOver_Click(object sender, RoutedEventArgs e) => TakeOverEgoControl(SelectedEgoUnitId(), ViewportCameraMode.Cab);
        void EgoRelease_Click(object sender, RoutedEventArgs e) => ReleaseEgoControl();
        void EgoCamera_Click(object sender, RoutedEventArgs e) => CycleEgoCamera();
        void EgoWheel_Click(object sender, RoutedEventArgs e) => ToggleEgoWheel();

        void EgoFunSpeed_Changed(object sender, RoutedPropertyChangedEventArgs<double> e)
        {
            if (!_init) return;
            _egoFunSpeedScale = (float)Math.Clamp(e.NewValue, 1.0, ManualExcavatorController.MaxFunSpeedMultiplier);
            UpdateEgoButtonsUi();
        }

        void EgoOptions_Changed(object sender, RoutedEventArgs e)
        {
            if (!_init) return;
            _egoIgnoreBreakdowns = EgoIgnoreBreakdownsCheck?.IsChecked == true;
            _egoReallyFunMode = EgoReallyFunCheck?.IsChecked == true;
            if (Viewport.EgoControlActive) Viewport.FocusViewport();
        }

        // ------------------------------------------------------------------ Optional GLB 3D Machine Model (Step 5)

        void LoadLocalGlb_Click(object sender, RoutedEventArgs e)
        {
            var dlg = new Microsoft.Win32.OpenFileDialog {
                Title = "Load local GLB 2.0 excavator model (bring-your-own)",
                Filter = "glTF Binary (*.glb)|*.glb|All files (*.*)|*.*"
            };
            if (dlg.ShowDialog() != true) return;
            ApplyExternalGlbFile(dlg.FileName, "Local GLB");
        }

        async void DownloadCc0Model_Click(object sender, RoutedEventArgs e)
        {
            var entry = MachineModelLoader.MintCc0Excavator;
            if (ModelStatusText != null) ModelStatusText.Text = $"Downloading CC0 model ({entry.Licence}) and verifying SHA-256...";
            try {
                string cached = await MachineModelLoader.DownloadVerifiedCc0Async(
                    new Uri(entry.DownloadUrl), entry.ExpectedSha256, entry.FileName);
                ApplyExternalGlbFile(cached, $"{entry.DisplayName} [{entry.Licence}]");
            } catch (Exception ex) {
                Viewport.ClearExternalExcavatorModel();
                if (ModelStatusText != null) ModelStatusText.Text = $"CC0 download/verification failed (procedural kept): {ex.Message}";
                Say("External model download refused: " + ex.Message);
            }
        }

        void ResetProceduralModel_Click(object sender, RoutedEventArgs e)
        {
            Viewport.ClearExternalExcavatorModel();
            if (ModelStatusText != null) ModelStatusText.Text = "Active: Procedural articulated BWE (default).";
        }

        void ApplyExternalGlbFile(string glbPath, string sourceLabel)
        {
            try {
                MachineModelSidecar sidecar = null;
                string sidecarPath = System.IO.Path.ChangeExtension(glbPath, ".json");
                if (System.IO.File.Exists(sidecarPath))
                    sidecar = MachineModelSidecar.LoadFile(sidecarPath);

                var scene = MachineModelLoader.LoadGlbFile(glbPath);
                var loaded = MachineModelLoader.FitAndSplitExcavator(scene, _spec, sidecar);
                Viewport.SetExternalExcavatorModel(loaded);
                string warn = string.IsNullOrEmpty(loaded.ScaleWarning) ? "" : $" | {loaded.ScaleWarning}";
                if (ModelStatusText != null)
                    ModelStatusText.Text = $"Active: {sourceLabel} ({loaded.TotalTriangles:N0} tris, {loaded.SplitTier}) — {loaded.SplitDiagnostic}{warn}";
                Say($"Loaded external GLB ({loaded.SplitTier}): {loaded.SplitDiagnostic}");
            } catch (Exception ex) {
                Viewport.ClearExternalExcavatorModel();
                if (ModelStatusText != null) ModelStatusText.Text = $"GLB refused (procedural kept): {ex.Message}";
                Say("GLB model refused: " + ex.Message);
            }
        }
    }
}

