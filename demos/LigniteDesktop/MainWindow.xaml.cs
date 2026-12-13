using System;
using System.Collections.Generic;
using System.Linq;
using System.Numerics;
using System.Text.Json;
using System.Text.Json.Nodes;
using System.Threading.Tasks;
using System.Windows;
using System.Windows.Controls;
using System.Windows.Input;
using G3Demos.Demos;

namespace LigniteDesktop
{
    public partial class MainWindow : Window
    {
        enum Mode { Drive, Single, Path, Dump, ExcZone, DumpZone, Well }

        DgmTileStore _store;
        ExcavatorSpec _spec = ExcavatorSpec.Bagger288;
        Mode _mode = Mode.Drive;
        readonly List<Vector2> _marks = new List<Vector2>();
        readonly List<Vector2> _dumpMarks = new List<Vector2>();
        readonly List<Vector2> _excZone = new List<Vector2>();
        readonly List<Vector2> _dumpZone = new List<Vector2>();
        List<MiningPass> _plan = new List<MiningPass>();
        List<Vector2> _driveRoute;
        readonly ConveyorNetwork _conveyor = new ConveyorNetwork();
        readonly SpreaderAgent _spreader = new SpreaderAgent();
        readonly AutoMineCoordinator _auto = new AutoMineCoordinator();
        McpBridgeServer _mcp;
        double _overlayTimer;
        bool _init, _running, _cancel, _loading;
        Vector3? _lastCursor;
        int _lastFps;

        public MainWindow()
        {
            Environment.CurrentDirectory = AppContext.BaseDirectory;
            InitializeComponent();
            Viewport.OnTerrainClicked += Viewport_OnTerrainClicked;
            Viewport.OnTerrainLeftDown += HandleTerrainLeftDown;
            Viewport.OnTerrainDrag += HandleTerrainDrag;
            Viewport.OnTerrainDragEnd += HandleTerrainDragEnd;
            Viewport.OnCursorMoved += hit => Dispatcher.BeginInvoke(() => { _lastCursor = hit; UpdateTelemetry(); });
            Viewport.OnFpsUpdated += fps => Dispatcher.BeginInvoke(() => { _lastFps = fps; UpdateTelemetry(); });
            Viewport.OnFrameTick += Viewport_OnFrameTick;
            Viewport.TimeScale = (float)TimeSlider.Value;
            Viewport.MinTurnRadius = (float)RadiusSlider.Value;
            _init = true;
            UpdateMethodInfo();
            Loaded += MainWindow_Loaded;
            Closed += (_, __) => _mcp?.Dispose();
            RefreshPlanList();
            _mcp = new McpBridgeServer(DispatchMcpToolAsync);
            bool mcpOk = _mcp.TryStart();
            if (McpStatusText != null)
                McpStatusText.Text = mcpOk ? "MCP Server: http://127.0.0.1:5199/mcp" : "MCP Server: Port 5199 belegt";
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

        string BuildMaterialText()
        {
            if (_store == null) return "";
            var sb = new System.Text.StringBuilder();
            double[] r = _store.RemovedByClass;
            double total = r.Sum();
            sb.AppendLine("Material              m³ (Bank)         t");
            for (int i = 0; i < r.Length; ++i)
                sb.AppendLine($"{DgmTileStore.ClassNames[i],-21}{r[i],11:N0}{r[i] * DgmTileStore.ClassDensity[i],11:N0}");
            double overburden = r[0] + r[1] + r[2] + r[4], coal = r[3];
            sb.AppendLine($"{"gesamt",-21}{total,11:N0}");
            sb.AppendLine($"Abraum : Kohle = {(coal > 1 ? (overburden / coal).ToString("F1") : "-")} : 1");
            sb.AppendLine($"Kippe (lose): {_store.SpoilLooseM3:N0} m³");
            if (ConveyorEnabledCheck?.IsChecked == true) {
                sb.AppendLine($"Band unterwegs: {_conveyor.OverburdenInTransitBankM3 + _conveyor.CoalInTransitBankM3:N0} m³ ({_conveyor.CurrentThroughputM3PerHour:N0} m³/h)");
                sb.AppendLine($"Kohle -> Kraftwerk: {_conveyor.CoalDeliveredBankM3:N0} m³");
                double dumpedLoose = _auto.IsActive ? _auto.Spreaders.Sum(s => s.agent.DumpedLooseM3) : _spreader.DumpedLooseM3;
                sb.Append($"Absetzer verkippt: {dumpedLoose:N0} m³ lose");
            }
            return sb.ToString();
        }

        void UpdateTelemetry()
        {
            string cur = _lastCursor.HasValue && _store != null
                ? $"E {_store.OriginEasting + _lastCursor.Value.X:F0}  N {_store.OriginNorthing + _lastCursor.Value.Y:F0}  Z {_lastCursor.Value.Z:F1} m"
                : "-";
            double t = Viewport.SimSeconds;
            string sim = $"{(int)(t / 3600):D2}:{(int)(t % 3600 / 60):D2}:{(int)(t % 60):D2}";
            string pos = _store != null ? $"x {Viewport.ExcX:F0}  y {Viewport.ExcY:F0}  z {Viewport.ExcZ:F1}  Kurs {Viewport.ExcYaw * 180 / Math.PI:F0}°" : "-";
            MaterialText.Text = BuildMaterialText();
            string tilt = $"Neigung {Viewport.ExcPitch * 180 / Math.PI:F1}°  Quer {Viewport.ExcRoll * 180 / Math.PI:F1}°";
            TelemetryText.Text = $"FPS: {_lastFps}\nCursor: {cur}\nBagger: {pos}\n{tilt}\nSimulationszeit: {sim}\nAbgetragen: {(_store?.ExcavatedM3 ?? 0):N0} m³";
            if (KpiExcavated != null) KpiExcavated.Text = $"{(_store?.ExcavatedM3 ?? 0):N0} m³";
            if (KpiCoal != null) KpiCoal.Text = $"{_conveyor.CoalDeliveredBankM3:N0} m³";
            if (KpiSpoil != null) {
                double dumpedLoose = _auto.IsActive ? _auto.Spreaders.Sum(s => s.agent.DumpedLooseM3) : (_store?.SpoilLooseM3 ?? 0);
                KpiSpoil.Text = $"{dumpedLoose:N0} m³";
            }
            if (KpiBelt != null) KpiBelt.Text = $"{_conveyor.CurrentThroughputM3PerHour:N0} m³/h";
        }

        MiningOptions ReadOptions() => new MiningOptions {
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

        float Lapse() => TimelapseCheck.IsChecked == true ? (float)TimelapseSlider.Value : 0f;

        Vector3 P3(Vector2 p, float lift) => new Vector3(p.X, p.Y, (_store?.SampleHeight(p.X, p.Y) ?? 0f) + lift);

        void Say(string s) => StatusText.Text = s;

        // ------------------------------------------------------------------ loading

        async void LoadNrw_Click(object sender, RoutedEventArgs e)
        {
            int km = int.Parse(((ComboBoxItem)RegionCombo.SelectedItem).Tag.ToString());
            await LoadRegionAsync(km);
        }

        async Task LoadRegionAsync(int km)
        {
            if (_loading || _running) return;
            _loading = true;
            LoadNrwBtn.IsEnabled = false;
            try {
                _store = await DgmTileStore.DownloadHambach1mAsync(km, msg => Dispatcher.BeginInvoke(() => Say(msg)));
                Viewport.SetTileStore(_store);
                Viewport.SetExcavatorSpec(_spec);
                _marks.Clear(); _dumpMarks.Clear(); _plan.Clear(); _driveRoute = null;
                _lastDarcyResult = null; _lastWaterMetrics = null;
                _lastTransientResult = null; _lastSlopeReport = null; _lastLifecycleReport = null;
                Viewport.ShowWaterTable = false; Viewport.ShowDrawdownMap = false; Viewport.ShowSlipSurface = false;
                _qualityModel = null; UpdateQualityUi(null); UpdateLifecycleUi(null);
                RebuildDumpConveyor();
                RefreshOverlay();
                SyncWaterUi();
                Say(_store.Summary + $" Referenzfläche ca. {_store.ZRef:F0} m NHN (Schichten zählen von dort nach unten)." + "\nModus „Fahren“: Klick ins Gelände fährt den Bagger dorthin.");
                UpdateTelemetry();
            } catch (Exception ex) {
                Say("Fehler: " + ex.Message);
            } finally {
                _loading = false;
                LoadNrwBtn.IsEnabled = true;
            }
        }

        // ------------------------------------------------------------------ clicks

        async void Viewport_OnTerrainClicked(Vector3 hit)
        {
            if (_store == null || _running || _loading) return;
            var p = new Vector2(hit.X, hit.Y);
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
            }
        }

        async Task DriveToAsync(Vector2 target)
        {
            var cur = new Vector2((float)Viewport.ExcX, (float)Viewport.ExcY);
            var route = TerrainPlanner.Plan(_store, cur, target, (float)SlopeSlider.Value, out string msg);
            if (route == null) { Say(msg); return; }
            _driveRoute = route;
            RefreshOverlay();
            Say("Fahre: " + msg);
            _running = true; _cancel = false;
            try { await Viewport.DriveAlongAsync(route, null, false, Lapse()); }
            finally { _running = false; _driveRoute = null; RefreshOverlay(); Say(_cancel ? "Gestoppt." : "Angekommen."); }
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
            var rods = new List<OverlayRod>();
            var boxes = new List<OverlayBox>();
            var yellow = new Vector3(1f, 0.88f, 0.1f);
            for (int i = 0; i + 1 < _marks.Count; ++i)
                AddLine(rods, new List<Vector2> { _marks[i], _marks[i + 1] }, 3.5f, yellow, 3f);
            for (int i = 0; i < _marks.Count; ++i)
                boxes.Add(new OverlayBox(P3(_marks[i], 25f), new Vector3(7, 7, 50), i == 0 ? new Vector3(0.1f, 0.8f, 0.3f) : new Vector3(0.9f, 0.15f, 0.12f)));
            if (_driveRoute != null) AddLine(rods, _driveRoute, 3.5f, new Vector3(0.1f, 0.6f, 1f), 3f);
            var blue = new Vector3(0.35f, 0.55f, 0.95f);
            foreach (var pass in _plan) {
                var piv = pass.Stations.Select(s => s.Pivot).ToList();
                if (piv.Count > 1) AddLine(rods, piv, 2.5f, blue, 2.5f);
                int every = Math.Max(1, piv.Count / 60);
                for (int i = 0; i < piv.Count; i += every)
                    boxes.Add(new OverlayBox(P3(piv[i], 6f), new Vector3(6, 6, 12), new Vector3(0.4f, 0.7f, 1f)));
            }
            AppendZoneOutline(rods, boxes, _excZone, new Vector3(0.15f, 0.85f, 0.95f));
            AppendZoneOutline(rods, boxes, _dumpZone, new Vector3(0.35f, 0.90f, 0.45f));
            if (ConveyorEnabledCheck?.IsChecked == true || _auto.IsActive)
                AppendConveyorAndSpreaderOverlay(rods, boxes);
            AppendWaterOverlay(rods, boxes);
            Viewport.SetOverlay(rods, boxes);
            UpdateMachinePoses();

            var sectors = new List<OverlaySector>();
            var volBoxes = new List<OverlayBox>();
            if (_auto.IsActive) {
                var autoCol = new Vector3(0.15f, 0.80f, 0.95f);
                var activeCol = new Vector3(0.95f, 0.35f, 0.15f);
                foreach (var ex in _auto.Excavators) {
                    if (ex.Stations.Count == 0) continue;
                    var o = ex.Options;
                    float high = o.Kind == CutKind.Deep ? 0 : o.HighWindow;
                    float deep = o.Kind == CutKind.High ? 0 : o.DeepWindow;
                    float window = MathF.Max(2f, high + deep);
                    float tanB = MathF.Tan(o.BatterDeg * MathF.PI / 180f);
                    float rIn = (float)MiningPlan.InnerRadius(o), rOut = (float)MiningPlan.OuterRadius(o);
                    // Planned bench excavation envelope across all stations + highlighted active station
                    int step = Math.Max(1, ex.Stations.Count / 16);
                    for (int i = 0; i < ex.Stations.Count; i += step) {
                        var st = ex.Stations[i];
                        float standZ = _store.SampleHeight(st.Pivot.X, st.Pivot.Y);
                        sectors.Add(new OverlaySector(st.Pivot, st.Axis, st.Lo, st.Hi, rIn, rOut, standZ - deep, window, tanB,
                            i == ex.StationIndex ? activeCol : autoCol));
                    }
                    var curSt = ex.Stations[Math.Clamp(ex.StationIndex, 0, ex.Stations.Count - 1)];
                    float curZ = _store.SampleHeight(ex.Pos.X, ex.Pos.Y);
                    sectors.Add(new OverlaySector(curSt.Pivot, curSt.Axis, curSt.Lo, curSt.Hi, rIn, rOut, curZ - deep, window, tanB, activeCol));
                }

                // Planned dumping zones along each Absetzer Kippstrosse
                foreach (var (_, _, agent, bench) in _auto.Spreaders) {
                    if (bench == null || bench.Points.Count < 2) continue;
                    var dumpCol = agent.Mode == DumpMode.Hochschuettung
                        ? new Vector3(0.25f, 0.85f, 0.35f)
                        : new Vector3(0.95f, 0.68f, 0.18f);
                    float sideSign = agent.DumpToRight ? -1f : 1f;
                    int segs = Math.Max(4, (int)(bench.LengthM / 60.0));
                    for (int k = 0; k <= segs; ++k) {
                        double d = bench.LengthM * ((double)k / segs);
                        Vector2 p = bench.SamplePointAt(d);
                        Vector2 ahead = bench.SamplePointAt(Math.Min(bench.LengthM, d + 5.0));
                        Vector2 dir = ahead - p;
                        float hdg = dir.LengthSquared() > 1e-4f ? MathF.Atan2(dir.Y, dir.X) : agent.BswHeading;
                        float normal = hdg + sideSign * MathF.PI * 0.5f;
                        Vector2 spPos = p + new Vector2(MathF.Cos(normal), MathF.Sin(normal)) * (float)SpreaderAgent.BridgeLengthM;
                        float lift = agent.Mode == DumpMode.Hochschuettung ? 8f : -4f;
                        sectors.Add(new OverlaySector(spPos, normal, agent.SlewHalfArcRad, agent.SlewHalfArcRad,
                            35f, (float)SpreaderAgent.BoomLengthM + 20f,
                            _store.SampleHeight(p.X, p.Y) + lift - 10f, 18f, 0.45f, dumpCol));
                    }
                }
            } else if (_plan.Count > 0) {
                var o = ReadOptions();
                var planCol = new Vector3(0.15f, 0.85f, 0.95f);
                float high = o.Kind == CutKind.Deep ? 0 : o.HighWindow;
                float deep = o.Kind == CutKind.High ? 0 : o.DeepWindow;
                float window = MathF.Max(2f, high + deep);
                float tanB = MathF.Tan(o.BatterDeg * MathF.PI / 180f);
                float rIn = (float)MiningPlan.InnerRadius(o), rOut = (float)MiningPlan.OuterRadius(o);
                foreach (var pass in _plan) {
                    int step = Math.Max(1, pass.Stations.Count / 24);
                    for (int i = 0; i < pass.Stations.Count; i += step) {
                        var st = pass.Stations[i];
                        float standZ = _store.SampleHeight(st.Pivot.X, st.Pivot.Y);
                        sectors.Add(new OverlaySector(st.Pivot, st.Axis, st.Lo, st.Hi, rIn, rOut, standZ - deep, window, tanB, planCol));
                    }
                }
            }
            Viewport.SetTransparentVolumes(sectors, volBoxes);
        }

        /// <summary> the wells of the plan's water section (blue posts, selected well cyan, screen depth marker) and the drawdown permit line of the last evaluation (cyan, on the terrain) </summary>
        void AppendWaterOverlay(List<OverlayRod> rods, List<OverlayBox> boxes)
        {
            if (_store == null || _water == null) return;
            for (int i = 0; i < _water.Wells.Count; ++i) {
                var w = _water.Wells[i];
                bool selected = i == _selectedWellIndex;
                var col = selected ? new Vector3(0.2f, 0.95f, 1.0f) : new Vector3(0.1f, 0.45f, 0.95f);
                Vector2 wp = new Vector2((float)w.X, (float)w.Y);
                float surfZ = _store.SampleHeight(wp.X, wp.Y);
                float headHeight = selected ? 52f : 40f;
                boxes.Add(new OverlayBox(new Vector3(wp.X, wp.Y, surfZ + headHeight * 0.5f), new Vector3(selected ? 12f : 8f, selected ? 12f : 8f, headHeight), col));
                float screenTopZ = surfZ - (float)w.ScreenTopM;
                float screenBotZ = surfZ - (float)Math.Max(w.ScreenTopM + 2.0, w.ScreenBottomM);
                rods.Add(new OverlayRod(new Vector3(wp.X, wp.Y, surfZ + 2f), new Vector3(wp.X, wp.Y, screenTopZ), 1.6f, col));
                rods.Add(new OverlayRod(new Vector3(wp.X, wp.Y, screenTopZ), new Vector3(wp.X, wp.Y, screenBotZ), 3.0f, new Vector3(0.15f, 0.85f, 0.55f)));
            }
            if (_waterContour == null) return;
            var cyan = new Vector3(0.1f, 0.9f, 0.95f);
            foreach (var seg in _waterContour)
                AddLine(rods, new List<Vector2> { new Vector2(seg[0], seg[1]), new Vector2(seg[2], seg[3]) }, 4f, cyan, 4f);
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
            _cancel = true;
            Viewport.AbortMotion();
        }

        async Task RunPlanAsync(MiningOptions o)
        {
            if (_running) return;
            _running = true; _cancel = false;
            if (ConveyorEnabledCheck?.IsChecked == true && _marks.Count >= 2)
                RebuildDumpConveyor();
            double removed = 0; int done = 0, total = _plan.Sum(p => p.Stations.Count);
            try {
                foreach (var pass in _plan) {
                    if (_cancel || pass.Stations.Count == 0) break;
                    var first = pass.Stations[0];
                    var cur = new Vector2((float)Viewport.ExcX, (float)Viewport.ExcY);
                    List<Vector2> route;
                    if (Vector2.Distance(cur, first.Pivot) > 3f) {
                        route = TerrainPlanner.Plan(_store, cur, first.Pivot, (float)SlopeSlider.Value, out string msg);
                        if (route == null) { Say(msg); break; }
                    } else route = new List<Vector2> { cur, first.Pivot };
                    _driveRoute = route; RefreshOverlay();
                    Say($"{pass.Name}: Anfahrt zum ersten Standort ({TerrainPlanner.PathLength(route):F0} m) ...");
                    if (!await Viewport.DriveAlongAsync(route, first.TravelHeading, false, Lapse())) break;
                    _driveRoute = null; RefreshOverlay();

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
                        UpdateTelemetry();
                    }
                }
            } finally {
                _running = false; _driveRoute = null;
                RefreshOverlay();
                Say(_cancel ? $"Gestoppt nach {done} Standorten, {removed:N0} m³." : $"Fertig: {done} Standorte, {removed:N0} m³ abgetragen.");
                UpdateTelemetry();
            }
        }

        async Task<double> CutAtStationAsync(Station st, MiningOptions o)
        {
            float axisRel = Wrap(st.Axis - Viewport.ExcYaw);
            var segs = BuildSwings(axisRel, st, o);
            if (!await Viewport.PlaySwingsAsync(segs)) return -1;
            double standZ = _store.SampleHeight(Viewport.ExcX, Viewport.ExcY);
            double high = o.Kind == CutKind.Deep ? 0 : o.HighWindow;
            double deep = o.Kind == CutKind.High ? 0 : o.DeepWindow;
            double floor = standZ - deep, window = Math.Max(2.0, high + deep);
            double[] before = (double[])_store.RemovedByClass.Clone();
            var touched = _store.CarveSector(Viewport.ExcX, Viewport.ExcY, st.Axis, st.Lo, st.Hi, MiningPlan.InnerRadius(o), MiningPlan.OuterRadius(o),
                floor, window, Math.Tan(o.BatterDeg * Math.PI / 180.0), out double removed);
            var all = new HashSet<int>(touched);
            if (ConveyorEnabledCheck?.IsChecked == true && removed > 0.1) {
                double[] delta = new double[before.Length];
                for (int i = 0; i < delta.Length; ++i) delta[i] = Math.Max(0.0, _store.RemovedByClass[i] - before[i]);
                _conveyor.EnqueueCut(delta);
            } else if (DumpCheck.IsChecked == true && removed > 50) {
                // loose material (swell 1.25) piled behind the machine, opposite to the face
                double bx = Viewport.ExcX - Math.Cos(st.Axis) * 95.0, by = Viewport.ExcY - Math.Sin(st.Axis) * 95.0;
                foreach (int t in _store.DumpHeap(bx, by, removed * 1.25, Math.Tan(35.0 * Math.PI / 180.0), out _)) all.Add(t);
            }
            Viewport.UpdateTileSlices(all.ToList());
            return removed;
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
                : Mode.Drive;
            if (_store != null) Say(_mode switch {
                Mode.Drive => "Fahren: Klick ins Gelände – der Bagger fährt auf befahrbaren Wegen (Steigungsgrenze) dorthin, ohne zu schneiden.",
                Mode.Single => "Einzelschnitt: Klick auf die Böschung – der Bagger stellt sich parallel auf, schwenkt und schneidet einen Block.",
                Mode.Dump => "Kippstrosse setzen: Punkte entlang der Kippenseite setzen (ab 2 Punkten entsteht das Kippstrossenband).",
                Mode.ExcZone => "Abbau-Umring setzen: Eckpunkte (mind. 3) für das gewünschte Abbaugebiet im Gelände anklicken.",
                Mode.DumpZone => "Kipp-Umring setzen: Eckpunkte (mind. 3) für das gewünschte Verkippungsgebiet im Gelände anklicken.",
                Mode.Well => "Well mode: click terrain to place a well, or drag an existing well to move it.",
                _ => "Pfad: Punkte entlang der Böschung setzen, Verfahren wählen, dann „Ausführen“."
            });
        }

        // ------------------------------------------------------------------ conveyor & spreader

        void Viewport_OnFrameTick(float sdt)
        {
            if (_store == null) return;
            if (SubsurfaceCheck.IsChecked == true && !ReferenceEquals(_subsurfaceFor, _store)) Subsurface_Changed(null, null); // new terrain loaded while the x-ray view is on
            if (SectionCheck.IsChecked == true && !ReferenceEquals(_sectionFor, _store)) Section_Changed(null, null);       // same for the section curtain
            if (_auto.IsActive) {
                float realDt = sdt / MathF.Max(1f, Viewport.TimeScale);
                _auto.Step(sdt, realDt, _store, _conveyor, out var autoTiles);
                UpdateMachinePoses();
                if (autoTiles.Count > 0) {
                    Viewport.UpdateTileSlices(autoTiles);
                    UpdateTelemetry();
                }
                _overlayTimer += sdt;
                if (_overlayTimer >= 0.12) {
                    _overlayTimer = 0;
                    RefreshOverlay();
                    UpdateAutoStatus();
                    UpdateTelemetry();
                }
                return;
            }
            if (ConveyorEnabledCheck?.IsChecked != true || _conveyor.Segments.Count == 0) return;
            _conveyor.UpdateExcavatorTail(_store, new Vector2((float)Viewport.ExcX, (float)Viewport.ExcY), Viewport.ExcYaw);
            _conveyor.Step(sdt, _spreader);
            _spreader.Step(sdt, _store, _conveyor.DumpBenchSegment, out var dumpedTiles);
            _conveyor.UpdateBswAndSpreader(_store, _spreader.BswPos, _spreader.Pos);
            UpdateMachinePoses();

            if (dumpedTiles.Count > 0) {
                Viewport.UpdateTileSlices(dumpedTiles);
                UpdateTelemetry();
            }

            _overlayTimer += sdt;
            bool activeFlow = _conveyor.OverburdenInTransitBankM3 + _conveyor.CoalInTransitBankM3 > 0.01 || _spreader.PendingBankM3 > 0.01;
            if ((activeFlow && _overlayTimer >= 0.08) || _overlayTimer >= 0.5) {
                _overlayTimer = 0;
                RefreshOverlay();
                if (activeFlow) UpdateTelemetry();
            }
        }

        void RebuildDumpConveyor()
        {
            if (_store == null) return;
            var exc = new Vector2((float)Viewport.ExcX, (float)Viewport.ExcY);
            bool faceOnRight = SideCombo == null || SideCombo.SelectedIndex == 0;
            _conveyor.BuildTopology(_store, exc, _dumpMarks, benchLine: _marks.Count >= 2 ? _marks : null, faceOnRight: faceOnRight);
            _conveyor.UpdateExcavatorTail(_store, exc, Viewport.ExcYaw);
            ApplySpreaderParams();
            _spreader.ResetToConveyor(_store, _conveyor.DumpBenchSegment);
            _conveyor.UpdateBswAndSpreader(_store, _spreader.BswPos, _spreader.Pos);
            UpdateConveyorStatus();
            UpdateMachinePoses();
        }

        void ApplySpreaderParams()
        {
            if (DumpModeCombo == null) return;
            _spreader.Mode = (DumpMode)Math.Clamp(DumpModeCombo.SelectedIndex, 0, 2);
            _spreader.TargetLiftM = DumpLiftSlider.Value;
            _spreader.SlewHalfArcRad = (float)DumpArcSlider.Value * MathF.PI / 180f;
            _spreader.DumpToRight = DumpSideCheck.IsChecked == true;
        }

        void UpdateConveyorStatus()
        {
            if (ConveyorStatusText == null) return;
            string modeName = _spreader.Mode switch {
                DumpMode.Tiefschuettung => "Tiefschüttung",
                DumpMode.Hochschuettung => "Hochschüttung",
                _ => "Schwenkbetrieb"
            };
            string custom = _dumpMarks.Count >= 2 ? $"{_dumpMarks.Count} Kipp-Punkte" : "Standard-Innenkippe";
            ConveyorStatusText.Text = $"Absetzer: {modeName} ({custom}) · Kohleband -> Kraftwerk";
        }

        void AppendConveyorAndSpreaderOverlay(List<OverlayRod> rods, List<OverlayBox> boxes)
        {
            if (_conveyor.Segments.Count == 0) return;
            var beltSteel = new Vector3(0.45f, 0.48f, 0.52f);
            var shiftBelt = new Vector3(0.25f, 0.72f, 0.85f);
            var coalBelt = new Vector3(0.18f, 0.18f, 0.22f);

            foreach (var seg in _conveyor.Segments) {
                // Connecting bridges are rendered in 3D via Dx11Viewport._bridgeVB instead of thin sticks
                if (seg.From == seg.To && (seg.Name.StartsWith("Beladegeraet") || seg.Name.StartsWith("BSW ->")))
                    continue;
                var col = seg.IsCoalBranch ? coalBelt : seg.IsShiftable ? shiftBelt : beltSteel;
                AddLine(rods, seg.Points, 2.4f, col, 2.2f);
                foreach (var pkt in seg.Packets) {
                    Vector2 p = seg.SamplePointAt(pkt.DistanceM);
                    var pCol = pkt.MaterialClass == 3 ? new Vector3(0.08f, 0.08f, 0.10f) : new Vector3(0.85f, 0.62f, 0.22f);
                    boxes.Add(new OverlayBox(P3(p, 4.5f), new Vector3(5.5f, 5.5f, 3.5f), pCol));
                }
            }

            // Drive & tension/tail stations on fixed Strossenbaender & Kippstrossenbaender + transfer towers (Uebergabestationen)
            foreach (var bench in _conveyor.FaceBenchByExcavatorId.Values) {
                if (bench.Points.Count < 2) continue;
                boxes.Add(new OverlayBox(P3(bench.Points[0], 5f), new Vector3(12f, 9f, 10f), new Vector3(0.32f, 0.35f, 0.40f)));
                Vector2 drv = bench.Points[bench.Points.Count - 1];
                boxes.Add(new OverlayBox(P3(drv, 6.5f), new Vector3(14f, 12f, 13f), new Vector3(0.95f, 0.62f, 0.10f)));
            }
            foreach (var dump in _conveyor.DumpBenchBySpreaderId.Values) {
                if (dump.Points.Count < 2) continue;
                boxes.Add(new OverlayBox(P3(dump.Points[0], 5f), new Vector3(12f, 9f, 10f), new Vector3(0.32f, 0.35f, 0.40f)));
                boxes.Add(new OverlayBox(P3(dump.Points[dump.Points.Count - 1], 5f), new Vector3(12f, 9f, 10f), new Vector3(0.32f, 0.35f, 0.40f)));
            }
            foreach (var ts in _conveyor.TransferStations) {
                boxes.Add(new OverlayBox(P3(ts, 5f), new Vector3(11f, 11f, 10f), new Vector3(0.32f, 0.35f, 0.40f)));
                boxes.Add(new OverlayBox(P3(ts, 11f), new Vector3(7f, 7f, 4f), new Vector3(0.92f, 0.56f, 0.14f)));
            }

            // Bandverteiler (transfer & distribution tower)
            if (_conveyor.Bandverteiler != null) {
                var bv = _conveyor.Bandverteiler.Position;
                boxes.Add(new OverlayBox(P3(bv, 10f), new Vector3(16f, 16f, 20f), new Vector3(0.95f, 0.55f, 0.12f)));
                boxes.Add(new OverlayBox(P3(bv, 22f), new Vector3(10f, 10f, 6f), new Vector3(0.22f, 0.25f, 0.30f)));
            }

            // Coal bunker / power plant feed
            if (_conveyor.CoalBunker != null) {
                var cb = _conveyor.CoalBunker.Position;
                boxes.Add(new OverlayBox(P3(cb, 12f), new Vector3(36f, 22f, 24f), new Vector3(0.14f, 0.14f, 0.17f)));
                boxes.Add(new OverlayBox(P3(cb, 25f), new Vector3(30f, 14f, 4f), new Vector3(0.9f, 0.72f, 0.1f)));
            }

            // Keep yellow planned bench lines visible for auto excavators (detailed 3D machines come from SetMachinePoses)
            if (_auto.IsActive) {
                foreach (var ex in _auto.Excavators)
                    if (ex.BenchLine.Count >= 2)
                        AddLine(rods, ex.BenchLine, 2.0f, new Vector3(0.95f, 0.85f, 0.2f), 2.0f);
            }
        }

        void UpdateMachinePoses()
        {
            if (_store == null) return;
            bool showConveyor = ConveyorEnabledCheck?.IsChecked == true || _auto.IsActive;
            bool showHero = !_auto.IsActive;

            var autoExcs = new List<ExcavatorPose>(_auto.Excavators.Count);
            if (_auto.IsActive) {
                foreach (var ex in _auto.Excavators)
                    autoExcs.Add(new ExcavatorPose(ex.Pos, ex.Z, ex.Yaw, ex.BoomSlew, ex.BoomPitch, ex.WheelSpin));
            }

            var spreaders = new List<SpreaderPose>();
            var bridges = new List<BridgePose>();
            if (showConveyor) {
                if (_auto.IsActive) {
                    foreach (var (_, _, agent, _) in _auto.Spreaders) {
                        spreaders.Add(new SpreaderPose(agent.Pos, agent.Z, agent.Yaw, agent.BoomSlew, agent.BoomPitch, agent.BswPos, agent.BswZ, agent.BswHeading));
                        bridges.Add(new BridgePose(
                            new Vector3(agent.BswPos.X, agent.BswPos.Y, (float)agent.BswZ + 9.5f),
                            new Vector3(agent.Pos.X, agent.Pos.Y, (float)agent.Z + 11.5f)));
                    }
                } else if (_conveyor.Segments.Count > 0) {
                    spreaders.Add(new SpreaderPose(_spreader.Pos, _spreader.Z, _spreader.Yaw, _spreader.BoomSlew, _spreader.BoomPitch, _spreader.BswPos, _spreader.BswZ, _spreader.BswHeading));
                    bridges.Add(new BridgePose(
                        new Vector3(_spreader.BswPos.X, _spreader.BswPos.Y, (float)_spreader.BswZ + 9.5f),
                        new Vector3(_spreader.Pos.X, _spreader.Pos.Y, (float)_spreader.Z + 11.5f)));
                }
            }

            var hoppers = new List<HopperPose>();
            if (showConveyor) {
                foreach (var kvp in _conveyor.HopperByExcavatorId) {
                    float hdg = 0f;
                    if (_conveyor.FaceBenchByExcavatorId.TryGetValue(kvp.Key, out var bench)) {
                        double d = _conveyor.HopperDistanceByExcavatorId.TryGetValue(kvp.Key, out double hd) ? hd : 0.0;
                        hdg = bench.TangentAt(d);
                    }
                    hoppers.Add(new HopperPose(kvp.Value.Position, kvp.Value.ElevationM, hdg));
                }
                foreach (var kvp in _conveyor.LoaderBridgeByExcavatorId) {
                    if (!_conveyor.LoaderBridgeConnectedById.TryGetValue(kvp.Key, out bool conn) || !conn) continue;
                    var seg = kvp.Value;
                    if (seg.Points.Count < 2) continue;
                    Vector2 p0 = seg.Points[0], p1 = seg.Points[1];
                    bridges.Add(new BridgePose(
                        new Vector3(p0.X, p0.Y, _store.SampleHeight(p0.X, p0.Y) + 12.0f),
                        new Vector3(p1.X, p1.Y, _store.SampleHeight(p1.X, p1.Y) + 8.5f)));
                }
            }

            Viewport.SetMachinePoses(showHero, autoExcs, spreaders, hoppers, bridges);
        }

        void UpdateAutoStatus()
        {
            if (AutoStatusText == null || !_auto.IsActive) return;
            var parts = _auto.Excavators.Select(e => $"{e.Label} -> {e.AssignedSpreaderId} ({e.ExcavatedBankM3:N0} m³)");
            AutoStatusText.Text = string.Join(" · ", parts);
        }

        void AutoStart_Click(object sender, RoutedEventArgs e)
        {
            if (_store == null) { Say("Bitte zuerst das Gelände laden."); return; }
            if (_running) Stop_Click(sender, e);
            int nExc = (int)AutoExcCountSlider.Value;
            int nSp = (int)AutoSpreaderCountSlider.Value;
            string msg = _auto.BuildAndStart(_store, _conveyor, nExc, nSp, ReadOptions());
            RefreshOverlay();
            UpdateAutoStatus();
            UpdateTelemetry();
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
            string msg = _auto.BuildAndStart(_store, _conveyor, nExc, nSp, ReadOptions(), _excZone, _dumpZone);
            RefreshOverlay();
            UpdateAutoStatus();
            UpdateTelemetry();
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
            var opt = SliceOptimizer.Optimize(_store, nExc, ReadOptions(), rollouts: 80, excZone: ez);
            string msg = _auto.StartOptimized(_store, _conveyor, opt, nSp, dz);
            RefreshOverlay();
            UpdateAutoStatus();
            UpdateTelemetry();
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
                ZoneInfoText.Text = $"Umringe: Abbau {_excZone.Count} Pkt · Kippe {_dumpZone.Count} Pkt (mind. 3 je Umring).";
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
            _auto.Stop();
            if (AutoStatusText != null) AutoStatusText.Text = "Auto-Betrieb gestoppt.";
            RefreshOverlay();
        }

        void ConveyorParam_Changed(object sender, RoutedEventArgs e)
        {
            if (!_init) return;
            ApplySpreaderParams();
            if (_store != null) {
                _spreader.SyncPoseFromBsw(_store, _conveyor.DumpBenchSegment);
                _conveyor.UpdateBswAndSpreader(_store, _spreader.BswPos, _spreader.Pos);
                UpdateConveyorStatus();
                RefreshOverlay();
            }
        }

        void ShiftConveyor_Click(object sender, RoutedEventArgs e)
        {
            if (_store == null || _running) return;
            float offset = DumpSideCheck.IsChecked == true ? -30f : 30f;
            _conveyor.ShiftDumpConveyor(_store, offset);
            _spreader.SyncPoseFromBsw(_store, _conveyor.DumpBenchSegment);
            _conveyor.UpdateBswAndSpreader(_store, _spreader.BswPos, _spreader.Pos);
            RefreshOverlay();
            Say("Kippstrossenband um 30 m gerückt (Bandrücken).");
        }

        void ClearDump_Click(object sender, RoutedEventArgs e)
        {
            if (_running) return;
            _dumpMarks.Clear();
            RebuildDumpConveyor();
            RefreshOverlay();
        }

        void Param_Changed(object sender, RoutedEventArgs e)
        {
            if (!_init) return;
            UpdateMethodInfo();
            if (_mode == Mode.Path && _marks.Count >= 2) RebuildPlan();
        }

        void UpdateMethodInfo()
        {
            if (MethodInfo != null && MethodCombo.SelectedIndex >= 0) MethodInfo.Text = MiningPlan.Describe((MiningMethod)MethodCombo.SelectedIndex);
        }

        void Undo_Click(object sender, RoutedEventArgs e) { if (_running) return; if (_marks.Count > 0) _marks.RemoveAt(_marks.Count - 1); RebuildPlan(); }
        void Clear_Click(object sender, RoutedEventArgs e) { if (_running) return; _marks.Clear(); RebuildPlan(); }

        void Radius_Changed(object sender, RoutedPropertyChangedEventArgs<double> e) { if (_init) Viewport.MinTurnRadius = (float)RadiusSlider.Value; }
        void Time_Changed(object sender, RoutedPropertyChangedEventArgs<double> e) { if (_init) Viewport.TimeScale = (float)TimeSlider.Value; }

        void CamOverview_Click(object sender, RoutedEventArgs e) => Viewport.SetPreset("overview");
        void CamPit_Click(object sender, RoutedEventArgs e) => Viewport.SetPreset("pit");
        void CamBagger_Click(object sender, RoutedEventArgs e) => Viewport.SetPreset("excavator");
        void CamTop_Click(object sender, RoutedEventArgs e) => Viewport.SetPreset("top");
        void Follow_Changed(object sender, RoutedEventArgs e) => Viewport.FollowExcavator = FollowCheck.IsChecked == true;
        void Section_SliderChanged(object sender, RoutedPropertyChangedEventArgs<double> e) { if (_init) Section_Changed(null, null); }

        void Section_Changed(object sender, RoutedEventArgs e)
        {
            bool on = SectionCheck.IsChecked == true;
            Viewport.ShowSection = on && _store != null;
            if (!on || _store == null) return;
            float f = (float)(SectionSlider.Value / 100.0);
            float w = (float)_store.WidthMetres, h = (float)_store.HeightMetres;
            bool alongY = SectionAlongYCheck.IsChecked == true;
            Vector2 a = alongY ? new Vector2(f * w, 0f) : new Vector2(0f, f * h);
            Vector2 b = alongY ? new Vector2(f * w, h) : new Vector2(w, f * h);
            Viewport.SetSection(GeologySurfaces.BuildQualitySection(_store, a, b, _qualityModel, CurrentQualityField(), Math.Max(5.0, Math.Max(w, h) / 1500.0)));
            _sectionFor = _store;
        }

        DgmTileStore _sectionFor;

        DgmTileStore _subsurfaceFor;

        void Subsurface_Changed(object sender, RoutedEventArgs e)
        {
            bool on = SubsurfaceCheck.IsChecked == true;
            if (on && _store != null && !ReferenceEquals(_subsurfaceFor, _store)) {
                Viewport.SetSubsurface(GeologySurfaces.Build(_store));
                _subsurfaceFor = _store;
            }
            Viewport.ShowSubsurface = on;
        }

        void ViewMode_Changed(object sender, SelectionChangedEventArgs e)
        {
            if (_init && ViewModeCombo != null) Viewport.ViewMode = Math.Clamp(ViewModeCombo.SelectedIndex, 0, 2);
        }

        // ------------------------------------------------------------------ MCP AI bridge

        async Task<McpToolResult> DispatchMcpToolAsync(string name, JsonObject args)
        {
            if (name == "evaluate_plan") {
                // the terrain copy is made on the UI thread, the run happens off it
                return await await Dispatcher.InvokeAsync(() => ExecutePlanToolAsync(name, args));
            }
            if (name == "solve_groundwater_darcy") {
                return await await Dispatcher.InvokeAsync(() => ExecuteDarcyMcpToolAsync(args));
            }
            if (name == "solve_groundwater_transient") {
                return await await Dispatcher.InvokeAsync(() => ExecuteTransientDarcyMcpToolAsync(args));
            }
            if (name == "evaluate_slope_stability") {
                return await await Dispatcher.InvokeAsync(() => ExecuteSlopeMcpToolAsync(args));
            }
            if (name == "build_tet_quality_model") {
                return await await Dispatcher.InvokeAsync(() => ExecuteQualityMcpToolAsync(args));
            }
            if (name == "list_plans" || name == "save_plan" || name == "load_plan")
                return await Dispatcher.InvokeAsync(() => ExecutePlanToolAsync(name, args).GetAwaiter().GetResult());
            return await Dispatcher.InvokeAsync(() => ExecuteMcpToolOnUiThread(name, args));
        }

        McpToolResult ExecuteMcpToolOnUiThread(string name, JsonObject args)
        {
            switch (name) {
                case "get_simulation_state": {
                    var state = new {
                        terrainLoaded = _store != null,
                        widthMetres = _store?.WidthMetres ?? 0,
                        heightMetres = _store?.HeightMetres ?? 0,
                        zRef = _store?.ZRef ?? 0,
                        autoModeActive = _auto.IsActive,
                        viewMode = Viewport.ViewMode,
                        excavatedBankM3 = _store?.ExcavatedM3 ?? 0,
                        coalDeliveredBankM3 = _conveyor.CoalDeliveredBankM3,
                        spoilLooseM3 = _auto.IsActive ? _auto.Spreaders.Sum(s => s.agent.DumpedLooseM3) : (_store?.SpoilLooseM3 ?? 0),
                        throughputM3PerHour = _conveyor.CurrentThroughputM3PerHour,
                        removedByClass = _store?.RemovedByClass,
                        autoExcavators = _auto.Excavators.Select(e => new { e.Id, e.Label, x = e.Pos.X, y = e.Pos.Y, e.Z, e.ExcavatedBankM3 }),
                        autoSpreaders = _auto.Spreaders.Select(s => new { s.id, s.label, mode = s.agent.Mode.ToString(), x = s.agent.Pos.X, y = s.agent.Pos.Y, z = s.agent.Z, s.agent.DumpedLooseM3 }),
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
                    int mode = Math.Clamp(args["mode"]?.GetValue<int>() ?? 0, 0, 2);
                    Viewport.ViewMode = mode;
                    if (ViewModeCombo != null) ViewModeCombo.SelectedIndex = mode;
                    return new McpToolResult { Text = $"ViewMode set to {mode}" };
                }

                case "set_camera": {
                    string preset = args["preset"]?.GetValue<string>();
                    if (!string.IsNullOrEmpty(preset)) Viewport.SetPreset(preset);
                    if (args["targetX"] != null && args["targetY"] != null) {
                        float tx = args["targetX"].GetValue<float>(), ty = args["targetY"].GetValue<float>();
                        float tz = args["targetZ"]?.GetValue<float>() ?? (_store?.SampleHeight(tx, ty) ?? 0f);
                        Viewport.Target = new Vector3(tx, ty, tz);
                    }
                    if (args["orbitDist"] != null) Viewport.OrbitDist = Math.Max(50f, args["orbitDist"].GetValue<float>());
                    return new McpToolResult { Text = "Camera updated" };
                }

                case "start_auto_mode": {
                    if (_store == null) return new McpToolResult { Text = "Terrain not loaded yet.", IsError = true };
                    int nExc = Math.Clamp(args["excavators"]?.GetValue<int>() ?? 3, 1, 4);
                    int nSp = Math.Clamp(args["spreaders"]?.GetValue<int>() ?? 2, 1, 3);
                    List<Vector2> ParsePoly(JsonNode node)
                    {
                        if (node is not JsonArray arr || arr.Count < 3) return null;
                        var pts = new List<Vector2>();
                        foreach (var item in arr) {
                            if (item is JsonArray pair && pair.Count >= 2)
                                pts.Add(new Vector2(pair[0].GetValue<float>(), pair[1].GetValue<float>()));
                            else if (item is JsonObject obj && obj["x"] != null && obj["y"] != null)
                                pts.Add(new Vector2(obj["x"].GetValue<float>(), obj["y"].GetValue<float>()));
                        }
                        return pts.Count >= 3 ? pts : null;
                    }
                    var ez = ParsePoly(args["excZone"]);
                    var dz = ParsePoly(args["dumpZone"]);
                    string msg = _auto.BuildAndStart(_store, _conveyor, nExc, nSp, ReadOptions(), ez, dz);
                    RefreshOverlay();
                    UpdateAutoStatus();
                    UpdateTelemetry();
                    Say(msg);
                    return new McpToolResult { Text = msg };
                }

                case "stop_simulation": {
                    _auto.Stop();
                    Stop_Click(this, new RoutedEventArgs());
                    RefreshOverlay();
                    return new McpToolResult { Text = "Simulation stopped." };
                }

                case "shift_dump_conveyor": {
                    if (_store == null) return new McpToolResult { Text = "Terrain not loaded yet.", IsError = true };
                    float offset = args["offsetM"]?.GetValue<float>() ?? -30f;
                    _conveyor.ShiftDumpConveyor(_store, offset);
                    _spreader.SyncPoseFromBsw(_store, _conveyor.DumpBenchSegment);
                    _conveyor.UpdateBswAndSpreader(_store, _spreader.BswPos, _spreader.Pos);
                    RefreshOverlay();
                    return new McpToolResult { Text = $"Shifted dump conveyor by {offset:F1} m" };
                }

                case "capture_viewport_png": {
                    byte[] png = Viewport.CapturePng();
                    if (png == null) return new McpToolResult { Text = "Viewport not ready.", IsError = true };
                    return new McpToolResult { Text = $"Captured {png.Length} bytes PNG", PngBytes = png };
                }

                case "optimize_mining_plan": {
                    if (_store == null) return new McpToolResult { Text = "Terrain not loaded yet.", IsError = true };
                    int nExc = Math.Clamp(args["excavators"]?.GetValue<int>() ?? 3, 1, 4);
                    int nSp = Math.Clamp(args["spreaders"]?.GetValue<int>() ?? 2, 1, 3);
                    int rollouts = Math.Clamp(args["rollouts"]?.GetValue<int>() ?? 80, 10, 300);
                    bool apply = args["apply"]?.GetValue<bool>() ?? true;
                    var opt = SliceOptimizer.Optimize(_store, nExc, ReadOptions(), rollouts, _excZone.Count >= 3 ? _excZone : null);
                    if (apply) {
                        _auto.StartOptimized(_store, _conveyor, opt, nSp, _dumpZone.Count >= 3 ? _dumpZone : null);
                        RefreshOverlay();
                        UpdateAutoStatus();
                        UpdateTelemetry();
                        Say(opt.Summary);
                    }
                    return new McpToolResult {
                        Text = JsonSerializer.Serialize(new {
                            opt.Summary, opt.CoalBankM3, opt.OverburdenBankM3,
                            opt.P10CoalM3, opt.P50CoalM3, opt.P90CoalM3,
                            opt.RolloutsEvaluated, benches = opt.SelectedBenches.Count
                        })
                    };
                }

                case "set_water_well": return ExecuteSetWaterWellTool(args);
                case "set_water_pump": return ExecuteSetWaterPumpTool(args);
                case "set_section_overlay": return ExecuteSetSectionOverlayTool(args);
                case "evaluate_mine_lifecycle": return ExecuteEvaluateLifecycleTool(args);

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

        void Window_PreviewKeyDown(object sender, KeyEventArgs e)
        {
            Viewport.SetKey(e.Key, true);
            if (IsCameraKey(e.Key)) e.Handled = true;
        }

        void Window_PreviewKeyUp(object sender, KeyEventArgs e)
        {
            Viewport.SetKey(e.Key, false);
            if (IsCameraKey(e.Key)) e.Handled = true;
        }
    }
}

