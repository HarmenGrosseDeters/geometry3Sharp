using System;
using System.Collections.Generic;
using System.Linq;
using System.Numerics;
using System.Threading.Tasks;
using System.Windows;
using System.Windows.Controls;
using System.Windows.Input;
using G3Demos.Demos;

namespace LigniteDesktop
{
    public partial class MainWindow : Window
    {
        enum Mode { Drive, Single, Path }

        DgmTileStore _store;
        ExcavatorSpec _spec = ExcavatorSpec.Bagger288;
        Mode _mode = Mode.Drive;
        readonly List<Vector2> _marks = new List<Vector2>();
        List<MiningPass> _plan = new List<MiningPass>();
        List<Vector2> _driveRoute;
        bool _init, _running, _cancel, _loading;
        Vector3? _lastCursor;
        int _lastFps;
        double _removedTotal;

        public MainWindow()
        {
            Environment.CurrentDirectory = AppContext.BaseDirectory;
            InitializeComponent();
            Viewport.OnTerrainClicked += Viewport_OnTerrainClicked;
            Viewport.OnCursorMoved += hit => Dispatcher.BeginInvoke(() => { _lastCursor = hit; UpdateTelemetry(); });
            Viewport.OnFpsUpdated += fps => Dispatcher.BeginInvoke(() => { _lastFps = fps; UpdateTelemetry(); });
            Viewport.TimeScale = (float)TimeSlider.Value;
            Viewport.MinTurnRadius = (float)RadiusSlider.Value;
            _init = true;
            UpdateMethodInfo();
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
            sb.Append($"Kippe (lose): {_store.SpoilLooseM3:N0} m³");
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
            if (_loading || _running) return;
            _loading = true;
            LoadNrwBtn.IsEnabled = false;
            int km = int.Parse(((ComboBoxItem)RegionCombo.SelectedItem).Tag.ToString());
            try {
                _store = await DgmTileStore.DownloadHambach1mAsync(km, msg => Dispatcher.BeginInvoke(() => Say(msg)));
                Viewport.SetTileStore(_store);
                Viewport.SetExcavatorSpec(_spec);
                _marks.Clear(); _plan.Clear(); _driveRoute = null;
                RefreshOverlay();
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
            Viewport.SetOverlay(rods, boxes);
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
            var touched = _store.CarveSector(Viewport.ExcX, Viewport.ExcY, st.Axis, st.Lo, st.Hi, MiningPlan.InnerRadius(o), MiningPlan.OuterRadius(o),
                floor, window, Math.Tan(o.BatterDeg * Math.PI / 180.0), out double removed);
            var all = new HashSet<int>(touched);
            if (DumpCheck.IsChecked == true && removed > 50) {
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
            _mode = ModeSingle.IsChecked == true ? Mode.Single : ModePath.IsChecked == true ? Mode.Path : Mode.Drive;
            if (_store != null) Say(_mode switch {
                Mode.Drive => "Fahren: Klick ins Gelände – der Bagger fährt auf befahrbaren Wegen (Steigungsgrenze) dorthin, ohne zu schneiden.",
                Mode.Single => "Einzelschnitt: Klick auf die Böschung – der Bagger stellt sich parallel auf, schwenkt und schneidet einen Block.",
                _ => "Pfad: Punkte entlang der Böschung setzen, Verfahren wählen, dann „Ausführen“."
            });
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

