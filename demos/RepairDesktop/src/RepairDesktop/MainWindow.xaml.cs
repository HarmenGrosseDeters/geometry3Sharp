using System.ComponentModel;
using System.Diagnostics;
using System.Globalization;
using System.IO;
using System.Text;
using System.Windows;
using System.Windows.Media;
using System.Windows.Media.Media3D;
using System.Windows.Threading;
using g3;
using gs;
using Microsoft.Win32;
using PrintPrep.Core.Pipeline;
using RepairDesktop.Core;

namespace RepairDesktop;

public partial class MainWindow : Window
{
    private static readonly HashSet<string> SupportedExtensions =
        new(StringComparer.OrdinalIgnoreCase) { ".stl", ".obj", ".3mf" };

    private readonly DispatcherTimer _elapsedTimer;
    private readonly Stopwatch _runStopwatch = new();
    private CancellationTokenSource? _cts;
    private bool _isBusy;
    private string? _loadedPath;
    private DMesh3? _loadedMesh;
    private DefectReport? _loadedReport;
    private RepairOutcome? _lastOutcome;

    public MainWindow()
    {
        InitializeComponent();

        _elapsedTimer = new DispatcherTimer { Interval = TimeSpan.FromMilliseconds(150) };
        _elapsedTimer.Tick += (_, _) =>
        {
            if (_isBusy)
                ElapsedLabel.Text = string.Create(CultureInfo.InvariantCulture, $"{_runStopwatch.Elapsed.TotalSeconds:F1} s");
        };

        BeforeViewport.CameraChanged += OnBeforeCameraChanged;
        AfterViewport.CameraChanged += OnAfterCameraChanged;
        Closing += OnWindowClosing;
    }

    private void OnWindowClosing(object? sender, CancelEventArgs e)
    {
        _elapsedTimer.Stop();
        try { _cts?.Cancel(); }
        catch (ObjectDisposedException) { }
    }

    private void OnBeforeCameraChanged(Point3D target, double radius, double yaw, double pitch)
    {
        if (SyncCameraCheck.IsChecked == true)
            AfterViewport.ApplyCamera(target, radius, yaw, pitch);
    }

    private void OnAfterCameraChanged(Point3D target, double radius, double yaw, double pitch)
    {
        if (SyncCameraCheck.IsChecked == true)
            BeforeViewport.ApplyCamera(target, radius, yaw, pitch);
    }

    private void OnDragOver(object sender, DragEventArgs e)
    {
        if (!_isBusy && e.Data.GetDataPresent(DataFormats.FileDrop))
        {
            var files = e.Data.GetData(DataFormats.FileDrop) as string[];
            bool valid = files is { Length: > 0 } && SupportedExtensions.Contains(Path.GetExtension(files[0]));
            e.Effects = valid ? DragDropEffects.Copy : DragDropEffects.None;
        }
        else
        {
            e.Effects = DragDropEffects.None;
        }
        e.Handled = true;
    }

    private async void OnDrop(object sender, DragEventArgs e)
    {
        if (_isBusy || !e.Data.GetDataPresent(DataFormats.FileDrop))
            return;
        if (e.Data.GetData(DataFormats.FileDrop) is not string[] files || files.Length == 0)
            return;

        string path = files[0];
        if (!SupportedExtensions.Contains(Path.GetExtension(path)))
        {
            ClearLoadedState();
            SetVerdict(VerdictKind.Error, "UNSUPPORTED FILE", $"Expected .stl, .obj, or .3mf; got {Path.GetExtension(path)}.");
            StageLabel.Text = "Unsupported file dropped.";
            return;
        }

        await LoadAndInspectAsync(path);
    }

    private async void OnOpenClick(object sender, RoutedEventArgs e)
    {
        var dialog = new OpenFileDialog
        {
            Title = "Open Mesh File",
            Filter = "3D Meshes (*.stl;*.obj;*.3mf)|*.stl;*.obj;*.3mf|All files (*.*)|*.*"
        };
        if (dialog.ShowDialog(this) == true)
            await LoadAndInspectAsync(dialog.FileName);
    }

    private void ClearLoadedState()
    {
        _loadedPath = null;
        _loadedMesh = null;
        _loadedReport = null;
        _lastOutcome = null;
        SaveButton.IsEnabled = false;
        RepairButton.IsEnabled = false;
        BeforeViewport.Clear();
        AfterViewport.Clear();
        BeforeOverlayNote.Text = "";
        AfterOverlayNote.Text = "";
        FileLabel.Text = "Drop STL, OBJ, or 3MF file anywhere on this window";
        MetricsBox.Text = "";
        ReasonsBox.Text = "";
        PhasesBox.Text = "";
    }

    private async Task LoadAndInspectAsync(string path)
    {
        ClearLoadedState();
        SetBusy(true, $"Loading {Path.GetFileName(path)}...");
        var cts = new CancellationTokenSource();
        _cts = cts;
        CancellationToken token = cts.Token;

        try
        {
            (LoadResult load, DefectReport? report) = await Task.Run<(LoadResult, DefectReport?)>(() =>
            {
                LoadResult r = RepairSession.LoadFile(path);
                if (!r.Ok || r.Mesh == null)
                    return (r, null);
                DefectReport d = MeshInspector.Inspect(r.Mesh, checkSelfIntersections: true, token);
                return (r, d);
            }, token);

            if (!load.Ok || load.Mesh == null || report == null)
            {
                SetVerdict(VerdictKind.Error, "LOAD FAILED", $"Could not load file: {load.Error}");
                StageLabel.Text = "Load failed.";
                return;
            }

            _loadedPath = path;
            _loadedMesh = load.Mesh;
            _loadedReport = report;
            FileLabel.Text = string.Create(CultureInfo.InvariantCulture, $"{Path.GetFileName(path)} ({report.TriangleCount:N0} tris, {report.VertexCount:N0} verts)");

            BeforeViewport.SetMesh(_loadedMesh, _loadedReport, null, Color.FromRgb(166, 178, 194), fitCamera: true);
            AfterViewport.SyncCameraFrom(BeforeViewport);
            UpdateOverlayNote();
            ApplyOverlayVisibility();

            if (report.IsClean)
                SetVerdict(VerdictKind.Marked, "INPUT INSPECTED", "No defects reported by FindDefects. Run Repair to confirm and produce a verified output.");
            else
                SetVerdict(VerdictKind.Marked, "DEFECTS FOUND", $"Input defects: {report.DefectSummary}");

            RenderBeforeOnlyReport(report);
            StageLabel.Text = "Loaded and inspected. Click Repair to run.";
        }
        catch (OperationCanceledException)
        {
            SetVerdict(VerdictKind.Cancelled, "CANCELLED", "Inspection cancelled.");
            StageLabel.Text = "Cancelled.";
        }
        catch (Exception ex)
        {
            SetVerdict(VerdictKind.Error, "ERROR", $"{ex.GetType().Name}: {ex.Message}");
            StageLabel.Text = "Error while loading.";
        }
        finally
        {
            SetBusy(false);
        }
    }

    private async void OnRepairClick(object sender, RoutedEventArgs e)
    {
        if (_loadedMesh == null || _isBusy)
            return;

        var options = new RepairOptions
        {
            Mode = ModePrintPrep.IsChecked == true ? RepairMode.PrintPrep : RepairMode.MeshRobustRepair,
            CheckSelfIntersections = true,
            MeasureVolumeIoU = MeasureVolumeCheck.IsChecked == true,
            MeasureLostArea = MeasureLostAreaCheck.IsChecked == true
        };

        var cts = new CancellationTokenSource();
        _cts = cts;
        var progress = new Progress<ProgressUpdate>(u =>
        {
            // Ignore queued progress callbacks arriving after completion.
            if (!_isBusy || !ReferenceEquals(cts, _cts))
                return;
            StageLabel.Text = string.IsNullOrEmpty(u.Detail) ? u.Stage : $"{u.Stage} ({u.Detail})";
        });

        SetBusy(true, "Starting repair...");
        SaveButton.IsEnabled = false;

        try
        {
            string sourceName = _loadedPath != null ? Path.GetFileName(_loadedPath) : "mesh";
            DMesh3 inputMesh = _loadedMesh;
            DefectReport? precomputedBefore = _loadedReport;
            string? sourcePath = _loadedPath;
            RepairOutcome outcome = await Task.Run(() =>
                RepairSession.Run(inputMesh, options, progress, cts.Token, sourceName, precomputedBefore, sourcePath));
            _lastOutcome = outcome;

            Vector3d sharedOrigin = BeforeViewport.DisplayOrigin;
            DefectReport? keepBefore = outcome.Before ?? _loadedReport;
            if (keepBefore != null && outcome.InputMesh != null)
            {
                BeforeViewport.SetMesh(
                    outcome.InputMesh,
                    keepBefore,
                    outcome.Volume.LostTriangleIds,
                    Color.FromRgb(166, 178, 194),
                    fitCamera: false,
                    sharedOrigin: sharedOrigin);
            }

            Color afterColor = outcome.Verdict switch
            {
                VerdictKind.Clean => Color.FromRgb(118, 188, 160),
                VerdictKind.Marked => Color.FromRgb(198, 178, 128),
                _ => Color.FromRgb(185, 112, 112)
            };

            AfterViewport.SetMesh(
                outcome.ResultMesh,
                outcome.After,
                null,
                afterColor,
                fitCamera: false,
                sharedOrigin: sharedOrigin);

            if (outcome.ResultMesh is { TriangleCount: > 0 } afterMesh)
            {
                if (SyncCameraCheck.IsChecked == true)
                    AfterViewport.SyncCameraFrom(BeforeViewport);
                else
                    AfterViewport.FitToBounds(MeshRepairMetrics.TriangleBounds(afterMesh), sharedOrigin);
            }

            UpdateOverlayNote();
            ApplyOverlayVisibility();

            string badge = outcome.Verdict switch
            {
                VerdictKind.Clean => "CLEAN",
                VerdictKind.Marked => "MARKED",
                VerdictKind.Refused => "REFUSED",
                VerdictKind.Cancelled => "CANCELLED",
                _ => "ERROR"
            };
            SetVerdict(outcome.Verdict, badge, outcome.VerdictHeadline);
            RenderOutcomeReport(outcome, keepBefore);

            SaveButton.IsEnabled = outcome.CanSaveAs3Mf;
            StageLabel.Text = string.Create(CultureInfo.InvariantCulture, $"Finished ({outcome.Verdict}) in {outcome.TotalElapsedSeconds:F2} s.");
        }
        catch (OperationCanceledException)
        {
            SetVerdict(VerdictKind.Cancelled, "CANCELLED", "Repair cancelled.");
            StageLabel.Text = "Cancelled.";
        }
        catch (Exception ex)
        {
            SetVerdict(VerdictKind.Error, "ERROR", $"{ex.GetType().Name}: {ex.Message}");
            StageLabel.Text = "Error during repair.";
        }
        finally
        {
            SetBusy(false);
        }
    }

    private void OnCancelClick(object sender, RoutedEventArgs e)
    {
        if (_cts != null && !_cts.IsCancellationRequested)
        {
            CancelButton.IsEnabled = false;
            StageLabel.Text = "Cancelling (waiting for current library step to stop)...";
            _cts.Cancel();
        }
    }

    private async void OnSaveClick(object sender, RoutedEventArgs e)
    {
        if (_lastOutcome == null || !_lastOutcome.CanSaveAs3Mf || _isBusy)
            return;

        RepairOutcome outcome = _lastOutcome;
        bool allowMarked = false;
        if (outcome.Verdict == VerdictKind.Marked)
        {
            string marks = string.Join("\n• ", outcome.VerdictMarks);
            MessageBoxResult confirm = MessageBox.Show(
                this,
                $"This result is MARKED and is not verified clean without warnings:\n\n• {marks}\n\nSave a copy as .3mf anyway?",
                "Save Marked Result?",
                MessageBoxButton.YesNo,
                MessageBoxImage.Warning,
                MessageBoxResult.No);
            if (confirm != MessageBoxResult.Yes)
                return;
            allowMarked = true;
        }

        string defaultName = _loadedPath != null
            ? $"{Path.GetFileNameWithoutExtension(_loadedPath)}_repaired.3mf"
            : "repaired.3mf";
        var dialog = new SaveFileDialog
        {
            Title = "Save Repaired Mesh as 3MF",
            Filter = "3MF files (*.3mf)|*.3mf",
            FileName = defaultName,
            DefaultExt = ".3mf",
            OverwritePrompt = true
        };
        if (dialog.ShowDialog(this) != true)
            return;

        string targetPath = dialog.FileName;
        string? inputPath = _loadedPath;
        SetBusy(true, $"Saving and verifying {Path.GetFileName(targetPath)}...");
        CancelButton.IsEnabled = false; // StandardMeshWriter/NotCleanReason verify pass does not accept a token.
        try
        {
            string err = await Task.Run(() => ThreeMfSaver.Save(outcome, targetPath, allowMarked, inputPath, overwrite: true));
            if (err.Length == 0)
                StageLabel.Text = outcome.Verdict == VerdictKind.Clean
                    ? $"Saved verified clean .3mf to {Path.GetFileName(targetPath)}."
                    : $"Saved MARKED .3mf (with warnings) to {Path.GetFileName(targetPath)}.";
            else
                MessageBox.Show(this, err, "Save 3MF Failed", MessageBoxButton.OK, MessageBoxImage.Error);
        }
        catch (Exception ex)
        {
            MessageBox.Show(this, $"{ex.GetType().Name}: {ex.Message}", "Save 3MF Failed", MessageBoxButton.OK, MessageBoxImage.Error);
        }
        finally
        {
            SetBusy(false);
        }
    }

    private void OnResetViewClick(object sender, RoutedEventArgs e)
    {
        if (_loadedMesh != null && _loadedMesh.TriangleCount > 0)
        {
            AxisAlignedBox3d bounds = MeshRepairMetrics.TriangleBounds(_loadedMesh);
            BeforeViewport.FitToBounds(bounds, BeforeViewport.DisplayOrigin);
            if (SyncCameraCheck.IsChecked == true)
                AfterViewport.SyncCameraFrom(BeforeViewport);
            else if (_lastOutcome?.ResultMesh is { TriangleCount: > 0 } afterMesh)
                AfterViewport.FitToBounds(MeshRepairMetrics.TriangleBounds(afterMesh), AfterViewport.DisplayOrigin);
        }
    }

    private void OnOverlayToggle(object sender, RoutedEventArgs e) => ApplyOverlayVisibility();

    private void ApplyOverlayVisibility()
    {
        bool open = ToggleOpen.IsChecked == true;
        bool cross = ToggleCrossings.IsChecked == true;
        bool flip = ToggleInsideOut.IsChecked == true;
        bool lost = ToggleLost.IsChecked == true;
        BeforeViewport.SetOverlayVisibility(open, cross, flip, lost);
        AfterViewport.SetOverlayVisibility(open, cross, flip, false);
    }

    private void UpdateOverlayNote()
    {
        BeforeOverlayNote.Text = BeforeViewport.GetCapNotice();
        AfterOverlayNote.Text = AfterViewport.GetCapNotice();
    }

    private void SetBusy(bool busy, string? stage = null)
    {
        _isBusy = busy;
        OpenButton.IsEnabled = !busy;
        RepairButton.IsEnabled = !busy && _loadedMesh != null;
        SaveButton.IsEnabled = !busy && _lastOutcome is { CanSaveAs3Mf: true };
        CancelButton.IsEnabled = busy;
        ModeRobust.IsEnabled = !busy;
        ModePrintPrep.IsEnabled = !busy;
        MeasureVolumeCheck.IsEnabled = !busy;
        MeasureLostAreaCheck.IsEnabled = !busy;
        ProgressBar.IsIndeterminate = busy;
        if (!busy) ProgressBar.Value = 0;

        if (busy)
        {
            _runStopwatch.Restart();
            _elapsedTimer.Start();
            if (stage != null) StageLabel.Text = stage;
        }
        else
        {
            _elapsedTimer.Stop();
            _runStopwatch.Stop();
            ElapsedLabel.Text = string.Create(CultureInfo.InvariantCulture, $"{_runStopwatch.Elapsed.TotalSeconds:F1} s");
            _cts?.Dispose();
            _cts = null;
        }
    }

    private void SetVerdict(VerdictKind verdict, string badge, string headline)
    {
        VerdictBadge.Text = badge;
        VerdictText.Text = headline;
        VerdictBanner.Background = verdict switch
        {
            VerdictKind.Clean => new SolidColorBrush(Color.FromRgb(30, 96, 62)),
            VerdictKind.Marked => new SolidColorBrush(Color.FromRgb(128, 86, 22)),
            VerdictKind.Refused => new SolidColorBrush(Color.FromRgb(132, 36, 36)),
            VerdictKind.Cancelled => new SolidColorBrush(Color.FromRgb(74, 78, 88)),
            _ => new SolidColorBrush(Color.FromRgb(120, 32, 52))
        };
    }

    private void RenderBeforeOnlyReport(DefectReport r)
    {
        var sb = new StringBuilder();
        sb.AppendLine(string.Create(CultureInfo.InvariantCulture, $"Triangles:           {r.TriangleCount:N0}"));
        sb.AppendLine(string.Create(CultureInfo.InvariantCulture, $"Vertices:            {r.VertexCount:N0}"));
        sb.AppendLine(string.Create(CultureInfo.InvariantCulture, $"Open edges:          {r.OpenEdgeCount:N0}"));
        sb.AppendLine(string.Create(CultureInfo.InvariantCulture, $"Crossings (pairs):   {r.SelfIntersectionPairCount:N0}"));
        sb.AppendLine(string.Create(CultureInfo.InvariantCulture, $"Inside-out comps:    {r.InsideOutComponentCount:N0}"));
        sb.AppendLine(string.Create(CultureInfo.InvariantCulture, $"Inconsistent edges:  {r.InconsistentEdgeCount:N0}"));
        sb.AppendLine(string.Create(CultureInfo.InvariantCulture, $"Bowtie vertices:     {r.BowtieVertexCount:N0}"));
        sb.AppendLine($"Defects:             {(r.DefectSummary.Length == 0 ? "(none)" : r.DefectSummary)}");
        MetricsBox.Text = sb.ToString();

        ReasonsBox.Text = r.InsideOutParityDiffersFromNonZero
            ? "Note: FindInvertedComponents (parity rule) disagrees with FindDefects (nonzero winding rule) on an outward nested shell."
            : "Waiting for repair run.";
        PhasesBox.Text = string.Create(CultureInfo.InvariantCulture, $"Inspection time: {r.ElapsedSeconds:F2} s");
    }

    private void RenderOutcomeReport(RepairOutcome o, DefectReport? fallbackBefore = null)
    {
        DefectReport? before = o.Before ?? fallbackBefore;
        var m = new StringBuilder();
        string Pair(string label, int? b, int? a) =>
            $"{label,-21} {(b.HasValue ? b.Value.ToString("N0", CultureInfo.InvariantCulture) : "-"),8} -> {(a.HasValue ? a.Value.ToString("N0", CultureInfo.InvariantCulture) : "-"),8}";

        m.AppendLine(Pair("Triangles:", before?.TriangleCount, o.After?.TriangleCount));
        m.AppendLine(Pair("Open edges:", before?.OpenEdgeCount, o.After?.OpenEdgeCount));
        m.AppendLine(Pair("Crossings (pairs):", before?.SelfIntersectionPairCount, o.After?.SelfIntersectionPairCount));
        m.AppendLine(Pair("Inside-out comps:", before?.InsideOutComponentCount, o.After?.InsideOutComponentCount));
        m.AppendLine(Pair("Inconsistent edges:", before?.InconsistentEdgeCount, o.After?.InconsistentEdgeCount));
        m.AppendLine(Pair("Bowtie vertices:", before?.BowtieVertexCount, o.After?.BowtieVertexCount));
        m.AppendLine($"ResultPath:           {o.ResultPath}");
        m.AppendLine($"Volume IoU:           {Fmt(o.Volume.VolumeIoU, "F4")} (repair: {Fmt(o.Volume.ResultVolumeIoU, "F4")})");
        m.AppendLine($"Lost volume share:    {FmtPct(o.Volume.MissingVolumeShare)}");
        m.AppendLine($"Added volume share:   {FmtPct(o.Volume.ExtraVolumeShare)}");
        m.AppendLine($"Lost surface share:   {FmtPct(o.Volume.LostSurfaceShare)} (open: {FmtPct(o.Volume.LostOpenSurfaceShare)})");
        m.AppendLine($"Added surface share:  {FmtPct(o.Volume.AddedSurfaceShare)}");
        m.AppendLine($"Filled space share:   {FmtPct(o.Volume.FilledSpaceShare)}");
        m.AppendLine($"Flipped by nesting:   {o.ComponentsFlippedByNesting}");
        m.AppendLine($"Unclear shells fill:  {o.UnclearShellsFilled}");
        m.AppendLine($"Loose tris left out:  {o.LooseTrianglesLeftOut}");
        m.AppendLine($"Thin pieces left out: {o.ThinPiecesLeftOut}");
        m.AppendLine($"Open pieces missing:  {o.OpenPiecesMissing}");
        m.AppendLine($"Tris without thickness: {o.FlatTrianglesInResult}");
        m.AppendLine($"Hollows filled:       {o.HollowSpacesFilled} (thin: {o.ThinHollowSpacesFilled})");
        m.AppendLine(o.Volume.AreaNotInResultLine());
        MetricsBox.Text = m.ToString();

        var r = new StringBuilder();
        r.AppendLine($"Verdict: {o.Verdict}");
        r.AppendLine($"Apply() returned: {o.ApplyReturnedTrue}");
        r.AppendLine($"ResultLosses: {o.ResultLosses}");
        if (!string.IsNullOrEmpty(o.Refusal.ResultReason)) r.AppendLine($"ResultReason: {o.Refusal.ResultReason}");
        if (!string.IsNullOrEmpty(o.Refusal.NotCleanReason)) r.AppendLine($"NotCleanReason: {o.Refusal.NotCleanReason}");
        if (!string.IsNullOrEmpty(o.Refusal.FallbackReason)) r.AppendLine($"FallbackReason: {o.Refusal.FallbackReason}");
        if (!string.IsNullOrEmpty(o.Refusal.SolidifyReason)) r.AppendLine($"SolidifyReason: {o.Refusal.SolidifyReason}");
        if (!string.IsNullOrEmpty(o.Refusal.WrapReason)) r.AppendLine($"WrapReason: {o.Refusal.WrapReason}");
        if (!string.IsNullOrEmpty(o.Refusal.ExactResolveReason)) r.AppendLine($"ExactResolveReason: {o.Refusal.ExactResolveReason}");
        if (!string.IsNullOrEmpty(o.Refusal.ExceptionMessage)) r.AppendLine($"Exception: {o.Refusal.ExceptionMessage}");
        if (o.Refusal.LostParts.Count > 0)
        {
            r.AppendLine($"LostParts: {o.Refusal.LostParts.Count} (searched: {o.Refusal.LostPartsSearched})");
            foreach (var lp in o.Refusal.LostParts.Take(10))
                r.AppendLine(string.Create(CultureInfo.InvariantCulture, $"  - tris={lp.TriangleIds.Count}, area={lp.AreaShare:P2}, open={lp.Open}, hollow={lp.Hollow}"));
            if (o.Refusal.LostParts.Count > 10)
                r.AppendLine($"  ... and {o.Refusal.LostParts.Count - 10} more");
        }
        if (o.PrintableCheckResult != null)
            r.AppendLine($"PrintableCheck: {(o.PrintableCheckResult.Printable ? "PASS" : "FAIL")} ({o.PrintableCheckResult.Reason})");
        if (o.VerdictMarks.Count > 0)
        {
            r.AppendLine();
            r.AppendLine("Marks:");
            foreach (string mark in o.VerdictMarks)
                r.AppendLine($"• {mark}");
        }
        ReasonsBox.Text = r.ToString();

        var p = new StringBuilder();
        p.AppendLine($"Mode: {o.Mode}");
        p.AppendLine(string.Create(CultureInfo.InvariantCulture, $"Total: {o.TotalElapsedSeconds:F2} s"));
        if (o.PhaseMilliseconds.Count > 0)
        {
            p.AppendLine();
            foreach (var kv in o.PhaseMilliseconds.OrderByDescending(k => k.Value))
                p.AppendLine($"{kv.Key}: {kv.Value} ms");
        }
        PhasesBox.Text = p.ToString();
    }

    private static string Fmt(double v, string fmt) =>
        double.IsFinite(v) ? v.ToString(fmt, CultureInfo.InvariantCulture) : "n/a";

    private static string FmtPct(double v) =>
        double.IsFinite(v) ? v.ToString("P2", CultureInfo.InvariantCulture) : "n/a";
}
