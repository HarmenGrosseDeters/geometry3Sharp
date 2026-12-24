using System.Windows;
using System.Windows.Controls;
using System.Windows.Input;
using System.Windows.Media;
using System.Windows.Media.Media3D;
using g3;
using RepairDesktop.Core;

namespace RepairDesktop;

/// <summary>
/// Built-in WPF Viewport3D presenter for a DMesh3 and its library-reported defect overlays.
/// Contains display-buffer conversion and orbit/pan/zoom camera controls only (no geometry algorithms).
/// </summary>
public sealed class MeshViewport : Border
{
    public const int MaxDisplayedOpenEdges = 5000;
    public const int MaxDisplayedOverlayTriangles = 40000;

    private readonly Viewport3D _viewport;
    private readonly PerspectiveCamera _camera;
    private readonly ModelVisual3D _sceneRoot;
    private readonly Model3DGroup _models;

    private Model3DGroup? _meshGroup;
    private Model3DGroup? _openEdgeGroup;
    private Model3DGroup? _crossingGroup;
    private Model3DGroup? _insideOutGroup;
    private Model3DGroup? _lostGroup;

    private Point3D _target = new(0, 0, 0);
    private Vector3d _displayOrigin = Vector3d.Zero;
    private double _radius = 3.0;
    private double _yawRad = 0.7;
    private double _pitchRad = 0.45;
    private double _sceneDiagonal = 1.0;

    private Point _lastMouse;
    private bool _orbiting;
    private bool _panning;
    private bool _suppressCameraEvent;

    public event Action<Point3D, double, double, double>? CameraChanged;

    public int OpenEdgesShown { get; private set; }
    public int OpenEdgesTotal { get; private set; }
    public int CrossingTrianglesShown { get; private set; }
    public int CrossingTrianglesTotal { get; private set; }
    public int InsideOutTrianglesShown { get; private set; }
    public int InsideOutTrianglesTotal { get; private set; }
    public int LostTrianglesShown { get; private set; }
    public int LostTrianglesTotal { get; private set; }

    public MeshViewport()
    {
        Background = new SolidColorBrush(Color.FromRgb(28, 32, 38));
        ClipToBounds = true;

        _camera = new PerspectiveCamera
        {
            FieldOfView = 42,
            NearPlaneDistance = 0.01,
            FarPlaneDistance = 10000
        };

        _models = new Model3DGroup();
        _models.Children.Add(new AmbientLight(Color.FromRgb(88, 92, 102)));
        _models.Children.Add(new DirectionalLight(Color.FromRgb(215, 218, 224), new Vector3D(-0.6, -0.8, -1.0)));
        _models.Children.Add(new DirectionalLight(Color.FromRgb(110, 120, 138), new Vector3D(0.9, 0.5, 0.6)));

        _sceneRoot = new ModelVisual3D { Content = _models };
        _viewport = new Viewport3D
        {
            Camera = _camera,
            IsHitTestVisible = false
        };
        _viewport.Children.Add(_sceneRoot);
        Child = _viewport;

        MouseDown += OnMouseDown;
        MouseUp += OnMouseUp;
        MouseMove += OnMouseMove;
        MouseWheel += OnMouseWheel;
        LostMouseCapture += OnLostMouseCapture;
        UpdateCamera(raiseEvent: false);
    }

    public void Clear()
    {
        RemoveGroup(ref _meshGroup);
        RemoveGroup(ref _openEdgeGroup);
        RemoveGroup(ref _crossingGroup);
        RemoveGroup(ref _insideOutGroup);
        RemoveGroup(ref _lostGroup);
        OpenEdgesShown = OpenEdgesTotal = 0;
        CrossingTrianglesShown = CrossingTrianglesTotal = 0;
        InsideOutTrianglesShown = InsideOutTrianglesTotal = 0;
        LostTrianglesShown = LostTrianglesTotal = 0;
    }

    public void SetMesh(
        DMesh3? mesh,
        DefectReport? report,
        IReadOnlyList<int>? lostTriangleIds,
        Color baseColor,
        bool fitCamera,
        Vector3d? sharedOrigin = null)
    {
        Clear();
        if (mesh == null || mesh.TriangleCount == 0)
            return;

        AxisAlignedBox3d bounds = mesh.GetBounds();
        _displayOrigin = sharedOrigin ?? bounds.Center;
        double rawDiag = bounds.DiagonalLength;
        _sceneDiagonal = rawDiag > 0 && double.IsFinite(rawDiag) ? rawDiag : 1.0;

        _meshGroup = new Model3DGroup();
        MeshGeometry3D solidGeo = BuildTriangles(mesh, null, 0, _displayOrigin, 0.0, out _);
        var frontMat = new DiffuseMaterial(new SolidColorBrush(baseColor));
        frontMat.Freeze();
        // Back material highlights exposed backfaces in muted dark amber.
        var backMat = new DiffuseMaterial(new SolidColorBrush(Color.FromRgb(150, 92, 54)));
        backMat.Freeze();
        var model = new GeometryModel3D(solidGeo, frontMat) { BackMaterial = backMat };
        model.Freeze();
        _meshGroup.Children.Add(model);
        _models.Children.Add(_meshGroup);

        double overlayOffset = _sceneDiagonal * 0.0008;
        if (report != null)
        {
            if (report.OpenEdges.Count > 0)
            {
                OpenEdgesTotal = report.OpenEdges.Count;
                _openEdgeGroup = BuildEdgeRibbons(mesh, report.OpenEdges, _displayOrigin, _sceneDiagonal * 0.0028, Color.FromRgb(235, 58, 58), out int shown);
                OpenEdgesShown = shown;
                _models.Children.Add(_openEdgeGroup);
            }

            if (report.SelfIntersectionTriangles.Count > 0)
            {
                CrossingTrianglesTotal = report.SelfIntersectionTriangles.Count;
                _crossingGroup = BuildOverlayTriangles(mesh, report.SelfIntersectionTriangles, _displayOrigin, overlayOffset, Color.FromRgb(220, 52, 220), out int shown);
                CrossingTrianglesShown = shown;
                _models.Children.Add(_crossingGroup);
            }

            if (report.InsideOutTriangles.Count > 0)
            {
                InsideOutTrianglesTotal = report.InsideOutTriangles.Count;
                _insideOutGroup = BuildOverlayTriangles(mesh, report.InsideOutTriangles, _displayOrigin, overlayOffset, Color.FromRgb(240, 128, 32), out int shown);
                InsideOutTrianglesShown = shown;
                _models.Children.Add(_insideOutGroup);
            }
        }

        if (lostTriangleIds != null && lostTriangleIds.Count > 0)
        {
            LostTrianglesTotal = lostTriangleIds.Count;
            _lostGroup = BuildOverlayTriangles(mesh, lostTriangleIds, _displayOrigin, overlayOffset * 1.25, Color.FromArgb(190, 245, 200, 48), out int shown);
            LostTrianglesShown = shown;
            _models.Children.Add(_lostGroup);
        }

        if (fitCamera)
            FitToBounds(bounds, _displayOrigin);
    }

    public Vector3d DisplayOrigin => _displayOrigin;

    public string GetCapNotice()
    {
        var parts = new List<string>();
        if (OpenEdgesTotal > OpenEdgesShown)
            parts.Add($"open {OpenEdgesShown:N0}/{OpenEdgesTotal:N0}");
        if (CrossingTrianglesTotal > CrossingTrianglesShown)
            parts.Add($"cross {CrossingTrianglesShown:N0}/{CrossingTrianglesTotal:N0}");
        if (InsideOutTrianglesTotal > InsideOutTrianglesShown)
            parts.Add($"flip {InsideOutTrianglesShown:N0}/{InsideOutTrianglesTotal:N0}");
        if (LostTrianglesTotal > LostTrianglesShown)
            parts.Add($"lost {LostTrianglesShown:N0}/{LostTrianglesTotal:N0}");
        return parts.Count == 0 ? "" : "Capped: " + string.Join(", ", parts);
    }

    public void SetOverlayVisibility(bool openEdges, bool crossings, bool insideOut, bool lostParts)
    {
        ToggleGroup(_openEdgeGroup, openEdges);
        ToggleGroup(_crossingGroup, crossings);
        ToggleGroup(_insideOutGroup, insideOut);
        ToggleGroup(_lostGroup, lostParts);
    }

    public void FitToBounds(AxisAlignedBox3d bounds, Vector3d? sharedOrigin = null)
    {
        Vector3d origin = sharedOrigin ?? _displayOrigin;
        Vector3d localCenter = bounds.Center - origin;
        _target = new Point3D(localCenter.x, localCenter.y, localCenter.z);
        double rawDiag = bounds.DiagonalLength;
        _sceneDiagonal = rawDiag > 0 && double.IsFinite(rawDiag) ? rawDiag : 1.0;
        _radius = _sceneDiagonal * 1.45;
        _camera.NearPlaneDistance = _sceneDiagonal * 0.001;
        _camera.FarPlaneDistance = _sceneDiagonal * 100.0;
        UpdateCamera(raiseEvent: true);
    }

    public void ApplyCamera(Point3D target, double radius, double yawRad, double pitchRad)
    {
        _suppressCameraEvent = true;
        try
        {
            _target = target;
            _radius = Math.Max(radius, _sceneDiagonal * 0.01);
            _yawRad = yawRad;
            _pitchRad = Math.Clamp(pitchRad, -1.45, 1.45);
            _camera.NearPlaneDistance = Math.Max(_radius * 0.001, double.Epsilon);
            _camera.FarPlaneDistance = Math.Max(_radius * 100.0, _sceneDiagonal * 10.0);
            UpdateCamera(raiseEvent: false);
        }
        finally
        {
            _suppressCameraEvent = false;
        }
    }

    private void ToggleGroup(Model3DGroup? group, bool visible)
    {
        if (group == null) return;
        bool present = _models.Children.Contains(group);
        if (visible && !present)
            _models.Children.Add(group);
        else if (!visible && present)
            _models.Children.Remove(group);
    }

    private void RemoveGroup(ref Model3DGroup? group)
    {
        if (group != null)
        {
            _models.Children.Remove(group);
            group = null;
        }
    }

    private void UpdateCamera(bool raiseEvent)
    {
        double cosPitch = Math.Cos(_pitchRad);
        var offset = new Vector3D(
            _radius * cosPitch * Math.Cos(_yawRad),
            _radius * cosPitch * Math.Sin(_yawRad),
            _radius * Math.Sin(_pitchRad));
        _camera.Position = _target + offset;
        _camera.LookDirection = -offset;
        _camera.UpDirection = new Vector3D(0, 0, 1);

        if (raiseEvent && !_suppressCameraEvent)
            CameraChanged?.Invoke(_target, _radius, _yawRad, _pitchRad);
    }

    private void OnMouseDown(object sender, MouseButtonEventArgs e)
    {
        _lastMouse = e.GetPosition(this);
        if (e.ChangedButton == MouseButton.Left && (Keyboard.Modifiers & ModifierKeys.Shift) == 0)
        {
            _orbiting = true;
            CaptureMouse();
        }
        else if (e.ChangedButton is MouseButton.Right or MouseButton.Middle
                 || (e.ChangedButton == MouseButton.Left && (Keyboard.Modifiers & ModifierKeys.Shift) != 0))
        {
            _panning = true;
            CaptureMouse();
        }
    }

    private void OnMouseUp(object sender, MouseButtonEventArgs e)
    {
        if (_orbiting || _panning)
        {
            _orbiting = _panning = false;
            ReleaseMouseCapture();
        }
    }

    private void OnLostMouseCapture(object sender, MouseEventArgs e)
    {
        _orbiting = _panning = false;
    }

    private void OnMouseMove(object sender, MouseEventArgs e)
    {
        if (!_orbiting && !_panning) return;
        Point now = e.GetPosition(this);
        double dx = now.X - _lastMouse.X;
        double dy = now.Y - _lastMouse.Y;
        _lastMouse = now;

        if (_orbiting)
        {
            _yawRad -= dx * 0.008;
            _pitchRad = Math.Clamp(_pitchRad + dy * 0.008, -1.45, 1.45);
            UpdateCamera(raiseEvent: true);
        }
        else if (_panning)
        {
            Vector3D forward = _camera.LookDirection;
            forward.Normalize();
            Vector3D right = Vector3D.CrossProduct(forward, _camera.UpDirection);
            if (right.Length > 1e-9) right.Normalize();
            Vector3D up = Vector3D.CrossProduct(right, forward);
            double scale = _radius * 0.0018;
            _target = _target - right * (dx * scale) + up * (dy * scale);
            UpdateCamera(raiseEvent: true);
        }
    }

    private void OnMouseWheel(object sender, MouseWheelEventArgs e)
    {
        double factor = e.Delta > 0 ? 0.85 : 1.18;
        _radius = Math.Max(_radius * factor, _sceneDiagonal * 0.05);
        UpdateCamera(raiseEvent: true);
    }

    private static Vector3d SafeUnit(Vector3d v)
    {
        double m = Math.Max(Math.Abs(v.x), Math.Max(Math.Abs(v.y), Math.Abs(v.z)));
        if (m <= 0 || !double.IsFinite(m)) return Vector3d.Zero;
        Vector3d s = v / m;
        double len = Math.Sqrt(s.x * s.x + s.y * s.y + s.z * s.z);
        return len > 0 ? s / len : Vector3d.Zero;
    }

    private static MeshGeometry3D BuildTriangles(
        DMesh3 mesh,
        IReadOnlyList<int>? subset,
        int maxCount,
        Vector3d origin,
        double normalOffset,
        out int shown)
    {
        var positions = new Point3DCollection();
        var indices = new Int32Collection();
        shown = 0;

        IEnumerable<int> tids = subset ?? mesh.TriangleIndices();
        foreach (int tid in tids)
        {
            if (!mesh.IsTriangle(tid)) continue;
            if (maxCount > 0 && shown >= maxCount) break;
            Index3i t = mesh.GetTriangle(tid);
            Vector3d a = mesh.GetVertex(t.a) - origin;
            Vector3d b = mesh.GetVertex(t.b) - origin;
            Vector3d c = mesh.GetVertex(t.c) - origin;
            if (normalOffset > 0)
            {
                Vector3d n = SafeUnit((b - a).Cross(c - a));
                if (n != Vector3d.Zero)
                {
                    Vector3d shift = n * normalOffset;
                    a += shift; b += shift; c += shift;
                }
            }
            int idx = positions.Count;
            positions.Add(new Point3D(a.x, a.y, a.z));
            positions.Add(new Point3D(b.x, b.y, b.z));
            positions.Add(new Point3D(c.x, c.y, c.z));
            indices.Add(idx);
            indices.Add(idx + 1);
            indices.Add(idx + 2);
            shown++;
        }

        var geo = new MeshGeometry3D { Positions = positions, TriangleIndices = indices };
        geo.Freeze();
        return geo;
    }

    private static Model3DGroup BuildOverlayTriangles(
        DMesh3 mesh,
        IReadOnlyList<int> tids,
        Vector3d origin,
        double normalOffset,
        Color color,
        out int shown)
    {
        MeshGeometry3D geo = BuildTriangles(mesh, tids, MaxDisplayedOverlayTriangles, origin, normalOffset, out shown);
        var mat = new MaterialGroup();
        mat.Children.Add(new DiffuseMaterial(new SolidColorBrush(color)));
        mat.Children.Add(new EmissiveMaterial(new SolidColorBrush(Color.FromArgb(95, color.R, color.G, color.B))));
        mat.Freeze();
        var model = new GeometryModel3D(geo, mat) { BackMaterial = mat };
        model.Freeze();
        var group = new Model3DGroup();
        group.Children.Add(model);
        return group;
    }

    // WPF Viewport3D has no native LineList topology, so open-edge endpoints are displayed as thin quads.
    private static Model3DGroup BuildEdgeRibbons(
        DMesh3 mesh,
        IReadOnlyList<Index2i> edges,
        Vector3d origin,
        double halfWidth,
        Color color,
        out int shown)
    {
        var positions = new Point3DCollection();
        var indices = new Int32Collection();
        shown = 0;

        foreach (Index2i edge in edges)
        {
            if (shown >= MaxDisplayedOpenEdges) break;
            if (!mesh.IsVertex(edge.a) || !mesh.IsVertex(edge.b)) continue;
            Vector3d p0 = mesh.GetVertex(edge.a) - origin;
            Vector3d p1 = mesh.GetVertex(edge.b) - origin;
            Vector3d dUnit = SafeUnit(p1 - p0);
            if (dUnit == Vector3d.Zero) continue;
            Vector3d up = Math.Abs(dUnit.z) < 0.9 ? Vector3d.AxisZ : Vector3d.AxisX;
            Vector3d side = SafeUnit(dUnit.Cross(up)) * halfWidth;

            int idx = positions.Count;
            positions.Add(new Point3D(p0.x - side.x, p0.y - side.y, p0.z - side.z));
            positions.Add(new Point3D(p0.x + side.x, p0.y + side.y, p0.z + side.z));
            positions.Add(new Point3D(p1.x + side.x, p1.y + side.y, p1.z + side.z));
            positions.Add(new Point3D(p1.x - side.x, p1.y - side.y, p1.z - side.z));
            indices.Add(idx); indices.Add(idx + 1); indices.Add(idx + 2);
            indices.Add(idx); indices.Add(idx + 2); indices.Add(idx + 3);
            shown++;
        }

        var geo = new MeshGeometry3D { Positions = positions, TriangleIndices = indices };
        geo.Freeze();
        var mat = new EmissiveMaterial(new SolidColorBrush(color));
        mat.Freeze();
        var model = new GeometryModel3D(geo, mat) { BackMaterial = mat };
        model.Freeze();
        var group = new Model3DGroup();
        group.Children.Add(model);
        return group;
    }
}
