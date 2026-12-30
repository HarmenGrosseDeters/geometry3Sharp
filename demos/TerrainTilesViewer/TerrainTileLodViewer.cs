// Minimal Godot 4 C# distance-LOD scene script demonstrating TerrainTilePyramid + GodotTerrainTileInterop (G3EXP006).
// Requires Godot 4.x .NET with geometry3Sharp.Godot referenced (not built by the headless library CI).
#pragma warning disable G3EXP006
using System;
using g3;
using Godot;
using gs;

public partial class TerrainTileLodViewer : Node3D
{
    [Export] public float BaseSwitchDistance { get; set; } = 80.0f;
    [Export] public int TileSize { get; set; } = 32;
    [Export] public int LevelCount { get; set; } = 3;
    [Export] public double HeightError { get; set; } = 0.1;

    private TerrainTilePyramid _pyramid;
    private Node3D _meshRoot;
    private MeshInstance3D[,,] _instances;
    private Vector3[] _tileCenters;

    public override void _Ready()
    {
        // Rotate Z-up terrain data into Godot's Y-up frame: (x, y, z) -> (x, z, -y).
        _meshRoot = new Node3D { Name = "TerrainRoot", RotationDegrees = new Vector3(-90.0f, 0.0f, 0.0f) };
        AddChild(_meshRoot);

        int n = 129;
        var z = new double[n * n];
        for (int j = 0; j < n; ++j)
            for (int i = 0; i < n; ++i)
                z[i + n * j] = 8.0 * Math.Sin(i * 0.08) * Math.Cos(j * 0.07) + 0.004 * (i - 64.0) * (j - 64.0);

        var grid = new HeightGrid(z, n, n, 0, 0, 1.0);
        _pyramid = new TerrainTilePyramid {
            Grid = grid,
            TileSize = TileSize,
            LevelCount = LevelCount,
            HeightError = HeightError
        };
        if (!_pyramid.Compute())
            throw new InvalidOperationException($"{_pyramid.Status}: {_pyramid.Message}");

        _instances = new MeshInstance3D[_pyramid.TilesX, _pyramid.TilesY, _pyramid.LevelCount];
        _tileCenters = new Vector3[_pyramid.TilesX * _pyramid.TilesY];
        Vector3d rootOffset = new Vector3d(0.5 * (n - 1), 0.5 * (n - 1), _pyramid.SharedDatumZ);

        for (int ty = 0; ty < _pyramid.TilesY; ++ty) {
            for (int tx = 0; tx < _pyramid.TilesX; ++tx) {
                TerrainTile t0 = _pyramid.GetTile(tx, ty, 0);
                Vector3d localCenter = t0.TileOrigin - rootOffset;
                _tileCenters[tx + _pyramid.TilesX * ty] = new Vector3((float)localCenter.x, (float)localCenter.z, (float)-localCenter.y);

                for (int l = 0; l < _pyramid.LevelCount; ++l) {
                    GodotMeshData data = _pyramid.ToGodotMeshData(tx, ty, l, includeWalls: true, originOffset: rootOffset);
                    if (data.TotalTriangleCount == 0) continue;
                    var mi = new MeshInstance3D {
                        Name = $"Tile_{tx}_{ty}_L{l}",
                        Mesh = data.ToArrayMesh(),
                        Visible = l == 0
                    };
                    _meshRoot.AddChild(mi);
                    _instances[tx, ty, l] = mi;
                }
            }
        }
    }

    public override void _Process(double delta)
    {
        Camera3D cam = GetViewport()?.GetCamera3D();
        if (cam == null || _instances == null) return;
        Vector3 camPos = ToLocal(cam.GlobalPosition);

        for (int ty = 0; ty < _pyramid.TilesY; ++ty) {
            for (int tx = 0; tx < _pyramid.TilesX; ++tx) {
                float d = camPos.DistanceTo(_tileCenters[tx + _pyramid.TilesX * ty]);
                int level = 0;
                while (level + 1 < _pyramid.LevelCount && d > BaseSwitchDistance * Math.Pow(2.0, level))
                    level++;

                for (int l = 0; l < _pyramid.LevelCount; ++l) {
                    MeshInstance3D mi = _instances[tx, ty, l];
                    if (mi != null) mi.Visible = l == level;
                }
            }
        }
    }
}
#pragma warning restore G3EXP006
