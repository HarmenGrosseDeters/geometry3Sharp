# TerrainTilesViewer

Minimal distance-LOD viewer assets for `TerrainTilePyramid` (Stage 4 of #4635; its exports are experimental, `G3EXP006`):

- **`index.html`:** zero-dependency WebGL2 viewer for OGC **3D Tiles 1.1** (`tileset.json` + `.glb`) written by `gs.TerrainTile3DTilesWriter`. Copy `index.html` into the exported tileset directory and serve locally (`python -m http.server`). Selects tile LODs by screen-space error (`sse = geometricError * viewportHeight / (2 * distance * tan(fovY / 2))`) with optional LOD tinting.
- **`TerrainTileLodViewer.cs` + `TerrainTileLodViewer.tscn`:** minimal Godot 4.x .NET scene script switching tile `MeshInstance3D` LOD levels by camera distance, consuming `GodotTerrainTileInterop.ToGodotMeshData`. Not compiled by headless CI (requires Godot 4.x .NET and the `geometry3Sharp.Godot` package).
