# Terrain Engineering & Point Cloud Processing

This guide covers height grids (DGM/DTM) and error-certified TIN generation (`HeightGrid`, `TerrainGridTin`), certified slope design (`TerrainSlopeDesign`), cut/fill cell volumes (`TerrainCellVolumes`, `TerrainVolumeDifference`), terrain safety lines and dual contouring, LiDAR ground filtering (`ClothSimulationFilter`), and point cloud normal estimation and surface reconstruction (`PointCloudNormals`, `PointCloudSurface`).

---

## Common tasks

The samples assume `using g3; using gs;`. `grid` is a `HeightGrid`, `tin` a terrain `DMesh3` and `points` a list of `Vector3d`
of your own. `before` and `after` are two height grids.

| I want to | Go to |
|---|---|
| A triangle surface from a height grid, within a tolerance | [TIN](#a-triangle-surface-from-a-height-grid) |
| Cut and fill volumes between two surveys | [Volumes](#cut-and-fill-volumes) |
| Contour lines and height profiles | [Contours](#contour-lines-and-a-profile) |
| Basins and lake volumes | [Basins](#basins-and-lakes) |
| A surface from a point cloud | [Points](#a-surface-from-points) |
| Slopes from a toe line to the terrain | [Slope design](#certified-slope-design-terrainslopedesign) |

### A triangle surface from a height grid

```csharp
var builder = new TerrainGridTin { Grid = grid, Epsilon = 0.1 };
if (builder.Compute()) {
    var surface = builder.Result;
}
```

More: [height grids and TINs](#height-grids-dgm--dtm--certified-tins).

### Cut and fill volumes

```csharp
var volumes = TerrainCellVolumes.Of(before, after, x0: 0, y0: 0, dx: 5.0, dy: 5.0, nx: 2, ny: 2);
volumes.Compute();
```

More: [cut/fill volumes](#cutfill-cell-volumes-terrain-tools--lidar-ground-filtering).

### Contour lines and a profile

```csharp
var contours = new TerrainContours(tin) { Interval = 2.0, UpAxis = TerrainUpAxis.Z };
if (contours.Compute())
    foreach (TerrainContourLine line in contours.Lines)
        Console.WriteLine($"{line.Level}: {line.Points.Count} points");

var profile = new TerrainProfile(tin) { Path = new[] { new Vector2d(0, 5), new Vector2d(10, 5) } };
profile.Compute();
```

More: [contours and profiles](#contour-lines-and-height-profiles-terraincontours-terrainprofile).

### Basins and lakes

```csharp
var basins = new TerrainBasins { Terrain = tin };
basins.Compute();
```

More: [basins and lake volumes](#basins-spill-levels--lake-volumes-terrainbasins).

### A surface from points

Experimental: it needs `#pragma warning disable G3EXP001`.

```csharp
#pragma warning disable G3EXP001
var surface = new PointCloudSurface(points);
surface.Compute();
```

More: [point cloud processing](#point-cloud-processing).

---

## Height Grids (DGM / DTM) & Certified TINs

- **Namespace & classes:** `g3.HeightGrid`, `g3.HeightGridReader`, `g3.HeightGridWriter`, `gs.TerrainGridTin`, `gs.TerrainBreakline`
- **Units:** the terrain tools need x, y and z in one unit, and no reader converts. A GeoTIFF with geographic positions (longitude, latitude) reads as it is, with `GeographicPositions = true` and a note in `Message`: reproject it first. XYZ and ESRI ASCII files do not name their units, so check them yourself.
- **Example:** [TerrainToolsExample.cs](../examples/TerrainToolsExample.cs); the chain DGM, TIN, volumes, crests, safety line: [TerrainPipelineExample.cs](../examples/TerrainPipelineExample.cs)
- **Input / mutability:** Reads regular-lattice XYZ ASCII, ESRI ASCII Grid (`.asc`), and single-band IEEE floating-point GeoTIFF (`.tif` / `.tiff`, uncompressed/LZW/Deflate with optional Predictor 3 and sub-region `HeightGridReadOptions.CellWindow`) rasters with no-data gaps (status codes instead of exceptions).
- **Guarantees & limits:**
  - `HeightGrid.BuildMesh` builds the full 2-triangles-per-cell grid TIN.
  - `TerrainGridTin` produces a drastically lighter TIN with a **certified exact vertical error**: the exact maximum distance between the TIN and the grid surface is at most `Epsilon` (reported in `SurfaceError`, including output world-coordinate rounding).
  - For raw scattered `(x, y, z)` points without grid snapping, `gs.TerrainScatteredTIN` builds an exact 2D Delaunay TIN with a guaranteed vertical height error (`MaxError`) against one representative height per unique `(x, y)` position ([design note](../internal/design/TERRAIN_SCATTERED_TIN.md), [example](../examples/TerrainScatteredTINExample.cs), #2973).
    - **Exact `(x, y)` duplicates:** when duplicates have different heights, no height field can fit all of them; check `RawMaxErrorMet`, `RawAchievedError`, and `Message`.
    - **Unfiltered noisy scans:** set `MaxVertices` (no cap by default) or filter ground returns first; `MaxError` below noise inserts up to ~2n triangles and worsens true-surface error.
    - **Breaklines, outline and holes:** `Breaklines` (surveyed lines, heights required) become edges, `Outline` and `Holes` limit the area; their edges follow the terrain within `MaxError` ([example](../examples/TerrainBreaklinesExample.cs)). Nothing is moved: points that lie exactly on a line and contradict it are listed in `Conflicts`, all others stay within `MaxError`.
    - **Border:** it is the convex hull of the points, except where a straight side would pass points right behind it at another height, as along the outer row of a turned grid (its coordinates are rounded). There the border goes through these points, so no border edge is more than `MaxError` off a point less than 2 % of the point spacing behind it. The spacing is taken at each point. The strip in front holds no point; deeper notches stay closed, clip them with an `Outline` ([details](../internal/design/TERRAIN_SCATTERED_TIN.md#6-the-border-of-the-points-4108)).
    - **Lines that do not fit:** lines that meet with heights more than `MaxError` apart end the run (`ContradictingLines`, `ContradictingPlaces`). `LinesAgree`, `LineHeightGap`, `StepTriangles` and `LineLengthWithoutData` say how the lines fit the points; a met bound alone does not. `CheckLineHeights = false` skips the comparison and saves about half the time.
  - `TerrainGridTin`: breaklines (`TerrainBreakline`) are preserved as edge chains using either grid heights or surveyed input `z` heights (`TerrainBreaklineHeights`, `BreaklineError`); no-data cells are omitted.
- **Height at (x, y) on a TIN:** build a `g3.TriangleQuadtree2d` from its triangles and call `TryGetHeight`; `QueryHeights` returns every surface above the point ([semantics](analysis-and-queries.md#2d-loose-quadtrees-loosequadtree2d--adapters)).
- **CLI:** `g3cli dgm`, `g3cli dgm_tin` ([g3cli README](../../tools/g3cli/README.md)).
- **Further reading:** [TERRAIN_DGM_TO_TIN.md](../internal/design/TERRAIN_DGM_TO_TIN.md)

---

## Tiled Multi-LOD Terrain (`TerrainTilePyramid`)

- **Experimental exports:** `TerrainTileNormals`, `TerrainTile3DTilesWriter` and `GodotTerrainTileInterop` need `#pragma warning disable G3EXP006` (see the README). `UpdateRegion` matched a full rebuild bit for bit after 40 local edits on 10 real elevation windows without missing data ([#4834](https://github.com/HarmenGrosseDeters/geometry3Sharp/issues/4834)).
- **Namespace & classes:** `gs.TerrainTilePyramid`, `gs.TerrainTile`, `gs.TerrainTilePyramidStatus`, `gs.TerrainTileUpdateResult`, `gs.TerrainTileNormals`, `gs.TerrainTile3DTilesWriter`, `gs.TerrainTile3DTilesResult` (and `g3.GodotTerrainTileInterop` in `addons/geometry3Sharp.Godot`)
- **Example:** [TerrainTilePyramidExample.cs](../examples/TerrainTilePyramidExample.cs); minimal distance-LOD viewer assets in `demos/TerrainTilesViewer/` (`index.html` WebGL2 3D Tiles 1.1 viewer and Godot 4 `.tscn`/`.cs` scene script).
- **Cross-edge normals & export:** `TerrainTileNormals.BuildTileMeshWithSharedNormals` yields bit-identical seam and corner normals (outward horizontal on wall bottoms) without mutating the pyramid; after `UpdateRegion`, call `TerrainTileNormals.GetTilesToRefresh(pyramid, updateResult)` to include the 8 same-level neighbours whose shared edge/corner normals can change. `GodotTerrainTileInterop.ToGodotMeshData` exports CW buffers with `OriginOffset`. `TerrainTile3DTilesWriter.Write` emits 3D Tiles 1.1 `tileset.json` and content-hashed Y-up `.glb` tiles via `GLTFWriter`, writing new `.glb` files first and switching `tileset.json` last before removing unreferenced old `.glb` tiles.
- **Settings:** `Grid` (`NX, NY >= 2`, `NX * NY <= 2^26`, finite origin and positive finite `CellSize` within double-precision seam resolution), `TileSize` (cells per edge, `>= 2`, default `128`, remainder tiles allowed on East/North), `LevelCount` (`>= 1`, default `4`, with finite `HeightError * 4^(LevelCount - 1)` and `2 * maxLevelError`), `HeightError` (level-0 bound, `> 0`, finite, default `0.1`), and `CancelF`. Level `l` targets error `HeightError * 4^l` with no extra schedule option.
- **Incremental digging (`UpdateRegion`):** After modifying `Grid` inside an inclusive node box or world `AxisAlignedBox2d`, call `UpdateRegion` to rebuild only overlapping tiles, seams whose two-cell strip overlaps the edit, neighbours whose shared edge changed, and any coupled seam-rescue component. Output matches a fresh `Compute()` bit-for-bit.
  - Re-upload `SurfaceMesh` for `RebuiltTileCoords` and `MeshWithWalls` for `RebuiltWallTileCoords` (includes wall-only neighbours and tiles that became empty due to `NoData`). When `SharedDatumChanged` is `true`, update `TileOrigin.z` on all tiles (untouched tiles keep their existing mesh references).
  - Calls rejected upfront for invalid arguments or changed settings return `InvalidInput` and record no box (any existing pending boxes stay intact). Once an in-bounds edit is accepted, if the update fails, cancels, or `CancelF` throws, the prior pyramid stays unchanged and the clamped box is kept in a bounded pending list (up to `256` boxes; overlapping or low-added-area boxes merge, and when full the pair adding the least area merges) processed on later `UpdateRegion` calls until one commits or `Compute()` runs.
  - `UpdateRegion` blocks the caller, uses worker threads (`gParallel`), and reads `Grid.Z` in place. Concurrent calls or writing to `Grid.Z` during an update are not supported; background callers must queue edits until it returns. For interactive digs, use a small `TileSize` (`32`–`64`).
- **Guarantees & limits:**
  - Reuses `TerrainGridTin` with no second triangulator. Shared interior seams are computed from the symmetric two-cell strip around each seam with its outer boundary nodes pre-selected using global grid indices, so adjacent tiles at the same level share bit-identical seam vertices and edges regardless of build order or thread count.
  - Whenever an interior point still forces a diagonal flip across a corner or border strip and prevents convergence, a synchronous monotone seam rescue pass adds the missing integer seam nodes on both neighbours and rebuilds the affected pair until every valid tile meets `SurfaceError <= GuaranteedError` with `Status == Ok` (or returns `Failed` if `TerrainGridTin` fails, rescue makes no seam progress, or the rescue-pass limit is exceeded).
  - Each `TerrainTile` exposes `SurfaceMesh` (pure terrain surface for error checks, collision, and height queries) and `MeshWithWalls` (edge-manifold surface plus downward walls on shared interior seams with data on both sides; NoData diagonal checkerboards can produce bowtie vertices, matching `SurfaceMesh`). Walls drop to `minZ(seam) - 2 * maxLevelError` (corners at the minimum of their two incident seams), closing cracks across any pair of adjacent levels without knowing the neighbour's level.
  - `TileOrigin` places XY at the tile center and Z at the shared `SharedDatumZ` midpoint of valid cells so 32-bit exports preserve precision at large (e.g. UTM) coordinates.
  - Outer map borders and one-sided coastlines (missing data) carry no walls; empty tiles report `HasData == false`. Non-finite heights (`NaN`, `±Infinity`) are treated as missing data, matching `HeightGrid`. Unused orphan nodes surrounded by missing data do not affect `SharedDatumZ` or wall bottoms.
  - Results are bit-identical across parallel and serial execution (`gParallel`). Away from the index-space rounding-margin floor, mesh vertices and triangles are bit-identical under power-of-two scaling (scaling `HeightError` and any non-zero origin by the same `2^k`); reported `SurfaceError` bounds include a non-homogeneous `1 + zmax` rounding term. `CancelF` may be invoked concurrently from worker threads and must be thread-safe.

```csharp
using g3;
using gs;

var pyramid = new TerrainTilePyramid {
    Grid = grid,
    TileSize = 128,
    LevelCount = 4,
    HeightError = 0.1
};
if (!pyramid.Compute())
    Console.WriteLine($"{pyramid.Status}: {pyramid.Message}");
TerrainTile finest = pyramid.GetTile(0, 0, 0);
// finest.SurfaceMesh (terrain only), finest.MeshWithWalls (crack-free render mesh)
```

---

## Balanced Building Pads (`TerrainBuildingPad`)

- **Measured:** 150 pads on 50 real elevation windows were right: rectangular outlines, balanced level, default slopes ([#4834](https://github.com/HarmenGrosseDeters/geometry3Sharp/issues/4834)).
- **Namespace & classes:** `gs.TerrainBuildingPad`, `gs.TerrainBuildingPadStatus`
- **Example:** [TerrainBuildingPadExample.cs](../examples/TerrainBuildingPadExample.cs)
- **Inputs:** `Grid` (`HeightGrid`, never mutated), `Polygon` (simple non-self-intersecting `Polygon2d`, >= 3 finite vertices, non-zero area), `CutSlope` / `FillSlope` (`SlopeSpec`, defaults `1:1` and `1:1.5`), optional `FixedElevation`, `SwellFactor` (bank cut to placed fill multiplier, default `1.0`), `ElevationTolerance` (default `1e-6`), and `CancelF`.
- **Guarantees & limits:**
  - Every corner of every `HeightGrid` triangle overlapped by the polygon (plus edge endpoints where the outline crosses or touches a grid edge) is fixed at the pad elevation, so the surface is identically level over the entire polygon—including sub-cell pads and thin strips between rows.
  - Cut and fill propagate from the flattened pad footprint using the exact 2D Euclidean distance transform (Felzenszwalb and Huttenlocher 2012) and 8-connected BFS. Single pure-cut or pure-fill grid triangles along a diagonal can be up to `sqrt(2)` (~`1.41`) times as steep as `CutSlope` or `FillSlope`. Triangles that join cut to fill have no fixed limit: on ground that is already steep they can be several times as steep as asked, and somewhat steeper than the ground was. Disconnected valleys/hills behind ridges remain untouched.
  - Balance may not exist: `FillVolume(h) - CutVolume(h) * SwellFactor` is monotonically non-decreasing in `h`, so there is at most one balanced elevation, but it can jump discontinuously across zero when a slope spills into terrain steeper than itself. `Compute()` returns `NoBalancedElevation` (with both bracket sides in `JumpLow*` and `JumpHigh*`) only when the jump exceeds the continuous derivative bound and both sides exceed their own leftover tolerance `max(continuousBound, 1e-3 * max(sideCut * SwellFactor, sideFill))`.
  - Never silently clips: returns `PadOutOfBounds`, `PadHitsNoData`, `SlopeRunsOffMap`, or `SlopeHitsNoData` if the pad or graded slope leaves valid data, clearing `PadElevation`, volumes, and change-window outputs on every non-`Ok` status.
  - Integrates exact cut and fill volumes on `HeightGrid`'s fixed `(i, j)-(i+1, j+1)` diagonal triangulation, matching `TerrainVolumeDifference`. `ApplyTo(HeightGrid)` and `BuildModifiedGrid(source)` write only the changed nodes, leaving unrelated edits inside `ChangedWindow` untouched. `CancelF` is polled during validation, scanline pad collection, slope solving, and bisection.

---

## Certified Slope Design (`TerrainSlopeDesign`)

- **Namespace & classes:** `gs.TerrainSlopeDesign`, `SlopeToe`, `SlopeSpec`, `SlopePiece`, `SlopeRamp`, `CatchLine`, `TargetHeightLine`
- **Input / mutability:** Takes toe lines (`SlopeToe`) and a terrain `DMesh3` height field; generates slope surface, catch lines, target-height bench lines, volumes/areas, and composite terrain.
- **Guarantees & limits:**
  - **Never steeper than specified:** Every output triangle is verified exactly against its slope and supporting toe. Any uncertifiable design fails with `SlopeViolation` (`StatusKinds.NotCertified`) rather than returning an invalid slope.

    Where the ground crosses the toe (`Directions.Auto`), the cut and the fill share one vertex in `Composite`, while `SlopeRegion` has both heights, about two toe lowerings apart; the composite is checked for steepness there, but the planes of its triangles can pass the ends of the toe on the wrong side (up to 0.2 mm measured, no bound). Use `SlopeRegion` where the exact side of the toe matters.
  - **Tolerance-certified composite:** Composite stays within `Tolerance` (required; no library default) of the theoretical cut/fill clamp (`max(S_fill, min(T, S_cut))`) in what is joined to the toe, and on the terrain elsewhere (see terrain pockets), except for catch-point step shifts of up to `2 * UsedMinFeatureSize`; where cut and fill slopes meet at a toe crossing (`Directions.Auto`) the shift can be larger by the snap of the two catch points onto each other (up to the larger of `UsedMinFeatureSize` and 1e-4 of the toes' size).

    The shift is measured per composite and included in `CatchLine.ProvenUncertainty`.
  - **Ground at the toe height:** where the check or the composite would refuse the hair-thin cut or fill that the toe lowering leaves there, terrain within `ToeBand` of the slope (the depth of the narrowest feature the check can certify) counts as no work. `Volume`, `SlopeRegion` and `CatchLines` leave it out, and the composite can differ from the terrain by up to that depth there.
  - **Terrain left at the toe:** the cut or fill is what terrain beyond the slope joins to the toe along an edge. A wall that the toe reaches only at a point, or behind a strip at the toe's height, stays. `TerrainLeftAtToe` names such places within `Tolerance` of the toe, and `Message` says so; the result is `Success`, with a step steeper than specified there.
  - **Terrain pockets:** the slope ends where it first meets the terrain, so a ridge a few millimetres above it keeps the fill out of a hollow behind (and a dip keeps the cut from a rise). `TerrainPockets` lists such places with volume, plan area, a point and `StripHeight`, and `Message` counts them: those more than `Tolerance` beyond the slope behind a strip of terrain at most `Tolerance` short of it. The result is right as it is; to work a pocket, lower the ridge in the terrain.
  - **Several toes:** each slope ends at its own toe's end lines; those of other toes do not limit it, so the slope surface can step where one slope ends inside another. A closed toe stops every slope. An open toe does not say how far its design side goes: where another toe's slope runs across it, the slope is built there, and `SlopesAcrossToes` and `Message` name both toes.
  - **Catch lines and composite:** With `BuildComposite`, `CatchLines` are the edges that the slope and the terrain share in the composite. Where cut or fill is narrower than about `UsedMinFeatureSize`, a line can run along the toe, or stay where the composite has nothing to show.
  - **Catch-line accuracy:** Reports both local `CatchLine.Uncertainty` and certified `CatchLine.ProvenUncertainty` (checked against `RequiredCatchLineAccuracy`), plus `CatchLineBandWithoutLine` where slope and terrain approach within the uncertainty band away from the catch line.
  - **Determinism:** Independent of the order of the toe pieces (a closed toe that starts at another of its vertices can give a slightly different triangulation); single-threaded; bit-identical under power-of-two scaling.
- **Example:** [TerrainSlopeExample.cs](../examples/TerrainSlopeExample.cs)
- **End-to-end showcase:** [Site Model](showcases/site-model.md) ([SiteModelShowcaseExample.cs](../examples/SiteModelShowcaseExample.cs))
- **Further reading:** [TERRAIN.md](../internal/design/TERRAIN.md), [TERRAIN_RAMPS.md](../internal/design/TERRAIN_RAMPS.md)

```csharp
using g3;
using gs;

var design = new TerrainSlopeDesign {
    Toes = { SlopeToe.Constant(toePoints, closed: true, SlopeToe.Sides.Outside, SlopeSpec.Ratio(1.5)) },
    Terrain = tin,
    Tolerance = 0.05,        // required accuracy in meters
    BuildComposite = true
};
design.Compute();            // check Status (NoDaylight returns false with a partial result)
if (design.Status != TerrainSlopeDesign.Statuses.Success
    && design.Status != TerrainSlopeDesign.Statuses.NoDaylight)
    Console.WriteLine($"{design.Status} ({design.StatusKind}): {design.Message}");
```

### Key Options & UTM Local Frame

- **Slope directions & specs:** Cut, fill, or mixed `Directions.Auto`. Specify slopes via `SlopeSpec.Ratio(n)` (`1:n`), `Percent`, `Degrees`, or `Rise` (open toes use `Left`/`Right` sides, and each slope ends at the normals at its own toe's two ends, also next to other toes; closed toes use `Inside`/`Outside`). A U-shaped open toe with the slope inside needs level ends (within `Tolerance` where one limit would pass the other end and the other runs into the toe): the two limits are then the segment between them.
- **Bench levels & ramps:** `TargetHeights` extracts level lines (`TargetHeightLines`); `Ramps` cuts access ramps into cut slopes (`SlopeRamp`, cut-only in phase R1).
- **Composite modes:** `CompositeKinds.Full` (default) outputs the entire modified terrain; `CompositeKinds.Replacement` outputs only the replaced patch along with `ReplacedTerrainTriangles` and `CompositeTerrainVertices`.
- **UTM coordinates & `LocalFrame`:** Because output vertices round to world coordinates, `UsedMinFeatureSize` scales with coordinate magnitude (~1.5 cm at UTM with default `SlopeMargin`, micrometers near origin).

  Enable `LocalFrame = true` to compute in a local origin near the toes (`UsedOrigin`); all outputs are returned in that local frame (add `UsedOrigin` to XY to map back to world coordinates, noting half-ULP rounding is outside exact checks). While `Compute()` runs with `LocalFrame = true`, `Terrain` is translated in place and restored bit-for-bit on return (do not share that `Terrain` across concurrent threads).
- **What `LocalFrame` changes at map coordinates:** Without it, `Composite` leaves out strips of cut or fill thinner than `UsedMinFeatureSize`: its own volume can then differ from `Volume` by some litres, and a catch line can run beside such a strip. `Volume` and the position of the catch lines are not affected beyond `UsedMinFeatureSize`. With it, work with the local meshes: moved back to map coordinates, their thinnest triangles can fold or get slightly steeper than specified by the rounding.
- **Other operations at UTM:** the general recipe (an exact shift to a local origin and back) is in [Large coordinates](getting-started.md#4-large-coordinates-utm-gauss-krüger).
- **`CoordinateRatio` (the resolution rule):** the diagonal of the toes' XY box over the ulp of the largest toe or terrain coordinate; unchanged by a scaling by 2^k. From about 1e10 down a run needs a second attempt (a third from about 1e9, 2-12 s for a 200 m design); below about 1e8 it fails after 16-40 s. A run that needed more than one attempt or failed below 1e10 says so in `Message` and names `LocalFrame = true` (local coordinates, outputs in the local frame, no such limit). The explicit `LocalFrame` makes no note; there is no automatic local frame.
- **Internal kernel origin shift:** Even with `LocalFrame = false`, the slope envelope kernel shifts internally to an exact per-axis XY origin when every shifted coordinate is exact in binary64, then rounds outputs directly back to world coordinates. Where the end lines of an open toe meet is decided exactly.
- **`AttemptFailures`:** An attempt (a margin) whose composite build ends in an exception counts as a failed attempt: it is listed here (attempt number, margin, exception type and message), the margin is raised, and the next attempt runs. The list is empty when no attempt did this. If every attempt fails, the status is `CompositeFailed` and `Message` names these too.
- **Fan-direction cap (`MaxFanDirections`, default `512`):** Rejects excessively tight `Tolerance` values requiring too many cone facets per corner (`InvalidInput`, naming a valid `Tolerance`).

### Status Reference

| Status | `StatusKind` | Meaning & action |
|---|---|---|
| `Success` | `None` | Complete, certified result |
| `NoDaylight` | `None` | Slope did not reach terrain everywhere (`IsComplete = false`); partial result kept (`EndReasons.FootprintBoundary`, `HeightLimit`). Extend terrain or set `HeightLimit` |
| `InvalidInput`, `NotHeightField` | `InvalidInput` | Invalid toe/slope/parameter (`ToeProblems`) or non-height-field terrain under slope |
| `ToeSteeperThanSlope`, `ToeUndercut`, `ToeOvertopped`, `RampNotOnWall` | `GeometricallyInfeasible` / `UnsupportedByMethod` | No surface meets the spec (`ToeProblems` / `RampProblems` name offending segments) |
| `NotImplemented` | `UnsupportedByMethod` | Varying slope along one segment, non-cut ramp, or unsupported ramp turn |
| `SlopeViolation`, `CatchLineAccuracyNotReached` | `NotCertified` | Could not certify within `Tolerance` or `RequiredCatchLineAccuracy`; widen `Tolerance` or enable `LocalFrame` at UTM |
| `Cancelled` | `Cancelled` | `CancelF` returned `true`; no result |
| `CompositeFailed`, `Failed` | `Internal` | Internal failure (`CompositeFailed` still keeps `SlopeSurface` and `CatchLines`), also a surface or a terrain with the slope in it that has a bowtie vertex away from the toes (`LocalFrame` can avoid it at large coordinates) |

---

## Cut/Fill Cell Volumes, Terrain Tools & LiDAR Ground Filtering

| Task | Classes | Notes |
|---|---|---|
| Cut/fill volumes per regular XY lattice cell | `gs.TerrainCellVolumes`, `gs.TerrainVolumeDifference` | Exact up to rounding; cell sums match whole-footprint `TerrainVolumeDifference`; reports outside-lattice remainder; deterministic |
| Y-up or X-up terrain, dug pits with vertical walls | `gs.TerrainVolumeDifference.UpAxis` (`gs.TerrainUpAxis`) | Heights along Y or X without a swizzled copy (exact permutation; equals the swizzled input bit for bit). A vertical wall (zero area in the overlay) is skipped exactly and its neighbours do not overlap, so a pit with straight sides is a valid height field; an overhang is counted in `BeforeOverlaps` / `AfterOverlaps` and `Compute` fails. Not for the cell lattice |
| 3D blocks: cut/fill per cell and elevation band | `gs.TerrainCellVolumes.BandBoundaries`, `BlockCutVolume`, `BlockFillVolume` | See [3D blocks](#3d-blocks-elevation-bands); exact up to rounding; bands add up to the 2D cell volumes; CLI `cell_volumes --bands` |
| Terrain dual contouring & safety lines | `gs.TerrainDualContouring`, `gs.TerrainSafetyLines` | Deterministic overlap removal; bounded safety-line certification (`MaxCertifySteps`, `MaxSourcePoints`, `MaxRefinedTriangles`); what `Success` means per mode: see [Safety lines: what Success means](#safety-lines-what-success-means) |
| LiDAR ground classification | `gs.ClothSimulationFilter` | Separates ground vs. non-ground points from 3D point clouds (Zhang et al. 2016) |

- **Example:** [TerrainToolsExample.cs](../examples/TerrainToolsExample.cs) (`CellCutFillVolumes`, `CellBlockVolumes`)

### 3D blocks (elevation bands)

Set `BandBoundaries` on a `TerrainCellVolumes` before `Compute()` to split every cell column by elevation: boundaries `b0 < b1 < ... < bm` give the bands `[b_k, b_k+1]`; in absolute z, not relative to any local origin; the ends may be `double.NegativeInfinity` / `double.PositiveInfinity` (`{ -inf, +inf }` is one band over all heights).

- **Result:** `BlockCutVolume` / `BlockFillVolume`, index `band * NX * NY + i + NX * j` for the cell `(i, j)`; `BandCount` bands. A block holds the volume of the part of the column between the surfaces whose z lies in the band: cut where `After` is below `Before`, fill where it is above. Heights outside `[b0, bm]` are not counted; with infinite ends the bands add up to `CutVolume` / `FillVolume` of the cell (relative 1e-12 in the tests).
- **Exactness:** the overlay polygons are additionally split at the lines where either surface crosses a band boundary, so the clamped thickness is linear on every part and is integrated exactly like the 2D case. Without `BandBoundaries` nothing changes (the 2D outputs are bit for bit the same, with or without bands).
- **Failure:** `Compute()` returns `false` for fewer than two boundaries, a NaN, boundaries that are not strictly increasing, or more than `MaxCells` (2^20) blocks (bands times cells).
- **Limits:** a thickness below 1e-10 times the larger of 1 and the largest bounds extent counts as zero (as in 2D; for an extent below 1 the tolerance is 1e-10, not scaled with the extent); volumes only (no per-block areas); the cost grows with the bands that a polygon touches, not with the number of bands.
- **CLI:** `g3cli cell_volumes before after --cell-size 10 --bands -inf,100,110,inf --blocks_output blocks.csv` ([2D & Terrain](../../tools/g3cli/docs/2d-and-terrain.md#cell_volumes--tpms)).
- **Example:** `TerrainToolsExample.CellBlockVolumes()`.

### Safety lines: what Success means

`TerrainSafetyLines.Status == Success` means that the lines were drawn; what they guarantee depends on the mode (#1833):

- **Horizontal:** the line's vertices lie on `SafetyDistance`, and the line is at most `Tolerance` inside it (chords of arcs; up to the rounding of the coordinates; proven for any set of sources, points, crest polylines or several crests, #2037). It is not bounded outside: across the inner side of a crest corner the chords lie farther out, on the safe side (eg 0.09 at the default `Tolerance` of 0.01 on a right-angled corner at 8 m; it grows with the edge length near the sources).

  When a terrain edge near the sources cannot be split, another edge of the same triangle is tried first. If an edge still remains longer than the chord bound, its incident triangles are cut along the contour and the outside part is checked against the promised distance (`SafetyDistance - Tolerance`, or the chord bound when `Tolerance` is infinite); if a chord or that safe part comes closer (up to coordinate-relative rounding), `Compute()` returns `false` with `Status == NotCertified`, `DistanceGuaranteed == false`, and `Error` naming the cause, keeping `Lines` for inspection.
- **Guaranteed:** the lines lie on the safe side (`MinLineDistance >= SafetyDistance`, the straight 3D distance, exact; a run with a line inside it, or where an unsplit edge leaves part of a triangle outside the contour closer than `SafetyDistance` up to coordinate-relative rounding, is `NotCertified`, also with `RequireCertified` false, and keeps the lines for inspection).

  That they lie at most `ExcessTolerance` beyond it holds only if `Certified` is true: with `RequireCertified` false (the default) an uncertified result is still `Success`, with `MaxExcess` possibly infinite. Check `Certified`, or set `RequireCertified` to get `NotCertified` instead. The certificate doubles `SteinerPoints` until it holds (up to `MaxSteinerPoints`); its time grows quickly on large steep terrain.

  To bound it, set `MaxCertifyRelaxations` (no budget by default; about 6e-8 s per relaxation): a pass, the first one included, is not made when the work of the passes so far plus the most it can do would exceed it, and the result stays uncertified (`CertifyBudgetExhausted`; `NotCertified` with `RequireCertified`, the budget named in `Error`): at the points reached, or, if even the first pass would exceed it, with no excess bound at all (`MaxExcess` +infinity, `UsedSteinerPoints` 0; #2068).

  A pass at S points can make up to 9 T (1 + S)^2 relaxations for the T triangles of the certificate within its reach of the sources; to certify within a budget, raise it to at least what the passes up to the points needed can make.

  The certificate runs its shortest paths on a well-shaped triangulation of the terrain's own triangles near the sources (the same surface: the bound is the same distance), not on the refined terrain, whose triangles are slivers on steep terrain (#2068; where whole terrain triangles would give more triangles than the refined terrain, eg a few very large ones or long thin ones, it runs on the refined terrain).

  Where it ends uncertified on that triangulation and the budget did not stop it, the certificate runs again on the refined terrain, under the same budget (the work of both counts): at a tight `ExcessTolerance` the refined terrain, finer near the sources, can certify where the coarser triangulation does not.

  Its result is reported if it is certified or better (fewer uncertified segments, or as many and a lower `MaxExcess`); otherwise, and if the budget does not allow its first pass, the first result stays (`CertifyBudgetExhausted` when the budget stopped the second run).

  The 40 m ramps of slope 30 and 100 at 5 m (`benchmarks/TerrainSafetySlope`) are certified in 1.8 s (3 points, 7.6e6 relaxations) and 11.7 s (6 points, 1.0e8), against 12.8 s and 143 s on the refined terrain. The terrain is refined near the sources longest edge first, which keeps the triangles few and well shaped.
- **Failures:** `Error` names the cause of a failed `Compute()` (null after a success). A null terrain or a source vertex id that is not a vertex of the terrain is `InvalidInput`; a `SteinerPoints` whose certificate graph would exceed `MaxCertifySteps` nodes is `TooLarge` (#1786).
- **Units:** `Tolerance` (0.01) and `ExcessTolerance` (0.2) are absolute lengths in the terrain's units (1 cm and 20 cm for metres), not relative to `SafetyDistance`: set them for other units or scales. Or opt in with `TolerancesRelativeToSafetyDistance = true`: then they are `SafetyDistance / 500` and `SafetyDistance / 25` (the defaults at a `SafetyDistance` of 5), the two fields are not read, and the lines scale with the input (bit for bit at power-of-two scales). `UsedTolerance` and `UsedExcessTolerance` give the values of the last run.
- **AlongSurface:** no distance guarantee. The heat method overestimates the distance, so the line can lie inside `SafetyDistance` (on a rough 1 m grid at 12 m: up to 0.61 m at 74 of 210 points).

  `MeasureAlongSurface = true` measures it: `MinLineGeodesic` (the smallest distance of a line point, by `PolyhedralGeodesicDistance` on the band, refined and not remeshed, with the source points inserted) and `LinePointsBelowSafetyDistance`, valid only when `AlongSurfaceMeasured` is true (false if the measurement failed).

  A measurement, not a certificate (0.2 s of a 1.5 s run on an 81 x 81 grid); for a certified safe side use Guaranteed.
- **`DistanceGuaranteed`** says it in one flag after a successful `Compute()`: `true` for Horizontal (which refuses with `NotCertified` if unsplit edges prevent keeping the distance), for Guaranteed only if `Certified`, and always `false` for AlongSurface (a `MeasureAlongSurface` measurement is not a certificate, so it does not set it); `false` after a `Compute()` that returned false. With no lines (sources off the terrain, a distance beyond it) it is `true` in Horizontal and, as `Certified`, in Guaranteed: there is nothing that could be wrong.

### Data gaps in a point cloud (`TerrainDualContouring`)

- **Reported (#2974):** `GapCells`, `GapArea` (XY units squared) and `Gaps` (world XY boxes of the 4-connected components, largest first): finest cells without a sample that the outside of the grid cannot reach through other such cells, i.e. interior holes. No triangle covers them. Cells at the outer edge of the cloud are not gaps.
- **Bridged or not (the rule):** a sample needs 4 input points within `PointRadius` (default 1.5 mean spacings), else within 2 or 4 times that, with their weighted centroid within half the radius. So a void narrower than about 8 mean spacings is filled by the plane fit (extrapolation from the rim, not data); in a wider one the fit reaches only about 3 spacings in from the rim and the middle is a reported gap.
- **Measured** (jittered cloud, 1 and 2 m spacing): square voids up to 8 and 16 m were bridged, voids of 10 and 20 m left gaps of 10 and 66 cells. A larger `PointRadius` bridges more and smooths the surface.
- **Not a gap:** triangles skipped as facing down (`SkippedTriangles`); folded steep cells keep their area (their vertex moves to the mean of its samples, `SmoothedLeaves`).

### Refusals of the ground filter and the terrain offset

- **`ClothSimulationFilter.Compute()`** returns `false` for no points, no finite point, a cloth larger than `MaxCells`, a cancel, or an invalid option: `ClothResolution` not finite and positive, `TimeStep` zero or not finite (it is used squared, so a negative step is the positive one), `ClassThreshold` not finite and non-negative, `SlopeStep` or `SlopeStepDown` NaN.

  A `false` leaves no output of an earlier run (`IsGround` and `ClothHeight` null, `ClothOrigin` zero, `Iterations` 0). `Error` says why (it names the invalid option); a null `Points` or `CancelF` is refused there too.
- **Small time steps of the ground filter.** The cloth falls slower with a smaller `TimeStep`: below about 0.02 it needs more `MaxIterations`. When it reaches no point, `Compute()` returns `false` and `Error` names both options.
- **Units of the ground filter.** The defaults of `ClothResolution` (1), `ClassThreshold` (0.5), `SlopeStep` (1.5) and `SlopeStepDown` (20) are absolute lengths in the units of the points, chosen for metres and an airborne cloud of about one point per square metre. For another unit or point spacing, scale all four with the cloud (for millimetres, multiply them by 1000).

  Or opt in with `LengthsInPointSpacings = true`: then the four are multiples of the point spacing estimated from the cloud (`PointSpacing`, as `PointCloudNormals.Spacing`: median 6th-neighbor distance / sqrt(6/pi)), so the defaults give a cloth at the spacing of the points and the classification scales with the cloud. A cloud of fewer than 7 different finite points is then refused.
- **`TerrainOffset.Compute()`** also returns `false` for a null terrain and for a `|Distance|` below 2^-40 of the largest terrain coordinate (rounded down to a power of two): below it the stepping cannot advance (#1786). A small `Distance` under a high relief, eg 1e-5 under 3000 m, is computed. `TerrainOffset.Error` says why `Compute()` returned `false`.

---

## Basins, Spill Levels & Lake Volumes (`TerrainBasins`)

A plane at a level also cuts the depressions that a rim keeps apart from the water. `gs.TerrainBasins` builds the tree of connected depressions of a terrain `DMesh3` (a TIN; `UpAxis` like `TerrainVolumeDifference`): a leaf is a local minimum, an inner node is the saddle where two lakes meet, and every lake that reaches the boundary gets its own outlet leaf (`IsOutside`) at the height of the boundary vertex where it drains, so valleys that drain separately stay separate. A node above an outlet is open (`IsOpen`): terrain, not a body of water. `NodeAtLevel` takes O(log depth).

| Task | Call | Notes |
|---|---|---|
| Build the tree | `Compute()`, then `Nodes`, `Roots`, `LeafCount` | `Status` is `Ok`, `InvalidInput`, `NonFiniteCoordinate` or `Cancelled`; `Message` says why |
| Which lake holds a vertex at a level | `NodeAtLevel(vertex, level)` | The lake of the sublevel set `z < level`; -1 if the vertex is not below the level |
| Water in a lake | `VolumeBelow(node, level)`, `AreaBelow(node, level)`, `Capacity(node)` | Connected region only; above the spill level the merged lake of the parent |
| Fill to a volume | `TryLevelForVolume(node, volume, out level, tolerance)` | Bisection; false when the volume is outside the node's range |
| Spill | `TerrainBasinNode.SpillLevel`, `SpillVertex`, `IsOpen` | Spill and merge levels are heights of input vertices |

- **Grid mesh vs simplified TIN:** Compute hollows and water flow on the full grid mesh (`HeightGrid.BuildMesh`), not on a simplified `TerrainGridTin`. `TerrainGridTin`'s default vertical tolerance of `0.1 m` alters or creates shallow hollows on flat and gently sloping ground, and rebuilding a global TIN after a local edit can shift untouched hollows elsewhere on the terrain.
- **Exact part:** connectivity, spill levels and merge order use only comparisons of input heights, so they are bit-identical under translation, rotation of the plane and scaling by a power of two; ties between equal heights are broken by vertex id.
- **Volumes and areas:** closed-form sums over clipped triangles in double precision, in an order that does not depend on triangle ids or insertion order, so a repeated run is bit-identical. The error is measured in the tests against exact rationals, not certified.
- **Not covered:** a time-varying inflow over the tree (the tree gives the numbers), and tiles whose edge cuts a basin (the basin is open there; the true level depends on the neighbour tile).
- **More:** design and the pre-registered check in [TERRAIN_BASINS.md](../internal/design/TERRAIN_BASINS.md); benchmark `benchmarks/TerrainBasinsBench`.
- **Example:** [TerrainBasinsExample.cs](../examples/TerrainBasinsExample.cs) (`TwoPits`)

---

## Contour Lines and Height Profiles (`TerrainContours`, `TerrainProfile`)

Experimental additive APIs for extracting unsmoothed elevation contours and exact piecewise-linear height profiles on a terrain TIN (`DMesh3` height field along `UpAxis`).

- **Namespace & classes:** `gs.TerrainContours`, `gs.TerrainContourLine`, `gs.TerrainContoursStatus`; `gs.TerrainProfile`, `gs.TerrainProfileSample`, `gs.TerrainProfileGap`, `gs.TerrainProfileStatus`.
- **Example:** [TerrainContoursAndProfileExample.cs](../examples/TerrainContoursAndProfileExample.cs)
- **CLI:** `g3cli contours`, `g3cli profile` ([2D & Terrain](../../tools/g3cli/docs/2d-and-terrain.md#contours--profile)).

### Contours (`TerrainContours`)

- **Topology rule:** A vertex with `height >= level` counts as above; only this comparison decides the topology, so lines are bit-identical under power-of-two scaling and independent of triangle or vertex order.
- **Degenerate features:** A contour line is the boundary between `< level` and `>= level`. Flat triangles at the level count as above: a plateau produces a rim line next to lower ground, while a flat pit bottom at the level produces no line. A peak or 1D ridge crest touching the level from below produces no line; a saddle vertex at the level may be shared by lines that touch without crossing.
- **Orientation & endpoints:** Open lines start and end on the mesh or hole boundary; closed lines repeat no point and connect last to first. Every line runs with higher ground on its left, with no junctions on a manifold height field and no zero-length segments. Edge crossings are interpolated from the lower to the higher endpoint, with height set to the exact level.
- **Levels & limits:** Automatic levels use `Base + k * Interval` for integer `k` (never accumulated); for intervals reciprocal to `odd * 2^e` (`0.1`, `0.05`, `0.02`, `0.25`), `k * Interval` is computed by exact division so decimal terraces match their level, while for other decimal intervals (such as `0.3`) explicit `Levels` avoid binary rounding placing a terrace below its level.

  Non-positive or non-finite intervals, non-finite vertices, non-height-fields (overlapping plan triangles), or requests exceeding `MaxLevels` (default `10,000`) fail cleanly via `Status` and `Message`. Smoothing and labels are out of scope (smoothed lines of neighbouring levels can cross).

### Height Profiles (`TerrainProfile`)

- **Exact crossings:** Samples every path vertex inside or on the terrain and every crossing of the path with a non-vertical triangle edge in plan view, decided by exact `ExactPredicates.Orient2d` with exact rational parameter ordering on ties. `Station` is the cumulative plan length along `Path`.
- **Vertical walls, gaps & reuse:** A vertical wall emits two samples at the same `Station` (arrival height, then departure height); a path running directly along the foot of a wall takes, per piece, the side with the higher midpoint (if both midpoints are equal, the side depends on path direction). Portions of `Path` outside the terrain or over holes are reported in `Gaps` (`StartStation`, `EndStation`) and never guessed. Reusing one `TerrainProfile` instance for further paths on the same unchanged terrain and `UpAxis` reuses the validated spatial index.

```csharp
using g3;
using gs;

var contours = new TerrainContours(tin) { Interval = 2.0, Base = 0.0, UpAxis = TerrainUpAxis.Z };
if (contours.Compute())
    foreach (TerrainContourLine line in contours.Lines) { /* line.Level, line.Points, line.Closed */ }

var profile = new TerrainProfile(tin) { Path = new[] { new Vector2d(0, 8), new Vector2d(16, 8) } };
if (profile.Compute()) { /* profile.Samples (Station, Point), profile.Gaps (StartStation, EndStation) */ }
```

### Multi-Mesh Vertical-Curtain Sections (`PathSection`)

Experimental additive API that cuts one or more triangle meshes (terrain TINs, closed solids, and open sheets) with the vertical curtain defined by a 2D polyline `Path` along `UpAxis`.

- **Namespace & classes:** `gs.PathSection`, `gs.MeshPathSectionResult`, `gs.PathSectionSegment`, `gs.PathSectionGap`, `gs.PathSectionSegmentKind`, `gs.PathSectionStatus`, `gs.MeshPathSectionStatus`.
- **Example:** [PathSectionExample.cs](../examples/PathSectionExample.cs)
- **Exact curtain rules:** Every side test uses exact `ExactPredicates.Orient2d` and exact rational clipping per curtain panel `Path[k] -> Path[k + 1]`. Nothing is omitted silently: transverse crossings emit `Crossing` or `VerticalCrossing` (for vertical walls), single-vertex touches emit `VertexInCurtain`, in-curtain edges emit `EdgeInCurtain` per incident triangle, coplanar vertical triangles emit the 3, 4, or 5 clipped boundary segments as `TriangleInCurtain` (or 1 segment when collinear), and panel-boundary single-point contacts emit `PointTouch`.
- **Shared points:** within one mesh, records that meet in one point (the same station and height, exactly) carry the same two numbers, bit for bit, also across a bend of the path. The outline of a closed body can be chained by comparing numbers for equality.
- **Ordering, gaps & statuses:** Within each mesh, `Segments` are sorted in canonical path order (`PathSegmentIndex`, exact `t0`, `t1`, `h0`, `h1`, `Kind`, `TriangleId`), preserving source `TriangleId` and exact `2^k` scaling invariance. `Gaps` reports maximal uncovered station intervals; isolated point or vertical contacts split gaps rather than hiding inside them. Per-mesh validation reports `Ok`, `NoIntersection`, `EmptyOrNullMesh`, or `NonFiniteCoordinate` in `Results[i]` without dropping sibling meshes. Reusing one `PathSection` instance caches each unchanged mesh's `DMeshAABBTree3`.

```csharp
var section = new PathSection(new[] { terrain, solid, sheet }, path) { UpAxis = TerrainUpAxis.Z };
section.Compute(); // Status, TotalLength, Results[i] (Status, Segments, Gaps)
```

## Height Statistics in Plan Polygons (`TerrainPolygonStatistics`)

Experimental additive API. For one height field, or two (second minus first), and a list of plan polygons with holes it reports per polygon the areas, the lowest, highest and mean height and the integral with its positive and negative part.

```csharp
using g3;
using gs;

var statistics = new TerrainPolygonStatistics(tin, polygons) { Datum = 100 };    // or (before, after, polygons)
statistics.Compute();
foreach (PolygonHeightStatistics p in statistics.Results) { /* p.Status, p.CoveredArea, p.Mean, p.PositivePart, p.NegativePart */ }
```

- **Example:** [TerrainPolygonStatisticsExample.cs](../examples/TerrainPolygonStatisticsExample.cs)
- **Accuracy:** every number is within the reported bound (`AreaErrorBound`, `ValueErrorBound`, `IntegralErrorBound`) of the exact value for the given doubles; a number that cannot be bounded is NaN. Which triangles and parts count is decided exactly, without a tolerance.
- **Rings:** closed implicitly, any orientation. A closing point equal to the first and a point repeated directly after itself are dropped. Holes lie inside the outer ring and may touch it or each other at points, not along an edge. Add them with `AddHole(hole, false, false)`.
- **Per polygon status:** a ring that crosses or touches itself, a hole outside, crossing or inside another hole, no area, fewer than 3 points or a coordinate that is not finite gives that polygon its own status with the ring in `Message`; the other polygons are computed. Polygons are independent: overlapping ones each get their full numbers.
- **Coverage:** covered means covered by all given surfaces; with two, `FirstOnlyArea`, `SecondOnlyArea` and `NeitherArea` name the rest. A polygon without covered area is `NoCoverage` with NaN heights and integrals. `UncoveredArea` is exactly 0 where the polygon is covered.
- **Heights and integrals:** with one surface `Minimum`, `Maximum` and `Mean` are heights and the integrals are of height - `Datum`; with two all six are of the difference and `Datum` must be 0. A triangle that only touches the polygon along a line or at a point adds nothing, also at a wall.
- **Refused calls:** a surface that overlaps itself in plan (`NotHeightField`), one outside the terrain input range (`OutOfRange`), a null or empty input (`InvalidInput`) and a cancelled call give no results. Vertical triangles have no plan area and are allowed.
- **Determinism:** bit-identical for any triangle and vertex order, serial or parallel, and (scaled) under 2^k scaling inside the input range. `UpAxis` as for the other terrain operations; polygon coordinates are then z, x (Y up) or y, z (X up).

## Point Cloud Processing

Read and write point sets via `StandardMeshReader` / `StandardMeshWriter` using `.xyz` (`x y z` or `x y z nx ny nz`) or face-less `.ply` (loads as a vertex-only `DMesh3`). For classified airborne/mobile scans with GPS time, RGB, NIR, returns, and WKT CRS, use `LasReader`, `LasWriter`, and the optional `ILazDecompressor` hook ([File Formats](file-formats.md), [LasWriterExample.cs](../examples/LasWriterExample.cs)).

- **Example:** [PointCloudExample.cs](../examples/PointCloudExample.cs)
- **Further reading:** [POINT_CLOUD_RECONSTRUCTION.md](../internal/design/POINT_CLOUD_RECONSTRUCTION.md)

### 1. Alpha Wrapping Point Clouds (`MeshAlphaWrap`)

`new MeshAlphaWrap(points)` (or a vertex-only `DMesh3`) produces a closed, oriented, 2-manifold, self-intersection-free shell enclosing every point. It is not a detail reconstruction: noise below `Alpha` is smoothed over and gaps narrower than an `Alpha` ball are bridged.

- **Rule of thumb:** Choose `Alpha >= 2.5 * samplingSpacing` and `>= 4 * noiseSigma` to track the surface cleanly without spawning interior layers or cavities.

### 2. Outward Normal Estimation (`PointCloudNormals`)

- **Experimental:** needs `#pragma warning disable G3EXP001` (see the README).
- **Namespace & class:** `gs.PointCloudNormals`
- **How it works** (an implementation note, not a guarantee: the method may change): Computes unoriented axes via 16-nearest-neighbor PCA, then resolves outward sign using two probe points at `1.5 * (Alpha + Offset)` against an alpha wrap of the cloud (`Alpha` auto-selected from spacing/noise and widened by 1.6×, up to 3 times, if a hole leaks inside). The contract is the diagnostics and statuses below.
- **Diagnostics:** Reports `Confident[i]`, `ConfidentFraction`, `Spacing`, `NoiseSigma`, `DegenerateCount`, and `Status` (`AlphaBelowCondition`, `AmbiguousOrientation` for open sheets/thin walls, `DegenerateInput`, `WrapFailed`). Exact duplicate points are merged.
- **Uneven density:** A cloud whose sparsely sampled parts are not confident is `AmbiguousOrientation` even if they are few points: the confident points must also stand for 75 % of the area, estimated from the local point distances.
- **Very few points on one side of a wall:** A thick wall like this is often refused (`AmbiguousOrientation`), but not always, and a wall thinner than the point spacing of its sparse side is not detected: it can be a `Success` with the densely sampled side inverted. Sample both sides of thin parts about equally densely. An object inside a closed, sparsely sampled room or with a sparse halo around it can be refused for this reason too.
- **Scanner positions (optional):** Set `ScannerPositions` (one per point: where the sensor stood when it measured the point) if the scanner reports them. Each normal is then turned towards its sensor instead of being decided by probes, so walls thinner than the probe distance are oriented too. `PointCloudSurface.ScannerPositions` passes them on.
- **Positions that contradict the points:** If the line of sight from a point to its sensor passes through other points for more than `MaxBlockedFraction` of the points (`BlockedCount`), `Status` is `ScannerContradicts`: wrong poses or a swapped order. A wrong position that looks past every point is not detected, eg one behind a single-sided open sheet.
- **Positions inside the solid:** Positions that were never set, or are in another unit than the points, can lie inside the solid, where no line of sight is blocked. They are refused where the probes against the alpha wrap clearly say the opposite. For a cavity scanned from inside, set `CheckScannerAgainstProbes = false` on `PointCloudNormals`; `PointCloudSurface` needs outward normals and keeps the check.
- **Thin walls:** Trust a `Success` for walls of at least 2.5 `Spacing` (median 6th-neighbor distance / sqrt(6/pi)) if both sides are sampled about equally densely; with ten times fewer points on one side even a thick wall can come out inside-out. Thinner walls, down to about one `Spacing`, can end as `Success` with about half of their signs wrong, and a solid built from them comes out filled.

  `SecondSheetSuspected` (below) finds them only on almost noise-free points: on generated walls always with noise up to 0.14 `Spacing` per coordinate, never from 0.18. An unset mark proves nothing. Scan thin parts densely enough. Many thin walls above the limit are refused (`AmbiguousOrientation`).
- **Warning on a doubtful `Success`:** `SecondSheetSuspected` is true if part of the points forms a second surface inside or close beside the first. It changes neither status nor normals. On generated clouds it marked 67 of 80 wrong results of hollow bodies with one sparse side and all 83 with equally sampled walls of about one `Spacing` or less.

  Some wrong results stay unmarked, among them thinner walls with one sparse side. It is not set with `ScannerPositions`. It marked 26 of 802 results with at most 2 % wrong signs (3.2 %; 2 of the 678 with none). Real clouds: 18 successes, none marked. A noisy surface can be marked too.

### 3. Detailed Surface Reconstruction (`PointCloudSurface`)

- **Experimental:** needs `#pragma warning disable G3EXP001` (see the README).
- **Namespace & class:** `gs.PointCloudSurface`
- **How it works:** Estimates outward normals with `PointCloudNormals`, extracts the `0.5` iso-surface of the density-weighted fast winding number via `MarchingCubes` (`CubeSize` default `spacing / 2.5`) near the points, and seamlessly switches to the alpha wrap's signed distance across holes/gaps (`HoleFactor = 1.5` spacings) so holes close watertight. `WrapAreaFraction` reports the part of the result area away from the points (whether the wrap was used or bypassed).
- **Scanner wrap bypass:** When `ScannerPositions` is set, `PointCloudNormals` skips escalating `Alpha`, so the wrap can enter a gap instead of enclosing the solid. If sampled points just inside the winding surface fall outside the wrap, the winding number is used throughout; if over `5%` of that surface's area has triangle centroids farther than `3.7 * Spacing` from the nearest point, it is rebuilt with the wrap. Read-only `WrapBypassed` reports whether the final result bypassed the wrap.
  - **Limits of the bypass:** A hollow or open thin-walled part can still come out solid with several times its volume (especially where scans miss inner surfaces); `WrapAreaFraction` does not show this, and a large unseen face can trigger the fallback and still give the hollow skin.
- **Surfaces away from the points:** The field is only followed from the cells around the points. A surface that no point is near is usually not built, whatever its size or `MinComponentAreaFraction`, and is not counted in `ComponentsRemoved`; a cloud that would be `NotClean` only because of it is a `Success`.
- **Filtering & limits:** Removes small noise bubbles below `MinComponentAreaFraction` (`ComponentsRemoved`, `RemovedAreaFraction`). Returns `Success` for a single closed manifold component covering the points (`DataDropped` if `> MaxUncoveredFraction = 1%` of points sit farther than `CoverFactor = 4` spacings away). Memory: 8 bytes per grid node, about 162 MB for a cubic grid at the default `MaxGridNodes = 20_000_000`, and up to 1.5 times that for a flat one.
