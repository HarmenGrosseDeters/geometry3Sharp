# geometry3Sharp.Godot

Optional Godot 4 C# interop package for [geometry3Sharp](https://github.com/HarmenGrosseDeters/geometry3Sharp), built against `GodotSharp` 4.8.0 (MIT) on `net10.0` with `<IsAotCompatible>true</IsAotCompatible>`. All types live in `namespace g3` so extension methods activate directly under `using g3;`.

## Features

- **Math conversions (`GodotMathInterop`):** bidirectional helpers between `g3` (`Vector2f/d`, `Vector3f/d`, `Vector4f/d`, `Quaternionf/d`, `Matrix3f/d`, `Frame3f/d`, `AxisAlignedBox2f/2d/3f/3d`, `Plane3f/d`, `Colorf/b`) and `Godot` (`Vector2`, `Vector3`, `Vector4`, `Quaternion`, `Basis`, `Transform3D`, `Rect2`, `Aabb`, `Plane`, `Color`), including `OriginOffset` overloads for UTM and large coordinates.
- **Mesh conversion (`GodotMeshData`):** pure managed, headless-testable export from `DMesh3` and `DPolyMesh` and bulk import back to `DMesh3` backed by `DMesh3Buffers` (preserving normals, UVs, colors, multi-surface face groups sorted deterministically by `FaceGroupId`, sparse post-deletion IDs, and optional deterministic vertex welding).
- **Collision helpers (`GodotCollisionData`):** pure managed extraction of convex hull point arrays from `ConvexHull3` and `MeshConvexDecomposition` / convex `DMesh3` pieces, plus `DMesh3Buffers`-backed flat triangle-soup arrays for `ConcavePolygonShape3D`.
- **2D polygon and path helpers (`GodotPolygon2dInterop`):** bidirectional conversions for `Polygon2d`, `GeneralPolygon2d` (`GodotPolygonWithHoles`), `PolyLine2d`, `AxisAlignedBox2f/2d`, `Visibility2dResult`, and `NavPathResult` with optional `flipY` and `originOffset`.
- **Runtime resource glue (`GodotResourceExtensions`):** thin extensions turning `GodotMeshData` / `DMesh3` into `ArrayMesh` (and back), updating an existing `ArrayMesh` in place (`UpdateArrayMesh`), and building `ConvexPolygonShape3D[]` / `ConcavePolygonShape3D`.
- **Tiled terrain export (`GodotTerrainTileInterop`, `[Experimental("G3EXP006")]`):** `ToGodotMeshData` exports `TerrainTilePyramid` tiles with bit-identical cross-edge vertex normals, CW winding, and double-precision `OriginOffset` subtraction. After an incremental `TerrainTilePyramid.UpdateRegion`, re-export every tile returned by `TerrainTileNormals.GetTilesToRefresh(pyramid, updateResult)` (both rebuilt lists plus the 8 same-level neighbours of each rebuilt surface tile) so shared seam and corner normals stay free of shading seams.

## Coordinate, Winding & Precision Conventions

- **Triangle winding:** `DMesh3` uses counter-clockwise (CCW) front faces; Godot `ArrayMesh` and `ConcavePolygonShape3D` use clockwise (CW) front faces. `GodotMeshExportOptions.FlipWinding`, `GodotMeshImportOptions.FlipWinding`, and `GodotCollisionData.ToConcaveTriangleSoup` default to `true`, swapping `(a, b, c)` to `(a, c, b)` without negating outward vertex normals.
- **Bases and transforms:** `Basis(Column0, Column1, Column2)` multiplies column vectors identically to `g3.Matrix3f` / `Matrix3d`. `Transform3D` maps `Frame3f` / `Frame3d` directly (`Origin` and orthonormal rotation axes).
- **Planes:** both `Godot.Plane` and `g3.Plane3f/d` use `Normal · p = D` (`DistanceTo(p) = Normal · p - D`). The `Plane3d.ToGodot(Vector3d originOffset)` overload subtracts `Normal · originOffset` in `double` before narrowing to `float`.
- **Large coordinates (UTM):** pass `OriginOffset` so translation happens in `double` before narrowing to Godot's single-precision `float` buffers.
- **2D Y-down (`flipY`):** `flipY = true` negates `Y` after subtracting `originOffset.y` without reversing vertex order. Outer rings remain visually CCW in Godot's Y-down canvas (numeric shoelace sign flips, matching Godot's `Geometry2D.IsPolygonClockwise`), and holes keep opposite orientation. Passing `flipY = true` on import restores the exact original order and winding.
- **`ArrayMesh` import (`ToGodotMeshData`):** reads `Vertex`, `Normal`, `Tangent`, `TexUV`, `Color`, and `Index` arrays; `TexUV2`, bones/weights, custom channels, and surface `Material`s are dropped. Each surface's zero-based surface index (`0, 1, 2, ...`) becomes `GodotSurfaceData.FaceGroupId`, so non-contiguous `DMesh3` face group IDs (such as `7, 42, 100`) come back as `0, 1, 2` after an `ArrayMesh` round-trip.
- **Convex decomposition status:** `GodotCollisionData.FromConvexDecomposition` requires `ConvexDecompositionStatus.Success` by default and throws `InvalidOperationException` on `BudgetExceeded` (which can include overlapping hulls, missed vertex caps, or excess concavity). Pass `allowBestEffort: true` to explicitly opt into best-effort `BudgetExceeded` hulls. A `Success` with `UsedOverlapFallback` is accepted as it is, and its hulls can overlap; set `AllowOverlapFallback = false` where they must not.
- **Z-up data (`ZUpMesh` / `zUpMesh`, default `false`):** turn it on when your data has z as up (common for STL, CAD and terrain data); leave it off for y-up data (common for glTF and OBJ). It is not remembered: set it on every call, for the render mesh (`GodotMeshExportOptions`), each collider (`GodotCollisionData`, `ToConcavePolygonShape`, pass `zUpMesh: true` by name) and the import (`GodotMeshImportOptions`), or mesh and collider differ by 90°. The rotation is `(x, y, z) -> (x, z, -y)`, nothing is mirrored (#4778).
- **Not converted by the option:** `Frame3d`, `Transform3D`, boxes, planes, quaternions, matrices and the plain `ToGodot` / `ToG3d` vector helpers. For points and directions use `ToGodotFromZUp` / `ToG3dZUp`. `OriginOffset` is given in your z-up axes, so a node that restores it sits at `originOffset.ToGodotFromZUp()`.

## Quick Example

```csharp
using g3;
using Godot;

var offset = new Vector3d(500_000, 0, 5_600_000);
GodotMeshData data = mesh.ToGodotMeshData(new GodotMeshExportOptions { OriginOffset = offset });
ArrayMesh godotMesh = data.ToArrayMesh();

DMesh3 roundTrip = data.ToDMesh3(new GodotMeshImportOptions { OriginOffset = offset, WeldVertices = true, WeldTolerance = 0.0 });
Vector3[] soup = GodotCollisionData.ToConcaveTriangleSoup(mesh, flipWinding: true, originOffset: offset);
```

## Example: Cut a Hole with `SolidBooleanPipeline`

Cut a through-hole out of a block with `SolidBooleanPipeline`, inspect both `Compute()` / `Status` and `Report.ResultKind`, update an existing `ArrayMesh` in place without allocating a new resource, and keep the previous mesh untouched when the pipeline refuses an invalid input:

```csharp
using g3;
using Godot;
using gs;

// 1. Build a solid wall block (2 x 2 x 2) and a closed through-hole cutter cylinder.
DMesh3 block = new TrivialBox3Generator
{
    Box = new Box3d(Vector3d.Zero, new Vector3d(1.0, 1.0, 1.0))
}.Generate().MakeDMesh();

DMesh3 cutter = new CappedCylinderGenerator
{
    BaseRadius = 0.4f,
    TopRadius = 0.4f,
    Height = 3.0f,
    Slices = 32,
    NoSharedVertices = false // closed, welded cylinder
}.Generate().MakeDMesh();
MeshTransforms.Translate(cutter, new Vector3d(0.0, -1.5, 0.0));

// Reuse one ArrayMesh on the MeshInstance3D across repeated cuts.
if (meshInstance.Mesh is not ArrayMesh targetMesh)
{
    targetMesh = block.ToArrayMesh();
    meshInstance.Mesh = targetMesh;
}

bool TryCutAndDisplay(DMesh3 solid, DMesh3 tool, ArrayMesh target, CollisionShape3D? collider = null)
{
    var pipeline = new SolidBooleanPipeline(solid, tool, ExactMeshBoolean.Operations.Difference);

    // Always check Compute() first. On refusal (for example OpenInput, InsideOutInput,
    // InconsistentOrientation, InvalidInput, BooleanFailed, or VerificationFailed),
    // pipeline.Result is null and Report.ResultKind is SolidBooleanResultKind.None:
    // keep the previous ArrayMesh unchanged instead of replacing it with empty or broken geometry.
    if (!pipeline.Compute())
    {
        GD.PushWarning($"Boolean refused ({pipeline.Status}): {pipeline.Error}");
        return false;
    }

    // Even when Compute() returns true (Status == Success), inspect Report.ResultKind.
    switch (pipeline.Report.ResultKind)
    {
        case SolidBooleanResultKind.Solid:
        case SolidBooleanResultKind.SolidWithContacts:
            // Recompute vertex normals (or call DiscardVertexNormals() so the exporter computes them)
            // before uploading to Godot.
            MeshNormals.QuickCompute(pipeline.Result);
            target.UpdateArrayMesh(pipeline.Result);
            if (collider != null)
                collider.Shape = pipeline.Result.ToConcavePolygonShape();
            return true;

        case SolidBooleanResultKind.EmptyExact:
            // The cutter removed the entire solid; clear both the mesh surfaces and the collider.
            target.UpdateArrayMesh(pipeline.Result);
            if (collider != null)
                collider.Shape = null;
            return true;

        case SolidBooleanResultKind.EmptyAfterRounding:
        case SolidBooleanResultKind.SolidNotClean:
        default:
            GD.PushWarning($"Boolean result not used ({pipeline.Report.ResultKind}): {pipeline.Report.NotCleanReason}");
            return false;
    }
}

// Success path: cuts the hole and updates targetMesh in place.
bool ok = TryCutAndDisplay(block, cutter, targetMesh, collisionShape);

// Refusal path: with RepairOnRefusal = false, an open cutter (e.g. a box missing one face whose
// rim stops inside the block) is refused cleanly: Compute() returns false, Status is OpenInput,
// Result is null, and targetMesh still shows the previous valid solid.
// Without RepairOnRefusal = false (the default), the same open cutter is repaired and the cut
// succeeds (Status = Success, ResultKind = Solid, 24 triangles).
DMesh3 openCutter = new TrivialBox3Generator
{
    Box = new Box3d(Vector3d.Zero, new Vector3d(0.4, 0.4, 0.4))
}.Generate().MakeDMesh();
openCutter.RemoveTriangle(0); // open shell inside the block -> refused when RepairOnRefusal = false
var refusedPipe = new SolidBooleanPipeline(block, openCutter, ExactMeshBoolean.Operations.Difference)
{
    RepairOnRefusal = false
};
bool refused = !refusedPipe.Compute();
```

> **Normals after `SolidBooleanPipeline`:** Call `MeshNormals.QuickCompute(result)` (or `result.DiscardVertexNormals()` so `ToGodotMeshData` computes outward normals) before updating the `ArrayMesh` to ensure outward vertex normals on the uploaded mesh.

> **Materials on `UpdateArrayMesh`:** Assign per-group materials on the `ArrayMesh` via `targetMesh.SurfaceSetMaterial(surfaceIndex, material)`. `UpdateArrayMesh` tags each surface `group_<FaceGroupId>` and restores those materials matched by face group across updates when groups are added or reordered. A group that is missing in one update loses its material when it comes back, and an update that empties the mesh to `0` surfaces clears all surface materials (reapply them once the group or geometry returns). For one material across all surfaces (including across empty clears), use `MeshInstance3D.MaterialOverride`; avoid `MeshInstance3D.SetSurfaceOverrideMaterial`, which Godot drops beyond surface `0` when `ClearSurfaces()` runs.

> **256-surface limit:** Godot allows at most `256` surfaces per `ArrayMesh`. `UpdateArrayMesh` and `ToArrayMesh` throw `InvalidOperationException` before clearing the mesh when more than `256` non-empty face groups are present; set `GodotMeshExportOptions.SplitByFaceGroups = false` to merge them into one surface.

## Headless Testing

`GodotMathInterop`, `GodotMeshData`, `GodotCollisionData`, and `GodotPolygon2dInterop` use only managed structs from `GodotSharp` and run without a Godot engine process (`dotnet test tests/geometry3Sharp.Godot.Tests -c Release`).
