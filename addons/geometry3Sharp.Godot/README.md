# geometry3Sharp.Godot

Optional Godot 4 C# interop package for [geometry3Sharp](https://github.com/HarmenGrosseDeters/geometry3Sharp), built against `GodotSharp` 4.8.0 (MIT) on `net10.0` with `<IsAotCompatible>true</IsAotCompatible>`. All types live in `namespace g3` so extension methods activate directly under `using g3;`.

## Features

- **Math conversions (`GodotMathInterop`):** bidirectional helpers between `g3` (`Vector2f/d`, `Vector3f/d`, `Vector4f/d`, `Quaternionf/d`, `Matrix3f/d`, `Frame3f/d`, `AxisAlignedBox2f/2d/3f/3d`, `Plane3f/d`, `Colorf/b`) and `Godot` (`Vector2`, `Vector3`, `Vector4`, `Quaternion`, `Basis`, `Transform3D`, `Rect2`, `Aabb`, `Plane`, `Color`), including `OriginOffset` overloads for UTM and large coordinates.
- **Mesh conversion (`GodotMeshData`):** pure managed, headless-testable export from `DMesh3` and `DPolyMesh` and bulk import back to `DMesh3` backed by `DMesh3Buffers` (preserving normals, UVs, colors, multi-surface face groups sorted deterministically by `FaceGroupId`, sparse post-deletion IDs, and optional deterministic vertex welding).
- **Collision helpers (`GodotCollisionData`):** pure managed extraction of convex hull point arrays from `ConvexHull3` and `MeshConvexDecomposition` / convex `DMesh3` pieces, plus `DMesh3Buffers`-backed flat triangle-soup arrays for `ConcavePolygonShape3D`.
- **2D polygon and path helpers (`GodotPolygon2dInterop`):** bidirectional conversions for `Polygon2d`, `GeneralPolygon2d` (`GodotPolygonWithHoles`), `PolyLine2d`, `AxisAlignedBox2f/2d`, `Visibility2dResult`, and `NavPathResult` with optional `flipY` and `originOffset`.
- **Runtime resource glue (`GodotResourceExtensions`):** thin extensions turning `GodotMeshData` / `DMesh3` into `ArrayMesh` (and back), updating an existing `ArrayMesh` in place (`UpdateArrayMesh`), and building `ConvexPolygonShape3D[]` / `ConcavePolygonShape3D`.

## Coordinate, Winding & Precision Conventions

- **Triangle winding:** `DMesh3` uses counter-clockwise (CCW) front faces; Godot `ArrayMesh` and `ConcavePolygonShape3D` use clockwise (CW) front faces. `GodotMeshExportOptions.FlipWinding`, `GodotMeshImportOptions.FlipWinding`, and `GodotCollisionData.ToConcaveTriangleSoup` default to `true`, swapping `(a, b, c)` to `(a, c, b)` without negating outward vertex normals.
- **Bases and transforms:** `Basis(Column0, Column1, Column2)` multiplies column vectors identically to `g3.Matrix3f` / `Matrix3d`. `Transform3D` maps `Frame3f` / `Frame3d` directly (`Origin` and orthonormal rotation axes).
- **Planes:** both `Godot.Plane` and `g3.Plane3f/d` use `Normal · p = D` (`DistanceTo(p) = Normal · p - D`). The `Plane3d.ToGodot(Vector3d originOffset)` overload subtracts `Normal · originOffset` in `double` before narrowing to `float`.
- **Large coordinates (UTM):** pass `OriginOffset` so translation happens in `double` before narrowing to Godot's single-precision `float` buffers.
- **2D Y-down (`flipY`):** `flipY = true` negates `Y` after subtracting `originOffset.y` without reversing vertex order. Outer rings remain visually CCW in Godot's Y-down canvas (numeric shoelace sign flips, matching Godot's `Geometry2D.IsPolygonClockwise`), and holes keep opposite orientation. Passing `flipY = true` on import restores the exact original order and winding.
- **`ArrayMesh` import (`ToGodotMeshData`):** reads `Vertex`, `Normal`, `Tangent`, `TexUV`, `Color`, and `Index` arrays; `TexUV2`, bones/weights, custom channels, and surface `Material`s are dropped. Each surface's zero-based surface index (`0, 1, 2, ...`) becomes `GodotSurfaceData.FaceGroupId`, so non-contiguous `DMesh3` face group IDs (such as `7, 42, 100`) come back as `0, 1, 2` after an `ArrayMesh` round-trip.
- **Convex decomposition status:** `GodotCollisionData.FromConvexDecomposition` requires `ConvexDecompositionStatus.Success` by default and throws `InvalidOperationException` on `BudgetExceeded` (which can include overlapping hulls, missed vertex caps, or excess concavity). Pass `allowBestEffort: true` to explicitly opt into best-effort `BudgetExceeded` hulls.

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

## Headless Testing

`GodotMathInterop`, `GodotMeshData`, `GodotCollisionData`, and `GodotPolygon2dInterop` use only managed structs from `GodotSharp` and run without a Godot engine process (`dotnet test tests/geometry3Sharp.Godot.Tests -c Release`).
