# Getting Started with geometry3Sharp

This guide shows how to add the library to a project and the few rules that hold across it: the mesh type, how an operation is run and checked, and what happens to your input.

## Add it to your project

There is no NuGet package of this fork yet, so reference the project file. You need the .NET 10 SDK:

```bash
git clone https://github.com/HarmenGrosseDeters/geometry3Sharp.git
dotnet new console -o MyApp
dotnet add MyApp reference geometry3Sharp/geometry3Sharp_netstandard.csproj
```

The [README](../../README.md#a-first-program) has a first program to put into `MyApp/Program.cs`.

---

## Project File & Target Frameworks

The project file to reference, **`geometry3Sharp_netstandard.csproj`**:

- **Targets:** `net10.0` and `netstandard2.0` (compatible with .NET Framework 4.6.1+ / 4.8 and Unity).
- **NativeAOT & trimming:** `net10.0+` builds set `<IsAotCompatible>true</IsAotCompatible>`.
- **Zero external dependencies:** the core package has no third-party runtime dependencies.
- **API compatibility:** stays public-API-compatible with upstream `geometry3Sharp 1.0.324` (validated during `dotnet pack`).
- **XML docs & symbols:** `dotnet pack` ships XML API documentation (`.xml`) and symbols (`.snupkg`).

> **Note on `geometry3Sharp.csproj`:** The legacy `.NET 4.6` project file in the repository root is outdated and omits the `gs` mesh-processing classes (such as `MeshAutoRepair` and newer operations). Do not reference it for new work.

### Optional Add-on & CLI

| Component | Path | Purpose |
|---|---|---|
| Core library | `geometry3Sharp_netstandard.csproj` | 2D/3D geometry, exact booleans, repair, meshing, geodesics, UV, spatial queries, terrain |
| Clipper2 add-on | [addons/geometry3Sharp.Clipper2](../../addons/geometry3Sharp.Clipper2/README.md) | Robust 2D polygon booleans, polyline clipping, offsets, and Minkowski sums |
| Godot adapter | [addons/geometry3Sharp.Godot](../../addons/geometry3Sharp.Godot/README.md) | Godot 4 C# interop (`net10.0`): math, compact `DMesh3`/`DPolyMesh`, collision, and 2D polygon/path helpers |
| Headless CLI & MCP | [tools/g3cli](../../tools/g3cli/README.md) | Run operations on mesh/GeoJSON/DGM files with JSON output or as an MCP server (`g3cli mcp`) |

---

## Namespaces (`g3` vs. `gs`)

Core types live in `g3`, while many higher-level mesh-processing operations live in `gs` (repair, alpha wrap, solidify, hole filling, wall thickness, deviation, Hausdorff and geodesic distances, intrinsic triangulations, offset, terrain; some, eg `PolyhedralGeodesicDistance`, `PlanarHoleFiller` and `ExactMeshBoolean`, are in `g3`). Include both in files that process meshes:

```csharp
using g3;
using gs;
```

---

## Core Conventions & Patterns

### 1. `DMesh3` Basics

`DMesh3` is the primary dynamic indexed triangle mesh:

- **Manifold edges:** every edge has at most two adjacent triangles. Calling `AppendTriangle` where an edge would become non-manifold returns a negative ID (`DMesh3.NonManifoldID`) instead of corrupting topology.
- **Sparse reference-counted IDs:** removing vertices or triangles leaves gaps in index space. Iterate with `mesh.VertexIndices()` and `mesh.TriangleIndices()` rather than `0..VertexCount`.
- **Copying and compacting:** `new DMesh3(other)` makes a full copy preserving IDs; `new DMesh3(other, bCompact: true)` copies and removes ID gaps.
- **Double positions, float attributes:** vertex positions are `Vector3d` (double); optional normals, colors, and UVs are `float`.

### 2. Operation-Object Lifecycle

Most operations are objects that you create, set up, run and then check:

1. Construct the operation with its input mesh(es) or geometry.
2. Set public option fields or properties.
3. Call `Compute()`, `Apply()`, or `Cut()`.
4. Check the `bool` return value and inspect `Status`, `Error`, or diagnostic fields before using the result.

A geometric failure is usually reported by a status value and an error text, not by an exception.

**Cancel:** operations that accept a `ProgressCancel` stop on a `CancellationToken` (`ProgressCancel.FromToken`).

**Progress:** some long operations report each stage as `OperationProgress`:

- `Remesher`, `RemesherPro` and `Reducer`, through `ProgressCancel.Progress` (`ProgressCancel.FromProgress`);
- `QuadRemesher`, `MeshConvexDecomposition`, `ExactMeshSweptVolume` and `ExactMeshMinkowskiSum`, through their optional `IProgress<OperationProgress> Progress` member.

### 3. In-Place vs. New Output Mesh

| Mutability | Typical classes | How to preserve the input |
|---|---|---|
| **In-place** (mutates input) | `MeshAutoRepair` (`repair.Mesh` is compacted), `MeshRobustRepair` (the input is its working mesh; the result is a new mesh in `robust.Mesh`), `Remesher`, `Reducer`, smoothers, hole fillers, `MeshPlaneCut` | Pass `new DMesh3(mesh)` |
| **New mesh in `Result`** | `ExactMeshBoolean`, `ExactMesh` (`Round()`), `SolidBooleanPipeline`, `ExactMeshImprint`, `MeshWindingNumberSolidify`, `MeshAlphaWrap`, `MeshOffset`, `QuadRemesher` (a `DPolyMesh`), `UVAtlasGenerator` (`AtlasMesh`) | Input is left unchanged (read-only) |

Always read `repair.Mesh` / `robust.Mesh` after repair operations rather than assuming the original variable was compacted in place; both change the mesh you pass in.

### 4. Large coordinates (UTM, Gauss-Krüger)

A `double` has about 16 significant digits, so its resolution is relative to the magnitude of the number:

| Coordinate | One ulp |
|---|---|
| 1.0 | 2.2e-16 m |
| 1000 | 1.1e-13 m |
| 5.6e6 (a UTM northing) | 9.3e-10 m |

At UTM or Gauss-Krüger magnitudes the differences of coordinates cancel, so fits, distances and tolerance comparisons lose digits. Exact predicates stay correct, but their fast floating-point filters fail more often, so they run slower.

Shift the data to a local origin before the operation and add the offset back afterwards, the way CAD kernels keep geometry in a local frame. The shift must be exact: use an offset with few significant digits (drop the zone or strip number, or a round value such as 5,600,000), or one within a factor of two of the coordinates (Sterbenz: `a - b` is exact when `b/2 <= a <= 2b`), and check that every coordinate round-trips bit for bit (`x - o + o == x`); an offset that is larger than the coordinate (500,000 for an easting of 207,889.94) can fail the check. Adding the offset back rounds to the UTM ulp again (about 1e-9 m): harmless for geodata, and the end of the computed precision.

```csharp
var offset = new Vector3d(500000, 5600000, 0);          // round: few significant digits
bool exact = true;
foreach (int vid in mesh.VertexIndices()) {
    Vector3d p = mesh.GetVertex(vid);
    exact &= (p.x - offset.x) + offset.x == p.x && (p.y - offset.y) + offset.y == p.y;
}
if (exact) {
    MeshTransforms.Translate(mesh, -offset);             // to the local frame
    // ... run the operation on mesh ...
    MeshTransforms.Translate(mesh, offset);              // back to UTM
}
```

The library does part of this itself. `TerrainSlopeDesign.LocalFrame` computes in a local origin and returns local outputs ([terrain guide](terrain-and-pointclouds.md)); without it the slope kernel shifts to an exact XY origin internally. `QuadraticFit2.FitCircle2` centres and scales its points, and the 3D line, ray and segment distances switch to a cancellation-free path for near-parallel inputs.

---

## High-Level Facade (`SolidOps` & `MeshOps`)

If you want one call that leaves your mesh as it is and tells you whether it worked, use `g3.SolidOps` for closed solids and `g3.MeshOps` for any mesh, open ones included:

- **Never mutates inputs:** every method validates null, empty, and non-finite coordinates first and operates on defensive `DMesh3` copies.
- **Explicit results:** methods return `GeometryResult<T>` (`IsSuccess`, `Status`, `Value`, `Error`, `Warnings`) instead of throwing on geometric failures.
- **Booleans follow `SolidBooleanPipeline`:** `SolidOps` booleans do not pre-reject repairable inputs; the pipeline's own defaults govern (override via nullable `SolidBooleanFacadeOptions.RepairOnRefusal`). `RepairedInputs`, `TurnedInputs`, and `RepairVolumeNotConfirmed` surface as `Warnings` (`SuccessWithWarnings`), and refused runs with `Report.UnconfirmedResult` name it in `Error`.
- **Nullable options & strict non-boolean solids:** forwarded facade options default to `null` so each wrapped class's own defaults apply (`SolidOps.Simplify` defaults `PreventSelfIntersections` to `true`). `Offset`, `PlaneCut`, `Simplify`, and `Remesh` refuse defective solid inputs (open, inconsistent, inside-out, self-intersecting) and point to `SolidOps.Repair`.
- **Few options on purpose:** the facade carries the settings most callers set. For any other setting use the class behind the call (eg `MeshRobustRepair`, `MeshOffset`, `SolidBooleanPipeline`).
- **Check `IsRoughShell` after a repair:** `SolidOps.Repair` and `MeshOps.Repair` return a file that they cannot repair as a rough closed shell around its surfaces. That is a success with a warning, and `IsRoughShell` is `true`. It is good for a picture, a preview or a rough print, not for volumes or booleans. To refuse such files, use `MeshRobustRepair` with `WrapInput = MeshRobustRepair.InputWraps.None`.
- **General meshes:** `MeshOps` provides `Repair` (delegating to `MeshRobustRepair`, which closes open meshes into watertight solids), `Simplify`, scale-safe `ComputeNormals`, and read-only `Measure` returning `MeshSummary`.

Compiled example: [SolidOpsFacadeExample.cs](../examples/SolidOpsFacadeExample.cs).

---

## Building Meshes Programmatically

You can construct a `DMesh3` directly with `AppendVertex` / `AppendTriangle`, or use procedural mesh generators (`TrivialBox3Generator`, `GridBox3Generator`, `Sphere3Generator_NormalizedCube`, `CappedCylinderGenerator`, `ConeGenerator`, `TubeGenerator`):

```csharp
using g3;

// Direct construction
var tet = new DMesh3();
int v0 = tet.AppendVertex(new Vector3d(0, 0, 0));
int v1 = tet.AppendVertex(new Vector3d(1, 0, 0));
int v2 = tet.AppendVertex(new Vector3d(0, 1, 0));
int v3 = tet.AppendVertex(new Vector3d(0, 0, 1));
tet.AppendTriangle(v0, v2, v1);   // outward counterclockwise winding
tet.AppendTriangle(v0, v1, v3);
tet.AppendTriangle(v1, v2, v3);
tet.AppendTriangle(v2, v0, v3);

// Procedural generators
DMesh3 box = new GridBox3Generator { EdgeVertices = 5 }.Generate().MakeDMesh();
// CappedCylinderGenerator: float dimensions along +Y (y = 0 to Height); default NoSharedVertices = false gives a closed mesh
DMesh3 cyl = new CappedCylinderGenerator {
    BaseRadius = 1.5f, TopRadius = 1.5f, Height = 3.0f, Slices = 32, NoSharedVertices = false
}.Generate().MakeDMesh();
```

`CappedCylinderGenerator` uses `float` for `BaseRadius`, `TopRadius`, `Height`, `StartAngleDeg`, and `EndAngleDeg`, aligns the axis along `+Y` from `y = 0` to `y = Height`, and defaults `NoSharedVertices = false` (closed welded mesh; setting `NoSharedVertices = true` duplicates seam and cap rim vertices for UVs/sharp edges, leaving open boundaries).

**Experimental:** `Cylinder3Generator` (the class may change) generates double-precision cylinders, frustums, and cones along an arbitrary `Origin` / `Axis` (or `Frame3d` via `SetFrame`), with optional `Centered`, `Capped`, and `UseApothem` (exact inscribed flat-wall distance) settings.

Compiled example: [MeshConstructionExample.cs](../examples/MeshConstructionExample.cs).

---

## `System.Numerics` Interop (.NET 8+)

The packaged `net10.0` target (and `net8.0+` when compiled from source) exposes `SystemNumericsInterop` in `g3`, providing extension methods between `g3` math types and `System.Numerics` SIMD types while keeping `netstandard2.0` free of external `System.Memory` / `System.Numerics.Vectors` NuGet dependencies:

- **Vectors & quaternions:** `ToNumerics()`, `ToG3()`, and `ToG3Double()`. Double-precision vectors (`Vector2d`, `Vector3d`) also accept an `originOffset` (`ToNumerics(originOffset)`, `ToG3Double(originOffset)`) to subtract large world coordinates (such as UTM) in double precision before narrowing to `float`.
- **Planes:** `Plane3f`/`Plane3d` (`Dot(Normal, P) - Constant = 0`) negate the offset when converting to/from `System.Numerics.Plane` (`Dot(Normal, P) + D = 0`, so `D = -Constant`).
- **Matrices & frames:** `ToMatrix4x4()` transposes the 3x3 linear block of `Matrix3f`/`Matrix3d`/`Frame3f`/`Frame3d` into row-vector `Matrix4x4` layout (`M41..M43` holds `Origin`), so `Vector3.Transform(p.ToNumerics(), f.ToMatrix4x4())` equals `f.FromFrameP(p).ToNumerics()`. `ToFrame3f()` / `ToFrame3d()` require an affine matrix (finite entries, last column `(0, 0, 0, 1)` with `M44` within `1e-5` to accommodate `Matrix4x4.Invert` rounding), extract `Origin`, and Gram-Schmidt orthonormalize the upper-left 3x3 basis (`X -> Y -> Z`, throwing `ArgumentException` when any axis is zero or the normalized determinant is `<= 1e-6`).
- **Zero-copy spans:** `AsNumericsSpan()`, `AsNumericsReadOnlySpan()`, `AsG3Span()`, and `AsG3ReadOnlySpan()` cast contiguous `Span`/`ReadOnlySpan` buffers of `Vector2f`, `Vector3f`, `Vector4f`, and `Quaternionf` in place via `MemoryMarshal.Cast`.

Compiled example: [SystemNumericsInteropExample.cs](../examples/SystemNumericsInteropExample.cs).

---

## Unity Interop (`G3_USING_UNITY`)

Because `geometry3Sharp_netstandard.csproj` targets `netstandard2.0`, it works in Unity projects. Defining `G3_USING_UNITY` in Unity's scripting defines enables implicit `float` conversions (and explicit `double` → `float` casts) between `g3` types (`Vector2f/d`, `Vector3f/d`, `Quaternionf/d`, `Ray3f`, `Colorf`, `AxisAlignedBox3f`) and their Unity equivalents.

---

## Flat Mesh Buffers (`DMesh3Buffers`, `DPolyMeshBuffers`)

`DMesh3Buffers` and `DPolyMeshBuffers` bridge `DMesh3` and `DPolyMesh` directly to flat `double[]`/`float[]`/`int[]` buffers (and `Span<T>`/`ReadOnlySpan<T>` on `.NET 8+`) without file I/O or per-vertex calls:

- **Import (`FromIndexedTriangles`, `FromPolygonBuffers`):** validates lengths, finiteness, and bounds, returning a typed `Status` instead of throwing. Options handle `FlipTriangleWinding` (Godot CW ↔ g3 CCW), `OriginOffset`, `NonManifoldPolicy` (`Refuse`, `SplitVertices`, `SkipTriangles`), and `SplitHighValenceVertices` (`> 32,766` triangles per vertex).
- **Compact & surface export:** `ToCompactBuffersDouble/Float` pack positions, indices, attributes, and optional ID maps (`CopyCompactBuffers` writes into caller spans with zero allocation on compact meshes). `ToSurfaceBuffersByGroupDouble/Float` split by face group in ascending `GroupId` order for multi-material engine meshes.
- **Triangle soup & polygon meshes:** `ToTriangleSoupDouble/Float` (and `CopyTriangleSoup`) emit `9 * TriangleCount` coordinates for physics colliders such as Godot `ConcavePolygonShape3D`. `DPolyMeshBuffers` round-trips CSR polygon buffers and triangulates via `ToTriangulatedBuffersDouble/Float`.

Compiled example: [MeshBuffersExample.cs](../examples/MeshBuffersExample.cs).

---

## Next Steps

- [File Formats & Precision](file-formats.md) — reading/writing meshes, point clouds, height grids, quad meshes, and tet meshes.
- [Which Class to Take](choosing.md) — the class to start with per core operation, and the options most callers set.
- [Operations Index](../OPERATIONS.md) — full task-to-class matrix with compiled examples.
- [Changes vs. Upstream 1.0.324](../UPSTREAM_CHANGES.md) — behavioral improvements and bug fixes if migrating from upstream.
