# Which Class to Take, and Which Options Matter

For the core operations: the class to start with and the options most callers set. Leave the other options at their defaults until you have a reason; the linked guide explains each one.

For a short, non-mutating call on closed solids, try [`SolidOps`](getting-started.md#high-level-facade-solidops--meshops) first. It carries only the common options. Take the class below it when you need more.

## Reading and writing files

| You have | Take | Common options |
|---|---|---|
| A file you trust | `StandardMeshReader`, `StandardMeshWriter` | none needed |
| A file from a stranger (limits, cancellation, warnings) | `BoundedMeshIO` | the size and count limits |

Details: [File Formats & I/O](file-formats.md).

## Booleans

| You have | Take | Common options |
|---|---|---|
| Closed, clean meshes | `ExactMeshBoolean` | `Orientation`, `AllowOpenMeshes` (only for an open input on purpose) |
| Meshes that may be broken, or you also want fewer triangles | `SolidBooleanPipeline` | none needed for broken input; `TargetFraction` or `TargetTriangleCount` with `MaxDeviation` for fewer triangles |

For broken input the defaults are enough: a refused input is repaired and the operation runs again (`RepairOnRefusal`, on by default).

```csharp
var pipeline = new SolidBooleanPipeline(a, b, ExactMeshBoolean.Operations.Union);
if (pipeline.Compute())
    Console.WriteLine(pipeline.Report.ResultKind);   // what the result is; check it
DMesh3 result = pipeline.Result;                     // null if Compute() was false
```

Details and the other boolean classes: [Booleans & Imprinting](booleans-and-imprint.md).

## Repair

| You want | Take | Common options |
|---|---|---|
| A clean closed solid from a broken file | `MeshRobustRepair` | `AlphaWrapFallback`, `WrapRelativeAlpha`, `WrapRelativeOffset`, `RefuseOpenSurfaces` |
| To keep the triangles of a mostly good mesh | `MeshAutoRepair` | `HoleFillMode` |
| A closed shell around anything, also a point cloud | `MeshAlphaWrap` | `RelativeAlpha` (detail), `RelativeOffset` (distance to the input) |

Check a result with `MeshRobustRepair.NotCleanReason`. Details: [Mesh Repair, Hole Filling & Wrapping](repair-and-wrapping.md)

## Fewer or better triangles

| You want | Take | Common options |
|---|---|---|
| Fewer triangles | `Reducer` | `MaxDeviation` (distance limit), `PreventSelfIntersections`, `PreserveBoundaryShape` |
| Even edge lengths and angles | `GuardedRemesh.Remesh(mesh, edgeLength, out report)` | `passes`, `creaseAngle` |
| Full control over the remeshing | `Remesher` | `SetTargetEdgeLength`, `MaxDeviation`, `PreventSelfIntersections` |

The default edge lengths of a plain `Remesher` are absolute values, so set them for the size of your mesh. Details: [Remeshing & Deformation](remeshing-and-deformation.md).

## Offset

| You want | Take | Common options |
|---|---|---|
| An offset or inset of a closed mesh | `MeshOffset` | `Distance`, `RelativeCellSize` (accuracy), `BandTolerance` |
| Hollow a closed solid | `MeshOffset` + `ExactMeshBoolean.Difference` | negative `Distance`, `RelativeCellSize` |
| Sharp edges kept | `MeshMiteredOffset` (experimental) | see the guide |

Details: [Contouring & Offsets](contouring-and-offsets.md).

## Tetrahedral meshes

| You want | Take | Common options |
|---|---|---|
| Tets from a surface, also a flawed one | `MeshTetrahedralization` | `TargetEdgeLength` or `TargetTetCount`, `MaxVolumeError`, `RequireSameTopology` |

Details: [2D & Tetrahedral Meshing](meshing-2d-and-tet.md).
