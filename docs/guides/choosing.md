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
| Meshes that may be broken, or you also want fewer triangles | `SolidBooleanPipeline` | `TargetFraction` or `TargetTriangleCount`, `MaxDeviation`, `InputRepair`, `RepairOnRefusal`, `InputRoles` |

Details and the other boolean classes: [Choosing a Boolean or Cut Class](booleans-and-imprint.md#choosing-a-boolean-or-cut-class).

## Repair

| You want | Take | Common options |
|---|---|---|
| A clean closed solid from a broken file | `MeshRobustRepair` | `AlphaWrapFallback`, `WrapRelativeAlpha`, `WrapRelativeOffset`, `RefuseOpenSurfaces` |
| To keep the triangles of a mostly good mesh | `MeshAutoRepair` | `RemoveMode`, `HoleFillMode` |
| A closed shell around anything, also a point cloud | `MeshAlphaWrap` | `RelativeAlpha` (detail), `RelativeOffset` (distance to the input) |

Check a result with `MeshRobustRepair.NotCleanReason`. Details: [Which Repair or Wrap Class?](repair-and-wrapping.md#decision-tree-which-repair-or-wrap-class)

## Fewer or better triangles

| You want | Take | Common options |
|---|---|---|
| Fewer triangles | `Reducer` | `MaxDeviation` (distance limit), `PreventSelfIntersections`, `PreserveBoundaryShape` |
| Even edge lengths and angles | `Remesher` | `MinEdgeLength`, `MaxEdgeLength`, `MaxDeviation`, `PreventSelfIntersections` |

The default edge lengths of `Remesher` are absolute values, so set them for the size of your mesh. Details: [Remeshing & Deformation](remeshing-and-deformation.md).

## Offset

| You want | Take | Common options |
|---|---|---|
| An offset or inset of a closed mesh | `MeshOffset` | `Distance`, `RelativeCellSize` (accuracy), `BandTolerance` |
| Sharp edges kept | `MeshMiteredOffset` (experimental) | see the guide |

Details: [Contouring & Offsets](contouring-and-offsets.md).

## Tetrahedral meshes

| You want | Take | Common options |
|---|---|---|
| Tets from a surface, also a flawed one | `MeshTetrahedralization` | `TargetEdgeLength` or `TargetTetCount`, `MaxVolumeError`, `RequireSameTopology` |

Details: [2D & Tetrahedral Meshing](meshing-2d-and-tet.md).
