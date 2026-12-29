# Tutorial 4 — Booleans, Contouring, and Offsets

This tutorial revisits the two Gradientspace surface-modeling posts — [Signed Distance Fields and Marching Cubes (2017)](http://www.gradientspace.com/tutorials/2017/11/21/signed-distance-fields-tutorial) and [Implicit Surface Modeling (2018)](http://www.gradientspace.com/tutorials/2018/2/20/implicit-surface-modeling) — and compares the classic `1.0.324` voxelized CSG workflow against the fork's exact boolean chains, diagnostic pipeline, sharp-feature dual contouring, certified offsets, and mitered offsets.

Every code snippet and measurement below comes directly from [Tutorial04BooleansAndOffsetsExample.cs](../../examples/Tutorial04BooleansAndOffsetsExample.cs).

> [!NOTE]
> "Classic `1.0.324`" runs the original `MeshSignedDistanceGrid`, `DenseGridTrilinearImplicit`, `ImplicitDifference3d`, and `MarchingCubes` call pattern on the current fork build, where integer overflow guards and ordered parallel execution already match serial bits.

---

## 1. Boolean CSG: Voxel SDF vs. `ExactMesh` Chains

In `geometry3Sharp 1.0.324`, closed-mesh CSG meant sampling each solid onto a dense `MeshSignedDistanceGrid`, composing `ImplicitDifference3d` nodes, and extracting the zero iso-surface with `MarchingCubes` (or accepting tolerance-sensitive triangle cuts from `[Obsolete]` `MeshBoolean`). Because linear interpolation crosses grid edges away from sharp planes, every 90° edge rounds over and flat faces inflate into thousands of grid triangles.

<!-- snippet: Tutorial04BooleansAndOffsetsExample.cs#t04_voxel_boolean -->
```csharp
int exactBand = (int)Math.Ceiling(0.6 / voxelCellSize) + 2;
MeshSignedDistanceGrid blockSdf = new MeshSignedDistanceGrid(block, voxelCellSize) { ExactBandWidth = exactBand };
MeshSignedDistanceGrid stepSdf = new MeshSignedDistanceGrid(stepCut, voxelCellSize) { ExactBandWidth = exactBand };
MeshSignedDistanceGrid boreSdf = new MeshSignedDistanceGrid(boreCut, voxelCellSize) { ExactBandWidth = exactBand };
blockSdf.Compute();
stepSdf.Compute();
boreSdf.Compute();

BoundedImplicitFunction3d blockImplicit = new DenseGridTrilinearImplicit(blockSdf);
BoundedImplicitFunction3d stepImplicit = new DenseGridTrilinearImplicit(stepSdf);
BoundedImplicitFunction3d boreImplicit = new DenseGridTrilinearImplicit(boreSdf);
var afterStep = new ImplicitDifference3d { A = blockImplicit, B = stepImplicit };
var afterBore = new ImplicitDifference3d { A = afterStep, B = boreImplicit };

AxisAlignedBox3d bounds = block.CachedBounds;
bounds.Expand(2.0 * voxelCellSize);
var mc = new MarchingCubes {
    Implicit = afterBore,
    IsoValue = 0.0,
    Bounds = bounds,
    CubeSize = voxelCellSize
};
mc.Generate();
DMesh3 voxelResult = mc.Mesh;
```
<!-- /snippet -->

Today, `ExactMesh` evaluates nested boolean expressions (`Difference`, `Union`, `Intersection`) in a single exact floating-filter / `BigInteger` n-ary arrangement, simplifying flat coplanar patches (`SimplifyFlatRegions = true`) before rounding once (`SafeRounding = true`).

<!-- snippet: Tutorial04BooleansAndOffsetsExample.cs#t04_exact_chain -->
```csharp
ExactMeshBoolean exactOp = ExactMesh.FromDMesh(block)
    .Difference(ExactMesh.FromDMesh(stepCut))
    .Difference(ExactMesh.FromDMesh(boreCut))
    .ToBoolean();
if (!exactOp.Compute() || !exactOp.RoundingClean || exactOp.Result == null)
    throw new InvalidOperationException("ExactMesh boolean failed: " + exactOp.Error);
DMesh3 exactResult = exactOp.Result;
```
<!-- /snippet -->

| Route on slotted block (`2 × 1 × 1.2`) | Triangles | Volume (exact `1.505767`) | Volume Error | Clean Check (`NotCleanReason`) | Hausdorff vs. Exact |
|---|---|---|---|---|---|
| Classic `1.0.324` (`CellSize = 0.08`) | `3,292` | `1.477733` | `1.862%` | `"degenerate triangles"` | `0.092581` |
| Fork today (`ExactMesh` chain) | `120` | `1.505767` | `1.475e-14%` | `""` (clean, `RoundingClean`) | `0` (exact) |

- Grid-corner crossings within `1e-5` of zero are nudged onto `1e-6 * CellSize` slivers in standard `MarchingCubes`, triggering `NotCleanReason = "degenerate triangles"` even on clean closed geometry (see [Contouring & Offsets](../contouring-reference.md#slivers-at-grid-corners-singlelerp-lerpsteps-bisection)).
- `ExactMesh` cuts triangles cleanly by `27.4x` (`120` vs. `3,292`) while preserving sharp 90° edges and the exact polygonized cylinder bore volume.

![Boolean comparison between 1.0.324 voxel SDF MarchingCubes, ExactMesh lazy chain, and SolidBooleanPipeline auto-repair](assets/t04-boolean-sdf-vs-exact.png)

---

## 2. Fail-Closed Diagnosis & Repair (`SolidBooleanPipeline`)

Real triangle soups frequently arrive with open cracks or inverted shell winding. `Compute()` by default repairs such an input on a copy and refuses what it cannot confirm (`RepairOnRefusal`). To decide yourself, run O(V + T) `Diagnose()` first, inspect `Report.InputDiagnostics` and strongly typed `Report.Remediations`, and opt into specific policies (`AutoRepair`, `ByNesting`, `TargetFraction`).

<!-- snippet: Tutorial04BooleansAndOffsetsExample.cs#t04_pipeline_diagnose -->
```csharp
var strictPipeline = new SolidBooleanPipeline(crackedBase, invertedTool, ExactMeshBoolean.Operations.Difference);
bool diagnosedClean = strictPipeline.Diagnose();
SolidBooleanReport diagReport = strictPipeline.Report;

var repairedPipeline = new SolidBooleanPipeline(crackedBase, invertedTool, ExactMeshBoolean.Operations.Difference) {
    InputRepair = SolidBooleanPipeline.InputRepairModes.AutoRepair,
    Orientation = ExactMeshBoolean.OrientationModes.ByNesting,
    TargetFraction = 0.5,
    PreventSelfIntersections = true
};
bool ok = repairedPipeline.Compute();
```
<!-- /snippet -->

| Pipeline Call | Status / ResultKind | Diagnostics & Repaired Result |
|---|---|---|
| Default `Diagnose()` | `OpenInput` (`None`) | Base `Closed = false` (`3` boundary edges); tool `IsInsideOut = true`; `3` remediations (`First = set_input_repair_auto`) |
| Opt-in `Compute()` | `Success` / `Solid` | `RepairedInputs = 1`, `Clean = true` (`""`), `60` triangles, exact cut volume `1.720000` |

- `SolidBooleanPipeline.Verification` (`NoInventedSurface`, `RoundingVolume`, `ExactQuantities`, `TopologyPreservation`) can additionally certify that hole repair did not invent ungrounded surface when working on tight parts.

---

## 3. Sharp Contouring & Euclidean vs. Mitered Offsets

Offsetting by a positive distance `+d` faces a trade-off between **rounded Euclidean offsets** (`MarchingCubes` on `MeshSignedDistanceGrid`, or certified `MeshOffset`) and **flat-plane mitered polyhedra** (`MeshMiteredOffset`). Meanwhile, extracting implicit CSG shapes benefits directly from `DualContouring` with `ExactHermite = true`.

<!-- snippet: Tutorial04BooleansAndOffsetsExample.cs#t04_sdf_and_dual_contouring -->
```csharp
var dcExact = new DualContouring {
    Implicit = steppedField,
    Bounds = dcBounds,
    CellSize = dualContourCellSize,
    InsideIsLess = true,
    ExactHermite = true
};
dcExact.Generate();

var dcFast = new DualContouring {
    Implicit = steppedField,
    Bounds = dcBounds,
    CellSize = dualContourCellSize,
    InsideIsLess = true,
    ExactHermite = false,
    QEFEigenTolerance = 0.1
};
dcFast.Generate();

int sdfBand = (int)Math.Ceiling(offsetDistance / classicCellSize) + 2;
var lSdf = new MeshSignedDistanceGrid(lBlock, classicCellSize) { ExactBandWidth = sdfBand };
lSdf.Compute();
AxisAlignedBox3d mcBounds = lBlock.CachedBounds;
mcBounds.Expand(offsetDistance + 2.0 * classicCellSize);
var mcOffset = new MarchingCubes {
    Implicit = new DenseGridTrilinearImplicit(lSdf),
    IsoValue = offsetDistance,
    Bounds = mcBounds,
    CubeSize = classicCellSize
};
mcOffset.Generate();
```
<!-- /snippet -->

For production closed offsets and CAD insets (`d = ±0.12` on an L-block of volume `2.880000`), pick between `gs.MeshOffset` (rounded convex edges + certified distance band `BandDeviation`) and `gs.MeshMiteredOffset` (exact offset half-spaces intersected/unioned in `ExactMeshBoolean`).

Experimental: `MeshMiteredOffset` needs `#pragma warning disable G3EXP005` (see the README).

<!-- snippet: Tutorial04BooleansAndOffsetsExample.cs#t04_certified_and_mitered_offsets -->
```csharp
var certifiedOffset = new MeshOffset(lBlock, offsetDistance) {
    RelativeCellSize = 0.35
};
bool certifiedOk = certifiedOffset.Compute();

#pragma warning disable G3EXP005
var miteredOutward = new MeshMiteredOffset {
    Mesh = lBlock,
    Mode = MeshMiteredOffset.OffsetModes.Outward,
    Distance = offsetDistance,
    MiterLimit = 4.0
};
bool outwardOk = miteredOutward.Compute();

var miteredInward = new MeshMiteredOffset {
    Mesh = lBlock,
    Mode = MeshMiteredOffset.OffsetModes.Inward,
    Distance = offsetDistance,
    MiterLimit = 4.0
};
bool inwardOk = miteredInward.Compute();
#pragma warning restore G3EXP005
```
<!-- /snippet -->

### Contouring Comparison (`Stepped Analytic Implicit`, `CellSize = 0.14`)

| Contours of Analytic Step (`H` = Symmetric Hausdorff) | Triangles | Corner Error at `(0.85, 1, 0.45)` | Symmetric Hausdorff | Clean & Crossing Free |
|---|---|---|---|---|
| `DualContouring` (`ExactHermite = false`, tol `0.1`) | `732` | `0.018867` | `0.046734` | Rounded/beveled step edges |
| `DualContouring` (`ExactHermite = true`, default) | `32` | `1.665e-16` | `0.002150` | `SelfIntersectionFree = true`, `""` |

- Enabling `ExactHermite = true` cuts triangles by `22.9x` (`32` vs. `732`), lowers global Hausdorff error by `21.7x`, and locks the 3-plane QEF vertex to machine epsilon (`1.665e-16`).

### Offset Comparison (`Creased L-Block`, `Input Volume = 2.880000`, `Distance = 0.12`)

| Method | Triangles | Volume | Certification & Surface Cleanliness |
|---|---|---|---|
| Classic `MeshSignedDistanceGrid` + `MarchingCubes` (`+0.12`) | `5,884` | `4.817165` | Uncertified; `"degenerate triangles"` |
| `gs.MeshOffset` (`+0.12`, `CellSize = 0.0420`) | `22,184` | `4.877976` | `BandCertified = true` (`BandDeviation = 0.020942`), `SelfIntersectionFree = true` |
| `gs.MeshMiteredOffset` (`Outward +0.12`) | `20` | `4.952064` | `RoundingClean = true`, `""`; planar mitered faces (`294x` fewer tris than MC) |
| `gs.MeshMiteredOffset` (`Inward -0.12`) | `20` | `1.430016` | `RoundingClean = true`, `""`; crisp inner corners preserved |

![Comparison of DualContouring ExactHermite, classic MarchingCubes SDF offset, certified MeshOffset, and feature-preserving MeshMiteredOffset](assets/t04-offset-mc-vs-mitered.png)

---

## See Also

- [Booleans & Surface Imprinting Guide](../booleans-and-imprint.md)
- [Contouring, Offset Surfaces, Lofting & TPMS Guide](../contouring-and-offsets.md)
- [Operations Guide & Master Index](../../OPERATIONS.md)
- ["Then and Now" Tutorials Index](README.md)
