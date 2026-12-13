# Tutorial 3 — Then and Now: Remeshing, Quality, Adaptive Sizing, and Repair

- **Original Gradientspace post (2018):** [Remeshing and Mesh Constraints](http://www.gradientspace.com/tutorials/2018/7/5/remeshing-and-constraints)
- **Compiled example:** [Tutorial03RemeshingAndRepairExample.cs](../../examples/Tutorial03RemeshingAndRepairExample.cs) (tested by `DocExamplesTests.Tutorial03RemeshingAndRepairExample_RunsOldAndNewRoutesAndVerifiesDifferences` and `Tutorial03Tests`)

In the original library (`1.0.324`), running `Remesher` with `MinTriangleQuality = 0` and no feature constraints allowed vertices to drift off sharp creases, collapsed thin ribs, and left self-intersections. Similarly, `MeshAutoRepair` patched local holes but left interpenetrating components and open triangle soups unclean. Today, `ApplySafePreset()`, `MeshConstraintUtil.PreserveBoundaryAndFeatures`, `RemeshSizing`, `RemeshQualityPass`, `RemeshCertificate`, `MeshRobustRepair`, and `MeshAlphaWrap` resolve every step deterministically with clean topological and Hausdorff guarantees.

---

## 1. Remeshing Safely: Constraints, Quality Pass, and Certificate

### Then (1.0.324 defaults)

Calling `Remesher` with `MinTriangleQuality = 0` and `PreventSelfIntersections = false` on a `340`-triangle procedural creased stepped plate (`CompareClassicVsSafeRemesh`, thin web thickness `0.8`, coarse target `1.15`) smooths edges across 90-degree corners, collapses the upright web, leaves `4` self-intersecting triangle pairs, drops the worst angle to `0.98` degrees, and reaches a two-sided Hausdorff distance of `3.2239`:

<!-- snippet: Tutorial03RemeshingAndRepairExample.cs#t03-classic-remesh -->
```csharp
DMesh3 classic = new DMesh3(input);
var classicRemesh = new Remesher(classic);
classicRemesh.SetProjectionTarget(MeshProjectionTarget.Auto(input));
classicRemesh.SetTargetEdgeLength(targetEdge);
classicRemesh.MinTriangleQuality = 0;           // 1.0.324 default
classicRemesh.PreventSelfIntersections = false; // 1.0.324 default
classicRemesh.SmoothSpeedT = 0.5f;
for (int k = 0; k < 10; ++k)
    classicRemesh.BasicRemeshPass();
```
<!-- /snippet -->

### Now (Safe preset + `RemeshQualityPass` + `RemeshCertificate`)

Notice the fork defaults have already changed safely (`Remesher.MinTriangleQuality` defaults to `0.2`, matching `ApplySafePreset()` without forcing `PreventSelfIntersections = true` by default). Enabling `ApplySafePreset()`, `MaxDeviation = 0.16`, and `MeshConstraintUtil.PreserveBoundaryAndFeatures(..., 30.0)` preserves the vertical web with `0` self-intersections (`746` triangles). Running `RemeshQualityPass` (`TwoSided = true`) applies `85` local operations (`702` triangles), lifts the minimum angle from `1.31` to `6.85` degrees and the worst-1% angle from `8.69` to `29.97` degrees, and `RemeshCertificate` certifies `Passed = true` and `WithinBand = true` (`Hausdorff <= 1.60e-5` both ways, `1,956 ms` total):

<!-- snippet: Tutorial03RemeshingAndRepairExample.cs#t03-safe-remesh-quality -->
```csharp
DMesh3 safeMesh = new DMesh3(input);
var safeRemesh = new Remesher(safeMesh);
safeRemesh.SetProjectionTarget(MeshProjectionTarget.Auto(input));
safeRemesh.SetTargetEdgeLength(0.85 * scale);
safeRemesh.ApplySafePreset();
safeRemesh.MaxDeviation = band;
MeshConstraintUtil.PreserveBoundaryAndFeatures(safeRemesh, creaseAngle: 30.0);
safeRemesh.SmoothSpeedT = 0.5f;
for (int k = 0; k < 6; ++k)
    safeRemesh.BasicRemeshPass();

DMesh3 qualityMesh = new DMesh3(safeMesh);
var qPass = new RemeshQualityPass(qualityMesh, input) {
    MaxDeviation = band,
    TwoSided = true,
    TargetMinAngleDegrees = 30.0,
    CreaseAngleDegrees = 30.0,
    Constraints = safeRemesh.Constraints
};
RemeshQualityResult qRes = qPass.Compute();
RemeshCertificate cert = RemeshCertificate.Compute(input, qualityMesh, maxDeviation: band);
```
<!-- /snippet -->

| Route (`CompareClassicVsSafeRemesh`) | Triangles | Worst Angle | Worst 1% Angle | Self-Intersections | Max Hausdorff | Certificate `Passed` |
|---|---|---|---|---|---|---|
| Input creased stepped plate | `340` | — | — | `0` | `0` | — |
| Classic `1.0.324` (`MinQuality=0`, no constraints) | `134` | `0.98°` | `13.52°` | `4` | `3.2239` | `false` |
| Safe preset + constraints (`6` passes) | `746` | `1.31°` | `8.69°` | `0` | — | — |
| Safe + `RemeshQualityPass` (`TwoSided`) | `702` | `6.85°` | `29.97°` | `0` | `1.60e-5` | `true` (`WithinBand = true`) |

---

## 2. Adaptive Sizing (`RemeshSizing` + `RemesherPro`)

Uniform coarse remeshing forces a global edge length across curved domes and thin walls: on `CreatePlateWithFinAndBoss` (`174` triangles), a uniform target of `2.10` leaves `242` triangles and a two-sided Hausdorff error of `0.7825` (exceeding a `0.50` band). Combining `RemeshSizing.FromCurvature(maxDeviation: 0.09)` and `RemeshSizing.FromWallThickness(fraction: 0.90)` via `TargetEdgeLengthF` (using `minEdgeLength: 0.48` on the sizing fields while leaving global `SetTargetEdgeLength(2.10)` untouched) concentrates refinement where curvature is high or walls are thin:

<!-- snippet: Tutorial03RemeshingAndRepairExample.cs#t03-adaptive-sizing -->
```csharp
Func<Vector3d, double> byCurvature = RemeshSizing.FromCurvature(input, maxDeviation: maxCurveDev, minEdgeLength: minEdge);
Func<Vector3d, double> byWall = RemeshSizing.FromWallThickness(input, fraction: 0.90, minEdgeLength: minEdge);

DMesh3 adaptive = new DMesh3(input);
var aRemesh = new RemesherPro(adaptive);
aRemesh.SetProjectionTarget(MeshProjectionTarget.Auto(input));
aRemesh.SetTargetEdgeLength(coarseTarget);
aRemesh.TargetEdgeLengthF = (p) => {
    double lc = byCurvature(p);
    double lw = byWall(p);
    if (double.IsNaN(lc)) return lw;
    if (double.IsNaN(lw)) return lc;
    return Math.Min(lc, lw);
};
aRemesh.ApplySafePreset();
MeshConstraintUtil.PreserveBoundaryAndFeatures(aRemesh, creaseAngle: 30.0);
aRemesh.FastestRemesh(3);
```
<!-- /snippet -->

In `CompareUniformVsAdaptiveSizing`, the adaptive mesh finishes in `1,836 ms` (`1,000` triangles, `0` self-intersections, `RemeshCertificate.Passed = true`) with regional mean edge lengths of `0.450` on the thin fin (`0.60` wall thickness), `0.854` on the spherical boss, and `1.677` on the flat underside, cutting Hausdorff error `4.15x` from `0.7825` down to `0.1885`.

![Tutorial 3: Remeshing Safeguards, Quality Pass, and Adaptive Sizing](assets/t03-remesh-safe-and-quality.png)

---

## 3. Repair Escalation (`MeshAutoRepair` -> `MeshRobustRepair` -> `MeshAlphaWrap`)

### Then vs. Now: From Hole Patching to Guaranteed Clean Solids

`MeshAutoRepair` handles simple cracks and flipped faces cleanly (`CreateCrackedFlippedBox`, `106` triangles, closes cleanly and causes `MeshRobustRepair` to stop early at `ResultPath = Repair`), because `AutoRepair` preserves input triangles when possible. However, on overlapping cracked bars (`CreateBrokenAssembly`) `MeshAutoRepair` closes the holes while leaving `128` self-intersecting pairs (`NotCleanReason = "self-intersections"`). Running `MeshRobustRepair` automatically invokes `ExactResolve` (`ResultPath = ExactResolve`), producing a sharp, clean union with `0` self-intersections, `ResultVolumeIoU = 1.0000`, and `LostOutsideShare = 0.0000`:

<!-- snippet: Tutorial03RemeshingAndRepairExample.cs#t03-repair-then-and-now -->
```csharp
var autoRepair = new MeshAutoRepair(new DMesh3(assemblyInput));
autoRepair.Apply();
DMesh3 autoResult = autoRepair.Mesh;
int autoSelfIntersections = MeshRepairMetrics.SelfIntersections(autoResult);

var robust = new MeshRobustRepair(new DMesh3(assemblyInput)) {
    MeasureLostArea = true,
    MeasureResultVolumeIoU = true
};
robust.Apply();
DMesh3 robustResult = robust.Mesh;
```
<!-- /snippet -->

### Volumetric Solidify and Snapped Alpha Wrap (`MeshAlphaWrap.SnapToInput`)

When an input cannot be closed by topology repair or resolved exactly — such as `CreateBrokenSoup`, an unwelded open channel with an internal baffle where `MeshAutoRepair` leaves `151` self-intersecting pairs — `MeshRobustRepair` escalates automatically to `ResultPath = Solidify` (`714` clean triangles, `LostOutsideShare = 0.0000`). Alternatively, `MeshAlphaWrap` encloses any soup or point set in a watertight manifold offset hull (`1,088` triangles at `Alpha = 0.6579`, `Offset = 0.0658`), and opt-in `SnapToInput = true` projects `79.49%` of wrap vertices tightly onto input triangles (`HausdorffUpper = 1.3559` over the bridged channel, `NotCleanReason = ""`, worst angle `0.12` degrees):

<!-- snippet: Tutorial03RemeshingAndRepairExample.cs#t03-alpha-wrap-snap -->
```csharp
double diag = soupInput.CachedBounds.DiagonalLength;
var wrapRawOp = new MeshAlphaWrap(soupInput) {
    Alpha = diag / 18.0,
    Offset = diag / 180.0,
    SnapToInput = false
};
wrapRawOp.Compute();

var wrapSnapOp = new MeshAlphaWrap(soupInput) {
    Alpha = diag / 18.0,
    Offset = diag / 180.0,
    SnapToInput = true
};
wrapSnapOp.Compute();
```
<!-- /snippet -->

| Case (`CompareRepairEscalation`) | `MeshAutoRepair` outcome | Escalated route | Triangles / Clean reason | Key metric |
|---|---|---|---|---|
| Cracked + flipped box (`106` tris) | Closed (`IsClosed = true`) | `ResultPaths.Repair` | Clean (`""`) | Input preserved |
| Overlapping cracked bars | Closed, **`128` SI** (`"self-intersections"`) | `ResultPaths.ExactResolve` | `0` SI, clean (`""`) | `IoU = 1.0000` |
| Unwelded open CAD soup | **`151` SI** (`"self-intersections"`) | `ResultPaths.Solidify` | `714` tris, clean (`""`) | `LostOutside = 0.0000` |
| Same soup + `MeshAlphaWrap` (`Snap`) | **`151` SI** (`"self-intersections"`) | `SnapToInput = true` | `1,088` tris, clean (`""`) | `79.49%` snapped, `H <= 1.3559` |

> [!NOTE]
> `MeshAlphaWrap` supports `SnapToInput = true` to trade offset clearance for sub-alpha accuracy across flat patches, and `MeshRobustRepair` offers `AlphaWrapSharpFeatures` (and `AlphaWrapSharpFeaturesOnSoups` via unoriented varifolds) when falling back to wrapping sharp mechanical parts. Both operations work natively in double precision across `2^k`-scaled scenes.

![Tutorial 3: Repair Escalation Ladder and Snapped Alpha Wrap](assets/t03-repair-escalation.png)

---

## Related Guides and Examples

- [Tutorial 2 — Mesh Simplification (`Reducer`, `PartitionedReducer`, `MeshEnvelope`)](02-mesh-simplification.md)
- [Remeshing, Simplification & Deformation](../remeshing-and-deformation.md)
- [Repair, Solidify & Alpha Wrapping](../repair-and-wrapping.md)
- [Operations Guide & Master Index](../../OPERATIONS.md)
