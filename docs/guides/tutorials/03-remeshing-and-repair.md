# Tutorial 3 — Then and Now: Remeshing, Quality, Adaptive Sizing, and Repair

- **Original Gradientspace post (2018):** [Remeshing and Mesh Constraints](http://www.gradientspace.com/tutorials/2018/7/5/remeshing-and-constraints)
- **Compiled example:** [Tutorial03RemeshingAndRepairExample.cs](../../examples/Tutorial03RemeshingAndRepairExample.cs) (tested by `DocExamplesTests` and `Tutorial03Tests`)

> [!NOTE]
> The `"Classic 1.0.324"` rows below run the original `1.0.324` option settings (`MinTriangleQuality = 0`, `PreventSelfIntersections = false`, unconstrained `Remesher`, and `MeshAutoRepair` alone) using this library build. Where the fork adds guards or post-passes, those improvements are noted explicitly alongside their guarantees and limits.

In `1.0.324`, calling `Remesher` with `MinTriangleQuality = 0` and no feature constraints allowed vertices to drift off sharp creases, collapsed thin ribs, and left self-intersections. Likewise, `MeshAutoRepair` closed cracks and holes but left interpenetrating components and open triangle soups unclean. Today, `ApplySafePreset()`, `MeshConstraintUtil.PreserveBoundaryAndFeatures`, `RemeshSizing`, `RemeshQualityPass`, `RemeshCertificate`, `MeshRobustRepair`, and `MeshAlphaWrap` resolve or verify these steps deterministically.

---

## 1. Remeshing Safely: Constraints, Quality Pass, and Certificate

### Then (1.0.324 defaults)

Calling `Remesher` with `MinTriangleQuality = 0` and `PreventSelfIntersections = false` on a `340`-triangle procedural creased stepped plate (`CompareClassicVsSafeRemesh`, thin web thickness `0.8`, coarse target `1.2`) smooths edges across 90-degree corners, collapses the upright web, leaves `6` self-intersecting triangle pairs, drops the worst angle to `1.45` degrees, and reaches a two-sided Hausdorff distance near `3.38`:

<!-- snippet: Tutorial03RemeshingAndRepairExample.cs#t03-classic-remesh -->
```csharp
DMesh3 classic = new DMesh3(input);
var classicRemesh = new Remesher(classic);
classicRemesh.SetProjectionTarget(MeshProjectionTarget.Auto(input));
classicRemesh.SetTargetEdgeLength(targetEdge);
classicRemesh.MinTriangleQuality = 0;           // 1.0.324 default
classicRemesh.PreventSelfIntersections = false; // 1.0.324 default
classicRemesh.SeparateSweeps = false;           // 1.0.324: one walk over the edges
classicRemesh.KeepNarrowGaps = false;           // 1.0.324: collapse to the middle of the edge
classicRemesh.SmoothSpeedT = 0.5f;
for (int k = 0; k < 10; ++k)
    classicRemesh.BasicRemeshPass();
```
<!-- /snippet -->

### Now (Safe preset + `RemeshQualityPass` + `RemeshCertificate`)

The fork defaults already tighten `Remesher.MinTriangleQuality` to `0.2` (matching the quality threshold of `ApplySafePreset()`, while `PreventSelfIntersections` remains opt-in). Enabling `ApplySafePreset()`, `MaxDeviation = 0.16`, and `MeshConstraintUtil.PreserveBoundaryAndFeatures(..., 30.0)` keeps the vertical web sharp with `0` self-intersections across `778` triangles.

Running `RemeshQualityPass` (`TwoSided = true`) then applies `74` local operations (`714` triangles, `Status = Improved`), lifts the minimum angle from `8.39` to `29.98` degrees and the worst-1% angle from `15.48` to `30.84` degrees. `RemeshCertificate` checks the result (`Passed = true`, `WithinBand = true`, `Hausdorff <= 1.60e-5` both ways, no topology change):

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
| Classic `1.0.324` (`MinQuality=0`, no constraints) | `142` | `1.45°` | `1.76°` | `6` | `3.383` | `false` |
| Safe preset + constraints (`6` passes) | `778` | `8.39°` | `15.48°` | `0` | — | — |
| Safe + `RemeshQualityPass` (`TwoSided`) | `714` | `29.98°` | `30.84°` | `0` | `1.60e-5` | `true` (`WithinBand = true`) |

---

## 2. Adaptive Sizing (`RemeshSizing` + `RemesherPro`)

Uniform coarse remeshing applies a single edge target across curved domes and thin walls: on `CreatePlateWithFinAndBoss` (`174` triangles), a uniform target of `2.10` leaves `242` triangles and a two-sided Hausdorff distance of `0.7825` (exceeding a `0.50` band). Note that `FromCurvature`'s `maxDeviation` parameter sets a curvature-derived sizing target rather than an enforced error bound; pair it with `RemeshCertificate` to verify the actual result.

Combining `RemeshSizing.FromCurvature(maxDeviation: 0.09)` and `RemeshSizing.FromWallThickness(fraction: 0.90)` via `TargetEdgeLengthF` (passing `minEdgeLength: 0.48` directly to the sizing helpers while keeping global `SetTargetEdgeLength(2.10)` intact) concentrates triangles on high-curvature regions and thin walls:

<!-- snippet: Tutorial03RemeshingAndRepairExample.cs#t03-adaptive-sizing -->
```csharp
Func<Vector3d, double> byCurvature = RemeshSizing.FromCurvature(input, maxDeviation: maxCurveDev, minEdgeLength: minEdge);
Func<Vector3d, double> byWall = RemeshSizing.FromWallThickness(input, fraction: 0.90, minEdgeLength: minEdge);

DMesh3 adaptive = new DMesh3(input);
var aRemesh = new RemesherPro(adaptive);
aRemesh.SetProjectionTarget(MeshProjectionTarget.Auto(input));
aRemesh.SetTargetEdgeLength(coarseTarget);
aRemesh.TargetEdgeLengthF = (p) => {
    double lc = byCurvature != null ? byCurvature(p) : double.NaN;
    double lw = byWall != null ? byWall(p) : double.NaN;
    if (double.IsNaN(lc)) return lw;
    if (double.IsNaN(lw)) return lc;
    return Math.Min(lc, lw);
};
aRemesh.ApplySafePreset();
MeshConstraintUtil.PreserveBoundaryAndFeatures(aRemesh, creaseAngle: 30.0);
aRemesh.FastestRemesh(3);
```
<!-- /snippet -->

In `CompareUniformVsAdaptiveSizing`, the adaptive mesh uses `978` triangles (`0` self-intersections, `RemeshCertificate.Passed = true`) with regional mean edge lengths of `0.454` on the thin fin (`0.60` wall thickness), `0.891` on the spherical boss, and `1.658` on the flat underside, reducing two-sided Hausdorff distance `4.15x` from `0.7825` to `0.1884`.

![Tutorial 3: Remeshing Safeguards, Quality Pass, and Adaptive Sizing](assets/t03-remesh-safe-and-quality.png)

*Triangles with minimum angle below `15°` are highlighted in coral across panels 2–4; only `Safe + QualityPass` leaves `0` coral slivers.*

---

## 3. Repair Escalation (`MeshAutoRepair` -> `MeshRobustRepair` -> `MeshAlphaWrap`)

### Then vs. Now: From Hole Patching to Guaranteed Clean Solids

`MeshAutoRepair` handles simple cracks and flipped faces cleanly (`CreateCrackedFlippedBox`, `106` triangles, closes cleanly so `MeshRobustRepair` stops early at `ResultPath = Repair`). On overlapping cracked bars (`CreateBrokenAssembly`), however, `MeshAutoRepair` patches holes while leaving `128` self-intersecting pairs (`NotCleanReason = "self-intersections"`). `MeshRobustRepair` escalates to exact resolution (`ResultPath = ExactResolve`), producing a clean union with `0` self-intersections, `ResultVolumeIoU = 1.0000`, and `LostOutsideShare = 0.0000`:

<!-- snippet: Tutorial03RemeshingAndRepairExample.cs#t03-repair-then-and-now -->
```csharp
var autoRepair = new MeshAutoRepair(new DMesh3(assemblyInput));
if (!autoRepair.Apply())
    throw new InvalidOperationException("autoRepair failed.");
DMesh3 autoResult = autoRepair.Mesh;
int autoSelfIntersections = MeshRepairMetrics.SelfIntersections(autoResult);

var robust = new MeshRobustRepair(new DMesh3(assemblyInput)) {
    MeasureLostArea = true,
    MeasureResultVolumeIoU = true
};
if (!robust.Apply())
    throw new InvalidOperationException("robust failed: " + robust.ResultReason);
DMesh3 robustResult = robust.Mesh;
```
<!-- /snippet -->

### Volumetric Solidify and Alpha Wrap, as a Shell or Fitted (`MeshAlphaWrap.FitToInput`)

When an input cannot be closed by topology repair or resolved exactly — such as `CreateBrokenSoup`, an unwelded open channel with an internal box baffle where `MeshAutoRepair` leaves `151` self-intersecting pairs — `MeshRobustRepair` (`SolidifyResolution = 32`) escalates to `ResultPath = Solidify`, producing a clean closed solid of `714` triangles (`LostOutsideShare = 0.0000`, without a Hausdorff distance bound). The grid fills the open channel. The example keeps that result with `WrapInput = None`; by default `MeshRobustRepair` notices the filled space and returns an alpha wrap of the file, in which the channel is open ([repair guide](../repair-and-wrapping.md)).

For inputs where a provably enclosing surface is preferred over volumetric grid contouring, `MeshAlphaWrap` builds a closed manifold wrap strictly outside the input (`1,088` triangles at `Alpha = 0.6579`, `Offset = 0.0658`). For the model itself instead of a shell around it, set `FitToInput = true`: the surface moves onto the input and is refined at inner corners (`1,364` clean triangles; the mean distance to the input falls from `0.114` to `0.021`, and what is left lies over the gaps the ball does not enter):

<!-- snippet: Tutorial03RemeshingAndRepairExample.cs#t03-alpha-wrap-fit -->
```csharp
double diag = soupInput.CachedBounds.DiagonalLength;
var wrapRawOp = new MeshAlphaWrap(soupInput) {
    Alpha = diag / 18.0,
    Offset = diag / 180.0
};
if (!wrapRawOp.Compute() || wrapRawOp.Result == null)
    throw new InvalidOperationException("wrapRawOp failed: " + wrapRawOp.Status + " " + wrapRawOp.Error);

var wrapFitOp = new MeshAlphaWrap(soupInput) {
    Alpha = diag / 18.0,
    Offset = diag / 180.0,
    FitToInput = true
};
if (!wrapFitOp.Compute() || wrapFitOp.Result == null)
    throw new InvalidOperationException("wrapFitOp failed: " + wrapFitOp.Status + " " + wrapFitOp.Error);
```
<!-- /snippet -->

| Case (`CompareRepairEscalation`) | `MeshAutoRepair` outcome | Escalated route | Triangles / Clean reason | Key metric |
|---|---|---|---|---|
| Cracked + flipped box (`106` tris) | Closed (`IsClosed = true`) | `ResultPaths.Repair` | Clean (`""`) | Input preserved |
| Overlapping cracked bars | Closed, **`128` SI** (`"self-intersections"`) | `ResultPaths.ExactResolve` | `0` SI, clean (`""`) | `IoU = 1.0000` |
| Unwelded open CAD soup | **`151` SI** (`"self-intersections"`) | `ResultPaths.Solidify` | `714` tris, clean (`""`) | `LostOutside = 0.0000` |
| Same soup + `MeshAlphaWrap` | **`151` SI** (`"self-intersections"`) | `FitToInput = true` | `1,364` tris, clean (`""`) | mean distance `0.114` to `0.021` |

> [!NOTE]
> `MeshAlphaWrap` also works directly on disconnected point clouds, and `MeshRobustRepair` exposes `AlphaWrapSharpFeatures` (plus `AlphaWrapSharpFeaturesOnSoups` via unoriented varifolds) when the alpha-wrap fallback runs on sharp mechanical parts. Both `MeshRobustRepair` and `MeshAlphaWrap` preserve exact behavior under `2^k` coordinate scaling.

![Tutorial 3: Repair Escalation Ladder and Snapped Alpha Wrap](assets/t03-repair-escalation.png)

---

## Related Guides and Examples

- [Tutorial 2 — Mesh Simplification (`Reducer`, `PartitionedReducer`, `MeshEnvelope`)](02-mesh-simplification.md)
- [Remeshing, Simplification & Deformation](../remeshing-and-deformation.md)
- [Repair, Solidify & Alpha Wrapping](../repair-and-wrapping.md)
- [Operations Guide & Master Index](../../OPERATIONS.md)
