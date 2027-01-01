# Tutorial 2 — Then and Now: Mesh Simplification (`Reducer`, `PartitionedReducer`, `MeshEnvelope`)

- **Original Gradientspace post (2017):** [Mesh Simplification with Reducer class](http://www.gradientspace.com/tutorials/2017/8/30/mesh-simplification)
- **Compiled example:** [Tutorial02MeshSimplificationExample.cs](../../examples/Tutorial02MeshSimplificationExample.cs) (tested by `DocExamplesTests.Tutorial02MeshSimplificationExample_RunsOldAndNewRoutesAndVerifiesDifferences`)
- **Related guides:** [Remeshing & Deformation](../remeshing-and-deformation.md), [UPSTREAM_CHANGES.md](../../UPSTREAM_CHANGES.md), [BOUNDED_SIMPLIFICATION.md][o1]

The 2017 Gradientspace tutorial covers `Reducer`, Garland–Heckbert Quadric Error Metric (QEM) edge-collapse simplification in place, `MeshConstraints` for pinning boundaries, and `DMesh3.CheckValidity()` for sanity checking. That core API still compiles unchanged in this fork.

Throughout this tutorial, the **"classic pattern"** rows run those `1.0.324` call patterns **on the current library** (not against `1.0.324` binaries), side by side with the newer routes added in this fork. Comparing both on identical procedural inputs shows how regularized, bounds-centered quadrics, boundary/fold-over guards, certified one-sided and two-sided Hausdorff bounds, exact self-intersection filtering, and `PartitionedReducer` change the guarantees.

---

## 1. UTM Coordinates and Boundary Preservation

As recorded in [UPSTREAM_CHANGES.md](../../UPSTREAM_CHANGES.md), `1.0.324` accumulated plane quadrics in world coordinates without regularization and collapsed boundary midpoints freely unless `MeshConstraints` pinned them. In this fork, `Reducer` centers quadrics at `quadricOrigin` (the bounds center), adds a scale-relative regularization (`1e-6`), pins boundary vertices by default (`PreserveBoundaryShape = true`), and guards against absorbed normal flips (`PreventFoldOver = true`).

<!-- snippet: Tutorial02MeshSimplificationExample.cs#utm-and-boundary -->
```csharp
DMesh3 originSphere = CreateSphere(16, Vector3d.Zero);
DMesh3 utmSphere = CreateSphere(16, UtmOffset);
int inputTris = originSphere.TriangleCount;

new Reducer(originSphere).ReduceToTriangleCount(500);
new Reducer(utmSphere).ReduceToTriangleCount(500);

var shiftedBack = new DMesh3(utmSphere);
MeshTransforms.Translate(shiftedBack, -UtmOffset);
var hd = new MeshHausdorffDistance(originSphere, shiftedBack) { Symmetric = true };
hd.Compute();
double utmHausdorff = hd.UpperBound;

DMesh3 plateNoGuard = CreateBumpedOpenPlate(8);
int plateInTris = plateNoGuard.TriangleCount;
var rNoGuard = new Reducer(plateNoGuard) {
    PreserveBoundaryShape = false,
    PreventFoldOver = false,
    KeepShape = false
};
rNoGuard.ReduceToTriangleCount(32);

DMesh3 plateDefault = CreateBumpedOpenPlate(8);
var rDefault = new Reducer(plateDefault);
rDefault.ReduceToTriangleCount(32);
```
<!-- /snippet -->

In the comparison below, the UTM row shows that running `Reducer` at `(500000, 5000000, 30)` on the current library matches the origin result (`500` triangles, symmetric Hausdorff `< 0.02`), while the boundary row approximates `1.0.324` behavior on the current library by setting `PreserveBoundaryShape = false`, `PreventFoldOver = false` and `KeepShape = false` (the count before the shape):

| Check | Input | Classic Pattern (on current library) | Fork Default Route |
|---|---|---|---|
| Radius-`1` sphere at `(500000, 5000000, 30)` | `2,700` tris | `500` tris at origin | `500` tris at UTM; matches origin within Hausdorff `< 0.02` (`CheckValidity = true`, `NotCleanReason = ""`) |
| Open `[0, 1]^2` bumped plate (`8 x 8` grid) | `128` tris | Approximated via `PreserveBoundaryShape = false, PreventFoldOver = false, KeepShape = false`: `32` tris, boundary drift about `0.25` (`> 0.25`) | `32` tris, max boundary drift `< 1e-12` (border preserved) |

---

## 2. Certified Deviation Bounds: One-Sided `MaxDeviation` vs. `MaxDeviationTwoSided` and `MeshEnvelope`

Quadric error (`ReduceToMaxQuadricError`) is a squared distance weighted by triangle area, not a geometric distance guarantee. Setting `MaxDeviation` switches on certified `TriangleDeviationBounds` so every point of the reduced mesh stays within `MaxDeviation` of the input. However, one-sided bounds still allow narrow spikes or thin rims to be clipped away; `MaxDeviationTwoSided` (on by default) certifies both directions of the Hausdorff distance. `gs.MeshEnvelope` provides an independent exact prism-union containment check (`0.8 * eps` normal, `0.554 * eps` sideways).

<!-- snippet: Tutorial02MeshSimplificationExample.cs#deviation-bounds -->
```csharp
DMesh3 input = CreateSpikedBox();
double inMaxZ = input.CachedBounds.Max.z;

DMesh3 oneSided = new DMesh3(input);
new Reducer(oneSided) {
    MaxDeviation = maxDeviation,
    MaxDeviationTwoSided = false
}.ReduceToTriangleCount(12);

DMesh3 twoSided = new DMesh3(input);
new Reducer(twoSided) {
    MaxDeviation = maxDeviation,
    MaxDeviationTwoSided = true
}.ReduceToTriangleCount(12);
```
<!-- /snippet -->

| Route (`CreateSpikedBox`, `22` tris, `MaxZ = 1.5`, `MaxDeviation = 0.05`) | Reduced Tris | `MaxZ` | Result → Input (`MeshHausdorffDistance`) | Input → Result (`MeshHausdorffDistance`) | `MeshEnvelope.ContainsTriangle` |
|---|---|---|---|---|---|
| `MaxDeviation = 0.05, MaxDeviationTwoSided = false` | `14` | `< 1.01` (spike clipped) | `<= 0.05` | `0.50` (violates `0.05`!) | `14 / 14` inside |
| `MaxDeviation = 0.05, MaxDeviationTwoSided = true` | `20` | `1.50` (spike kept) | `<= 0.05` | `<= 0.05` | `20 / 20` inside |

---

## 3. Exact Self-Intersection Guard (`PreventSelfIntersections`)

On thin-walled or concave geometry, unconstrained QEM collapses can pull one wall through an adjacent sheet. Setting `PreventSelfIntersections = true` runs `TriangleTriangleFilter` in front of exact triangle-triangle intersection checks (including coplanar and touching boxes) and skips any collapse that would introduce a crossing. Without it, the `Reducer` checks its result and repeats the reduction with the option only where crossings appear (`CheckSelfIntersections`, on by default; switched off below to show the unchecked result). `KeepShape = false` lets both reach the 36 triangles; by default the shape comes before the count.

<!-- snippet: Tutorial02MeshSimplificationExample.cs#self-intersection-guard -->
```csharp
DMesh3 input = CreateThinGapUChannel();

DMesh3 unsafeMesh = new DMesh3(input);
new Reducer(unsafeMesh) {
    PreventSelfIntersections = false, CheckSelfIntersections = false, KeepShape = false,
    PreventFoldOver = false
}.ReduceToTriangleCount(36);

DMesh3 safeMesh = new DMesh3(input);
new Reducer(safeMesh) {
    PreventSelfIntersections = true, KeepShape = false
}.ReduceToTriangleCount(36);
```
<!-- /snippet -->

On `CreateThinGapUChannel()` (`92` tris, `0.02` gap with interlocking inner lips) reduced to `36` triangles:

| Option | Reduced Tris | `MeshRobustRepair.NotCleanReason(..., checkSelfIntersections: true)` |
|---|---|---|
| `CheckSelfIntersections = false, PreventFoldOver = false` | `36` | `"self-intersections"` |
| `PreventSelfIntersections = true` | `36` | `""` (clean) |

![Certified two-sided deviation and exact self-intersection guard](assets/t02-deviation-and-self-intersection.png)

---

## 4. Scaling Up with `PartitionedReducer`

For meshes with at least `MinTriangles` triangles (`20,000` by default, provided the slabs can be kept apart; otherwise it falls back to serial `Reducer`), `gs.PartitionedReducer` splits the mesh into `8` fixed slabs, reduces each slab in parallel, and finishes with a final pass. In practice this pays off when expensive guards such as `PreventSelfIntersections = true` are enabled. Because the slab count (`Slabs = 8`) is a constant independent of core count, `PartitionedReducer` produces the exact same output bit for bit for `MaxThreads = 1` and `MaxThreads = 0`, though its slab cuts mean its output differs slightly from serial `Reducer`.

<!-- snippet: Tutorial02MeshSimplificationExample.cs#partitioned-reducer -->
```csharp
serialOut = new DMesh3(input);
sw.Restart();
new Reducer(serialOut) { PreventSelfIntersections = true }.ReduceToMaxQuadricError(maxQuadricError);
double sMs = sw.Elapsed.TotalMilliseconds;

var pr1 = new PartitionedReducer {
    MaxThreads = 1,
    Configure = r => { r.PreventSelfIntersections = true; }
};
sw.Restart();
partSerialOut = pr1.Reduce(input, maxQuadricError);
double p1Ms = sw.Elapsed.TotalMilliseconds;

var prN = new PartitionedReducer {
    MaxThreads = 0,
    Configure = r => { r.PreventSelfIntersections = true; }
};
sw.Restart();
partParOut = prN.Reduce(input, maxQuadricError);
double pNMs = sw.Elapsed.TotalMilliseconds;
usedPartition = prN.UsedPartition;
```
<!-- /snippet -->

Measured on `CreateSphere(44)` (`22,188` tris) with `PreventSelfIntersections = true` and `maxQuadricError = 1e-6` (`UsedPartition = true`, `NotCleanReason = ""`). Wall times below are `1` warmup run plus the median of `3` timed runs on a 2-vCPU Linux VM (`.NET 10.0.15`, `Release`); wall times and parallel gain vary by machine and core count, while triangle counts and `0` bit mismatches between `MaxThreads = 1` and `MaxThreads = 0` are deterministic:

| Route | Reduced Tris | `MaxThreads = 1` vs `0` Bit Mismatches | Median Wall Time (1 warmup + 3 timed, 2-vCPU Linux, machine-dependent) |
|---|---|---|---|
| Serial `Reducer.ReduceToMaxQuadricError(1e-6)` | `940` | — | `~358 ms` |
| `PartitionedReducer` (`MaxThreads = 1`) | `970` | `0` (reference) | `~420 ms` |
| `PartitionedReducer` (`MaxThreads = 0`) | `970` | `0` | `~312 ms` |

<!-- Removed documents, at an earlier commit -->
[o1]: https://github.com/HarmenGrosseDeters/geometry3Sharp/blob/f30fc4b172493fbbe0a9ee4e6cbbd556a96aa0eb/docs/design/BOUNDED_SIMPLIFICATION.md
