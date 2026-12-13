# Tutorial 2 — Then and Now: Mesh Simplification (`Reducer`, `PartitionedReducer`, `MeshEnvelope`)

- **Original Gradientspace post (2017):** [Mesh Simplification with Reducer class](http://www.gradientspace.com/tutorials/2017/8/30/mesh-simplification)
- **Compiled example:** [Tutorial02MeshSimplificationExample.cs](../../examples/Tutorial02MeshSimplificationExample.cs) (tested by `DocExamplesTests.Tutorial02MeshSimplificationExample_RunsOldAndNewRoutesAndVerifiesDifferences`)
- **Related guides:** [Remeshing & Deformation](../remeshing-and-deformation.md), [UPSTREAM_CHANGES.md](../../UPSTREAM_CHANGES.md), [BOUNDED_SIMPLIFICATION.md](../../design/BOUNDED_SIMPLIFICATION.md)

The 2017 Gradientspace tutorial introduced `Reducer`, Garland–Heckbert Quadric Error Metric (QEM) edge-collapse simplification in place, along with `MeshConstraints` for pinning boundaries and `DMesh3.CheckValidity()` for sanity checking. That core API still compiles unchanged in this fork.

Comparing the classic 1.0.324 call pattern against the current fork routes on identical procedural inputs shows how regularized, bounds-centered quadrics, boundary/fold-over guards, certified one-sided and two-sided Hausdorff bounds, exact self-intersection filtering, and `PartitionedReducer` change the guarantees.

---

## 1. UTM Coordinates and Boundary Preservation

In `1.0.324`, `Reducer` accumulated plane quadrics in world coordinates without regularization and collapsed boundary midpoints freely unless `MeshConstraints` pinned them. In this fork, `Reducer` centers quadrics at `quadricOrigin` (the bounds center), adds scale-relative `QuadricRegularization` (`1e-6`), pins boundary vertices by default (`PreserveBoundaryShape = true`), and guards against absorbed normal flips (`PreventFoldOver = true`).

```csharp
var utm = Tutorial02MeshSimplificationExample.InspectClassicVsUtmAndBoundary();
```

| Check | Input | Classic / Unguarded Route | Fork Default Route |
|---|---|---|---|
| Radius-`1 m` sphere at `(500000, 5000000, 30)` | `2,700` tris | `500` tris at origin | `500` tris at UTM; symmetric Hausdorff to origin `< 0.02` (`CheckValidity = true`, `NotCleanReason = ""`) |
| Open `[0, 1]^2` bumped plate (`8 x 8` grid) | `128` tris | `PreserveBoundaryShape = false, PreventFoldOver = false`: `32` tris, boundary drift `> 0.25 m` | `32` tris, max boundary drift `< 1e-12 m` (border preserved) |

---

## 2. Certified Deviation Bounds: One-Sided `MaxDeviation` vs. `MaxDeviationTwoSided` and `MeshEnvelope`

Quadric error (`ReduceToMaxQuadricError`) is a squared distance weighted by triangle area, not a geometric distance guarantee. Setting `MaxDeviation` switches on certified `TriangleDeviationBounds` so every point of the reduced mesh stays within `MaxDeviation` of the input. However, one-sided bounds still allow narrow spikes or thin rims to be clipped away; enabling `MaxDeviationTwoSided = true` certifies both directions of the Hausdorff distance. `gs.MeshEnvelope` provides an independent exact prism-union containment check (`0.8 * eps` normal, `0.554 * eps` sideways).

```csharp
var dev = Tutorial02MeshSimplificationExample.CompareOneSidedVsTwoSidedDeviation(maxDeviation: 0.05);
```

| Route (`CreateSpikedBox`, `22` tris, `MaxZ = 1.5`, `MaxDeviation = 0.05`) | Reduced Tris | `MaxZ` | Result → Input (`MeshHausdorffDistance`) | Input → Result (`MeshHausdorffDistance`) | `MeshEnvelope.ContainsTriangle` |
|---|---|---|---|---|---|
| `MaxDeviation = 0.05, MaxDeviationTwoSided = false` | `14` | `< 1.01` (spike clipped) | `<= 0.05` | `0.50` (violates `0.05`!) | `14 / 14` inside |
| `MaxDeviation = 0.05, MaxDeviationTwoSided = true` | `20` | `1.50` (spike kept) | `<= 0.05` | `<= 0.05` | `20 / 20` inside |

---

## 3. Exact Self-Intersection Guard (`PreventSelfIntersections`)

On thin-walled or concave geometry, unconstrained QEM collapses can pull one wall through an adjacent sheet. Setting `PreventSelfIntersections = true` runs `TriangleTriangleFilter` in front of exact triangle-triangle intersection checks (including coplanar and touching boxes) and skips any collapse that would introduce a crossing.

```csharp
var si = Tutorial02MeshSimplificationExample.CompareSelfIntersectionGuard();
```

On `CreateThinGapUChannel()` (`92` tris, `0.02` gap with interlocking inner lips) reduced to `36` triangles:

| Option | Reduced Tris | `MeshRobustRepair.NotCleanReason(..., checkSelfIntersections: true)` |
|---|---|---|
| `PreventSelfIntersections = false, PreventFoldOver = false` | `36` | `"self-intersections"` |
| `PreventSelfIntersections = true` | `36` | `""` (clean) |

---

## 4. Scaling Up with `PartitionedReducer`

For meshes above `MinTriangles` (`20,000` by default) with `PreventSelfIntersections = true`, `gs.PartitionedReducer` splits the mesh into `8` fixed slabs, reduces each slab in parallel, and finishes with a final pass. Unlike a thread-scheduled queue, `PartitionedReducer` produces the exact same output for `MaxThreads = 1` and `MaxThreads = 0` (multi-core), though its slab cuts mean its output differs slightly from serial `Reducer`.

```csharp
var part = Tutorial02MeshSimplificationExample.CompareSerialVsPartitionedReducer(
    edgeVertices: 44, maxQuadricError: 1e-6, warmupRuns: 1, timedRuns: 3);
```

Measured on `CreateSphere(44)` (`22,188` tris) with `PreventSelfIntersections = true` and `maxQuadricError = 1e-6` (`UsedPartition = true`, `NotCleanReason = ""`). Wall times below were measured on a 2-vCPU Linux VM (`.NET 10.0.15`, `Release`) and are machine- and thread-count-dependent, while triangle counts and `0` bit mismatches between `MaxThreads = 1` and `MaxThreads = 0` are deterministic:

| Route | Reduced Tris | `MaxThreads = 1` vs `0` Bit Mismatches | Wall Time (2-vCPU Linux, machine-dependent) |
|---|---|---|---|
| Serial `Reducer.ReduceToMaxQuadricError(1e-6)` | `940` | — | `~358 ms` |
| `PartitionedReducer` (`MaxThreads = 1`) | `970` | `0` (reference) | `~420 ms` |
| `PartitionedReducer` (`MaxThreads = 0`) | `970` | `0` | `~312 ms` |
