# Simplification, quads and subdivision reference

Settings, statuses and measured limits. Back to the [task page](remeshing-and-deformation.md).

---

## Mesh Simplification (`Reducer`, `PartitionedReducer`, `MeshEnvelope`)

- **Namespace & classes:** `g3.Reducer`, `gs.PartitionedReducer`, `gs.MeshEnvelope`
- **Input / mutability:** `Reducer` modifies `DMesh3` in place. `PartitionedReducer` returns a new simplified mesh without attributes.
- **NaN or infinite coordinates:** `Reducer` reduces around such vertices and reports how many it found in `NonFiniteVertices`; check it, the mesh is not usable as it is.
- **The shape comes before the count (`KeepShape`, default on):** `ReduceToTriangleCount` and `ReduceToVertexCount` compare the result with the input. If it is more than 2 % of the diagonal of its box away at a measured place, or the volume of its closed parts changed by more than 5 % together or 25 % in one larger part, the input is reduced again with limits on both, down to the count or as far as the limits allow. Every other result is that of the plain reduction, bit for bit. `ShapeStatus` says `Kept`, `KeptByRepeat`, `Lost` (no limit helped: the result is the closest one that was found) or `NotChecked`.
  - **When you need the exact count** (eg a level of detail with a fixed budget), set `KeepShape = false`, also in `SolidSimplifyFacadeOptions`: the count comes first, whatever happens to the shape.
  - Up to 6,000 points of each mesh are measured, and then the whole surface, but on large meshes that can end early, so a small spot can be missed there. The limit of 25 % holds for each solid closed part whose box has at least a tenth of the diagonal of the whole one: a smaller or very thin part can lose more, also all of its volume. Each reduction is compared with the mesh it starts from, so a chain of them can move further than 2 %. For a certified limit set `MaxDeviation`.
  - A repeat is several times slower than the plain reduction. The check itself needs a copy of the mesh in memory and mostly 5 to 30 % more time on large meshes, more on small ones.
  - `NotChecked`: the other `ReduceTo...` methods, with `MaxDeviation`, with a projection target (also of a constraint), subclasses, a non-finite coordinate, a cancel, and extents below 2^-300 or above 2^300.
- **How far off the result is:** `TargetReached` is false if a triangle or vertex count could not be reached: it was too small for the shape (`KeepShape`), or some parts can't have fewer triangles (a closed part keeps at least 4). In the second case the result keeps up to a quarter more triangles than the fewest possible, so that the large parts keep their shape: it stops where the estimate passes 1 % of the diagonal. With `MaxDeviation`, and in a derived class, it has the fewest possible.
- **Levels of detail:** a smaller target that can't be reached can give more triangles than a larger one that can (asked for 2,453 a model had 2,453, asked for 2,452 it had 3,066). Check `TargetReached` before using the result as the next level.
- **`LargestErrorEstimate`** estimates the largest distance the surface moved, in mesh units, from the planes each vertex stands for and 2,000 original vertices (in three of four results at least a third of the true distance; on models of many parts it can also be several times too large). Read it before you change the mesh: if it is first read afterwards, it is NaN (not measured). Some percent of the model's size means that whole parts have lost their shape, as happens to models of many small parts at strong reductions.
- **Warnings of `SolidOps.Simplify` and `MeshOps.Simplify`:** a missed target, a shape that was kept instead of the count, and, with `KeepShape = false` or a target edge length, a result that has lost its shape (more than 2 % of the model's size away from the input, or 5 % of its volume; not with `MaxDeviation`). Up to 2,000 vertices, triangle centres and edge middles of both meshes are measured, so the distance named is never too large, but a small spot can be missed; `MeshHausdorffDistance` measures exactly. With `MaxDeviationTwoSided = false` there is no warning either, although parts of the input can then be gone.
- **Sheets with two sides** (leaves or cloth with every triangle front and back, welded at the rim) keep their rim like a boundary, also with `PreserveBoundaryShape = false`. The two sides must have their vertices at the same places (the sides may differ by about 1 % of an edge length); folds and thin edges of solids are treated like any other surface.
- **Self-intersections (`CheckSelfIntersections`, default on):** the `ReduceTo...` methods check their result exactly. Only if it has more crossing pairs than the input, the mesh is restored and reduced again with `PreventSelfIntersections`; every other result is that of the plain reduction, bit for bit. `CheckStatus` says `Clean`, `Repeated`, `CrossingsLeft` (with `CrossingPairsLeft`) or `NotChecked`.
  - `CrossingsLeft` means no more crossing pairs than in the input, not that they are the input's own: new ones can be there where old ones vanished. Pairs are counted up to 100,000 (a `CrossingPairsLeft` of 100,001 means more); if input and result both have more, there is no repeat. A cancel of `Progress` ends a count that is under way (`NotChecked`); shapes of many long thin parts close together can take over a minute there. A cancel of `Progress` ends a count that is under way (`NotChecked`); shapes of many long thin parts close together can take over a minute there.
  - The repeat is several times slower than the plain reduction and may end with more triangles than the target. The check needs a copy of the mesh in memory.
  - `NotChecked`: with `PreventSelfIntersections` already set, `FastCollapsePass`, subclasses, `PartitionedReducer`, a non-finite coordinate, a cancel, and a second reduction on one instance with `MaxDeviationTwoSided`.
  - The check finds crossings only. A part that moves into or out of another one without a crossing is refused by `PreventSelfIntersections`, not found by the check.
- **For a clean result from a clean input** set `PreventSelfIntersections = true`. On 548 clean Thingi10K models that mode returned no unclean mesh, at targets of half and a tenth of the triangles (#3174). The check covers crossings, not the other defects: check with `MeshRobustRepair.NotCleanReason`.
- **Guarantees & limits:** Uses Quadric Error Metrics (QEM) centered at `quadricOrigin` (bounds center), with `PreserveBoundaryShape` (default on) and `PreventFoldOver` (default on, guarding against multi-collapse surface folding and vertical boundary walls). Bowtie vertices are pinned automatically.
- **Example:** [SimplificationExample.cs](../examples/SimplificationExample.cs), [Tutorial02MeshSimplificationExample.cs](../examples/Tutorial02MeshSimplificationExample.cs) ([Tutorial 2 — Then and Now](tutorials/02-mesh-simplification.md))
- **Further reading:** [BOUNDED_SIMPLIFICATION.md][o4], [ReducerBenchmark README](../../benchmarks/ReducerBenchmark/README.md)

```csharp
using g3;

var reducer = new Reducer(mesh) {
    MaxDeviation = 0.01,
    PreventSelfIntersections = true
};
reducer.ReduceToTriangleCount(1000);
```

### Deviation Bounds, Guards & Modes

- **`MaxDeviation` (one-sided certified bound):** Guarantees every point of the reduced mesh lies within `MaxDeviation` of the input using certified bounds (`TriangleDeviationBounds`). Alone (`MaxDeviationTwoSided = false`), thin input spikes or open rims can still be clipped.
- **Strong reductions of thin walls:** without a bound a wall can lose a large piece, because the order of the collapses does not see how much of the old surface stays behind. On 180 models, 60 of them picked for thin walls, the largest distance was over 5 % of the diagonal on none at half of the triangles, on 7 at a quarter and on 34 at a tenth. Where that matters set `MaxDeviation`: the reduction then stops above the target instead.
- **`MaxDeviationTwoSided` (on by default):** With `MaxDeviation`, also keeps every point of the input within it of the result, certifying the two-sided Hausdorff distance, also in `FastCollapsePass`. It cannot be kept with post-reduction projection, `PairCoincidentVertices`, a custom `SetDeviationReference`, external mesh edits between passes or a derived class: there the default reduces one-sided (`DeviationIsTwoSided` is false), and an explicit `true` throws.
- **Time with a two-sided bound:** a reduction to 10 % with `MaxDeviation` 0.5 % and `PreventSelfIntersections` takes 60 to 100 µs per input triangle, so over 20 s from about 200,000 triangles on some models: 24 to 25 s on web models of 248,000 to 403,000 triangles, against 5 to 6 s without the limit and the self-intersection check (GitHub runners, [#4171](https://github.com/HarmenGrosseDeters/geometry3Sharp/issues/4171)).
- **`FastCollapseEndpointFallback` (opt-in, `FastCollapsePass` only):** When a midpoint collapse fails a guard (flip, fold-over, `MaxDeviation`, `PreventSelfIntersections`), retries collapsing onto the sharper endpoint while enforcing all bounds and constraints.
- **`ReduceToMaxQuadricError(maxError)`:** Checks the final constrained collapse position's double-precision quadric error against `maxError` (note: quadric error is not a Hausdorff bound and does not cover `AfterRefinement` projection).
- **`PreventSelfIntersections`:** Uses `TriangleTriangleFilter` in front of exact triangle-triangle tests, including axis-flat and touching boxes.
- **Fixed vertices (`SetExternalConstraints`):** They stay where they are, and an edge at one counts with the error of moving its other end there, so they do not pull edges and corners of the model into flat faces. `LargestErrorEstimate` includes them.
- **`PartitionedReducer` (opt-in):** Runs `ReduceToMaxQuadricError` across 8 fixed slabs in parallel. Deterministic for any thread count (differs from serial `Reducer`), best suited for `PreventSelfIntersections` on meshes above ~20k triangles; does not preserve attributes; boundaries stay near their place, but their vertices move and are removed as others.

### Reducing on All Cores (`Reducer.PatchMode`)

- **When to use it:** large meshes on a machine with several cores, for `ReduceToTriangleCount` and `ReduceToMaxQuadricError`. `Automatic` (default) cuts meshes from 500,000 triangles on (`Reducer.AutoPatchTriangles`) into patches; the number of cores never decides. `On` does so for every mesh of more than 32,000 triangles. `Off` works on one core. Prefer `Off` if memory is short, if the program has one core only, or if several large meshes are reduced at the same time (four at once on 4 cores took 3.9 s, 3.4 s with `Off`).
- **`SolidOps.Simplify`, `MeshOps.Simplify` and `g3cli simplify`** work in the same way and have no switch. For the results of one core use `Reducer` with `PatchMode = ReducerPatchMode.Off`.
- **Result:** another one than with `Off`, because the collapses come in another order, but of the same quality in the mean. It is the same, bit for bit, with any number of cores. The triangle count is met, and ids, attributes, groups, constraints, open borders and flat parts are kept as with `Off`.
- **Speed:** on 39 real models of 500,000 to 1,500,000 triangles, 4 cores were 1.31, 1.50 and 1.63 times as fast as `Off` at 50, 25 and 10 % of the triangles (median; the slowest model 0.9 to 1.1 times). That is without `CheckSelfIntersections`; with all defaults it is 1.39 times at 25 % (1.10 on two cores, 0.89 on one). Two cores gain 1.02 to 1.20 times. One core takes 6 to 28 % longer than with `Off` (median; the worst model 77 %).
- **Memory:** at the peak it needs 1.6 times the memory of `Off` besides the mesh (median, up to 2.6 times); most of it is garbage that .NET frees when memory is short.
- **Known weakness:** where the asked count can't be reached (`TargetReached` is false with `Off`), single models can end farther from the input than on one core: one of 39 was 1.2 times as far off on average over 12 copies, at 2 % of the triangles. There the patches came down to the count, and one core stopped 76 % above it. If the shape matters more than the time there, use `Off`.
- **`PatchStatus` says what happened:** `Used`, `TooSmall`, `NotSupported` (with the setting in `PatchesNotUsedBecause`), `PatchesCrossed` or `NotUsed` (not asked for, or cancelled before the patches were done). In all cases but the first the result is that of one core.
- **On one core as with `Off`:** reductions inside other operations (repair, wraps, tets, `PartitionedReducer`), subclasses, `ReduceToVertexCount`, `ReduceToEdgeLength`, `MaxDeviation`, `KeepClearOf`, `PairCoincidentVertices`, a mesh with a vertex of more than 16,000 triangles or a coordinate that is not finite, and `PreventSelfIntersections` on a mesh of several parts.
- **Self-intersections:** a patch does not see the others. With `PreventSelfIntersections` the result is therefore checked as a whole, and if two patches crossed each other, the input is reduced again on one core (`PatchesCrossed`). `CheckSelfIntersections` works as with `Off`.
- **Projection targets** are asked from several threads at the same time with `On`; a cancel function in `Progress` only on the thread that started the reduction. `Automatic` works on one core where a collapse asks a target, since a target may keep a state (`NotSupported`).
- **Further reading:** [PARALLEL_REDUCER.md](../internal/design/PARALLEL_REDUCER.md)

```csharp
using g3;

var reducer = new Reducer(mesh);     // all cores from 500,000 triangles on
reducer.ReduceToTriangleCount(mesh.TriangleCount / 4);

var onOneCore = new Reducer(other) { PatchMode = ReducerPatchMode.Off };     // less memory
onOneCore.ReduceToTriangleCount(other.TriangleCount / 4);
```

### Exact Envelope Containment (`MeshEnvelope`)

- **Namespace & class:** `gs.MeshEnvelope`
- **Guarantees & limits:** Decides exactly whether a point (`Contains`), segment (`ContainsSegment`), or triangle (`ContainsTriangle`) lies inside the union of convex prisms around the reference triangles (`0.8 * eps` normal, `0.55 * eps` sideways; Wang et al. 2020). A `true` return guarantees the distance bound regardless of floating-point rounding. Check `Status` (`Ready`, `InvalidEpsilon`, `TooThin`, `Empty`, `TooLarge`, `OutOfRange`).

```csharp
var envelope = new MeshEnvelope(reference, 0.01);
bool inside = envelope.Status == EnvelopeStatus.Ready
    && envelope.ContainsTriangle(a, b, c);
```


---

## Quad Remeshing (`QuadRemesher`, `DPolyMesh`)

- **Experimental:** needs `#pragma warning disable G3EXP004` (see the README).
- **Namespace & classes:** `gs.QuadRemesher`, `gs.CrossField`, `gs.PositionField`, `gs.IntegrableFrames`, `g3.DPolyMesh`, `g3.PolyMeshIO`, `gs.PolyMeshMetrics`
- **Input / mutability:** Read-only manifold triangle mesh (`DMesh3`); outputs a new `DPolyMesh` (with whole quad/polygon faces).
- **Guarantees & limits:** Computes a smooth cross field (or principal-curvature-aligned / crease-aligned via `CurvatureAlignment`, `AlignCreases`, `CreaseAngleDegrees` when `Field == null`), integrates an integer-lattice position field (boundary corners pinned above `CornerAngleDegrees`), and extracts a quad-dominant polygon mesh (mostly quads with a few triangles/pentagons/hexagons near singularities).

  Requires an explicit `TargetEdgeLength`.

  Status `Success` on a closed input means a closed result: a closed input whose run gives no face or a result with a boundary (input edges about the target or longer, eg the cap fans and slivers of a raw Boolean result) is run again on a copy refined by midpoint splits to edges of at most `TargetEdgeLength / 2`; if the result still has a boundary, the status is `NoFaces` with the open mesh in `Result` (#1797).

  `Success` on an open input means faces over at least `MinOpenCoverage` (one half) of its total area: the same retry runs when the first run gives no face or covers less than 0.9 of any of its components, the run that covers more is kept, and if the faces cover less than one half of the total area the status is `NoFaces` with them in `Result` (#2063). See the coarse-input subsection.
- **Opt-in size adaptation (`SizeAdaptation`):** `Off` (default, uniform spacing), `Scale`, or `ScaleAndRotation` runs `IntegrableFrames` to reduce lattice curl on closed smooth shapes (applied only if curl drops by at least `SizeAdaptationMinGain`, default 20 %; can be combined with `PureQuads`).
- **Same bits on every platform (#1713):** the cross field, the position field, the extraction, the size adaptation and the principal curvature directions call the correctly rounded `CoreMath` sine, cosine, atan2, exp and log, not the platform libm, and so does their crease threshold, so the same input gives the same output bits on Windows and Linux (the libm rule G3E0004 makes a platform call there a build error).

  This matters because the extraction is sensitive: on a gear at 18 remesh passes a 1-ulp change of an input point decides whether a face is dropped. Not covered: an input built with `Math.Sin / Cos`, a `SizeFunction` you pass. `MeshTopology` used directly keeps `Math.Cos` for its crease threshold, as in 1.0.324.
- **Vertex and triangle ids (#2339):** Deterministic for one mesh, but the faces depend on the ids of an equal input. The position field colours, coarsens and breaks ties in vertex order, and the extraction merges in id order. On remeshed Boolean results (`QuadBooleanScenarioShapes` wedge and twin-box), every renumbering changed the faces, and 3 of 18 inputs changed status (eg a run that closed after refinement became `NoFaces`). Invariance under renumbering is not part of the contract. A canonical internal order is possible on request (it would change every result once).
- **Example:** [QuadRemeshExample.cs](../examples/QuadRemeshExample.cs) (`CrossFieldThenQuads`: the union of two spheres, `CrossField`, `QuadRemesher` with the field)
- **Further reading:** [QUAD_REMESHING.md](../internal/design/QUAD_REMESHING.md)

### Statuses and a Given Field

- **Before the first `Compute()`:** `QuadRemesher.Status` and `CrossField.Status` are `NotComputed`; a `Compute()` that throws leaves `NotComputed` too (also in the second run on the refined copy of a closed input). `QuadRemesher.FieldStatus` is `NotComputed` when the run was refused before a field was computed or given.
- **A given `Field` or `Frames` and a coarse closed input (S4, #1786):** the retry on a refined copy requires both options to be null because a supplied `Field` or `Frames` belongs to `Mesh`. If a closed input reports `NoFaces` with either option supplied, the error explains why the retry was skipped and suggests using a finer mesh or leaving both options null.

  On the union of two boxes turned by 3 degrees, the supplied field gives `NoFaces` and the remesher's own field succeeds after refinement with a closed result (#2094). A box cut by a box turned by 10 degrees also gives `NoFaces` with a supplied field, and succeeds after refinement with crease preservation off.

  Giving a mesh with edges below `TargetEdgeLength` is not enough: in the probes the given field also failed on remeshed Boolean results at 0.02 to 0.05 edge length (target 0.1) whose own field needed thousands of refinement splits, and worked where the own field needed none (the union of two cube spheres with 16 edge vertices, target 0.1: [QuadRemeshExample.CrossFieldThenQuads](../examples/QuadRemeshExample.cs); the same spheres with 12 edge vertices fail at target 0.1 and succeed from 0.15).

  The same field computed with the parameters of the remesher (`AlignCreases` = `PreserveCreases` or `AlignCreases`, `CurvatureAlignment`, `CreaseAngleDegrees`) gave the same result bit for bit as the remesher's own in the measured chains (the remesher runs its own field on a copy scaled by a power of two and a given field in the units of the mesh, so this is observed, not guaranteed).
- **A given `Field`:** it must be computed successfully (else `FieldFailed`, with `FieldStatus` its status and an error that says so) and its mesh must have the vertex ids and the triangles (ids and vertex indices) of `Mesh` (else `InvalidInput`; a copy of `Mesh` passes, also with moved vertices; positions are not compared).
- **Options:** `MaxFaceSides` below 3, negative `Sweeps`, `MiddleRegularization` below 1e-6, NaN or negative `MismatchLimit` or `CollapseLength`, and a NaN `SizeAdaptationMinGain` are `InvalidInput` naming the option (they failed later with another cause, or changed the result silently). `CrossField` returns its new `InvalidInput` for no mesh, `ConstraintWeight` not positive and finite (0 or NaN dropped the boundary and crease alignment), `CurvatureAlignment` or `Tolerance` not non-negative and finite, or `CreaseAngleDegrees` outside [0, 180].

  Small positive alignment weights in `CrossField` are scaled before solving so they stay in normal floating-point range; if the normalized field is still non-finite (for example, exact cancelling constraints), `Compute()` returns `CrossFieldStatus.SolverFailed`.

### Size Adaptation, User Sizing, Sharp Features & Pure-Quad Mode

- **`SizeAdaptation` (opt-in: `Off`, `Scale`, `ScaleAndRotation`):** Solves `IntegrableFrames` for a smooth spacing field (and optional small cross-field rotation) that lowers lattice curl and cuts irregular vertices on curved surfaces. On open meshes, boundary rotations are eliminated from the normal equations and `IntegrableFrames.BoundarySpacingWeight` (default `0.05`) keeps boundary spacing bounded without changing closed meshes.
- **`SizeFunction` (opt-in, default `null`):** Supplies a desired local edge length in mesh units (`Func<Vector3d, double>`, compatible with `RemeshSizing.FromWallThickness`). Solved through `IntegrableFrames` with weight `SizeWeight` (default `1.0`); when active, omits the mean-log-spacing = 0 gauge so absolute sizes are preserved and skips the `SizeAdaptationMinGain` curl gate.

  Invalid samples (`NaN`, `<= 0`, infinity) are ignored and counted in `IntegrableFrames.InvalidSizeSamples`. Targets more than `MaxSpacingRatio` (default 2.5) times larger or smaller than `TargetEdgeLength` are clamped, so the requested size is not reached there; `IntegrableFrames.ClampedSizeSamples` counts them (a subset of `ValidSizeSamples`). Can be combined with `PureQuads` (local spacing in the repair).
- **`PreserveCreases` (opt-in, default `false`):** Treats interior sharp creases (dihedral angle above `CreaseAngleDegrees`, default `30°`) as lattice lines and crease corners/junctions as fixed lattice points in `PositionField` (and enables `CrossField.AlignCreases` automatically when `Field` is `null`), preserving sharp CAD edges and corners.

  Not combined with `PureQuads` (`InvalidInput`: the pure-quad repair does not keep feature curves).

  After the extraction, crease and corner vertices are moved onto the input's creases and corners (within 0.25 and 0.35 edge lengths; on a shape thinner than that a vertex can snap to the crease of the other side), the links along each crease join consecutive vertices only, and a rim edge whose middle is more than 0.08 edge lengths from a curved crease is split at it (at most 3 % of the faces; each split turns two quads into pentagons, so up to 6 % of the faces become pentagons and a result with 90 % quads keeps 84 %).

  Each step is kept only if it drops no more faces than the one before it (a dropped face is a hole in a closed input).

  Issue #1452: of 18 fixture triangulations of four test shapes (10 to 60 remesh passes) the stage 4 gates hold at 11 with this repair (5 on master); an input with a triangle whose three edges are all creases (a fin left at a rim by the remesher) can still miss the 0.1 s feature Hausdorff gate, and the cylinder at 60 passes keeps a hole that the extraction leaves with and without the repair.
- **`PureQuads` (opt-in, closed meshes only):** Runs the pure-quad topology repair stage after extraction (can be combined with `SizeAdaptation` for local spacing and frame rotation).

  Inspect `PureQuadStatus` (and, as a diagnostic that is not a check, `PureQuadAreaRatio`: the lattice area of the integer map over the surface area, about 1 when the map covers the surface once, NaN when the attempt ended before or in the flow; `PureQuadAreaRatioAfterFlow` is the value right after the flow) (`Success` means quads only; otherwise names the first failed check and falls back to the quad-dominant mesh rather than failing; open meshes report `FlowInfeasible`).

  A failed attempt on a closed mesh is repeated once internally with the fixed variables of its flow freed (no option; a result that succeeds on the first attempt is unchanged); if both fail, the status and counters are those of the first attempt.
- **Coarse and Boolean inputs (#1797):** The extraction needs input edges well below `TargetEdgeLength`. The refinement above applies without a given `Field` or `Frames` (they belong to the mesh) and only when the first run fails (a closed input: no face or a boundary; an open input: no face or a coverage below 0.9), so an input whose first run is closed, or open and covered, gives the same result bit for bit as before.

  An edge whose triangles are all degenerate is not split; the copy is capped at 4 times the input's triangles plus 250000 (a target far below the mesh size returns the fast `NoFaces` of the first run).

  The second run is used only if it succeeds with a closed result (an open input: if it covers more than the first run); otherwise the first run's result stays (a hole there gives `NoFaces`), and the stage times count both runs. "Closed" is judged per mesh: a mesh with any open component is guarded as open, by its coverage, and a closed result is judged by its boundary edges and by those of its triangulation (#2338).

  An open result that covers its input can still drop a face: check `DroppedFaces`.

  The coverage is taken per connected component of the input (the area of the faces nearest to it over its area): the least over the components triggers the retry, so a lost component is not hidden by a large covered one; for open inputs, the status judges the area-weighted total, so a small component below the lattice size (a scan's debris island, a narrow flange or strip) may stay uncovered while the rest is a `Success` (for closed inputs, any dropped or extra component is refused as `NoFaces` by **Closed topology** below).

  Both are ratios and so the same at every scale. Limits: no retry without an edge above half the target (eg a narrow strip of fine cells, one lattice cell across: `NoFaces`), nor above the copy budget (eg a 120 x 120 grid of 28800 triangles at a target below its edges: `Success` at 0.54 of its area, or `NoFaces`; remesh such an input with `Remesher` first).

  On height grids the refined run covers 0.99 to 1.0 of the input, while a run whose edges exceed the target covers 0.004 to 0.77 (the runs of #2063: 0.4 to 3 %).

  To remesh a Boolean result first (scenario S4 of #1786), use `Remesher` with `ApplySafePreset()`: its defaults leave slivers and self-intersections on such inputs (`MeshRobustRepair.NotCleanReason` reports them), and the safe preset keeps the solid clean before the quad step.

  Marching-cubes surfaces with `PreserveCreases` (#1817): MC slivers (area about 1e-15 of the surface, dihedral angles above `CreaseAngleDegrees`) are read as creases, so the first run can drop a face and the refined second run is what closes the result. The contract holds, but such inputs cost the retry; remesh them with `Remesher` first, or raise `CreaseAngleDegrees`, to keep one run.
- **Remeshed copy as the last run (#2535):** A closed input still refused after the refined copy and the hole fallback is run once more on a copy remeshed to isotropic triangles (`Remesher`, edges of half the target, projected onto the input). The result is used only if it is closed, has the input's Euler characteristic and component count, and covers at least half of its area; results that closed before stay bit-identical. On 850 closed Thingi10K models at 0.04 of the diagonal the success rate rises from 14 % to 53 % (18 % to 68 % at 0.02), see [QUAD_REMESHER_THINGI10K.md][o5].
- **Remeshed copy that keeps walls (`RemeshedCopyKeepsWalls`, #2229, on by default; set it to false for the older, faster behaviour):** A plain remeshed copy eats walls thinner than an edge, so the quads made on it can be refused, or succeed and lie too far from the input. So a copy made with `SeparateSweeps` and `KeepNarrowGaps` is tried first; the plain copy follows if that run is not taken. An input whose copies both fail takes one more run.
- **`RemeshedCopyKeepsWalls`, no result is lost:** If a run on the new copy is taken and the end is not clean (`NotCleanReason`), or not of quads only with `PureQuads`, the whole run with false is made too. The result is then clean, or nearer to the input than the one with false, or that one. This needs `ResultCheck`; with `Off` nothing is measured, and the first run that closes stays.

  On 97 random closed Thingi10K models at an edge of 0.04 of the diagonal, 48 instead of 42 results are clean and within one edge of the input, 7 instead of 9 succeed farther away, and none got worse. Time: 1.29 times in total, 1.22 times in the median, up to 4.2 times.
- **Finer scales (`RetryFinerScales`, #2535, off by default):** With the option on, a closed input that is still refused after all of the above is run again with a target edge of 0.85 and then 0.7 times `TargetEdgeLength`; the first run that closes with the input's Euler characteristic and component count is the result and `FinerScale` tells which factor made it.

  The result has about 1.4 to 2.1 times the faces the target asks for. Results that close without it stay bit-identical. On 850 closed Thingi10K models at 0.04 the option raises the success rate from 53.3 % to 66.7 % ([QUAD_REFERENCE_THINGI10K.md][o6]).
- **Adapted edge (`RetryAdaptedEdge`, #2535, off by default):** A quad lattice cannot represent a wall thinner than a quad. With the option on, a closed input that is still refused after all of the above is run once more at an edge of twice the area-weighted 5th percentile of its wall thickness (`MeshWallThickness`), at most `TargetEdgeLength` and at least `AdaptedEdgeFloor` (0.01) times the bounding box diagonal; `AdaptedEdgeLength` is that edge (0: unused).
- **Thin-wall refusal hint (`SuggestedEdgeLength`, #2535):** On a closed-input refusal (`NoFaces` or `NotClean`, with `ClosedOutputGuard` on and no supplied `Field` or `Frames`), when twice the area-weighted 5th percentile of inscribed-sphere wall thickness is positive and at most 0.97 times `TargetEdgeLength` (and does not underflow to 0 in mesh units), `SuggestedEdgeLength` reports that unclamped value as a starting point (not re-run to verify: 3 of 10 refused Thingi10K models close at it, 5 of 10 at it or at 0.7 or 0.5 times it), and `Error` appends a hint. With `RetryAdaptedEdge`, a length that just failed is never suggested (`0`).
- **Crease ladder (`RetryAlignCreases`, #2535, off by default):** A closed input still refused after all of the above is run again with `AlignCreases` on at each angle of `AlignCreasesLadder` (default 60, then 45 degrees); the first run that closes with the input's Euler characteristic and component count wins, `AlignCreasesRung` is its angle (0: unused), and results that close without it are unchanged bit for bit. `FeaturePreservingRemeshedCopy` keeps the creases fixed in the isotropic copy of the remesh tier.
- **Crease ladder: yield and limits:** It closes 49 of 163 failures on Thingi10K (22 of 72 on 417 unseen models) and 12 of 48 on two ABC chunks. A closed result can deviate from the input more than the default path in a tail: `ResultDeviation` reports the two-sided vertex deviation in target edges (10 of 50 closures exceed 0.5, default successes have median 0.8). Each rung is a whole extra pipeline (median 43 s per closed model, up to 144 s).
- The adapted edge gives more faces than asked (median 1.4 times, more for very thin walls), costs the thickness and one more run, and leaves results that closed before bit-identical. Models whose walls are at least half an edge thick close in 98 % of the cases ([perf][o6]).
- **Refined copy limit (#2227):** The refined copy is also given up (the first run's result stays) once it has more than 4 times the larger of two estimates (8 triangles per `maxEdge`^2 of area, and the input's triangles plus 4 per `maxEdge` of every edge's length; `maxEdge` is half the target) plus 1000 triangles, which a mesh with needle triangles (edges that are not split) can reach: 40 s for 52 input triangles before.
- **Refinement that stands still (#3342):** Next to a needle triangle, a split can give a new edge of the same length without end. After 32 rounds in which the squared length of the longest edge does not halve, the copy is given up; before, it ran up to the limit above first (11 s for 1,842 triangles, now 0.4 s). Results stay bit-identical.
- **Closed coverage (#2227):** A closed input whose closed result covers less than `MinOpenCoverage` (0.5) of its area, eg with whole components missing, reports `NoFaces` with those faces in `Result`, as an open input does (the area of a face is its fan from the first vertex, so a very coarse result counts a little less than its surface; a supplied `Field` or `Frames` does not exempt it).
- **Closed topology (#2535):** A closed input whose closed result does not match the input's Euler characteristic or edge-connected component count reports `NoFaces` with those faces in `Result` (`QuadRemesher.TopologyRefusal`, also enforced by `QuadHoleFill.TryClose` and `QuadRemesher.RemeshedRefusal`; a supplied `Field` or `Frames` does not exempt it).

  `UsedEulerCharacteristic` ignores isolated input vertices (matching `PolyMeshMetrics`), so isolated vertices do not cause a `RemeshedRefusal`. Results matching both invariants are bit-identical.
- **Check of the result (`ResultCheck`, #2535, on by default):** A result that closes with the input's topology can still have folded faces or lie far from the input, mostly at walls thinner than a quad. Every checked result gets `FoldedFaces`, `ResultDistance` (a certified bound of the two-sided Hausdorff distance in target edges), `SelfIntersections` (pairs of crossing triangles of `Result` on `ToDMesh3`, `-1` when unchecked), and `NotCleanReason`.
  - `SelfIntersections` is not part of `NotCleanReason`: a `Success` from the older paths can still cross itself, so read `SelfIntersections` to check for crossings.
  - `VolumeRatio` is the volume of the final result over that of the input (NaN when unchecked or not closed): walls and rods about as thin as an edge can still get slimmer although the distance stays below one edge. When a clean closed result falls below `0.90`, `RetryNotClean` runs the volume fallback below; if no variant is accepted (or a thin rib is lost on a large body), `Success` stays and `VolumeRatio` reports it.
  - `RefuseFolded` (default): a folded or inside-out result of a closed input has the status `NotClean` with the mesh in `Result`. Degenerate faces and a distance above `MaxResultDistance` (default 1) stay a `Success`: read `NotCleanReason`. Open inputs are only reported.
  - `Refuse` also refuses degenerate faces and a distance above `MaxResultDistance`; `Report` refuses nothing, but keeps the second try (set `RetryNotClean = false` to measure only); `Off` gives the results from before the check. With `Off` and `RemeshedCopyKeepsWalls` some inputs that are refused without that option return folded or too distant quads.
- **Second try (`RetryNotClean`, on by default):** A closed input whose result is not clean is run again at 0.85 and then 0.75 times the edge (`SizeFunction` too). The first clean result is taken, with 1.4 to 1.8 times the faces (`FinerScale` tells which).
  - A first result with degenerate faces but no fold gives way only to a nearer one (except with `Refuse`).
  - If none is clean, `RefuseFolded` takes the nearer run without folds in place of a folded first result; otherwise, or if pure quads would be lost, the first result stays before the wall-keeping copy fallback below.
  - If the result is still not clean and `RemeshedCopyKeepsWalls` is on (and not a successful `PureQuads` result), one wall-keeping copy (45-degree features when creases exist) is run at `TargetEdgeLength`: first `AlignCreases = true` (if creases exist and crease options are off), then `CurvatureAlignment = 1.0` (if left at `0`).
  - Each attempt tries plain extraction and, unless `PureQuads` is on, a normal-guarded extraction (`dot >= 0.0`) plus four coarsening/transport `PositionField` variants (`0.0` plain; `0.5`, `0.0`, `0.7` with transport). Candidates must be closed, topology-exact, clean, have `SelfIntersections == 0`, and keep at least 0.75 of the input's volume (one with less is refused too); an earlier `Success` gives way only if the new result is nearer (except with `Refuse`). If all fail, cross, lose too much volume, or are not nearer, the earlier result stays bit for bit. `RemeshedCopyKeepsWalls = false` switches these off too.
  - **Thin-part volume fallback (#2535):** When a closed input ends with a clean `Success` (including one rescued by the fallback above) and `VolumeRatio < 0.90` (`RemeshedCopyKeepsWalls` and `ClosedOutputGuard` on, not `PureQuads`, no supplied `Field` or `Frames`), all variants above run on one shared wall-keeping copy and the candidate closest to `1.0` volume wins (ties: smaller `ResultDistance`, then variant order).
  - That candidate is taken only if clean, manifold with identical per-component topology, `SelfIntersections == 0`, volume in `[0.75, 1.10]` (`>= 0.02` closer to `1.0`), `ResultDistance <= MaxResultDistance`, and faces in `[0.5, 2.0]` times target (computed from `SizeFunction` when set); otherwise the earlier result stays bit for bit. Results with `VolumeRatio >= 0.90` (or `NaN`) never run it.
  - With a given `Field` or `Frames` there is no second try: a folded result is refused.
  - On 417 Thingi10K models, the finer runs alone turn 53 of 111 unclean results clean. An unclean result costs up to five older runs (two finer ones, and all three again without `RemeshedCopyKeepsWalls`), plus up to two cross-field runs (and four position-field variants each unless `PureQuads`) on the wall-keeping copy.
  - With `Parallel` (default) the older runs run side by side and share their common steps (23 to 104 s on three models of 1,600 to 226,730 triangles at 2 % of the diagonal, 4 cores). `RetryNotClean = false` saves them all.
- **`PolyRemeshCheck`:** the same check for any polygon remeshing (input mesh, result, edge length); it names the faces that each test flags. Limits: walls that pass through each other without a fold are not found (count self-intersections for that); narrow pleats next to a step can be missed, and a wall that leans by more than about 30 degrees over its foot can be flagged.
- **Known limit and fallback (#2338, #2339):** The extraction links the lattice points of the position field (Jakob et al. 2015) without an embedded-graph guarantee, so on a coarse closed input that needs the refined retry, another valid tie-break of the same flat faces can decide between closed and open.

  Where a closed input's result still does not close up, a fallback fills its holes: each hole (the loop of a dropped face) is split into faces of at most `MaxFaceSides` sides, a folded hole is merged with a neighbouring face first, and a face that `DPolyMesh.ToDMesh3` cannot triangulate is split.
- **Fallback checks:** The fallback's result is used only if it is closed as polygons and as triangles, manifold, of the input's Euler characteristic and component count, every new face faces the input surface, its area is at most 1.1 of the input's and it covers at least `MinOpenCoverage`; otherwise the result is `NoFaces` with the reason. It does not split holes above 48 sides or fill more than 64 holes, and does not run after a successful `PureQuads` repair. A result that closes without the fallback is never changed. On the sweep of #2353 it closes 77 of 292 refused runs.
- **Saving quad meshes:** Use `PolyMeshIO` to write `.obj` (4-vertex `f` lines) or `.ply` (ASCII/binary). Triangle-only formats (STL, OFF, 3MF, glTF) cannot store quads.


---

## Subdivision Surfaces (`CatmullClarkSubdivision`, `LoopSubdivision`)

- **Namespace & classes:** `gs.CatmullClarkSubdivision` (`DPolyMesh`), `gs.LoopSubdivision` (`DMesh3`), `gs.SubdivisionStatus`, `gs.SubdivisionBoundaryMode`.
- **Input / mutability:** The input mesh is never modified. `Result` is a new mesh (`DPolyMesh` for Catmull-Clark, compact `DMesh3` for Loop). Calling `Compute()` repeatedly on one instance resets outputs and reproduces identical results.
- **Boundary modes:** `Smooth` (default) uses cubic B-spline edge/vertex rules along boundaries. `PinCorners` keeps valence-2 boundary corners fixed. `PinAll` fixes all boundary vertices across levels and limit projection.
- **Semi-sharp creases:** Call `SetCrease(v0, v1, sharpness)` (or `SetCreaseEdge(eid, sharpness)` on Loop; when both target one edge, `Math.Max` wins). Pairs that do not form an edge fail with `InvalidInput`. Sharpness `0` removes a crease, finite values decay by `1` per level, `double.PositiveInfinity` marks a hard crease, and fractional values blend continuously when at most one edge at the vertex is fractional; the shape can jump when a sharpness passes 0 or 1 at a vertex with further fractional creases. Creases persist across `Input` changes until `ClearCreases()`.
- **Limit surface & normals:** Set `ProjectToLimitSurface = true` for Halstead (1993) / Loop limit positions (n-gons included at `Levels = 0`). Positions and normals are exact except at vertices where a single crease ends, and only if every finite sharpness is at most `Levels`. `CatmullClarkSubdivision.ComputeLimitNormals = true` fills `LimitNormals` via eigenbasis tangents for smooth interior/boundary vertices; pinned boundary, crease, and corner vertices receive a single area-weighted average corner normal (`Vector3d.Zero` if degenerate or isolated).
- **Attributes & topology:** Catmull-Clark preserves `FaceGroups` and outputs pure quads for `Levels >= 1`. Loop with `PreserveAttributes = true` (default) validates finite input UVs and colors, interpolates them, propagates `TriangleGroups`, and writes analytic limit normals when the input has vertex normals.
- **Determinism & limits:** Both classes use `CoreMath.Cos` and `CoreMath.Sin` (no platform `libm`), deterministic canonical rings, local-origin/power-of-two framing for extreme coordinates, and parallel loops matching serial runs bit for bit. Non-manifold edges, inconsistent winding, or bowtie vertices return `NonManifoldEdge`.
- **Self-intersections on thin parts:** Subdivision applies pure topological refinement and vertex smoothing without a geometric intersection guard. On thin walls, sharp concave pockets, or narrow gaps, even one Loop or Catmull-Clark step can return `Success` with a self-intersecting surface; check the result with `MeshRobustRepair.NotCleanReason(mesh, true)` if downstream operations require a crossing-free solid.
- **Guards:** Positive `MaxOutputFaces` (`2,000,000`) and `MaxOutputTriangles` (`4,000,000`) plus 32-bit array bounds are checked before allocating each level (`FaceLimitExceeded`). Non-finite outputs fail with `InvalidInput`. `Cancellation` stops cleanly with `Cancelled`.
- **Example:** [SubdivisionExample.cs](../examples/SubdivisionExample.cs)

<!-- Removed documents, at an earlier commit -->
[o4]: https://github.com/HarmenGrosseDeters/geometry3Sharp/blob/f30fc4b172493fbbe0a9ee4e6cbbd556a96aa0eb/docs/design/BOUNDED_SIMPLIFICATION.md
[o5]: https://github.com/HarmenGrosseDeters/geometry3Sharp/blob/f30fc4b172493fbbe0a9ee4e6cbbd556a96aa0eb/docs/perf/QUAD_REMESHER_THINGI10K.md
[o6]: https://github.com/HarmenGrosseDeters/geometry3Sharp/blob/f30fc4b172493fbbe0a9ee4e6cbbd556a96aa0eb/docs/perf/QUAD_REFERENCE_THINGI10K.md
