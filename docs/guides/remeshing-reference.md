# Remeshing reference

Settings, guards and measured limits of the remeshers. Back to the [task page](remeshing-and-deformation.md).

---

## Isotropic Remeshing (`Remesher`, `RemesherPro`)

- **Namespace & classes:** `g3.Remesher`, `gs.RemesherPro`, `g3.RegionRemesher`, `g3.EdgeLoopRemesher`, `g3.MeshConstraintUtil`, `g3.MeshProjectionTarget`, `gs.RemeshSizing`
- **Input / mutability:** Modifies `DMesh3` in place (pass `new DMesh3(mesh)` to keep the input).
- **For a clean result from a clean input** (closed, manifold, no degenerate or self-intersecting triangles) use `GuardedRemesh.Run` (below) or `ApplySafePreset()`, not the defaults. On 3129 clean Thingi10K models at the `g3cli` recipe the defaults were clean on 56.8 %, `GuardedRemesh` on 97.5 % and the guard always on on 99.3 % (December 2026, 10 passes; [REMESHER_DEFAULT_QUALITY.md][o1]). Neither mode repairs input defects or promises a clean result: check it with `MeshRobustRepair.NotCleanReason`.
- **Guarantees & limits:** The defaults guard against low-quality slivers (`MinTriangleQuality` 0.2) but not against flipped normals, self-intersections, or crossing sharp creases. For CAD, flat, or creased inputs, enable constraints and the opt-in safeguards below. Every pass is checked: it rolls back any pass that would turn a closed component inside out or flatten it to zero volume (`InvertingPassesRejected`). Non-finite vertices abort the pass safely (`NonFiniteVertices`).
- **Vertex and triangle ids (#2339):** The same mesh gives the same result, but the result depends on the ids: edges are visited in an order derived from their ids, and splits, collapses and flips are greedy in that order. The same triangles numbered differently give a different mesh. On the wedge Boolean result of `QuadBooleanScenarioShapes` (`ApplySafePreset`, 8 passes), renumberings gave 5740 to 5884 triangles. Invariance under renumbering is not part of the contract. If you need it, give the mesh a fixed order before remeshing.
- **Example:** [RemeshExample.cs](../examples/RemeshExample.cs), [Tutorial03RemeshingAndRepairExample.cs](../examples/Tutorial03RemeshingAndRepairExample.cs) ([Tutorial 3 — Then and Now](tutorials/03-remeshing-and-repair.md))
- **Further reading:** [REDUCER_REMESHER_20.md][o2], [REMESHER_PHASE2_MEASURED.md][o3]

```csharp
using g3;

var remesher = new Remesher(mesh);
remesher.SetTargetEdgeLength(0.5);
remesher.SetProjectionTarget(MeshProjectionTarget.Auto(mesh));
MeshConstraintUtil.PreserveBoundaryAndFeatures(remesher, creaseAngle: 40);
MeshConstraintUtil.PinSharpVertices(remesher, minAngleDeficit: 75);
remesher.PreventNormalFlips = true;
remesher.ApplySafePreset();   // MinTriangleQuality 0.2 (the default) plus PreventSelfIntersections
// A fixed pass count can stop in the middle of the refinement (the passes needed grow with the ratio of the
// input's to the target's edge length): loop until few edges are modified, not for a fixed count.
for (int i = 0; i < 50; ++i) {
    remesher.BasicRemeshPass();
    if (remesher.ModifiedEdgesLastPass < 0.15 * mesh.EdgeCount)
        break;      // converged (ish); also stop for good if InvertingPassesRejected > 0
}
```

A fixed count of 7 passes is a good start for a target near the input's edge length (`g3cli remesh` default). On 200 Thingi10K models, 7 passes with `SeparateSweeps` gave cleaner results than 10 passes without it, closer to the input and in half the total time (#2229). With `SeparateSweeps = false` use 15 passes (`docs/perf/REMESHER_DEFAULT_QUALITY.md`).

If a pass turns one of several parts inside out, only that part stays as it is and the pass is repeated for the others (`InvertingPartsHeld`, also in the report of `GuardedRemesh`). It is tried again after a change of the mesh or of the edge lengths. `GuardedRemeshReport.Unchanged` says that the result is the input. A plain `Remesher` does not look for crossings, so a held part can cross the remeshed rest where the whole mesh stayed untouched before; `GuardedRemesh` does look for them.

### Thin parts need kept features

A plain `Remesher` without kept features and borders eats thin parts away from their edges, also with a projection target. `KeepNarrowGaps` (on by default) slows this down: thin plates (0.1 to 1.5 edges thick, 10 and 20 edges wide) keep 83 to 99 % of their volume in 7 passes instead of 14 to 94 %; smaller ones lose more (about 4 edges wide: down to 57 %). With false, ten Thingi10K models with walls thinner than the target edge length lost 28 to 98 %, and three of the results had no defect that a check of the mesh could find (#3454). One call keeps such parts:

```csharp
GuardedRemesh.Remesh(mesh, edgeLength, out GuardedRemeshReport report);      // (in place)
if (report.Loss.SurfaceLost)
    Console.WriteLine($"lost: distance {report.Loss.InputDistanceFound}, volume {report.Loss.VolumeRatio:P0}");
```

- **What it sets:** borders and edges sharper than 30 degrees are held (`PreserveBoundaryAndFeatures`), `KeepNarrowGaps` is on, new vertices are projected on the input, 7 passes, smoothing 0.5, and `GuardedRemesh.Run` removes new crossings. `passes` and `creaseAngle` are parameters; use `Run` with your own `Remesher` for anything else.
- **`Remesher` and `RemesherPro` say how much is left:** `ClosedVolumeRatio` is the volume of the closed parts after the passes so far divided by that before, and `LostVolume` is true if it is off by more than 25 %. Both come from sums that the check for inverting passes makes anyway, so they cost no time and change no result. Read the ratio yourself at long edges: at twice the mean edge length 6 of 10 closed models were off by more than 5 %, and only one by more than 25 %. For parts with a border read `OpenAreaRatio`, their area now divided by that before the first pass; it is summed when you read it.
  - Limits: each is one number for the whole mesh, so a small part that is eaten beside a large one hardly shows. Area also falls where folds or noise are smoothed away.
  - **Each part:** `PartsLost` counts the connected parts whose volume (closed) or area (with a border) changed by more than 25 %, `WorstPartVolumeRatio` and `WorstPartAreaRatio` say how much. Check it when a model has many parts, eg a thin plate beside a block. A part that crosses itself can be counted although nothing is lost; the report of `GuardedRemesh` tests for that. `PartsNotMeasured` counts parts without a volume. If you move vertices or change triangles between two passes, the parts are taken anew, and what was lost before is added.
- **Time on large models:** `GuardedRemesh.Remesh` can take over 20 s on a large model whose unguarded passes leave crossings, because the passes run again with the guard: 43.6 s on an open web model of 79,000 triangles (7 passes, GitHub runner, [#4171](https://github.com/HarmenGrosseDeters/geometry3Sharp/issues/4171)). The result was right.
- **Measured (#3454):** on ten thin-walled Thingi10K models that were not used to choose the recipe, all ten results are clean and keep 91 to 101 % of the volume, with no input point more than 0.43 edge lengths away. The plain `Remesher` with `KeepNarrowGaps = false` keeps 2 to 88 % of them. It needs about 12 % more triangles than the same recipe without `KeepNarrowGaps`.
- **Limit:** round struts and pins thinner than an edge have no sharp edge to hold. Rods of 0.04 to 0.4 edge lengths radius kept 60 to 90 % of their volume, and one of 30 real models, built of such struts, kept 88 %. `SurfaceLost` is set only above 25 % loss, so look at `VolumeRatio` too (`WorstPartAreaRatio` for open parts: a disc smaller than an edge can end as one triangle), or use a shorter edge length there.
- **`RemeshLoss.Compute(input, result, edgeLength)`** gives the same answer for any other remesher. `InputDistanceFound` is the largest distance found from the input to the result; `VolumeRatio` is for closed meshes (else NaN) and measures the whole mesh. Only `GuardedRemesh` also compares each part, closed ones by volume and open ones by area (`PartsLost`, `WorstPartVolumeRatio`, `WorstPartAreaRatio`), so that a small part that shrinks beside large ones is marked; `PartsNotMeasured` counts the parts where that is not possible, eg one that crosses itself.
- **`SurfaceLost`** is set unless every point of the input, not only samples, is shown to lie within one target edge length of the result, or if the volume of a closed mesh or part, or the area of an open part, changed by more than 25 %. It changes neither the result nor the status. It is also set, with NaN numbers, for a remesher without a largest edge length. A part much smaller than the edge length can still vanish unmarked: use `redoCollapsedParts` for those.

### Safeguards & Sizing Options

- **Feature preservation:** `MeshConstraintUtil.PreserveBoundaryAndFeatures` locks boundary edges, sharp crease edges, and bowtie vertices. Call `MeshConstraintUtil.PinSharpVertices` afterward to pin sharp apices (such as cone tips) by angle deficit.
- **Vertex attributes:** `Remesher` and `Reducer` interpolate normals, colors and UVs where they split an edge; collapses and moved vertices keep the old values. Recompute the normals afterwards, and transfer UVs and colors from the input.
- **`MinTriangleQuality` (default `0.2`, `0` = off as in 1.0.324):** Rejects flips, collapses, smoothing, and projection moves that create degenerate or sliver triangles.
- **Turns against the surrounding surface (with `PreventNormalFlips` or `MinTriangleQuality`):** A collapse or valence flip is also rejected if a new triangle ends more than 70 degrees from the normal of the triangles around the edge (weighted with the cosine to its own previous normal) and farther from it than before.

  The flip test alone compares a triangle with its own previous normal, so turns of thin, tilted triangles added up and left triangles facing into smooth surfaces (issue #1441). Triangles that do not turn (collapses along a crease) are never rejected by it.

  `PreventNormalFlips` also refuses a collapse that leaves a flat triangle and the smoothing and projection moves that turn a triangle inside out (issue #1578); see the summaries of `Remesher.PreventNormalFlips` and `Remesher.MinTriangleQuality` for what stays unguarded.
- **Convergence and what the options do not guarantee (issue #1578):** `ModifiedEdgesLastPass` (edges split, collapsed or flipped in the last pass) divided by the edge count is the convergence signal; there is no other counter. A box of 12 triangles refined to 4 % of its diagonal modifies 32 to 42 % of its edges in passes 3 to 7 and 14 % at pass 13 (`RemesherConvergenceReportTests`).

  `PreventNormalFlips` holds no inverted triangle at any pass on that box, also at a 1 % target (`RemesherPreventNormalFlipsTests`).

  On a coarse curved input (a sphere of 96 triangles, a cylinder) a few triangles can still face against the input during the refinement, up to about 25 of some thousand in the cases measured (splits and the projection of their new vertices are not guarded).

  `MinTriangleQuality` (also in `ApplySafePreset()`) guards the edge operations and the smoothing and projection moves, not a floor under the result: splits and the projection of their new vertices are not guarded, so after the loop above 8 to 10 triangles of that box stay below 0.2 (11013 of 73274 below 0.1 after the 1 % box's 10 passes). Count them if a bound matters.

  The safe preset costs about 6 to 17 times the default on these boxes (the exact intersection tests of the new triangles with their neighbours, about 40 % of it in `TriangleHashGrid.Query` and its tests, linear in the triangle count), so a 30 pass 1 % target takes 25 s natively.
- **Resolution limit at sharp creases (#2404):** A feature curve whose edges are shorter than the collapse length (0.66 times the target) is decimated, and its curve becomes coarse chords. A thin cylinder of radius 0.1 remeshed to 0.1 keeps 7-8 of its 16 rim vertices, and wall triangles at the chords can fold against the cap from pass to pass, even with `MinTriangleQuality`. Pick a target the features can hold (here 0.05: clean from pass 17 on).
- **`PreventSelfIntersections` (opt-in):** Rejects any edit that introduces a new self-intersection; inputs without self-intersections remain self-intersection-free (higher runtime cost). If it rejects the projection of a smoothed vertex, the vertex goes back to where it was before the smoothing, so the two sheets of a thin wall do not drift inwards.
- **Projection quality floor (`1e-9`; with `MinTriangleQuality`):** A projection move that takes a triangle from this quality or above to below it is refused (the half, quarter or eighth step is tried); a triangle already below it is not held back.

  A floor for near-degenerate moves only: on the 20 Thingi10K meshes of the Remesh2Reference benchmark the lowest quality an ordinary projection move reaches is 3.3e-7, and the default changes none of their results (#2303). Two moves that each pass are not checked together. The effective floor is the smaller of it and `MinTriangleQuality`.
- **`SeparateSweeps` (default true; false = the order of 1.0.324):** Each pass does all splits, then all collapses, then all flips, and refuses a collapse that would leave an edge longer than `MaxEdgeLength`. Without it one walk over the edges does whichever applies first, and a pass on an easy mesh is faster.

  With it fewer triangles cross at thin curved walls, fewer edges stay too short, and long thin input triangles do not end in a surplus of triangles after about 10 passes. It does not help where flat triangles of the target size alone leave the wall. Works with `GuardedRemesh`. Also on in `RegionRemesher` and `RemesherPro`; `EdgeLoopRemesher` starts with false.
  - Coarse fixed borders: with `MinTriangleQuality` an edge beside a longer edge that may not be split stays unsplit if a split would only flatten the triangle there, so some edges beside such a border stay long.
- **`KeepNarrowGaps` (default true; false = the smoothing and collapses of 1.0.324):** Stays closer to the surface, so that narrow gaps stay open and thin walls keep their thickness. A collapse moves a crease by at most a fifth of the shortest edge length asked for there, so the corners of thin plates and most of those of small steps stay, with some short edges. Vertices where edges bend both ways are not held: wrinkles, but also the corner where the foot of a step meets the side of a part.
  - Smoothing moves a vertex only within its tangent plane (not with a `CustomSmoothF`). A collapse keeps one of the two vertices and is refused if it would turn a triangle by more than 20 degrees. A flip is refused if a new triangle turns by more than 30 degrees from both old ones.
  - **Noise stays:** it does not smooth a noisy scan. Remesh first, then smooth: `LaplacianMeshSmoother` with `SetConstraint(v, position, 0.5)` on every vertex of the remeshed mesh (10, and `true`, on border vertices to hold them), then `SolveAndUpdateMesh()`. On 10 web scans this is nearly as smooth as `KeepNarrowGaps = false` at 0.4 of its distance to the scan; 0.25 is as smooth, at 0.65. Not the other way round: the smoother weighs all edges alike, so a scan with very uneven triangles lost a third of its volume. Any smoothing rounds off sharp edges and thin parts.
  - **Noise in a region:** after `RegionRemesher` smooth only the region, with `LaplacianMeshSmoother.RegionSmooth(mesh, remesher.CurrentBaseTriangles, 2, 0, false, 10, 0.5)` after `BackPropropagate()`. The vertices outside and on the border of the region stay where they are; an open border of the mesh inside the region does move, on a flat plate by up to 0.55 edge lengths. To hold it, use a `LaplacianMeshSmoother` with 10 and `true` on those vertices as above.
  - **More triangles than with false in `RemesherPro`:** about 1.4 times as many (67 models), because the surface that was lost before is still there; per area the number is about the same at the mean edge length of the input (1.04 times), and lower at twice that length (0.87 times).
  - Gain: on two sets of 200 Thingi10K models, 88 % and 85 % fewer sample points in narrow gaps end up filled, and 77 % and 69 % fewer in thin walls end up outside.
  - Price: about 12 % more triangles and 12 to 15 % more time per model (without held creases about 40 %, as thin parts that vanished before are now remeshed); 1.3 to 2.4 percentage points fewer edges near the target length.
  - Held rims: of 2,560 remeshed cones and tapered cylinders none crossed itself (108 with false).
  - Knife edges (the rim of a flat lens, a trailing edge: two sides that meet at less than about 26 degrees): their vertices are not smoothed, and a collapse beside the edge takes the other vertex. On 420 flat lenses, petals and wings without held creases this kept about 96 % of the volume (36 to 48 % with false).
  - Creases (two edges of a vertex that bend by more than 45 degrees the same way): their vertices move only along the crease, so two boxes with a narrow gap mostly stay apart also without held creases. Not always if the gap is below about 2 % of an edge: of 96 random pairs 14 cross without a projection target and 7 with one (none with false, but there the boxes shrink), none with held creases.
  - Limit: 9 of the 420 results cross themselves (7 with false), with a projection target 15 (80 with false), with held creases 1 (2 with false).
  - **Hold the sharp edges** (`MeshConstraintUtil.PreserveBoundaryAndFeatures`) whenever a part has thin walls or gaps. On 189 thin Thingi10K models 46 plain results without held edges cross themselves (84 with false), with them 25 (60 with false); `GuardedRemesh` removed the crossings of all of them. A plain `Remesher` does not look for crossings.
  - The rims of thin plates still lose a little: use `MeshConstraintUtil.PreserveBoundaryAndFeatures` for them.
  - No guarantee: a gap far narrower than the target edge length can still close where creases meet. `g3cli remesh --keep-gaps false` turns it off. It is also on in `RegionRemesher` and `RemesherPro`; `EdgeLoopRemesher`, the hole fills, the quad mesher and the terrain safety lines have it off.
- **`KeepOpenBorders` (default true; false = the border may shrink, as in 1.0.324):** The open borders of a mesh stay where they are. Border vertices are not smoothed, and a collapse keeps them before the vertices inside; corners of the border (over 45 degrees) stay before the rest. Also on in `RegionRemesher` and `RemesherPro`. Vertices with a constraint follow that constraint, and a `CustomSmoothF` still moves border vertices.
  - Border edges are split and collapsed to the target length like all others, so a curved border is cut a little between its vertices. Each collapse moves it by at most a fifth of the shortest edge length asked for there (several can add up); at a sharper bend, or where the border would run through another piece of border, the short edges stay. The triangles beside a border are somewhat thinner than with false, as its vertices cannot move into better places. To follow the old curve use `MeshConstraintUtil.PreserveBoundaryAndFeatures`; to keep every border edge use `FixAllBoundaryEdges`.
- **`ApplySafePreset()` (opt-in):** Sets `MinTriangleQuality = 0.2` and `PreventSelfIntersections = true`.
- **`GuardedRemesh.Run(mesh, make, run)`:** Runs the remesher without `PreventSelfIntersections`, tests the result exactly and remeshes the input again with the guard only if the result has a crossing that the input did not have, or a closed part moved into or out of another one (`GuardedRemeshStatus` says what happened). Where that rerun is stopped (`RerunBudgetExceeded`, `TooLargeForRerun`), the unguarded result stays, with its crossings or its moved part.
- **`GuardedRemesh` and collapsed parts (opt-in):** a closed part smaller than the target edge length can collapse to a sliver that is still "clean". `Run(..., redoCollapsedParts: true, ...)` checks every closed part and runs again, up to three times, with a finer target for those that are lost, inside out or below half their volume. A part gets no more than about four times its triangles of the input (or 200): a very thin plate can stay collapsed. The report has `CollapsedParts` (still collapsed) and `PartRedoRounds`. The finer runs cost time and triangles and move other parts a little.
- **`GuardedRemesh` and degenerate triangles:** if the final result has a triangle below the degenerate area that the input did not have, the whole procedure is done again with an area floor of `1e-12` for flips and collapses. That result replaces the first only if it has no degenerate triangle, no further defect, no new self-intersection and is at most one `MaxEdgeLength` farther from the input.
- **`GuardedRemesh` rerun:** each pass runs without the guard, then the whole mesh is tested exactly. A pass that made crossings is undone and repeated with the guard only near them, at last everywhere. A pass that turns a closed part inside out, or moves it into or out of another one, is repeated with the guard everywhere, and undone if that does not help.
- **What `GuardedRemesh` does not detect (nor with the guard on everywhere):** two closed parts beside each other that swap places in one pass, open sheets that pass completely through something, and strands that pass each other in the middle, so linked parts can come apart. The result differs from a remesher with `PreventSelfIntersections` on. Subclasses of `Remesher` rerun with the guard everywhere.
- **`GuardedRemesh` budget:** The rerun is stopped at a work budget of exact pair tests (`DefaultMaxRerunWork`, 19.4M, the same on every run). Then the guard runs only near the crossings; such a result is kept (`GuardedRegionRerun`) only if it is clean and at most one `MaxEdgeLength` farther from the input, else the unguarded one stays.

  A part moved into or out of another one gets the guard around the small closed parts in a further round; if the unguarded result has a moved part and no round cures it, the kept result can have it. `maxRerunTriangles` adds a size limit. `g3cli remesh` uses it unless `safe` is set. Measurements: docs/perf/REMESHER_DEFAULT_QUALITY.md.
- **`MaxDeviation` (opt-in band, default 0 = off):** Every triangle a collapse or flip creates, the triangles of a split's projected vertex, and every triangle a smoothing or projection move changes are checked to lie within `MaxDeviation` of the deviation reference. The check is `TriangleDeviationBounds.IsWithin`, as in `Reducer.MaxDeviation`: floating point, without a rounding term.

  A split's halves are not checked (they lie in the old triangles, up to the rounding of the midpoint). Otherwise the operation is refused or the move reverted, and `DeviationRejected` counts it. With the band set, smoothing and projection are buffered so every move is checked (`EnableSmoothInPlace` is ignored).

  The reference is the mesh before the first pass or edge operation, or the one given to `SetDeviationReference`. With the default reference the whole result is checked to lie within the band of the input; with a reference of your own, the input triangles the remesher never touches are not checked and can stay outside it.

  **The guard is one-sided** (result to input): every point of the result is within the band of the input, but not every point of the input is within the band of the result. A feature thinner than the band can still be cut off, so check the other direction with `RemeshCertificate`.

  On 20 Thingi10K meshes at 0.5 % of the diagonal (a run in a session container; a GitHub-hosted re-run is to come), with `MinTriangleQuality = 0.2`, the band cut the mean Hausdorff distance from 0.95 to 0.27 target edge lengths and the self-intersecting pairs from 1962 to 878, at 8.4 times the time of `MinTriangleQuality` alone. The numbers are in the benchmark README section "Remesher.MaxDeviation".
- **`RemeshCertificate.Compute(input, result, maxDeviation)` (a check, changes nothing):** Reports:
  - closed and manifold;
  - exact self-intersecting pairs;
  - certified upper bounds of the Hausdorff distance in both directions (`MeshHausdorffDistance.CertifiedUpper`);
  - components, genus and boundary loops before and after, plus `TopologyChanges`;
  - whether the nesting of closed components is preserved (read by winding numbers: checked, not exact);
  - `Defects` and `NotCleanReason` of the result (`MeshRobustRepair.FindDefects`; `NotClosed` is masked when the input is open);
  - `WithinBand` and `Passed`. `Passed` also needs both Hausdorff computations converged; an empty input or result fails. Boundary loops are compared as totals.

  See [RemeshCertificateExample.cs](../examples/RemeshCertificateExample.cs).
- **Spatially varying edge length (`TargetEdgeLengthF`):** Provide a custom sizing function, or use `RemeshSizing.FromWallThickness` to refine thin walls so opposite faces do not fold through each other.
- **`RemeshSizing.FromCurvature(input, maxDeviation, minEdgeLength)`:** Edges shorter where the surface curves, after Dunyach et al. 2013: L = sqrt(6 eps / k - 3 eps^2), k the largest absolute principal curvature, eps = `maxDeviation`.
  - Creases (above 30 degrees) and boundaries split the input into smooth patches, so a crease is not read as curvature; flat patches get no length of their own (the global target).
  - The lengths are graded (at most 0.3 longer per unit of distance) and at least `minEdgeLength` (default 1e-3 of the diagonal). The global target is the longest edge.
  - **Gain only on mixed curvature:** flat or gently curved parts next to tight curvature (fillets, rounded edges). A surface whose largest curvature is the same everywhere (sphere, cylinder, torus, capsule) gets one length, the uniform target's.
  - **`maxDeviation` is the formula's target, not a bound:** the measured Hausdorff distance of a remesh is about 1.6 to 3 times it on smooth inputs and up to about 5 times on coarse ones (the remesher splits only above 4/3 of the target, (4/3)^2 = 1.8 alone, and the curvature of a faceted input is estimated). Check the result with `RemeshCertificate`.
  - **Cost:** the time follows the triangle count of the passes. On CAD-like inputs with long thin triangles, the first passes split those edges at the field's length and peak at many times the result's count: 10-11x on two Thingi10K meshes (54 s and 23 s in one GitHub-hosted run), up to 290x on procedural sliver cylinders ([REMESH_SIZING.md](../internal/design/REMESH_SIZING.md) section 5).
  - Measured on procedural shapes: rounded boxes and ellipsoids need 0.12 - 0.54 of the triangles of a fine uniform remesh (whose error is slightly smaller), and are better than a uniform remesh with the same count; cylinders, cones, gears and the torus gain nothing ([REMESH_SIZING.md](../internal/design/REMESH_SIZING.md)). Combine with `FromWallThickness` as the smaller of the two: [CurvatureSizingExample.cs](../examples/CurvatureSizingExample.cs).
- **`RemesherPro`:** Extends `Remesher` with active-set `FastestRemesh()`, `SharpEdgeReprojectionRemesh()`, and `FastSplitIteration()`. Queued passes are deterministic across thread counts.

### Quality Post-Pass (`RemeshQualityPass`, opt-in)

- **Namespace & classes:** `gs.RemeshQualityPass`, `gs.RemeshQualityResult`, `gs.RemeshQualityStatus`. A separate step after `Remesher` / `RemesherPro` (their behaviour and defaults are unchanged).
- **What it does:** Visits the triangles below `TargetMinAngleDegrees` (30) worst first and tries needle collapses, cap splits, needle splits, edge flips and vertex relocations. Crease vertices move, are inserted (crease edge split) and removed (crease edge collapsed) along the reference's creases (Hu et al. 2017; Wang et al. 2019). Crease corners, junctions and span ends keep their position.
- **Guarantees:** The smallest angle never drops: an operation is made only if the smallest angle of its triangles rises. The measure is order-independent, so this holds bit for bit. Every triangle the pass makes is certified within `MaxDeviation` of the reference (`TriangleDeviationBounds.IsWithin`, as `Reducer.MaxDeviation`), and every crease edge it makes is certified within it of the reference's crease edges.

  With `TwoSided`, every reference triangle that was within the band at the start stays within it of the result. With `PreventSelfIntersections` (default), no new triangle intersects another (exact test). Serial and deterministic; scale invariant (2^k: bit-identical).
- **No degenerate triangles (#2210):** An operation is refused if a new triangle has an area below the degenerate area of `MeshRobustRepair.NotCleanReason` (1e-12 of the squared bounds diagonal; the pass measures against the bounds of mesh and reference plus the band it may add, with a 1 % margin), and, if the mesh has a triangle that close to that area, if a new vertex leaves the mesh's bounds (`RejectedByDegenerateArea`).

  A split halves a sliver's area without lowering its smallest angle, so clean solids with such slivers (offset or Boolean results) became "degenerate" before. The result is the same as without the guard unless a new triangle comes within its margin of the degenerate area.
- **Limits:** No quality floor is promised. The pass certifies only the triangles it makes: `StartWithinBand` / `ResultWithinBand` report whether the whole mesh is in the band. A remesh that left triangles outside it stays outside there, and the pass does not pull them back.

  `TwoSided` needs a reference of about the mesh's resolution: the triangles of a much coarser reference (a CAD input's few large faces) cannot be certified within the piece budget and are reported as uncovered (`StartWithinBand` false). Acute crease sectors keep their angle: two crease edges meeting at a vertex at angle a bound every triangle between them by a.

  On the 20 Thingi10K meshes of `benchmarks/RemeshQualityBenchmark` (band 0.5 % of the diagonal) the angle at the 1 % rank rises from 9.7 to 11.7 degrees mean (median 5.7 to 6.9), at 1.07 times the remesh's time (`TwoSided` 2.2 times; small CAD-like gears up to 7 times); see [REMESH_QUALITY_PASS.md](../internal/design/REMESH_QUALITY_PASS.md) for the measurements and the reasons it stays below 20.
- **Crease options (opt-in, defaults unchanged):**
  - `PinCreaseCorners` (default true): corners, junctions and ends of crease spans keep their position. False lets them move along the reference's creases, each crease edge kept within `MaxDeviation` of them. The crease band is one-sided, so a cut L-shaped corner can end up to sqrt(2) times farther from the new crease than the crease is from the reference's; that is why the default pins them.
  - `MergeCreases` (default false): collapses an edge between two creases (a needle across a strip narrower than the band), joining the creases. It changes the crease graph, so it is opt-in. Most useful with `PinCreaseCorners = false`.
  - On 20 Thingi10K meshes (1 % worst angle, 9.67 before the pass; a session-container run): default 11.72, free corners 13.18, free corners and merged strips 13.82 ([REMESH_QUALITY_PASS.md](../internal/design/REMESH_QUALITY_PASS.md) section 4).
- **Refusals:** `InvalidInput` (nothing done) for `MaxDeviation` not positive and finite, an empty mesh or reference, the mesh as its own reference, a non-finite vertex, `TargetMinAngleDegrees` or `CreaseAngleDegrees` outside [0, 180], a NaN or negative `MaxTriangleGrowth`, or a negative `MaxPasses`; `RemeshQualityResult.Error` names the cause (#1786; NaN options are refused).
- **Example:** [RemeshQualityExample.cs](../examples/RemeshQualityExample.cs)

```csharp
using gs;

var pass = new RemeshQualityPass(remeshed, input) { MaxDeviation = 0.005 * input.CachedBounds.DiagonalLength };
RemeshQualityResult r = pass.Compute();   // r.MinAngleAfter >= r.MinAngleBefore; r.ResultWithinBand
```


---

## Certified Remeshing (`CertifiedRemesher`)

- **Namespace & classes:** `g3.CertifiedRemesher` (`ResultStatus`, `ViolationCounts`)
- **Input / mutability:** a clean closed mesh (`MeshRobustRepair.NotCleanReason` empty, self-intersections included); the input is not modified, `Result` is a new mesh of samples on the input surface (the input's vertices are not kept).
- **Guarantees & limits:** `Certified` means every check of the certificate held, decided with exact predicates on the final samples: the result is homeomorphic to the input, within `MaxBallRadius` of it both ways, closed, manifold, oriented like the input. `RadiusEdgeBound` is a goal, not part of the certificate: `Certified` does not guarantee it on every triangle when `MinSeparation` blocks a split.

  Sharp creases below about 45 degrees end `Uncertified` (the method needs a smooth or mildly creased surface). Only a `Certified` result is guaranteed; for `Uncertified` and `LimitReached` `Result` is the mesh as it stands. Deterministic, single-threaded; a power-of-two scale of the input scales the result exactly, unless a nonzero result coordinate falls below 2^-970 in magnitude (then `Uncertified`).

  The input is scaled internally by the power of two 2^e of its largest absolute coordinate, and the limits of the settings are relative to it.
- **Example:** [CertifiedRemeshExample.cs](../examples/CertifiedRemeshExample.cs)
- **In a chain:** `ProfileToSolidExample.CertifiedRemesh` ([ProfileToSolidExample.cs](../examples/ProfileToSolidExample.cs)) remeshes an extruded and Boolean-cut solid with 90 degree creases; at its default radius (1/24 of the diagonal) it is Certified.
- **Further reading:** [CERTIFIED_REMESHING.md](../internal/design/CERTIFIED_REMESHING.md) (sections 4, 14.8, 14.9)

```csharp
using g3;

var remesher = new CertifiedRemesher { MaxBallRadius = 0.1 };
remesher.Compute(mesh);
DMesh3 result = remesher.Status == CertifiedRemesher.ResultStatus.Certified ? remesher.Result : null;
```

### Settings, Statuses and Violations

| Member | Meaning |
|---|---|
| `MaxBallRadius` | Required, > 0, at most about 2^509 times 2^e: the largest surface Delaunay ball radius, which is also the distance bound of the result both ways. |
| `RadiusEdgeBound` | Default 1 (angles of at least 30 degrees): the goal for circumradius / shortest edge; its square finite and normal (about 1.5e-154 to 1.3e154). |
| `MinSeparation` | Default 0, meaning `MaxBallRadius / 16`: no sample closer than this to another one; at least 2^-100 times 2^e (not the extent: a mesh far from the origin needs a larger value). |
| `MaxSamples` | Default 2^20, more than 8, at most 2^21 used: the sample budget (8 internal box corners included). |
| `Status` | `NotComputed`, `Certified`, `Uncertified` (violations left; or with `Violations.Total` 0 a nonzero result coordinate below 2^-970), `InvalidInput` (unclean input or a setting out of range; `Result` null; `Error` names the cause), `LimitReached` (more than `MaxSamples` samples needed). Reset at the start of `Compute`. |
| `Violations` | Counts left at the end: `EdgeClause`, `ArcClause`, `CellClause` (the topological ball property), `CornerClause` (too few samples), `FarClause` (beyond `MaxBallRadius`); `Total`. |

Cost: about 160-210 us per output vertex on smooth inputs of about 10k output vertices, plus about 0.25 s per run (`benchmarks/RestrictedDelaunaySpike`, `exact` mode).

<!-- Removed documents, at an earlier commit -->
[o1]: https://github.com/HarmenGrosseDeters/geometry3Sharp/blob/f30fc4b172493fbbe0a9ee4e6cbbd556a96aa0eb/docs/perf/REMESHER_DEFAULT_QUALITY.md
[o2]: https://github.com/HarmenGrosseDeters/geometry3Sharp/blob/f30fc4b172493fbbe0a9ee4e6cbbd556a96aa0eb/docs/design/REDUCER_REMESHER_20.md
[o3]: https://github.com/HarmenGrosseDeters/geometry3Sharp/blob/f30fc4b172493fbbe0a9ee4e6cbbd556a96aa0eb/docs/perf/REMESHER_PHASE2_MEASURED.md
