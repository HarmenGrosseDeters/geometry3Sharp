# Remeshing, Simplification, Smoothing, Deformation & Cutting

This guide covers isotropic triangle remeshing (`Remesher`, `RemesherPro`), certified remeshing (`CertifiedRemesher`), QEM simplification (`Reducer`, `PartitionedReducer`, `MeshEnvelope`), quad-dominant and pure-quad remeshing (`QuadRemesher`), smoothing, handle-based deformation (`ArapMeshDeformer`, `BiharmonicMeshDeformer`), skin weights for bones (`MeshSkinWeights`), and plane cutting (`MeshPlaneCut`).

---

## Common tasks

The samples assume `using g3; using gs;` and a `DMesh3 mesh` of your own.

| I want to | Go to |
|---|---|
| Even triangles of a chosen size | [Remesh](#even-triangles-of-one-size) |
| Fewer triangles | [Simplify](#fewer-triangles) |
| Quads instead of triangles | [Quads](#quads) |
| A smoother surface | [Smooth](#smooth-or-subdivide) |
| Move some vertices and let the rest follow | [Deform](#deform-by-handles) |
| Cut with a plane | [Cut](#cut-with-a-plane) |
| Split into convex parts, eg for physics | [Convex parts](#convex-parts) |

### Even triangles of one size

```csharp
GuardedRemesh.Remesh(mesh, 0.1, out GuardedRemeshReport report);   // changes mesh
if (report.Loss.SurfaceLost)
    Console.WriteLine("parts of the surface were lost");
```

More: [isotropic remeshing](#isotropic-remeshing-remesher-remesherpro), with the settings of `Remesher` itself.

### Fewer triangles

```csharp
var reducer = new Reducer(mesh) { PreventSelfIntersections = true };
reducer.ReduceToTriangleCount(1000);   // changes mesh
```

More: [simplification](#mesh-simplification-reducer-partitionedreducer-meshenvelope).

### Quads

Experimental: it needs `#pragma warning disable G3EXP004`.

```csharp
#pragma warning disable G3EXP004
var quads = new QuadRemesher(mesh) { TargetEdgeLength = 0.3 };
if (quads.Compute() != QuadRemeshStatus.Success)
    Console.WriteLine(quads.Error);
```

More: [quad remeshing](#quad-remeshing-quadremesher-dpolymesh).

### Smooth or subdivide

```csharp
new MeshIterativeSmooth(mesh, mesh.VertexIndices().ToArray()) { Alpha = 0.5, Rounds = 20 }.Smooth();
```

This shrinks the shape a little. More: [smoothing](#surface-smoothing) and
[subdivision](#subdivision-surfaces-catmullclarksubdivision-loopsubdivision).

### Deform by handles

`handles` maps a vertex id to its new position. Give the fixed vertices their old position.

```csharp
var deformed = new ArapMeshDeformer(mesh).Compute(handles);
```

More: [handle-based deformation](#handle-based-deformation).

### Cut with a plane

`SolidPlaneCut` keeps a closed solid closed.

```csharp
var cut = new SolidPlaneCut(mesh, Vector3d.Zero, Vector3d.AxisZ);
if (cut.Compute())
    Console.WriteLine($"{cut.Status}");
```

More: [cutting a solid](#cutting-a-solid-solidplanecut).

### Convex parts

```csharp
var parts = new MeshConvexDecomposition(mesh) { ConcavityThreshold = 0.01 };
parts.Compute();
```

More: [convex decomposition](#approximate-convex-decomposition-meshconvexdecomposition).

---

## Overview

| Task | Classes | Mutability | Example |
|---|---|---|---|
| Isotropic triangle remeshing | `g3.Remesher`, `gs.RemesherPro`, `g3.RegionRemesher`, `g3.EdgeLoopRemesher` | In-place | [RemeshExample.cs](../examples/RemeshExample.cs) |
| Certified remeshing (homeomorphic, two-sided distance bound) | `g3.CertifiedRemesher` | New mesh | [CertifiedRemeshExample.cs](../examples/CertifiedRemeshExample.cs) |
| QEM simplification & certified deviation | `g3.Reducer`, `gs.PartitionedReducer`, `gs.MeshEnvelope` | In-place (`PartitionedReducer`: new mesh) | [SimplificationExample.cs](../examples/SimplificationExample.cs) |
| Quad-dominant & pure-quad remeshing | `gs.QuadRemesher`, `g3.DPolyMesh`, `g3.PolyMeshIO` | New `DPolyMesh` | [QuadRemeshExample.cs](../examples/QuadRemeshExample.cs) |
| Subdivision surfaces (Catmull-Clark, Loop) | `gs.CatmullClarkSubdivision`, `gs.LoopSubdivision`, `gs.SubdivisionBoundaryMode` | New mesh | [SubdivisionExample.cs](../examples/SubdivisionExample.cs) |
| Surface smoothing | `g3.MeshIterativeSmooth`, `g3.LaplacianMeshSmoother` | In-place | [SmoothingExample.cs](../examples/SmoothingExample.cs) |
| Handle-based deformation | `g3.ArapMeshDeformer`, `g3.BiharmonicMeshDeformer`, `g3.LaplacianMeshDeformer` | New (`ArapMeshDeformer`, `BiharmonicMeshDeformer`: `Compute(...).Mesh`) / in-place (`LaplacianMeshDeformer.SolveAndUpdateMesh`) | [DeformationExample.cs](../examples/DeformationExample.cs) |
| Skin weights for given bones, bending by them | `g3.MeshSkinWeights` | New (`BoneIndex`, `Weight`; `Deform`: new mesh) | [SkinWeightsExample.cs](../examples/SkinWeightsExample.cs) |
| Plane cut & cap | `g3.MeshPlaneCut` | In-place | [PlaneCutExample.cs](../examples/PlaneCutExample.cs) |
| Plane cut of a solid into two closed solids | `gs.SolidPlaneCut` | New meshes | [SolidPlaneCutExample.cs](../examples/SolidPlaneCutExample.cs) |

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
- **`Remesher` and `RemesherPro` say how much is left:** `ClosedVolumeRatio` is the volume of the closed parts after the passes so far divided by that before, and `LostVolume` is true if it is off by more than 25 %. Both come from sums that the check for inverting passes makes anyway, so they cost no time and change no result. Read the ratio yourself at long edges: at twice the mean edge length 6 of 10 closed models were off by more than 5 %, and only one by more than 25 %. An open mesh gives NaN.
  - Limits: one number for the whole mesh, so a small part that is eaten beside a large one hardly shows; open meshes give NaN. `RemeshLoss` and the report of `GuardedRemesh` compare each part.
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

  Before the guards of issue #1578, `PreventNormalFlips` held 1 to 11 triangles facing against the input surface and self-intersections in passes 3 to 7 (the same box at a 1 % target and 10 passes: 807 inverted triangles of 103946), from flat triangles that collapses left and from smoothing and projection moves; now it holds none at any pass (`RemesherPreventNormalFlipsTests`), also on a 1 % target.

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
- **`KeepNarrowGaps` (default true; false = the smoothing and collapses of 1.0.324):** Stays closer to the surface, so that narrow gaps stay open and thin walls keep their thickness.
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
  - Border edges are split and collapsed to the target length like all others, so a curved border is cut a little between its vertices. Where that would run it through another piece of border, as at a narrow slit, the short edges stay. The triangles beside a border are somewhat thinner than with false, as its vertices cannot move into better places. To follow the old curve use `MeshConstraintUtil.PreserveBoundaryAndFeatures`; to keep every border edge use `FixAllBoundaryEdges`.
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

---

## Mesh Simplification (`Reducer`, `PartitionedReducer`, `MeshEnvelope`)

- **Namespace & classes:** `g3.Reducer`, `gs.PartitionedReducer`, `gs.MeshEnvelope`
- **Input / mutability:** `Reducer` modifies `DMesh3` in place. `PartitionedReducer` returns a new simplified mesh without attributes.
- **NaN or infinite coordinates:** `Reducer` reduces around such vertices and reports how many it found in `NonFiniteVertices`; check it, the mesh is not usable as it is.
- **How far off the result is:** `TargetReached` is false if a triangle or vertex count could not be reached; every part is then reduced as far as it goes. `LargestErrorEstimate` estimates the largest distance the surface moved, in mesh units, from the planes each vertex stands for (typically a half to a quarter of the true distance). Some percent of the model's size means that whole parts have lost their shape, as happens to models of many small parts at strong reductions.
- **Sheets with two sides** (leaves or cloth with every triangle front and back, welded at the rim) keep their rim like a boundary, also with `PreserveBoundaryShape = false`. The two sides must have their vertices at the same places (the sides may differ by about 1 % of an edge length); folds and thin edges of solids are treated like any other surface.
- **Self-intersections (`CheckSelfIntersections`, default on):** the `ReduceTo...` methods check their result exactly. Only if it has more crossing pairs than the input, the mesh is restored and reduced again with `PreventSelfIntersections`; every other result is that of the plain reduction, bit for bit. `CheckStatus` says `Clean`, `Repeated`, `CrossingsLeft` (with `CrossingPairsLeft`) or `NotChecked`.
  - `CrossingsLeft` means no more crossing pairs than in the input, not that they are the input's own: new ones can be there where old ones vanished. Pairs are counted up to 100,000 (a `CrossingPairsLeft` of 100,001 means more); if input and result both have more, there is no repeat. A cancel of `Progress` ends a count that is under way (`NotChecked`); shapes of many long thin parts close together can take over a minute there.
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
- **`PartitionedReducer` (opt-in):** Runs `ReduceToMaxQuadricError` across 8 fixed slabs in parallel. Deterministic for any thread count (differs from serial `Reducer`), best suited for `PreventSelfIntersections` on meshes above ~20k triangles; does not preserve attributes; boundaries stay near their place, but their vertices move and are removed as others.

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

- **Before the first `Compute()`:** `QuadRemesher.Status` and `CrossField.Status` are `NotComputed` (they were `Success`, so a field whose `Compute()` was never called looked usable, #1786); a `Compute()` that throws leaves `NotComputed` too (also in the second run on the refined copy of a closed input). `QuadRemesher.FieldStatus` is `NotComputed` when the run was refused before a field was computed or given.
- **A given `Field` or `Frames` and a coarse closed input (S4, #1786):** the retry on a refined copy requires both options to be null because a supplied `Field` or `Frames` belongs to `Mesh`. If a closed input reports `NoFaces` with either option supplied, the error explains why the retry was skipped and suggests using a finer mesh or leaving both options null.

  On the union of two boxes turned by 3 degrees, the supplied field gives `NoFaces` and the remesher's own field succeeds after refinement with a closed result (#2094). A box cut by a box turned by 10 degrees also gives `NoFaces` with a supplied field, and succeeds after refinement with crease preservation off.

  Giving a mesh with edges below `TargetEdgeLength` is not enough: in the probes the given field also failed on remeshed Boolean results at 0.02 to 0.05 edge length (target 0.1) whose own field needed thousands of refinement splits, and worked where the own field needed none (the union of two cube spheres with 16 edge vertices, target 0.1: [QuadRemeshExample.CrossFieldThenQuads](../examples/QuadRemeshExample.cs); the same spheres with 12 edge vertices fail at target 0.1 and succeed from 0.15).

  The same field computed with the parameters of the remesher (`AlignCreases` = `PreserveCreases` or `AlignCreases`, `CurvatureAlignment`, `CreaseAngleDegrees`) gave the same result bit for bit as the remesher's own in the measured chains (the remesher runs its own field on a copy scaled by a power of two and a given field in the units of the mesh, so this is observed, not guaranteed).
- **A given `Field`:** it must be computed successfully (else `FieldFailed`, with `FieldStatus` its status and an error that says so) and its mesh must have the vertex ids and the triangles (ids and vertex indices) of `Mesh` (else `InvalidInput`; a copy of `Mesh` passes, also with moved vertices; positions are not compared).
- **Options:** `MaxFaceSides` below 3, negative `Sweeps`, `MiddleRegularization` below 1e-6, NaN or negative `MismatchLimit` or `CollapseLength`, and a NaN `SizeAdaptationMinGain` are `InvalidInput` naming the option (they failed later with another cause, or changed the result silently). `CrossField` returns its new `InvalidInput` for no mesh, `ConstraintWeight` not positive and finite (0 or NaN dropped the boundary and crease alignment), `CurvatureAlignment` or `Tolerance` not non-negative and finite, or `CreaseAngleDegrees` outside [0, 180].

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
- **Crease ladder (`RetryAlignCreases`, #2535, off by default):** A closed input still refused after all of the above is run again with `AlignCreases` on at each angle of `AlignCreasesLadder` (default 60, then 45 degrees); the first run that closes with the input's Euler characteristic and component count wins, `AlignCreasesRung` is its angle (0: unused), and results that close without it are unchanged bit for bit. `FeaturePreservingRemeshedCopy` keeps the creases fixed in the isotropic copy of the remesh tier.
- **Crease ladder: yield and limits:** It closes 49 of 163 failures on Thingi10K (22 of 72 on 417 unseen models) and 12 of 48 on two ABC chunks. A closed result can deviate from the input more than the default path in a tail: `ResultDeviation` reports the two-sided vertex deviation in target edges (10 of 50 closures exceed 0.5, default successes have median 0.8). Each rung is a whole extra pipeline (median 43 s per closed model, up to 144 s).
- The adapted edge gives more faces than asked (median 1.4 times, more for very thin walls), costs the thickness and one more run, and leaves results that closed before bit-identical. Models whose walls are at least half an edge thick close in 98 % of the cases ([perf][o6]).
- **Refined copy limit (#2227):** The refined copy is also given up (the first run's result stays) once it has more than 4 times the larger of two estimates (8 triangles per `maxEdge`^2 of area, and the input's triangles plus 4 per `maxEdge` of every edge's length; `maxEdge` is half the target) plus 1000 triangles, which a mesh with needle triangles (edges that are not split) can reach: 40 s for 52 input triangles before.
- **Refinement that stands still (#3342):** Next to a needle triangle, a split can give a new edge of the same length without end. After 32 rounds in which the squared length of the longest edge does not halve, the copy is given up; before, it ran up to the limit above first (11 s for 1,842 triangles, now 0.4 s). Results stay bit-identical.
- **Closed coverage (#2227):** A closed input whose closed result covers less than `MinOpenCoverage` (0.5) of its area, eg with whole components missing, reports `NoFaces` with those faces in `Result`, as an open input does (the area of a face is its fan from the first vertex, so a very coarse result counts a little less than its surface; a supplied `Field` or `Frames` does not exempt it).
- **Closed topology (#2535):** A closed input whose closed result does not match the input's Euler characteristic or edge-connected component count reports `NoFaces` with those faces in `Result` (`QuadRemesher.TopologyRefusal`, also enforced by `QuadHoleFill.TryClose` and `QuadRemesher.RemeshedRefusal`; a supplied `Field` or `Frames` does not exempt it).

  `UsedEulerCharacteristic` ignores isolated input vertices (matching `PolyMeshMetrics`), so isolated vertices do not cause a `RemeshedRefusal`. Results matching both invariants are bit-identical.
- **Check of the result (`ResultCheck`, #2535, on by default):** A result that closes with the input's topology can still have folded faces or lie far from the input, mostly at walls thinner than a quad. Every result gets `FoldedFaces`, `ResultDistance` (a certified bound of the two-sided Hausdorff distance in target edges) and `NotCleanReason`.
  - `RefuseFolded` (default): a folded or inside-out result of a closed input has the status `NotClean` with the mesh in `Result`. Degenerate faces and a distance above `MaxResultDistance` (default 1) stay a `Success`: read `NotCleanReason`. Open inputs are only reported.
  - `Refuse` also refuses degenerate faces and a distance above `MaxResultDistance`; `Report` refuses nothing, but keeps the second try (set `RetryNotClean = false` to measure only); `Off` gives the results from before the check. With `Off` and `RemeshedCopyKeepsWalls` some inputs that are refused without that option return folded or too distant quads.
- **Second try (`RetryNotClean`, on by default):** A closed input whose result is not clean is run again at 0.85 and then 0.75 times the edge (`SizeFunction` too). The first clean result is taken, with 1.4 to 1.8 times the faces (`FinerScale` tells which).
  - A first result with degenerate faces but no fold gives way only to a nearer one (except with `Refuse`).
  - If none is clean, `RefuseFolded` takes the nearer run without folds in place of a folded first result; otherwise, or if pure quads would be lost, the first result stays.
  - With a given `Field` or `Frames` there is no second try: a folded result is refused.
  - On 417 Thingi10K models, 53 of 111 unclean results become clean. An unclean result costs up to five more runs: two finer ones, and all three again without `RemeshedCopyKeepsWalls`. With `Parallel` (default) they run side by side and share their common steps, with the same result: 23 to 104 s on three such models of 1,600 to 226,730 triangles at 2 % of the diagonal (4 cores), about three times one run. If the first finer run is clean, the others were in vain (processor time, not waiting time). `RetryNotClean = false` saves them all.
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

---

## Surface Smoothing

- **Namespace & classes:** `g3.MeshIterativeSmooth`, `g3.LaplacianMeshSmoother`
- **Input / mutability:** Modifies `DMesh3` in place.
- **Guarantees & limits:** `MeshIterativeSmooth` applies iterative Laplacian smoothing with uniform, cotangent, or mean-value weights. `LaplacianMeshSmoother` solves a global soft-constrained sparse system centered at the mesh bounding box (so results are translation-invariant even at UTM coordinates).
- **Example:** [SmoothingExample.cs](../examples/SmoothingExample.cs)

---

## Handle-Based Deformation

- **Example:** [DeformationExample.cs](../examples/DeformationExample.cs)

| Class | Energy / properties | Rotation invariance | Further reading |
|---|---|---|---|
| `g3.ArapMeshDeformer` | As-rigid-as-possible local/global iteration, nonnegative cotan weights, Anderson acceleration with energy safeguard, exact handle positions | **Yes** (compatible with rotations of mesh and targets) | [ARAP_DEFORMATION.md](../internal/design/ARAP_DEFORMATION.md) |
| `g3.BiharmonicMeshDeformer` | Minimizes squared cotangent Laplacian, exact handle positions, equivariant under similarity transforms, bounded by `MaxMatrixContributions` | No (use `ArapMeshDeformer` for large rotations) | [BIHARMONIC_DEFORMATION.md](../internal/design/BIHARMONIC_DEFORMATION.md) |
| `g3.LaplacianMeshDeformer` | Basic Laplacian deformation with soft constraints; edge weights from the valences (nearly uniform). To drag a handle, keep the instance: with the same constrained vertices and weights a further solve is cheaper on up to about 100,000 vertices | No | — |

Both `ArapMeshDeformer` and `BiharmonicMeshDeformer` report an explicit `Status` and a `Residual` in their `ResultInfo` (ARAP: the largest normalized vertex motion of the last iteration, a stopping heuristic; biharmonic: the largest free-vertex gradient over an absolute contribution bound, a backward-error check). For ill-conditioned sliver meshes, `BiharmonicMeshDeformer` escalates from normal equations to an un-squared Schur / sparse QR solve gated by forward-error checks, or returns `LinearSolveFailed` cleanly instead of silent inaccuracy.

An ARAP `Success` means that a stopping rule was met. `ResultInfo.StoppedOnEnergy` is true when it was the energy rule (`EnergyTolerance`, on by default), which is weaker than the motion rule: on hard motions the surface can still be several edge lengths away from where a solve with `EnergyTolerance = 0` ends. Check `Converged` and `StoppedOnEnergy` where the pose matters.

`ArapMeshDeformer` has no contact term: a deformation of a few edge lengths often makes the surface cross itself, also when the solve converged (about half of the one-step motions on a Thingi10K sample; [measurement][o7]).

`Options.CheckSelfIntersections = true` on both `ArapMeshDeformer` and `BiharmonicMeshDeformer` runs the exact check on the returned mesh and reports `ResultInfo.SelfIntersections` (`NotChecked`, `Clean`, `Intersects`, or `InputIntersects` when the input already intersects; default `false`, bit-identical when off).

Repeated calls on the same instance (or `ArapMeshDeformer.Prepare` + `Solve`) reuse the box tree and rest-pose verdict.

`Options.BacktrackToClean = true` goes one step further: if the result intersects and the input does not, the handle displacement is scaled by a fraction found by `BacktrackSteps` bisections (default 6) and the clean solve replaces the result. `ResultInfo.HandleFraction` is that fraction (below 1 the handles are NOT at the requested positions and `Success` means converged at the scaled handles; 0 means a copy of the input). Intersection is not monotone in the fraction, so it is a clean fraction, not the largest one.

`BacktrackTrialIterations` (default 0: the trials use `MaxIterations`) limits the iterations of each trial; 20 halves the cost on real meshes (about 3.5x instead of 7x a plain solve) while the check still guarantees the returned mesh, but the returned pose is then less converged and its `Status` is `MaxIterations` unless the trial converged earlier. A positive value replaces `MaxIterations` for the trials, also upwards.

The mesh a backtrack returns is certified clean, not always the converged ARAP pose at its fraction: on Thingi10K the converged pose at the returned fraction is itself clean in 79.5 % of the cases with 50 iterations per trial (the former default; measured before the default became 200 with the energy stop) and in 63.7 % with 20 (#2708). Raise `MaxIterations` if the pose quality matters more than the time.

`Options.EnergyTolerance` (default 1e-6; 0 turns it off and gives the strict motion test alone) is an energy-based stop, together with `MaxIterations` (default 200): the solve ends with `Success` when the energy fell by at most that fraction over the last `EnergyWindow` (default 5) iterations. With the defaults (tolerance 1e-6, `MaxIterations = 200`) a solve reaches on real meshes the accuracy of 200 fixed iterations at about 1.2x the time of the former default of 50 (the strict motion test leaves 84 % of 50-iteration solves at `MaxIterations`). It judges the energy only, not the pose.

`Options.QuasiNewtonHistory` (default 0, off; 1 to 32, 5 measured) replaces the Anderson acceleration by a preconditioned L-BFGS step with `QuasiNewtonHalvings` (default 4) step halvings; the energy never rises.

On 56 slow-tail motions (32 Thingi10K models where the default was still more than 1 % above the best energy after 200 iterations) it reached 1e-4 of the best energy in a median 2.2 times less time (95 % CI 1.9 to 2.6; a lower bound, the default did not reach it on 27 of 56 within 2000 iterations); on easy motions the result is equal and the time was up to 1.22 times at the 90th percentile.

Thingi10K only, no drag or warm start measured. [Details](../internal/design/ARAP_DEFORMATION.md).

Large bends and twists often do not finish within the default 200 iterations and end with `Status` `MaxIterations`. On 100 Thingi10K models this was 33 % of such solves (handles moved by 10 % or 30 % of the diagonal, or a 90 degree twist), and 21 % with `QuasiNewtonHistory = 5`.

To finish more, set `QuasiNewtonHistory = 5`, raise `MaxIterations`, or both: of 18 unfinished solves, `MaxIterations = 1000` finished 9, 3000 finished 16, and 1000 with the quasi-Newton step finished 17. This costs time (up to about a minute per 1000 iterations at 58k triangles), and the quasi-Newton step flips slightly more triangles.

`Options.VerifyContinuousPath` (default `false`; bit-identical when off) checks the linear vertex path with `MeshSweepCollision` (`MinSeparation == 0`, `ContinuousPathParallel = true`), catching tunneling missed by discrete checks (`PathIntersects` + `FirstContactTime`; `IterationLimit` is conservatively treated as contact, coordinates beyond `2^1000` return `NumericalRange`). With single-step `BacktrackToClean`, `FirstContactTime` stays `+infinity` because the returned pose is clean.

`ComputePath` and `SolvePath` require `steps >= 1`, return `Status.StoppedAtContact` on intersecting input or blocked steps, and map `FirstContactTime` into `[HandleFraction, 1]` (an estimate from the failed trial sweep after backtracking, not a certified global lower bound).

---

## Skin Weights for Bones (`MeshSkinWeights`)

- **Experimental:** needs `#pragma warning disable G3EXP003` (see the README).
- **Namespace & class:** `g3.MeshSkinWeights`
- **Input / mutability:** A mesh and its bones as segments (`Segment3d`) with the joints inside the body. The mesh is not modified; it can be open, in many pieces and self-intersecting. Bones are not searched for or moved.
- **Result:** Four bones per vertex id in `BoneIndex` (strongest first, -1 for unused) and their shares in `Weight` (sum 1), as game engines take them. `Compute()` returns false with a `ResultStatus` otherwise.
- **Method:** Heat (Baran and Popović 2007): each point of a closed surface is warmed by the nearest bone it sees through the inside, and the heat spreads over the surface. That surface is a remeshed solid of the mesh with `SolidResolution` cells along the longest side (default 160). Set `ClosedMesh = mesh` if the mesh is closed, free of inner walls and finely enough divided around the joints.
- **Example:** [SkinWeightsExample.cs](../examples/SkinWeightsExample.cs)

Three settings carry what the segments alone do not say:

| Setting | Meaning | Without it |
|---|---|---|
| `BoneGroups` | One number per bone: 0 for the trunk, one number per limb. No vertex follows two limbs, and a separate piece of the mesh follows only the limbs that run through it, or, if only the trunk does (a jacket, a vest), the bones that start in it | Legs that touch pull each other, a hand pulls the robe it rests on |
| `BoneAreas` | Triangles that stand for a bone besides its segment, eg the flat area between shoulders and hips for the trunk | The sides of a wide trunk follow the arms and legs |
| `AllowedBones` | Which vertex may follow which bone | Long hair that lies on the shoulders follows the arms |

`Deform(rotations, translations)` moves a copy of the mesh by one rigid motion per bone. `Blending.DualQuaternion` (default; Kavan et al. 2008) keeps the thickness of a joint, `Blending.Linear` is what most game engines do. On six free figures a forearm twisted by 120 degrees keeps 100 % of its thickness at the elbow with dual quaternions and 65 to 71 % with linear blending; an elbow bent by 130 degrees keeps 92 to 99 % and 76 to 82 % (mean distance of the shared vertices from the nearer bone).

**Experimental:** the class may change. The weights can put a vertex on the wrong limb without saying so; look at the bent mesh. Known cases and what to do:

| Case | What happens | What to do |
|---|---|---|
| A vest or jacket and a limb split into several bones | A short bone of the limb can run through the garment, which then follows the whole limb, also a hand in front of it | One bone per upper arm and thigh, or `AllowedBones` for the garment |
| Limbs that touch (inner thighs) | A vertex on the line of contact can follow the other limb | Set `BoneGroups`; a few vertices on that line can still go to the wrong side. `AllowedBones` decides them |
| Held or worn objects (sword, bag) | No bone runs through a sword, so its tip follows the body part it comes near | Keep the object a separate piece and allow it only the bone that holds it (`AllowedBones`) |
| Loose plates (armour, thigh plates) | A plate beside another limb can follow that limb | The same: `AllowedBones` with the bone the plate is fixed to |
| A large body around thin limbs | The body near the limbs follows them | `AllowedBones` with the trunk bones for the body |
| Gaps and limbs thinner than a cell of the solid | They are not seen | Raise `SolidResolution` (time and memory grow with its square) |
| Two parts buried in each other | A hidden vertex can take the weights of the other part | Mostly invisible; otherwise `AllowedBones` |

`Deform` has no contact term: the inside of a sharp bend crosses itself. Measured on 20 figures from six makers, posed over a recorded walk with their own bones: on 18 of them 95 % of the vertices end within 4 % of the figure's height of where its own weights put them. The other two are a fruit with thin limbs (13 %) and a robot in a fighting pose (4.3 %). Six of the 20 have some vertices on a wrong limb ([#3714](https://github.com/HarmenGrosseDeters/geometry3Sharp/issues/3714)).

---

## Plane Cutting (`MeshPlaneCut`)

- **Namespace & class:** `g3.MeshPlaneCut`
- **Input / mutability:** Modifies `DMesh3` in place, removing the positive half-space (`planeNormal` side) and returning `CutLoops` and `CutSpans`.
- **Guarantees & limits:** Uses a scale-relative collapse tolerance (`RelativeDegenerateEdgeTol = 1e-6 * diagonal` when `DegenerateEdgeTol` is at its default) and avoids overflow up to `2^1020`, keeping cuts scale-invariant. `FillHoles()` optionally caps the closed `CutLoops` (see Caps); open `CutSpans` are not filled.
- **Caps (`FillHoles`):** A loop gets a `SimpleHoleFiller` cap (one triangle for 3 vertices, else a fan around a new centroid vertex) where the fan cannot cross itself. Nested loops (torus, tube) and loops that are not star-shaped are triangulated in the plane, without new vertices; a section that crosses itself still gets fans.
- **Bad caps:** `FillHoles()` returns `false` and sets `CapNotClean` when a cap is degenerate or crosses the mesh or another cap (e.g. nested shells that face the same way). The caps stay in the mesh. Caps that only touch other parts do not count.
- **Marked defects (`CutDefects`):** `FillHoles()` can return `true` for a half that is not clean at the cut. `CutDefects` says why, with the flags of `MeshRobustRepair.FindDefects`: `DegenerateTriangles` (mostly from a plane a tiny distance beside a vertex or a face; on real solids with mostly difficult planes the common case), `Bowties` (two sheets meet in one vertex on the plane), `SelfIntersections` (a cap crosses or touches a triangle, or collapsing a very short cut edge moved a wall into another one).
- **Not reported:** defects that the input already has, and open `CutSpans`. For a clean closed input, where `FillHoles()` returns `true`, `CutDefects == None` says the same as `MeshRobustRepair.NotCleanReason(mesh) == ""`, up to the rounding of the new cut points and inside-out crumbs below about 1e-8 of the size; the full check costs about as much as the cut.
- **Which one to use:** `SolidPlaneCut` for closed solids that go on to a boolean, offset or tet mesher; `MeshPlaneCut` for open meshes, for edits in place, or where tiny triangles do no harm.
- **Example:** [PlaneCutExample.cs](../examples/PlaneCutExample.cs)

### Cutting a solid (`SolidPlaneCut`)

- **Namespace & class:** `gs.SolidPlaneCut`
- **Input / mutability:** A closed, consistently oriented mesh, not changed. `PlaneNormal` may have any length and points to the side of `Removed`.
- **Output:** `Kept` and `Removed`, both new compact meshes; `ComputeRemoved = false` leaves out the second. `KeptKind` / `RemovedKind` say `Empty`, `Solid`, or `SolidWithContacts` (the half touches itself in the plane, at points or along edges).
- **Guarantees:** `Compute()` returns `true` only when each half passed the checks of `MeshRobustRepair.NotCleanReason` (closed, manifold, no degenerate triangles, no crossings), contacts of the exact half excepted. Hollow spaces stay hollow.
- **Method:** The halves of `MeshPlaneCut` are checked, their volume too. If one fails, both come from the exact boolean against a half space (`IsExact`). Then shells that cross, or lie inside each other facing the same way, become one solid.
- **Matching cut faces (`CutFacesMatch`):** when `true`, the cut faces of both halves are the same triangles, reversed, with the same corners bit for bit, so the exact union of the halves is the solid again, without a wall inside. This is so for most planes. It is `false` where `IsExact` is `true` (a plane in a face, or a check that fails), where a thin layer counts as `Empty`, and rarely for coordinates near their rounding: the faces can then differ by a rounding, and a union can keep both inside the solid. With `IsExact` most triangles of the two faces are the same all the same.
- **Moved corners (`LargestMove`):** 0 for nearly all planes: every corner of the halves is at its place, up to rounding. A plane less than about 1e-6 of the diagonal beside a corner can leave parts too narrow for a clean solid. The points of the cut there are then joined, and `LargestMove` gives the largest distance (an upper bound for the corners). Pieces of an earlier cut then no longer fit there exactly: put the plane through the corner, or farther away. `NaN` where `IsExact` is `true`: those coordinates are rounded once more, by up to about 1e-5 of the diagonal.
- **Planes across an axis:** where the normal has one component only, every corner of the cut face has the coordinate of the plane exactly, unless moving a corner of the solid onto it would fold a triangle. The face also stays flat when a half is cut again, so the pieces of several such cuts join too.
- **Several oblique planes:** corners on an oblique plane are rounded, so a second cut that divides both halves at different places leaves hair-thin gaps between the first cut faces.
- **Limits:** Parts thinner than about 1e-6 of the diagonal beside larger ones (a plane just beside a face) may be dropped or deformed, and such a cut can also be refused. A layer below 1e-10 of the diagonal, as beside a large face, usually counts as `Empty`: where its walls (the parts of the input triangles there) are partly degenerate. Then the other half needs the exact way only if its own checks fail or a shell lies inside another that faces the same way. The exact way needs coordinates between about 2^-200 and 2^200.
- **Too thin or too far:** `Failed` also for a solid with a mean thickness (twice the volume over the area) below 1e-8 of the diagonal, or below a thousand roundings of its coordinates. `InvalidInput` also for a `PlaneOrigin` so far away that its rounding leaves the plane open; give a point near the mesh.
- **Refusals:** `Status` and `Error` say why: `InvalidInput`, `OpenInput`, `InconsistentOrientation` (also an inside-out component that is no hollow; a hollow that breaks through the surface may count as one), or `Failed`. Repair the mesh first with `MeshRobustRepair`.
- **Solids stored with both sides of every triangle** cancel to nothing in the winding number. By default (`ReadOneSide`) the cut uses a copy with the side that faces out; `DoubledInput` names such parts and says with `UnclearSides` that the side was a guess. See [booleans-and-imprint.md](booleans-and-imprint.md).
- **Many planes:** `SolidPlaneCut.CutEach(mesh, origins, normals)` cuts one mesh with each plane on its own (in parallel from as many planes as cores) and returns one object per plane with its `Status` and the `HalfKind` of both halves. The results are those of single cuts, bit for bit. Single objects are also safe on several threads: one object per plane, the mesh shared and unchanged.
- **Attributes:** With triangle groups the cut faces of both halves get `CutGroupID`; all other triangles keep their group. A mesh without groups gives halves without groups and `CutGroupID` = -1; set `TagCutFaces = true` to get group 1 on the cut faces and 0 elsewhere. `CutEach` has no such setting: call `EnableTriangleGroups()` on the mesh first. Vertex normals, colors and UVs are kept only while `IsExact` is `false`.
- **2D cut-face polygons with holes (`g3.PlanarFacePolygons`):** **Experimental:** the class may change. Extracts 2D `GeneralPolygon2d` regions (CCW outer rings, CW holes, plus `PlaneFrame`) from planar triangle groups (`CutGroupID`) or explicit triangle lists (`PlanarFacePolygons.FindPlanarTriangles`).
- **Example:** [SolidPlaneCutExample.cs](../examples/SolidPlaneCutExample.cs)

```csharp
using g3;
using gs;

var copy = new DMesh3(solid, bCompact: true);
if (!copy.HasTriangleGroups)
    copy.EnableTriangleGroups(0);                 // for CutEach; a single cut can set TagCutFaces instead

var cut = new SolidPlaneCut(copy, origin, normal) { ComputeRemoved = true };
if (cut.Compute() && cut.Status == SolidPlaneCut.CutStatus.Success) {
    // cut.KeptKind / cut.RemovedKind are SolidPlaneCut.HalfKind (Empty, Solid, SolidWithContacts)
    int cutGroup = cut.CutGroupID;
}
SolidPlaneCut[] batch = SolidPlaneCut.CutEach(copy, origins, normals);
```

### Cutting a solid with several planes at once

To cut a solid into pieces that fit together, or that are joined again later, cut with all planes in one `ExactMeshPartition` instead of cutting the pieces of one `SolidPlaneCut` again with the next plane.

- **Why:** each cut rounds its new corners to `double`. On an oblique plane the next cut then divides the two sides of the first cut face at slightly different places, which leaves hair-thin gaps or overlaps. An exact union keeps them, and with them a part of the cut faces inside the solid. Only pieces of cuts across the coordinate axes can be cut one after the other without this.
- **How:** the inputs are the solid and, for each plane, a box with one face in the plane that reaches over the solid. `Rule = PartitionMaterialRule.Custom` with a `MaterialOf` that returns 0 outside the solid (`w[0] <= 0`) and otherwise the number of the piece, chosen by the sides of the planes (`w[i + 1] > 0`). `ExtractMaterial` gives each piece as a closed mesh.
- **Result:** two neighbouring pieces have the same triangles, reversed, on their common face, with the same corners bit for bit, for planes in any direction.
- **A plane for some pieces only:** give the parts on both sides of the plane the same number where it does not count, eg a second cut at another height in each half of the first.
- **Check:** set `StrictRounding = true`, or look at `RoundingClean`, as for every partition.
- **Planes that meet or coincide:** two planes with the same place but rounded differently leave a third piece of almost no volume between them; give each plane once. Planes that meet in one line or point can leave pieces of almost no volume there, or be refused with `RoundingNotClean`. Parts with the same number that only touch along an edge give one piece that touches itself there.
- **Cost:** about 1.5 to 3 times the time of single cuts one after the other for three planes (10 models of Thingi10K). It grows faster than the number of planes: for many parallel planes, cutting `SolidPlaneCut` halves again one after the other is faster (40 planes through a box: 2.4 s against 0.2 s).
- **Example:** [CutSolidByPlanesExample.cs](../examples/CutSolidByPlanesExample.cs)

---

## Approximate Convex Decomposition (`MeshConvexDecomposition`)

- **Namespace & class:** `gs.MeshConvexDecomposition` (`ConvexDecompositionPiece`, `ConvexDecompositionStatus`, `ConvexSearchStrategy`, `ConvexPlaneSearchMode`).
- **Input contract:** Clean, closed, consistently oriented, self-intersection-free solid (`MeshRobustRepair.NotCleanReason(mesh, checkSelfIntersections: true) == ""`). Non-clean inputs are refused with `NotCleanInput` without silent auto-repair; call `MeshRobustRepair` explicitly beforehand.
- **Algorithm & guarantees:** Centered exact power-of-two working frame (`2^k` bit-identical), deterministic area-weighted PCA (3-regime spectral symmetry + skewness sign) plus top concave-edge planes, fast uncapped Tier-1 plane probing inside CoACD-style MCTS, direct exact Tier-2 general-plane cutting (`ExactPlaneCut`), certified `MeshHausdorffDistance` leaf/merge acceptance, overlap-free greedy merge (`PreventHullOverlap`), and outward-conservative `MaxVerticesPerHull` simplification. Exceeding `MaxHulls` or `MaxDepth` returns `BudgetExceeded` with clean best-effort pieces.
- **`MaxHulls` and hull triangles:** `MaxHulls` limits the merged result; while splitting there may be up to twice as many pieces. Hulls are closed and convex by an exact test. Where a vertex lies on a hull edge between two others up to rounding, the hull is made larger by a few 1e-8 of its diagonal instead of keeping a triangle without area there; the part stays inside, and the exact hull is kept where the larger one would reach into a neighbour. A few triangles can still have almost no area; skip them where a normal per triangle is needed.
- **Parts with several shells:** `MergeHulls` also joins pieces of the same solid across a gap within the threshold, so one `Part` can have several shells under one hull. Separate solids of the input are joined only where they touch.
- **Small parts far from the origin:** a part of a few millimetres at UTM coordinates (in metres) is only resolved to about 1e-6 of its size there. Its hulls can overlap by more than the contact tolerance (1e-8 of the size), which returns `CutFailed`. Move such a part to the origin first.
- **Overlap & failure contract:** With `PreventHullOverlap = true` (default), sibling overlaps are resolved before merging and pairwise interior disjointness is re-verified in the caller frame; unresolved overlap (or overlap introduced by `MaxVerticesPerHull`) returns `CutFailed` (or `BudgetExceeded` if budget caps stopped resolution) with best-effort `Pieces` still populated. Each cut half is repaired independently, so output parts are individually clean watertight solids but need not conform across cut seams.
- **Other failure statuses:** A split whose ranked planes and offset nudges use up the cap of 64 exact-cut attempts returns `CutFailed`. The final concavity guard returns `BudgetExceeded` when `MaxConcavity` is non-finite or above the threshold, also without a cap hit.
- **Example:** [ConvexDecompositionExample.cs](../examples/ConvexDecompositionExample.cs)
- **Design & pre-registration:** [CONVEX_DECOMPOSITION.md](../internal/design/CONVEX_DECOMPOSITION.md), issue [#3084](https://github.com/HarmenGrosseDeters/geometry3Sharp/issues/3084).

---

## 3D Parametric Splines and Rail Sweeps

- **Namespace & classes:** `g3.NURBSCurve3`, `g3.CatmullRomCurve3` (`CatmullRomParameterization`), `g3.RailSweepGenerator` (`RailFrameMode`, `RailSweepStatus`, `RailSweepResult`, `RailFrame`).
- **3D NURBS (`NURBSCurve3`):** Arbitrary degree >= 1, positive weights, explicit knots, clamped open uniform (`CreateOpenUniform`), C^(p-1) periodic closed loops (`CreatePeriodicClosed`), exact rational circular arcs and circles (`CreateCircularArc`, `CreateCircle`), Boehm knot insertion (`InsertKnot`; sets `IsPeriodic = false` while keeping `IsClosed = true` on periodic loops), adaptive chord/angle tessellation (`SampleAdaptive`), and closest-point projection (`ClosestParameter`).
- **`SampleAdaptive` margin:** Because `SampleAdaptive` checks three interior points per span (midpoint and quarter points), the true curve can exceed `maxChordError` slightly (up to ~5 %).
- **Scale & precision:** Evaluation uses shifted, power-of-two scaled homogeneous 4D coordinates (Cox-de Boor / Piegl & Tiller) with per-span active weight scaling; positions, derivatives up to third order, tangents, curvature, and torsion remain finite across `2^-540`, `2^540`, and `1e8`. Read-only evaluation is thread-safe. `ArcLength` and `SampleArcLength` use adaptive 8-point Gauss-Legendre quadrature per span, subdividing until the two halves agree with the whole so strongly weighted rational curves stay accurate.
- **3D Catmull-Rom (`CatmullRomCurve3`):** Supports `Uniform`, `Centripetal` (default, cusp-free), and `Chordal` knot spacing over open curves and closed loops (including 2-point loops). Uses Barry-Goldman pyramidal evaluation in local relative edge deltas with exponent tracking (no absolute phantom-point synthesis), avoiding overflow at `1e308` and chord ratios of `1e-160:1e160`.
- **Rail sweeps (`RailSweepGenerator`):** Sweeps any `GeneralPolygon2d` (non-convex outer ring and optional holes) or `Polygon2d` along a `PolyLine3d`, `NURBSCurve3`, `CatmullRomCurve3`, or `IReadOnlyList<Vector3d>` rail. Default framing uses double-reflection Rotation Minimizing Frames (Wang et al. 2008) with zero 180-degree Frenet flips through inflection points.
- **Modes & laws:** Supports `RotationMinimizing`, `FixedUpVector`, and `GuideCurve` modes, closed-loop twist closure (`CloseLoopTwist`), `InitialNormal` (overrides station 0 across all modes), and callbacks `TwistRadiansF`, `ScaleF`, and `Scale2DF`. On a closed loop (`ClosedLoop = true`), `TwistRadiansF(1) - TwistRadiansF(0)` must be an integer multiple of `2 * Math.PI` and combined scale at `s = 1` must match `s = 0` so the closing segment does not unwind or pinch (otherwise `Compute()` returns `InvalidInput`).
- **Corner mitering:** `MiterLimit` (default `2.0`, at least `1`; `1.0` disables widening) matches `TubeGenerator.MiterLimit`: corner rings widen by `1 / cos(turn/2)` in the bend plane, capped by `MiterLimit` and half the shorter adjacent segment, falling back to unwidened bisector or chord rings where a segment would fold. Corners that could not be widened to `1 / cos(turn/2)` (locally narrowing the cross-section) are counted in `RailSweepResult.ClampedMiterCornerCount`.
- **Caps & groups:** Open rails receive watertight locked-boundary end caps via `ConstrainedDelaunayMesh2` with exact 1-to-1 wall-to-cap vertex matching and no Steiner points. Face groups are `WallGroupId = 1`, `HoleWallGroupId = 2`, `StartCapGroupId = 3`, and `EndCapGroupId = 4`. Normalized `[0, 1]` UVs avoid `float` overflow; closed rings/loops share seam vertices without duplication, wrapping back to 0 across the closing quad.
- **Verification & limits:** `SmoothNormals = false` omits vertex normals rather than splitting seams, preserving watertight topology.

  `VerifyClean` defaults to `true`: closed sweeps (`ClosedLoop` or `Capped`) run `MeshRobustRepair.NotCleanReason`, while uncapped open sweeps (`!ClosedLoop && !Capped`) run `MeshRobustRepair.FindDefects` excluding `NotClosed` so clean open tubes return `Success` while self-intersections, degenerates, bowties, and orientation defects return `NotClean`.

  Setting `VerifyClean = false` returns `SuccessUnverified` (`CleanlinessVerified = false`). Supports `ProgressCancel` and instance reuse.
- **Sharp corners on finely sampled rails:** Where rail segments near a sharp corner are short relative to the profile radius (for example, a right angle with segments of `0.25` and a profile of radius `1`), the swept wall self-intersects and `Compute()` refuses it with `RailSweepStatus.NotClean`. Use fewer points around the corner or a smaller profile.
- **Example:** [RailSweepExample.cs](../examples/RailSweepExample.cs)

### `RailSweepGenerator` vs `TubeGenerator`

| Feature | `TubeGenerator` (upstream `MeshGenerator`) | `RailSweepGenerator` |
|---|---|---|
| Profile | Single `Polygon2d` outer ring | `GeneralPolygon2d` (non-convex outer ring + optional holes) or `Polygon2d` |
| End caps | Fan around `CapCenter` (foldovers on non-convex profiles) | Locked-boundary `ConstrainedDelaunayMesh2` (watertight, no Steiner points) |
| Frames & laws | `Frame3f` parallel alignment (float); loop twist spread | Double-precision double-reflection RMF, `FixedUpVector`, `GuideCurve`, `TwistRadiansF`, `ScaleF`, `Scale2DF` |
| Corner mitering | `MiterLimit` (default `2.0`, `>= 1`) | Same `MiterLimit` rule and default (`2.0`, `>= 1`), scaled in `2^-railExp` space, reporting `ClampedMiterCornerCount` |
| Errors & checks | Throws on bad count/limit; no self-intersection check | Typed `RailSweepResult`; `VerifyClean = true` default (`NotClean` / `SuccessUnverified`), `ProgressCancel` |
| Precision & seam | Float `Frame3f` (`ROBUSTNESS_SWEEP` S10); duplicates seam by default (`NoSharedVertices = true`) | Shifted double precision (`2^-540`, `2^540`, `1e8`); shared seam vertices, `[0, 1]` UVs |
| When to pick | Simple convex tube on moderate coordinates using `MeshGenerator` API | Non-convex/hole profiles, spline rails, twist/scale laws, extreme scales, or verified-clean solids |

---

## End-to-End Showcase

- [Showcase B: Lightweight Bracket with Gyroid Infill & Certified LOD](showcases/lightweight-part.md) combines parametric `ExactMesh` CSG, inward `MeshMiteredOffset` shell construction, Gyroid `TpmsLattice` infill, `MeshTetrahedralization`, crease-preserving `QuadRemesher` (`PolyMeshIO` OBJ/PLY), and `Reducer` decimation certified with `MeshHausdorffDistance` and `MeshEnvelope`.

<!-- Removed documents, at an earlier commit -->
[o1]: https://github.com/HarmenGrosseDeters/geometry3Sharp/blob/f30fc4b172493fbbe0a9ee4e6cbbd556a96aa0eb/docs/perf/REMESHER_DEFAULT_QUALITY.md

[o2]: https://github.com/HarmenGrosseDeters/geometry3Sharp/blob/f30fc4b172493fbbe0a9ee4e6cbbd556a96aa0eb/docs/design/REDUCER_REMESHER_20.md

[o3]: https://github.com/HarmenGrosseDeters/geometry3Sharp/blob/f30fc4b172493fbbe0a9ee4e6cbbd556a96aa0eb/docs/perf/REMESHER_PHASE2_MEASURED.md

[o4]: https://github.com/HarmenGrosseDeters/geometry3Sharp/blob/f30fc4b172493fbbe0a9ee4e6cbbd556a96aa0eb/docs/design/BOUNDED_SIMPLIFICATION.md

[o5]: https://github.com/HarmenGrosseDeters/geometry3Sharp/blob/f30fc4b172493fbbe0a9ee4e6cbbd556a96aa0eb/docs/perf/QUAD_REMESHER_THINGI10K.md

[o6]: https://github.com/HarmenGrosseDeters/geometry3Sharp/blob/f30fc4b172493fbbe0a9ee4e6cbbd556a96aa0eb/docs/perf/QUAD_REFERENCE_THINGI10K.md

[o7]: https://github.com/HarmenGrosseDeters/geometry3Sharp/blob/f30fc4b172493fbbe0a9ee4e6cbbd556a96aa0eb/docs/research/ARAP_CLEARANCE_GUARD_SPIKE_2026-12.md
