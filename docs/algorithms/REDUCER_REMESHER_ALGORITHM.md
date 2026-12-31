# Reducer and Remesher: the algorithms, phase by phase

`Reducer` makes a triangle mesh smaller. `Remesher` makes its triangles more even. Both change the mesh by small local steps, and both can be told not to let the surface cross itself. This note explains how each works, what each step promises, where it can go wrong, and which decisions were taken. It follows the format of the [boolean algorithm](BOOLEAN_ALGORITHM.md) note.

**Terms.** A *collapse* merges the two ends of an edge into one vertex and removes the triangles beside the edge. A *flip* replaces the edge between two triangles by the other diagonal. A *split* puts a new vertex in the middle of an edge. *SI* means self-intersection. A mesh is *clean* when `MeshRobustRepair.NotCleanReason` finds nothing: closed, consistently oriented, manifold, no degenerate triangle, no part inside out, no SI.

## 0. Overview

Neither class is exact: positions are doubles and the quality checks are floating-point tests. Only the SI guards use the exact triangle-triangle test, on the pairs that a fast filter cannot clear.

```
Reducer.ReduceToTriangleCount / ReduceToVertexCount / ReduceToMaxQuadricError / ReduceToEdgeLength
  R0 setup -> R1 quadrics -> R2 queue -> loop { R3 take the cheapest edge -> R4 tests -> R5 collapse
  -> R6 update the neighbours } -> R7 finish

Remesher.BasicRemeshPass                 (the caller repeats it; the library has no pass count)
  M0 setup -> M1 edge operations -> M2 smoothing -> M3 projection -> M4 inside-out check
GuardedRemesh                            (remesh without the SI guard; guard only if the result crosses itself)
```

| Property | Reducer | Remesher |
|---|---|---|
| Steps | edge collapse, vertex moved to the cheapest position | split, collapse, flip, smoothing, projection |
| Order | cheapest quadric error first | all edges once per sweep in a scattered fixed order |
| Shape checks | flip, fold, turn against the input; triangle area floor | `MinTriangleQuality` (default 0.2), flip and fold checks |
| SI protection | `PreventSelfIntersections` | `PreventSelfIntersections`, or `GuardedRemesh` |
| Defaults | no SI guard | no SI guard; `SeparateSweeps` and `KeepNarrowGaps` on |

Three ideas carry both. Every operation passes a list of tests before it happens. The SI guards are local: only the triangles an operation creates are tested, against the others nearby. And because a guard costs time, `GuardedRemesh` first runs without it and guards only where that run failed.

## 1. R0 Reducer setup

**Contract.** In: a `DMesh3`, a target (triangle count, vertex count, largest quadric error, or edge length) and options. Out: the tables of the loop; the mesh is unchanged. An empty mesh returns at once, and cancellation is checked between steps.

**Algorithm.**

```
pair vertices at equal positions (only PairCoincidentVertices); build what the options need:
deviation reference (MaxDeviation), triangle grid (PreventSelfIntersections), part list (same),
boundary vertices, reference normals (PreventFoldOver)
```

**Names**: `Reducer.DoReduce`, `ensure_vertex_pairs`, `ensure_deviation_reference`, `ensure_triangle_grid`, `ensure_parts`, `ensure_obstacle_deg_cache`, `Precompute`, `ensure_reference_normals`.

**Pitfalls.** `KeepClearOf` (stay away from another mesh) works only together with `PreventSelfIntersections`, because it is tested there; it cannot be combined with `PairCoincidentVertices`. A subclass that moves vertices in `OnEdgeCollapse` leaves the triangle grid stale.

## 2. R1 Vertex quadrics

A *quadric* measures, for a point, the sum of squared distances to a set of planes. Each vertex gets one from the planes of its triangles.

**Contract.** Out: one quadric per vertex, computed around the centre of the mesh's box and, for very large or very small meshes, scaled by a power of two. So a mesh scaled by 2^k gives the same result bit for bit.

```
for each triangle t:      Q_t = plane quadric of t;  add area(t) * Q_t to its three vertices
for each boundary edge:   add a plane through the edge, perpendicular to its triangle, with a large weight
for each rim edge:        the same
if FeatureAngle > 0:      at edges sharper than it, add the planes of both triangles with a large weight
```

`AreaWeightedQuadrics` (default on) weights by area. `PreserveBoundaryShape` (default on) adds the boundary planes with `BoundaryQuadricWeight` (100). `FeatureAngle` is 0 (off) by default. A *rim* is the edge where the two sides of a sheet meet: its two triangles lie back to back (the normals' dot product is below -0.99), and another vertex lies at the place of one of the third vertices (within 1 % of its distance from the edge), in the same connected part, facing the other way and not joined to it by an edge. A fold in a closed mesh and the thin edge of a solid are no rims: there no vertex has a double. In a body stored twice every vertex has one, but in the other copy. A rim is held whatever `PreserveBoundaryShape` says. `PartitionedReducer` adds the boundary planes but lets the vertices move, because its cuts are boundaries too.

**Names**: `InitializeVertexQuadrics`, `AreaWeightedQuadrics`, `BoundaryQuadricWeight`, `FeatureAngle`, `FeatureQuadricWeight`, `QuadricError`.

**Pitfall.** A sliver or zero-area input triangle has a plane of unreliable direction and almost no weight.

## 3. R2 Queue

**Contract.** Out: every edge in a priority queue, ordered by the error its collapse would have at the best position.

```
in parallel for each edge (a,b):  Q = Q_a + Q_b;  p = best position;  err = Q(p)
scale all errors by one power of two, so that float priorities keep their resolution at any size
sort, then insert
```

The best position is the minimum of the quadric, pulled slightly to the edge's midpoint (`QuadricRegularization`, 1e-6). If there is no minimum, the best of the two ends and the midpoint is taken. The same happens, with the edge put back into the queue, when a collapse that passed all checks would place its vertex outside the box of the input by more than a tenth of the box's diagonal. It is asked only then: queued points far outside are common beside flattish faces, are hardly ever used, and give the right order. A boundary vertex keeps its place when `PreserveBoundaryShape` is on.

An error of 0 or less counts as no error (below zero it is rounding). Such edges go first, and among them the one whose two vertices have the fewest edges, so the collapses spread over a flat area instead of building one vertex with thousands of edges (#4644).

**Names**: `InitializeQueue`, `edge_quadric`, `OptimalPoint`, `priority_scale_for`, `queue_priority`, `IndexPriorityQueue`, `QuadricRegularization`.

**Pitfall.** The error must be that of the point the collapse will use. With a fixed vertex that is this vertex, not the best point: ranked by the best point, an edge from a crease to a fixed vertex inside a flat face counts as free, is taken first and pulls the crease into the face (`ReducerPinnedOrderTests`).

**Pitfall.** A quadric measures the distance to planes, not to triangles. Nearly parallel planes meet far outside the mesh at almost no error: the limit stops that. A sheet with two sides (front and back, welded at the rim) has no boundary edge, and all planes at its rim are its own: without the rim planes it shrinks and slides away at no error (#4622).

**Pitfall.** Equal priorities come out in an order that depends only on the data but is not the order of the edge ids.

## 4. R3 Taking the next edge

```
while the queue is not empty and the target is not reached:
    eid = Dequeue();  if the edge still exists: try to collapse it
```

The loop ends at the triangle count or vertex count, or when the cheapest error exceeds the allowed quadric error. For `ReduceToEdgeLength` an edge longer than the limit is rejected in R4.

An edge that a test rejects leaves the queue. It comes back only if a collapse nearby updates it (R6), so a call can stop above its target.

**A count that can't be reached (#4686).** Some parts can't give up their triangles: a closed part keeps 4, a net of bars most of what it has. The queue goes on with what is left, the large parts, until these are at their last triangles too, and the count is missed all the same.

```
before the first collapse with an error estimate above 1 % of the diagonal (at the point it really uses): copy the mesh; from then on log the collapses
at the end, if the count is missed:
    from the copy, repeat logged collapses while the estimate stays at or below 1 %
    or the mesh has more than 1.25 times the lowest count
```

So the result is a state the run went through, the same bit for bit as asking for that count. It costs one copy of the mesh and no second run. It is not done with `MaxDeviation`, which holds the shape itself, and not in derived classes, which may keep a state of their own.

**Names**: `Reducer.DoReduce`, `Dequeue`, `CollapseEdge`, `hold_before_large_error`, `step_back_if_missed`, `StepBackError`, `StepBackTriangles`.

**Pitfall.** A count just above the lowest possible one is reached, and then costs the shape as before. `LargestErrorEstimate` says so.

## 5. R4 Collapse tests

**Contract.** In: an edge and the proposed position. Out: accept or reject; the mesh is not changed. An accepted collapse keeps the mesh manifold, respects constraints and the boundary, creates no flipped or folded triangle, and stays within the limits the options set.

The tests run in this order; the first failure ends the attempt:

```
constrained edge, flat component, edge length
constraints and boundary rules; pinched (bowtie) vertices; paired vertices
choose the position; quadric limit
flip, invalid and fold test (also: no triangle below the area floor, optional MinCollapseTriangleQuality)
a small closed part must not turn inside out
with the SI guard: the valence limit
deviation limit (MaxDeviation)
self-intersection test and obstacle test (PreventSelfIntersections, section 6)
jump over another part (section 6)
two-sided coverage (MaxDeviationTwoSided)
```

Three defaults keep the output usable:

- `MinCollapseTriangleAreaRelative` (1e-12 of the squared box diagonal): no collapse creates a triangle that the cleanliness check would call degenerate.
- `MinComponentVolumeRelative` (1e-9): a closed part with almost no volume is left untouched, because a collapse could turn it inside out.
- `PreventFoldOver` (on): triangles may not fold back against the input's normals.

`MinCollapseTriangleQuality` is off by default. An internal valence limit (`SelfIntersectionValenceLimit`, 64) stops the guard from becoming slow around vertices with very many triangles.

**Names**: `Reducer.CollapseEdge`, `can_collapse_constraints`, `collapse_creates_flip_invalid_or_fold`, `collapse_inverts_closed_shell_to_tet`, `collapse_within_deviation`, `collapse_blocked_by_valence`, `collapse_creates_intersection`, `MinCollapseTriangleAreaRelative`, `MinComponentVolumeRelative`, `MinCollapseTriangleQuality`, `PreventFoldOver`.

**Deviation limit.** `MaxDeviation` guarantees that the result lies within this distance of the input; the reverse direction is kept by `MaxDeviationTwoSided` (on by default), without which a thin spike can be cut off. Large flat faces of the input are recognised (`FlatRegions`), so a new triangle on one is decided by the face's border without visiting every input triangle below it. Details are in [BOUNDED_SIMPLIFICATION.md](https://github.com/HarmenGrosseDeters/geometry3Sharp/blob/f30fc4b172493fbbe0a9ee4e6cbbd556a96aa0eb/docs/design/BOUNDED_SIMPLIFICATION.md).

## 6. The SI guard of the Reducer

**Contract.** If the mesh has no self-intersection before, it has none after an accepted collapse.

```
new = the triangles around a and b with the vertex moved, without the two that disappear
if two of the new triangles cross each other: reject
for each other triangle near the new ones (uniform grid):
    fast filters; if they cannot clear the pair, the exact test; if it crosses: reject
```

A collapse can also carry the surface *over* another part of the mesh without crossing it before or after, for example over a small closed part inside. The guard therefore keeps track of the separate parts (`PartSides`) and refuses such collapses. A mesh with one part needs no such check.

**Names**: `collapse_creates_intersection`, `si_candidate`, `TriangleHashGrid`, `TriangleTriangleFilter`, `update_triangle_grid`, `PartSides`.

**Cost.** On large real models the guarded reduction took about 3 to 4 times as long as the plain one, mostly in grid upkeep and in visiting candidates, not in the exact test (measured December 2026).

## 7. R5 Collapse and R6 neighbour update

```
collapse the edge in the DMesh3; move the kept vertex to the position; update the grid
the kept vertex takes the quadric of the collapsed edge
for each edge around it: recompute quadric, position and priority; put it back into the queue
```

The quadrics are added up, not recomputed from the current planes; this is the usual approximation of quadric simplification.

**Names**: `DMesh3.CollapseEdge`, `UpdateNeighbours`, `update_triangle_grid`, `OnEdgeCollapse`.

## 8. R7 Finish and variants

With a projection target, `Reproject` moves the vertices back onto it at the end. It is not guarded against self-intersection and not covered by `MaxDeviation`.

**The shape before the count.** A count says nothing about the shape, and neither the quadrics nor the queue compare the result with the input (Garland's thesis, 3.1: no guaranteed error bounds). So `ReduceToTriangleCount` and `ReduceToVertexCount` do it at the end (`KeepShape`): points of both meshes are measured against the other (`SimplifiedShape`, up to 2,000 vertices, triangle centres and edge middles each; then exactly, with `MeshHausdorffDistance`, if they find 0.04 to 2 %), and the volume of the closed parts, each counted positive, whether the mesh has open parts too or not. Beyond 2 % of the diagonal, 5 % of the volume of all closed parts or 25 % of that of one larger part the shape counts as lost, and `reduce_and_keep_shape` restores the input and reduces it again with two guards per collapse:

- The volume (`collapse_changes_volume_too_far`): the sum of all changes stays within 5 %, and that of each larger part within 25 %. Where only the volume was lost this guard is tried alone first, because it costs next to nothing. Thin walls can lose most of their volume within 2 %, and a smaller distance limit alone kept far more triangles there (396 of 396 instead of 198 on a table with chairs).
- The limit per part is for parts that are lost beside a large one: a chair leg has hardly any of the volume of the room. It holds for closed parts whose box has at least a tenth of the diagonal and that fill at least 0.001 of its cube. On 40 web models at three counts it took the results with such a part from 23 to 0 of 120, for 0.8 % more triangles.
- The exact measurement comes in two steps, coarse until no place can be beyond the limit, and finer only if that stays open. The points alone are not enough: one web model was 5.2 % off where they found 0.8 %.
- `MaxDeviation` of 2 % both ways, many times slower. A collapse beyond it is refused and others go on, so the triangles are spent where the shape needs them.

If the measured result still fails (eg with `PairCoincidentVertices`, where the volume guard doesn't apply), the distance limit is halved, up to four times; if none keeps the shape, the result is the try that comes closest to it, the first reduction included. On meshes of more than about 100,000 triangles the first collapses are done without the slow distance guard (`head_start`, in halves down to 50,000 triangles or twice the count), as long as the mesh stays within a quarter of both limits. A plain reduction to the smallest count that keeps the shape, found by bisection, was tried instead: it needs 1.2 times as many triangles in the median.

Variants: `FastCollapsePass` (edges in id order, no queue, no boundary collapses, one round unless more are asked for), `PartitionedReducer` (opt-in, reduces slabs in parallel) and `ReduceToMaxQuadricErrorWithLocalizedReplay` (internal, replays a collapse log inside a region).

**Names**: `KeepShape`, `SimplifiedShape`, `reduce_and_keep_shape`, `collapse_changes_volume_too_far`, `head_start`, `FastCollapsePass`, `PartitionedReducer`, `ReduceToMaxQuadricErrorWithLocalizedReplay`, `Reproject`.

## 9. M0 setup and M1 edge operations

**Contract.** In: a mesh and a target edge length (`SetTargetEdgeLength` sets the bounds to 0.66 and 1.33 times it), optionally a projection target and constraints. A mesh that is empty or has a non-finite vertex is left alone. After several passes, edge lengths are near the target and most vertices have six neighbours.

For each edge the remesher tries, in this order:

```
collapse, if the edge is shorter than the lower bound
flip,     if it makes the vertex valences more regular, removes a degenerate triangle or improves a poor one
split,    if the edge is longer than the upper bound
```

Each has its own guards: with `MinTriangleQuality` above 0 (default 0.2) no operation creates a flat triangle or turns one inside out, and none folds a sharp feature. With `PreventSelfIntersections` none creates a crossing or jumps over another part.

**Separate sweeps** (`SeparateSweeps`, default on). The pass goes over all edges three times: splits only, then collapses only, then flips only. A collapse that would leave an edge longer than the upper bound is refused. In a single walk such a collapse cuts across thin walls and the edge is split again later, which was the source of most crossings on long thin models.

Each sweep first finds the edges it can change, in the order of their ids and on all cores: too short, too long, or a flip that improves the numbers of edges at the vertices or a thin triangle (`may_change`, the first tests of `ProcessEdge`). Then it visits only those and the edges beside each change, in the usual order. The result is the same bit for bit as visiting every edge. A subclass with its own `ProcessEdge` still sees every edge.

**Keeping narrow gaps** (`KeepNarrowGaps`, default on) changes three things: a collapse moves onto one of its ends and not to the midpoint; a collapse may not turn a neighbouring triangle by more than 20 degrees; and smoothing moves vertices only along the surface. It also has rules at sharp bends: a flip may not turn a triangle by more than 30 degrees; at a knife edge (two sides meeting at less than about 26 degrees) a collapse keeps the edge's vertex and smoothing leaves it in place; and a vertex on a crease (a bend of 45 degrees or more) moves only along it.

**Keeping open borders** (`KeepOpenBorders`, default on, also in `RegionRemesher` and `RemesherPro`): all neighbours of a border vertex lie on its inner side, so smoothing would move the border inwards in every pass, and a collapse could remove it. Border vertices without a constraint are therefore not smoothed, and a collapse keeps the end with the higher rank: corner of the border, border, inside. Border edges are still split and collapsed to the target length. A collapse along the border replaces two border edges by one and so moves the border across a triangle; it is refused if another border vertex lies in that triangle, else the border would cross itself at slits and between holes. `RemesherPro` projects border vertices only along the normal of the surface around them.

Two further rules need separate sweeps and the quality bound. An edge beside a longer edge that may not be split is not split if that would give a flat triangle. And a move may not turn a flat triangle against its neighbours.

`SeparateSweeps` and `KeepNarrowGaps` are also on in `RegionRemesher` and `RemesherPro` (#4607), where the queued passes of `RemesherPro` keep one walk over the edges and take only the limit on collapses. They are off in `EdgeLoopRemesher` and the hole fills. The quad mesher first makes its remeshed copy with both (without these rules at sharp bends) and falls back to a copy without (`RemeshedCopyKeepsWalls`).

**Names**: `Remesher.BasicRemeshPass`, `ProcessEdge`, `collapse_creates_flat`, `collapse_stays_near`, `collapse_turns_from_ring`, `collapse_creates_feature_fold`, `flip_inverts_normals`, `flip_turns_from_ring`, `flip_creates_degenerate`, `flip_improves_poor`, `flip_turns_triangle`, `border_rank`, `has_flat_neighbour`, `split_flattens_at_fixed_edge`, `split_creates_intersection_counted`, `update_after_split`, `ApplySafePreset`, `DegenerateFlipQuality`, `MinTriangleQuality`, `PreventCoincidentSplits`.

**Known weaknesses.** Collapses are refused next to fixed crease junctions, so slivers can remain there however many passes run. A split copies the orientation of its parent, so splitting a triangle that is already turned over keeps the fold.

**Decisions.** The default `MinTriangleQuality` of 0.2 replaced "off": with 0, most results on real models had degenerate triangles. A stricter preset with the SI guard is available (`ApplySafePreset`) but not the default, because of its cost.

## 10. M2 smoothing, M3 projection, M4 inside-out check

**Smoothing** moves each free vertex towards the average of its neighbours (uniform, cotangent or mean-value weights). Fixed vertices stay; a vertex on a constrained curve moves along the curve, and curve ends and junctions stay.

**Projection** then moves vertices back onto the target surface, either right after smoothing (`Inline`) or as a separate step (`AfterRefinement`, default). A guarded move tries the full step, then half, a quarter and an eighth.

Moves are collected first and applied together, because several good single moves can together flip a triangle. Such moves are reverted until none is left; then moves that would leave the deviation band; then, with the SI guard, moves that would cause a crossing.

**Inside-out check** (`RejectInvertingPasses`, default on). If a pass turns a closed part inside out, the mesh and constraints are restored and the pass is repeated with that part held as it is. Without other parts, the pass is dropped. This happens when the target edge length is far above the wall thickness.

**Names**: `ComputeSmoothedVertexPos`, `FullSmoothPass_Buffer`, `FullSmoothPass_InPlace`, `FullProjectionPass`, `guarded_projection`, `move_degrades`, `ApplyVertexBuffer`, `revert_flipping_moves`, `revert_band_leaving_moves`, `apply_moves_without_intersections`, `end_inversion_guard`, `RejectInvertingPasses`, `InvertingPartsHeld`, `EnableSmoothInPlace`.

**Volume loss** is reported, never changed: `ClosedVolumeRatio` and `LostVolume` (more than 25 % change), `OpenAreaRatio` for the parts with a border, `PartsLost` for each connected part, and `RemeshLoss`, which also checks that the input still lies within one target edge length of the result.

**Pitfalls.** `EnableSmoothInPlace` (off by default) applies moves one by one and then runs no SI check. A smoothing move can turn a sliver by less than 90 degrees, which passes the flip test; over several passes thin rims can fold this way.

## 11. The SI guard of the Remesher and `GuardedRemesh`

With `PreventSelfIntersections`, every edge operation is tested as in section 6 (without the valence limit), and smoothing and projection moves are accepted only if they cause no crossing.

`GuardedRemesh.Run` avoids paying for the guard where it is not needed:

```
r = remesh without the guard;  if r has no crossing: keep it                       (Unguarded)
if the input already crosses itself, or r is too large for a rerun: keep r
rerun with checked passes, within a work budget (DefaultMaxRerunWork pair tests)    (GuardedRerun)
if the budget runs out: rerun with the guard only near the crossings; keep it only
    if it is clean of crossings and no worse than r                                 (GuardedRegionRerun)
otherwise keep r                                                                    (RerunBudgetExceeded)
```

If the result has degenerate triangles that the input did not have, the whole run is repeated with a minimum triangle area, and the repeat is kept only if it is no worse.

A *checked pass* runs the pass without the guard, then tests the whole mesh exactly. If there are crossings, it restores the mesh and repeats the pass with the guard only near them, widening the region each time; after five such tries the guard applies everywhere.

The end test of a checked pass finds every crossing that is left, but not a passage that leaves none. There it detects a closed part that turned inside out, and a closed part that is now on another side of a closed part (`ShellNesting`). Not detected: two parts side by side that swap places, or an open sheet that passes through something. The `ShellNesting` comparison protects only the `GuardedRerun` result: an `Unguarded` result is kept as soon as it has no crossing, and `GuardedRegionRerun` checks crossings and distance, not nesting. (The inside-out check of section 10 runs in all of them.)

An overload of `GuardedRemesh.Run` with `redoCollapsedParts` remeshes again, with shorter edges, where a closed part collapsed.

**Names**: `GuardedRemesh`, `GuardedRemeshStatus`, `GuardWork`, `DefaultMaxRerunWork`, `RegionRerun`, `CheckedPasses`, `GuardRegion`, `ShellNesting`, `SelfIntersectionsRejected`.

**Cost and reach.** With the guard everywhere, none of 86 clean real models ended with a crossing. A guarded run takes several times as long as an unguarded one. On a Thingi10K sample a bit over half of the unguarded results were already clean, so the rest paid the rerun (measured December 2026, [REMESHER_DEFAULT_QUALITY.md](https://github.com/HarmenGrosseDeters/geometry3Sharp/blob/f30fc4b172493fbbe0a9ee4e6cbbd556a96aa0eb/docs/perf/REMESHER_DEFAULT_QUALITY.md)).

## 12. Open questions

1. **Speed.** The reference tool meshoptimizer (MIT, used only as an outside program in a benchmark) reduces several times faster. Tuning the Reducer's loop can save perhaps a third; more needs another algorithm, which would change the output.
2. **Remesher slivers** at crease junctions (section 9, [REMESHER_CREASE_SLIVERS.md](https://github.com/HarmenGrosseDeters/geometry3Sharp/blob/f30fc4b172493fbbe0a9ee4e6cbbd556a96aa0eb/docs/design/REMESHER_CREASE_SLIVERS.md)).
3. **Passages without a crossing** that the checks above do not see, including a closed part that ends on another side of another in an `Unguarded` or `GuardedRegionRerun` result (section 11).
4. **Surface left behind.** The quadric measures how far the new point is from the planes of the old triangles, not how far the old surface is from the new one, so cutting off the end of a thin wall looks almost free. A cost that adds the lost surface cures single models, but on random thin-walled ones it made at least half as many results worse as better, at a quarter of the triangles even more, so it was not taken ([issue 4153](https://github.com/HarmenGrosseDeters/geometry3Sharp/issues/4153)). `MaxDeviation` with `MaxDeviationTwoSided` (the default) bounds the loss, and so does `KeepShape` for a triangle or vertex count (section 8).

## 13. Tests

The result of every path is judged by `MeshRobustRepair.NotCleanReason` and by the distance to the input. Procedural tests:

- Reducer: `ReducerKeepShapeTests`, `ReducerQualityTests`, `ReducerFoldOverTests`, `ReducerScaleInvarianceTests` (2^k scales), `ReducerRobustnessTests`, `ReducerSelfIntersectionValenceTests`, `PartitionedReducerTests`.
- Remesher: `RemeshQualityPassTests`, `RemesherBandTests`, `GuardedRemeshTests`, `CertifiedRemesherTests`.

Real-data runs use the modules `remesh` and `reduce_ext` of `benchmarks/RealDataModulesThingi` on GitHub runners, always with a model of known result.

**Maintenance.** Update a section when a pull request changes its contract or a default. The names in the `**Names**` lines are checked against the code by `tools/check_docs.py`.
