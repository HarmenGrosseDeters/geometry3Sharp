# Reducer and Remesher: the algorithms, phase by phase

This document describes `Reducer` (quadric edge-collapse simplification), `Remesher` (Botsch-Kobbelt isotropic remeshing) and the optional self-intersection (SI) guards inside them, at the level of phases. It is for people who look for defects or speed in these classes and need to know what each phase promises, what it may break and where the open questions are. It follows the format of the boolean algorithm document: per phase a contract, invariants, pseudocode, names, failure modes, decisions and dropped ideas. It has no line numbers.

**Status and evidence.** Written 2026-12-17 against master `909d3057`; corrected through PR #3035 (merged 2026-12-18). Every statement carries one of these tags, or none when it is a plain description that a reader can check in the named function: `[code]` read in the code of master; `[run N]` a GitHub Actions run (rows read from the job logs); `[issue #N]` or `[doc X]` stated there, not re-measured; `(unverified)` not re-checked. PR #3029 (merged 2026-12-17) changed the Reducer SI check. Branches named below (`claude/remesher-rim-folds` and others) are experiments and not on master.

Conventions. "Guard" is an option that rejects a local operation when a check fails. "Clean" means `MeshRobustRepair.NotCleanReason` returns an empty string (closed, consistently oriented, manifold, no degenerate triangle, no SI) `[code]`. "Frames" are the eight transforms of `Similarity.All()` in the invariance harness; the results are bit-identical in the frames that scale by a power of two with identity rotation and zero translation (`IsExact`), and equal up to rounding in the others `[code]`. All real-data numbers are on Thingi10K: 86 small models (up to 40k triangles) and 20 large models (43k to 123k triangles); they are measurements, not proofs.

## 0. Overview

Both classes are local-operation loops on a `DMesh3`. Neither is exact: positions are doubles and every check is a floating-point test; only the SI guards call the exact triangle-triangle predicate, on candidates that a float filter did not clear.

```
Reducer.ReduceToTriangleCount / ReduceToVertexCount / ReduceToMaxQuadricError / ReduceToEdgeLength
  R0 setup -> R1 quadrics -> R2 queue build -> loop { R3 dequeue -> R4 collapse tests (R4b SI guard)
  -> R5 collapse -> R6 neighbour update } -> R7 finish and variants

Remesher.BasicRemeshPass (repeated by the caller; the library has no pass count)
  M0 setup -> M1 edge loop { collapse, then flip, then split, tried in this order on one edge }
  -> M2 smoothing -> M3 projection -> M4 inversion guard (rollback)
  M5 GuardedRemesh around it: remesh unguarded, rerun guarded if the result crosses itself
```

| Property | Reducer | Remesher |
|---|---|---|
| Local operation | edge collapse, vertex moved to the quadric optimum | collapse, flip, split, smoothing, projection |
| Order | priority queue by quadric error | edges in prime-modulo order, vertices in index order |
| Quality checks | flip, fold, reference turn, optional `MinCollapseTriangleQuality` (default 0, off) | `MinTriangleQuality` (default 0.2) and `PreventNormalFlips`, valence rule |
| SI protection | `PreventSelfIntersections` (grid, exact) | `PreventSelfIntersections` (grid, exact), or `GuardedRemesh` |
| Defaults | no SI guard | `MinTriangleQuality` 0.2 (#2671), no SI guard; `SeparateSweeps` and `KeepNarrowGaps` on and `g3cli remesh` with 7 passes (#2229) |

Central ideas. (1) Every operation is rejected by an ordered list of tests. In the Reducer the first failing test ends the attempt; in the Remesher a rejected collapse falls through to the flip and then to the split of the same edge. (2) The SI guards are local: the triangles an operation creates against the other triangles in a uniform grid; no global check runs per operation. (3) A guard that is off costs nothing, so the check-afterwards strategy of `GuardedRemesh` is the default way to get SI-free remeshes. (4) The two classes share a family of checks (flip, fold, ring turn) implemented separately.

## 1. R0 Reducer setup

**Contract**
In: a `DMesh3`, a target (triangle or vertex count, maximum quadric error, or minimum edge length) and options. Out: tables ready for the loop; the mesh is unchanged. An empty mesh returns at once and `Cancelled()` is polled between steps `[code]`.

**Invariants after the phase**
Coincident vertex pairs known (`PairCoincidentVertices`); boundary classification done (`Precompute`); reference normals stored when `PreventFoldOver` is on; the deviation reference (an AABB tree) built when `MaxDeviation` is on; the triangle grid built only when `PreventSelfIntersections` is on, otherwise `triangleGrid` is null `[code]`; the `KeepClearOf` obstacle cache built, and `KeepClearOf` itself tested only inside the SI check, so it does nothing without `PreventSelfIntersections` `[code, per the review of this PR]`.

**Algorithm**
```
ensure_vertex_pairs(); begin_pass(); init_localized_masks()
ensure_deviation_reference(); ensure_triangle_grid(); ensure_obstacle_deg_cache()
Precompute(); ensure_reference_normals()
```

**Names**: `Reducer.DoReduce`, `ensure_vertex_pairs`, `ensure_triangle_grid`, `ensure_deviation_reference`, `ensure_obstacle_deg_cache`, `Precompute`, `ensure_reference_normals`.

**Known failure modes**
A reused instance must reset every cache keyed by mesh state. A subclass that moves vertices in `OnEdgeCollapse` leaves the grid stale, because the grid is updated before the hook runs `[code]`. `KeepClearOf` throws with `PairCoincidentVertices` `[code, per review]`.

**Decisions and dropped ideas**
Each structure is built only when an option needs it, so the plain path pays nothing for the SI and deviation machinery.

## 2. R1 Vertex quadrics

**Contract**
In: the mesh. Out: one symmetric quadric (10 doubles) per vertex, computed in a frame shifted by `quadricOrigin` and scaled by a power of two (`quadricScale`), so that the result is identical for 2^k scales `[code]`.

**Invariants after the phase**
A vertex quadric is the sum of the plane quadrics of its triangles, weighted by area when `AreaWeightedQuadrics` (default true). With `PreserveBoundaryShape` (default true), boundary edges add a plane perpendicular to the triangle with weight `BoundaryQuadricWeight` (100), multiplied by the squared edge length when `AreaWeightedQuadrics` is on. `FeatureAngle` (default 0, off) adds the planes of both adjacent triangles at edges above the angle `[code]`.

**Algorithm**
```
for each triangle t:  Q_t = area(t) * plane_quadric(t);  add Q_t to its three vertices
for each boundary edge e:  add BoundaryQuadricWeight * |e|^2 * quadric(plane through e perpendicular to its triangle)
if FeatureAngle > 0, for each feature edge e: add the planes of both adjacent triangles
```

**Names**: `InitializeVertexQuadrics`, `AreaWeightedQuadrics`, `BoundaryQuadricWeight`, `FeatureAngle`, `QuadricError`.

**Known failure modes**
Sliver and zero-area input triangles give a plane of unreliable direction and almost no weight.

**Decisions and dropped ideas**
Quadrics stay in doubles. The reference tool of section 12 keeps float quadrics (from its public description, unverified).

## 3. R2 Queue build

**Contract**
In: vertex quadrics. Out: `EdgeQueue` (an `IndexPriorityQueue` ordered by a float priority) with one entry per edge, and `EdgeQuadrics[eid]` (summed quadric and optimum position).

**Invariants after the phase**
Every edge has an entry; its priority is the quadric error at the optimum position, multiplied by a power of two chosen from the median of the positive finite errors (`priority_scale_for`), so float priorities keep their resolution at any mesh scale `[code]`.

**Algorithm**
```
parallel for each edge e=(a,b):  Q = Qa + Qb;  p = OptimalPoint(Q, a, b);  err = Q(p)
PriorityScale = priority_scale_for(all err);  prio[e] = float(err * PriorityScale)
Array.Sort(prio, index)  (unstable);  insert in sorted order into the queue
```
`OptimalPoint` first runs a regularised solve (`QuadricRegularization`, default 1e-6, a few proximal iterations from the midpoint) and falls back to the best of the two end points and the midpoint when that fails `[code, per review]`.

**Names**: `InitializeQueue`, `edge_quadric`, `OptimalPoint`, `priority_scale_for`, `EdgeQueue`, `IndexPriorityQueue`, `QuadricRegularization`.

**Known failure modes**
`IndexPriorityQueue` compares only the float priority and `Array.Sort` is unstable, so equal priorities come out in an order that is a function of the data but is not the edge index order `[code]`.

**Decisions and dropped ideas**
Split of the queue build on the 20 large models `[run 50146121805]`, median share of the whole plain run at 50 % of the triangles: compute 3.6 %, priority scale and float conversion 4.3 %, sort 4.4 %, sorted insert 3.9 %, queue build together 16.8 % (range 9.9 to 19.5); at 10 % of the triangles 2.1, 2.7, 2.8, 2.5 and 10.2 %. Within the queue build the sort is the largest piece (26 %), but the four pieces are within a factor of 1.3 of each other, so no piece is a lever above 5 % of the run. Stopped, cause understood.

## 4. R3 Dequeue

**Contract**
In: the queue. Out: the next edge to try.

**Invariants after the phase**
Entries of removed edges stay in the queue and are skipped: 1.9 to 2.9 dequeues per collapse on the large models, 4 % of plain time at 50 % and 7.4 % at 10 % of the triangles `[run 50082922689]`. The loop ends by the termination mode `TriangleCount`, `VertexCount`, `MaxQuadricError` or `MinEdgeLength` (the exact predicate of each mode is unverified).

**Algorithm**
```
while not terminated and the queue is not empty:
    eid = Dequeue()
    if mesh.IsEdge(eid): CollapseEdge(eid)
```

**Names**: `Reducer.DoReduce`, `Dequeue`, `CollapseEdge`.

**Known failure modes**
An edge rejected by a test leaves the queue. It re-enters only when a collapse in its neighbourhood re-inserts it in `UpdateNeighbours` (R6) `[code, per review]`. An edge that stays rejected and whose neighbours do not collapse is not tried again in this call.

**Decisions and dropped ideas**
Removing the entries of collapsed edges instead of skipping them was not tried.

## 5. R4 Collapse tests

**Contract**
In: an edge (a,b) and the proposed new position from `EdgeQuadrics`. Out: accept or reject; the mesh is not changed.

**Invariants after the phase**
An accepted collapse keeps the mesh manifold (links condition, bowtie test), keeps constrained and boundary vertices where they must be, creates no flipped or folded triangle (flip test, `PreventFoldOver`), and with the options on stays within `MaxDeviation`, stays clear of `KeepClearOf` obstacles and creates no crossing. The tests run in a fixed order, and some choose the position (`forceKeep`, the end point fallback), so for the Reducer the order of the tests can change which collapses happen.

**Algorithm**
```
constraints, MinEdgeLength, can_collapse_constraints, boundary rules, bowtie test,
PairCoincidentVertices, forceKeep, position choice (optimum | midpoint | end point), quadric budget (MaxQuadricError)
for each sheet of the edge (one, or two with coincident vertex pairs):
    fused flip + invalid + fold test         (collapse_creates_flip_invalid_or_fold, with edge_flip_metric)
    optional quality test                    (MinCollapseTriangleQuality; default 0 = off)
    reference turn test                      (turns_from_reference)
    deviation test                           (collapse_within_deviation, MaxDeviation)
collapse_blocked_by_valence;  collapse_creates_intersection (R4b, includes the KeepClearOf obstacle test)
two-sided reverseCoverage
```
`TriangleQuality` is the radius ratio 4·sqrt(3)·area over the sum of the squared edge lengths: 1 for an equilateral triangle. `collapse_blocked_by_valence` rejects a collapse whose merged valence exceeds `max(SelfIntersectionValenceLimit, valence of either end)`; the limit is 64 and applies only with the SI guard on `[code]`.

**Names**: `Reducer.CollapseEdge`, `can_collapse_constraints`, `collapse_creates_flip_invalid_or_fold`, `edge_flip_metric`, `turns_from_reference`, `collapse_within_deviation`, `collapse_blocked_by_valence`, `collapse_creates_intersection`, `MinCollapseTriangleQuality`, `PreventFoldOver`, `TriangleQuality`, `SelfIntersectionValenceLimit`.

**Known failure modes**
Zero-area triangles (needles) in results `[run 50082927503]`: on the 86 small models 8 distinct models have zero-area triangles (area over diagonal squared below 1e-12) in the Reducer result, plain and with the SI guard alike; meshoptimizer gives such triangles on 2 of the same 8 (87431, 67919). The inputs are clean, so the Reducer creates them. The smallest area over diagonal squared is 1e-17 to 1e-20, up to 43 per result, mostly on long edges.

Hypotheses, not findings: `MinCollapseTriangleQuality` is 0 by default and the benchmark driver leaves it at 0 `[code]`, so a collapse that keeps the normal's direction can still create a needle; and `collapse_creates_intersection` does not test degenerate new triangles `[per review, unverified]`, which would explain why the guarded results are not cleaner. The births have not been traced to a collapse. Related: #621/#640 rim folds, #1975 valence limit.

**Decisions and dropped ideas**
The flip and fold tests are fused to share the ring walk. About 10 microseconds per collapse; the flip and fold test is 14 % of plain time at 50 % `[run 50082922689]`. A Thingi10K probe of `MinCollapseTriangleQuality` 0.1 and 0.3 is in `REDUCER_REMESHER_20.md` section 8; read it before repeating it.

## 6. R4b The SI guard in the Reducer

**Contract**
In: a collapse that passed the earlier tests. Out: accept or reject; no mutation (the grid is updated after the collapse).

**Invariants after the phase**
If the mesh has no crossing before, it has none after an accepted collapse, up to the exactness of the last test: candidates that the float filter cannot clear go to the exact predicate. The grid holds every triangle of the mesh.

**Algorithm**
```
ring = triangles around a and b
new  = ring triangles with the vertex moved to the new position, without the two removed triangles
if two of the new triangles intersect beyond their shared neighbours: reject
cand = TriangleHashGrid.Query(union of the boxes of the new triangles)
for each candidate c not in the ring (si_candidate):
    skip c if it has a non-finite vertex or is degenerate
    for each new triangle t: edge-line Separates? float filter? exact IntersectsBeyondSharedNeighbours
    if one intersects: reject
```

**Names**: `collapse_creates_intersection`, `si_candidate`, `TriangleHashGrid`, `TriangleTriangleFilter`, `update_triangle_grid`.

**Known failure modes**
Cost. Plain Reducer against guarded on the 20 large models at ratio 0.5 `[run 50117574386]`: guarded time is 3.4 times plain time as the median of per-model ratios (4.1 as the ratio of the summed times). Split of the guarded time, per-model medians from runs with the profile timers off (they do not sum to 100 %): plain work 29 %, setup and grid upkeep 28 %, grid traversal 11 %, per-candidate callbacks 34 %, float filter plus exact test together 15 %. Splits taken with the timers on overstated the callbacks, because a timer costs about as much as the cheap calls.

**Decisions and dropped ideas**
PR #3029 (merged): in-place grid update, a per-version candidate cache and an array for the ring mark; 5 to 7 % of guarded time with identical result hashes on 106 models at two ratios `[runs 50127712997, 50127719024]`. `REDUCER_SPECULATIVE_CERTIFICATION.md` is about `MaxDeviation` (parallel top-K pre-certification), not this guard, and was built, measured slower and dropped `[doc]`.

## 7. R5 Collapse and R6 neighbour update

**Contract**
In: an accepted collapse. Out: the mesh with edge (a,b) merged into the kept vertex at the new position, grid and collapse log updated, and the queue entries of all edges around the kept vertex recomputed.

**Invariants after the phase**
`vertQuadrics[keep]` is the quadric of the collapsed edge; it grows with each collapse and is not recomputed from planes. Every edge in the ring of the kept vertex has a fresh quadric, optimum and priority, re-inserted into the queue if it had left it. Entries of removed edges are stale. Twin collapses for coincident vertex pairs, the localized mask and `reverseCoverage` are updated here `[code]`.

**Algorithm**
```
result = mesh.CollapseEdge(keep, drop, out info);  if result != Ok: give up on this edge
mesh.SetVertex(keep, newPos); update_triangle_grid(keep); OnEdgeCollapse(...)
vertQuadrics[keep] = EdgeQuadrics[eid].q
UpdateNeighbours(keep): for each edge e around keep:  q = edge_quadric(e);  p = OptimalPoint(q);  EdgeQueue.Update or Insert(e, priority(err))
```

**Names**: `DMesh3.CollapseEdge`, `UpdateNeighbours`, `update_triangle_grid`, `OnEdgeCollapse`, `Reproject`.

**Known failure modes**
The quadric drift of the standard QEM approximation; `Reproject` corrects positions, not quadrics.

**Decisions and dropped ideas**
Shares of plain time at 50 % of the triangles `[run 50082922689]`, medians on the 20 large models: collapse step 35 % (flip and fold 14, `DMesh3.CollapseEdge` 11, rest 11), neighbour update 31 % (edge quadric 5, optimum 8, queue update 8, rest 9), queue build 17 %, quadrics 6 %, dequeue 4 %. At 10 % the collapse step is 41 %. The midpoint instead of the optimum saves 7 %. Tuning is bounded at 30 to 40 % of plain time.

## 8. R7 Finish and variants

**Contract**
Out: the reduced mesh, with vertices optionally moved back onto the reference surface by `Reproject`.

**Variants**
`FastCollapsePass` (edges in index order, no queue, no boundary collapses, several rounds); `PartitionedReducer` (T3 of `REDUCER_REMESHER_20.md`, shipped as an opt-in API in PR #470 `[doc]`); `ReduceToMaxQuadricErrorWithLocalizedReplay` (collapse log, `MarkAncestorRegion`, replay inside a mask).

**Names**: `FastCollapsePass`, `PartitionedReducer`, `ReduceToMaxQuadricErrorWithLocalizedReplay`, `Reproject`, `MarkAncestorRegion`.

**Known failure modes**
The quadric-error termination is relative to the quadric scale; use `MaxDeviation` for a distance bound. `Reproject` is not guarded against SI.

**Flat regions** (#3738, #3755). With `MaxDeviation`, the check first asks the flat regions of the reference (`FlatRegions`, on by default in both classes): a new triangle on a flat face is decided by the border of the face, with no walk over the reference triangles below it. It certifies only what the subdivision check would accept too.

**Separate parts** (#3698, #3708, #3730). With `PreventSelfIntersections`, a change that jumps over another part of the mesh crosses nothing before or after. `PartSides` sees it: collapses and flips that would do so are refused, and in the Remesher smoothing and projection too. With at most one part there is nothing to check.

**Decisions and dropped ideas**
`MaxDeviation` and its certificate: `BOUNDED_SIMPLIFICATION.md` (`PolyhedralEnvelope` was stopped there `[doc]`).

## 9. M0 Remesher setup and M1 edge loop

**Contract**
In: a `DMesh3`, `TargetEdgeLength` (or `TargetEdgeLengthF`), an optional projection target and constraints. `BasicRemeshPass` returns at once for an empty mesh or a non-finite vertex. Per pass: deviation reference when `MaxDeviation` is on, closed-mesh detection, the snapshot of the inversion guard (M4), the grid when `PreventSelfIntersections` is on. The local edge bounds come from `local_edge_lengths` (about 0.66 and 1.33 times the target) `[code]`. Out after N passes: edge lengths near the target, valences near 6.

**Invariants after the phase**
With `MinTriangleQuality` > 0 (default 0.2) or `PreventNormalFlips`: collapses, flips and splits reject operations that create a flat or degenerate triangle (quality below `DegenerateFlipQuality`, 1e-6, not below 0.2), flips and collapses reject normal inversions and turns away from the surrounding ring (#1441), and a flip is also made to improve a poor triangle (quality below `MinTriangleQuality`, `flip_improves_poor`). With `PreventSelfIntersections` no edge operation creates a crossing `[code]`.

**Algorithm**
```
for each edge e in prime-modulo order (ProcessEdge):
    if length < local minimum and collapses are allowed:
        try the collapse (collapse_creates_flat, collapse_creates_flip_or_invalid, collapse_turns_from_ring,
                          collapse_creates_feature_fold, collapse_creates_intersection, collapse_leaves_band)
        on success: done with e
    if flips are allowed and e is an interior edge:               (also reached when the collapse was rejected)
        flip if it improves the valence error and passes flip_inverts_normals, flip_turns_from_ring, flip_creates_degenerate;
        or if it removes a degenerate triangle; or if it improves a poor triangle;
        then flip_creates_feature_fold, flip_creates_intersection, flip_leaves_band;  on success: done with e
    if length > local maximum and splits are allowed:             (also reached when collapse and flip were rejected)
        split unless PreventCoincidentSplits or has_flat_neighbour or split_creates_intersection_counted;
        then update_after_split, check_split_vertex, check_split_vertex_band
```
`SeparateSweeps` (#2229; the default of `Remesher`, off in `RegionRemesher`, `EdgeLoopRemesher`, `RemesherPro`, the quad mesher and the terrain safety lines) runs this loop three times per pass, with splits only, collapses only and flips only, and refuses a collapse that leaves an edge above the local maximum (`collapse_creates_long_edge`). In the single walk such a collapse cuts across thin walls and is split again later, which is where most crossings and the triangle surplus of long thin inputs (#3204) come from: on 10 hard models 3411 crossing pairs after the first run, 59 with both rules, 4650 with the order alone, 3881 with the collapse rule alone `[issue #2229, comment 7960884810]`.

`KeepNarrowGaps` (#2229; the default of `Remesher`, off where `SeparateSweeps` is off) adds four rules: a free collapse keeps vertex b instead of the projected midpoint, a collapse that turns a neighbouring triangle by more than 20 degrees is refused (`collapse_turns_triangle`), a flip with a new triangle that turns by more than 30 degrees from both old ones is refused (`flip_turns_triangle`), and smoothing (M2) drops the part of its move along the vertex normal. On ten models with many filled gaps, 26 % of the filled gap points were left without smoothing and none without collapses; the guard and a projection onto the opposite sheet were not a cause `[issue #2229, comment 7968162343]`.

Two more rules hold only with `SeparateSweeps` and `MinTriangleQuality` (#3395). An edge beside a longer edge that may not be split is not split if the triangle over that edge gets poor (`split_flattens_at_fixed_edge`): such edges stay too long, so they were split in every pass, each time at half the distance to the fixed edge, down to flat triangles. And a flat triangle that faces the way of its neighbours may not be turned over by a move, also if it stays flat (`folds_flat_triangle`, `revert_flipping_moves`).

**Names**: `Remesher.BasicRemeshPass`, `ProcessEdge`, `start_edges`, `next_edge`, `local_edge_lengths`, `collapse_creates_flat`, `collapse_creates_flip_or_invalid`, `collapse_turns_from_ring`, `collapse_creates_feature_fold`, `collapse_leaves_band`, `flip_inverts_normals`, `flip_turns_from_ring`, `flip_creates_degenerate`, `flip_removes_degenerate`, `flip_improves_poor`, `flip_creates_feature_fold`, `flip_creates_intersection`, `flip_leaves_band`, `has_flat_neighbour`, `split_creates_intersection_counted`, `update_after_split`, `check_split_vertex`, `check_split_vertex_band`, `ApplySafePreset`, `DegenerateFlipQuality`, `MinTriangleQuality`, `PreventCoincidentSplits`.

**Known failure modes**
(1) Collapses next to constrained crease or corner vertices produced most of the not-clean results of the old default (#2664; with `MinTriangleQuality` 0 the guards did not run). In that report 97 % of the degenerate-triangle events were such collapses `[doc docs/perf/REMESHER_DEFAULT_QUALITY.md]`; per model, 0.2 cut the models with degenerate triangles from 75 % to 0 % and left 41 % not clean because of SI `[issue #2664]`. (2) Splits copy the parent's orientation, so a split of an inverted triangle amplifies a fold (85 of the births in the rim-fold experiment, #2404, branch `claude/remesher-rim-folds`).

(3) Degenerate triangles born at a split vertex after its projection: `ring_has_flat_triangle` (#2994). (4) Safe-preset residual of 0.5 % (1 of 200 models): splits and flips on crease edges with both ends on a curve `[doc docs/perf/REMESHER_DEFAULT_QUALITY.md]`. (5) Slivers: the remesher creates most of them (1 to 10 per model come from the input), 80 to 98 % of the short edges sit at pinned crease junctions where `can_collapse_vtx` refuses the collapse, and flips fix at most 8 to 17 % `[issue #2229 comments 7462670015, 7463577618, 7464153621, 7468431030; doc REMESHER_CREASE_SLIVERS.md]`.

The earlier statement of this project that the slivers of the 15-pass results are inherited from the input holds only for the unfinished ones at crease vertices that a collapse never reaches, and was too strong.

**Decisions and dropped ideas**
Default `MinTriangleQuality` 0.2 (#2671/#2710); the safe preset as default was held. The former g3cli default of 15 passes, single walk (#2892): slivers below quality 0.01 on 86 small models 1445 / 1146 / 1154 / 1154 at 10 / 15 / 20 / 30 passes, time 1.0 / 1.48 / 2.44 / 3.08 times `[run 49644564855]`. `PreventTargetNormalFlips` (opt-in, on branch `claude/remesher-rim-folds` only, not on master) cut thin-cylinder rim folds from 25 / 65 / 221 to 2 / 1 / 1 at edge 0.1 / 0.05 / 0.04, but a blind counter-review showed that the fold metric is circular with the guard and the primary crossings barely moved (32 to 31 of 91) `[issue #2404 comments 7718848726, 7718952219]`.

On Thingi10K the folds fell by 15 % at 4.7 times the time `[run 49387138812]`; stopped, cause not understood.

Dropped or not built, with their documents: `ScaleAwareCorners` (#2286), crease resampling (`REMESHER_CREASE_SLIVERS.md`), sliver overshoot R1 to R4 (`REMESH_SLIVER_OVERSHOOT.md`), the T4 speed levers (`REDUCER_REMESHER_20.md`), Verlet neighbour lists for the guard (#2669), slab partitioning (T3).

## 10. M2 smoothing, M3 projection, M4 inversion guard

**Contract**
In: the mesh after the edge loop. Out: vertices moved to the 3D centroid of their neighbours (uniform, mean value or cotan weights; no tangential projection) and projected onto the constraint target or the surface target `[code]`.

**Invariants after the phase**
Fixed vertices stay. On a constrained curve a vertex moves along the curve; a junction or an end of a curve stays when `MinTriangleQuality` > 0. With `ProjectionMode.Inline` the smoothed position is projected at once; with `AfterRefinement` projection is the separate pass M3. The pass is buffered by default (`EnableSmoothInPlace` is false); `FullSmoothPass_InPlace` runs when `EnableSmoothInPlace` is set and `MaxDeviation` is off, also with `PreventSelfIntersections`, and then no SI check runs `[code]`.

A buffered pass applies its moves in `ApplyVertexBuffer`: first `revert_flipping_moves` (each move was checked against the old positions, but several moves together can still flip a triangle; reverts repeat until none does), then `revert_band_leaving_moves`, then with `PreventSelfIntersections` `apply_moves_without_intersections`, which accepts moves in rounds against an AABB tree and the grid `[code]`. The last step is reported as about 40 % of the extra time of the guard `[per review, unverified]`.

**Algorithm**
```
M2: for each vertex v:  s = smooth(v);  project onto the constraint target (or, Inline, the surface target)
    if guard and move_degrades(v, s): keep v, else buffer s
    ApplyVertexBuffer
M3: for each vertex v (not constrained, not NoProject):  p = target.Project(v)
    if guard: p = guarded_projection(v, p)     (full step, then 1/2, 1/4, 1/8 of it; quality floor min(MinTriangleQuality, 1e-9))
    buffer p;  ApplyVertexBuffer
M4: RejectInvertingPasses (default true): after the pass compare the signs of the volumes of the closed components
    (per-vertex majority vote and a volume-collapse test, #1801) with the snapshot; if one inverted, restore the snapshot mesh and constraints
    and repeat the pass with the inverted parts held as they are, also in later passes (InvertingPartsHeld); without other parts the pass is dropped
```

**Names**: `InvertingPartsHeld`, `FlatRegions`, `PartSides`, `ClosedVolumeRatio`, `LostVolume`, `RemeshLoss`, `ComputeSmoothedVertexPos`, `FullSmoothPass_Buffer`, `FullSmoothPass_InPlace`, `FullProjectionPass`, `guarded_projection`, `move_degrades`, `ApplyVertexBuffer`, `revert_flipping_moves`, `revert_band_leaving_moves`, `apply_moves_without_intersections`, `begin_inversion_guard`, `end_inversion_guard`, `RejectInvertingPasses`, `EnableSmoothInPlace`.

**Loss marks** (#3454). `ClosedVolumeRatio` and `LostVolume` say how much volume of the closed parts the passes left (mark above 25 % change). `RemeshLoss`, reported by `GuardedRemesh` and `g3cli remesh`, also checks that the input lies within one target edge length of the result. Neither changes a status or the output mesh.

**Known failure modes**
Rim folds (#2404): a smoothing move can turn a sliver's normal by less than 90 degrees, which passes the flip test, and over several passes the normal ends opposite the input; 36 of the births in the experiment; a per-move turn limit lowered the counts but never reached 0. `revert_flipping_moves` has a two-move sliver gap (#2303). `apply_moves_without_intersections` pads its AABB boxes by an absolute 6e-6, which can miss touches at coordinates around 1e10 (unverified). With `AfterRefinement`, projection is checked only through `guarded_projection`.

**Decisions and dropped ideas**
In-place smoothing is order dependent with parallel smoothing and is off by default. A split-projection guard that looked only at normals had no effect and was replaced by the flat-ring test of #2994.

## 11. M5 SI guard in the Remesher and `GuardedRemesh`

**Contract**
`PreventSelfIntersections`: `collapse_creates_intersection`, `flip_creates_intersection`, `split_creates_intersection_counted`, `check_split_vertex` for edge operations, and `apply_moves_without_intersections` for M2 and M3. It shares the grid and the exact predicate with the Reducer guard but not the test: one grid query with the union box of the new triangles, as in the Reducer, but no valence limit `[code]`. `GuardedRemesh.Run` first remeshes without the guard, then decides.

**Invariants after the phase**
With the guard on and an input without SI the result has none, up to the exact test: guarded 0 of 86 not clean against 63 of 86 for the pmp 3.0.0 reference, which has no SI guard `[runs 49478740198, 49553172223]`. Statuses: `Unguarded` (the output has no crossing), `InputIntersecting`, `TooLargeForRerun`, `GuardedRerun`, `RerunBudgetExceeded`.

**Algorithm (`GuardedRemesh.Run`)**
```
r = Remesh(unguarded);  if r has no crossing: return r                          (Unguarded)
if the input intersects: return r                                                (InputIntersecting)
if the output is too large for a rerun: return r                                 (TooLargeForRerun)
r2 = Remesh(CheckedPasses) within a work budget of 19,416,710 pair tests (DefaultMaxRerunWork, the 95th percentile)
return r2, or r if the budget ran out                                            (GuardedRerun, RerunBudgetExceeded)
```
One pass of `CheckedPasses` (`Remesher.CheckedPass.cs`; a subclass has the guard everywhere instead):
```
S = copy of mesh and constraints;  region = empty
for attempt = 0, 1, ...:
    run the pass: attempt 0 without the guard, 1 to 5 with the guard for triangles that meet region, 6 with the guard everywhere
    if the pass turned a part inside out (M4 undid it): attempt 6 next
    P = crossing pairs of the whole mesh (exact)
    if P is empty: if no closed part is on another side of another one: keep the pass, else attempt 6;  after attempt 6 with P not empty or a part on another side: keep S
    region += boxes of the pairs in P, expanded by attempt / 2 + 3 / 4 edge lengths;  restore S
```
What the test at the end of a pass does not see: it finds every crossing that is left, but not a passage that leaves none. The guard everywhere has the same limit, because it tests the end positions of the moves. Of these passages two are found: a closed part that turned inside out (M4), and one that is now on another side of a closed part (`ShellNesting`). Not found are two parts beside each other that swap places, an open sheet that passes completely through something, and a strand whose middle passes another strand while its ends stay, so linked rings can come apart. In 64 tries with hooked bars the last one did not happen (review of #3391).

`ShellNesting` finds the pairs of closed parts whose boxes lie in each other (a sweep along the axis with the fewest overlaps), then takes one point of the inner part and counts the signed crossings of a ray with the outer one, with exact signs, in a box tree of that part. So parts in a row or a plate cost no rays, and one shell around them costs one short query per part. The point must not be on another part: parts can touch at a shared vertex, so a vertex of its own is used, or else the middle of a triangle. `GuardRegion` is a tree over the boxes, so a box as large as the mesh costs no more than a small one. The region starts empty in each pass: kept over the passes it was slower, because the crossings appear at new places.

`GuardWork` counts every `pair_intersects` call (float filter and exact test) in edge operations, not in M2 and M3. On `RerunBudgetExceeded` the intersecting `r` stays in the mesh `[code]`.

**Names**: `GuardedRemesh`, `GuardWork`, `DefaultMaxRerunWork`, `RerunBudgetExceeded`, `PreventSelfIntersections`, `SelfIntersectionsRejected`, `CheckedPasses`, `GuardRegion`, `ShellNesting`.

**Known failure modes**
Three of the 20 large models (125067, 69697, 548871) end with SI and `RerunBudgetExceeded`; 125067 was the only one with degenerate triangles before #2994 `[run 49899001298]`. The budget count depends on the order of the work; an order-free count would be 39 % higher (not done). The guarded run takes about 6 times the unguarded one, 219M pair tests on the profiled model, of which about 1.7 % reach the exact predicate (reports of other models give 1 to 9 %); the grid filter dominates `[run 49430237397]`.

On Thingi10K 56.8 % of the unguarded outputs are clean, so 43 % of the models pay the rerun; the 97.5 % clean rate is that of the whole `GuardedRemesh` (about 99 % of the ABC outputs need no rerun) `[doc docs/perf/REMESHER_DEFAULT_QUALITY.md]`.

**Decisions and dropped ideas**
Option C (rerun only when needed) over B (guard always): the safe preset costs 3.4 times the median time of the default per model (200 models up to 30,000 triangles, 10 passes `[doc docs/perf/REMESHER_DEFAULT_QUALITY.md]`), but 19 times in total time on 20 larger meshes at 20 passes (the older CLI setting; `g3cli remesh` now runs 15, #2892), because the guard cost grows faster than linearly with the size `[doc docs/perf/REMESHER_PHASE2_MEASURED.md]`; the two figures are different statistics (median per model against sum over the group) on different sets, not a contradiction.

The candidate-pair lever was dropped (no pair class of at least 30 %). pmp 3.0.0 is 2.17 times slower than the budgeted `GuardedRemesh` and 4.56 times slower than the unguarded run, and it has the better minimum triangle quality because our passes leave unfinished slivers (section 9) `[run 49553172223]`. `RemesherPro` is outside this document.

## 12. The reference tool and the open questions

**The reference tool.** meshoptimizer v1.3 (MIT) is used as a black box on GitHub runners only: the workflow `reduce-meshopt-reference.yml` builds a pinned commit, runs our own driver against its public API and reports result rows; no code of it is read, ported or committed (`benchmarks/RemeshReference/README.md`). The project rule on reading such code was relaxed on 2026-12-17 (reading MIT code is allowed; code that is ported or closely adapted needs the licence notice and a mention in the PR); this document still describes only what the public API and the runs show, and says nothing about how the tool works inside.

Results on the 86 small models at ratio 0.5 / 0.1 `[run 50032961206]`: not clean meshoptimizer 11 / 45 (mostly "not closed"), Reducer 9 / 29 (SI 26 at 0.1), Reducer with SI guard 8 / 3 (degenerate only); Hausdorff over diagonal, Reducer divided by meshoptimizer, median 0.67 / 0.83. Time on the 20 large models, Reducer divided by the tool time: 6.5 (ratio 0.5) and 8.4 (ratio 0.1), range 4.6 to 10.3 `[runs 50060676802, 50082922689]`. The target of #2229 is 2 times.

**Open questions**
1. Speed gap. Phases R2 to R6 are the whole loop and none is above 35 % at ratio 0.5; the shares sum to a bound of 30 to 40 % by tuning, not to the 2x target. Anything beyond that changes the algorithm (and therefore the output), which is an owner decision.
2. Needles. Which collapse creates them, and whether `MinCollapseTriangleQuality` removes them at an acceptable change in the result (section 5).
3. Remesher slivers. Where they are born in M1 and why flips fix so few (section 9, `REMESHER_CREASE_SLIVERS.md`).

## 13. Tests and oracles

Each phase has tests that fail when its contract breaks; the list names the test classes, not every test.

- R1 to R7: `ReducerQualityTests`, `ReducerFoldOverTests`, `ReducerFlipScaleTests`, `ReducerScaleInvarianceTests` (2^k frames), `ReducerQuadricBudgetTests`, `ReducerRobustnessTests`, `ReducerLocalizedReplayTests`, `ReducerEndpointFallbackTests`.
- R4b: `ReducerSelfIntersectionValenceTests`, `ReducerSelfIntersectionValenceLimitTests`, `ReducerKeepClearOfSingleWalkTests`, `DefectFreeReduceTests` (union meshes), `ReducerSiGridInPlaceTests`.
- R7: `PartitionedReducerTests`, `PartitionedReductionTests`.
- M0 to M5: `RemeshQualityPassTests`, `RemeshQualityDegenerateTests`, `RemeshQualityDegenerateChainTests`, `RemesherBandTests`, `GuardedRemeshTests`, `CertifiedRemesherTests`; issue cases of the Reducer in `ReducerIssueCasesTests`.
- Oracle for every result: `MeshRobustRepair.NotCleanReason` (closed, manifold, oriented, no degenerate triangle, no SI) and the Hausdorff upper bound of the real-data modules. Real-data oracle: the modules `remesh` and `reduce_ext` of `benchmarks/RealDataModulesThingi` on GitHub runners, always with a canary.
- Gaps (open): no test pins the needle births of section 5; the guard cost shares of section 6 are measured only on the runners; the order dependence of the `GuardedRemesh` work count has a test of the documented limit only.

## 14. Maintenance

This document describes master as of 2026-12-17. Update it with any PR that changes a phase contract, a default or a measured share; mark numbers that came from a run with its id, and move a dropped idea to its own document when it needs more than a paragraph. Names in the `**Names**` lines must exist in the code (`check_named_code` in `tools/check_docs.py` reads them). When the files are split by phase (#3045), the section numbers map to `mesh/Reducer.<Phase>.cs` and `mesh/Remesher.<Phase>.cs`.
