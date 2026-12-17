# Reducer and Remesher: the algorithms, phase by phase

This document describes `Reducer` (quadric edge-collapse simplification), `Remesher` (Botsch-Kobbelt isotropic remeshing) and the two optional self-intersection (SI) guards inside them, at the level of phases. It is for people who look for defects or speed in these classes and need to know what each phase promises, what it may break and where the open questions are. It follows the format of the boolean algorithm document: per phase a contract, invariants, pseudocode, names, known failure modes, decisions and dropped ideas. It has no line numbers; function names are real. Claims that were not re-checked in the code for this document are marked "(unverified)".

Conventions. "Guard" is an option that rejects a local operation when a check fails; "clean" is `MeshRobustRepair.NotCleanReason == null` (closed, manifold, no degenerate triangle, no SI). Numbers come from the real-data runs listed in section 5; they are measurements on Thingi10K (86 models up to 40k triangles, 20 models of 43k to 123k) and nothing here is a proof.

## 0. Overview

Both classes are local-operation loops on a `DMesh3`. Neither is exact: positions are doubles, every check is a floating-point test, and only the SI guard calls the exact triangle-triangle predicate (and only on candidates that a float filter did not clear).

```
Reducer.ReduceToTriangleCount / ...ToMaxQuadricError / ...ToEdgeLength
  R0 setup -> R1 quadrics -> R2 queue build -> loop { R3 dequeue -> R4 collapse tests -> R5 collapse
  -> R6 neighbour update } -> R7 reproject / finish

Remesher.BasicRemeshPass (repeated N times; no pass count in the library)
  M0 setup -> M1 edge loop { collapse | flip | split }  -> M2 smoothing -> M3 projection
  (optional: M4 pass rollback when a closed component inverts)

GuardedRemesh: run unguarded; if the result has a new crossing, rerun with PreventSelfIntersections
```

Specification in one table.

| Property | Reducer | Remesher |
|---|---|---|
| Local operation | edge collapse, vertex moved to the quadric optimum | collapse, flip, split, vertex smoothing, projection |
| Order | priority queue by quadric error (stale entries allowed) | edge index order within a pass; vertices in index order, buffered |
| Quality checks | flip, fold, optional deviation and boundary rules | `MinTriangleQuality`, `PreventNormalFlips`, valence rule |
| SI protection | `PreventSelfIntersections` (grid, exact) | `PreventSelfIntersections` (grid, exact) or `GuardedRemesh` |
| Determinism | bit-identical across `Similarity.All()` frames; parallel parts only compute, never decide | same; smoothing and projection are buffered when a guard is on |
| Defaults | no SI guard | `MinTriangleQuality` 0.2 (since #2664/#2671), no SI guard; g3cli 15 passes |

Central ideas. (1) Every operation is rejected by a list of ordered tests; the order matters for speed and for which counter explains a rejection, not for the result. (2) The SI guard is a local test: the triangles an operation creates against the other triangles in a uniform grid; nothing global is checked. (3) A guard that is off costs nothing, so the cheap "check afterwards, rerun guarded" strategy of `GuardedRemesh` is the default way to get SI-free remeshes.

## 1. R0 Reducer setup

**Contract.** In: a `DMesh3`, a target (triangle count, vertex count, max quadric error or min edge length), options. Out: internal tables ready for the loop; the mesh unchanged.

**Invariants after the phase.** Vertex pairs (coincident vertices) known; boundary classification done (`Precompute`); reference normals for `PreventFoldOver` stored; the triangle grid built if SI, `KeepClearOf` or deviation needs it; localized masks set if the caller restricts the region.

**Algorithm.**
```
ensure_vertex_pairs(); begin_pass(); init_localized_masks()
ensure_deviation_reference(); ensure_triangle_grid(); ensure_obstacle_deg_cache()
Precompute(boundary classification); ensure_reference_normals()
```

**Names.** `DoReduce`, `ensure_triangle_grid`, `Precompute`, `ensure_reference_normals`.

**Known failure modes.** A reused `Reducer` instance must reset every cache that is keyed by mesh state (grid, candidate state, bowtie state); #3029 added a reuse test for the grid-side caches. The grid is built once per call, so a subclass that moves vertices outside the hooks makes it stale (documented in #3029).

**Decisions and dropped ideas.** The grid is built only when an option needs it, so the plain path pays nothing for the SI machinery.

## 2. R1 Vertex quadrics

**Contract.** In: the mesh. Out: one 4x4 symmetric quadric per vertex (`vertQuadrics`).

**Invariants.** A quadric is the sum of area-weighted plane quadrics of the incident triangles; boundary edges add planes with weight 100; edges above `FeatureAngle` add planes too. Scale: the quadric is evaluated in a frame normalised for the mesh size so that results are identical for scales 2^k.

**Algorithm.**
```
for each triangle t:  Q_t = area(t) * plane_quadric(t);  add Q_t to its three vertices
for each boundary edge e: add weight * plane quadric of the plane through e perpendicular to the triangle
```

**Names.** `InitializeVertexQuadrics`.

**Known failure modes.** Sliver and zero-area input triangles contribute a plane of unreliable direction and almost no weight; an optimum solved from a rank-deficient quadric falls back to the regularised solve (`QuadricRegularization`).

**Decisions and dropped ideas.** Quadrics stay in doubles; meshoptimizer uses floats and 10 numbers per quadric (see section 5).

## 3. R2 Queue build

**Contract.** In: quadrics. Out: `EdgeQueue` (`IndexPriorityQueue`) with one entry per edge, priority = quadric error at the edge's optimum, and an `EdgeQuadrics[eid]` record (summed quadric and optimum position).

**Invariants.** Every edge has an entry; `EdgeQuadrics` entries are valid for the mesh at build time.

**Algorithm.**
```
parallel for each edge e=(a,b):  Q = Qa + Qb;  p = OptimalPoint(Q, a, b);  err = Q(p)
scale = priority_scale_for(max err);  prio[e] = float(err * scale)
sort edges by prio; insert in sorted order into the queue
```

**Names.** `InitializeQueue`, `edge_quadric`, `OptimalPoint`, `priority_scale_for`.

**Known failure modes.** Float priorities collide for near-equal errors; ties are broken by edge index, which keeps results deterministic.

**Decisions and dropped ideas.** Measured on the 20 large models (run 50082922689): queue build is 17 % of plain time at 50 % of the triangles and 10 % at 10 %. On a local sphere the split was compute 1.3 ms, scale and float conversion 1.5 ms, sort 0.53 ms, insert 0.55 ms (of 3.9 ms), so the sort is not the main piece (run 50146121805 has the real-data split; read it before building a lever here).

## 4. R3 Dequeue

**Contract.** In: queue. Out: the next edge to try.

**Invariants.** Entries of removed edges stay in the queue (stale); the loop skips them. Measured 1.9 to 2.9 dequeues per collapse. Dequeue is 4 % of plain time.

**Algorithm.**
```
while termination condition not met and queue not empty:
    eid = Dequeue()
    if not mesh.IsEdge(eid): continue
    CollapseEdge(eid)
```

**Names.** `DoReduce`, termination modes `TriangleCount`, `VertexCount`, `MaxQuadricError`, `MinEdgeLength`.

**Known failure modes.** A rejected edge is not re-queued with a new priority; it may become collapsible after neighbouring collapses and is then only reached by a later pass (`FastCollapsePass`, `ReduceToMaxQuadricErrorWithLocalizedReplay`).

**Decisions and dropped ideas.** Removing entries on collapse instead of skipping them was not tried (unverified that it would help; it saves dequeues, not the other costs).

## 5. R4 Collapse tests

**Contract.** In: an edge (a,b), the proposed new position p = optimum from `EdgeQuadrics`. Out: accept or reject; no mutation.

**Invariants.** An accepted collapse keeps the mesh a manifold of the same topology class (links condition, bowtie test), keeps constrained and boundary vertices where they must be, creates no flipped or folded triangle (when `PreventFoldOver` or the flip test is on) and, with the guards on, stays inside `MaxDeviation` and creates no crossing.

**Algorithm.** The tests run in this order; the first failure rejects.
```
constraints, MinEdgeLength, can_collapse_constraints, boundary rules, bowtie test,
PairCoincidentVertices, forceKeep, position choice (optimum / midpoint / endpoint),
quadric budget (MaxQuadricError),
per side of the edge: begin_quality_check; fused flip + invalid + fold test  (collapse_creates_flip_invalid_or_fold)
deviation: SampleDeviation, collapse_within_deviation (MaxDeviation)
collapse_blocked_by_valence; collapse_creates_intersection (SI guard, section 6)
KeepClearOf, two-sided reverseCoverage
```

**Names.** `CollapseEdge`, `collapse_creates_flip_invalid_or_fold`, `collapse_turns_from_reference`, `collapse_within_deviation`.

**Known failure modes.** Zero-area triangles (needles) appear in 12 of 86 small results (10 from the Reducer, 2 from meshoptimizer itself on 87431 and 67919). The input is clean, the Reducer's min area over diagonal squared is 1e-17 to 1e-20, up to 43 per result, mostly on long edges (0.1 to 0.5 of the diagonal). The flip test compares the normal before and after (`edge_flip_metric` against `edge_flip_tol`); a triangle quality test exists (`MinCollapseTriangleQuality`, in `MeshRefinerBase`, with an exception for collapses that remove the worst triangle) but its default is 0, so it is off. Whether the benchmark runs set it is unverified (section 12). Related: #621/#640 rim folds, #1975 (valence limit 64 in the SI guard).

**Decisions and dropped ideas.** The flip and the fold test were fused to share the per-side ring walk. Per-collapse cost is about 10 microseconds; the flip/fold test is 14 % of plain time.

## 6. R4b The SI guard in the Reducer

**Contract.** In: a collapse (a,b) -> p that passed the earlier tests. Out: accept or reject; no mutation (the grid is updated only after the collapse).

**Invariants.** If the mesh has no crossing before, it has none after any accepted collapse, up to the exactness of the final triangle test: candidates the float filter cannot clear go to the exact predicate.

**Algorithm.**
```
ring = triangles around a and b                      (gridRingTris, marked in ringMark)
new  = ring triangles with the vertex moved to p, minus the two removed triangles
if any pair of new triangles intersects beyond the shared neighbours: reject
cand = TriangleHashGrid.Query(union of the new triangles' boxes)
for each candidate triangle c not in ring (si_candidate):
    skip unusable (finite or degenerate; cached per grid version, #3029)
    for each new triangle t: edge-line Separates? filter? exact IntersectsBeyondSharedNeighbours
    if intersects: reject
```

**Names.** `collapse_creates_intersection`, `si_candidate`, `candidate_unusable`, `TriangleHashGrid` (`Insert`, `Update`, `Query`, `VersionOf`), `TriangleTriangleFilter`.

**Known failure modes.** Cost. Guarded Reducer time is 3.4 times plain time on the large models (ablation with profile off): plain 29 % of guarded time, setup and grid upkeep 28 %, grid traversal 11 %, per-candidate callbacks 34 % (of which the exact filter is 15 %). Timer-based splits overstated the callbacks (timers cost as much as the cheap calls); the ablation is the reference. Rings above `SelfIntersectionValenceLimit` (64) are rejected outright (#1975), a deliberate limit that costs collapses on hub vertices.

**Decisions and dropped ideas.** In-place grid update plus a per-version candidate state cache plus an array for the ring mark (PR #3029): 5 to 7 % of guarded time, hashes identical on 106 models at two ratios. A local candidate-pair lever was dropped on the remesher side (no pair class of at least 30 %). A speculative certificate (check afterwards, undo) is described in `REDUCER_SPECULATIVE_CERTIFICATION.md`.

## 7. R5 Collapse and R6 neighbour update

**Contract.** In: an accepted collapse. Out: the mesh with edge (a,b) merged into the kept vertex at p, the grid updated, `vertQuadrics[keep] = EdgeQuadrics[eid].q`, and the queue entries of all edges around the kept vertex recomputed.

**Invariants.** After the update every edge in the one-ring of the kept vertex has a fresh quadric, optimum and priority; entries of removed edges are stale.

**Algorithm.**
```
mesh.CollapseEdge(keep, drop, t); SetVertex(keep, p); update_triangle_grid()
vertQuadrics[keep] = EdgeQuadrics[eid].q
for each edge e around keep:  q = edge_quadric(e); p_e = OptimalPoint(q); EdgeQueue.Update or Insert(e, err(p_e))
```

**Names.** `DMesh3.CollapseEdge`, `UpdateNeighbours`, `update_triangle_grid`.

**Known failure modes.** The kept vertex's quadric is the edge sum, not recomputed from the planes; it grows with each collapse and drifts from the true distance to the original surface (the standard QEM approximation). `Reproject` (R7) corrects positions, not quadrics.

**Decisions and dropped ideas.** Shares on the large models at 50 % (plain): collapse step 35 % (flip/fold 14, `DMesh3.CollapseEdge` 11, rest 11), neighbour update 31 % (edge quadric 5, optimum solve 8, queue update 8, rest 9). Using the midpoint instead of the optimum saves 7 %. Tuning bound 30 to 40 % of plain time; the 2x target against meshoptimizer is not reachable by tuning (section 9).

## 8. R7 Finish and variants

**Contract.** Out: the reduced mesh, optionally with `Reproject` of vertices to the reference surface.

**Variants.** `FastCollapsePass` (edges in index order, no queue, no boundary collapses, rounds), `PartitionedReducer` (T3 in `REDUCER_REMESHER_20.md`; independent regions, owner decision pending on output change), `ReduceToMaxQuadricErrorWithLocalizedReplay` (collapse log, `MarkAncestorRegion`, replays inside a mask).

**Known failure modes.** The quadric-error termination is relative to the quadric scale, not to a Hausdorff distance; use `MaxDeviation` where a distance bound is needed. Against meshoptimizer v1.3 (run 50032961206, 86 models): not clean at ratio 0.5 / 0.1: meshopt 11 / 45, Reducer 9 / 29 (SI 26 at 0.1), Reducer with SI guard 8 / 3 (degenerate only). Hausdorff over diagonal, Reducer divided by meshopt, median 0.67 / 0.83.

## 9. M0 Remesher setup and M1 edge loop

**Contract.** In: a `DMesh3`, `TargetEdgeLength` (and `TargetEdgeLengthF`), a projection target optional, constraints optional. Out: after N passes a mesh with edge lengths near the target, valence near 6.

**Invariants.** With `MinTriangleQuality` > 0 (default 0.2): no collapse, flip or split creates a triangle below that quality when avoidable, and every move passes the flip test; with `PreventSelfIntersections` no operation creates a crossing; constrained edges and vertices keep their constraint targets.

**Algorithm.**
```
for each edge e in index order (ProcessEdge):
    if length < min_len:  try collapse   (collapse_creates_flat, ..._flip_or_invalid, ..._turns_from_ring,
                                          ..._feature_fold, ..._intersection, ..._leaves_band)
    elif flip improves valence / removes degeneracy / improves a poor triangle: flip
                                         (flip_inverts_normals, flip_turns_from_ring, flip_creates_degenerate,
                                          flip_creates_feature_fold, flip_creates_intersection)
    elif length > max_len: split         (has_flat_neighbour, split_creates_intersection_counted,
                                          update_after_split, check_split_vertex)
```

**Names.** `BasicRemeshPass`, `ProcessEdge`, `ApplySafePreset`, `DegenerateFlipQuality` (1e-6).

**Known failure modes.** Collapses next to constrained crease or corner vertices produced most of the 97 % "not clean" of the old default (#2664); a flat-collapse-only guard was not enough, the quality guard (default 0.2 now) is. Splits copy the parent's orientation, so a split on an inverted triangle amplifies a fold (#2404: 85 of the births in the rim-fold experiment). Degenerate triangles born at split vertices after projection: fixed by `ring_has_flat_triangle` (#2994). Safe-preset residual (0.5 %): splits and flips on crease edges with both ends on a curve.

**Decisions and dropped ideas.** Default `MinTriangleQuality` 0.2 (A, merged #2671/#2710). Safe preset as default (B) held. g3cli default 15 passes (#2892): slivers below quality 0.01 on 86 small models 1445 / 1146 / 1154 / 1154 at 10 / 15 / 20 / 30 passes, time 1.0 / 1.48 / 2.44 / 3.08 times. `PreventTargetNormalFlips` (opt-in, branch only) cut thin-cylinder rim folds 25 / 65 / 221 to 2 / 2 / 2 but only 15 % on Thingi at 4.7 times the time; stopped, cause not understood (#2404).

## 10. M2 Smoothing and M3 projection

**Contract.** In: the mesh after the edge loop. Out: vertices moved towards the tangential Laplacian average, then onto the target surface.

**Invariants.** Fixed vertices stay; vertices on a constraint curve move only along it (towards the neighbours across edges constrained to the same target), and a junction or an end of a curve stays when `MinTriangleQuality` > 0. With a guard on, every move is checked against positions before the pass (buffered, so the result does not depend on vertex order or thread timing); the check is `move_degrades` (flip and quality) or `guarded_projection`.

**Algorithm.**
```
M2: for each vertex v: s = smooth(v); project s onto constraint target or surface target;
    if guard and move_degrades(v, s): keep v else buffer s
    apply buffer
M3: for each vertex v: p = target.Project(v); if guard: p = guarded_projection(v, p); buffer; apply buffer
```

**Names.** `ComputeSmoothedVertexPos`, `FullSmoothPass_Buffer`, `FullSmoothPass_InPlace`, `FullProjectionPass`, `guarded_projection`, `move_degrades`.

**Known failure modes.** A smoothing move can turn a sliver's normal by less than 90 degrees per move (passes the flip test) and, summed over passes, end opposite the input normal: the main mechanism of rim folds (#2404, 36 of the births over 20 passes in the experiment); a per-move turn limit lowered counts but never reached 0. Projection is checked per vertex but several vertices move at once, which is why the buffered form checks against the old positions.

**Decisions and dropped ideas.** In-place smoothing is order dependent and only used without guards. A split-projection guard that only looked at normals had no effect (replaced by the flat-ring test of #2994).

## 11. M4 Pass rollback and the SI guard in the Remesher

**Contract.** `RejectInvertingPasses`: after a pass, if a closed component's signed volume changed sign, restore the pre-pass mesh. `PreventSelfIntersections`: collapse, flip and split tests (`*_creates_intersection`) with the same grid and exact predicate as in section 6.

**Invariants.** With the guard on and a clean input the result is clean up to the exact test; measured guarded 0 of 86 not clean against 63 of 86 for the pmp 3.0.0 reference (pmp has no SI guard).

**Algorithm (`GuardedRemesh`).**
```
r = Remesh(unguarded)
if r has no new crossing: return r                      (status Unguarded)
if input intersects: return r                           (InputIntersecting)
if output too large for rerun: return r                 (TooLargeForRerun)
r2 = Remesh(PreventSelfIntersections) within a work budget of 19,416,710 exact pair tests (q95)
return r2 or r (RerunBudgetExceeded)
```

**Names.** `GuardedRemesh`, `GuardWork`, `RerunBudgetExceeded`, `PreventSelfIntersections`.

**Known failure modes.** One model (125067) is still SI and hits `RerunBudgetExceeded` at 15 passes. The budget counts pair tests in work order, so the count depends on the order (an order-free count would be 39 % higher, not done). The guarded run is 6 times the unguarded one; the grid filter dominates, exact predicates are 1.7 % of the pair tests.

**Decisions and dropped ideas.** Option C (rerun only when needed) over B (guard always): median time 1x for 97.5 % of inputs. The candidate-pair lever was dropped (no pair class of at least 30 %). pmp 3.0.0 is about 2.2 times slower but has the better minimum quality, because our passes leave unfinished slivers that come from the input, mostly at crease vertices (run 49553172223).

## 12. Open questions after writing this document

These are what the phase view shows; section 13 says what to do with them.

1. **Speed gap.** R2 to R6 are the whole loop and no phase is above 35 %: queue (17 %), neighbour update (31 %), collapse step (35 %), the rest dequeue and quadrics. meshoptimizer is not faster per collapse by a better test; it deletes the queue, the optimum solve and the neighbour update by ranking edges once per pass and collapsing a sorted, non-conflicting batch onto existing vertices (MIT source read, see `docs/perf` notes and the structure note of 2026-12-17). A batched Reducer changes the output, which is an owner decision.
2. **Needles.** R4 has a quality test for created triangles (`MinCollapseTriangleQuality`) that is off by default, so a needle needs only a normal that does not flip. This is a hypothesis, not a finding: the zero-area births have not been traced to a collapse, and the `reduce_ext` runs have not been checked for this option.
3. **Remesher.** The unfinished slivers inherited from the input are not touched by any phase except M1 flips; this is where pmp is better.

## 13. What this changes

- The needle question becomes cheap to test: rerun the 12 affected small models with `MinCollapseTriangleQuality` set (for example 1e-3) and count zero-area triangles, collapses refused and the change in Hausdorff and time. A default change would be owner-only; the opt-in path may already be enough.
- The speed gap is spread over four phases (R2 17 %, R3 4 %, R4 about 20 %, R6 31 %); no single bit-identical lever reaches the 2x target, so the choice is the batched design (output change) or accepting the gap.
- The remesher's open weak point is not the guard but the unfinished slivers inherited from the input (M1 only flips them).
