# The robust repair pipeline of geometry3Sharp: algorithm

Audience: a geometry programmer who does not know the code. This text explains the phases R0 to R9 of `MeshRobustRepair.Apply()`,
including the alpha wrap (`MeshAlphaWrap`) in which the pipeline ends, names what each phase takes and gives, the rules that
matter, and what is known to go wrong. It does not replace the code or the guide
([repair-and-wrapping.md](../guides/repair-and-wrapping.md)). Format and intent follow the boolean algorithm note (BOOLEAN_ALGORITHM.md, PR 3033). Phases are named as in the keys of `PhaseMilliseconds` where one exists. Claims that
come from a design note or an issue and that were not re-checked against the code are marked (unverified). Issue numbers
refer to the repository's issue tracker; "run" means a measurement quoted in that issue.

Conventions. `D` is the bounding box diagonal of the input, `alpha` and `offset` are the wrap parameters (`UsedAlpha`,
`UsedOffset`), a "solid" is the region where the winding number of a mesh is above one half, "clean" is
`NotCleanReason(mesh, CheckSelfIntersections) == ""`: closed, manifold, no degenerate triangle above the area threshold,
no self-intersection. The working frame is the input scaled by a power of two (`frameScale`), so the pipeline is bit for bit
invariant under `2^k` scaling; lengths in this text are in that frame.

---

## 0. Overview

### 0.1 The idea: a ladder that stops at the first clean, faithful rung

`MeshRobustRepair` promises one thing: if `Apply()` returns true, `Mesh` is clean. It does not promise the input's triangles
survive. It tries the cheapest rung that can keep the input and goes down only when a rung fails its checks. Each rung is
judged by the same two questions: is the result clean, and does its solid agree with the input's solid (`volume_check`:
volume IoU above `MinVolumeIoU`, no separable part lost)?

```
 input mesh (any: soup, open, self-intersecting, nested shells, many far parts)
   |
 R0 reading               welded oriented reference, nesting readings, list of separable parts, curved-sheet caps
   |
 R1 pass-through          clean closed parts (<= 64, boxes apart) are set aside untouched; a wholly clean input returns here
   |
 R8 cluster split         (only when the whole scene fails) 2..64 far-apart clusters repaired one by one
   |
 R3 topology repair       MeshAutoRepair + MeshPostRepairCleanup            ---- clean + volume ok? ---> done
   |  no
 R4 exact resolve         ExactMeshBoolean.Resolve + SafeRounding           ---- clean + volume ok? ---> done
   |  no
 R5 solidify              MeshWindingNumberSolidify (winding-number contour) -- clean + not too coarse? -> done
   |  no
 R6 alpha wrap            hole fill, MeshAlphaWrap, simplify, guards        ---- clean + guards ok?  ---> done
   |  no
 R9 refusal               Apply() false, ResultReason says why, the last clean candidate stays in Mesh
   v
 final checks (R7): lost separable part, nesting ambiguity -> may still turn a true into a false
```

R7 (the final checks) and R8 (cluster logic and budgets) are cross-cutting; they are explained after the rungs.
`ResultPath` records the last rung that produced the result: `PassThrough`, `Repair`, `ExactResolve`, `Solidify`, `AlphaWrap`.

### 0.2 What is exact and what is not

- R4 is exact up to a final rounding to doubles (the boolean's exact arrangement, then `SafeRounding`, a verified local repair of
  the rounding defects). R3 is tolerance based. R5 and R6 are approximate by design: the result is a new surface at a
  distance of a grid cell (R5) or of `offset` to about `alpha` (R6) from the input.
- The checks between rungs are mostly sampling (volume IoU on a certified cover, winding numbers); they are the pipeline's weak
  point where inputs are open or nested (see R7).
- The wrap's own guarantees are topological and exact where it matters: closed, 2-manifold, self-intersection-free, strictly
  enclosing the input (`MeshAlphaWrap` class comment); its size and shape are not.

### 0.3 Corpus numbers (Thingi10K, 4476 models, quoted from the repair fidelity runs; [run] when written)

| Quantity | Value |
|---|---|
| Clean results (final run 2026-12-12) | 4446 clean, 24 failed, 4 timeouts |
| Models that end on the alpha wrap path | 11 (census 2026-12-17, #3019 comment); 2 of them are refused (170991, 85538) |
| Fallbacks of the pass-through of clean parts | 34 of 4476, all end clean, 1.9 % of Apply time (#2432, closed) |
| Distance of the result to a closed input | median 5.6e-6 D; above 1e-3 D on 38 of 3103 models, 21 of them Solidify |
| Timing against MeshFix | models under 100k triangles 6.2x slower (median 1.14 s vs 0.19 s), larger ones faster (#2427) |

---

## 1. R0 Reading the input

**Contract**

- In: a `DMesh3` (any state) and the options. Out: `Mesh` is set to the working copy; the pipeline holds the given input, its
  welded oriented copy (`WeldedOriented`, `givenWelded`), the nesting readings (`NestingReadingsOutwardCached`), the list of
  separable parts (`MeshRobustRepairLostParts.Parts`) and the curved-sheet caps (`CapCurvedSheets`).
- Phase keys: `frame`, `pre_input`, `pre_cap_sheets`, `pre_parts`, `pre_reference`, `pre_nesting_refs`.

**Invariants after the phase**

- The frame is a power-of-two scale, so every later threshold is relative and `2^k` invariant.
- The reference for all volume checks is the oriented welded copy: boundary cracks welded within a hundredth of the shortest edge,
  inconsistent orientation per component fixed by the larger patch, the whole mesh reversed if its boundary-capped signed volume
  is negative (`WindingContouring.OrientedCopy`).
- Nested closed shells follow the nonzero winding rule: an outward shell inside an outward one merges, an inward shell inside an
  outward one is a cavity (`MeshPostRepairCleanup.OrientationFlips`, #2609).

**Algorithm**

```
read(input):
  scale to the power-of-two frame
  capped = CapCurvedSheets(input)          # open sheets that cross a closed solid get a centroid cap per loop when the cap is
                                           # exactly intersection- and degeneracy-free; skipped for standalone parts and 3-vertex loops
  parts  = Parts(input)                    # components linked by padded boxes; "far" if the global degenerate-area threshold
                                           # (1e-12 D^2) would engulf real triangles (global_scale_share > 0)
  ref    = WeldedOriented(input)           # once per Apply(); the volume checks, nesting readings and fallbacks all read it
  nested = NestingReadingsOutwardCached(ref)   # parity reading and nonzero reading (union); the union is stored as the oriented copy
```

**Names**: `apply_reported_inner`, `CapCurvedSheets`, `MeshRobustRepairLostParts.Parts`, `WeldedOriented`, `WindingContouring.OrientedCopy`,
`MeshRepairOrientation.OrientComponents`, `MeshPostRepairCleanup.NestingReadingsOutwardCached`, `MeshRepairMetrics.NestingBound`.

**Known failure modes**

- Nested shells whose two readings differ by more than half of the union (a thin gap, an insert that fills its housing): refused as
  `NestingAmbiguous`, by design (#2609, closed). Two synthetic scenes (same-orientation inward-in-inward, box touching the wall) are documented limits.
- A mirror asymmetry: an outward cavity that touches the wall of an inside-out body is reversed with the body. `CheckInsideOut` (opt-in) reverses a whole inside-out input first (PR 2714).
- Sampling in the orientation vote is frame dependent when decided by a coin flip: use the area share on up to 256 triangle points (lesson of #2628).

**Decisions and dropped ideas**

- Nonzero rule as default after the nesting classification of the corpus (16 of 17 inward cases are true designed cavities).
- A raw input reference (`RawInputReference`, off by default) judges the result against the input itself, not against the library's reading of it; it is not default because an unwelded soup cancels by its own winding number (#1548).

---

## 2. R1 Pass-through of clean parts

**Contract**

- In: the working mesh. Out: either `ResultPath = PassThrough` and an immediate return (the whole input is clean, cavities included), or
  `passed` (clean closed components, up to `MaxFarParts` = 64, with non-touching boxes) plus `rest` for the later rungs; the passed parts are put back into the result at the end.
- Phase key: `pre_pass_through`.

**Invariants**: a part passed through is bit for bit the input's component; no later rung touches it; `PassedThroughTriangles` counts them.

**Algorithm**

```
split(mesh):
  comps = connected components with their boxes
  if mesh is clean as a whole and not ConfigureRepair/RepairF set: return PassThrough       # #1337
  passed = closed components that are clean alone and whose boxes meet no other box          # MeetsAny
  rest   = everything else
```

**Names**: `MeshRobustRepairPassThrough.Split`, `MeetsAny`, `apply_checked`.

**Known failure modes**

- The input-side predicate catches only 10 of the 34 models whose pass-through falls back to the whole-scene path; the canary 278141 fails when it is tightened (#2432, closed with option A: leave).

**Decisions**: the pass-through exists so that a many-part scene with one broken part does not push the clean parts through a lossy rung.

---

## 3. R3 Topology-preserving repair

**Contract**

- In: the (rest) mesh. Out: a mesh meant to be clean, with the input's triangles kept where possible. Phase keys: `repair`, `repair_orient`, `check`, `volume`.
- Accepted only if `NotCleanReason` is empty and `volume_check` passes; otherwise `FallbackReason` records why and R4 starts.

**Algorithm** (`MeshAutoRepair.Apply`, the stage names are the keys of its timing):

```
repair(mesh):
  compute tolerances from the input (relative: D)
  remove inside triangles; repair_orientation                                  # orient_1
  repair_cracks (unique, then 2x tolerance, any), collapse_all_degenerate_edges # welding
  repair_orientation again; cut_orientation_seams if the mesh stays non-orientable   # seams are cut and the cut sides filled
  remove_loners; fill_trivial_holes; fill_any_holes (SimpleHoleFiller, Liepa, MinimalHoleFill, SimpleHoleFiller)
  disconnect_bowties; erosion of boundary triangles if needed (rollback if it empties the mesh)
  collapse_all_degenerate_edges (short edges); repair_orientation(global)
  MeshPostRepairCleanup.Apply   # needle collapses and flips, folds, inside-out components, volume guard
```

**Names**: `MeshAutoRepair`, `MeshPostRepairCleanup`, `fill_any_holes`, `cut_orientation_seams`, `MinimalHoleFill`, `LiepaHoleFill`, `SimpleHoleFiller`,
`apply_core`, `volume_check`, `MeshRepairMetrics.VolumeIoUAtLeast`.

**Known failure modes**

- Far surface made by the repair itself: `CutOrientationSeams` fills (888456) and needle flips in `fix_degenerate_triangles` (36371, 36088, 112530; a no-flip probe gives 0 far triangles). #2889 tracks a gentler flip rule (draft, owner decision after numbers).
- Hole fill: `SmoothedHoleFill` blows the area up on scans more often than on Thingi10K (#2749). H3 (a constrained variant, `smoothedc`) is mixed: 5 of 25 holes below -0.05 d^3 still lose, and the farthest moved vertex is within 0.5 hole diameters in 31 of 42 losing holes, so the "expanding region" mechanism is not the cause; cause not understood.
- The default `MinimalHoleFill` check is O(M) per hole (`CheckFill`); in bulk it dominates (387 holes in 356k triangles: 0.56 s without, 1.77 s with).

**Decisions and dropped ideas**: `CheckFill` default on (#2700, owner 2026-12-13 after a real-data run); the repair stays tolerance based, not exact, because it keeps the input's triangles.

---

## 4. R4 Exact self-intersection resolve

**Contract**

- In: the repaired (or raw) mesh and the oriented reference. Out: a mesh resolved by the exact boolean (`ExactMeshBoolean.Resolve`), rounded with `SafeRounding`. Phase keys: `exact.orient`, `exact.closed`, `exact.gate`, `exact.resolve`, `exact.check`, `exact.volume`.
- Tried in up to four forms, in this order: on the repaired mesh; again oriented by the input if the failure was volume or lost part; on the input itself; once more with the cleanups relative to the largest component (`largestScale`) where far-apart parts make the global degenerate-area threshold engulf real triangles.

**Invariants**: the exact arrangement is the input's surface cut at all self-intersections (BOOLEAN_ALGORITHM.md); the rounding is local and verified (`MeshRoundingRepair`); a resolve is accepted only if it is clean, has the genus of the input where that is measured, and passes `volume_check`.

**Algorithm**

```
resolve_exactly(from, input, orientByInput, largestScale):
  remove thin pseudo-solids (mean thickness 2|V|/A < 1 ulp) unless they own a vertex of a qualifying input part      # ThinComponentsRemoved
  orient components (by the input's solid if orientByInput)
  res = ExactMeshBoolean.Resolve(from) with SafeRounding                                                          # exact.resolve
  reject if genus changed, not clean, or volume_check fails; reject if lost_part(input, res) when largestScale == false   # PartsLostFarReason
  accept: ResultPath = ExactResolve
```

**Names**: `resolve_exactly`, `ExactMeshBoolean.Resolve`, `MeshRoundingRepair`, `ExactResolveReason`, `lost_part`, `RoundingMaxDisplacement`.

**Known failure modes**

- Time: 21-45 s on 0.4-1M triangle inputs, the check once per round (#2431); 2-2.3 h on rotated 719k-triangle inputs, then rejected for degenerate triangles (#2359).
- Far results on open inputs: the resolve adds only hole caps, but a closed result must cap them, which reads as a large Hausdorff distance (#2602, closed; documented in the guide).
- Volume checks that refuse an exact result because the reading of the input drops duplicate or collapsing triangles that the exact result keeps (154 of the Thingi10K fallbacks to Solidify at the time; `RawInputReference` opt-in).
- 170991: the resolve is rejected on this model with "volume differs from the input; input: not closed (winding number)" (see R6 and #3019).

**Decisions and dropped ideas**: `SafeRounding` over strict rounding as default; `StrictRounding` refuses a result with any rounding defect. A frame-invariant exact path is part of #2221 (step 0 done, baseline and upper bounds).

---

## 5. R5 Winding-number solidify

**Contract**

- In: the oriented reference (`solidifyFrom`). Out: `Solidify.Result`, a closed manifold mesh from the contour of the winding number at 1/2 on an adaptive grid, or `SolidifyReason` (`self-intersections`, `solidify failed`, a not-clean reason, `SolidifyTooCoarse`). Phase keys: `solidify`, `solidify.contour.*`, `solidify.selfint`, `solidify.check`.
- The repair runs the solidify with `RetryOnSelfIntersections = false` and stops it on a self-intersecting contour (finishing it only if the wrap fails too).

**Algorithm** (`WindingContouring`, [paper-level]):

```
solidify(mesh):
  octree = refine cells where the winding number is not decided (octree, resolution SolidifyResolution)      # contour.octree
  sample the winding number at corners; find crossings on edges; Hermite data (normals) from the input      # crossings, hermite
  place one vertex per cell (dual contouring), build the mesh; merge gaps                                   # vertices, gaps, mesh
  remove self-intersections by localized replay: unchecked pass 1, replays from the contour                 # intersections, selfint
  if the contour still self-intersects (walls thinner than a cell): once more at half the cell
```

**Names**: `MeshWindingNumberSolidify`, `WindingContouring.ContourRefined`, `MeshRobustRepairSolidifyGuard.TooCoarse`, `SolidifyReason`.

**Known failure modes**

- Features below one cell are lost by design; a part smaller than 16 coarse cells that is merged with another or changes volume by more than 25 % is refused (`SolidifyTooCoarse`).
- Time: 13-25 s on 702-2316 triangle inputs and up to 143 s on 48k (octree, reduce) (#2429).
- 170991 spends 4-6 s here before the wrap runs (run 50141182908).

**Decisions**: grow-round retention of the local refinement default on (#2546); the contour is the rung before the wrap because it needs no alpha and keeps thin parts better than a wrap at the default alpha.

---

## 6. R6 The alpha wrap

R6 has three layers: preparation in the repair (hole fill, parameters, budget), the wrap itself (`MeshAlphaWrap`, sections 6.2 to 6.7), and the simplification and guards that follow (6.8). It is reached only when R5 failed or `SolidifyReason` is set and `AlphaWrapFallback` is on (default).

### 6.1 Preparation in the repair

- Short boundary loops on the welded surface are filled (`SimpleHoleFiller` for triangles, `MinimalHoleFill` above) so the alpha ball does not leak: loops with length `<= max(64 alpha, 8 medianEdge)`, `<= 0.25 D`, area `<= 0.5 componentArea`. Phase key: `wrap.fill`.
- Parameters: `alpha = D / WrapRelativeAlpha` (default 300), `offset = D / WrapRelativeOffset` (default 3000); inputs below `SmallInputWrapTriangles = 64` use the larger of `D/300` and `medianEdge / SmallInputWrapEdgeDivisor`.
- Budgets: `MaxEstimatedTriangles` coarsens alpha and offset together by a factor `k` (`AlphaCoarsening`) so the estimated raw size fits; the optional `WrapTwoPassBudget` replaces the estimate by the pilot's real size (6.7).
- The repair's cluster mode caps the wrap's Steiner points by counted work (`ClusterStops.WorkCap`).

### 6.2 Contract of the wrap

- In: `Mesh` (or a point list), `Alpha`, `Offset`. Out: `Result`, a closed 2-manifold mesh enclosing the input, no vertex closer than `Offset` to it in the guaranteed case; `Status` (`Success`, `PointLimitReached`, `Failed`, ...), `Counts`, `PhaseMilliseconds`.
- `Compute()` first moves the input by the lattice multiple nearest to its box centre (`CenterInput`, default on, #2751) and moves `Result` back; then `compute_with_retry` (a second attempt with an asymmetric box) and, if enabled, `budget_second_pass`.

### 6.3 Setup (`setup`)

```
setup():
  alpha, offset from the options; AlphaField (local alpha) if given; contact = ContactTolerance * offset
  estimate raw size; if above MaxEstimatedTriangles: coarsening k = the alpha whose estimate is the budget (forcedCoarsening for pass 2)
  box = input bounds expanded by margin = 2 (offset + alpha) + 1e-3 max(D, offset)         # asymmetric on the retry
  dt = Delaunay3(box)         # the 8 box corners, a fixed 5-tet decomposition; exact predicates, SoS by vertex id on ties
  every cell Inside; push every facet on the hull as a gate
```

Note: the box depends on `alpha`, so every corner of the initial triangulation moves when alpha changes (relevant for #3027, 6.9).

### 6.4 The carving loop (`refine_and_carve_loop`, `carve_rounds_loop`)

Paper: Portaneri et al. 2022 ([ALPHA_WRAP_PAPER_NOTES.md](ALPHA_WRAP_PAPER_NOTES.md)). The state is a 3D Delaunay triangulation `dt` whose cells are labelled Inside or Outside; the output at any time is the set of facets between an Inside and an Outside cell. A gate is a facet with an Inside cell `c` and an Outside neighbour `n` that an alpha ball can pass: `Phi(f) > alpha` where `Phi` is the smallest empty-ball radius along the facet's dual edge (`facet_empty_ball`).

```
carve():
  while gates not empty:
    pop gate (c, i) with the largest Phi                       # max-heap, key Phi(f)
    skip if c is no longer Inside or its stamp changed; recompute Phi, requeue if it changed, drop if <= alpha
    (from, to) = dual edge of the facet                         # circumcentre of n (or of the facet if n is infinite) to that of c
    if rule_intersection(from, to) finds a point p of the offset surface on the edge:   # rule 1
       insert p (insert_steiner)                                # new cells Inside, their outside facets become gates
    elif cell_touches_input(c) and rule_projection(c, i, to) finds p:                  # rule 2: closest point on offset surface
       insert p
    elif cell_touches_input(c): keep the cell (the facet stays on the result)           # rejected rule 2
    else: label[c] = Outside; push the gates of c's Inside neighbours                    # carving
```

The default implementation runs in **rounds** (`RoundWindow` = 256, [ALPHA_WRAP_ROUNDS.md](ALPHA_WRAP_ROUNDS.md)): pop up to `W` gates in heap order, evaluate them in parallel against the state at the start of the round, keep in heap order every gate whose read set misses the write sets of the kept ones, apply the kept gates (ids assigned serially, writes parallel), push the new gates in heap order. The result is the same for every thread count; the serial loop (`carve_serial`) is the same algorithm with `W = 1`. Only the serial loop, the pinch refinement and the quality refinement insert through `insert_steiner`; the round insertions go through the batch insert (relevant to probes: a trace of `insert_steiner` does not see the main carving).

**Invariants**: every Steiner point lies on the offset surface (rule 1 exactly by bisection with a Lipschitz prune, rule 2 on the segment to the projection); every insertion is rejected if it is closer than `1e-9 alpha` to a vertex or outside the box; rejected rule-1 points make the offset not guaranteed (`rejected_rule1 > 0` fails the result check).

**Names**: `refine_and_carve`, `carve_rounds`, `carve_serial`, `facet_empty_ball`, `rule_intersection`, `cell_touches_input`, `rule_projection`, `insert_steiner`, `Delaunay3.Insert`, `MaxSteinerPoints`.

### 6.5 Refinement at non-manifold spots and for quality

```
refine_non_manifold():     # after the carve
  repeat: find pinch vertices/edges of the label (Inside/Outside) set; for each, pinch_point(c) and insert it (which = 3); carve again
  local trials (LocalPinchTrials) find the spots without a full trial; a confirming full trial at the end
refine_quality():          # RefineMinAngleDegrees > 0 (off by default in the repair)
  quality_point(c, i) for facets with a small angle; insert (which = 4); then refine_non_manifold again
```

Counters: `local_trials`, `local_trials_found/confirmed/missed`, `pinch_corner_points`, `quality_points`. After this step the label is manifold unless `make_manifold` has to move cells.

### 6.6 Pockets, manifold step, extraction

```
remove_pockets(); make_manifold()     # unless the trial already left the labels manifold (manifold_reused)
extract()                            # the facets between Inside and Outside cells, box corners must not appear, box facets dropped
result checks: closed, no bowtie vertex, no box corner on the result, rejected_rule1 == 0   -> Status Failed otherwise
```

`remove_pockets` fills Outside cells enclosed by Inside ones (`pocket_cells`); `make_manifold` flips cells in the stars of non-manifold vertices (`manifold_flips`); `ALPHA_WRAP_MANIFOLD_QUALITY.md` records its quality study.

### 6.7 The size of the raw wrap and the two-pass budget (#2430)

The raw wrap has no a-priori size: it follows the offset surface at the density of `alpha`, with rims and sheets close to the input needing triangles of `offset` size. `MaxEstimatedTriangles` estimates it from the input's area and sharp edges (`EstimatedTriangles = EstimateDensity * area / alpha^2 + band and rim terms`), which overshoots the real raw size 1.35 to 6.85 times (census run 50044043296), so no calibration works.

```
TwoPassBudget (opt-in, WrapTwoPassBudget; design [ALPHA_WRAP_BUDGET_CORRECTION.md](ALPHA_WRAP_BUDGET_CORRECTION.md)):
  pass 1 at the estimated coarsening k1 (the pilot); N1 = its real raw triangles
  k2 = max(1, k1 sqrt(N1 / B)); snap to 1 where k1 sqrt(N1 / (g B)) <= 1       # g = BudgetPassTolerance 1.3; k = 1 is the unbudgeted wrap bit for bit
  pass 2 at k2 if k2 / k1 < 0.9, with forcedCoarsening and a point stop at 1.25 g B steiner1 / n1
  accept at N <= g B and Success; else retry at k3 = sqrt(k1) sqrt(k2); if that is rejected too, keep the pilot (recomputed, deterministic)
```

Measured on 11 open AlphaWrap-path models and a canary (budgets 50k-400k): bit-identical to unbudgeted wherever the size fits, no accepted wrap above 1.3 B, far-area share never worse than one pass, time median 1.4x of one pass (max 3.8x); the retry rescued 6 of 7 stopped or rejected cells. Default off; a default is an owner decision, not made.

### 6.8 Simplification, features, guards

```
simplify(wrapResult):      # phase keys wrap.simplify, wrap.target, wrap.quality
  partition the wrap into 8 slabs; collapse edges within half the offset while triangle quality >= 0.3
  pass 1 unchecked with KeepClearOf active, localized self-intersection replay only if pass 1 leaves pairs; certify the result
features (AlphaWrapSharpFeatures, off by default): snap vertices onto offset planes, creases, 3-plane corners; one bounded retry round (ALPHA_WRAP_FEATURE_VALIDITY.md)
guards on the wrapped result (return false, result kept in Mesh):
  WrapWorkCap          the point limit of a cluster's work budget was reached
  WrapTooCoarse        2..64 far-apart components and UsedAlpha + UsedOffset > 0.05 * largest component diagonal
  WrapPartNotKept      a separable part below 16 alpha is replaced by a blob (MeshRobustRepairSolidifyGuard.TooCoarse with UsedAlpha)
  ThinShellWrap        the wrapped input has a boundary, wrap volume <= 2 area offset and the input's solid (|w| > 0.6 on 32^3) is above twice that
```

**Names**: `MeshRobustRepair.apply_core`, `AlphaWrapFallback`, `MeshAlphaWrap.Compute`, `compute_once`, `setup`, `budget_second_pass`, `MeshRobustRepairSolidifyGuard`, `WrapTooCoarse`, `WrapPartNotKept`, `ThinShellWrap`.

### 6.9 Known failure modes of R6

- **Size depends on alpha in a jumpy way (#3027).** A one-ulp change of alpha at coarsening about 3 changed the raw wrap size 1.4 to 2.2 times (101952, 163739 at 50k); 9 one-ulp cells give 8 distinct sizes (28,064 to 63,570) for 101952 and two states (about 40.2k and 18.5k) for 163739. The wrap is deterministic and its input hash is identical for both alphas. The earlier reading "the first Steiner insertion differs, so the state is wrong from the start" was a probe artefact: the trace saw only the pinch refinement (see 6.4). Cause not understood; the divergence is between setup and the end of the main carving (`cells` 208961 vs 208324 at 101952).
- **Translation dependence (#2965, #2751).** Steiner points are doubles, so near-ties of the refinement depend on absolute coordinates; `CenterInput` (default on) removes this for translates by a lattice multiple. The 1 km pit block (51 s, 2.2 GB, 2.4x triangles at another translation) needs a recheck on master (#2905 is merged). The alpha axis has the same flavour as the translation axis, but no canonical frame exists for a parameter (idea below).
- **Time (#2226, #2430).** The wrap and its simplification take 9-29 s on 1094-3213 triangle inputs; up to 82 s in the alpha-wrap pipelines (40118, 860049 regressed 45 to 72 s).
- **Refusals (#3019).** 170991 (32 closed + 4 inward + 731 open parts, D about 262) ends refused with "scale disparity: a part of the input is lost" at every budget and at alpha factors 1 to 0.25; the only `lost_part` call of the whole `Apply()` is the final check on the 40100-triangle wrap result and it returns lost. 85538 is refused by the thin-shell guard from every alpha factor below 2.0 and accepted wraps have a far-area share above 0.335, so that refusal is correct (documented limit).
- A wrap with holes wider than `alpha` lets the ball in; short loops are filled first, long rims are wrapped on both sides.

### 6.10 Decisions and dropped ideas of R6

- Budget: option D2 (two passes and retry) chosen by the owner (2026-12-17); the estimator calibration was dropped because the estimate overshoots 1.35 to 6.85 times with no stable ratio.
- Rounds instead of the serial loop (lever B) for speed; the serial loop stays as the reference.
- `CenterInput` instead of fixing rounding in the Steiner points.
- Quality refinement and sharp features are opt-in; defaults are bit-identical.
- `PassageWrap` (certified open passages) is a separate class with its own note ([PASSAGE_WRAP.md](PASSAGE_WRAP.md)); not part of the repair ladder.

---

## 7. R7 The final checks

**Contract**: after `apply_core`, `apply_checked_whole_once` runs `lost_part(lostPartInput, Mesh)`; `apply_reported_inner` then runs `FirstLost(parts, Mesh)` (only on success), the nesting check and, if asked, the lost-area report. A failing check turns `Apply()` into false and keeps the result in `Mesh`.

| Check | Where | Rule | `ResultReason` |
|---|---|---|---|
| `lost_part` (winding solids) | `apply_checked_whole_once`, also inside R3 and R4 candidates | a closed part of the input of at least `MinComponentDiagonal` of the largest component has no covering in the result's solid, judged relative to the largest component | `LostFarPart` (components far apart) |
| `FirstLost(parts)` (separable parts) | `apply_reported_inner` | no result triangle within 0.25 of the part's diagonal of any sampled vertex of the part | `LostFarOpenPart`, `LostFarPart`, `LostSeparatePart` |
| Nesting | `apply_reported_inner` | outward shell inside outward and readings differ by more than half | `NestingAmbiguous` |
| Lost area (opt-in) | `MeasureLostArea` | reports, never changes the result | none |

Two different lost-part checks exist and they have different semantics (winding solid versus sampled parts); a diagnostic on one says nothing about the other.

**Known failure modes**: a part of the input that the grid or ball does not resolve (a blob or a speck replaces it) is caught only by the per-part guards of R5 and R6 or by these checks (#1882, #1930); `MinComponentDiagonal` and the 0.25 coverage are thresholds with no real-data tuning record (unverified).

---

## 8. R8 Clusters and budgets

- `apply_clusters`: if the whole scene fails and the input splits into 2 to 64 clusters (padded boxes, 1e-3 of the diagonals), each cluster is repaired in the scene's working frame and the results are joined. Abort (`ClusterStop`): a cluster fails, overlaps another cluster's box, makes degenerate triangles in the scene, makes an unclean union, or exceeds the work cap.
- Scenes with more than 64 far parts never reach the cluster path or the pass-through (`MaxFarParts` = 64): they go through the whole-scene ladder with one global alpha. 170991 has 767 components, so this is the path it takes (hypothesis, not tested: the refusal of 170991 is a limit of one global alpha on a scene with 700+ parts spread over D about 262, and the cluster path is not available).
- `Apply()` runs the whole-scene ladder a second time in some cases (unverified: `reset_outputs_keeping_attempt` keeps the first attempt's phases as `attempt1_*`) (`reset_outputs_keeping_attempt` keeps attempt 1's phases as `attempt1_*`).

---

## 9. R9 Result reporting

`Apply()` returns true only when `ResultReason == ""` and `NotCleanReason` is empty. For diagnosis: `ResultPath`, `FallbackReason` (why R3 failed), `ExactResolveReason`, `SolidifyReason`, `WrapReason`, `ResultReason`, `RepairVolumeIoU`, `ResultVolumeIoU` (opt-in), `PhaseMilliseconds`, `UsedExactResolve/UsedSolidify/UsedAlphaWrap/UsedInput`, `ClusterCount`, `ClusterStop`. `UsedInput` means that a stage fell back to the input as its source, not that the input is the result.

---

## 10. Open problems seen through this document

| Problem | Phase | What the document says |
|---|---|---|
| #3027 size jumps with alpha | R6 setup, 6.4 carve | the divergence is before the pinch refinement; compare triangulation hashes after setup and after the main carving, with `RoundWindow` 256 and 0, and with the box fixed while alpha changes by one ulp (the box margin depends on alpha) |
| #3019 170991 lost part | R4, R7, R8 | the wrap result loses a part; the wrap is only reached because R3 and R4 failed on a scene with 767 components and far parts; the identity of the lost part is not known |
| #3019 85538 thin shell | R6 guards | refusal is correct by the pre-registered rule; documented limit |
| #2965 translation | R6 `CenterInput` | recheck on master |
| #2749 hole fill area | R3 | mechanism not the expanding region; look at the 5 remaining losers |
| #2889 needle flips | R3 | gentler flip rule, numbers first |
| #2427, #2429, #2430, #2431, #2359, #2226, #2221 | all | the 20 s rule: each rung has a slow tail; no common cause |

## 11. References

Portaneri, Rouxel-Labbé, Hemmer, Cohen-Steiner, Alliez, *Alpha Wrapping with an Offset*, SIGGRAPH 2022. Internal: [ALPHA_WRAP_PAPER_NOTES.md](ALPHA_WRAP_PAPER_NOTES.md), [ALPHA_WRAP_ROUNDS.md](ALPHA_WRAP_ROUNDS.md), [ALPHA_WRAP_BUDGET_CORRECTION.md](ALPHA_WRAP_BUDGET_CORRECTION.md), [ALPHA_WRAP_FEATURE_VALIDITY.md](ALPHA_WRAP_FEATURE_VALIDITY.md), [ALPHA_WRAP_MANIFOLD_QUALITY.md](ALPHA_WRAP_MANIFOLD_QUALITY.md), [ALPHA_WRAP_QUALITY.md](ALPHA_WRAP_QUALITY.md), [ROBUST_REPAIR_SCALE_FREE.md](ROBUST_REPAIR_SCALE_FREE.md), [PASSAGE_WRAP.md](PASSAGE_WRAP.md).
