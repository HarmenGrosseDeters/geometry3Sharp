# MeshOffset and dual contouring of geometry3Sharp: algorithm

Audience: a geometry programmer who does not know the code. This text explains the phases M0 to M6 of `MeshOffset` (offset and inset of a closed mesh by a Euclidean distance) and the dual contouring stages S1 to S5 it runs inside M3. It names what each phase takes and gives, the rules that matter, and what is known to go wrong. It does not replace the code or the older design notes, which it links.

Phases are named as in the keys of `MeshOffset.PhaseMilliseconds` where one exists (`inputcheck`, `setup`, `sparse`, `distance`, `signs`, `cells`, `contour`, `band`, `refine`, `selfcheck`, `first`, `fallback`, `coarser`). `DualContouring.PhaseMilliseconds` is a separate dictionary: `sample`, `crossings`, `gaps`, `hermite`, `vertices`, `intersections`, `mesh`, `simplify`.

Evidence tags. **[code]**: read in the code of master on 2026-12-17 (the Contract, Invariants, Algorithm and Names blocks of sections 1 to 7 are [code] unless a tag says otherwise). **[doc]**: taken from a design note or an owner decision, linked. **[run]**: a measurement, with the run id or issue comment; the runs are of the Thingi10K workflow `mesh-offset-thingi.yml` (300 models, 0.5, 2 and 5 % of the bounding box diagonal, Outward and Inward) unless said otherwise; a run that used a subset (the first 100 models, or a few models of a probe) says so where it is cited. A claim without a tag in a "Known failure modes" or "Decisions" block is [doc] or [run] by the issue it names.

Conventions. `d` is the signed `Distance` (positive: offset, negative: inset). `sd(x)` is the signed distance to the input, positive outside. `u(x) = |sd(x)|`. The field is `F = d - sd`; the result is the surface `F = 0`. A node is inside the offset solid iff `F > 0` (`sd < d`); a cell is a candidate iff it has corners with `F > 0` and with `F <= 0`. `h` is the cell, `RelativeCellSize * |d|` (default 1/4) or `CellSize`. `tol` is the band tolerance, `BandTolerance` or half a cell. "Certified" in the measurements before PR 3397 means `BandDeviation <= tol` only; `BandCertified` now also needs `SurfaceComplete` (section 0.2).

---

## 0. Overview

### 0.1 Pipeline and the data handed on

```
 closed mesh (doubles), Distance d, RelativeCellSize / CellSize, BandTolerance, limits (MaxGridNodes, MaxStoredNodes ...), opt-in options
   |
 M0 input and frame       scaled copy (extent in [1,2), power of two), refPt, tree      fail: InvalidInput, NotClosed, InsideOut, InvalidParameters, Cancelled
   |
 M1 grid and field        nodes, F = d - sd, candidate cells (dense array), or
   +-- M2 narrow band     (a branch of M1 where the dense grid does not fit or a halving needs it): Lipschitz pruning to the cells that can hold
   |                      the surface, same values and cells     fail: GridTooLarge, Empty, NotResolved, Cancelled
   |                      (M1/M2 are repeated on a finer grid, `decide`, while M3 finds no triangle and a part may still be left)
 M3 contouring            DualContouring: S1 crossings, S2 Hermite data, S3 vertices, S4 polygons and resolve, S5 mesh   => Result (closed, manifold)
   |
 M4 band certificate      BandDeviation, UncertifiedTriangles, BandCertified (a proven bound on |sd - d| over the triangles)
   |
 M5a RefineUncertified    (opt-in) local finer cells, inside one attempt, before the way back
   |
 M5d missing surface      cover of the offset surface against the result (`CheckMissingSurface`, on), finer cells around what is missing (`RefineMissingSurface`, on), inside one attempt
   |
 M6 way back              translate and unscale; if the way back broke self-intersection freedom or left a degenerate triangle, repeat M0 to M6 (`compute_once`) with another grid shift
   |
 M5c AllowCoarserCell    (opt-in) after M6, only after GridTooLarge: a new MeshOffset at cell |d|/2; kept if Success
 M5b FallbackToFinerCell  (opt-in) after M6, only if the result is uncertified and no coarser cell was used: a new MeshOffset at half the cell on the whole grid; kept only if certified
   v
 Result (DMesh3), ResultStatus, SelfIntersectionFree, BandCertified, BandDeviation, UncertifiedTriangles, UsedCellSize, timings
```

### 0.2 The central idea

- **Contour a distance field, certify the band.** The offset surface is the level set `d = sd`. The field is evaluated at grid nodes from nearest-triangle distance queries (doubles, with the exact ray-parity sign), the surface is extracted by dual contouring, and the result is then checked against the exact field, not against the grid.
- **Both sides are proven, the topology is measured.** The band certificate proves that every point of the result is within `BandDeviation` of the true offset distance. The cover (M5d) proves that every point of the true offset surface is within `MissingBound` of the result, except the end of a part where it is thinner than about 0.02 cells, up to a cell long (`MissingThinPoints`). `BandCertified` needs both. The topology is not proven; a stage that would prove it (A2) was probed and shelved (section 8).
- **Scale free and position free.** The input is processed as a copy scaled by a power of two and, far from the origin, translated, so that an input scaled by a power of two gives the scaled result bit for bit (`Similarity.All()` tests); a moved input gives the same result up to the way-back rounding (M6) when it is recentred, or up to the shifted grid rounding within 16 extents of the origin.
- **Failure is a status, not a guess.** A grid that is too large, a part that may be lost between nodes, or an invalid input gives a status; `Result` is null for the refusals and for `GridTooLarge`, `Empty` and `NotResolved`, while `Failed` may keep a result for diagnostics. `Success` always carries a closed manifold mesh whose quality is reported by flags.

### 0.3 The output specification

| Quantity | Definition |
|---|---|
| Offset solid | `{x : sd(x) <= d}`: for `d > 0` the input plus a shell of thickness `d`, for `d < 0` the points of the input deeper than `|d|`. The result approximates its boundary. |
| `ResultStatus` | `Success`, `Empty` (nothing left, proven from the node distances), `GridTooLarge`, `NotResolved` (a thin part may be left, the retries did not decide), `InvalidInput`, `NotClosed`, `InsideOut`, `InvalidParameters`, `Cancelled`, `Failed`. |
| Closed and manifold | Every `Success` result is closed and 2-manifold (checked, else `Failed`). |
| `SelfIntersectionFree` | Decided exactly by the contouring stage; false if its repair could not remove every intersection or a degenerate triangle is left. True promises a clean solid as far as `MeshRobustRepair.NotCleanReason` checks. |
| `BandDeviation` | A proven upper bound of `|sd(x) - d|` over every point of every result triangle (one-sided: result near surface). |
| `BandCertified` | `BandDeviation <= tol`, `SurfaceComplete` (`MissingBound <= tol`) and `SelfIntersectionFree`. By default `tol` is half a cell, an owner decision (#2623). |
| `UncertifiedTriangles` | The triangles whose own bound exceeds `tol` after the allowed splitting. |

Not promised: triangle quality (a degenerate triangle is avoided, a `Success` result is not guaranteed free of them, M6); features narrower than about a cell (they can be lost or merged); exactness of any value (the band is a bound, not an equality). A far result is the near-origin result translated: the translation back rounds each coordinate once and `BandDeviation` includes it.

Cost shape, one sentence (run, #2724 and #2623): on large results (4 to 5M triangles at 0.5 % of the diagonal) the sparse build is 15 to 20 % of the time, the contouring about 40 %, the band certificate 35 to 40 %; the per-cell median times of the 1800 cases of the 300 models on a 2-vCPU VM before the sparse grid (master 11bdc0fb, #2624 comment 7662996989; not current figures) are 35 s (Outward) and 30 s (Inward) at 0.5 %, 6.0 s and 3.5 s at 2 %, 2.0 s and 0.7 s at 5 %; the overall p50 is 3.0 s (3,017 ms, all 1,800 cases, including 2 timeouts at 300 s; p95 85,671 ms; same comment). Shares: runs 49585998543 and 49606551980 (#2724 comment 7751065874) [run].

---

## 1. M0 Input and frame

**Contract**

- In: `Mesh` (`DMesh3`), `Distance` (finite, non-zero, magnitude at most 2^900), cell options, `BandTolerance`, limits.
- Out: a scaled and possibly translated copy `mesh`, the factors `s = 2^k`, `refPt`, the AABB tree of the copy, `h`, `tol`; or a failure status and `Result = null` (`Failed` after contouring may keep a result for diagnostics). The given mesh is never modified.
- Isolated vertices (not used by a triangle) are ignored, also non-finite ones.

**Invariants after the phase**

- All used coordinates are finite and the extent `max(box size, |d|)` is within [2^-900, 2^900].
- `extent * s` lies in [1, 2); `d`, `h`, `tol` are scaled by the same `s`. A power of two scale is exact, so every later value is a power-of-two multiple of the value at scale 1.
- The mesh is closed (no boundary edge), has non-negative volume, and its winding number is 0 or 1 everywhere (`OverlapsItself` is false). Touching parts (contacts), cavities and separate parts are accepted.
- Where the part's box centre is more than `RecentreExtents` (16) extents from the origin in a coordinate, the copy is translated by `refPt`, a multiple of the largest power of two at or below `h`; the translation is exact (Sterbenz).
- Diagnostics: `ResultStatus`, `UsedCellSize` (in input units), `PhaseMilliseconds["inputcheck"]`, `["setup"]`.

**Algorithm**

```
prepare(mesh, d):
  validate d (finite, non-zero, |d| <= 2^900), RelativeCellSize in (0, 1/2] or CellSize <= |d|/2, BandTolerance finite, MaxBandSplitDepth >= 0   # else InvalidParameters
  drop isolated vertices; require finite coordinates; require mesh closed (NotClosed)
  (null or empty mesh is refused before the parameters are validated)
  extent = max(box.MaxDim, |d|);  k = -exponent(extent);  s = 2^k                   # extent outside [2^-900, 2^900]: InvalidInput
  (recentring below applies only where h >= 2^-1000 and the rounded refPt is finite; otherwise refPt stays 0, no failure)
  copy = s * mesh;  d = s * d;  h = (CellSize > 0) ? s * CellSize : RelativeCellSize * |d|
  refPt = per coordinate, if |s * centre| > 16 * (s * extent): round(s * centre / q) * q, q = 2^exponent(h)    # else 0; all in the scaled frame
  copy -= refPt
  if volume(copy) < 0:        fail InsideOut
  if OverlapsItself(copy):    fail InvalidInput                  # winding outside {0,1}: the parity sign would invent a cavity
  tree = DMeshAABBTree3(copy)
```

Key details. The sign of `sd` comes from the ray-crossing parity of `DMeshAABBTree3.IsInside`, which is the solid only where the winding number is 0 or 1, hence the overlap check. The check is exact (integer winding). `OverlapsItself` runs `ExactMeshBoolean`; if that throws `InvalidOperationException` it returns false, so the input then proceeds without the proof that the winding is in {0, 1}. Inputs with self-intersections that are only contacts are accepted; others must be repaired first (`MeshRobustRepair`, `ExactMeshBoolean.Resolve`) or wrapped (`MeshAlphaWrap`).

Early refusal (opt-in, `EarlyRefusalVolThicknessFactor > 0`, default 0; `d < 0` only, #3207): after the overlap check, `t = 2*|V|/A` of the copy (centred volume and area, `VolumetricThickness` in input units); if `|d| >= factor * t` the status is `NotResolved` with `EarlyRefusedVolThickness = true` and `SuggestedCellSize = 0`, before the tree and the grid are built. It is a heuristic, not an emptiness proof (#3134).

**Names**: `MeshOffset.Compute`, `compute_attempts`, `compute_once`, `OverlapsItself`, `RecentreExtents`, `Pow2`, `Exponent`, `MeshOffset.Status`.

**Known failure modes**

- #1832 (closed): Success with BandCertified true on a self-overlapping closed input, result with a cavity. Fixed by the overlap check, status `InvalidInput`.
- #1802 (closed): at UTM coordinates, needle triangles on creases from the rounding of the position. Fixed by the recentring (`refPt`).
- #1786 (open): stabilisation phase, dogfood scenarios and fuzzer for this and other operations.

**Decisions and dropped ideas**

- Refuse instead of repairing: an open or inside-out mesh has no well defined solid, so `NotClosed` and `InsideOut` are statuses of the contract (the class documentation of `MeshOffset`; the route of the operation is decided in [MESH_OFFSET.md](https://github.com/HarmenGrosseDeters/geometry3Sharp/blob/f30fc4b172493fbbe0a9ee4e6cbbd556a96aa0eb/docs/design/MESH_OFFSET.md) section 9, 2026-11-13, a refusal rule is not recorded there).
- Option B of [MESH_OFFSET.md](https://github.com/HarmenGrosseDeters/geometry3Sharp/blob/f30fc4b172493fbbe0a9ee4e6cbbd556a96aa0eb/docs/design/MESH_OFFSET.md) (a thin API over `MeshAlphaWrap`) stays the documented route for broken inputs, not part of `MeshOffset`.

---

## 2. M1 Grid and field

**Contract**

- In: the scaled copy, its tree, `d`, `h`, the grid shift of the attempt, the limits.
- Out: a list of candidate cells (a cell is the lowest corner `(i, j, l)`, the grid origin and `h` fix its position), a node value function `F(node)`, and the largest distance `maxU` among nodes that may be inside the input.
- The grid covers the box of the input, plus `max(d, 0) + 2h`, shifted by an odd fraction of a cell (`GridShifts`; attempt 0 uses `GridShift`).

**Invariants after the phase**

- `F` at a node is `d - sd(node)` computed by the same code on the dense and the sparse path, so both give the same candidate cells and values (tested bit for bit).
- A cell is a candidate iff the signs of F at its 8 corners are not all equal. Nodes farther than the capped distance `|d| + 2h` hold the cap; only their sign matters.
- A node within `1.5 h` of the input needs no inside test: `|d| >= 2h` (the cell options allow `CellSize <= |d|/2` and `RelativeCellSize <= 1/2`) gives `1.5 h < |d|`, so the sign of `F` there is that of `d - sd` with `|sd| <= 1.5 h`, whatever the side.

**Algorithm (dense path)**

```
field(grid):
  for each node n (parallel over z slices):
     u[n] = min(sqrt(distance^2 to nearest triangle, capped at cap), cap),  cap = |d| + 2h
  signs:  for each node with u > 1.5 h not yet decided:
            side = IsInside(node) ? -1 : +1            # one exact parity test per connected set of far nodes
            flood fill: every undecided neighbour m of a far node gets the same side (also a near one, u[m] <= 1.5 h);
            only far neighbours are queued   # a near node next to a far outside node must be outside: needed for NodesExcludeAPart at |d| = 2h
  F[n] = d - (side[n] < 0 ? -u[n] : u[n])
  maxU = max u[n] over nodes with side <= 0           # nodes that are not known to be outside
  cells = { c : corners of c have both F > 0 and F <= 0 }
```

When no cell is a candidate: for `d >= 0` or when `NodesExcludeAPart` (`maxU < |d| - 0.8661 h`, because `u` is 1-Lipschitz and a part that survives an inset of `|d|` contains a ball of radius `|d|`, so some node lies within `sqrt(3)/2 h` of its centre) the status is `Empty`, proven. Otherwise a part thinner than the grid may be left between nodes (#1597) and `decide` chooses the next grid:

```
decide():   # a grid found nothing and cannot be excluded as empty
  the first time, for an inset: if no_point_deeper_than(|d|):  Empty              # the search on cubes, below (#3201)
  if refinements < MaxCellRefinements (default 2) and the halved grid fits:  h /= 2     # dense if it fits, else sparse within min(MaxStoredNodes, MaxRefinementNodes) (the grid that found nothing has at most half of that many stored nodes)
     # (when the dense halving does not fit but the dense retry at h/4 does (`masterRetry`), the sparse halving is skipped: pre-sparse master bit-identity, PR 2720;
     #  laterTooLarge restores h, UsedCellSize and the sparse fields when a halving fails and decides again)
     # (where it is skipped, its pruned sparse grid is built for the emptiness proof alone: proven gives Empty at h/2, else as if not tried; #3147)
  elif RetryAtSuggestedCell (default true) and not yet retried and (the dense grid at h/4 fits, or the grid that found nothing has at most MaxStoredNodesForRetry / 4 stored nodes; MaxStoredNodesForRetry <= 0 uses MaxStoredNodes):   h /= 4     # one grid at the suggested cell
  else:                                                                        fail NotResolved, SuggestedCellSize = h / 4
```

**The search on cubes** (`no_point_deeper_than`, `MeshOffsetEmptyProof.cs`, #3201). An inset by `a = |d|` is empty where no point inside the input is farther than `a` from its surface. The grids can show that only where the
deepest point is at less than `a - 0.8661 h`, and they pay the cell `h` everywhere: an inset 2 % beyond the largest inscribed ball took up to 30 s. The search starts with one cube around the input and splits a cube in 8 unless one of these holds
(`u` is the distance from the surface, `c` the centre of the cube, `R` its half-diagonal):

1. `u(c) + R < a`. `u` is 1-Lipschitz, so no point of the cube is farther than `a`.
2. `c` is outside and `u(c) >= R`. The surface does not meet the cube, so all of it is outside.
3. `sum w_i d_i < a` at the 8 corners, where `d_i` is the distance from a triangle `i` and the weights `w_i >= 0` have the sum 1. Everywhere `u <= d_i`, so `u <= sum w_i d_i`. The distance from a triangle is a convex function, so the sum is convex and its largest value in the cube is at a corner.

Rule 3 holds for any triangles and weights. The code takes the triangles nearest to the centre and to the corners, and weights that make the gradients of the `d_i` at the centre cancel as far as possible. That is what the deepest point of
a part looks like: its ball touches the surface on opposite sides. Between two parallel faces the sum is half the thickness everywhere, so the cost does not depend on how close `a` is to it. With rules 1 and 2 alone a plate inset by 0.05 % too
much needed more than 9 million cubes; with rule 3 it needs 19,000. (Weights that also prefer the nearer triangle are worse: the sum then has a slope.)

A centre inside with `u(c) > a` is a part that is left, and ends the search without a proof. So do cubes smaller than `a / 1024`, and more cubes than `EmptyProofMaxEvaluations` or twice the nodes of the grid that found nothing. The bounds have a
margin of 1e-12 of the coordinates for rounding. That is enough because the distances are taken to the closest point (`FindNearestTriangleByClosestPoint`); the root of the usual squared distance can be some 1e-8 of a triangle's size too small near the surface. The cubes of one level are independent, so the result and the number of cubes do not depend on the threads.

Only the all-empty case is refined: a thin part lost next to a thick one found stays `Success` with the thin part missing; M5d reports it (`SurfaceComplete` false) and brings it back on request.

**The grid shifts** (`MeshOffset.GridShifts`, one per attempt of M6; attempt `a` uses `GridShifts[a]`, in cells):

| attempt | shift (x, y, z) |
|---|---|
| 0 | 0.1371, 0.2713, 0.3891 |
| 1 | 0.2893, 0.4417, 0.1259 |
| 2 | 0.4631, 0.0873, 0.3347 |
| 3 | 0.0911, 0.3769, 0.4723 |

The origin of the grid is `box.Min - margin - h * shift`, `margin = max(d, 0) + 2h`. The rule behind the values is only that they are odd fractions of a cell (all below half a cell), so that faces at round coordinates (CAD data) do not land on grid nodes and each attempt gets another grid and contour. Shift 0 is the one `WindingContouring` uses; the code records no further derivation of the other three.

**Names**: `GridFits`, `decide`, `no_point_deeper_than`, `laterTooLarge`, `NodesExcludeAPart`, `GridShifts`, `MaxGridNodes` (default 64M, also 2^28 hard), `MaxCellRefinements`, `MaxRefinementNodes`, `RetryAtSuggestedCell`, `SuggestedCellSize`, `RefinementLimited`.

**Known failure modes**

- #1597 (closed): an inset leaving a part thinner than half a cell returned `Empty`. Fixed by the halvings and the retry.
- #2625 (closed): Inward `NotResolved`: 6 cases in the 100-model run, 15 in the 300-model run (cut to 6 by PR 2720, halvings on the sparse grid); closed by PR 2879 (`MaxStoredNodesForRetry`).
- #2624 (closed): `GridTooLarge` at 0.5 % of the diagonal, 65 of 600 cases; the sparse grid brought it to 4 (and 11 of 1800 on the 300 models).

**Decisions and dropped ideas**

- Dense path kept next to the sparse one (owner 2026-12-12): retire it only after a runner re-run shows the sparse path bit-identical and not slower; the 100-model comparison (runs 48988523498 before and 49097147938 after the sparse grid; the 443 identical Successes are the kill reference of P2 in #2623 comment 7680037378; the median time was not published for that comparison) had 443 common Successes, but all of them fit `MaxGridNodes` and ran on the dense path in both runs, so it does not test sparse against dense. The bit-identity of the two paths rests on the unit tests that force the sparse path (`ForceSparseForTests`).
- Owner decisions 2026-12-12: #2637 (the suggested-cell retry may ignore `MaxRefinementNodes` for one grid) and 2026-12-15: #2879 (option C, `MaxStoredNodesForRetry`).
- `AllowCoarserCell` (a coarser `d/2` fallback for `GridTooLarge`) was decided as an opt-in, default off (owner 2026-12-12) and is in the code since PR 3047 (M5c, section 6): the other fallback to a different cell is `FallbackToFinerCell` (finer, opt-in).

---

## 3. M2 Narrow band (sparse grid)

**Contract**

- In: the tree, `d`, `h`, the grid, `cap`, the stored node limit (`MaxStoredNodes`, default 10M; `min(MaxStoredNodes, MaxRefinementNodes)` for a halving; `MaxStoredNodesForRetry` for the retry at the suggested cell).
- Out: the same candidate cells and node value function as M1, only for nodes of cells that can hold the surface; `Stored` nodes; `MaxInsideU` (the largest `u` among nodes not known to be outside, for `NodesExcludeAPart`); `TooLarge`, `NothingKept` (every cell pruned: `Empty` where `NodesExcludeAPart(MaxInsideU)` proves it), `Cancelled`.
- Used where the dense grid would exceed `MaxGridNodes` (or 2^28 nodes), and for halvings that do not fit densely.
- Also used where the dense grid fits but has more than 4 million nodes (`PreferSparseNodes`, #3201) or is the retry (#3113): the same mesh, without the distances at the nodes away from the offset. The dense grid still runs where the band exceeds `MaxStoredNodes`, and where nothing is found and the sparse grid proves `Empty`: it can prove more than the dense nodes, and the verdict stays the dense one.
- The sparse path refuses an axis above `SparseMaxAxis = 2^21` nodes; the dense path allows an axis up to `int.MaxValue`, so the sparse path has the tighter axis cap.

**Invariants after the phase**

- The kept cells are a superset of the candidate cells (cells with a sign change): `F` is 1-Lipschitz, so a cube of half diagonal `R` around `c` can hold a zero of `F` only if `|u(c) - |d|| <= R` (+ a fixed slack `1e-11 * (1 + diag)`, `diag` the grid box diagonal; the early design note proposed an evaluated error bound `2e`, the code does not use it), and a sign change proves a zero.
- Node values are those of the dense path, node by node. The candidate cells come in the dense order (z, then y, then x).
- No level may keep more cells than the finest-level cap derived from `MaxStoredNodes` (`keptCount > capFinest` at every level; a memory guard, a tighter per-level rule refused cases that fit), and a second cap refuses more corner nodes than `MaxStoredNodes` (`map.Count > maxStored`).
- After the pruning the sparse sign pass gives each stored near node that no far stored node reached a side (`nearSide`: from the first of its 6 grid neighbours that is far, `u > reach`, stored or not, whose side is computed on demand) so that the values equal the dense path's. There is no geometric per-level cap, so a hopeless case can run to about 8 times the limit in distance evaluations before it fails; further bounds: `EffectiveStoredLimit = 2^27 - 16` nodes and `ChildrenArrayTooLarge` at 2^24 kept cells per level.

**Algorithm**

```
build_sparse_band(tree, d, h, origin, n, cap, limit):
  level 0 = one cell over the whole grid, edge 2^L * h
  for level l = 0 .. L:
     for each kept cell c (parallel):  keep if | u(centre) - |d| | <= R(l) + slack      # no sign needed; u(centre) is the nearest distance capped at cap + R(l) (the radius is added to the cap)
     fail TooLarge if keptCount > capFinest or the children array would be too large (`ChildrenArrayTooLarge`), before the children are made;
     split the kept cells into 8 (level l+1), children outside the grid (index >= n cells) are dropped
  nodes = corners of the kept finest cells (hash of packed keys)
  distances at nodes; sides by exact inside tests per connected set of far nodes; F by the formula of the dense path
  cells = kept finest cells with a sign change, in dense order
```

**Names**: `build_sparse_band`, `SparseBand`, `UsedSparseGrid`, `SparseStoredNodes`, `SparseKeyBits` (21, axis limit 2^21), `MaxStoredNodes`, `MaxStoredNodesForRetry`, `ForceSparseForTests`.

**Known failure modes**

- #2687 (closed): unit box at `d = 0.004` took 30 s and 3.4 GB (contour 19 s) when filed; a later local run at the reporting head (12d55f16) did not reproduce those numbers: 173 s and 9.9 GB, 12M triangles (comment 7762589999). On master 3b8fbe39 and later it returns `GridTooLarge` in 5.6 s and 0.7 GB at the default `MaxStoredNodes` (comments 7717713650 and 7762589999).
- #2724 (closed, folded into #2623): sparse retry on a thin plate takes 36 s (4.2M triangles) where master gave `NotResolved` in 0.7 s. The time is about 6 microseconds per stored node plus the triangles; `MaxStoredNodes` bounds memory (about 4 GB at the cap), not time.
- The 10M default is effectively a memory limit of a 7 GB machine: a node-limit run at 25M (run 50092614355, probe branch `claude/p3-fallback-nodes-probe`) certified 5 of 21 miss cases, 12 ran out of memory [run].

**Decisions and dropped ideas**

- Design note [MESH_OFFSET_NARROW_BAND.md](MESH_OFFSET_NARROW_BAND.md): hierarchical Lipschitz pruning. A plain band around the input at distance `d` was not chosen: it must be about 10 cells thick against 1.7 for the surface itself (the note, section 2), which keeps 13 % of the dense box for a unit cube and most of it for thin or hollow parts. The first version of the note never reported `Empty` from the sparse path; the code does where every cell is pruned (`NothingKept`) and where `NodesExcludeAPart(MaxInsideU)` holds.
- Separate public `MaxStoredNodes` (owner choice A, 2026-12-13); `MaxGridNodes` only picks dense versus sparse.

---

## 4. M3 Contouring (dual contouring, stages S1 to S5)

**Contract**

- In: the candidate cells, `F(node)`, an `Implicit` with `Value` (used only for a finite-difference gradient when `HermiteF` returns false; the exact bisection runs only when `HermiteF` is null, and `MeshOffset` always supplies it), `HermiteF` (the point of the offset surface on a grid edge and the outward normal there), `Bounds`, `AreaFloor`, `Simplify = false`.
- Out: `Mesh` (closed, manifold), `NonManifoldTriangles`, `SelfIntersectionFree`, counters (`SelfIntersectionsFound`, `SelfIntersectionsLeft`, `CheckedTriangles`, `ClampedFaceVertices`...), `PhaseMilliseconds`.

**Invariants after the phase**

- One polygon per crossing grid edge, around it the 4 cells; a polygon is split into triangles by the diagonal that keeps it inside the envelope (Wang's criterion).
- A forced diagonal (one concave vertex) is taken without the `AreaFloor` check; the floor is checked in the free choice (`append_quad`); one exactly coplanar `Orient3d` test (`onPlane`) or two or more concave vertices insert an edge vertex (a 4-triangle fan). A triangle is covered (no self-intersection check) when it lies in the envelope of its grid edge by this criterion: a quad of four single-patch cells of one size whose vertices are strictly inside their cells; envelopes of different grid edges are disjoint, so two covered triangles cannot intersect (`CoveredTriangles`; the others are `CheckedTriangles`).
- A cell vertex lies strictly inside its cell (margin `QEFCellMargin`); face vertices and edge vertices lie on grid faces and edges. The QEF solve also returns the solution on the dominant plane only (rank 1, `mass + (e0 . b / lambda0) e0`, clamped into the cell margin): this is `vertexMass`, the fallback of the self-intersection repair for ordinary vertices; `ring_target` projects the neighbour centroid onto that dominant plane for transition vertices. Every triangle either lies in a region disjoint from all others (covered, no check) or is checked exactly against the others.
- `NonManifoldTriangles == 0` for a `Success` (else the status is `Failed` or the refinement is rejected).

**Algorithm**

```
DualContouring.Generate():                                      # sparse mode, CandidateCells given
  S1 crossings:  flood fill over the candidate cells (breadth first, fronts):
                   per front: evaluate corner values (parallel); serial: for each cell, each of its 12 edges once (seen set):
                   sign change -> crossing edge, add its 4 quadrant cells to the next front (visited set)
                 sort the crossings in a fixed order (node key, axis, coarse)
  S2 hermite:    per crossing edge (parallel): HermiteF -> point p on the edge and normal n      # regula falsi (Illinois) on F, 40 steps at most; normal = side times the unit vector from the nearest input point; if `hermite` returns false (no nearest triangle, or zero distance) a finite-difference gradient of `Implicit.Value`
  S3 vertices:   per cell (parallel): group the cell's crossings into surface patches (inside corners connected along cube edges, face rule on
                 ambiguous faces), one vertex per patch = QEF minimum of the (p, n) pairs (eigendecomposition, `QEFEigenTolerance`; a box-constrained active-set solve over the 26 faces, edges and corner of the cell box, margin `QEFCellMargin`), strictly inside the cell
                 (manifold dual contouring: several patches -> several vertices)
  S4 polygons:   serial: append all vertices (cellEdgeVertex / cellFaceVertex tables); per crossing edge build the polygon from the 4 cell vertices;
                 faces between cells of different size, and ambiguous faces between two single-patch cells of one size, get a face vertex (Ju and Udeshi 2006; `face_may_need_vertex`; a face next to a cell with several patches of the same size as its neighbour gets none), the polygon becomes a fan around an edge vertex
                 resolve_self_intersections: check the not covered triangles exactly against all; move the vertices of the intersecting pairs
                 (per vertex, by how often it has been moved: the first 4 moves go half way to the fallback, the next 2 to the fallback, later moves to the last resort `vertexLast`; the fallback is `vertexMass` (the rank-1 dominant-plane QEF solution inside the cell), for transition vertices `ring_target`, the centroid of the neighbours moved onto the vertex's dominant plane and clamped into its cell; the last resort `vertexLast` is the cell centre for a single-patch cell, the crossing centroid for a coarse single-patch cell, halfway between the edge-crossing centroid and the cell centre for a multi-patch cell, clamped inside the cell), rebuild the tree, repeat up to 10 rounds
  S5 mesh:       result mesh, counters; a negative signed volume reverses the orientation
```

The hot spots on large results: S1 is half serial (the corner evaluation of a front is parallel when `ParallelCompute` is set; the per-cell edge loop and the hash sets are serial), S3 is parallel, S4 is mostly serial (vertex append, polygon assembly, tree build) with a parallel traversal in the resolve (always `gParallel`, independent of `ParallelCompute`; degenerate triangles are skipped). The probe reading (run 49678809570): contour phase 1.7 to 1.8 of 4 cores (run 49693376282 gives the wall-time split); see [MESH_OFFSET_SERIAL_STAGES.md](https://github.com/HarmenGrosseDeters/geometry3Sharp/blob/f30fc4b172493fbbe0a9ee4e6cbbd556a96aa0eb/docs/design/MESH_OFFSET_SERIAL_STAGES.md).

**The Hermite point of a crossing edge** (`MeshOffset.hermite`; `a` is the corner with `F > 0`, `b` the one with `F < 0`):

```
side = sign(d)                                       # the side of the surface is the same along the whole edge
field(x) = d - side * u(x)                           # u = unsigned distance to the input (uncapped nearest-triangle query)
t = 0.5;  t0 = 0, t1 = 1;  f0 = field(a), f1 = field(b)
if f0 > 0 and f1 < 0:                                # else t stays 0.5 (the edge midpoint)
  for it = 0 .. 39:
     t = t0 + (t1 - t0) * f0 / (f0 - f1)             # midpoint of [t0, t1] if f0 == f1 or t is not strictly inside
     ft = field(lerp(a, b, t))
     stop if ft == 0 or (t1 - t0) * |b - a| <= 1e-9 * |b - a|        # the bracket BEFORE this step's update
     move t0 (ft > 0) or t1 (else) to t, with its value; Illinois: if the same end moved last time, halve the other end's value
     stop if |ft| <= 1e-12 * |d|
point = lerp(a, b, t)
normal = side * (point - nearest point of the input) / length      # no nearest triangle or zero length: return false, DualContouring takes a finite-difference gradient
```

On a true return `DualContouring` uses the returned point as the Hermite point of the edge.

**Names**: `DualContouring.Generate`, `run_sparse_flood_fill`, `finish_sparse_crossings`, `quadrant_cell`, `solve_qef`, `cell_patches`, `resolve_self_intersections`, `QEFCellMargin`, `QEFEigenTolerance` (pinned to `LegacyQEFEigenTolerance` here), `ParallelCompute`, `Simplify` (pinned false), `AreaFloor`, `ResolveSelfIntersections`, `SetRefinement`, `HiddenGapF` / `HiddenWallF` (not used by `MeshOffset`), `FieldImplicit`, `hermite`.

**Known failure modes**

- #800 (closed): degenerate (zero-area) triangles in 1 of 32 benchmark cases (the chamfer inset); the quad split now rejects a diagonal that gives a triangle with area below `1e-12` times its squared longest edge (`degenerate`). #2211 (closed): a `SelfIntersectionFree = true` result with degenerate triangles until the free choice of the diagonal also took a floor of `1e-12` times the squared box diagonal of the grid (`AreaFloorFor`, `AreaFloor`).
- `DualContouring.store_value` rounds node values to a 24-bit mantissa at their exponent (`(float)f` for normal floats; a deliberate storage rounding).
- #1977 (closed): `SelfIntersectionFree` false in the UTM frame only (4 of 141): the rounding of the way back turned a fold (two triangles within the rounding of each other) into an intersection. Handled by the repeated attempts in M6.
- Open: the multi-patch cell interior stays "checked exactly, repaired heuristically, reported" (`CheckedTriangles`, `SelfIntersectionsLeft`), design note [DC_INTERSECTION_FREE.md](DC_INTERSECTION_FREE.md) section 4; not seen failing in the offset benchmark.

**Decisions and dropped ideas**

- Options A (Wang's criterion plus exact local check) then B (face vertices) of DC_INTERSECTION_FREE.md, owner 2026-11-10; face vertices next to multi-patch cells were tried and dropped (sharpness, no guarantee), so a face between same-size cells gets one only if both cells are single-patch.
- A per-edge cache of the Hermite point: pointless, no edge is evaluated twice (probe, #2724: calls equal distinct edges).
- Octree or adaptive simplification inside `MeshOffset` is not used (`Simplify = false`, uniform output); the adaptive path is `AdaptiveDualContouring` ([DC_ADAPTIVE_SIMPLIFICATION.md](DC_ADAPTIVE_SIMPLIFICATION.md)).

---

## 5. M4 Band certificate

**Contract**

- In: the scaled input mesh and tree, the result mesh, `d`, `tol`, `MaxBandSplitDepth` (default 6).
- Out: `BandDeviation` (proven bound), `UncertifiedTriangles`, optionally the list of failing triangles (for M5).

**Invariants after the phase**

- For every result triangle, `BandDeviation >=` the maximum of `|sd(x) - d|` over the triangle. `sd` is 1-Lipschitz, so on a triangle within radius `r` of a point `c`, `|sd(x) - sd(c)| <= r`; `sd(c)` is enclosed by range-guarded hardware-double certified bounds (MO-1 to MO-4, CTB-1 and CTB-2), falling back to interval arithmetic outside the normal double range, so the bound is valid at any scale.
- A triangle whose bound exceeds `tol` is split into 4 up to `MaxBandSplitDepth` times (the result mesh is not changed). The reported deviation of a failing triangle is tightened lazily and capped (#2630: 0.22 to 0.32 d became 0.15 to 0.22 d).
- The standalone static `CertifyBand` is not scale normalised; inside `Compute()` the bound is computed in the 2^k scaled frame. Error bounds MO-1 to MO-4 and CTB-1, CTB-2 are audited by `tools/ErrorBoundAudit/bounds.py`.

**Algorithm**

```
band_deviation(mesh, tree, result, d, tol, depth):
  for each result triangle (parallel):  dev[t] = triangle_deviation(whole triangle)     # pass 1 stops where the centre alone exceeds tol (the bound can only be inflated by the radius); the lazy tightening of a failing triangle splits it TightenDepth (3) more levels for the reported number
     triangle_deviation(T, depth):  c = centre, r = radius;  bound = | sd_bounds(c) - d | + r
                                    if bound <= tol or depth == 0: return bound
                                    else: max over the 4 children (3 corner and 1 middle sub-triangle), depth - 1
  uncertified = triangles with dev > tol;  BandDeviation = max dev, tightened for the failing ones
```

**Shared lists** (`NearbyTriangles`, `MeshOffsetNearby.cs`, #3201). Neighbouring points need the same few input triangles, so the tree is walked once per block of space (4 mean edges of the result wide) instead of twice per evaluation. The list of a block with centre `c0` and radius `R` holds every triangle whose box can be within `Reach = U + 2 R` of `c0`, with `U` the proven upper bound of the distance at `c0`. A triangle outside the list is farther than `Reach - |p - c0|` from a point `p`, and that is checked to be more than the upper bound at `p`; else the tree is asked.

The numbers are those of the tree bit for bit. For several triangles at exactly the same distance (above an edge or a corner) `DMeshAABBTree3.NearestOrder` names the one the search visits first. The result triangles are taken in groups of 4 x 4 x 4 blocks, so a list is made about once. Measured on 11 real models (4-core cloud machine): 1.2 to 3.5 times faster (107 to 30 s on the largest, 8.0 M triangles), no different bit in any triangle's bound. A list of more than 384 triangles (the distance is large against the input's triangles) is no faster than the tree, and the tree is asked there: on wavy balls and gridded boxes with such inputs the certificate takes 0.9 to 1.2 times as long as with the tree alone.

**Bounds in ten more directions** (`DMeshAABBTreeDirections.cs`, #3147). A long thin triangle that runs diagonally has a nearly empty axis-parallel box, so on a mesh of
many of them a search tests hundreds of boxes and triangles that are far away. The tree then also keeps, for each box and triangle, the smallest and largest value along the six face
diagonals and four space diagonals of a cube, and leaves out what is farther along one of them. Compared with a margin above the rounding of the values and of the squared distances, so
the nearest triangle and the side of a point are those of the search without them, bit for bit. In the walk for the lower bound the margin is 0.1 %: the bound computed for a needle can
lie some 1e-4 below its distance, and leaving the needle out would give another number. That margin is measured, not proven: for extremely thin
needles the certificate can differ slightly (0.014 % of 2.9 million bounds on needles made for it), nearly always tighter, and it stays valid.

On ordinary meshes the comparisons cost more than they save (up to 1.9 times the time per question). `Compute()` therefore counts, at 256 points at the offset distance, the boxes and
triangles that a search visits, and uses the bounds only from 100 visits on and if they halve them. They help only where the triangles run near one of the directions.

Counts: on real data each output triangle costs exactly 5 evaluations at first sight (the top always fails the first level and splits once into 4); one nearest-triangle query per evaluation; the queries are about a third of the phase CPU, the rest is interval arithmetic (#2724 probes). The phase runs at 3.9 of 4 cores (run 49678809570, core counts) [run].

**The bound of one (sub-)triangle** (`triangle_deviation`; the corners are barycentric triples `l0, l1, l2` of `(v0, v1, v2)`, exact dyadic numbers):

```
c = mean of the three corners as rounded points           # interval midpoints if that is not finite
r = max over l_i of bary_radius_upper(c, l_i)             # a proven upper bound of |c - corner|; every point of the sub-triangle is within r of c
[sLo, sHi] = signed_distance_bounds(c):
    uHi = certified upper bound of the distance from c to its nearest triangle (CTB-2)
    uLo = min over the triangles whose box lower bound (MO-1) is <= uLo^2 of a support lower bound w.(c - x)/|w|, x the corners
    if not uLo > 0: [sLo, sHi] = [-uHi, uHi], sign unknown
    else sign = exact crossing parity at c (or the sign a parent's ball witness gives);  [-uHi, -uLo] inside, [uLo, uHi] outside
dev    = max( up(sHi + r - d), up(d - sLo + r) )          # outward-rounded interval sums; NaN counts as infinity
centre = max( up(sHi - d),     up(d - sLo) )              # the same without the radius
stop if dev <= tol or depth == 0 or tighten == 0 or (tighten == -2 and not centre <= tol)     # return dev; fails if dev > tol
else recurse on the 4 children (midpoints (l0+l1)/2 etc., 3 corner and 1 middle), depth - 1, passing the ball (c, uLo, sign) as witness
```

`bary_radius_upper` returns `LengthUpper(c, v)` (CTB-1) at an original corner; else `sqrt(|c - q|^2) * (1 + 1e-15) + 5e-16 * e`, `q` the rounded point and `e` the sum of the absolute values of its nine products, where `1e-140 < e < 1e140` and `|c - q|^2 < 1e290`; else the interval box of the exact point.

**The first pass** runs every result triangle with `depth = MaxBandSplitDepth` and `tighten = -2`. A triangle fails (is "uncertified") if it does not reach `dev <= tol` everywhere. If none fails, `BandDeviation` is the largest `dev`.

Once a part of the triangle has stopped as failing with the bound `b`, a part with `tol < dev <= b` is not split any more (#3147): the triangle fails in any case, and its number is the largest of its parts, which is at least `b`. All numbers and the list of failing triangles are the same as with the full split (`FailingTriangles_StopEarly_WithTheSameNumbers`).

**Extra certification depth** (opt-in `ExtraCertifyDepth`, default 0; `extra = min(ExtraCertifyDepth, 12 - MaxBandSplitDepth)`, none if `MaxBandSplitDepth >= 12`): only if at most `64 + tris/50` triangles fail. Serially, in the order of `dev` descending (ties by index), a failing triangle is run again, its depth-0 leaves with `centre <= tol` are collected (any other failing leaf, or more than 8192, drops the triangle) and each is split `extra` more levels. All leaves within `tol` certifies the triangle; for a triangle that was not dropped and whose leaves were all done within the budget, the smaller (tighter) upper bound is kept. One `band_deviation` call spends at most 524,288 evaluations here; cancel stops it.

**The lazy tightening** of the reported number (only the failing triangles):

```
order = failing triangles by dev descending (ties: index);  cap = 64 + tris / 50
if count > cap and dev[order[cap]] >= dev[order[0]]: cap = 0          # the cap cannot lower the maximum
for batches of order (size max(8, 4 * processors), 1 if serial):
   stop if dev[next] <= tight;  at cap: unprocessed = dev[next], stop
   t = triangle_deviation(tighten = -1)        # where centre > tol: up to 3 more levels (TightenDepth), never beyond MaxBandSplitDepth; min(own dev, children's max)
   tight = max(tight, min(t, dev))
BandDeviation = max(largest dev of the passing triangles, tight, unprocessed);  if it is <= tol: a few ulps above tol
```

**Names**: `CertifyBand` (public static), `band_deviation`, `triangle_deviation`, `BandQueryState`, `BandTolerance`, `MaxBandSplitDepth`, `BandCertified`, `BandDeviation`, `UncertifiedTriangles`.

**Known failure modes**

- #2623 (open): 89 of 443 Successes (20 %; 514 non-empty cases, 15 % of all 600 cases) of the first 100 models were uncertified, mostly Inward; 98 of 505 Successes in the next run (run 49585998543, #2624 comment 7744266175). The sampled worst points show no single feature class (#2623 comment 7633142268); on the 12 leftover cases 9 faces, 3 edges, 0 vertices (comment 7796033225). Sampled true errors are up to 0.165 d and the bound is tight within about a third (#2623), so the results are right to within a cell, not wrong; the certificate says "not within half a cell".
- #2191 (open): an acute convex edge loses its tip in a closing (offset then inset); the certificate is one-sided and does not see it.

**Decisions and dropped ideas**

- Tolerance stays half a cell, `BandDeviation` reports the honest bound (owner 2026-12-12). Tolerance changes are owner only.
- Skip the top evaluation of every triangle: bit-identical but 5 to 36 % slower (the children lose the sign witness of the top, `SignWitness`: a centre, a lower bound of the distance there and the sign of `sd`, passed from a parent to its children so that a child near that centre needs no inside test). Stopped, cause understood.

---

## 6. M5 Recovery (opt-in)

**Contract**

- In: a `Success` result with `UncertifiedTriangles > 0`, the contouring state of the last grid (cells, node values, origin, `h`).
- Out: possibly a replaced `Result` with a lower `BandDeviation`; `RefineRounds`, `RefinedCells`, `RefineFlaggedCells`, `RefineRejectReason`, `FinerCellTried`, `FinerCellUsed`, `FinerCellStatus`.
- All three options are default off. `RefineUncertified` runs inside the attempt before the way back; `AllowCoarserCell` and `FallbackToFinerCell` run after M6 (`Compute()` calls `coarser_cell_retry()` after `compute_attempts()` when the status is `GridTooLarge`, then `finer_cell_fallback()` unless the coarser cell was used).
- `AllowCoarserCell` (PR 3047): after a `GridTooLarge` whose requested cell is finer than `|d|/2`, a new MeshOffset at `RelativeCellSize = 0.5` (`CellSize = 0`), with the same `BandTolerance` (0: half of the coarse cell), limits and `RefineUncertified`; kept only if Success, closed and manifold (`CoarserCellUsed`, `CoarserCellTried`, `CoarserCellStatus`, `PhaseMilliseconds["coarser"]`). Runner check, run 50182508972 (the 11 `GridTooLarge` cases of the 300 models, probe ref 9a67ac4c): 11 of 11 clean Successes, 5 certified, 6 uncertified (#3049).

**Invariants after the phase**

- `RefineUncertified`: a refined result is kept only if it is closed, manifold, free of bowtie vertices, at least as self-intersection free as the previous accepted result, has no new degenerate triangle and a strictly lower bound (or the same with fewer uncertified triangles).
- A rejected round ends the rounds (`if (refined == null) break`, also for round 2 and 3, which keep the previous accepted round). The acceptance checks run in this order: closed and no bowtie vertex, not less self-intersection free than the previous round, no new degenerate triangle, and only then the band bound of the refined mesh is computed and must be strictly lower (or equal with fewer uncertified triangles); `RefineRejectReason` names the failing check. `FallbackToFinerCell` keeps its result only if that is Success and certified (no partial improvement); it needs `UncertifiedTriangles > 0`, so a result that is uncertified only by the way-back rounding term is not retried.
- Without the options the output is the one of M4, bit for bit.

**Algorithm**

```
RefineUncertified (up to 3 rounds, F = 2, 4, 8):
  region = candidate cells of the last grid among the 3x3x3 cells around each vertex of the uncertified triangles, plus the region of earlier rounds (sorted z, y, x: a fixed order); empty: the round is rejected without a result
  fine cells = the F^3 sub-cells of the region that have a sign change; the value at a fine node that is also a coarse node is the coarse value, else `d - (inside ? -u : u)` from a nearest-triangle query (cap `ad + 2h`, cached) with the parity test only where `u > 1.5 * hf` (`hf = h / F`), not the flood fill
  DualContouring.SetRefinement(F, region, fine cells, field);  Generate();  recompute the band;  accept by the rules above
  stitching in Generate (where a refined cell meets an unrefined one; `edge_decision`, `face_decision`):
     coarse edge: the F+1 fine values on it (ends = the coarse nodes); the real fine signs are kept if they change exactly as often as the coarse edge (0 or 1 times),
                  else the signs are imposed (the coarse sign up to the first real change, the other one after) with values `iso -/+ step`, `step = 1e-3 * the largest |value - iso|` (`impose_step`)
     coarse face: the (F+1)^2 fine nodes (border from the edge decisions); the real signs are kept if the fine face is topologically equivalent to the coarse one
                  (every connected component of fine nodes, inside nodes joined along fine edges and outside nodes also across ambiguous diagonals (`label_face`), holds a coarse corner,
                  and two coarse corners share a fine component iff they share a coarse one), else inside nodes are imposed along the border only
     then each fine sign change on such a face belongs to one surface patch of the coarse cell, and the polygons of fine edges on coarse faces connect to that patch's vertex
     (triangles for edges inside a coarse face, `face_crossing_key`), as in octree dual contouring; the result stays closed and manifold
FallbackToFinerCell:
  after M6, if uncertified: run a new MeshOffset on a copy with half the requested cell (`CellSize` or `RelativeCellSize` halved, so it restarts from the requested cell, not from a cell M1 halved) and BandTolerance = the requested `BandTolerance`, else half `UsedCellSize` of the first run (which is half a cell of the first run's final grid, not necessarily of the requested cell if M1 halved it), same limits, `RefineUncertified` and `FallbackToFinerCell` not forwarded
  keep it only if Success, certified, closed, manifold, not worse in self-intersection freedom
```

```
CheckMissingSurface / RefineMissingSurface (MeshOffsetMissing.cs, after RefineUncertified, before the way back):
  cover: every point y of the offset surface has a nearest input point p at |d|, inside a face, inside an edge or at a vertex, and y - p is normal to the input there. So the
         faces shifted by |d|, the arcs along the edges between the normals of their two faces, and the spheres at the vertices (directions with no positive part along an edge)
         hold all of it. They are cut into patches of about half a cell, each inside a ball of radius r around its centre y = p + |d| n
  patch: covered  if the result is within tol - r of y
         empty    if the input is nearer than |d| + step/2 - r' to p + (|d| + step) n, step = 0.02 h, r' = r (1 + step/|d|) (no part of depth step lies behind any of its points; along a tip that is as flat as 0.02 : 1 this leaves out up to a cell of its length), or if y is
                  on the wrong side of the input (tested once the ball is free of it: an offset inside a second part that touches the first), or if the corners of the patch are all
                  nearer than |d| + step/2 (moved out by step) or |d| to the one triangle nearest to its centre: that distance is convex, so it is largest at a corner; an arc of
                  angle t bulges out of the hull of its corners by |d| t^2 / 8, a cap of chord radius q by |d| q^2 / 2 (`hull_near`). Without this rule the strip along the rim
                  of a sheet with nearly parallel sides is split down to h/128: 178 million patches for 116 triangles, now 5 million
         thin     (an `empty` patch by the step rule only, and not near the result): the same tests with step = 0.0001 h decide whether there is a thinner part. A point of
                  one farther than tol from the final result counts as MissingThinPoints; it is nothing to refine for. Farther than tol + h: SurfaceComplete is false. A part
                  narrower than about h/32 can be passed over; once a block has used its work limit for these, a patch that is not decided counts as missing. Below 0.0001 h it is a sheet without volume, or the rounding of the coordinates
         missing  if y itself is a point of the offset surface and farther than tol from the result
         else split; at r <= h/128 (h/1024 where y is within tol) it stays open. A patch of r <= h/16 not farther than one known to be missing is left open too
  work limit: a block that has used 1024 patches for each of its first ones (about one is usual) splits only down to r <= h/16 from there on; cancelling is read every 1024 patches
              the whole search: its blocks run in up to 64 turns; once 32 million patches, and one for each first one, are used, the blocks of the turns that follow split only down to h/16 too
              (#3147: 700 million patches and 16 minutes on a mesh of needles, most of them on long rims just at the tolerance). Counted between the turns, so the same for every number of threads
  needle (its normal moves a point at |d| by more than h/2048): no face patches, its edges sweep the full circle, r grows by its height
  MissingBound = max(tol, distance of the missing and open centres + r)      (sd and the distance to the result are 1-Lipschitz)
  for F = 2, 4, 8 (from the factor of RefineUncertified on) while MissingBound > tol:
    region = the coarse cells of the missing and open patches, of earlier kept rounds and of the last round's uncertified triangles; grown through every coarse face that the fine
             surface crosses unseen (corners of one sign with a fine sign change, or a face edge with two), so that the coarse side of a transition holds the same surface
    fine cells by Lipschitz pruning of each region cell (|sd(centre)| against |d|); more than 8 MaxStoredNodes evaluations or MaxStoredNodes / 4 such cells: stop, the result so far stays
    contour only the cells within 6 rings of the region, and take from it the triangles with a corner within 3 rings; the others stay those of the contour without finer cells. A vertex depends
      on its cell and the cells next to it, so this is the contour of the whole grid, up to the choice of moved vertices where triangles intersected. The band is certified for the new triangles, the uncertified ones that stay are tested
      again, and only patches within max(h, 1.5 tol) + tol + 4 cells (`covered_reach`: 6 rings) are covered again: a patch is up to a cell wide. The part is open, so its orientation is that of the first contour, not that of its volume. Not possible (the first contour
      or the part intersects itself, the seam does not close, or the part is over half of the cells): the whole grid
    collapse_flat: a triangle below twice the degenerate area of NotCleanReason loses an edge (the shortest that can go), if fewer flat triangles are left around it and nothing crosses
      (one or two in a million of the finest triangles, and small groups at the edge of a tip; before, one of them rejected the round)
    contour, accept if as clean as before, band bound <= max(tolerance, bound before), and MissingBound lower (or about the same with fewer patches left)
    band bound larger: the round again with the cells of the triangles that were not certified, and the 26 around each, among the region (`RejectedCells`; at most 3 times, while cells are new)
      the same number of them with the same deviation as the time before: the border only moved along an edge or a thin part that looks the same everywhere (a prismatic solid), and would at every
      repeat. Then once all cells along that way, up to the end of the grid; if that changes nothing either, no more repeats
  still MissingBound > tol after F = 8 (the edge of a wedge of slope s misses a strip of about h / (8 s)): refine_tips (MeshOffsetTips.cs), F = 16, 32, 64
    the contour with the cells h/8 is the coarse one now, its cells of h/8 the grid, and a round as above runs on them at F/8, only as a part (never on the whole grid)
    region of a round = the h/8 cells of all patches that this coarse contour or the kept result still misses, and 2 around each. Patches farther than `covered_reach`
      (a cell of the first grid + tol + 4 cells of h/8, taken as 3 first cells) are not tested again, so none may be left out
    seam: every h/8 cell within 6 of the region has to lie in the region of the round F = 8. At the border of that one the contour differs from one with fine cells on both sides, and the seam
      would stay open. Where it does not, the round F = 8 is contoured once more with a wider region (12). That also gives the coarse contour where F = 8 was not kept (a gap along the grid's axes).
      A band bound that got larger repeats that round as above
    fine cells of a round: at most four times the cells of the whole contour, or MaxStoredNodes / 20 (500,000) if that is more. Tips are strips (at most about 680,000 cells on mine terrain, 2.9 times those of the contour); more is a sheet,
      which took over a minute and millions of triangles to complete. It stays missing and reported ("node limit")
    more than 100,000 such cells (a wide flat gap): 512 of them tell before anything is contoured whether these cells see a quarter of the gap (else the next factor) and whether the fine cells
      would exceed the limit (else stop); two plates with a gap of 0.05 h between their offsets are given up after 5 s instead of 66 s
    the repeat of a rejected round can keep a coarser round that was dropped before, and then need one factor more in the end (review of PR 3491: 1 of 120 solids, 103,018 triangles instead of 22,798)
  - a round repeated at the same factor starts from the round before (`ReuseRounds`, `LocalBase.Previous`): its cells are all among the new ones, so only the rings around
      the added cells are contoured, joined to its mesh and certified, with its finer cells that reach into them. Where the parts do not fit (a quad at the seam split along its
      other diagonal, where triangles were moved apart), once more with the cells there, then from the beginning. The triangles are those of the round from the beginning
  - `MaxMissingRefineCells` limits the work: the finer cells of each round (of a repeated one: the added ones) and a sixteenth of the result's triangles, summed over the rounds.
      It is asked while the cells of a round are counted, before its contour. Over it: "work limit", and the result of the rounds before stays, as with "node limit".
      A round after a kept one of twice the cell size is not searched where 3 times the finer cells of that one are over the limit, and a sample of every 16th of its cells says so
      too (a surface has 4 times the cells at half the size, a thread thinner than a cell only 2 times). It is a forecast: the search of a round that is then thrown away took 14 to
      22 % of the time on three slow real models
  an attempt of M6 that is not free with the finer cells also checks its contour without them (`unrepaired`). After two such attempts (or all) the first grid whose contour
    without finer cells is free is the result, bit for bit that with the option off (`RefineRejectReason` "self-intersecting"); else the first attempt
  CancelF during the repair or a later attempt: the last round that was kept, or a contour without finer cells that is free (`Success`, "cancelled"); `Cancelled` if there is no
    result free of crossings yet
```

**Names**: `refine_uncertified`, `RefineUncertified`, `RefineRounds`, `RefineRejectReason`, `finer_cell_fallback`, `FallbackToFinerCell`, `FinerCellTried`, `FinerCellUsed`, `FinerCellStatus`, `AllowCoarserCell`, `CoarserCellUsed`, `CoarserCellTried`, `CoarserCellStatus`, `coarser_cell_retry`, `Snapshot` (the results of one attempt; `compute_attempts` restores the first attempt's snapshot when no later attempt is free of self-intersection; `finer_cell_fallback` copies the state into it on acceptance; carries the grid fields since PR 2995).

**Known failure modes (measured, #2623)**

- `RefineUncertified` (PR 2992) lifts the certified share of the Successes from 81.7 % to 98.0 % (1493 of 1523, run 49915379011 plus the reruns, #2623 comment 7794186983); 12 of the 30 misses (40 %) are within 1 % above the tolerance. Pre-registered H2 (90 % on the cases it was meant for) was not met (246 of 279, 88.2 %; PR 2992).
- With the fallback as well (a different run, 49990476395, 1537 Successes, plain 78.8 %, only 166 shared Successes with the run above): 98.4 % on the 300 (tuning set, 24 uncertified Successes left, 23 with fallback rows) and 99.2 % on 100 held-out models (PR 2995); 22 of the 23 miss rows are the finer grid over `MaxStoredNodes`. Pre-registered H7 (99 %) was not met on the 300. The cleanliness checks were skipped above 3M (refine) or 1M (fallback probe) triangles (11 fallback rows on the 300, 3 held-out, 5 of 5 at 25M); the fallback took up to 447 s, 117 cases over 20 s (#2623 comment 7803093139).
- Split depth is not the floor (probe 49939148776). The "local floor" mechanism, why 10 of 14 near-tolerance cases are not moved by any refinement variant (ring 3, five rounds), is not understood; see section 11.

**Decisions and dropped ideas**

- Owner decision 2026-12-16 (16:47 Berlin, #2623 comment 7778550387): local refinement for #2623 (option 2); the global fallback is a brute-force complement, not a replacement.
- Raising the tolerance (a "loosened threshold") is not done; owner only.

---

## 7. M6 The way back and repeated attempts

**Contract**

- In: the last accepted result on the scaled, translated copy.
- Out: the `Result` in the input frame (`(result + refPt) / s`: refPt is in the scaled frame, added first, then the unscaling), `SelfIntersectionFree` decided again on the returned coordinates, `BandDeviation` including the rounding of the way back.

**Invariants after the phase**

- Scaling by `s^-1` is exact. The translation by `refPt` rounds once per coordinate.
- If the way back turned an intersection-free contour self-intersecting (the rounding of the position, half an ulp per coordinate, can turn a fold of two triangles into an intersection), the contouring is repeated with the next grid shift, up to 4 attempts (`GridShifts`); the first free result is returned, else the first attempt's result with `SelfIntersectionFree` false (`Attempts`).
- Near the origin (not recentred) there is no translation; the repeat still happens when `MeshRobustRepair.HasDegenerateTriangles(result)` is true (#2211). The way-back rounding term `sqrt(3) * ulp(m)` is added to the deviation; it can leave `BandCertified` false with `UncertifiedTriangles == 0`. `compute_attempts` ignores `Cancelled` on attempts 1 to 3.

**Algorithm**

```
compute_once():   # the last part of one attempt, after M5 (and the refine of M5a)
  if recentred:  m = max(|refPt|) + 2 * (s * extent) + |d|;   dev += sqrt(3) * ulp(m)      # the way-back term
                 result = result + refPt                                                    # one rounding per coordinate
  result = s^-1 * result                                                                    # exact
  if recentred and SelfIntersectionFree:  SelfIntersectionFree = not HasSelfIntersections(result);  wayBackBroke = not SelfIntersectionFree
  if SelfIntersectionFree and HasDegenerateTriangles(result):  SelfIntersectionFree = false;  wayBackBroke = true
  BandDeviation = dev * s^-1;   MissingBound = (cover bound + way-back term) * s^-1;   BandCertified = dev <= tol and cover bound + way-back term <= tol and SelfIntersectionFree
  status = Success iff NonManifoldTriangles == 0, finite, closed and no bowtie vertex, else Failed;  return status == Success

compute_attempts():   # the loop around compute_once (M0 to M6) with GridShifts[attempt]
  for attempt = 0 ..:  wayBackBroke = false;  ok = compute_once();  Attempts = attempt + 1
     attempt 0:  if not (ok and wayBackBroke): return ok;  else keep a Snapshot of this first result
     later attempt:  if ok and SelfIntersectionFree: return true
     if attempt + 1 >= min(MaxAttempts (4), GridShifts.Length):  restore the first Snapshot;  return true
```

**Names**: `compute_attempts`, `Attempts`, `MaxAttempts`, `GridShifts`, `Snapshot`, `RecentreExtents`, `ForceRetryForTests`.

**Known failure modes**: #1977 (closed, above). Far from the origin a result without degenerate triangles is likely, not guaranteed.

**Decisions and dropped ideas**: attempts instead of a global exact translation, because the offset surface itself is not exact (one rounding is the cheapest honest model).

---

## 8. Related and shelved

- **TerrainDualContouring** (`mesh_ops/TerrainDualContouring.cs`) is a separate class, not a user of the 3D `DualContouring` of this document: dual contouring of height fields from points or a mesh, with fold smoothing (`SmoothedLeaves`, PR 2984) and the report of the area it does not cover (`GapCells`, `GapArea`, `Gaps`, PR 2987), issues #2974 (closed) and #2973 (open: a TIN with an error bound against scattered points; the grid paths snap laser-scan points to cell centres, twice the error of dual contouring, per the issue). Not covered further here.
- **Stage A2, topology certificate** (shelved 2026-11-13): proves that the level set inside every cell is one disc; the enclosure proof [MESH_OFFSET_ENCLOSURE.md](MESH_OFFSET_ENCLOSURE.md) is reviewed, the probe stayed below the stop rule (best case 94 %, the rotated box inset 0.8 %, sphere inset 34 %); see [MESH_OFFSET.md](https://github.com/HarmenGrosseDeters/geometry3Sharp/blob/f30fc4b172493fbbe0a9ee4e6cbbd556a96aa0eb/docs/design/MESH_OFFSET.md) section 11.
- **Option C, exact Minkowski sum**: decided as a test oracle only, no public API ([MESH_OFFSET.md](https://github.com/HarmenGrosseDeters/geometry3Sharp/blob/f30fc4b172493fbbe0a9ee4e6cbbd556a96aa0eb/docs/design/MESH_OFFSET.md) section 9); the offset tests compare against analytic volumes (cube, sphere) and the exact distance oracle of the certificate; no Minkowski oracle test was found by grep (not exhaustive).
- **Mitered offsets** (Cao et al. 2024) are a separate operation, `MeshMiteredOffset` ([MITERED_OFFSET_STRATEGY.md](https://github.com/HarmenGrosseDeters/geometry3Sharp/blob/f30fc4b172493fbbe0a9ee4e6cbbd556a96aa0eb/docs/design/MITERED_OFFSET_STRATEGY.md)), not a mode of this one.
- **Owner decisions of the way here:** #2637 (2026-12-12, the suggested-cell retry may ignore `MaxRefinementNodes` for one grid), #2879 (2026-12-15, option C, `MaxStoredNodesForRetry`), option B of [MESH_OFFSET_SERIAL_STAGES.md](https://github.com/HarmenGrosseDeters/geometry3Sharp/blob/f30fc4b172493fbbe0a9ee4e6cbbd556a96aa0eb/docs/design/MESH_OFFSET_SERIAL_STAGES.md) (2026-12-16, parallelise the serial stages of the contouring, one lever per PR), and the drop of the refinement of clamped face vertices (DC_INTERSECTION_FREE.md, 2026-11-10).
- **Dropped in review of the narrow band** (PR 2679, not owner decisions): the 8^3 blocks and the geometric per-level cap ([MESH_OFFSET_NARROW_BAND.md](MESH_OFFSET_NARROW_BAND.md) section 8).
- **Further certificate classes** in the code, not part of M4: `ContouringTopologyCertificate` (design: `CONTOURING_TOPOLOGY.md`, #749 and #779; #2665 tracks its unclean results) and `ContouringSmoothCertificate`. Vertex projection (P3 probes 1 to 3, [MESH_OFFSET_CREASE_BAND.md](https://github.com/HarmenGrosseDeters/geometry3Sharp/blob/f30fc4b172493fbbe0a9ee4e6cbbd556a96aa0eb/docs/design/MESH_OFFSET_CREASE_BAND.md), the P3 probe comments of #2623) was tested and parked.
- The halved-versus-original tolerance discovery of step 1 is in run 49813639220.
- **Acute edges** (#2191, [MESH_OFFSET_ACUTE_EDGES.md](https://github.com/HarmenGrosseDeters/geometry3Sharp/blob/f30fc4b172493fbbe0a9ee4e6cbbd556a96aa0eb/docs/design/MESH_OFFSET_ACUTE_EDGES.md)): design only, no owner decision; the grid loses an acute tip by about `h / (2 tan theta)`.

---

## 9. Where exactness ends

[code] Exact: the winding and overlap test of M0 (integer winding through `ExactMeshBoolean`), the parity sign of a node (`IsInside`, exact ray crossings), the envelope tests of M3 (`Orient3d`, `Orient2d`), the self-intersection test of the resolve (`ExactTriangleIntersection`, degenerate triangles skipped) and the final `HasSelfIntersections` after the way back, and the power-of-two scaling. A proof with margins, not an exact computation: the tests of `Empty` from node distances (`NodesExcludeAPart`, `NothingKept`: a Lipschitz argument over doubles with the stated margins).

Not exact: the field values (double nearest-triangle distances, node values stored with a 24-bit mantissa), the Hermite points and normals (regula falsi, 40 steps), the QEF vertex positions, the translation back (one rounding per coordinate). The certificate is a proven bound over the result mesh in doubles with audited error terms (MO-1 to MO-4, CTB-1, CTB-2), not a statement about the true offset surface beyond "every result point is within `BandDeviation` of distance `d`". The one-sided limit of section 0.2 stays: a lost thin part or an acute tip is not seen.

## 10. Tests and oracles

[code] The tests of the area are in `tests/geometry3Sharp.Tests`: `MeshOffset*Tests` and `DualContouring*Tests` (grid, sparse, refinement, fallback, certificate, scale and `Similarity.All()` invariance, serial equals parallel, reuse). The oracles are analytic volumes (cube, sphere), the exact distance oracle of the certificate, the bit-identity of the sparse and the dense path with `ForceSparseForTests`, and `MeshRobustRepair.NotCleanReason` for the result. Real data: `benchmarks/MeshOffsetThingi` with the workflow `mesh-offset-thingi.yml` (it logs the checked-out commit in `lib_sha.txt`; a canary case in every comparison is a rule of the project, not built into the workflow).

Maintenance. A change to any phase updates its section in the same PR (contract, invariants, names, failure modes with the issue) and moves a measured number only with a run id; claims without a code check are not added. The section 11 list is revisited when one of its items is decided.

## 11. Open problems seen again with this document (2026-12-17)

Hypotheses, not results, each with the check that decides it.

1. **Are the remaining uncertified cases held by a vertex placement rule?** Facts: near-tolerance triangles are not all moved by ring 3 or five rounds of local refinement (ring 3 certified 4 of 14 cheap misses, 10 of 14 stayed unchanged, #2623 comment 7796701457; a rejected round also ends the rounds, which explains part of that), the sampled worst points sit on faces, edges and no vertices (comment 7796033225), and a global half cell with the same absolute tolerance certified every case of the 12 and 75 case probe sets (not every case of the 300 models: 230349 stayed at 0.165 d at 25M nodes, comment 7812601745).

   Check 1 (probe branch `claude/p3-rules-probe`, run 50149549941, #2623 comments 7820579583 and 7820616389): QEF margin 0.001 and no area floor change the deviation by at most 0.0043 d, but the area floor variant was bit-identical in all 26 rows (untested), the resolve skip certified two near-tolerance cases and lowered the uncertified count in others.

   Status: not supported, not killed; the next checks are how far the resolve moves vertices (check 2) and an excess-relative kill rule. `Diagnostics.VerticesNotStrictlyInCell` is not a usable counter: it tests strictly inside the whole cell, not the margin, so it is 0.
2. **The thin plate (#2724) needs fewer triangles, not a different refinement.** The retry at the suggested cell is already pruned to the narrow band by M2 (4.25M stored nodes gave 4.23M triangles); the surviving midplane covers the whole plate, so an isotropic local refinement near the lost part still covers all of it. Only anisotropic cells or simplification of a flat result would reduce the size; neither is in `MeshOffset` (`AdaptiveDualContouring` simplifies flat regions but is not wired in). Not designed.
3. **Option B (serial stages) gets a clearer target.** Section 4 shows the contour phase is half serial (S1 and S4 by structure). The note [MESH_OFFSET_SERIAL_STAGES.md](https://github.com/HarmenGrosseDeters/geometry3Sharp/blob/f30fc4b172493fbbe0a9ee4e6cbbd556a96aa0eb/docs/design/MESH_OFFSET_SERIAL_STAGES.md) stands; the gain is at most about 15 s of 70 to 100 s per case on the large results (size of output; #2724 comment 7757062486 estimates a realistic 8 to 10 s), so step 1 (measurement) is still the right first step, and item 2 would be worth more only if a design for fewer triangles existed.
4. **The certificate and the contouring use different geometry.** M4 certifies triangles, M3 places vertices by QEF at the Hermite points on grid edges. A vertex-only post step was tested and parked in the vertex-projection probes (P3, #2623 comments 7759389580 to 7773088834); the share of uncertified triangles whose vertices are within tolerance is not known to be near 100 %, and comments 7762422135 and 7762437245 show vertices outside it. A new lever needs a new pre-registration against those results.
5. **No owner decision is touched by this note.** The tolerance, the defaults and the node limits stay as decided.

Open for the document itself: the cost medians of section 0 are from a 2-vCPU VM (the contour probe of section 4 from 4-core runners); the section 6 shares are copied from issue comments, not recomputed here.
