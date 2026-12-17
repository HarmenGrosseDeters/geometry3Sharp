# MeshOffset and dual contouring of geometry3Sharp: algorithm

Audience: a geometry programmer who does not know the code. This text explains the phases M0 to M6 of `MeshOffset` (offset and inset of a closed mesh by a Euclidean distance) and the dual contouring stages S1 to S5 it runs inside M3. It names what each phase takes and gives, the rules that matter, and what is known to go wrong. It does not replace the code or the older design notes, which it links. Phases are named as in the keys of `PhaseMilliseconds` where one exists (`inputcheck`, `setup`, `sparse`, `distance`, `signs`, `cells`, `contour`, `band`). Claims taken from a design note or an issue that could not be re-checked in the code say so in the text; the code claims were checked against master on 2026-12-17. "Run" means a measurement quoted in an issue; the numbers are from the Thingi10K workflow `mesh-offset-thingi.yml` (300 models, 0.5, 2 and 5 % of the bounding box diagonal, Outward and Inward) unless said otherwise.

Conventions. `d` is the signed `Distance` (positive: offset, negative: inset). `sd(x)` is the signed distance to the input, positive outside. `u(x) = |sd(x)|`. The field is `F = d - sd`; the result is the surface `F = 0`, and F > 0 is the inside of the offset solid. `h` is the cell, `RelativeCellSize * |d|` (default 1/4) or `CellSize`. `tol` is the band tolerance, `BandTolerance` or half a cell. "Certified" always means `BandDeviation <= BandTolerance`.

---

## 0. Overview

### 0.1 Pipeline and the data handed on

```
 closed mesh (doubles), Distance d, RelativeCellSize / CellSize, BandTolerance, limits (MaxGridNodes, MaxStoredNodes ...), opt-in options
   |
 M0 input and frame       scaled copy (extent in [1,2), power of two), refPt, tree      fail: InvalidInput, NotClosed, InsideOut, InvalidParameters
   |
 M1 grid and field        nodes, F = d - sd, candidate cells (dense array or sparse band)  fail: GridTooLarge, Empty, NotResolved
   |
 M2 narrow band           only where the dense grid does not fit: Lipschitz pruning to the cells that can hold the surface
   |
 M3 contouring            DualContouring: S1 crossings, S2 Hermite data, S3 vertices, S4 polygons and resolve, S5 mesh   => Result (closed, manifold)
   |
 M4 band certificate      BandDeviation, UncertifiedTriangles, BandCertified (a proven bound on |sd - d| over the triangles)
   |
 M5 recovery (opt-in)     RefineUncertified (local finer cells), FallbackToFinerCell (the whole grid at half the cell)
   |
 M6 way back              translate and unscale (exact), repeat with another grid shift if the way back broke self-intersection freedom
   v
 Result (DMesh3), ResultStatus, SelfIntersectionFree, BandCertified, BandDeviation, UncertifiedTriangles, UsedCellSize, timings
```

### 0.2 The central idea

- **Contour a distance field, certify the band.** The offset surface is the level set `d = sd`. The field is evaluated at grid nodes from exact nearest-triangle queries, the surface is extracted by dual contouring, and the result is then checked against the exact field, not against the grid.
- **One side is proven, the other measured.** The band certificate proves that every point of the result is within `BandDeviation` of the true offset distance. It does not prove that every point of the true offset surface is near the result (a lost thin part or acute tip is invisible to it), nor the topology. A stage that would prove the topology (A2) was probed and shelved (section 8).
- **Scale free and position free.** The input is processed as a copy scaled by a power of two and, far from the origin, translated, so that a scaled or moved input gives the scaled or moved result bit for bit (`Similarity.All()` tests).
- **Failure is a status, not a guess.** A grid that is too large, a part that may be lost between nodes, or an invalid input gives a status and `Result = null`; `Success` always carries a closed manifold mesh whose quality is reported by flags.

### 0.3 The output specification

| Quantity | Definition |
|---|---|
| Offset solid | `{x : sd(x) <= d}`: for `d > 0` the input plus a shell of thickness `d`, for `d < 0` the points of the input deeper than `|d|`. The result approximates its boundary. |
| `ResultStatus` | `Success`, `Empty` (nothing left, proven from the node distances), `GridTooLarge`, `NotResolved` (a thin part may be left, the retries did not decide), `InvalidInput`, `NotClosed`, `InsideOut`, `InvalidParameters`, `Cancelled`, `Failed`. |
| Closed and manifold | Every `Success` result is closed and 2-manifold (checked, else `Failed`). |
| `SelfIntersectionFree` | Decided exactly by the contouring stage; false if its repair could not remove every intersection or a degenerate triangle is left. True promises a clean solid as far as `MeshRobustRepair.NotCleanReason` checks. |
| `BandDeviation` | A proven upper bound of `|sd(x) - d|` over every point of every result triangle (one-sided: result near surface). |
| `BandCertified` | `BandDeviation <= tol`. By default `tol` is half a cell, an owner decision (#2623). |
| `UncertifiedTriangles` | The triangles whose own bound exceeds `tol` after the allowed splitting. |

Not promised: triangle quality beyond the degenerate check; features narrower than about a cell (they can be lost or merged); exactness of any value (the band is a bound, not an equality). A far result is the near-origin result translated: the translation back rounds each coordinate once and `BandDeviation` includes it.

Cost shape, one sentence (run, #2724 and #2623): on large results (4 to 5M triangles at 0.5 % of the diagonal) the sparse build is 15 to 20 % of the time, the contouring about 40 %, the band certificate 35 to 40 %; the median case takes 2.4 s.

---

## 1. M0 Input and frame

**Contract**

- In: `Mesh` (`DMesh3`), `Distance` (finite, non-zero, magnitude at most 2^900), cell options, `BandTolerance`, limits.
- Out: a scaled and possibly translated copy `mesh`, the factors `s = 2^k`, `refPt`, the AABB tree of the copy, `h`, `tol`; or a failure status and `Result = null`. The given mesh is never modified.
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
  validate d, RelativeCellSize in (0, 1/2] or CellSize <= |d|/2, BandTolerance finite, MaxBandSplitDepth >= 0   # else InvalidParameters
  drop isolated vertices; require finite coordinates; require mesh closed (NotClosed)
  extent = max(box.MaxDim, |d|);  k = -exponent(extent);  s = 2^k
  copy = s * mesh;  d = s * d;  h = (CellSize > 0) ? s * CellSize : RelativeCellSize * |d|
  refPt = per coordinate, if |centre| > 16 * extent: round(centre / q) * q, q = 2^exponent(h)       # else 0
  copy -= refPt
  if volume(copy) < 0:        fail InsideOut
  if OverlapsItself(copy):    fail InvalidInput                  # winding outside {0,1}: the parity sign would invent a cavity
  tree = DMeshAABBTree3(copy)
```

Key details. The sign of `sd` comes from the ray-crossing parity of `DMeshAABBTree3.IsInside`, which is the solid only where the winding number is 0 or 1, hence the overlap check. The check is exact (integer winding). Inputs with self-intersections that are only contacts are accepted; others must be repaired first (`MeshRobustRepair`, `ExactMeshBoolean.Resolve`) or wrapped (`MeshAlphaWrap`).

**Names**: `MeshOffset.Compute`, `compute_attempts`, `compute_once`, `OverlapsItself`, `RecentreExtents`, `Pow2`, `Exponent`, `MeshOffset.Status`.

**Known failure modes**

- #1832 (closed): Success with BandCertified true on a self-overlapping closed input, result with a cavity. Fixed by the overlap check, status `InvalidInput`.
- #1802 (closed): at UTM coordinates, needle triangles on creases from the rounding of the position. Fixed by the recentring (`refPt`).
- #1786 (open): stabilisation phase, dogfood scenarios and fuzzer for this and other operations.

**Decisions and dropped ideas**

- Refuse instead of repairing: an open or inside-out mesh has no well defined solid, so `NotClosed` and `InsideOut` are statuses (owner decision 2026-11-13, [MESH_OFFSET.md](MESH_OFFSET.md) section 9).
- Option B of that note (a thin API over `MeshAlphaWrap`) stays the documented route for broken inputs, not part of `MeshOffset`.

---

## 2. M1 Grid and field

**Contract**

- In: the scaled copy, its tree, `d`, `h`, the grid shift of the attempt, the limits.
- Out: a list of candidate cells (a cell is the lowest corner `(i, j, l)`, the grid origin and `h` fix its position), a node value function `F(node)`, and the largest distance `maxU` among nodes that may be inside the input.
- The grid covers the box of the input, plus `max(d, 0) + 2h`, shifted by an odd fraction of a cell (`GridShifts`; attempt 0 uses `GridShift`).

**Invariants after the phase**

- `F` at a node is `d - sd(node)` computed by the same code on the dense and the sparse path, so both give the same candidate cells and values (tested bit for bit).
- A cell is a candidate iff the signs of F at its 8 corners are not all equal. Nodes farther than the capped distance `|d| + 2h` hold the cap; only their sign matters.
- A node within `1.5 h` of the input needs no inside test: `|d| > 2h` makes `F` positive (for `d > 0`) or its sign that of `d` for either side of the input.

**Algorithm (dense path)**

```
field(grid):
  for each node n (parallel over z slices):
     u[n] = min(sqrt(distance^2 to nearest triangle, capped at cap), cap),  cap = |d| + 2h
  signs:  for each node with u > 1.5 h not yet decided:
            side = IsInside(node) ? -1 : +1            # one exact parity test per connected set of far nodes
            flood fill the side over grid neighbours that are also farther than 1.5 h
  F[n] = d - (side[n] < 0 ? -u[n] : u[n])
  maxU = max u[n] over nodes with side <= 0           # nodes that are not known to be outside
  cells = { c : corners of c have both F > 0 and F <= 0 }
```

When no cell is a candidate: for `d >= 0` or when `NodesExcludeAPart` (`maxU < |d| - 0.8661 h`, because `u` is 1-Lipschitz and a part that survives an inset of `|d|` contains a ball of radius `|d|`, so some node lies within `sqrt(3)/2 h` of its centre) the status is `Empty`, proven. Otherwise a part thinner than the grid may be left between nodes (#1597) and `decide` chooses the next grid:

```
decide():   # a grid found nothing and cannot be excluded as empty
  if refinements < MaxCellRefinements (default 2) and the halved grid fits:  h /= 2     # dense if it fits, else sparse within MaxStoredNodes, MaxRefinementNodes
  elif RetryAtSuggestedCell (default true) and not yet retried:                h /= 4     # one grid at the suggested cell, bounded by MaxGridNodes / MaxStoredNodesForRetry
  else:                                                                        fail NotResolved, SuggestedCellSize = h / 4
```

Only the all-empty case is refined: a thin part lost next to a thick one found stays `Success` with the thin part missing (one-sided limit, section 0.2).

**Names**: `GridFits`, `decide`, `laterTooLarge`, `NodesExcludeAPart`, `GridShifts`, `MaxGridNodes` (default 64M, also 2^28 hard), `MaxCellRefinements`, `MaxRefinementNodes`, `RetryAtSuggestedCell`, `SuggestedCellSize`, `RefinementLimited`.

**Known failure modes**

- #1597 (closed): an inset leaving a part thinner than half a cell returned `Empty`. Fixed by the halvings and the retry.
- #2625 (closed): Inward `NotResolved` on 6 cases; 12 more at the dense limit until the halvings ran on the sparse grid (PR 2720).
- #2624 (closed): `GridTooLarge` at 0.5 % of the diagonal, 65 of 600 cases; the sparse grid brought it to 4 (and 11 of 1800 on the 300 models).

**Decisions and dropped ideas**

- Dense path kept next to the sparse one (owner 2026-12-12): retire it only after a runner re-run shows the sparse path bit-identical and not slower; in the 300-model run it was identical on the 443 common Successes and equal in median time.
- `AllowCoarserCell` (a coarser `d/2` fallback for `GridTooLarge`) was decided as an opt-in, default off (owner 2026-12-12); it does not exist in the code (checked 2026-12-17): the only fallback to a different cell is `FallbackToFinerCell` (finer, opt-in).

---

## 3. M2 Narrow band (sparse grid)

**Contract**

- In: the tree, `d`, `h`, the grid, `cap`, the stored node limit (`MaxStoredNodes`, default 10M; `MaxStoredNodesForRetry` for the retry at the suggested cell).
- Out: the same candidate cells and node value function as M1, only for nodes of cells that can hold the surface; `Stored` nodes; `TooLarge`, `Cancelled`.
- Used where the dense grid would exceed `MaxGridNodes` (or 2^28) or an axis is long, and for refinements that do not fit densely.

**Invariants after the phase**

- The kept cells are a superset of the candidate cells (cells with a sign change): `F` is 1-Lipschitz, so a cube of half diagonal `R` around `c` can hold a zero of `F` only if `|u(c) - |d|| <= R` (+ rounding slack `2e`, `e` the error bound of one distance evaluation), and a sign change proves a zero.
- Node values are those of the dense path, node by node. The candidate cells come in the dense order (z, then y, then x).
- The stored nodes are about 3.8 times the kept finest cells; the finest level may keep at most `MaxStoredNodes` of them (a memory guard only: no level may keep more cells than `MaxStoredNodes`, so a case that cannot fit fails early; a tighter per-level rule refused cases that fit).

**Algorithm**

```
build_sparse_band(tree, d, h, origin, n, cap, limit):
  level 0 = one cell over the whole grid, edge 2^L * h
  for level l = 0 .. L:
     for each kept cell c (parallel):  keep if | u(centre) - |d| | <= R(l) + slack      # no sign needed
     split the kept cells into 8 (level l+1);  fail TooLarge if the cap of the level is exceeded
  nodes = corners of the kept finest cells (hash of packed keys)
  distances at nodes; sides by exact inside tests per connected set of far nodes; F by the formula of the dense path
  cells = kept finest cells with a sign change, in dense order
```

**Names**: `build_sparse_band`, `SparseBand`, `UsedSparseGrid`, `SparseStoredNodes`, `SparseKeyBits` (21, axis limit 2^21), `MaxStoredNodes`, `MaxStoredNodesForRetry`, `ForceSparseForTests`.

**Known failure modes**

- #2687 (closed): unit box at `d = 0.004` takes 30 s and 3.4 GB (contour 19 s): output size, not an algorithm defect.
- #2724 (closed, folded into #2623): sparse retry on a thin plate takes 36 s (4.2M triangles) where master gave `NotResolved` in 0.7 s. The time is about 6 microseconds per stored node plus the triangles; `MaxStoredNodes` bounds memory (about 4 GB at the cap), not time.
- The 10M default is effectively a memory limit of a 7 GB machine: a node-limit run at 25M certified 5 of 21 miss cases, 12 ran out of memory (#2623).

**Decisions and dropped ideas**

- Design note [MESH_OFFSET_NARROW_BAND.md](MESH_OFFSET_NARROW_BAND.md): hierarchical Lipschitz pruning. A plain band around the input at distance `d` was not chosen: it must be about 10 cells thick against 1.7 for the surface itself (the note, section 2), which keeps 13 % of the dense box for a unit cube and most of it for thin or hollow parts. The first version of the note never reported `Empty` from the sparse path; the code does where every cell is pruned (`NothingKept`).
- Separate public `MaxStoredNodes` (owner choice A, 2026-12-13); `MaxGridNodes` only picks dense versus sparse.

---

## 4. M3 Contouring (dual contouring, stages S1 to S5)

**Contract**

- In: the candidate cells, `F(node)`, an `Implicit` with `Value` (distance field with sign, for the exact bisection and the exact checks), `HermiteF` (the point of the offset surface on a grid edge and the outward normal there), `Bounds`, `AreaFloor`, `Simplify = false`.
- Out: `Mesh` (closed, manifold), `NonManifoldTriangles`, `SelfIntersectionFree`, counters (`SelfIntersectionsFound`, `SelfIntersectionsLeft`, `CheckedTriangles`, `ClampedFaceVertices`...), `PhaseMilliseconds`.

**Invariants after the phase**

- One polygon per crossing grid edge, around it the 4 cells; a polygon is split into triangles by the diagonal that keeps it inside the envelope (Wang's criterion) and above `AreaFloor`.
- Every vertex lies strictly inside its cell (margin `QEFCellMargin`), on the cell's dominant plane for transition vertices; every triangle either lies in a region disjoint from all others (covered, no check) or is checked exactly against the others.
- `NonManifoldTriangles == 0` for a `Success` (else the status is `Failed` or the refinement is rejected).

**Algorithm**

```
DualContouring.Generate():                                      # sparse mode, CandidateCells given
  S1 crossings:  flood fill over the candidate cells (breadth first, fronts):
                   per front: evaluate corner values (parallel); serial: for each cell, each of its 12 edges once (seen set):
                   sign change -> crossing edge, add its 4 quadrant cells to the next front (visited set)
                 sort the crossings in a fixed order (node key, axis, coarse)
  S2 hermite:    per crossing edge (parallel): HermiteF -> point p on the edge and normal n      # regula falsi (Illinois) on F, 40 steps at most
  S3 vertices:   per cell (parallel): group the cell's crossings into surface patches (inside corners connected along cube edges, face rule on
                 ambiguous faces), one vertex per patch = QEF minimum of the (p, n) pairs, clamped strictly inside the cell
                 (manifold dual contouring: several patches -> several vertices)
  S4 polygons:   serial: append all vertices (cellEdgeVertex / cellFaceVertex tables); per crossing edge build the polygon from the 4 cell vertices;
                 faces between different cells or ambiguous faces get a face vertex (Ju and Udeshi 2006), the polygon becomes a fan around an edge vertex
                 resolve_self_intersections: check the not covered triangles exactly against all; move the vertices of the intersecting pairs
                 (half way to the mass point, then to it, then to the last resort), rebuild the tree, repeat up to 10 rounds
  S5 mesh:       result mesh, counters
```

The hot spots on large results: S1 is half serial (the per-cell edge loop and the hash sets), S3 is parallel, S4 is mostly serial (vertex append, polygon assembly, tree build) with a parallel traversal in the resolve. The probe reading (runs 49678809570, 49693376282): contour phase 1.7 to 1.8 of 4 cores; see [MESH_OFFSET_SERIAL_STAGES.md](MESH_OFFSET_SERIAL_STAGES.md).

**Names**: `DualContouring.Generate`, `run_sparse_flood_fill`, `finish_sparse_crossings`, `quadrant_cell`, `solve_qef`, `cell_patches`, `resolve_self_intersections`, `QEFCellMargin`, `QEFEigenTolerance` (pinned to `LegacyQEFEigenTolerance` here), `ParallelCompute`, `Simplify` (pinned false), `AreaFloor`, `ResolveSelfIntersections`, `SetRefinement`, `HiddenGapF` / `HiddenWallF` (not used by `MeshOffset`), `FieldImplicit`, `hermite`.

**Known failure modes**

- #800 and #2211 (closed): degenerate (zero-area) triangles in the result; 1 of 32 cases until the quad split avoided them with an `AreaFloor`, and a `SelfIntersectionFree = true` result with degenerate triangles until the floor was taken from the grid box (#2211).
- #1977 (closed): `SelfIntersectionFree` false in the UTM frame only (4 of 141): the way back moved a near-collinear triple. Handled by the repeated attempts in M6.
- Open: the multi-patch cell interior stays "checked exactly, repaired heuristically, reported" (`UncoveredTriangles`, `SelfIntersectionsLeft`), design note [DC_INTERSECTION_FREE.md](DC_INTERSECTION_FREE.md) section 4; not seen failing in the offset benchmark.

**Decisions and dropped ideas**

- Options A (Wang's criterion plus exact local check) then B (face vertices) of DC_INTERSECTION_FREE.md, owner 2026-11-10; face vertices next to multi-patch cells were tried and dropped (sharpness, no guarantee).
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
- The bound is not scale normalised (its value depends on the rounding), only valid.

**Algorithm**

```
band_deviation(mesh, tree, result, d, tol, depth):
  for each result triangle (parallel):  dev[t] = triangle_deviation(whole triangle)
     triangle_deviation(T, depth):  c = centre, r = radius;  bound = | sd_bounds(c) - d | + r
                                    if bound <= tol or depth == 0: return bound
                                    else: max over the 4 children (3 corner and 1 middle sub-triangle), depth - 1
  uncertified = triangles with dev > tol;  BandDeviation = max dev, tightened for the failing ones
```

On real data each output triangle costs exactly 5 evaluations at first sight (the top always fails the first level and splits once into 4); one nearest-triangle query per evaluation; the queries are about a third of the phase CPU, the rest is interval arithmetic (#2724 probes). The phase runs at 3.9 of 4 cores.

**Names**: `CertifyBand` (public static), `band_deviation`, `triangle_deviation`, `BandQueryState`, `BandTolerance`, `MaxBandSplitDepth`, `BandCertified`, `BandDeviation`, `UncertifiedTriangles`.

**Known failure modes**

- #2623 (open): 15 % of the first 100 models' cases were uncertified (89 of 514, mostly Inward, mostly at creases); 98 of 505 Successes in the next run. Sampled true errors are up to 0.165 d and the bound is tight within about a third, so the results are right to within a cell, not wrong; the certificate says "not within half a cell".
- #2191 (open): an acute convex edge loses its tip in a closing (offset then inset); the certificate is one-sided and does not see it.

**Decisions and dropped ideas**

- Tolerance stays half a cell, `BandDeviation` reports the honest bound (owner 2026-12-12). Tolerance changes are owner only.
- Skip the top evaluation of every triangle: bit-identical but 5 to 36 % slower (the children lose the sign witness of the top). Stopped, cause understood.

---

## 6. M5 Recovery (opt-in)

**Contract**

- In: a `Success` result with `UncertifiedTriangles > 0`, the contouring state of the last grid (cells, node values, origin, `h`).
- Out: possibly a replaced `Result` with a lower `BandDeviation`; `RefinedCells`, `RefineRounds`, `RefineRejectReason`, `FinerCellTried`, `FinerCellUsed`, `FinerCellStatus`.
- Both options are default off. Order: `RefineUncertified`, then `FallbackToFinerCell`.

**Invariants after the phase**

- A replacement is kept only if it is closed, manifold, free of bowtie vertices, at least as self-intersection free as the first result, has no new degenerate triangle and a strictly lower bound (or the same bound with fewer uncertified triangles). Otherwise the first result is restored bit for bit.
- Without the options the output is the one of M4, bit for bit.

**Algorithm**

```
RefineUncertified (up to 3 rounds, F = 2, 4, 8):
  region = cells around the vertices of the uncertified triangles, plus their neighbours, plus the region of earlier rounds (fixed order)
  fine cells = the F^3 sub-cells of the region that have a sign change, field by the dense formula at fine nodes
  DualContouring.SetRefinement(F, region, fine cells, field);  Generate();  accept by the rules above;  recompute the band
FallbackToFinerCell:
  if still uncertified: run a new MeshOffset on a copy with half the cell and the tolerance of the requested cell, same limits
  keep it only if Success, certified, closed, manifold, not worse in self-intersection freedom
```

**Names**: `refine_uncertified`, `RefineUncertified`, `RefineRounds`, `RefineFineCells`, `RefineRejectReason`, `finer_cell_fallback`, `FallbackToFinerCell`, `FinerCellTried`, `FinerCellUsed`, `FinerCellStatus`, `Snapshot` (the results of one attempt, restored on rejection; carries the grid fields since PR 2995).

**Known failure modes (measured, #2623)**

- `RefineUncertified` (PR 2992) lifts the certified share of the Successes from 81.7 % to 97.8 % on the 300 models; the other 2 % are mostly cases within 1 % above the tolerance.
- With the fallback as well: 98.4 % on the 300 (tuning set) and 99.2 % on 100 held-out models (PR 2995); 22 of the 23 remaining misses are the finer grid over `MaxStoredNodes`.
- Split depth is not the floor (probe 49939148776). The "local floor" mechanism, why 10 of 14 near-tolerance cases are not moved by any refinement variant (ring 3, five rounds), is not understood; see section 9.

**Decisions and dropped ideas**

- Harmen chose local refinement for #2623 (option 2); the global fallback is a brute-force complement, not a replacement.
- Raising the tolerance (a "loosened threshold") is not done; owner only.

---

## 7. M6 The way back and repeated attempts

**Contract**

- In: the last accepted result on the scaled, translated copy.
- Out: the `Result` in the input frame (`result / s`, plus `refPt`), `SelfIntersectionFree` decided again on the returned coordinates, `BandDeviation` including the rounding of the way back.

**Invariants after the phase**

- Scaling by `s^-1` is exact. The translation by `refPt` rounds once per coordinate.
- If the way back turned an intersection-free contour self-intersecting (the rounding of the position can move a near-collinear triple by half an ulp), the contouring is repeated with the next grid shift, up to 4 attempts (`GridShifts`); the first free result is returned, else the first attempt's result with `SelfIntersectionFree` false (`Attempts`).
- Nothing changes for parts near the origin: they are computed as before, bit for bit.

**Names**: `compute_attempts`, `Attempts`, `MaxAttempts`, `GridShifts`, `Snapshot`, `RecentreExtents`, `ForceRetryForTests`.

**Known failure modes**: #1977 (closed, above). Far from the origin a result without degenerate triangles is likely, not guaranteed.

**Decisions and dropped ideas**: attempts instead of a global exact translation, because the offset surface itself is not exact (one rounding is the cheapest honest model).

---

## 8. Related and shelved

- **TerrainDualContouring** (`mesh_ops/TerrainDualContouring.cs`) is a separate class, not a user of the 3D `DualContouring` of this document: dual contouring of height fields from points or a mesh, with fold smoothing (`SmoothedLeaves`, PR 2984) and the report of the area it does not cover (`GapCells`, `GapArea`, `Gaps`, PR 2987), issues #2974 (closed) and #2973 (open: a TIN with an error bound against scattered points; the grid paths snap laser-scan points to cell centres, twice the error of dual contouring, per the issue). Not covered further here.
- **Stage A2, topology certificate** (shelved 2026-11-13): proves that the level set inside every cell is one disc; the enclosure proof [MESH_OFFSET_ENCLOSURE.md](MESH_OFFSET_ENCLOSURE.md) is reviewed, the probe stayed below the stop rule (best case 94 %, the rotated box inset 0.8 %, sphere inset 34 %); see MESH_OFFSET.md section 11.
- **Option C, exact Minkowski sum**: decided as a test oracle only, no public API (MESH_OFFSET.md section 9); the offset tests compare against analytic volumes (cube, sphere) and the exact distance oracle of the certificate; I found no Minkowski oracle test (grep, not exhaustive). **Mitered offsets** (Cao et al. 2024) are a separate operation, `MeshMiteredOffset` ([MITERED_OFFSET_STRATEGY.md](MITERED_OFFSET_STRATEGY.md)), not a mode of this one.
- **Acute edges** (#2191, [MESH_OFFSET_ACUTE_EDGES.md](MESH_OFFSET_ACUTE_EDGES.md)): design only, no owner decision; the grid loses an acute tip by about `h / (2 tan theta)`.

---

## 9. Open problems seen again with this document (2026-12-17)

What reading the pipeline as a whole changes, each with the check that decides it. These are hypotheses, not results.

1. **The remaining uncertified cases may be a vertex placement rule, not a resolution limit.** The facts: near-tolerance triangles are not moved by ring 3 or five rounds of local refinement, the sampled worst points sit on faces (9) and edges (3), and a global half cell with the same absolute tolerance certifies 12 of 12. Refinement changes the grid, not the rules of S3 and S4: vertices are clamped strictly inside their cell (`QEFCellMargin`), face vertices that cannot sit at their in-face QEF point are clamped (`ClampedFaceVertices`), the quad split follows Wang's envelope criterion and `AreaFloor`. A triangle that those rules force into a position can keep its deviation at any resolution that still gives the same cell pattern around it. Check: for the 10 unmoved cases print `Diagnostics.VerticesNotStrictlyInCell`, `ClampedFaceVertices` and the diagonal choice (forced or free) for the uncertified triangles, on a runner (existing probe branch). Kill: if none of these counters is non-zero near the uncertified triangles, the rule hypothesis is dropped as "cause understood".
2. **The thin plate (#2724) is a refinement problem, not a grid-size problem.** The retry at the suggested cell (a quarter of the last one, uniform) produces 4.2M triangles for a part that is thin in one direction only. M5 already has a local refinement path (`SetRefinement`) that contours a region at `F` times the cell. A `NotResolved` retry could refine only the cells near the lost part, if they can be found from the node distances, instead of the whole grid. Check: measure how many coarse cells have `u` within the thin part's range (the Lipschitz test of M2 at the suggested cell already knows them); if they are a small share of the uniform retry, a local retry is cheaper by the same share. Not designed; needs its own pre-registration.
3. **Option B (serial stages) gets a clearer target.** Section 4 shows the contour phase is half serial because S1 and S4 are serial by structure (breadth first with hash sets, one `AppendTriangle` chain). The design note ([MESH_OFFSET_SERIAL_STAGES.md](MESH_OFFSET_SERIAL_STAGES.md)) stands; what the document adds is that the time rule (20 s per case) is dominated by the output size (4 to 5M triangles), so the long term gain is at most about 15 s of 70 to 100 s per case unless M5 or the retry above reduce the triangle count. Step 1 (measurement) is therefore not preempted, but the retry point 2 may be worth more per effort.
4. **The certificate and the contouring use different geometry.** M4 certifies triangles, M3 places vertices by QEF at the Hermite points on grid edges: a triangle spanning a crease samples the field at its middle only through the certificate. A cheap check that is not in the code: the share of uncertified triangles whose three vertices are within tolerance of the surface (they are, by the QEF fit) but whose centre is not; if it is near 100 %, a vertex-only post step (insert or move one vertex per such triangle) is a candidate lever, with the same acceptance rules as M5.
5. **No owner decision is touched by this note.** The tolerance, the defaults and the node limits stay as decided.

Open for the document itself: the cost figures are from 4-core runners; the section 6 shares are copied from issue #2623 comments, not recomputed here.
