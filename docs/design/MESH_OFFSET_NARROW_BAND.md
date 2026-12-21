# MeshOffset on a sparse band: design note (2026-12-12)

Status: **design. Decided by the owner 2026-12-12 (Harmen): build the sparse band as the real fix for #2624, and a coarser cell fallback only as an opt-in
option, off by default. The five choices of section 7 were then approved as recommended (Harmen, 2026-12-12 17:53). Everything else here is proposed.** Implemented in `mesh_ops/MeshOffsetSparse.cs` (plan step 2, #2624; see section 8 for what differs from the proposal). Context: [MESH_OFFSET.md](MESH_OFFSET.md) (section 10 describes stage A1); the Thingi10K run that motivates it is
workflow `mesh-offset-thingi.yml` run 48844922126 (#2624).

## 1. Problem

`MeshOffset` fills three dense arrays (unsigned distance `u`, side, field `f`: 17 bytes per node) over the box of the input plus the offset and two cells.
At a distance of 0.5 % of the diagonal the default cell (d / 4) needs more than `MaxGridNodes` (64 million) for 34 of 100 sampled models (65 of 200
cases; none at 2 % or 5 %): the status is `GridTooLarge` after about 0.1 s. Where it runs at 0.5 % it takes 13-15 s (median) and up to 78 s.

## 2. Why a plain narrow band is not enough

The surface needs only the cells it crosses: about 1.73 A / h^2 cells for an offset surface of area A (a cell of half-diagonal 0.87 h that is kept when
|F| <= 0.87 h). A band around the input at the offset distance that is guaranteed to contain the surface has to reach a margin m = sqrt(3) h + the
circumradius of a block of B^3 nodes (sqrt(3) B h / 2): for B = 4, m = 5.2 h, a band about 10 cells thick at h = d / 4 instead of 1.7. Such a band
keeps a fraction of the dense box that depends on the shape: about 13 % for a unit cube at 0.5 %, more for thin or hollow parts, up to most of the box where the offset
surface fills it. The probe of section 3 gives the case: the 34 failing models need 87M dense nodes at the median, so even a 13 % band (11M nodes) would
be a gain only on compact parts, while the surface itself needs 3.5M cells at the median and 8.4M at most. The band has to follow the surface.

## 3. Proposal: hierarchical Lipschitz pruning

F = d - sd is 1-Lipschitz, so a cube of half-diagonal R around a centre c contains a zero of F only if |F(c)| <= R. Start from a coarse grid
(the cell of the dense grid times 2^k, k = 4 to 6), keep the cells that pass, split each into 8, evaluate F at the new centres, keep, and repeat down to
the grid cell h. The cells left at the finest level are a superset of those with a sign change among their corners (a sign change proves a zero).
The cells visited over all levels are about 2.7 times the finest ones (a level has 4 times the kept cells of the one above, each split in 8: 2 x (1 + 1/4 + ...)), and the finest ones about 1.73 A / h^2, against V / h^3 dense. The probe of the benchmark (PR 2636) on the
34 failing models at 0.5 % found a median of 3.5M kept finest cells against 87M dense nodes (26 times fewer; maximum 8.4M cells, 20.5M distance
evaluations, 9 s), see #2624.

- **Test without a sign.** The test is `|d - u(c)| <= R or |d + u(c)| <= R` with the unsigned distance `u(c)`: F = d - sd with sd = +-u, so no centre sign (and no
  inside test) is needed while pruning.
- **Rounding slack.** R is enlarged by 2 e, e the absolute error bound of one distance evaluation (relative bound times the scaled extent): once for
  the centre value and once for the corner value that decides a sign change. A cell is never dropped on a rounding difference.
- **Cap per level (proposed; owner choice 7.1).** The stored nodes are about 3.8 times the kept finest cells, so the finest level may keep at most `MaxGridNodes` / 3.8 cells
  (about 16.8M with the default 64M; the largest probed case has 8.4M). Level l (L the finest) may keep at most (`MaxGridNodes` / 3.8) / 4^(L - l) cells (a surface has 4 times
  the cells per halving of the cell), a level that keeps more stops the run with `GridTooLarge`: a case that cannot fit is found early, at a cost of about 2.7 times the cells
  of that level, not after the evaluations of the finest level (the worst case below the cap is about 45M evaluations, 19.7 s at the probe's rate of 2.3M per second: at the 20 s line before storage, contour and certificate, see 7.5). The 4^(L-l) rule assumes the cells of a surface scale by 4 per level; many small features can exceed it at a coarse level, so a case that would fit may be rejected, giving `GridTooLarge` as today.

- **Same result as now.** (Conditions: the same scaled frame and grid shift, the same distance and sign code per node, the same candidate rule; the
  sparse path is chosen only where the dense one cannot run, so the identity is tested where both run.) The candidate set (a sign change among the corners) and the values at their corners are those of the dense grid, so
  `DualContouring` gets the same `CandidateCells` and the same node values: the result stays bit for bit the one of the dense path wherever that
  runs. A node that `DualContouring` asks for outside the stored ones is computed on demand with the dense formula.
- **Signs.** Today one exact inside test per connected set of nodes farther than 1.5 h from the input. The same, on the sparse node set: neighbours
  by hash lookup, one `IsInside` per component, so the sign of every stored node is the true one.
- **Storage.** A hash of 8^3-node blocks keyed by the packed integer block index (21 bits per axis, up to 2^21 cells per axis, replacing the 2^28 total
  node limit by a limit on the stored nodes, owner choice 7.1). 17 bytes per stored node as now; the blocks hold about 3.8 times the nodes of the kept cells
  (whole blocks around a 1.73-cell-thick sheet), so the memory is about 6.6 A / h^2 nodes x 17 bytes, still far below the dense grid.
- **Scale and position.** The scaled and recentred copy and the grid shift stay as they are; the pruning uses the same exact-power-of-two frame, so the
  2^k scale invariance (bit for bit) holds. The rounding slack of 2 e on R (above) keeps the pruning conservative.
- **Parallel (proposed).** One level at a time, the cells of a level in parallel into per-thread lists, merged in the sorted order of the cell key: no
  floating-point reduction across threads, deterministic.

## 4. What stays open

- **Empty and NotResolved (proposed).** Both decisions use the maximum of `u` over all nodes (the inset is gone if no node is within 0.866 h of the part
  left): not available from a sparse set. A kept finest cell without a sign change is not a proof of emptiness (a thin feature can hold a zero between
  equal-sign corners), so the first version never reports `Empty` from the sparse path: where no cell has a sign change the dense path decides if it fits
  its limits, else the status is `NotResolved` with a suggested cell (as `RefinementLimited` today). A proof (every cell pruned, none kept) can follow.
- **Time (proposed handling, see 7.5).** The distance phase (14-25 s on the slowest cases) shrinks with the band, the contour (16-24 s) and the band certificate (22-31 s) do not: at
  0.5 % the total falls by about a third, not by the node ratio. The pruning itself was measured on the 34 failing models (PR 2636). The 20 s rule of
  CLAUDE.md applies: a run above 20 s on one input is a defect to diagnose, so the work is not done until the 34 models run in that time or an issue names the phase that does not.
- **Opt-in coarse fallback (decided as opt-in and off by default; the form is proposed, see 7.3).** `MeshOffset.AllowCoarserCell` (default false): on `GridTooLarge` retry at a cell of d / 2 (about 8 times fewer nodes,
  band tolerance 0.25 d, reported in `UsedCellSize`). Off by default, so the default accuracy and every existing result are unchanged.

## 5. Prior art

- Ju, Losasso, Schaefer, Warren 2002 (ACM TOG 21(3), SIGGRAPH), *Dual Contouring of Hermite Data*: octree dual contouring, the contouring this operation uses; adaptivity there is by
  error of the surface, not by Lipschitz pruning.
- Frisken, Perry, Rockwood, Jones 2000 (SIGGRAPH), *Adaptively Sampled Distance Fields*: a distance field sampled by an octree refined where the surface is.
- Museth 2013 (ACM TOG 32(3)), *VDB: High-Resolution Sparse Volumes with Dynamic Topology*: narrow-band level sets in a blocked hierarchical grid, the production
  form of a band around a surface; the band width is fixed in voxels, as in section 2 here.
- Kalra, Barr 1989 (SIGGRAPH), *Guaranteed Ray Intersections with Implicit Surfaces*, and Duff 1992 (SIGGRAPH), *Interval Arithmetic and Recursive Subdivision for
  Implicit Functions and Constructive Solid Geometry*: Lipschitz and interval bounds with recursive subdivision to find the cells that hold a surface, the same pruning
  as section 3.
- Hart 1996 (The Visual Computer 12(10)), *Sphere Tracing: a geometric method for the antialiased ray tracing of implicit surfaces*: the Lipschitz bound used to skip space that cannot contain the surface, here applied to cells.
- Feature-preserving offset meshing from topology-adapted octrees (arXiv 2412.15564, listed in MESH_OFFSET.md section 3): an octree around the
  surface for offsets with sharp features.

## 6. Plan (proposed)

1. Done: the probe (PR 2636) recorded the dense nodes and the kept and visited cells on the 34 failing models (no library change).
2. The pruning and the sparse storage behind the existing phases, as an internal path chosen when the dense grid would exceed `MaxGridNodes`; tests: the
   candidate cells and the result of the dense path on every case where both run (bit identical), invariance over `Similarity.All()`, serial = parallel.
3. The opt-in coarse fallback (separate PR, owner-visible option).
4. Then the dense path can be retired where the sparse one is as fast: measure (7.4).

## 7. Owner decisions (approved as recommended by Harmen, 2026-12-12 17:53; each list has its prior art)

1. **`MaxGridNodes` meaning.** (a) Keep it as the limit on stored nodes, so the same number bounds memory in both paths (recommended: memory is the real limit);
   (b) a new `MaxStoredNodes`, leaving the dense limit alone (a second knob, no behaviour change). Prior art: OpenVDB sets no node limit, its memory follows the active voxels (Museth 2013).
2. **Status when even the sparse path is too large or cannot decide Empty.** (a) Keep `GridTooLarge` for size and `NotResolved` for undecidable (recommended: no change
   to existing statuses); (b) fold the undecidable case into `GridTooLarge`. Prior art: the library's own `RefinementLimited` returns a status with a suggested cell; OpenVDB's volume-to-mesh takes a grid that exists, so has no size status.
3. **Form of `AllowCoarserCell`** (the opt-in itself is decided). (a) Public field on `MeshOffset`, default false, as planned, retry at d / 2 (recommended); (b) the same retry
   at the finest cell that fits the stored-node limit, reported in `UsedCellSize`, with the band tolerance of that cell. Prior art: adaptive distance fields refine by an error tolerance and a maximum depth
   (Frisken 2000), not by a budget; a fit-the-budget cell is this library's own choice.
4. **Retiring the dense path.** (a) Keep it as the reference and for small grids; (b) retire it once the sparse path is as fast and bit identical on the test set
   (long-term simpler; recommended after the Thingi10K re-run). Prior art: libraries keep one sparse structure (OpenVDB) rather than a dense and a sparse path.
5. **Runtimes above 20 s.** At 0.5 % the slowest cases take 78 s (dense path) and the contour (16-24 s) and band certificate (22-31 s) phases stay long even with a
   sparse grid. (a) Treat each phase above 20 s as a defect issue after the sparse path exists (recommended: measure first); (b) set a per-operation time budget
   with a `NotResolved`-style status now. Prior art: this library's own pattern is a status instead of a partial result (`RefinementLimited`); no external prior art is cited here.

## 8. As built (plan step 2)

- **Stored nodes, not blocks.** The nodes at the corners of the kept finest cells sit in an open-addressing hash from the packed node key (21 bits per axis) to a slot; values in plain arrays by slot (about 60 bytes per stored node, see Memory below). No 8^3 blocks.
- **Limits.** `MaxGridNodes` only chooses the path (dense if it fits); the sparse grid is bounded by the new `MaxStoredNodes` (default 10M, about 4 GB at most; owner choice A, Harmen 2026-12-13, replacing 7.1(a)), and no pruning level may keep more cells than that (a memory guard: the finest level is an exact refusal because every kept cell has a corner of its own, a coarser level is no bound on the stored nodes; a per-level rule `max(4096, limit / 2^k)` refused a 12^3 lattice of small cubes that fits, see `ScatteredParts_MaxStoredNodesAtTheStoredNodes_Succeeds`). Arrays of a level (children, cells, flags) need about 136 bytes per kept cell at the peak; `MaxStoredNodes` is capped at 2^27 - 16 and a level keeping more than 2^24 cells is refused (`GridTooLarge`, not an OutOfMemory on net48). A hopeless case is thus found after at most 8 times the limit of distance evaluations, not early.
- **Memory (measured by the review of PR 2679).** About 60 bytes per stored node in the sparse phase (hash, keys, distance, side, field; the design had assumed 25) and about 430 bytes with the contouring. At the default 64M this is tens of GB against about 1.1 GB for the dense grid, and arrays above 2^27 hit the 2 GB array limit of net48. At 10M stored nodes the worst case is about 4 GB.
- **Pruning test.** `|u(c) - |d|| <= R` with R the half-diagonal of the cube plus an absolute slack of 1e-11 (1 + grid diagonal) in the scaled frame (the error of one distance is about 1e-15 there).
- **Sides.** Far nodes (u above 1.5 h): one exact inside test per connected set of stored far nodes, neighbours by hash. A near node takes the side of a far 6-neighbour (the dense path's flood does the same; its side is the true one, the edge to a far node stays off the input), looked up outside the stored set if needed, else 0 as in the dense path. A node asked for by the contouring that is not stored is computed on demand by the same formula.
- **Same result.** The candidate cells (sorted by z, y, x as the dense list) and the node values are those of the dense path; tests force the sparse grid where the dense one fits (`MeshOffset.ForceSparseForTests`) and compare the meshes bit for bit over shapes, signs and cells, `Similarity.All()`, 2^k scales and serial = parallel.
- **Empty.** `Empty` when every cell is pruned (F has no zero in the grid), or when no stored node that is not known to be outside is within 0.8661 h of depth |d| (the dense path's rule on the stored nodes; the review found the first alone almost never fires on rotated boxes: dense said Empty 121 times of 540, the first rule 0). Else an inset whose kept cells have no sign change is `NotResolved` (suggested cell a quarter of h); the halvings and the retry at the suggested cell run on the sparse grid where their dense grid does not fit (follow-up of PR 2679, section 9).
- **Not in this step:** `AllowCoarserCell` (plan step 3), retiring the dense path (7.4, after the Thingi10K re-run), the 20 s cases (7.5).
- **Public surface (additive).** `MaxStoredNodes` (default 10M) and `UsedSparseGrid`; `Status.GridTooLarge` also covers a band above `MaxStoredNodes`, an axis above 2^21 cells and a pruning level above the limit or above 2^24 cells. `MaxStoredNodes` is capped at 2^27 - 16, so that the hash table (2 x the nodes, a power of two of ints) never reaches 2 GiB before the refusal. The Empty bound is one function (`NodesExcludeAPart`) for both paths; its constant is pinned by a boundary test and by a ball at a cell centre (every node is within 0.866 cells of it).

## 9. Refinement on the sparse grid (follow-up of #2625)

- **Rule (updated by draft PR #3154 for #3147; pending owner decision and real-data differential).** After a grid that found nothing and cannot be proven empty: the halving (up to `MaxCellRefinements`) runs on the dense grid where 8 times its nodes fit `MaxGridNodes`, 2^28 and `MaxRefinementNodes`, else on the sparse grid with at most `min(MaxStoredNodes, MaxRefinementNodes)` stored nodes (skipped without a try if twice the stored nodes of the grid that found nothing exceed that), **before** jumping to `RetryAtSuggestedCell`. This intentionally supersedes the earlier PR 2720 rule (which ran a fitting dense retry before any sparse halving because 28 of 902 runs changed and one `Empty` became `NotResolved`). To preserve the dense retry fallback when a sparse halving stops early, `sparseBaseH` records the first sparse halving that replaced a fitting dense retry (`RetryAtSuggestedCell && !retriedAtSuggested && GridFits(0.25 * h)`); a subsequent retry uses `0.25 * sparseBaseH` while it is strictly smaller than the current cell `h`, and `0.25 * h` otherwise (including `h0 / 16` after two sparse halvings). `SuggestedCellSize` on `NotResolved` remains `0.25` of the last cell. The retry at the suggested cell runs dense where it fits `MaxGridNodes`, else sparse within `MaxStoredNodes` (skipped if 4 times the stored nodes exceed it).
- **Does not fit.** A halving or retry whose sparse grid is refused (stored limit, axis, level) ends as `NotResolved` at the cell before it (`UsedCellSize`, `SuggestedCellSize` a quarter of it), `RefinementLimited` for a halving (also after a refused retry that follows it); `UsedSparseGrid` and `SparseStoredNodes` then name the grid before; a failed halving still goes on to the retry, as the dense limits did.
- **Same verdicts.** With the sparse grid forced on every grid (`ForceSparseForTests`) the verdict, cell and mesh equal the dense refinement (tests). The sparse grid proves `Empty` at the first grid when every cell is pruned, where the dense one needs its halvings and the retry first.
- **Compatibility.** Changes outputs relative to PR 2720 where a sparse halving runs before a fitting dense retry (see the #3154 review differential and the `docs/UPSTREAM_CHANGES.md` entry); requires owner sign-off and a Thingi10K differential before merge. `MaxStoredNodes = 1` gives the dense limits of before (the tests that probe them set it).
- **Worst case.** A dense first grid of up to `MaxGridNodes` (64M, about 1.1 GB), two halvings of up to `min(MaxStoredNodes, MaxRefinementNodes)` stored nodes, a retry of up to `MaxStoredNodes`: about 4 GB with the contour at the default 10M. Time is not bounded by it: a thin plate (1 x 0.8 x 0.1, d = -0.0495) retries on 4.25M stored nodes in 36 s with 4.2M triangles (master: `NotResolved` in 0.7 s), about 6 us per stored node for the contour, so the cap at 10M may take about 2.4 times longer (unmeasured; #2724).
