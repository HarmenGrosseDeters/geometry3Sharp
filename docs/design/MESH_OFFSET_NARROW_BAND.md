# MeshOffset on a sparse band: design note (2026-12-12)

Status: **design, owner decision 2026-12-12 (Harmen): build the sparse band as the real fix for #2624**; a coarser cell fallback only as an opt-in
option, off by default. No code yet. Context: [MESH_OFFSET.md](MESH_OFFSET.md) (section 10 describes stage A1); the Thingi10K run that motivates it is
workflow `mesh-offset-thingi.yml` run 48844922126 (#2624).

## 1. Problem

`MeshOffset` fills three dense arrays (unsigned distance `u`, side, field `f`: 17 bytes per node) over the box of the input plus the offset and two cells.
At a distance of 0.5 % of the diagonal the default cell (d / 4) needs more than `MaxGridNodes` (64 million) for 34 of 100 sampled models (65 of 200
cases; none at 2 % or 5 %): the status is `GridTooLarge` after about 0.1 s. Where it runs at 0.5 % it takes 13-15 s (median) and up to 78 s.

## 2. Why a plain narrow band is not enough

The surface needs only the cells it crosses: about 1.73 A / h^2 cells for an offset surface of area A (a cell of half-diagonal 0.87 h that is kept when
|F| <= 0.87 h). A band around the input at the offset distance that is guaranteed to contain the surface has to reach a margin m = sqrt(3) h + the
circumradius of a block of B^3 nodes (sqrt(3) B h / 2): for B = 4, m = 5.2 h, a band about 10 cells thick at h = d / 4 instead of 1.7. For a compact
part that keeps about a third of the dense volume (a unit cube at 0.5 %: 31 %), which does not remove the limit. The band has to follow the surface.

## 3. Proposal: hierarchical Lipschitz pruning

F = d - sd is 1-Lipschitz, so a cube of half-diagonal R around a centre c contains a zero of F only if |F(c)| <= R. Start from a coarse grid
(the cell of the dense grid times 2^k, k = 4 to 6), keep the cells that pass, split each into 8, evaluate F at the new centres, keep, and repeat down to
the grid cell h. The cells left at the finest level are a superset of those with a sign change among their corners (a sign change proves a zero).
The visited cells are about 1.15 times the finest ones, and the finest ones about 1.73 A / h^2, against V / h^3 dense. The probe of the benchmark (PR 2636) on the
34 failing models at 0.5 % found a median of 3.5M kept finest cells against 87M dense nodes (26 times fewer; maximum 8.4M cells, 20.5M distance
evaluations, 9 s), see #2624.

- **Test without a sign.** The test is `|d - u(c)| <= R or |d + u(c)| <= R` with the unsigned distance `u(c)`: F = d - sd with sd = +-u, so no centre sign (and no
  inside test) is needed while pruning.
- **Rounding slack.** R is enlarged by 2 e, e the absolute error bound of one distance evaluation (relative bound times the scaled extent): once for
  the centre value and once for the corner value that decides a sign change. A cell is never dropped on a rounding difference.
- **Cap per level.** If the cells kept at a level exceed `MaxGridNodes` / 8 the run stops with `GridTooLarge` at that level, so the pruning cost is
  bounded before the finest level is reached.

- **Same result as now.** (Conditions: the same scaled frame and grid shift, the same distance and sign code per node, the same candidate rule; the
  sparse path is chosen only where the dense one cannot run, so the identity is tested where both run.) The candidate set (a sign change among the corners) and the values at their corners are those of the dense grid, so
  `DualContouring` gets the same `CandidateCells` and the same node values: the result stays bit for bit the one of the dense path wherever that
  runs. A node that `DualContouring` asks for outside the stored ones is computed on demand with the dense formula.
- **Signs.** Today one exact inside test per connected set of nodes farther than 1.5 h from the input. The same, on the sparse node set: neighbours
  by hash lookup, one `IsInside` per component, so the sign of every stored node is the true one.
- **Storage.** A hash of 8^3-node blocks keyed by the packed integer block index (21 bits per axis, up to 2^21 cells per axis, replacing the 2^28 total
  node limit by a limit on the stored nodes). 17 bytes per stored node as now; the blocks hold about 3.8 times the nodes of the kept cells
  (whole blocks around a 1.73-cell-thick sheet), so the memory is about 6.6 A / h^2 nodes x 17 bytes, still far below the dense grid.
- **Scale and position.** The scaled and recentred copy and the grid shift stay as they are; the pruning uses the same exact-power-of-two frame, so the
  2^k scale invariance (bit for bit) holds. A rounding slack of a few ulps on R keeps the pruning conservative.
- **Parallel.** One level at a time, the cells of a level in parallel into per-thread lists, merged in the sorted order of the cell key: no
  floating-point reduction across threads, deterministic.

## 4. What stays open

- **Empty and NotResolved.** Both decisions use the maximum of `u` over all nodes (the inset is gone if no node is within 0.866 h of the part
  left): not available from a sparse set. A kept finest cell without a sign change is not a proof of emptiness (a thin feature can hold a zero between
  equal-sign corners), so the first version never reports `Empty` from the sparse path: where no cell has a sign change the dense path decides if it fits
  its limits, else the status is `NotResolved` with a suggested cell (as `RefinementLimited` today). A proof (every cell pruned, none kept) can follow.
- **Time.** The distance phase (14-25 s on the slowest cases) shrinks with the band, the contour (16-24 s) and the band certificate (22-31 s) do not: at
  0.5 % the total falls by about a third, not by the node ratio. The pruning itself was measured on the 34 failing models (PR 2636). The 20 s rule of
  CLAUDE.md applies: a run above 20 s on one input is a defect to diagnose, so the work is not done until the 34 models run in that time or an issue names the phase that does not.
- **Opt-in coarse fallback.** `MeshOffset.AllowCoarserCell` (default false): on `GridTooLarge` retry at a cell of d / 2 (about 8 times fewer nodes,
  band tolerance 0.25 d, reported in `UsedCellSize`). Off by default, so the default accuracy and every existing result are unchanged.

## 5. Prior art

- Ju, Losasso, Schaefer, Warren 2002 (ACM TOG 21(3), SIGGRAPH), *Dual Contouring of Hermite Data*: octree dual contouring, the contouring this operation uses; adaptivity there is by
  error of the surface, not by Lipschitz pruning.
- Frisken, Perry, Rockwood, Jones 2000 (SIGGRAPH), *Adaptively Sampled Distance Fields*: a distance field sampled by an octree refined where the surface is.
- Museth 2013 (ACM TOG 32(3)), *VDB: High-Resolution Sparse Volumes with Dynamic Topology*: narrow-band level sets in a blocked hierarchical grid, the production
  form of a band around a surface; the band width is fixed in voxels, as in section 2 here.
- Hart 1996 (The Visual Computer 12(10)), *Sphere Tracing: a geometric method for the antialiased ray tracing of implicit surfaces*: the Lipschitz bound used to skip space that cannot contain the surface, here applied to cells.
- Feature-preserving offset meshing from topology-adapted octrees (arXiv 2412.15564, listed in MESH_OFFSET.md section 3): an octree around the
  surface for offsets with sharp features.

## 6. Plan

1. Record the stored and visited node counts in the benchmark rows and re-run the 34 failing models (no library change).
2. The pruning and the sparse storage behind the existing phases, as an internal path chosen when the dense grid would exceed `MaxGridNodes`; tests: the
   candidate cells and the result of the dense path on every case where both run (bit identical), invariance over `Similarity.All()`, serial = parallel.
3. The opt-in coarse fallback (separate PR, owner-visible option).
4. Then the dense path can be retired where the sparse one is as fast: measure.

## 7. Owner decisions to prepare (not decided here)

1. **`MaxGridNodes` meaning.** (a) Keep it as the limit on stored nodes, so the same number bounds memory in both paths (recommended: memory is the real limit);
   (b) a new `MaxStoredNodes`, leaving the dense limit alone (a second knob, no behaviour change).
2. **Status when even the sparse path is too large or cannot decide Empty.** (a) Keep `GridTooLarge` for size and `NotResolved` for undecidable (recommended: no change
   to existing statuses); (b) fold the undecidable case into `GridTooLarge`.
3. **`AllowCoarserCell`.** (a) Public field on `MeshOffset`, default false, as planned; (b) no public option, decided only by the sparse path (then 0.5 % cases beyond the
   stored-node limit stay `GridTooLarge`).
4. **Retiring the dense path.** (a) Keep it as the reference and for small grids; (b) retire it once the sparse path is as fast and bit identical on the test set
   (long-term simpler; recommended after the Thingi10K re-run).
