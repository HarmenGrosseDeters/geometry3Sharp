# MeshOffset on a sparse band: design note (2026-12-12)

Status: **design, owner decision 2026-12-12 (Harmen): build the sparse band as the real fix for #2624**; a coarser cell fallback only as an opt-in
option, off by default. No code yet. Context: [MESH_OFFSET.md](MESH_OFFSET.md) (section 10 describes stage A1); the Thingi10K run that motivates it is
workflow `mesh-offset-thingi.yml` run 48844922126 (#2624).

## 1. Problem

`MeshOffset` fills three dense arrays (unsigned distance `u`, side, field `f`: 17 bytes per node) over the box of the input plus the offset and two cells.
At a distance of 0.5 % of the diagonal the default cell (d / 4) needs more than `MaxGridNodes` (64 million) for 34 of 100 sampled models (65 of 200
cases; none at 2 % or 5 %): the status is `GridTooLarge` after about 0.1 s. Where it runs at 0.5 % it takes 13-15 s (median) and up to 78 s.

## 2. Why a plain narrow band is not enough

The surface needs only the cells it crosses, about 1.7 cells thick: A / h^2 cells for an offset surface of area A. A band of blocks of B^3 nodes that is
guaranteed to contain it has to reach |d| + sqrt(3) h + the block's circumradius from the input: about 4.6 d thick for B = 4, that is 18 cells at
h = d / 4. For a compact part that keeps only a third of the dense volume (a unit cube at 0.5 %: 31 %), which does not remove the limit. The
band has to follow the surface itself.

## 3. Proposal: hierarchical Lipschitz pruning

F = d - sd is 1-Lipschitz, so a cube of half-diagonal R around a centre c contains a zero of F only if |F(c)| <= R. Start from a coarse grid
(the cell of the dense grid times 2^k, k = 4 to 6), keep the cells that pass, split each into 8, evaluate F at the new centres, keep, and repeat down to
the grid cell h. The cells left at the finest level are a superset of those with a sign change among their corners (a sign change proves a zero).
The visited cells are about 1.15 times the finest ones, and the finest ones about 2 A / h^2, against V / h^3 dense.

- **Same result as now.** The candidate set (a sign change among the corners) and the values at their corners are those of the dense grid, so
  `DualContouring` gets the same `CandidateCells` and the same node values: the result stays bit for bit the one of the dense path wherever that
  runs. A node that `DualContouring` asks for outside the stored ones is computed on demand with the dense formula.
- **Signs.** Today one exact inside test per connected set of nodes farther than 1.5 h from the input. The same, on the sparse node set: neighbours
  by hash lookup, one `IsInside` per component, so the sign of every stored node is the true one.
- **Storage.** A hash of 8^3-node blocks keyed by the packed integer block index (21 bits per axis, up to 2^21 cells per axis, replacing the 2^28 total
  node limit by a limit on the stored nodes, `MaxGridNodes` keeps its meaning for them). 17 bytes per stored node as now.
- **Scale and position.** The scaled and recentred copy and the grid shift stay as they are; the pruning uses the same exact-power-of-two frame, so the
  2^k scale invariance (bit for bit) holds. A rounding slack of a few ulps on R keeps the pruning conservative.
- **Parallel.** One level at a time, the cells of a level in parallel into per-thread lists, merged in the sorted order of the cell key: no
  floating-point reduction across threads, deterministic.

## 4. What stays open

- **Empty and NotResolved.** Both decisions use the maximum of `u` over all nodes (the inset is gone if no node is within 0.866 h of the part
  left): not available from a sparse set. First version: where no cell has a sign change the dense path decides if it fits its limits, else the status
  is `NotResolved` with a suggested cell (as `RefinementLimited` today). A proof from the pruning (every coarse cell pruned with |F| > R and the same sign)
  can follow.
- **Time.** The distance phase (14-25 s on the slowest cases) shrinks with the band, the contour (16-24 s) and the band certificate (22-31 s) do not: at
  0.5 % the total falls by about a third, not by the node ratio. Measure first on the 34 failing models: add the stored node count to the benchmark rows.
- **Opt-in coarse fallback.** `MeshOffset.AllowCoarserCell` (default false): on `GridTooLarge` retry at a cell of d / 2 (about 8 times fewer nodes,
  band tolerance 0.25 d, reported in `UsedCellSize`). Off by default, so the default accuracy and every existing result are unchanged.

## 5. Prior art

- Ju, Losasso, Schaefer, Warren 2002, *Dual Contouring of Hermite Data*: octree dual contouring, the contouring this operation uses; adaptivity there is by
  error of the surface, not by Lipschitz pruning.
- Frisken, Perry, Rockwood, Jones 2000, *Adaptively Sampled Distance Fields*: a distance field sampled by an octree refined where the surface is.
- Museth 2013, *VDB: High-Resolution Sparse Volumes with Dynamic Topology*: narrow-band level sets in a blocked hierarchical grid, the production
  form of a band around a surface; the band width is fixed in voxels, as in section 2 here.
- Hart 1996, *Sphere Tracing*: the Lipschitz bound used to skip space that cannot contain the surface, here applied to cells.
- Feature-preserving offset meshing from topology-adapted octrees (arXiv 2412.15564, listed in MESH_OFFSET.md section 3): an octree around the
  surface for offsets with sharp features.

## 6. Plan

1. Record the stored and visited node counts in the benchmark rows and re-run the 34 failing models (no library change).
2. The pruning and the sparse storage behind the existing phases, as an internal path chosen when the dense grid would exceed `MaxGridNodes`; tests: the
   candidate cells and the result of the dense path on every case where both run (bit identical), invariance over `Similarity.All()`, serial = parallel.
3. The opt-in coarse fallback (separate PR, owner-visible option).
4. Then the dense path can be retired where the sparse one is as fast: measure.
