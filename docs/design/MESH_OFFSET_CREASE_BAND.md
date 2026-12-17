# MeshOffset: band-uncertified results at creases, refinement design (2026-12-16)

Status: **design only, nothing built, no owner decision yet** (choices in section 6). Issues: #2623 (band-uncertified results), #2191 (acute tips, a related but different loss). Context: [MESH_OFFSET_ACUTE_EDGES.md](MESH_OFFSET_ACUTE_EDGES.md) (options A to D and the flagging criterion; this note reuses its join and check problems), [MESH_OFFSET_NARROW_BAND.md](MESH_OFFSET_NARROW_BAND.md).
Owner decision on #2623 (2026-12-12): the tolerance stays half a cell and `BandDeviation` reports the honest bound; this note does not change that.

## 1. Problem and data

A `Success` is `BandCertified == false` when the proven bound `BandDeviation` of some triangle exceeds the tolerance (half a cell). Real data (run 49585998543, 100 models, 600 cases): 98 of 505 Successes are uncertified, all self-intersection free; 74 % are Inward, 26 % Outward; the bounds are 0.14 to 0.22 d against a tolerance of 0.125 d.

- Sampled true errors are up to 0.165 d (#2630), so the bound is tight within about a third; the results are right to within a cell, not wrong.
- This is not the loss of #2191 (an acute tip lost in a closing): that one is invisible to the band, which is one-sided.

## 2. Mechanism and evidence

At a crease the dual contouring vertex sits in a cell of side `h`; the offset surface there is a rounded edge (radius `d`), and a flat triangle of size `h` spans it, so the chord error grows with the triangle size, while the tolerance is also `h / 2`: the ratio does not shrink with finer cells alone (#2623 diagnosis).

- Procedural check (probe on #2623): on a box the vertices are already on the surface and the certified bound does not change when they are projected: it is dominated by the chord error inside the triangles.
- Vertex projection (all vertices, no guard) makes 70 of 85 meshes unclean; with a guard 27 of 36 stay clean; held-out Outward: 13 of 40 certify (12 clean), 0 of 7 at the 0.5 % offset, Inward 2 of 16. A fair null was not run (random moves damage the bound in 46 of 62 rows).

## 3. Options

| Option | What it does | Prior art | Cost and risk |
|---|---|---|---|
| A. Refine inside the sparse band | Flag cells that hold uncertified triangles, contour them on a 2^k sub-grid, join at the cell boundary | Octree and adaptive dual contouring (Ju et al. 2002; Schaefer, Ju, Warren 2007); the hierarchy of #2624 | Medium: the join, the exact check for mixed sizes; costs triangles and time at creases |
| B. Guarded vertex projection | Move vertices to the offset surface where the exact check and a normal and area guard allow it, then recertify | Standard projection post-step of marching cubes and dual contouring; manifold DC constrains vertices to the cell | Small: opt-in post-step; Outward only in practice (about 20 to 30 % of that class) |
| C. Finer global cell | Caller passes a smaller `RelativeCellSize`; no code | VDB level sets use a fixed voxel size | Zero code, 8 times the nodes per halving; the measurement of section 6 step 1 gives its certification yield |
| D. Keep as is | Documented limit, honest bound (decision A of 2026-12-12) | n/a | Zero |

## 4. Flagging criterion for A

Two passes: contour and certify (as today), then flag the cells that contain at least one uncertified triangle (the band check already finds them: `UncertifiedTriangles`), refine those cells once or twice, contour, certify again, and keep the refined result only if it is clean and certifies more triangles. Flagging by certificate failure (not by normal divergence as in the acute-edge note) refines exactly where the bound fails, so the added work is proportional to the number of uncertified triangles; the first pass is not wasted since it is today's result.

## 5. Open problems

- **Join of two resolutions:** as in the acute-edge note, section 5 (the coarse side has one vertex per cell, the fine side 2^k); the same answer serves both.
- **Exact self-intersection check and certificate on mixed sizes:** the covered-triangle rule of the uniform grid has to be re-derived; the certificate itself is per triangle and does not depend on the grid.
- **Scale-free identity:** the flag depends on the certificate (a bound in units of `d`), refinement factors are powers of two: `Similarity.All()` bit identity holds if the first pass does.
- **Cost on large outputs:** uncertified cases are 20 s cases already (#2724: output of 4 to 5M triangles take 35 to 100 s); refinement adds triangles only at creases, but a second certificate pass costs about the band phase again (35 to 40 % of the run).

## 6. Pre-registration and measurement plan (no code before step 1 is read)

Step 1 (no library change; benchmark-only probe branch): re-run the 98 uncertified cases with `RelativeCellSize` 0.125 (half the default cell) and 0.0625, same models and fractions as run 49585998543. Hypothesis H1: at half the cell at least 70 % of them certify (the bound scales with the cell, the tolerance with the cell, so this is not guaranteed: it measures whether the ratio improves at all). Kill rule for A: if under 30 % certify at half the cell, finer cells at creases do not help and A is dropped (the ratio argument of #2623); if at least 70 % certify, A has an upper bound of its gain and the cost of C is the price to beat. Canary: the base rows equal run 49585998543 (same bound values) and the statuses 505 / 91 / 4. Real data only: Thingi10K on the runners; procedural boxes validate the probe (a rounded edge with a known chord error).

Step 2 (only if step 1 passes and Harmen picks A): the flagged-cell count per case from `UncertifiedTriangles` and the share of triangles at creases (angle census), to size the refinement before any contouring change. Step 3: a prototype of the two-pass refinement on one model class behind an option `RefineUncertified` (off by default, no output change), measured against option C at equal certified share: time, triangles, memory; the owner decides the default after the corpus numbers.

Weakest points: step 1 changes the whole grid, not the refinement at creases, so it bounds the gain from above only if finer cells improve the ratio; the join problem is unsolved on paper (the main risk); the Outward and Inward classes may behave differently (probe 3 saw Outward gains only).

## 7. Recommendation and owner choices

Long-term first: **A** matches the cause and covers the Inward class (74 %), but it is the costly path; **B** is a cheap Outward-only opt-in; **D** stays until Harmen picks. Do step 1 first (one runner run, no code): it tells whether A can work at all and what C costs. Step 1 is a benchmark run and needs no owner decision; it is dispatched with this note. Owner choices: (1) A, B or both after the numbers; (2) whether `RefineUncertified` may later become a default (an output change on today's Successes).
