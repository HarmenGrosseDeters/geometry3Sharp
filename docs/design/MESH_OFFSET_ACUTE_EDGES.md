# MeshOffset at acute convex edges: design note (2026-12-12)

Status: **design only, nothing built, no owner decision yet** (open choices in section 6). Issue: #2191 (follow-up of #2127). Context:
[MESH_OFFSET.md](MESH_OFFSET.md), [MESH_OFFSET_NARROW_BAND.md](MESH_OFFSET_NARROW_BAND.md) (the sparse band of #2624, which is decided and
changes the grid code this note would extend), the guide section "Closing at acute convex edges" in
[../guides/contouring-and-offsets.md](../guides/contouring-and-offsets.md).

## 1. Problem

`MeshOffset(MeshOffset(A, +d), -d)` contains `A` in exact arithmetic, but the grid result loses the tip of every acute convex edge: the cut is
about `h / (2 tan θ)` for the cell `h` of the **erosion** and the half-angle `θ` of the edge (measured 0.47 to 1.13 times that over 14 cases; the
table is in the issue and the guide). `BandCertified` did not flag it, because the band was one-sided; since PR 3397 it does (`SurfaceComplete`), and `RefineMissingSurface` brings the tips back.

## 2. Why the grid loses it

The dilation rounds the convex edge into a cylinder patch of radius `d` whose axis is the input edge. The erosion by `d` of that patch is
**degenerate**: the offset surface at distance `d` inward from a radius-`d` patch collapses onto the axis. What survives is a spike whose width at
the distance `s` from its tip is `2 s tan θ`; the field `F = d - sd` of the erosion is near zero over the whole spike, so the signs of the
nodes inside the spike flip on distance errors of the order of a cell, and a cell narrower than the spike's width is needed to see it. A finer
global grid shrinks the cut at least linearly (7.7 times for a 4.5 times finer cell in the issue) and costs 8 times the nodes per halving.

The loss is therefore not a contouring defect that a better vertex placement can fix: the spike is not sampled by any node pair with different signs.

## 3. Options

| Option | What it does | Prior art | Cost and risk |
|---|---|---|---|
| A. Adaptive octree dual contouring | Refine where the spike is narrower than a cell; extract with a crack-free dual contouring on the octree | Ju et al. 2002 (octree, QEF-driven); Schaefer, Ju, Warren 2007 (manifold); Frisken et al. 2000 (adaptive distance fields) | Largest: the exact self-intersection check and the band certificate assume one uniform grid and would be redone per level. |
| B. Refine inside the sparse band | Continue the hierarchy of #2624 below `h`, only in flagged cells, on a regular sub-grid of 2^k per flagged cell; contour with the existing contourer | The hierarchy is the one of #2624; the flagging criterion of section 4 is new here (not from a paper) | Medium: no octree transitions, but the join to the coarse mesh at the cell boundary is open (section 5). |
| C. Union with the input after the closing | Exact `ExactMeshBoolean` union of the result with `A` restores containment; the tip shape is not restored | Not checked for offset libraries (this is the usual repair of a morphological closing on meshes) | Small, but an output change (owner-only); hides the loss instead of removing it. |
| D. Do nothing | The limit stays documented; callers pick a finer erosion cell | VDB level-set filters work on a fixed voxel size (Museth 2013), so the same limit is expected there; not tested | Zero. The guide gives the formula. |

## 4. The refinement criterion (options A and B)

A cell is flagged when both hold: (1) it can contain the surface, `|F(c)| <= R` with the cell half-diagonal `R` (the test of #2624, no new
evaluations); (2) the Hermite normals of its eight corners diverge by more than an angle `α` (the unit normals are already computed for the
dual contouring vertex; `α` about 45 degrees flags edges with `θ` below that). Flagged cells are split until `h' / (2 tan θ)` is below a target
loss, for example `d / 64`, or a depth limit of 3 (8 times finer). The criterion is new here: Ju et al. flag cells by QEF error, not by normal divergence, so its effect has to be measured. It uses the existing normals only, so it adds no distance evaluations
outside the flagged cells; a convex tip of a closing flags a thin line of cells along the edge, so the added work is proportional to the edge length times
`(1 / h') ^ 2`, not to the volume.

## 5. Open problems (each needs an answer before code)

- **Join of two resolutions.** Options A and B need a crack-free join. A uses the dual grid (Schaefer and Warren 2004) or the octree rules of Ju et al.; B joins at the cell
  boundary, where the coarse side has one vertex per cell and the fine side `2^k` of them, so the faces on the boundary need a fan or a
  restricted refinement. This is the main risk and the reason B is "medium", not "small".
- **Exact self-intersection check.** `MeshOffset` checks the result against the input exactly (option A of [DC_INTERSECTION_FREE.md](DC_INTERSECTION_FREE.md), certified by Wang's criterion, and its option B, the envelope triangulation). Refined cells have
  smaller triangles and shorter edges; the check is local, so the cost follows the triangle count, but the covered-triangle rule of the uniform grid (Wang's criterion, section 3.2 there) has to be re-derived for mixed sizes.
- **Scale-free bit identity.** The refinement must depend on the cell only through powers of two (the criterion above does: `α` is an angle, the loss target a
  fraction of `d`), so that the `Similarity.All()` invariance test keeps its bit-identical contract.
- **Certificate.** The band certificate assumes the distance error of one node bound. Refined nodes are evaluated by the same code, so the bound holds per node; the
  one-sided limit (the other side is measured, not proven) stays and is not fixed by refinement.
- **Determinism and parallelism.** The flagged-cell list has to be built in a fixed order (sorted by cell index) if the refinement is parallel; this adds a parallel path and its determinism test.

## 6. Recommendation and owner choices

Recommendation, long-term first: **build B after the sparse band (#2624) has merged**, behind an option `RefineAcuteEdges` that is **off by default** (so no default
or output change is needed, and the owner can turn it on later after the corpus numbers), and **keep D until then**. Reasons: the band's hierarchy is the
only place where refinement is cheap, and refining before it exists would be built on the dense grid that is being replaced. Option A is the cleaner end state but repeats work that #2624
changes; C is the cheapest guarantee of containment but only hides the loss. The short-term argument (not the reason): C alone would fix the metamorphic check
today in one PR.

Owner choices: (1) B after #2624, option off by default (recommended) or C now; (2) the loss target (`d / 64` proposed) and the depth limit (3); prior art: adaptive distance fields stop at an error target (Frisken et al. 2000), so a target tied to `d` is the usual shape, and 3 levels is a cost cap chosen here; (3) whether `BandCertified` should also report refinement; prior art: none found, the band certificate is own work (design note 10).

Tests the build needs (CLAUDE.md): a star-prism closing whose cut is below the target at the default erosion cell with the option on (fails on master), the `Similarity.All()`
invariance test, a determinism test of the flagged-cell order, a closed/manifold check of the result, and a Thingi10K runner sweep for the cost of the option.
