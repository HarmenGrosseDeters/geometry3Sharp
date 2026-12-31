# How `MeshOffset` works

A short paper on the offset of a closed mesh. Usage and options are in [the guide](../guides/contouring-and-offsets.md); traps and dead ends for maintainers are in [MESH_OFFSET_NOTES.md](../internal/design/MESH_OFFSET_NOTES.md). The code is `mesh_ops/MeshOffset*.cs` and `mesh_generators/DualContouring*.cs`.

## The problem

Given a closed mesh and a distance `d`, build the surface at distance `|d|` outside it (`d` positive) or inside it (`d` negative). Moving each vertex along its normal does not work: the moved faces cross each other in concave places, gaps open at convex edges, and thin parts turn inside out. The offset surface is better described as a set. Let `sd(x)` be the distance from `x` to the mesh, positive outside. The offset solid is every point with `sd(x) <= d`, and the wanted surface is its boundary. It is round at convex edges, has sharp creases where two offset sheets meet, and can have fewer or more parts than the input.

## The idea

Sample the field `F = d - sd` on a regular grid and contour `F = 0` with dual contouring, which keeps creases sharp. Then do not trust the grid. Check the finished triangles against the input again: at every point of the result the signed distance must be near `d`, and every point of the offset surface must be near the result. Report what could not be proven, and refine there.

## The steps

```
check      closed, outward, no overlapping itself; copy scaled by a power of two
grid       distances and signs at the nodes; only the band near the offset if the grid is large
contour    dual contouring of F = d - sd                      closed, manifold triangles
band       prove: sd is near d on every point of the result
missing    prove: every point of the offset is near the result; refine where not
way back   undo scaling and shift; repeat with another grid if rounding broke something
```

**1. Input.** The mesh must be closed, face outward and not overlap itself: the winding number is 0 or 1 everywhere, so that "inside" is well defined. Parts that only touch, cavities and separate parts are accepted. The work runs on a copy scaled by a power of two to size about one, and shifted near the origin if the input is far from it (more than 16 sizes), so that the unit does not change the rounding, and the position does not for inputs that are shifted (nearer ones are computed where they are).

**2. Grid.** The cell is `RelativeCellSize * |d|`, a quarter of the distance by default and at most half. Each node gets the distance to the nearest triangle. The sign comes from an exact ray-crossing test, done once per connected region of nodes away from the input and spread to the neighbours. Cells with a sign change are the candidates. Where the full grid would be large (more than 4 million nodes) or too large (`MaxGridNodes`), only the nodes near the offset are stored: a box of half-diagonal `R` around `c` can hold the surface only if `|u(c) - |d|| <= R`, with `u` the unsigned distance, because `u` cannot change faster than the position. Both ways give the same mesh.

**3. Parts between the nodes.** An inset can leave a part thinner than a cell, with no node inside. So "no surface found" is not yet "empty". `Empty` is reported only when the node distances prove it, or a search on shrinking cubes proves that no point of the input lies deeper than `|d|`. Otherwise the grid is halved (up to `MaxCellRefinements` times), then tried once at a quarter of the last cell, and if that decides nothing the status is `NotResolved` with a suggested cell size.

**4. Contour** (dual contouring, Ju et al. 2002). For every grid edge where the sign changes, find the point on it at distance `|d|` (bracketed regula falsi) and the surface normal there (the direction from the nearest input point). Each cell gets one vertex per surface sheet passing through it (Schaefer et al. 2007), placed where it best fits the tangent planes of those points; this puts vertices on creases. Each sign-changing edge gives one polygon between the cells around it. Extra vertices on faces and edges keep the mesh manifold where neighbouring cells are ambiguous (Ju and Udeshi 2006), the diagonal of a quad is chosen so that triangles stay near their grid edge (Wang's criterion), and the remaining triangles are tested exactly for crossings, moving vertices for up to ten rounds; crossings that remain are reported.

**5. Band proof.** For each result triangle, take its centre `c` and the radius `r` that holds the triangle. `sd` changes no faster than the position, so on the triangle it lies within `r` of `sd(c)`. `sd(c)` is computed with certified error bounds. A triangle whose bound is above the tolerance is split into four for the test (the mesh is not changed), up to six times. The largest bound is `BandDeviation`. This step bounds `|sd(x) - d|` on the result. It is not the distance to the offset surface: in a gap slightly narrower than `2 |d|` the value can be right where no offset surface is. The proof needs a closed input: on an open one the sign of `sd` jumps in free space. `CertifyBand` runs the same proof for any surface and refuses an open input.

Splitting alone needs pieces smaller than the tolerance everywhere, so half the tolerance would mean four times the pieces. Where the centre is good and only `r` is too large, the piece is therefore bounded as a whole. From above: the distance to one input triangle is a convex function, so on the piece it is largest at a corner. From below: for any direction `v`, the gap between the piece and an input triangle along `v` is a lower bound of their distance; a few steps of Gilbert's method choose good directions. Both are exact where the piece lies parallel over an input triangle, so there one piece is enough at any tolerance. A piece that is still too far off is split as before.

**6. Missing surface.** The other direction needs its own proof, because a thin part or gap without a grid node leaves no trace in the result. Every point of the offset surface is `|d|` away from a face, an edge or a vertex of the input, along its normals. So the shifted faces, the arcs around the edges and the sphere parts at the vertices contain the whole offset surface. They are cut into patches. Each patch is either proven near the result, or proven to hold no offset surface (the input is too near), or found missing, or split further. What stays undecided counts into `MissingBound`.

A patch is near the result when a ball around it is, or, for a tolerance below 0.45 cells, when one triangle of the result is near to all of its corners: the distance to one triangle is convex, so over the flat hull of the corners it is largest at one of them, and the bulge of the patch out of that hull is added. The ball alone needs patches smaller than the tolerance even where the result is exactly right, so half the tolerance took four times the work.

Where surface is missing (`RefineMissingSurface`, on by default), the cells around it are contoured again in steps, each at half the cell of the step before, down to a sixty-fourth. A step cuts only the cells around what the step before still misses, so a wide thin sheet that a half cell shows is not cut again because its rim needs an eighth. The new part lies inside the finer cells of the step before (six of its own cells from their border, else the earlier step is made wider) and is joined to the rest. A refined result is kept only if it is still closed and manifold, no less clean, not farther off, and less incomplete; a step that is not kept still serves as the start of the next. Where the steps do not fit or meet the node limit, rounds that cut the whole region again follow; far from the origin also where the triangles of the steps cross after the way back. The work is limited (`MaxMissingRefineCells`, counted in cells; the distances of the certificate and the patches of the check have a limit of their own, 512 distances or 128 patches for each of these cells, so the same input gives the same result on every machine).

**7. Way back.** The result is shifted and scaled back. Scaling by a power of two is exact; the shift rounds each coordinate once, and that error is added to the bounds. If the rounding made triangles cross or become degenerate, the contour is made again with the grid shifted differently, four attempts in all (a degenerate triangle also starts one near the origin). If none is free, the first result is returned with the flag false.

**A second run.** Where the result is still not certified, the whole offset is computed again at half the cell (`FallbackToFinerCell`, on by default). It replaces the first result if it is certified, or if the farthest missing part is at most half as far. The repair suits a single thin part; where nearly every wall is thin, its first step alone exceeds the work limit, and half the cell sees the walls at once.

**Options**, off by default: `RefineUncertified` refines where the band proof failed (only the cells around the failure are contoured, joined and checked again where that is possible; the triangles are those of a whole grid, in another order); `AllowCoarserCell` computes once more with the coarsest cell when the grid was too large; `ExtraCertifyDepth` splits more in the band proof; `EarlyRefusalVolThicknessFactor` returns `NotResolved` before any grid for insets deep against the thickness, a heuristic that proves nothing.

## What is guaranteed and what is not

**Guaranteed on `Success`** (and on `LargePartMissing`, where a part is known to be missing farther than `|d|` from the result). The result is closed and manifold. `BandDeviation` is a proven bound on `|sd(x) - d|` over all of its points. `MissingBound`, if the check ran, is a proven bound on how far any point of the offset surface is from the result, except very thin parts (below). `SelfIntersectionFree` says whether the mesh has no crossings and no degenerate triangles. `SurfaceComplete` says that `MissingBound` is within the tolerance. `BandCertified` means `BandDeviation`, `SurfaceComplete` and `SelfIntersectionFree` all hold, with the tolerance half a cell by default; with `CheckMissingSurface` off it is always false. The same input gives the same result with one thread or many, and scaling by 2^k scales it exactly. The one exception is memory: where it runs out, the call falls back to the result it already had (`RefineRejectReason`, `FinerCellStatus`), so a smaller machine can get less.

**Not guaranteed.**

- `BandCertified` on every result. `Success` without it is a clean mesh with a known error or a known gap; read the flags.
- Topology. Handles or parts smaller than a cell can be merged or lost; only the distances are proven.
- Parts thinner than about 0.02 cells, such as the last bit of a wedge's tip. They are counted separately (`MissingThinPoints`, `MissingThinDistance`). Where such a part is farther than about a cell from the result, such as a thin sheet, `SurfaceComplete` and `BandCertified` are false; only nearer ones, such as the end of a tip, leave them true. A wall of exactly `2 |d|` leaves nothing.
- Triangle quality, and a running time.

## Limits

- The result has about 2 to 3 × area / cell² triangles; half the cell costs up to about four times the time and memory.
- Grids beyond the node limits end as `GridTooLarge`.
- A far-from-origin result is the near-origin one, translated; it cannot be more precise than the coordinates there.
- There is no mitred (sharp-cornered) mode. [`MeshMiteredOffset`](MITERED_OFFSET_ALGORITHM.md) is a separate operation.

## Measured

| Question | Result | Source |
|---|---|---|
| Results that lack surface, on 100 random Thingi10K models (505 offsets, insets and outward) | 214 lack surface without the repair; with it 177 of them are complete at the default limit, 209 with no limit | #2623, comment 8017845866, 2026-12-24 |
| Time of the repair, same runs | at the default limit +7 % in total, longest repair 18 s; with no limit +24 %, longest 153 s | same |
| Within the band with `RefineUncertified` and `FallbackToFinerCell` | 79 % to 98 % on 300 models (not counting missing surface) | [guide](../guides/contouring-and-offsets.md), PR 2995 |
| Speed against OpenVDB at the same cell, two generated shapes (box, bumpy sphere), 2 to 3 million triangles, 4 cores | about 20 to 29 s against about 3 s | #3201, comment 7938513231, 2026-12-22 |

The OpenVDB figure is older than later speed-ups. OpenVDB proves no band.

## Prior art

- T. Ju, F. Losasso, S. Schaefer, J. Warren, *Dual Contouring of Hermite Data*, 2002.
- S. Schaefer, T. Ju, J. Warren, *Manifold Dual Contouring*, 2007.
- D. Zint, N. Maruani, M. Rouxel-Labbé, P. Alliez, *Feature-Preserving Offset Mesh Generation from Topology-Adapted Octrees*, 2023: offsets on a refined octree. Their refinement by cells is used here; the choice of cells by proven patches is not from the paper.

Further sources are in [docs/SOURCES.md](../SOURCES.md).

**Names**: `MeshOffset.compute_attempts`, `compute_once`, `OverlapsItself`, `build_sparse_band`, `no_point_deeper_than`, `NodesExcludeAPart`, `DualContouring`, `hermite`, `band_deviation`, `triangle_deviation`, `cover_offset`, `repair_graded`, `graded_step`, `refine_missing`, `refine_local`, `refine_tips`, `refine_uncertified`, `way_back`.
