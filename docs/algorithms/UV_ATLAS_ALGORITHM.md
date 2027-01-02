# UV atlas: how a mesh is unwrapped

How `UVAtlasGenerator` turns a 3D mesh into flat pieces in a square, for textures. Usage is in the [UV guide](../guides/geodesics-and-uv.md#uv-atlases--seams-uvatlasgenerator); traps are in [UV_ATLAS_NOTES.md](../internal/design/UV_ATLAS_NOTES.md).

## The problem

A texture is a flat image. To paint it onto a surface, every triangle needs a place in the image. Three wishes conflict: little **distortion** (triangles keep their shape and size), few **seams** (cuts where the surface is opened), and little wasted image. And no two triangles may overlap in the image.

A sphere cannot be flattened without distortion, whatever the cuts.

## The idea

First try to open each part with a few **cones**: points where all the curvature is collected, so that the rest of the surface becomes flat. Where that is not good enough, cut the part into **charts**, regions whose triangles face roughly the same way, and flatten each by itself. Split charts that are still bad. At the end pack the charts into the unit square.

## The steps (`Methods.Auto`, default)

For `Method = Methods.Auto` (`parameterization/UVAtlasGenerator.Auto.cs`, #4727), the pipeline builds flat faces whole and glues curved pieces along visible borders. `Charts`, `Cones` and `SingleChart` keep the steps below unchanged.

1. **Join for division.** Coincident corners (`-0.0` normalized to `+0.0`) are welded on a working copy; at non-manifold edges the flattest opposite-winding pair joins first. Original input vertex IDs are restored on `AtlasMesh` at the end.
2. **Whole flat faces.** Connected flat regions (dihedral `<= 0.1°`, plane deviation `<= 1°`, area `> 0.1 %` of total) are projected planarly as single charts, holes included (no slit). Flat regions above `1 %` area or with at least `50 %` sharp outline (`>= 30°`) are marked rigid.
3. **Curved rest (two starts).** When curved rest components exist, two isolated starts run in parallel from the same flat faces: (a) `Charts` segmentation with cone fallback, and (b) greedy normal-cone growth (`20°` half-angle, roundness weight `0.1`, parallel region flattening with fallback to `Charts`/unfolder). In `Auto`, a flattened piece also counts as outside the limits if the sum of its UV edge lengths exceeds `2 * sqrt(AreaScale)` times the sum of its 3D edge lengths (prevents drawn-out sliver pieces from shrinking the atlas). Each start runs step 4; when Start 2 first exceeds both `1,500,000` work and `1.5x` Start 1's total joining work, its seam score is compared once with Start 1's: if it is not strictly lower, Start 2 stops early and Start 1 is taken. Otherwise Start 2 is kept only if its seam score (hidden seams weighted `0.2`) is at least `3 %` lower, its over-limit area is no larger, and it does not exceed an explicit `ChartLimit` that Start 1 obeyed.
4. **Greedy gluing (two rounds).** Neighbouring charts are queued by shared visible border length (`> 1e-6 * sqrt(S)`). Round 1 uses `< 30°` and box-area growth factor `0.2`; Round 2 restarts on remaining pairs using `< 75°` and box-area growth factor `0.05` (edges `> 75°` stay borders). Round 1 uses deterministic pure look-ahead on disjoint queued pairs. Joining work is counted per start across both rounds at each pair's turn (`A + B` triangles per refit try, `0.1 * (A + B)` per `joinRigidCharts` call): above `3,000,000` refits stop while rigid joins continue, and above `6,000,000` joining ends with the current valid charts. Each pair tries a rigid least-squares placement along up to 3 border chains; otherwise it checks an early rigid least-squares outline bound (`1.5 * 0.2 * sh * sqrt(S)` box growth, or `> 1.2 * sqrt(S)` and `> 1.2 * 1.1x` long side) and flattens the union (`bffholes` then `bff`/`slim`), refusing before exact overlap testing if mean conformal `> 1.05`, mean area `> 0.1`, 99 %-area-weighted stretch quantile (`p99`) `> 1.5`, or `> 2 %` of rigid flat area stretches `> 1.02`, and afterwards if internal cut grows by `> 0.99 * sh`. Results are also refused if the long side exceeds `1.0 * sqrt(S)` and grows `> 1.1x`, or if minimum-box area grows past the round's factor times `sharedBorder * sqrt(S)`.
5. **Holdback cuts.** With `Pack = true`, charts with long side `> 1.0 * sqrt(S)` (or waste `> 5 %` when `<= 500` charts) are split by exact integer min-cut (Dinic max-flow) across midpoint bands (`0.35`, `0.40`, `0.47`). Trial packs run in parallel with an early `UsefulCoverage` bound (`best * 1.10`) and skip immediately when `best0 * 1.25 > (1 - 2 * Padding)^2`, keeping a step only for `> 10 %` coverage gain and keeping the sequence only for `>= 1.25x` total coverage.
6. **Pack, peel and fallback.** Charts are packed with fast bit-identical `UVPacker` (parallel chart preparation above 64 charts, parallel width search with early abort) and `UVOutlinePacker` (run-length skipping, lazy rotation, equal-outline resume, two-level parallel scale search; grid `192 -> 512` from 500 charts on). Any remaining stored-float rounding defects are peeled into single-triangle charts for up to 6 passes (reverted on double defects/overflow). If `Auto` does not reach `Success` (other than `InvalidInput`/`InvalidMesh`), `Methods.Charts` is tried as a fallback.

## The steps (`Charts`, `Cones`, `SingleChart`)

1. **Prepare.** Work on a copy scaled by a power of two; split bowtie vertices and inconsistently wound interior edges (edges whose two triangles traverse the edge in the same direction, recorded as seams and counted in `InconsistentWindingEdges`); find the connected components.
2. **Cones** (`Cones`). Solve for how much each vertex must stretch so that the surface becomes flat, make the worst vertex a cone, repeat until the stretch is small or 64 cones are placed (Ben-Chen et al. 2008; Springborn et al. 2008). Cut through the cones into one disc and flatten it.
3. **Charts.** Grow regions from seed triangles by how much their normals agree, keeping them compact (Cohen-Steiner et al. 2004; Julius et al. 2005). Add seeds while a triangle turns more than 50 degrees from its chart.
4. **Cut each chart into a disc.** A tree of shortest paths and a tree across the triangles leave exactly the loops that must be cut (Eppstein 2003; Erickson and Whittlesey 2005). Seams prefer sharp edges, where they show less.
5. **Flatten** with Boundary First Flattening (Sawhney and Crane 2017): choose what happens on the boundary, and two linear solves give an angle-preserving map with little area change.
6. **Split and retry.** A chart that overlaps itself, has turned-over triangles or exceeds the limits (area distortion 0.25, angle distortion 1.2) is split in two, while there are fewer than `MaxCharts` (1024). A folded or overlapping chart is first retried with SLIM. Where the split of a chart over 5,000 triangles that only overlaps itself takes fewer than one triangle in 500 off it and the large rest still overlaps, the chart is instead cut into the triangles nearer to one of two triangles far apart and the others. This needs a chart budget of its component of at least 256, less than a quarter of it used (#4205). One retry is skipped (#4205): once SLIM has failed on three charts along a line of splits, each overlapping without a folded triangle, a later chart of that kind with more than 20,000 triangles is retried only when it has at most half the triangles of the last one that failed. Failing means no map within the limits that is free of folds and overlaps. A chart that still overlaps at the end gets a map that cannot fold (SLIM, started from Tutte's embedding), so the atlas never overlaps.
7. **Second pass.** If the chart limit stopped the splitting and at most a quarter of a component is over the limits, the segmentation is redone with half the charts and the rest is spent on the worst ones. It replaces the first only if less surface is over the limits.
8. **Pack.** Each chart is scaled to its surface area, turned to its smallest rectangle and placed by the skyline rule (Jylänki 2010). The generator then also tries placing conservatively rasterized chart outlines (dilated by the Euclidean padding) on a coarse bitmask grid with proper 0/90/180/270 degree rotations, keeping that layout only if it strictly increases coverage with full padding and exact overlap checks passing (chart bounding boxes may overlap while the exact gap stays at least `Padding`).
9. **Check and fallback repair.** Overlaps and turned-over triangles are tested with exact predicates in both `double` and stored `float` UVs. In `Auto` and `Charts` modes, a chart that cannot be cut open, cannot be flattened injectively, or whose last-resort `slim`/`tutte` map stays squeezed above `1e6` mean conformal distortion is unfolded triangle by triangle (`UVGreedyUnfolder`, `Method == "unfold"`, counted in `UnfoldedChartCount`) while all other charts stay untouched. Double-precision overlaps, flips or collapsed non-degenerate triangles are repaired in up to 4 passes (single triangles on the final pass). Optional stored-float rounding repair runs in up to 2 passes only while `ChartCount < Max(MaxCharts, ComponentCount)` and is accepted only if `MaxCharts` holds, distortion and padding do not regress, `FloatRoundingDefects` strictly decreases, coverage stays at least 95 % of pre-repair coverage, and the summed 3D chart boundary outline stays within 1.10 times the pre-repair outline. If fallback unfolding exceeds `Max(MaxCharts, ComponentCount)`, status is `ChartLimitExceeded` (or `DistortionLimitExceeded` if charts also exceed distortion limits). Remaining `FloatRoundingDefects > 0` are named with their count in `Error`.

## What is guaranteed and what is not

| Claim | Status |
|---|---|
| With `Success`, `DistortionLimitExceeded` or `ChartLimitExceeded`: no overlaps and no turned-over triangles in the `double` UVs | checked exactly |
| The same for the `float` UVs stored in the mesh | optional bounded repair (up to 2 passes, `>= 95 %` coverage and `<= 1.10x` 3D outline kept, within `MaxCharts`); any remaining defects are counted in `FloatRoundingDefects` and named in `Error` |
| `Success`: every chart within the distortion limits and `ChartCount <= Max(MaxCharts, ComponentCount)` | checked |
| All charts within the limits | **not** guaranteed: status `DistortionLimitExceeded`, the atlas is still returned |
| Same packed UVs for every 2^k scale of the input | by construction and tested |
| Few seams, little wasted space | not guaranteed; `MaxCharts` is a limit, not a target |

`Failed` means no injective map was found (e.g. `SingleChart` or `Cones`), or the packer refused.

## Limits

- Triangles without area can make a chart impossible to flatten with BFF/SLIM/Tutte; they become point charts under the greedy unfolder.
- Some broken meshes cannot be cut into discs; their failing charts are unfolded triangle by triangle instead.
- Large meshes that need many charts take minutes. A part of 370,000 triangles whose cone attempt fails takes about 35 s on 4 cores.
- The second pass compares only the surface over the limits; seams, coverage and mean distortion can get worse.

## Measured

250 meshes from Thingi10K, October 2026, an older version with at most 128 charts ([UVAtlasBenchmark](../../benchmarks/UVAtlasBenchmark/README.md)):

| | |
|---|---|
| Success / limit exceeded / failed | 159 / 79 / 12 |
| atlases with overlaps or turned-over triangles | 0 |
| time, median / 90th percentile / worst | 2.6 s / 21 s / 148 s |
| share of the square used, median | 0.46 |

These numbers are older than the current chart limit of 1024 and the large-mesh changes; they have not been re-run.

## Prior art

R. Sawhney and K. Crane, *Boundary First Flattening*, ACM TOG 2017; M. Ben-Chen, C. Gotsman and G. Bunin, *Conformal flattening by curvature prescription and metric scaling*, 2008; D. Cohen-Steiner, P. Alliez and M. Desbrun, *Variational shape approximation*, 2004; D. Julius, V. Kraevoy and A. Sheffer, *D-Charts*, 2005; M. Rabinovich et al., *Scalable locally injective mappings*, 2017. The comparison tool is [xatlas](https://github.com/jpcy/xatlas), run as a black box. Everything was written from the papers; see [sources](../sources/geodesics-and-parameterization.md).
