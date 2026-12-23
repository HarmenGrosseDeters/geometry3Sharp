# Remesher default `MinTriangleQuality` 0.2 (#2664, 2026-12-12)

Real-data diagnosis on Thingi10K models (GitHub runners, `benchmarks/RealDataModulesThingi`, module `remesh`): the CLI recipe (projection onto the input, creases 30 degrees, smoothing 0.5, 10 passes, target max(mean edge, diagonal / 120)) on clean closed models, 200 models of up to 30000 triangles for the table, 137 models of up to 60000 for the times. "Clean" is `MeshRobustRepair.NotCleanReason` empty; degenerate means a triangle below 1e-12 diagonal squared.

| setting | degenerate triangles | self-intersections | not clean | time per model, median (p90), against the default |
|---|---|---|---|---|
| `MinTriangleQuality` 0 (the old default) | 75 % | 97 % | 97 % | 1 |
| `MinTriangleQuality` 0.2 (the new default) | 0 % | 41 % | 41 % | 1.6x (2.1x) |
| `PreventSelfIntersections` only | 32 % | 0 % | 32 % | 5.5x (9.9x) |
| both (`ApplySafePreset`) | 0.5 % (1 of 200) | 0 % | 0.5 % | 3.4x (5.6x) |

Cause of the degenerate triangles with 0: collapses next to constrained crease or corner vertices (97 % of the operation events), then smoothing and projection moves; the guards for them (`collapse_creates_flat`, `move_degrades`, the projection floor) run only with `MinTriangleQuality > 0` or `PreventNormalFlips`. Refusing only the flat collapses is not enough (64 % of models stay degenerate). Self-intersections start in any stage; only `PreventSelfIntersections` removes them. The residual 0.5 % of the safe preset are splits and flips on edges with both ends on a crease curve.

The self-intersection guard adds about 1.8x on top of the quality guard (summed stage times of 137 models: the extra over the quality-only run is 62 % edge operations, 20 % smoothing, 18 % projection); the filter levers are closed in [REMESHER_PHASE2_MEASURED.md](REMESHER_PHASE2_MEASURED.md).

Prior art (documentation only): the pmp-library remeshing page and the CGAL `isotropic_remeshing` reference state no guarantee against self-intersections or degenerate triangles.

Re-measure after merge: the real-data remesh run (default recipe, expect 0 degenerate) and the quad success rate (`QuadRemesher` keeps 0 explicitly, so no change is expected).

## GuardedRemesh: the guard only where needed (#2664, option C, #2728)

Real-data runs (GitHub runners, `benchmarks/RealDataModulesThingi`, module `remesh`, 3129 Thingi10K models at the CLI recipe, 1x target; modes rotated per model, untimed warm-up on the model, `DOTNET_TieredCompilation=0`; runs 49152036646 and 49168264521, ABC 49168266921):

| mode | clean | models over 20 s |
|---|---|---|
| guard off (`PreventSelfIntersections` false) | 56.8 % | - |
| guard always on | 99.3 % | 38 |
| rerun only for a crossing, no limit | 99.4 % | 35 |
| rerun, size limit 25k / 40k / 60k triangles | 96.2 / 97.8 / 98.7 % | 7 / 13 / 21 |
| rerun, work budget 90th / 95th / 98th percentile | 95.5 / 97.5 / 98.7 % | 1 / 2 / 26 |

At a 2x edge length the rerun gives 99.1 % clean and no model over 20 s (guard always on: 99.3 %). On 382 ABC models the guard-off run is clean in 99.0 %, always on 100 %, the rerun 99.7 to 100 % at 0.26x the time of always on; none took over 6 s. No clean unguarded result became unclean; repeated runs were bit-identical on 791 models. `DefaultMaxRerunWork` (19416710 exact pair tests, `Remesher.GuardWork`) is the 95th percentile of the reruns on this corpus.

Validation of the real budgeted mode (run 49193538852, 128 models): all 128 statuses equal the simulation (68 `RerunBudgetExceeded`, 60 `GuardedRerun`), no determinism defect; stopped reruns end at the budget plus at most 0.1 %, and 7 of the 68 took 20 to 26 s (the time outside the count: the copies, two exact checks, the first run, and guarded smoothing and projection, about 40 % of the guard's extra time, which `GuardWork` does not count). The count is the same for the same input numbering; a remesher visits edges in id order, so another numbering is another remesh with another count (a reversed numbering gave 140 instead of 128 triangles). Within an operation the tests stop at the first crossing, which the grid reports in an order that follows the ids; counting every candidate removes that effect but raised the count by 39 % on the folded-tube test, so it would move the calibration (not done).

## Pass count (2026-12-15, #2664)

Run 49644564855 (86 clean Thingi10K models of up to 40k triangles, guarded default, target edge, canary ok): triangles below radius-ratio quality 0.01 after 10 / 15 / 20 / 30 passes: 1445 / 1146 / 1154 / 1154 (the input: 22835; pmp-library 3.0.0: 1120). Median time 1.00x / 1.48x / 2.44x / 3.08x of 10 passes; all 86 results clean in every variant. At 1.5x the target edge the gain is small (1273 / 1214 / 1216 / 1211) and one model is not clean in all variants. A stop when the count below 0.05 has not fallen for two passes ends after 5 passes and leaves 10686 (a bad rule). Measured once per model, models above 40k triangles not covered. `g3cli remesh` defaulted to 15 passes from then on (was 20), and to 7 since separate sweeps became the default (#2229).
