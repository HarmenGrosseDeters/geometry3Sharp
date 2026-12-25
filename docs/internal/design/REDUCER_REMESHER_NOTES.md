# Reducer and Remesher: maintainer notes

Dead ends and traps that the code does not show, for [REDUCER_REMESHER_ALGORITHM.md](../../algorithms/REDUCER_REMESHER_ALGORITHM.md). Last checked at commit `919485da` (2026-12-24). The measurements were taken in December 2026 on earlier commits.

## Dead ends

- **Faster queue build** (Reducer): computing, scaling, sorting and inserting take about equal shares, so no one of them is worth tuning.
- **Parallel top-K pre-certification for `MaxDeviation`** ([REDUCER_SPECULATIVE_CERTIFICATION.md](https://github.com/HarmenGrosseDeters/geometry3Sharp/blob/f30fc4b172493fbbe0a9ee4e6cbbd556a96aa0eb/docs/internal/design/REDUCER_SPECULATIVE_CERTIFICATION.md)): built, slower, dropped.
- **A candidate-pair filter for the guarded remesh**: no class of pairs was at least 30 % of the work.
- **A guard against projecting onto the opposite side of a gap**: that was not the cause of filled gaps; collapses and smoothing were.
- **`PreventTargetNormalFlips` against rim folds** (#2404): the fold count fell, but it measured the guard's own rule, and crossings barely changed.
- **A guard at a split that looked only at normals**: no effect; the flat-ring test replaced it.
- **Keeping the guard region across passes**: slower, the crossings appear at new places.
- **Levers already tried or set aside**: `ScaleAwareCorners` (#2286), crease resampling ([REMESHER_CREASE_SLIVERS.md](https://github.com/HarmenGrosseDeters/geometry3Sharp/blob/f30fc4b172493fbbe0a9ee4e6cbbd556a96aa0eb/docs/internal/design/REMESHER_CREASE_SLIVERS.md)), sliver overshoot ([REMESH_SLIVER_OVERSHOOT.md](https://github.com/HarmenGrosseDeters/geometry3Sharp/blob/f30fc4b172493fbbe0a9ee4e6cbbd556a96aa0eb/docs/internal/design/REMESH_SLIVER_OVERSHOOT.md)), neighbour lists for the guard (#2669).

## Traps

- Profile timers cost as much as the cheap calls they time; measure the guard with them off.
- "Not clean" counts from a guard's own metric are circular; judge with an independent measure.
- `GuardWork` counts only edge operations, not smoothing and projection, and the count depends on the order of work.
- The two published costs of the safe preset (3.4 times median per model, 19 times total on large meshes) are different statistics on different sets.
- `apply_moves_without_intersections` pads boxes by an absolute amount; at coordinates around 1e10 it could miss touches (not tested).
