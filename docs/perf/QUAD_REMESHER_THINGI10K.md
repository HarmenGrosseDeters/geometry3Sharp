# QuadRemesher on Thingi10K (#2535)

Measurement of `QuadRemesher` (stage 2, default options) on 850 closed, clean Thingi10K models, stratified by size (120 under 2k triangles, 250 in 2-10k, 250 in 10-40k, 150 in 40-100k, 80 above; seed 20261210; ids in `benchmarks/MeshRepairBenchmark/cases/quad_thingi_list850.txt`). The target edge is relative to the bounding-box diagonal. Success is `Status == Success` with a closed, manifold result. The run is `BENCH_REPAIR=quad` of `MeshRepairBenchmark` on GitHub runners.

## Finding

| Target (of the diagonal) | Before | With the remeshed last run | Closed only by the new run |
|---|---|---|---|
| 0.04 | 119 of 850 (14.0 %) | 453 (53.3 %) | 334 |
| 0.02 | 154 of 850 (18.1 %) | 576 (67.8 %) | 422 |

- Failing results were torn (median 6-10 holes). A perfect hole fill would reach only about +7.5 points, as only 64 of 723 failures at 0.04 have the input's topology once the holes are capped.
- `PureQuads` closed 3.8 % (0.04), 92 % of its failures hit the budget. `PreserveCreases` closed 13.6 %. Neither helps.
- The cause is the input triangulation: long thin CAD triangles. The library's own gates always remesh inputs isotropically at half the target edge; `QuadRemesher` did not.
- The retry changes nothing that closed before: all 119 and 154 old successes are identical in faces, quads, vertices, irregular vertices, Euler characteristic and the corner and aspect percentiles, none lost, median time ratio 1.00. All gained results are closed, manifold and of the input's Euler characteristic (a handle lost by remeshing is refused).
- Remaining failures: high genus (genus 0 about 80 %, genus 4 and above about 20-35 %), thin handles and parts below the lattice.

## Reproduce

`BENCH_REPAIR=quad BENCH_QUAD_EDGE=0.04` (also `BENCH_QUAD_RETRY=0` for the old behaviour, `BENCH_QUAD_PURE`, `BENCH_QUAD_CREASE`) in `benchmarks/MeshRepairBenchmark`, see its README.
