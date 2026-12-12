# Boolean gap to Manifold and CGAL: phase profile and lever status (2026-12-11)

Question (owner, 2026-12-11): after the many merged optimisations, where does an ordinary exact boolean spend its time against Manifold, and which levers are new, retried or dropped? Measured with the manual workflow `boolean-trace.yml` (a stride sample of `thingi-pairs`, `profile --repeat 3 --median`, `dotnet-trace` sampled thread time) on GitHub runners with 4 cores, SafeRounding on. Runs 48833085340 (24 pairs 1k-100k triangles, 12 pairs 100k-1M, union and difference) and 48837987625 (60 and 20 pairs, with the rounding step timers of a measurement branch). Rows hold ids, times and shares only.

## 1. Phases (median over operations)

| phase | 1k-100k: ms | share | 100k-1M: ms | share |
|---|---:|---:|---:|---:|
| rounding | 46 | 40 % | 407 | 30 % |
| intersections (pairs 28 and 405 ms) | 47 | 29 % | 502 | 34 % |
| assembly (simplify 3 and 50 ms) | 16 | 11 % | 214 | 14 % |
| classification, merge, setup, input, triangulation | 20 | 20 % | 306 | 22 % |
| **sum** (Manifold: 34 and 428 ms) | **128** | | **1426** | |

Exact arithmetic is about 10 % of the CPU samples, GC pauses 2-4 % of the time, allocation about 3.1 kB per result triangle. The gap to Manifold is passes over all triangles, as in [BOOLEAN_PHASE_BOUNDS](BOOLEAN_PHASE_BOUNDS.md) section 6.

## 2. Inside the rounding (run 48837987625, share of the rounding, median)

| step | 1k-100k | 100k-1M |
|---|---:|---:|
| first pair search | 30 % | 28 % |
| first tree over all triangles | 13 % | 11 % |
| component scales | 6 % | 4 % |
| volume before and after | 8 % | 6 % |
| position map | 3 % | 6 % |
| anchors, boundary, finite and range scans, exact flags, degenerate | 14 % | 15 % |
| passes, tiny components | 0 % | 14 % |

## 3. Levers: new, retried, dropped

| lever | status | note |
|---|---|---|
| Local first search on the boolean path (R2/R6) | **retried** | #1322 (first search without a tree of all triangles) was closed unmerged and #1323 measured it as not worth it, before `intersecting_pairs_local` (#2431) existed for the repair path. Enabling that path for the boolean's exact triangles is now a few lines. In-process A/B on 40 operations: union -7 %, difference -3 % (geometric mean), all hashes equal. |
| Separating axes in the first search (#1429) | done | merged |
| Split-clipped boxes, k-DOP, median-split tree | dropped | lost end to end ([ROUNDING_COST_2026-11](../research/ROUNDING_COST_2026-11.md) 5.4) |
| Tiny-components loop, parallel volume sums, lazy measurement (R1, R5, #843, #1782, #2427) | done | merged |
| Setup scans in parallel blocks (R3) | **new**, in review | Triangle bounds, exact flags with the list of non-exact triangles, and the volume sums (from two blocks) run per block of triangle ids and join in block order, so every result is that of the serial scan, bit for bit. Estimated about -75 ms of 462 ms rounding on a 455k-triangle pair (an estimate from step timings, not measured end to end); the cross-reference A/B showed no significant difference. Fusing the finite, range and anchor passes was dropped by its upper bound (about -20 ms). |
| Pair search without topological neighbours, patch certificate (P1, P1b, #2311) | **built** (P1b; P1 alone is not sound without a certificate) | array-based exact build 0.03 to 0.19 µs per triangle against the 0.35 break-even; design: [SELF_JOIN_PATCH_CERTIFICATE](../design/SELF_JOIN_PATCH_CERTIFICATE.md); gain measured by the A/B run in the PR |
| Assembly order sorts only split pieces | open | about -65 ms of 214 ms on large pairs |
| Simplify per region (S2) | owner decision | changes the triangulation |

## Parallel setup scans in the rounding (R3, #2632)

The bounds of all triangles, the exact flags with the list of the non-exact triangles, and the volume sums run per block of 4096 triangle ids and join in block order, so each result is that of the serial scan, bit for bit (1120 runs identical to master in the exact review). Cross-reference A/B against master, 3 models, union and difference, 15 pairs each (run 48891813200): hashes equal 6/6, ratios 0.878 to 0.995, all ranges overlap, so no speed-up was measured (small models gain nothing). The estimate for a 455k-triangle pair, from step timings and not measured end to end, is about -75 ms of 462 ms rounding. Fusing the finite, range and anchor passes was dropped by its upper bound (about -20 ms, 1 % of the boolean).
