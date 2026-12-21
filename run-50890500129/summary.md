# alpha-defaults-800: summary

Meshes with a row in all 4 configurations (A, B, C, D): **9 of 9**. Times are the benchmark's own (ms) unless marked wall (wall clock per process, from `wall.tsv`).

## Guarantees, timeouts and crashes

| config | rows | results | timeouts | crashes | closed | manifold | no self-intersection (exact) | valid | wrap not Success |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| A (defaults) | 9 | 9 | 0 | 0 | 9 | 9 | 9 | 9 | 0 |
| B (features) | 9 | 9 | 0 | 0 | 9 | 9 | 9 | 9 | 0 |
| C (budget 300k) | 9 | 9 | 0 | 0 | 9 | 9 | 9 | 9 | 0 |
| D (budget 300k, coarsening <= 1.5) | 9 | 9 | 0 | 0 | 9 | 9 | 9 | 9 | 0 |

A timeout is a row with `timeout_or_crash` and wall time at or above 400 s, a crash any other such row.

## B (features) against A

Meshes with a result in both: 9.

Guarantees lost against A (A had it, B (features) does not): closed 0, manifold 0, no_self_int 0, valid 0.

| metric | n | median ratio | worst ratio | range (min-max) | worse | better | identical |
|---|---:|---:|---:|---|---:|---:|---:|
| triangles | 9 | 1.0000 | - | 1.0000-1.0000 | - | - | 9 |
| hausdorff_hi | 9 | 1.0000 | 1.0000 | 1.0000-1.0000 | 0 | 0 | 9 |
| p01 | 9 | 1.0000 | 1.0000 | 1.0000-1.0000 | 0 | 0 | 9 |
| min_angle | 9 | 1.0000 | 1.0000 | 1.0000-1.0000 | 0 | 0 | 9 |

Worse / better: Hausdorff bound (upper, relative to the diagonal) lower is better; p01 and min angle higher is better; triangles have no direction (their row counts only identical). Ratios are candidate / A (worst = largest Hausdorff ratio, smallest angle ratio).

Sharp-feature pass changed something (features not 0/0/0/0/0): 0 meshes.

## C (budget 300k) against A

Meshes with a result in both: 9.

Guarantees lost against A (A had it, C (budget 300k) does not): closed 0, manifold 0, no_self_int 0, valid 0.

| metric | n | median ratio | worst ratio | range (min-max) | worse | better | identical |
|---|---:|---:|---:|---|---:|---:|---:|
| triangles | 9 | 1.0000 | - | 1.0000-1.0000 | - | - | 9 |
| hausdorff_hi | 9 | 1.0000 | 1.0000 | 1.0000-1.0000 | 0 | 0 | 9 |
| p01 | 9 | 1.0000 | 1.0000 | 1.0000-1.0000 | 0 | 0 | 9 |
| min_angle | 9 | 1.0000 | 1.0000 | 1.0000-1.0000 | 0 | 0 | 9 |

Worse / better: Hausdorff bound (upper, relative to the diagonal) lower is better; p01 and min angle higher is better; triangles have no direction (their row counts only identical). Ratios are candidate / A (worst = largest Hausdorff ratio, smallest angle ratio).

Budget active (coarsening > 1): 0 meshes.

## D (budget 300k, coarsening <= 1.5) against A

Meshes with a result in both: 9.

Guarantees lost against A (A had it, D (budget 300k, coarsening <= 1.5) does not): closed 0, manifold 0, no_self_int 0, valid 0.

| metric | n | median ratio | worst ratio | range (min-max) | worse | better | identical |
|---|---:|---:|---:|---|---:|---:|---:|
| triangles | 9 | 1.0000 | - | 1.0000-1.0000 | - | - | 9 |
| hausdorff_hi | 9 | 1.0000 | 1.0000 | 1.0000-1.0000 | 0 | 0 | 9 |
| p01 | 9 | 1.0000 | 1.0000 | 1.0000-1.0000 | 0 | 0 | 9 |
| min_angle | 9 | 1.0000 | 1.0000 | 1.0000-1.0000 | 0 | 0 | 9 |

Worse / better: Hausdorff bound (upper, relative to the diagonal) lower is better; p01 and min angle higher is better; triangles have no direction (their row counts only identical). Ratios are candidate / A (worst = largest Hausdorff ratio, smallest angle ratio).

Budget active (coarsening > 1): 0 meshes.

## Raw wrap: the derived bounds of the class doc

Meshes with the raw-wrap metrics in every configuration: 9. Below bound = triangles with a min angle below asin(min(offset, alpha - offset) / 2 alpha); separation = the smallest distance between two vertices of the triangulation; vertex distances to the input (AABB tree), all relative to the offset. Measured on MeshAlphaWrap's result, before the sharp-feature pass of B.

| config | meshes with a triangle below the bound | triangles below | min angle (min) | max angle (max) | vertex dist max (max) | vertex dist min (min) | separation (min) | raw closed + no bowties | manifold flips (sum) | raw triangles (sum) | wrap_ms (sum) | pipe_ms (sum) |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| A (defaults) | 1 | 4 | 0.514 | 178.48 | 1.000 | 1.0000 | 1.0187 | 9 | 437 | 3946628 | 110184 | 158034 |
| B (features) | 1 | 4 | 0.514 | 178.48 | 1.000 | 1.0000 | 1.0187 | 9 | 437 | 3946628 | 202391 | 272926 |
| C (budget 300k) | 1 | 4 | 0.514 | 178.48 | 1.000 | 1.0000 | 1.0187 | 9 | 437 | 3946628 | 123883 | 175767 |
| D (budget 300k, coarsening <= 1.5) | 1 | 4 | 0.514 | 178.48 | 1.000 | 1.0000 | 1.0187 | 9 | 437 | 3946628 | 96568 | 143598 |

### B (features) against A, per mesh (0 meshes differ in the count below the bound or in clean; fewer below: 0)

All meshes: `raw_bounds_per_mesh.tsv` next to this summary.

| mesh | below A / B | min angle A / B | vertex dist max A / B | separation A / B | clean A / B | raw tris A / B | wrap_ms A / B |
|---|---|---|---|---|---|---|---|

### C (budget 300k) against A, per mesh (0 meshes differ in the count below the bound or in clean; fewer below: 0)

All meshes: `raw_bounds_per_mesh.tsv` next to this summary.

| mesh | below A / C | min angle A / C | vertex dist max A / C | separation A / C | clean A / C | raw tris A / C | wrap_ms A / C |
|---|---|---|---|---|---|---|---|

### D (budget 300k, coarsening <= 1.5) against A, per mesh (0 meshes differ in the count below the bound or in clean; fewer below: 0)

All meshes: `raw_bounds_per_mesh.tsv` next to this summary.

| mesh | below A / D | min angle A / D | vertex dist max A / D | separation A / D | clean A / D | raw tris A / D | wrap_ms A / D |
|---|---|---|---|---|---|---|---|

## Time

| config | pipe_ms sum | pipe_ms median | repair_ms sum | repair_ms median | wrap_ms sum | wall sum (s) | wall median (s) |
|---|---:|---:|---:|---:|---:|---:|---:|
| A (defaults) | 158034 | 8735 | 188918 | 11896 | 110184 | 309 | 20.19 |
| B (features) | 272926 | 10611 | 301940 | 13510 | 202391 | 421 | 21.69 |
| C (budget 300k) | 175767 | 7780 | 204300 | 10752 | 123883 | 323 | 18.99 |
| D (budget 300k, coarsening <= 1.5) | 143598 | 6738 | 218354 | 13490 | 96568 | 337 | 21.72 |

B (features) pipe_ms sum / A: 1.727.

C (budget 300k) pipe_ms sum / A: 1.112.

D (budget 300k, coarsening <= 1.5) pipe_ms sum / A: 0.909.

## Meshes above 20 s

Listed when the benchmark's own repair time (`repair_ms`) or pipeline time (`pipe_ms`) is above 20 s, or the wall clock of the process is (wall includes start-up and the warm-up).

- A (defaults): 5: 40118.stl, 222695.stl, 860049.stl, 500097.stl, 229958.stl
- B (features): 6: 101952.stl, 40118.stl, 222695.stl, 860049.stl, 500097.stl, 229958.stl
- C (budget 300k): 4: 40118.stl, 222695.stl, 860049.stl, 500097.stl
- D (budget 300k, coarsening <= 1.5): 5: 40118.stl, 222695.stl, 860049.stl, 500097.stl, 229958.stl

