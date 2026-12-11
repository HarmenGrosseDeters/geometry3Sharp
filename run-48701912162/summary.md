# alpha-defaults-800: summary

Meshes with a row in all 4 configurations (A, C, D, E): **850 of 850**. Times are the benchmark's own (ms) unless marked wall (wall clock per process, from `wall.tsv`).

## Guarantees, timeouts and crashes

| config | rows | results | timeouts | crashes | closed | manifold | no self-intersection (exact) | valid | wrap not Success |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| A (defaults) | 850 | 0 | 0 | 850 | 0 | 0 | 0 | 0 | 0 |
| C (budget 300k) | 850 | 0 | 0 | 850 | 0 | 0 | 0 | 0 | 0 |
| D (budget 300k, coarsening <= 1.5) | 850 | 0 | 0 | 850 | 0 | 0 | 0 | 0 | 0 |
| E (budget 300k, coarsening <= 1.2) | 850 | 0 | 0 | 850 | 0 | 0 | 0 | 0 | 0 |

A timeout is a row with `timeout_or_crash` and wall time at or above 400 s, a crash any other such row.

## C (budget 300k) against A

Meshes with a result in both: 0.

Guarantees lost against A (A had it, C (budget 300k) does not): closed 0, manifold 0, no_self_int 0, valid 0.

| metric | n | median ratio | worst ratio | range (min-max) | worse | better | identical |
|---|---:|---:|---:|---|---:|---:|---:|
| triangles | 0 | - | - | - | - | - | 0 |
| hausdorff_hi | 0 | - | - | - | 0 | 0 | 0 |
| p01 | 0 | - | - | - | 0 | 0 | 0 |
| min_angle | 0 | - | - | - | 0 | 0 | 0 |

Worse / better: Hausdorff bound (upper, relative to the diagonal) lower is better; p01 and min angle higher is better; triangles have no direction (their row counts only identical). Ratios are candidate / A (worst = largest Hausdorff ratio, smallest angle ratio).

Budget active (coarsening > 1): 0 meshes.

## D (budget 300k, coarsening <= 1.5) against A

Meshes with a result in both: 0.

Guarantees lost against A (A had it, D (budget 300k, coarsening <= 1.5) does not): closed 0, manifold 0, no_self_int 0, valid 0.

| metric | n | median ratio | worst ratio | range (min-max) | worse | better | identical |
|---|---:|---:|---:|---|---:|---:|---:|
| triangles | 0 | - | - | - | - | - | 0 |
| hausdorff_hi | 0 | - | - | - | 0 | 0 | 0 |
| p01 | 0 | - | - | - | 0 | 0 | 0 |
| min_angle | 0 | - | - | - | 0 | 0 | 0 |

Worse / better: Hausdorff bound (upper, relative to the diagonal) lower is better; p01 and min angle higher is better; triangles have no direction (their row counts only identical). Ratios are candidate / A (worst = largest Hausdorff ratio, smallest angle ratio).

Budget active (coarsening > 1): 0 meshes.

## E (budget 300k, coarsening <= 1.2) against A

Meshes with a result in both: 0.

Guarantees lost against A (A had it, E (budget 300k, coarsening <= 1.2) does not): closed 0, manifold 0, no_self_int 0, valid 0.

| metric | n | median ratio | worst ratio | range (min-max) | worse | better | identical |
|---|---:|---:|---:|---|---:|---:|---:|
| triangles | 0 | - | - | - | - | - | 0 |
| hausdorff_hi | 0 | - | - | - | 0 | 0 | 0 |
| p01 | 0 | - | - | - | 0 | 0 | 0 |
| min_angle | 0 | - | - | - | 0 | 0 | 0 |

Worse / better: Hausdorff bound (upper, relative to the diagonal) lower is better; p01 and min angle higher is better; triangles have no direction (their row counts only identical). Ratios are candidate / A (worst = largest Hausdorff ratio, smallest angle ratio).

Budget active (coarsening > 1): 0 meshes.

## Time

| config | pipe_ms sum | pipe_ms median | repair_ms sum | repair_ms median | wrap_ms sum | wall sum (s) | wall median (s) |
|---|---:|---:|---:|---:|---:|---:|---:|
| A (defaults) | - | - | - | - | - | 3800 | 3.65 |
| C (budget 300k) | - | - | - | - | - | 5795 | 5.88 |
| D (budget 300k, coarsening <= 1.5) | - | - | - | - | - | 2778 | 2.64 |
| E (budget 300k, coarsening <= 1.2) | - | - | - | - | - | 3146 | 3.34 |

## Meshes above 20 s

Listed when the benchmark's own repair time (`repair_ms`) or pipeline time (`pipe_ms`) is above 20 s, or the wall clock of the process is (wall includes start-up and the warm-up).

- A (defaults): 11: 461115.stl, 518091.stl, 518029.stl, 518090.stl, 518079.stl, 518089.stl, 518039.stl, 1255206.stl, 518088.stl, 59197.stl, 518032.stl
- C (budget 300k): 27: 461115.stl, 518093.stl, 518091.stl, 1097847.stl, 551021.stl, 693473.stl, 518029.stl, 518090.stl, 518079.stl, 518086.stl, 518089.stl, 518082.stl, 711199.stl, 518092.stl, 518039.stl, 1255206.stl, 518088.stl, 518095.stl, 518084.stl, 688367.stl, 79741.stl, 99267.stl, 59197.stl, 1172870.stl, 76477.stl, 221686.stl, 518032.stl
- D (budget 300k, coarsening <= 1.5): 2: 1255206.stl, 59197.stl
- E (budget 300k, coarsening <= 1.2): 3: 518039.stl, 1255206.stl, 59197.stl

