# alpha-defaults-800: summary

Meshes with a row in all 2 configurations (A, H): **800 of 800**. Times are the benchmark's own (ms) unless marked wall (wall clock per process, from `wall.tsv`).

## Guarantees, timeouts and crashes

| config | rows | results | timeouts | crashes | closed | manifold | no self-intersection (exact) | valid | wrap not Success |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| A (defaults) | 800 | 800 | 0 | 0 | 800 | 800 | 800 | 800 | 800 |
| H (LocalizedReplay) | 800 | 800 | 0 | 0 | 800 | 800 | 800 | 800 | 800 |

A timeout is a row with `timeout_or_crash` and wall time at or above 400 s, a crash any other such row.

## H (LocalizedReplay) against A

Meshes with a result in both: 800.

Guarantees lost against A (A had it, H (LocalizedReplay) does not): closed 0, manifold 0, no_self_int 0, valid 0.

| metric | n | median ratio | worst ratio | range (min-max) | worse | better | identical |
|---|---:|---:|---:|---|---:|---:|---:|
| triangles | 800 | 1.0000 | - | 0.9978-1.0000 | - | - | 799 |
| hausdorff_hi | 800 | 1.0000 | 1.0000 | 0.9999-1.0000 | 0 | 1 | 799 |
| p01 | 800 | 1.0000 | 0.9991 | 0.9991-1.0000 | 1 | 0 | 799 |
| min_angle | 800 | 1.0000 | 1.0000 | 1.0000-1.0000 | 0 | 0 | 800 |

Worse / better: Hausdorff bound (upper, relative to the diagonal) lower is better; p01 and min angle higher is better; triangles have no direction (their row counts only identical). Ratios are candidate / A (worst = largest Hausdorff ratio, smallest angle ratio).

## Time

| config | pipe_ms sum | pipe_ms median | repair_ms sum | repair_ms median | wrap_ms sum | wall sum (s) | wall median (s) |
|---|---:|---:|---:|---:|---:|---:|---:|
| A (defaults) | - | - | 798537 | 584 | - | 6356 | 6.02 |
| H (LocalizedReplay) | - | - | 795833 | 590 | - | 6354 | 6.05 |

## Meshes above 20 s

Listed when the benchmark's own repair time (`repair_ms`) or pipeline time (`pipe_ms`) is above 20 s, or the wall clock of the process is (wall includes start-up and the warm-up).

- A (defaults): 38: 37788.stl, 40118.stl, 55928.stl, 59196.stl, 64891.stl, 69261.stl, 72087.stl, 72780.stl, 75988.stl, 77319.stl, 91280.stl, 94900.stl, 95763.stl, 97859.stl, 106327.stl, 111959.stl, 112825.stl, 114437.stl, 124185.stl, 233335.stl, 255241.stl, 270401.stl, 318843.stl, 366249.stl, 466329.stl, 498456.stl, 860049.stl, 1053378.stl, 1085685.stl, 1179045.stl, 1368068.stl, 1368069.stl, 1368076.stl, 1432740.stl, 1473393.stl, 1505033.stl, 1514502.stl, 1514905.stl
- H (LocalizedReplay): 38: 37788.stl, 40118.stl, 55928.stl, 59196.stl, 64891.stl, 69261.stl, 72087.stl, 72780.stl, 75988.stl, 77319.stl, 91280.stl, 94900.stl, 95763.stl, 97859.stl, 106327.stl, 111959.stl, 112825.stl, 114437.stl, 124185.stl, 233335.stl, 255241.stl, 270401.stl, 318843.stl, 366249.stl, 466329.stl, 498456.stl, 860049.stl, 1053378.stl, 1085685.stl, 1179045.stl, 1368068.stl, 1368069.stl, 1368076.stl, 1432740.stl, 1473393.stl, 1505033.stl, 1514502.stl, 1514905.stl

