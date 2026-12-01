# alpha-defaults-800: summary

Meshes with a row in all 1 configurations (A): **800 of 800**. Times are the benchmark's own (ms) unless marked wall (wall clock per process, from `wall.tsv`).

## Guarantees, timeouts and crashes

| config | rows | results | timeouts | crashes | closed | manifold | no self-intersection (exact) | valid | wrap not Success |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| A (defaults) | 800 | 800 | 0 | 0 | 800 | 800 | 800 | 800 | 800 |

A timeout is a row with `timeout_or_crash` and wall time at or above 400 s, a crash any other such row.

## Time

| config | pipe_ms sum | pipe_ms median | repair_ms sum | repair_ms median | wrap_ms sum | wall sum (s) | wall median (s) |
|---|---:|---:|---:|---:|---:|---:|---:|
| A (defaults) | - | - | 787178 | 602 | - | 6282 | 6.20 |

## Meshes above 20 s

Listed when the benchmark's own repair time (`repair_ms`) or pipeline time (`pipe_ms`) is above 20 s, or the wall clock of the process is (wall includes start-up and the warm-up).

- A (defaults): 36: 37111.stl, 47878.stl, 49998.stl, 55928.stl, 59196.stl, 66112.stl, 69261.stl, 70057.stl, 72780.stl, 94900.stl, 111959.stl, 112825.stl, 114437.stl, 196124.stl, 233335.stl, 255241.stl, 270401.stl, 277710.stl, 318843.stl, 331803.stl, 366249.stl, 466329.stl, 472012.stl, 498456.stl, 548877.stl, 860049.stl, 1085685.stl, 1129818.stl, 1179045.stl, 1368068.stl, 1368069.stl, 1432740.stl, 1473393.stl, 1505033.stl, 1514905.stl, 1591710.stl

