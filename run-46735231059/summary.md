# alpha-defaults-800: summary

Meshes with a row in all 1 configurations (A): **1 of 1**. Times are the benchmark's own (ms) unless marked wall (wall clock per process, from `wall.tsv`).

## Guarantees, timeouts and crashes

| config | rows | results | timeouts | crashes | closed | manifold | no self-intersection (exact) | valid | wrap not Success |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| A (defaults) | 1 | 1 | 0 | 0 | 0 | 0 | 1 | 1 | 1 |

A timeout is a row with `timeout_or_crash` and wall time at or above 400 s, a crash any other such row.

## Time

| config | pipe_ms sum | pipe_ms median | repair_ms sum | repair_ms median | wrap_ms sum | wall sum (s) | wall median (s) |
|---|---:|---:|---:|---:|---:|---:|---:|
| A (defaults) | 10 | 10 | 2330 | 2330 | 10 | 3 | 3.01 |

## Meshes above 20 s

Listed when the benchmark's own repair time (`repair_ms`) or pipeline time (`pipe_ms`) is above 20 s, or the wall clock of the process is (wall includes start-up and the warm-up).

- A (defaults): 0

