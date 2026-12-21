# alpha-defaults-800: summary

Meshes with a row in all 1 configurations (A): **10 of 10**. Times are the benchmark's own (ms) unless marked wall (wall clock per process, from `wall.tsv`).

## Guarantees, timeouts and crashes

| config | rows | results | timeouts | crashes | closed | manifold | no self-intersection (exact) | valid | wrap not Success |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| A (defaults) | 10 | 10 | 0 | 0 | 10 | 10 | 10 | 10 | 0 |

A timeout is a row with `timeout_or_crash` and wall time at or above 400 s, a crash any other such row.

## Raw wrap: the derived bounds of the class doc

Meshes with the raw-wrap metrics in every configuration: 10. Below bound = triangles with a min angle below asin(min(offset, alpha - offset) / 2 alpha); separation = the smallest distance between two vertices of the triangulation; vertex distances to the input (AABB tree), all relative to the offset. Measured on MeshAlphaWrap's result, before the sharp-feature pass of B.

| config | meshes with a triangle below the bound | triangles below | min angle (min) | max angle (max) | vertex dist max (max) | vertex dist min (min) | separation (min) | raw closed + no bowties | manifold flips (sum) | raw triangles (sum) | wrap_ms (sum) | pipe_ms (sum) |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| A (defaults) | 1 | 4 | 0.514 | 178.48 | 1.000 | 1.0000 | 1.0187 | 10 | 436 | 4984012 | 127320 | 184119 |

## Time

| config | pipe_ms sum | pipe_ms median | repair_ms sum | repair_ms median | wrap_ms sum | wall sum (s) | wall median (s) |
|---|---:|---:|---:|---:|---:|---:|---:|
| A (defaults) | 184119 | 14528 | 220115 | 17843 | 127320 | 392 | 29.77 |

## Meshes above 20 s

Listed when the benchmark's own repair time (`repair_ms`) or pipeline time (`pipe_ms`) is above 20 s, or the wall clock of the process is (wall includes start-up and the warm-up).

- A (defaults): 7: 40118.stl, 860049.stl, 500097.stl, 222687.stl, 69261.stl, 100139.stl, 72326.stl

