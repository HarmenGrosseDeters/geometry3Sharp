# QuadRemesher against Instant Meshes and QuadriFlow

Success = closed, manifold, the input's Euler characteristic (the same judge for every tool).

## ours

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| all | 64 | 32 (50.0 %) | - | 0.862 | 0.145 | 21.9 | 1.52 | 15 |

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| 10-40k | 22 | 9 (40.9 %) | - | 0.856 | 0.149 | 21.2 | 1.56 | 18 |
| 2-10k | 19 | 8 (42.1 %) | - | 0.87 | 0.133 | 19.8 | 1.5 | 22.4 |
| 40-100k | 7 | 3 (42.9 %) | - | 0.868 | 0.145 | 20.7 | 1.56 | 54.5 |
| <2k | 8 | 6 (75.0 %) | - | 0.862 | 0.139 | 22.7 | 1.51 | 2.42 |
| >100k | 8 | 6 (75.0 %) | - | 0.866 | 0.152 | 25 | 1.56 | 12.3 |

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| genus 0 | 35 | 18 (51.4 %) | - | 0.862 | 0.144 | 22.7 | 1.55 | 15.7 |
| genus 1 | 12 | 7 (58.3 %) | - | 0.857 | 0.149 | 21.2 | 1.51 | 4.82 |
| genus 2-3 | 17 | 7 (41.2 %) | - | 0.904 | 0.105 | 19 | 1.5 | 16 |

