# QuadRemesher against Instant Meshes and QuadriFlow

Success = closed, manifold, the input's Euler characteristic (the same judge for every tool).

## ours

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| all | 162 | 2 (1.2 %) | - | 0.916 | 0.0873 | 16.6 | 1.41 | 20.7 |

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| 10-40k | 46 | 1 (2.2 %) | - | 0.894 | 0.104 | 19.5 | 1.46 | 17.1 |
| 2-10k | 57 | 0 (0.0 %) | - | - | - | - | - | 19.5 |
| 40-100k | 25 | 1 (4.0 %) | - | 0.937 | 0.0705 | 13.7 | 1.36 | 24.8 |
| <2k | 23 | 0 (0.0 %) | - | - | - | - | - | 21.4 |
| >100k | 11 | 0 (0.0 %) | - | - | - | - | - | 56.2 |

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| genus 0 | 33 | 0 (0.0 %) | - | - | - | - | - | 18.2 |
| genus 1 | 16 | 1 (6.2 %) | - | 0.894 | 0.104 | 19.5 | 1.46 | 20.2 |
| genus 2-3 | 19 | 0 (0.0 %) | - | - | - | - | - | 17.4 |
| genus 4+ | 94 | 1 (1.1 %) | - | 0.937 | 0.0705 | 13.7 | 1.36 | 22.6 |

