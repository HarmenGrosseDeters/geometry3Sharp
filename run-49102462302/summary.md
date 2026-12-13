# QuadRemesher against Instant Meshes and QuadriFlow

Success = closed, manifold, the input's Euler characteristic (the same judge for every tool).

## ours

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| all | 162 | 7 (4.3 %) | - | 0.889 | 0.127 | 17.5 | 1.45 | 30 |

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| 10-40k | 46 | 1 (2.2 %) | - | 0.916 | 0.0861 | 16 | 1.45 | 27.8 |
| 2-10k | 57 | 3 (5.3 %) | - | 0.772 | 0.261 | 27.5 | 1.83 | 25.4 |
| 40-100k | 25 | 1 (4.0 %) | - | 0.793 | 0.251 | 26.2 | 1.71 | 57.5 |
| <2k | 23 | 1 (4.3 %) | - | 0.889 | 0.127 | 17.5 | 1.44 | 27.7 |
| >100k | 11 | 1 (9.1 %) | - | 0.953 | 0.0506 | 10.4 | 1.33 | 79.8 |

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| genus 0 | 33 | 0 (0.0 %) | - | - | - | - | - | 25.2 |
| genus 1 | 16 | 3 (18.8 %) | - | 0.916 | 0.0861 | 16 | 1.44 | 29.7 |
| genus 2-3 | 19 | 3 (15.8 %) | - | 0.772 | 0.261 | 27.5 | 1.83 | 24.4 |
| genus 4+ | 94 | 1 (1.1 %) | - | 0.793 | 0.251 | 26.2 | 1.71 | 33.7 |

