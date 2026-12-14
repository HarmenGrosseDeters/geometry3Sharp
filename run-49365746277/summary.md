# QuadRemesher against Instant Meshes and QuadriFlow

Success = closed, manifold, the input's Euler characteristic (the same judge for every tool).

## ours

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| all | 20 | 16 (80.0 %) | - | 0.889 | 0.118 | 19.9 | 1.49 | 5.3 |

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| 10-40k | 2 | 2 (100.0 %) | - | 0.734 | 0.297 | 29 | 1.62 | 4.59 |
| 2-10k | 7 | 5 (71.4 %) | - | 0.909 | 0.0959 | 15.2 | 1.46 | 23.5 |
| 40-100k | 4 | 3 (75.0 %) | - | 0.895 | 0.11 | 19.8 | 1.48 | 16.6 |
| <2k | 5 | 4 (80.0 %) | - | 0.889 | 0.116 | 20.6 | 1.53 | 3.88 |
| >100k | 2 | 2 (100.0 %) | - | 0.779 | 0.239 | 28.4 | 1.82 | 12.7 |

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| genus 0 | 6 | 6 (100.0 %) | - | 0.889 | 0.116 | 19.8 | 1.49 | 4 |
| genus 1 | 7 | 6 (85.7 %) | - | 0.873 | 0.132 | 21.2 | 1.53 | 3.68 |
| genus 2-3 | 3 | 3 (100.0 %) | - | 0.834 | 0.201 | 24.2 | 1.62 | 22.1 |
| genus 4+ | 4 | 1 (25.0 %) | - | 0.895 | 0.115 | 20 | 1.48 | 25.9 |

