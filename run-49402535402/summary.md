# QuadRemesher against Instant Meshes and QuadriFlow

Success = closed, manifold, the input's Euler characteristic (the same judge for every tool).

## ours

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| all | 281 | 265 (94.3 %) | - | 0.873 | 0.129 | 22.3 | 1.55 | 4.54 |

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| 10-40k | 218 | 208 (95.4 %) | - | 0.884 | 0.119 | 21.9 | 1.53 | 4.24 |
| 2-10k | 59 | 55 (93.2 %) | - | 0.79 | 0.21 | 24 | 1.61 | 4.65 |
| <2k | 4 | 2 (50.0 %) | - | 0.669 | 0.327 | 37.3 | 1.74 | 5.93 |

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| genus 0 | 121 | 117 (96.7 %) | - | 0.884 | 0.122 | 21.6 | 1.54 | 2.4 |
| genus 1 | 46 | 46 (100.0 %) | - | 0.873 | 0.125 | 22.3 | 1.55 | 3.75 |
| genus 2-3 | 40 | 39 (97.5 %) | - | 0.861 | 0.155 | 23.8 | 1.58 | 5.18 |
| genus 4+ | 74 | 63 (85.1 %) | - | 0.867 | 0.147 | 22.3 | 1.52 | 16.4 |

