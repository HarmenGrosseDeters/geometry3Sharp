# QuadRemesher against Instant Meshes and QuadriFlow

Success = closed, manifold, the input's Euler characteristic (the same judge for every tool).

## ours

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| all | 162 | 4 (2.5 %) | - | 0.827 | 0.206 | 24.1 | 1.68 | 27.1 |

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| 10-40k | 46 | 2 (4.3 %) | - | 0.798 | 0.222 | 25.6 | 1.73 | 24.5 |
| 2-10k | 57 | 1 (1.8 %) | - | 0.808 | 0.239 | 24.2 | 1.75 | 21.9 |
| 40-100k | 25 | 0 (0.0 %) | - | - | - | - | - | 49.5 |
| <2k | 23 | 1 (4.3 %) | - | 0.846 | 0.173 | 24 | 1.58 | 25.1 |
| >100k | 11 | 0 (0.0 %) | - | - | - | - | - | 72.8 |

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| genus 0 | 33 | 1 (3.0 %) | - | 0.876 | 0.137 | 21.2 | 1.62 | 20.5 |
| genus 1 | 16 | 0 (0.0 %) | - | - | - | - | - | 25.3 |
| genus 2-3 | 19 | 2 (10.5 %) | - | 0.827 | 0.206 | 24.1 | 1.67 | 19.9 |
| genus 4+ | 94 | 1 (1.1 %) | - | 0.721 | 0.307 | 30.1 | 1.83 | 30.3 |

