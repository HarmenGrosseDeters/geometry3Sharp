# QuadRemesher against Instant Meshes and QuadriFlow

Success = closed, manifold, the input's Euler characteristic (the same judge for every tool).

## ours

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| all | 850 | 491 (57.8 %) | - | 0.875 | 0.133 | 21.2 | 1.51 | 3.9 |

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| 10-40k | 250 | 147 (58.8 %) | - | 0.873 | 0.135 | 21.2 | 1.52 | 3.82 |
| 2-10k | 250 | 129 (51.6 %) | - | 0.87 | 0.136 | 21.7 | 1.52 | 3.44 |
| 40-100k | 150 | 91 (60.7 %) | - | 0.878 | 0.129 | 21.2 | 1.5 | 4.72 |
| <2k | 120 | 71 (59.2 %) | - | 0.874 | 0.133 | 21.1 | 1.52 | 2.88 |
| >100k | 80 | 53 (66.2 %) | - | 0.895 | 0.112 | 20.5 | 1.48 | 8.85 |

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| genus 0 | 365 | 284 (77.8 %) | - | 0.878 | 0.126 | 20.7 | 1.5 | 3.55 |
| genus 1 | 177 | 120 (67.8 %) | - | 0.874 | 0.132 | 20.7 | 1.5 | 3.64 |
| genus 2-3 | 97 | 50 (51.5 %) | - | 0.878 | 0.136 | 21.6 | 1.52 | 4.13 |
| genus 4+ | 211 | 37 (17.5 %) | - | 0.832 | 0.197 | 24.5 | 1.61 | 4.2 |

