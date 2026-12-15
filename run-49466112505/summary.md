# QuadRemesher against Instant Meshes and QuadriFlow

Success = closed, manifold, the input's Euler characteristic (the same judge for every tool).

## ours

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| all | 128 | 96 (75.0 %) | - | 0.869 | 0.135 | 21.4 | 1.51 | 6.28 |

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| 10-40k | 40 | 27 (67.5 %) | - | 0.854 | 0.145 | 21.2 | 1.53 | 5.05 |
| 2-10k | 39 | 28 (71.8 %) | - | 0.881 | 0.128 | 21.8 | 1.51 | 5.46 |
| 40-100k | 14 | 10 (71.4 %) | - | 0.866 | 0.155 | 20.9 | 1.57 | 6 |
| <2k | 19 | 17 (89.5 %) | - | 0.884 | 0.116 | 22.8 | 1.48 | 2.29 |
| >100k | 16 | 14 (87.5 %) | - | 0.883 | 0.115 | 20.2 | 1.55 | 12.6 |

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| genus 0 | 66 | 49 (74.2 %) | - | 0.864 | 0.135 | 22.6 | 1.53 | 5.48 |
| genus 1 | 32 | 27 (84.4 %) | - | 0.878 | 0.134 | 21.2 | 1.5 | 5.5 |
| genus 2-3 | 30 | 20 (66.7 %) | - | 0.862 | 0.156 | 22.4 | 1.54 | 9.04 |

