# QuadRemesher against Instant Meshes and QuadriFlow

Success = closed, manifold, the input's Euler characteristic (the same judge for every tool).

## ours

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| all | 163 | 4 (2.5 %) | - | 0.867 | 0.145 | 21.6 | 1.58 | 23 |

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| 10-40k | 46 | 2 (4.3 %) | - | 0.858 | 0.145 | 26 | 1.61 | 19.9 |
| 2-10k | 58 | 2 (3.4 %) | - | 0.884 | 0.141 | 19.7 | 1.54 | 18.5 |
| 40-100k | 25 | 0 (0.0 %) | - | - | - | - | - | 47.1 |
| <2k | 23 | 0 (0.0 %) | - | - | - | - | - | 21.5 |
| >100k | 11 | 0 (0.0 %) | - | - | - | - | - | 56.8 |

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| genus 0 | 34 | 2 (5.9 %) | - | 0.897 | 0.102 | 18.6 | 1.47 | 18.6 |
| genus 1 | 16 | 1 (6.2 %) | - | 0.836 | 0.176 | 31.5 | 1.7 | 19.6 |
| genus 2-3 | 19 | 1 (5.3 %) | - | 0.855 | 0.193 | 22.7 | 1.64 | 18.6 |
| genus 4+ | 94 | 0 (0.0 %) | - | - | - | - | - | 25.3 |

