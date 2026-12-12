# QuadRemesher against Instant Meshes and QuadriFlow

Success = closed, manifold, the input's Euler characteristic (the same judge for every tool).

## ours

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| all | 850 | 679 (79.9 %) | - | 0.868 | 0.143 | 21.8 | 1.53 | 4.81 |

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| 10-40k | 250 | 202 (80.8 %) | - | 0.867 | 0.14 | 21.9 | 1.53 | 4.13 |
| 2-10k | 250 | 191 (76.4 %) | - | 0.859 | 0.151 | 22.2 | 1.53 | 4.48 |
| 40-100k | 150 | 123 (82.0 %) | - | 0.869 | 0.145 | 21.4 | 1.53 | 5.09 |
| <2k | 120 | 95 (79.2 %) | - | 0.864 | 0.144 | 22.3 | 1.52 | 3.22 |
| >100k | 80 | 68 (85.0 %) | - | 0.887 | 0.124 | 19.9 | 1.5 | 16.1 |

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| genus 0 | 365 | 330 (90.4 %) | - | 0.864 | 0.142 | 21.4 | 1.53 | 3.47 |
| genus 1 | 177 | 161 (91.0 %) | - | 0.872 | 0.137 | 21.8 | 1.51 | 4 |
| genus 2-3 | 97 | 77 (79.4 %) | - | 0.878 | 0.138 | 22 | 1.52 | 5.29 |
| genus 4+ | 211 | 111 (52.6 %) | - | 0.855 | 0.173 | 22.8 | 1.55 | 14.6 |

