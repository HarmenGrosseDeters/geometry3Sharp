# QuadRemesher against Instant Meshes and QuadriFlow

Success = closed, manifold, the input's Euler characteristic (the same judge for every tool).

## ours

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| all | 850 | 737 (86.7 %) | - | 0.868 | 0.143 | 21.7 | 1.53 | 5.25 |

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| 10-40k | 250 | 217 (86.8 %) | - | 0.867 | 0.143 | 21.9 | 1.53 | 4.35 |
| 2-10k | 250 | 215 (86.0 %) | - | 0.86 | 0.149 | 22 | 1.53 | 4.61 |
| 40-100k | 150 | 126 (84.0 %) | - | 0.867 | 0.148 | 21.7 | 1.54 | 5.42 |
| <2k | 120 | 108 (90.0 %) | - | 0.867 | 0.144 | 21.9 | 1.52 | 3.35 |
| >100k | 80 | 71 (88.8 %) | - | 0.891 | 0.116 | 19.2 | 1.48 | 16.5 |

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| genus 0 | 365 | 337 (92.3 %) | - | 0.866 | 0.141 | 21.4 | 1.53 | 3.77 |
| genus 1 | 177 | 167 (94.4 %) | - | 0.872 | 0.137 | 21.8 | 1.51 | 4.11 |
| genus 2-3 | 97 | 85 (87.6 %) | - | 0.879 | 0.138 | 21.6 | 1.52 | 5.42 |
| genus 4+ | 211 | 148 (70.1 %) | - | 0.859 | 0.17 | 22.4 | 1.55 | 25.3 |

