# QuadRemesher against Instant Meshes and QuadriFlow

Success = closed, manifold, the input's Euler characteristic (the same judge for every tool).

## ours

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| all | 850 | 697 (82.0 %) | - | 0.867 | 0.144 | 21.9 | 1.53 | 5.23 |

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| 10-40k | 250 | 207 (82.8 %) | - | 0.867 | 0.14 | 22 | 1.53 | 4.75 |
| 2-10k | 250 | 196 (78.4 %) | - | 0.858 | 0.152 | 22.3 | 1.54 | 4.73 |
| 40-100k | 150 | 125 (83.3 %) | - | 0.867 | 0.149 | 21.8 | 1.54 | 5.5 |
| <2k | 120 | 100 (83.3 %) | - | 0.865 | 0.144 | 22.2 | 1.52 | 3.46 |
| >100k | 80 | 69 (86.2 %) | - | 0.89 | 0.123 | 19.2 | 1.49 | 17.7 |

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| genus 0 | 365 | 333 (91.2 %) | - | 0.864 | 0.143 | 21.4 | 1.53 | 3.87 |
| genus 1 | 177 | 163 (92.1 %) | - | 0.871 | 0.14 | 21.9 | 1.51 | 4.41 |
| genus 2-3 | 97 | 80 (82.5 %) | - | 0.876 | 0.139 | 22 | 1.52 | 5.43 |
| genus 4+ | 211 | 121 (57.3 %) | - | 0.854 | 0.174 | 22.9 | 1.55 | 24.3 |

