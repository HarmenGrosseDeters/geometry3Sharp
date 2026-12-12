# QuadRemesher against Instant Meshes and QuadriFlow

Success = closed, manifold, the input's Euler characteristic (the same judge for every tool).

## ours

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| all | 850 | 687 (80.8 %) | - | 0.867 | 0.144 | 21.9 | 1.53 | 5.26 |

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| 10-40k | 250 | 204 (81.6 %) | - | 0.867 | 0.141 | 22.1 | 1.53 | 4.43 |
| 2-10k | 250 | 192 (76.8 %) | - | 0.858 | 0.152 | 22.3 | 1.54 | 4.43 |
| 40-100k | 150 | 125 (83.3 %) | - | 0.867 | 0.149 | 21.8 | 1.54 | 5.56 |
| <2k | 120 | 97 (80.8 %) | - | 0.864 | 0.144 | 22.3 | 1.52 | 3.36 |
| >100k | 80 | 69 (86.2 %) | - | 0.89 | 0.123 | 19.2 | 1.49 | 16.6 |

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| genus 0 | 365 | 331 (90.7 %) | - | 0.864 | 0.143 | 21.5 | 1.53 | 3.78 |
| genus 1 | 177 | 161 (91.0 %) | - | 0.871 | 0.141 | 21.9 | 1.51 | 4.03 |
| genus 2-3 | 97 | 78 (80.4 %) | - | 0.878 | 0.138 | 21.9 | 1.52 | 5.48 |
| genus 4+ | 211 | 117 (55.5 %) | - | 0.854 | 0.174 | 22.9 | 1.55 | 17.3 |

