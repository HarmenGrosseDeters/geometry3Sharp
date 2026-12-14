# QuadRemesher against Instant Meshes and QuadriFlow

Success = closed, manifold, the input's Euler characteristic (the same judge for every tool).

## ours

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| all | 850 | 697 (82.0 %) | - | 0.867 | 0.144 | 21.9 | 1.53 | 5.26 |

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| 10-40k | 250 | 207 (82.8 %) | - | 0.867 | 0.142 | 22.2 | 1.53 | 4.56 |
| 2-10k | 250 | 197 (78.8 %) | - | 0.86 | 0.151 | 22.3 | 1.54 | 4.51 |
| 40-100k | 150 | 125 (83.3 %) | - | 0.867 | 0.149 | 21.8 | 1.54 | 5.51 |
| <2k | 120 | 99 (82.5 %) | - | 0.865 | 0.144 | 22.3 | 1.52 | 3.53 |
| >100k | 80 | 69 (86.2 %) | - | 0.89 | 0.123 | 19.2 | 1.49 | 18.1 |

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| genus 0 | 365 | 333 (91.2 %) | - | 0.864 | 0.143 | 21.4 | 1.53 | 3.81 |
| genus 1 | 177 | 163 (92.1 %) | - | 0.871 | 0.14 | 21.9 | 1.51 | 4.08 |
| genus 2-3 | 97 | 80 (82.5 %) | - | 0.876 | 0.139 | 22 | 1.52 | 5.37 |
| genus 4+ | 211 | 121 (57.3 %) | - | 0.854 | 0.174 | 22.9 | 1.55 | 23.3 |

