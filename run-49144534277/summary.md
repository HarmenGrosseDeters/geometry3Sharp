# QuadRemesher against Instant Meshes and QuadriFlow

Success = closed, manifold, the input's Euler characteristic (the same judge for every tool).

## ours

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| all | 850 | 706 (83.1 %) | - | 0.867 | 0.144 | 21.9 | 1.53 | 5.3 |

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| 10-40k | 250 | 212 (84.8 %) | - | 0.865 | 0.142 | 22.2 | 1.54 | 4.65 |
| 2-10k | 250 | 200 (80.0 %) | - | 0.857 | 0.156 | 22.2 | 1.54 | 4.58 |
| 40-100k | 150 | 126 (84.0 %) | - | 0.866 | 0.15 | 21.9 | 1.54 | 5.66 |
| <2k | 120 | 99 (82.5 %) | - | 0.865 | 0.143 | 22.1 | 1.52 | 3.38 |
| >100k | 80 | 69 (86.2 %) | - | 0.89 | 0.123 | 19.2 | 1.49 | 15.8 |

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| genus 0 | 365 | 335 (91.8 %) | - | 0.864 | 0.143 | 21.5 | 1.53 | 3.86 |
| genus 1 | 177 | 165 (93.2 %) | - | 0.871 | 0.141 | 21.9 | 1.51 | 4.39 |
| genus 2-3 | 97 | 79 (81.4 %) | - | 0.878 | 0.138 | 21.9 | 1.52 | 5.81 |
| genus 4+ | 211 | 127 (60.2 %) | - | 0.851 | 0.175 | 23 | 1.56 | 26.4 |

