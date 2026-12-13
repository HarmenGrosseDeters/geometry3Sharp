# QuadRemesher against Instant Meshes and QuadriFlow

Success = closed, manifold, the input's Euler characteristic (the same judge for every tool).

## ours

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| all | 850 | 700 (82.4 %) | - | 0.866 | 0.145 | 22 | 1.53 | 5.2 |

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| 10-40k | 250 | 207 (82.8 %) | - | 0.864 | 0.14 | 22.3 | 1.54 | 4.84 |
| 2-10k | 250 | 199 (79.6 %) | - | 0.858 | 0.151 | 22.3 | 1.54 | 4.68 |
| 40-100k | 150 | 126 (84.0 %) | - | 0.866 | 0.15 | 21.9 | 1.54 | 5.56 |
| <2k | 120 | 99 (82.5 %) | - | 0.864 | 0.143 | 22.6 | 1.54 | 3.32 |
| >100k | 80 | 69 (86.2 %) | - | 0.885 | 0.123 | 19.8 | 1.5 | 17.5 |

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| genus 0 | 365 | 335 (91.8 %) | - | 0.864 | 0.143 | 21.6 | 1.53 | 3.74 |
| genus 1 | 177 | 164 (92.7 %) | - | 0.871 | 0.14 | 21.9 | 1.53 | 4.41 |
| genus 2-3 | 97 | 79 (81.4 %) | - | 0.878 | 0.138 | 22 | 1.52 | 5.28 |
| genus 4+ | 211 | 122 (57.8 %) | - | 0.85 | 0.174 | 23.5 | 1.57 | 25.3 |

