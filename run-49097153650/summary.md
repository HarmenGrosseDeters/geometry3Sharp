# QuadRemesher against Instant Meshes and QuadriFlow

Success = closed, manifold, the input's Euler characteristic (the same judge for every tool).

## ours

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| all | 850 | 685 (80.6 %) | - | 0.834 | 0.18 | 22.8 | 1.58 | 4.72 |

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| 10-40k | 250 | 205 (82.0 %) | - | 0.837 | 0.172 | 22.5 | 1.57 | 4.32 |
| 2-10k | 250 | 193 (77.2 %) | - | 0.818 | 0.195 | 23.5 | 1.6 | 4.47 |
| 40-100k | 150 | 125 (83.3 %) | - | 0.839 | 0.171 | 23.1 | 1.59 | 4.88 |
| <2k | 120 | 93 (77.5 %) | - | 0.833 | 0.184 | 22.8 | 1.58 | 3.27 |
| >100k | 80 | 69 (86.2 %) | - | 0.847 | 0.166 | 21.5 | 1.55 | 14 |

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| genus 0 | 365 | 331 (90.7 %) | - | 0.833 | 0.174 | 22.4 | 1.57 | 3.4 |
| genus 1 | 177 | 161 (91.0 %) | - | 0.846 | 0.168 | 22.4 | 1.57 | 4.07 |
| genus 2-3 | 97 | 77 (79.4 %) | - | 0.846 | 0.177 | 22.3 | 1.57 | 5.3 |
| genus 4+ | 211 | 116 (55.0 %) | - | 0.814 | 0.22 | 24.2 | 1.61 | 15.1 |

