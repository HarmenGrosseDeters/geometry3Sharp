# QuadRemesher against Instant Meshes and QuadriFlow

Success = closed, manifold, the input's Euler characteristic (the same judge for every tool).

## ours

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| all | 850 | 412 (48.5 %) | - | 0.85 | 0.163 | 23.1 | 1.56 | 3.14 |

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| 10-40k | 250 | 122 (48.8 %) | - | 0.847 | 0.163 | 22.8 | 1.55 | 3.1 |
| 2-10k | 250 | 105 (42.0 %) | - | 0.845 | 0.168 | 23.2 | 1.59 | 2.71 |
| 40-100k | 150 | 82 (54.7 %) | - | 0.845 | 0.165 | 23.7 | 1.57 | 4.4 |
| <2k | 120 | 58 (48.3 %) | - | 0.859 | 0.161 | 23.1 | 1.56 | 2.25 |
| >100k | 80 | 45 (56.2 %) | - | 0.859 | 0.157 | 21.8 | 1.55 | 8.34 |

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| genus 0 | 365 | 263 (72.1 %) | - | 0.854 | 0.156 | 22.9 | 1.55 | 3.02 |
| genus 1 | 177 | 98 (55.4 %) | - | 0.855 | 0.163 | 22.9 | 1.56 | 3.03 |
| genus 2-3 | 97 | 32 (33.0 %) | - | 0.839 | 0.192 | 23.8 | 1.58 | 3.21 |
| genus 4+ | 211 | 19 (9.0 %) | - | 0.81 | 0.236 | 26.6 | 1.65 | 3.32 |

