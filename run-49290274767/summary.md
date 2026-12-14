# QuadRemesher against Instant Meshes and QuadriFlow

Success = closed, manifold, the input's Euler characteristic (the same judge for every tool).

## ours

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| all | 163 | 56 (34.4 %) | - | 0.893 | 0.122 | 17.8 | 1.5 | 63.3 |

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| 10-40k | 46 | 15 (32.6 %) | - | 0.872 | 0.158 | 19.8 | 1.55 | 62.1 |
| 2-10k | 58 | 25 (43.1 %) | - | 0.909 | 0.124 | 17.3 | 1.5 | 46.3 |
| 40-100k | 25 | 1 (4.0 %) | - | 0.893 | 0.12 | 18.6 | 1.51 | 168 |
| <2k | 23 | 13 (56.5 %) | - | 0.91 | 0.11 | 17 | 1.5 | 48.4 |
| >100k | 11 | 2 (18.2 %) | - | 0.952 | 0.0536 | 10.6 | 1.36 | 227 |

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| genus 0 | 34 | 9 (26.5 %) | - | 0.898 | 0.116 | 16.9 | 1.47 | 72.6 |
| genus 1 | 16 | 7 (43.8 %) | - | 0.916 | 0.0848 | 14.8 | 1.46 | 59 |
| genus 2-3 | 19 | 7 (36.8 %) | - | 0.93 | 0.0781 | 14.8 | 1.46 | 62.2 |
| genus 4+ | 94 | 33 (35.1 %) | - | 0.872 | 0.158 | 19.8 | 1.56 | 63.7 |

