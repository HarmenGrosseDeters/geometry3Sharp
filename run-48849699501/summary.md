# QuadRemesher against Instant Meshes and QuadriFlow

Success = closed, manifold, the input's Euler characteristic (the same judge for every tool).

## ours

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| all | 850 | 298 (35.1 %) | - | 0.943 | 0.0614 | 13.9 | 1.38 | 1.55 |

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| 10-40k | 250 | 71 (28.4 %) | - | 0.938 | 0.067 | 15.5 | 1.39 | 1.14 |
| 2-10k | 250 | 56 (22.4 %) | - | 0.922 | 0.0818 | 16.9 | 1.42 | 0.497 |
| 40-100k | 150 | 89 (59.3 %) | - | 0.949 | 0.0556 | 13.1 | 1.36 | 10.5 |
| <2k | 120 | 23 (19.2 %) | - | 0.953 | 0.051 | 13 | 1.36 | 0.2 |
| >100k | 80 | 59 (73.8 %) | - | 0.946 | 0.0589 | 13.2 | 1.37 | 22.6 |

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| genus 0 | 365 | 163 (44.7 %) | - | 0.949 | 0.0544 | 13.1 | 1.37 | 3.13 |
| genus 1 | 177 | 61 (34.5 %) | - | 0.949 | 0.0564 | 13.6 | 1.37 | 1.45 |
| genus 2-3 | 97 | 28 (28.9 %) | - | 0.947 | 0.0604 | 13.5 | 1.37 | 1.16 |
| genus 4+ | 211 | 46 (21.8 %) | - | 0.902 | 0.109 | 19.2 | 1.48 | 0.94 |

