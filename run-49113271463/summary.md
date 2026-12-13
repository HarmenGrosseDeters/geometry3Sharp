# QuadRemesher against Instant Meshes and QuadriFlow

Success = closed, manifold, the input's Euler characteristic (the same judge for every tool).

## ours

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| all | 850 | 674 (79.3 %) | - | 0.783 | 0.231 | 24.9 | 1.66 | 4.94 |

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| 10-40k | 250 | 199 (79.6 %) | - | 0.786 | 0.226 | 24.9 | 1.65 | 4.35 |
| 2-10k | 250 | 191 (76.4 %) | - | 0.775 | 0.239 | 25.1 | 1.68 | 4.14 |
| 40-100k | 150 | 122 (81.3 %) | - | 0.785 | 0.229 | 24.7 | 1.67 | 5.25 |
| <2k | 120 | 94 (78.3 %) | - | 0.77 | 0.237 | 24.8 | 1.66 | 3.6 |
| >100k | 80 | 68 (85.0 %) | - | 0.803 | 0.209 | 24.1 | 1.63 | 13.5 |

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| genus 0 | 365 | 325 (89.0 %) | - | 0.789 | 0.223 | 24.6 | 1.65 | 3.77 |
| genus 1 | 177 | 158 (89.3 %) | - | 0.79 | 0.215 | 24.4 | 1.65 | 4.13 |
| genus 2-3 | 97 | 78 (80.4 %) | - | 0.777 | 0.244 | 25.1 | 1.66 | 5.04 |
| genus 4+ | 211 | 113 (53.6 %) | - | 0.75 | 0.275 | 26.2 | 1.71 | 15.5 |

