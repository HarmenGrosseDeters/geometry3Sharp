# QuadRemesher against Instant Meshes and QuadriFlow

Success = closed, manifold, the input's Euler characteristic (the same judge for every tool).

## ours

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| all | 850 | 494 (58.1 %) | - | 0.753 | 0.256 | 33.4 | 2.08 | 10 |

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| 10-40k | 250 | 147 (58.8 %) | - | 0.77 | 0.245 | 31.8 | 2.04 | 7.91 |
| 2-10k | 250 | 119 (47.6 %) | - | 0.75 | 0.265 | 32.9 | 2.06 | 11.3 |
| 40-100k | 150 | 100 (66.7 %) | - | 0.768 | 0.243 | 32.5 | 2.08 | 8.06 |
| <2k | 120 | 75 (62.5 %) | - | 0.739 | 0.274 | 35 | 2.09 | 4.92 |
| >100k | 80 | 53 (66.2 %) | - | 0.724 | 0.263 | 36.9 | 2.2 | 22.1 |

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| genus 0 | 365 | 281 (77.0 %) | - | 0.754 | 0.255 | 33.6 | 2.1 | 4.98 |
| genus 1 | 177 | 124 (70.1 %) | - | 0.77 | 0.228 | 31.7 | 2 | 6.48 |
| genus 2-3 | 97 | 48 (49.5 %) | - | 0.738 | 0.294 | 35.4 | 2.09 | 12.8 |
| genus 4+ | 211 | 41 (19.4 %) | - | 0.746 | 0.281 | 36 | 2.13 | 21.6 |

