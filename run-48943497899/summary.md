# QuadRemesher against Instant Meshes and QuadriFlow

Success = closed, manifold, the input's Euler characteristic (the same judge for every tool).

## ours

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| all | 850 | 547 (64.4 %) | - | 0.842 | 0.177 | 23.6 | 1.64 | 5.73 |

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| 10-40k | 250 | 168 (67.2 %) | - | 0.843 | 0.177 | 23.5 | 1.66 | 5.37 |
| 2-10k | 250 | 145 (58.0 %) | - | 0.831 | 0.187 | 24.1 | 1.66 | 5.16 |
| 40-100k | 149 | 103 (69.1 %) | - | 0.833 | 0.177 | 23.6 | 1.63 | 6.78 |
| <2k | 123 | 78 (63.4 %) | - | 0.842 | 0.185 | 24.8 | 1.68 | 4.3 |
| >100k | 78 | 53 (67.9 %) | - | 0.876 | 0.131 | 21.5 | 1.55 | 19.2 |

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| genus 0 | 362 | 298 (82.3 %) | - | 0.849 | 0.161 | 22.9 | 1.61 | 4.67 |
| genus 1 | 177 | 138 (78.0 %) | - | 0.834 | 0.183 | 23.9 | 1.67 | 4.99 |
| genus 2-3 | 97 | 63 (64.9 %) | - | 0.837 | 0.192 | 24.4 | 1.66 | 6.04 |
| genus 4+ | 211 | 48 (22.7 %) | - | 0.804 | 0.229 | 27.2 | 1.75 | 9.8 |
| genus ? | 3 | 0 (0.0 %) | - | - | - | - | - | 0 |

