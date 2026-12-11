# QuadRemesher against Instant Meshes and QuadriFlow

Success = closed, manifold, the input's Euler characteristic (the same judge for every tool).

## ours

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| all | 850 | 542 (63.8 %) | - | 0.891 | 0.118 | 20.1 | 1.48 | 4.39 |

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| 10-40k | 250 | 159 (63.6 %) | - | 0.892 | 0.119 | 19.8 | 1.48 | 4.19 |
| 2-10k | 250 | 145 (58.0 %) | - | 0.884 | 0.126 | 20.7 | 1.5 | 3.91 |
| 40-100k | 150 | 103 (68.7 %) | - | 0.89 | 0.115 | 20 | 1.48 | 5.3 |
| <2k | 120 | 81 (67.5 %) | - | 0.892 | 0.121 | 20.6 | 1.49 | 3.45 |
| >100k | 80 | 54 (67.5 %) | - | 0.909 | 0.0985 | 18.7 | 1.44 | 10.5 |

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| genus 0 | 365 | 293 (80.3 %) | - | 0.892 | 0.113 | 19.6 | 1.47 | 4.1 |
| genus 1 | 177 | 127 (71.8 %) | - | 0.896 | 0.114 | 19.7 | 1.48 | 4.11 |
| genus 2-3 | 97 | 69 (71.1 %) | - | 0.897 | 0.117 | 20.2 | 1.49 | 4.62 |
| genus 4+ | 211 | 53 (25.1 %) | - | 0.858 | 0.175 | 22.9 | 1.55 | 4.94 |

