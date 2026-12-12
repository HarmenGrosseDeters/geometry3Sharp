# QuadRemesher against Instant Meshes and QuadriFlow

Success = closed, manifold, the input's Euler characteristic (the same judge for every tool).

## ours

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| all | 850 | 565 (66.5 %) | - | 0.862 | 0.148 | 22.3 | 1.54 | 4.81 |

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| 10-40k | 250 | 168 (67.2 %) | - | 0.857 | 0.146 | 22.4 | 1.54 | 4.46 |
| 2-10k | 250 | 153 (61.2 %) | - | 0.854 | 0.161 | 22.7 | 1.54 | 4.31 |
| 40-100k | 149 | 103 (69.1 %) | - | 0.859 | 0.154 | 21.9 | 1.54 | 5.49 |
| <2k | 122 | 85 (69.7 %) | - | 0.864 | 0.143 | 22.6 | 1.54 | 3.21 |
| >100k | 79 | 56 (70.9 %) | - | 0.887 | 0.119 | 19.5 | 1.5 | 14.3 |

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| genus 0 | 363 | 302 (83.2 %) | - | 0.861 | 0.144 | 21.6 | 1.53 | 3.78 |
| genus 1 | 177 | 140 (79.1 %) | - | 0.87 | 0.141 | 21.9 | 1.52 | 4.04 |
| genus 2-3 | 97 | 69 (71.1 %) | - | 0.865 | 0.144 | 22.7 | 1.54 | 4.99 |
| genus 4+ | 211 | 54 (25.6 %) | - | 0.825 | 0.21 | 25.4 | 1.61 | 8.41 |
| genus ? | 2 | 0 (0.0 %) | - | - | - | - | - | 0 |

