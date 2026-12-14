# QuadRemesher against Instant Meshes and QuadriFlow

Success = closed, manifold, the input's Euler characteristic (the same judge for every tool).

## ours

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| all | 417 | 367 (88.0 %) | - | 0.868 | 0.144 | 21.6 | 1.53 | 5.3 |

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| 10-40k | 125 | 109 (87.2 %) | - | 0.869 | 0.143 | 21.7 | 1.52 | 4.84 |
| 2-10k | 125 | 112 (89.6 %) | - | 0.863 | 0.145 | 21.9 | 1.54 | 4.08 |
| 40-100k | 67 | 54 (80.6 %) | - | 0.865 | 0.144 | 21.8 | 1.54 | 9.08 |
| <2k | 61 | 56 (91.8 %) | - | 0.866 | 0.148 | 21.8 | 1.53 | 3.24 |
| >100k | 39 | 36 (92.3 %) | - | 0.876 | 0.129 | 21 | 1.49 | 14 |

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| genus 0 | 194 | 183 (94.3 %) | - | 0.869 | 0.14 | 21.5 | 1.52 | 3.68 |
| genus 1 | 68 | 61 (89.7 %) | - | 0.865 | 0.143 | 22.3 | 1.54 | 4.09 |
| genus 2-3 | 55 | 47 (85.5 %) | - | 0.878 | 0.134 | 20.6 | 1.5 | 6.38 |
| genus 4+ | 99 | 76 (76.8 %) | - | 0.849 | 0.168 | 22.3 | 1.56 | 14.2 |
| genus ? | 1 | 0 (0.0 %) | - | - | - | - | - | 0 |

