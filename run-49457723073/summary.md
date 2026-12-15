# QuadRemesher against Instant Meshes and QuadriFlow

Success = closed, manifold, the input's Euler characteristic (the same judge for every tool).

## ours

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| all | 850 | 743 (87.4 %) | - | 0.869 | 0.143 | 21.7 | 1.53 | 5.1 |

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| 10-40k | 250 | 220 (88.0 %) | - | 0.868 | 0.142 | 21.8 | 1.54 | 4.61 |
| 2-10k | 250 | 216 (86.4 %) | - | 0.861 | 0.149 | 22 | 1.53 | 4.63 |
| 40-100k | 150 | 126 (84.0 %) | - | 0.867 | 0.148 | 21.7 | 1.54 | 5.27 |
| <2k | 123 | 110 (89.4 %) | - | 0.868 | 0.143 | 21.9 | 1.52 | 3.38 |
| >100k | 77 | 71 (92.2 %) | - | 0.891 | 0.116 | 19.2 | 1.48 | 15.8 |

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| genus 0 | 365 | 339 (92.9 %) | - | 0.867 | 0.14 | 21.4 | 1.53 | 3.73 |
| genus 1 | 176 | 168 (95.5 %) | - | 0.873 | 0.137 | 21.8 | 1.51 | 4.17 |
| genus 2-3 | 97 | 85 (87.6 %) | - | 0.879 | 0.138 | 21.6 | 1.52 | 5.4 |
| genus 4+ | 209 | 151 (72.2 %) | - | 0.864 | 0.168 | 22.3 | 1.55 | 25 |
| genus ? | 3 | 0 (0.0 %) | - | - | - | - | - | 0 |

