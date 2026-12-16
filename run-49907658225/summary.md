# QuadRemesher against 

Success = closed, manifold, the input's Euler characteristic (the same judge for every tool).

## ours

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| all | 850 | 736 (86.6 %) | - | 0.868 | 0.143 | 21.7 | 1.53 | 5.1 |

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| 10-40k | 250 | 217 (86.8 %) | - | 0.867 | 0.143 | 21.9 | 1.53 | 4.38 |
| 2-10k | 250 | 214 (85.6 %) | - | 0.86 | 0.149 | 22 | 1.53 | 4.51 |
| 40-100k | 150 | 126 (84.0 %) | - | 0.867 | 0.148 | 21.7 | 1.54 | 5.57 |
| <2k | 120 | 108 (90.0 %) | - | 0.867 | 0.144 | 21.9 | 1.52 | 3.36 |
| >100k | 80 | 71 (88.8 %) | - | 0.891 | 0.116 | 19.2 | 1.48 | 16.6 |

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| genus 0 | 365 | 337 (92.3 %) | - | 0.866 | 0.141 | 21.4 | 1.53 | 3.73 |
| genus 1 | 177 | 167 (94.4 %) | - | 0.872 | 0.137 | 21.8 | 1.51 | 4.07 |
| genus 2-3 | 97 | 85 (87.6 %) | - | 0.879 | 0.138 | 21.6 | 1.52 | 5.31 |
| genus 4+ | 211 | 147 (69.7 %) | - | 0.86 | 0.169 | 22.4 | 1.55 | 24.7 |

