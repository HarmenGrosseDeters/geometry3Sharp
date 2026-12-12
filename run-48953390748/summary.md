# QuadRemesher against Instant Meshes and QuadriFlow

Success = closed, manifold, the input's Euler characteristic (the same judge for every tool).

## ours

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| all | 850 | 659 (77.5 %) | - | 0.888 | 0.12 | 20.4 | 1.49 | 5.23 |

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| 10-40k | 250 | 197 (78.8 %) | - | 0.889 | 0.12 | 20.6 | 1.5 | 4.85 |
| 2-10k | 250 | 182 (72.8 %) | - | 0.879 | 0.137 | 21.1 | 1.51 | 4.63 |
| 40-100k | 149 | 117 (78.5 %) | - | 0.903 | 0.103 | 19.2 | 1.46 | 6.75 |
| <2k | 122 | 97 (79.5 %) | - | 0.87 | 0.135 | 21.6 | 1.52 | 3.39 |
| >100k | 79 | 66 (83.5 %) | - | 0.907 | 0.098 | 18.9 | 1.46 | 17 |

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| genus 0 | 363 | 317 (87.3 %) | - | 0.892 | 0.111 | 19.7 | 1.47 | 4.59 |
| genus 1 | 177 | 152 (85.9 %) | - | 0.891 | 0.117 | 20.7 | 1.5 | 4.31 |
| genus 2-3 | 97 | 74 (76.3 %) | - | 0.888 | 0.122 | 20.4 | 1.49 | 5.31 |
| genus 4+ | 211 | 116 (55.0 %) | - | 0.871 | 0.148 | 21.7 | 1.53 | 11 |
| genus ? | 2 | 0 (0.0 %) | - | - | - | - | - | 0 |

