# QuadRemesher against Instant Meshes and QuadriFlow

Success = closed, manifold, the input's Euler characteristic (the same judge for every tool).

## ours

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| all | 850 | 256 (30.1 %) | - | 0.801 | 0.219 | 25.1 | 1.73 | 8.44 |

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| 10-40k | 250 | 68 (27.2 %) | - | 0.804 | 0.215 | 24.4 | 1.69 | 8.88 |
| 2-10k | 250 | 52 (20.8 %) | - | 0.809 | 0.212 | 24.4 | 1.72 | 7.63 |
| 40-100k | 149 | 59 (39.6 %) | - | 0.771 | 0.264 | 27 | 1.83 | 10.7 |
| <2k | 124 | 42 (33.9 %) | - | 0.825 | 0.205 | 24.6 | 1.68 | 6.57 |
| >100k | 77 | 35 (45.5 %) | - | 0.806 | 0.207 | 24.7 | 1.76 | 21.7 |

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| genus 0 | 361 | 158 (43.8 %) | - | 0.799 | 0.222 | 25 | 1.75 | 7.62 |
| genus 1 | 177 | 61 (34.5 %) | - | 0.819 | 0.206 | 24.8 | 1.71 | 7.56 |
| genus 2-3 | 97 | 28 (28.9 %) | - | 0.806 | 0.212 | 25.9 | 1.72 | 9.09 |
| genus 4+ | 211 | 9 (4.3 %) | - | 0.755 | 0.275 | 27 | 1.8 | 10.2 |
| genus ? | 4 | 0 (0.0 %) | - | - | - | - | - | 0 |

