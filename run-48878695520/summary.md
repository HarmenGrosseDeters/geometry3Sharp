# QuadRemesher against Instant Meshes and QuadriFlow

Success = closed, manifold, the input's Euler characteristic (the same judge for every tool).

## ours

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| all | 850 | 231 (27.2 %) | - | 0.695 | 0.339 | 33 | 2.04 | 9.26 |

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| 10-40k | 250 | 63 (25.2 %) | - | 0.715 | 0.299 | 32.2 | 2.01 | 9.18 |
| 2-10k | 250 | 43 (17.2 %) | - | 0.743 | 0.285 | 31.1 | 1.91 | 8.19 |
| 40-100k | 149 | 52 (34.9 %) | - | 0.632 | 0.398 | 35.5 | 2.21 | 12.1 |
| <2k | 122 | 38 (31.1 %) | - | 0.794 | 0.241 | 26.3 | 1.76 | 7.55 |
| >100k | 79 | 35 (44.3 %) | - | 0.575 | 0.463 | 42.1 | 2.62 | 24.4 |

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| genus 0 | 363 | 145 (39.9 %) | - | 0.64 | 0.391 | 35.7 | 2.16 | 8.59 |
| genus 1 | 177 | 52 (29.4 %) | - | 0.716 | 0.319 | 29.9 | 2 | 8.96 |
| genus 2-3 | 97 | 24 (24.7 %) | - | 0.777 | 0.266 | 28.7 | 1.81 | 9.61 |
| genus 4+ | 211 | 10 (4.7 %) | - | 0.752 | 0.278 | 29.3 | 1.84 | 11.1 |
| genus ? | 2 | 0 (0.0 %) | - | - | - | - | - | 0 |

