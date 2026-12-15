# QuadRemesher against 

Success = closed, manifold, the input's Euler characteristic (the same judge for every tool).

## ours

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| all | 24 | 8 (33.3 %) | - | 0.898 | 0.113 | 18 | 1.5 | 135 |

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| 10-40k | 3 | 3 (100.0 %) | - | 0.887 | 0.132 | 19.7 | 1.51 | 85.3 |
| 2-10k | 2 | 2 (100.0 %) | - | 0.891 | 0.155 | 18.4 | 1.49 | 55.6 |
| 40-100k | 10 | 1 (10.0 %) | - | 0.893 | 0.12 | 18.6 | 1.51 | 139 |
| <2k | 1 | 0 (0.0 %) | - | - | - | - | - | 333 |
| >100k | 8 | 2 (25.0 %) | - | 0.952 | 0.0536 | 10.6 | 1.36 | 270 |

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| genus 0 | 5 | 1 (20.0 %) | - | 0.887 | 0.132 | 19.7 | 1.51 | 158 |
| genus 1 | 2 | 0 (0.0 %) | - | - | - | - | - | 246 |
| genus 2-3 | 2 | 2 (100.0 %) | - | 0.952 | 0.0536 | 10.6 | 1.36 | 96.5 |
| genus 4+ | 15 | 5 (33.3 %) | - | 0.893 | 0.12 | 18.6 | 1.51 | 112 |

