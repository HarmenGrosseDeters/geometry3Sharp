# QuadRemesher against 

Success = closed, manifold, the input's Euler characteristic (the same judge for every tool).

## ours

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| all | 6 | 2 (33.3 %) | - | 0.939 | 0.0739 | 12.4 | 1.39 | 240 |

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| 2-10k | 1 | 1 (100.0 %) | - | 0.924 | 0.0944 | 14.3 | 1.43 | 67.3 |
| <2k | 1 | 0 (0.0 %) | - | - | - | - | - | 345 |
| >100k | 4 | 1 (25.0 %) | - | 0.953 | 0.0534 | 10.5 | 1.36 | 240 |

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| genus 0 | 2 | 0 (0.0 %) | - | - | - | - | - | 257 |
| genus 2-3 | 1 | 1 (100.0 %) | - | 0.953 | 0.0534 | 10.5 | 1.36 | 145 |
| genus 4+ | 3 | 1 (33.3 %) | - | 0.924 | 0.0944 | 14.3 | 1.43 | 311 |

