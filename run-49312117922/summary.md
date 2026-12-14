# QuadRemesher against Instant Meshes and QuadriFlow

Success = closed, manifold, the input's Euler characteristic (the same judge for every tool).

## ours

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| all | 163 | 55 (33.7 %) | - | 0.887 | 0.129 | 17.7 | 1.51 | 59.7 |

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| 10-40k | 46 | 15 (32.6 %) | - | 0.861 | 0.158 | 20.5 | 1.55 | 58.2 |
| 2-10k | 58 | 24 (41.4 %) | - | 0.901 | 0.117 | 17 | 1.47 | 46 |
| 40-100k | 25 | 1 (4.0 %) | - | 0.893 | 0.12 | 18.6 | 1.51 | 150 |
| <2k | 23 | 13 (56.5 %) | - | 0.892 | 0.131 | 16.8 | 1.54 | 49.6 |
| >100k | 11 | 2 (18.2 %) | - | 0.952 | 0.0536 | 10.6 | 1.36 | 235 |

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| genus 0 | 34 | 8 (23.5 %) | - | 0.901 | 0.112 | 17.1 | 1.47 | 57.8 |
| genus 1 | 16 | 8 (50.0 %) | - | 0.913 | 0.0976 | 14.4 | 1.46 | 47 |
| genus 2-3 | 19 | 7 (36.8 %) | - | 0.93 | 0.0781 | 14.8 | 1.46 | 63.6 |
| genus 4+ | 94 | 32 (34.0 %) | - | 0.87 | 0.153 | 19.6 | 1.55 | 61.5 |

