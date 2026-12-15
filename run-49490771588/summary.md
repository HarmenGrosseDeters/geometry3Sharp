# QuadRemesher against quadwild

Success = closed, manifold, the input's Euler characteristic (the same judge for every tool).

## quadwild

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| all | 64 | 35 (54.7 %) | 1.27 | 1 | 0.125 | 69.4 | 7.52 | 30.3 |

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| 10-40k | 22 | 13 (59.1 %) | 0.853 | 1 | 0.123 | 71.9 | 15.9 | 25.1 |
| 2-10k | 19 | 10 (52.6 %) | 1.7 | 1 | 0.136 | 66.6 | 6.32 | 36 |
| 40-100k | 7 | 2 (28.6 %) | 3.19 | 1 | 0.0839 | 70.5 | 5.73 | 62.5 |
| <2k | 8 | 6 (75.0 %) | 1.12 | 1 | 0.135 | 68.9 | 7.8 | 6.54 |
| >100k | 8 | 4 (50.0 %) | 1.32 | 1 | 0.126 | 66.7 | 5.39 | 60.9 |

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| genus 0 | 35 | 21 (60.0 %) | 1.09 | 1 | 0.125 | 71.9 | 7.52 | 36 |
| genus 1 | 12 | 7 (58.3 %) | 1.47 | 1 | 0.139 | 76 | 8.86 | 28.2 |
| genus 2-3 | 17 | 7 (41.2 %) | 1.47 | 1 | 0.0995 | 59.5 | 5.14 | 16.2 |

