# QuadRemesher against quadwild

Success = closed, manifold, the input's Euler characteristic (the same judge for every tool).

## ours

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| all | 8 | 1 (12.5 %) | - | 0.93 | 0.0686 | 10.1 | 1.35 | 3.16 |

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| 10-40k | 3 | 0 (0.0 %) | - | - | - | - | - | 0.974 |
| 2-10k | 1 | 0 (0.0 %) | - | - | - | - | - | 0.445 |
| 40-100k | 2 | 1 (50.0 %) | - | 0.93 | 0.0686 | 10.1 | 1.35 | 7.16 |
| <2k | 1 | 0 (0.0 %) | - | - | - | - | - | 0.188 |
| >100k | 1 | 0 (0.0 %) | - | - | - | - | - | 94.9 |

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| genus 0 | 2 | 1 (50.0 %) | - | 0.93 | 0.0686 | 10.1 | 1.35 | 3.16 |
| genus 1 | 1 | 0 (0.0 %) | - | - | - | - | - | 8.98 |
| genus 2-3 | 5 | 0 (0.0 %) | - | - | - | - | - | 0.896 |

## quadwild

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| all | 8 | 1 (12.5 %) | 0.034 | 1 | 0.0694 | 82 | 16.4 | 27.3 |

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| 10-40k | 3 | 1 (33.3 %) | 0.034 | 1 | 0.0694 | 82 | 16.4 | 11.5 |
| 2-10k | 1 | 0 (0.0 %) | - | - | - | - | - | 11.9 |
| 40-100k | 2 | 0 (0.0 %) | - | - | - | - | - | 27.3 |
| <2k | 1 | 0 (0.0 %) | - | - | - | - | - | 39.7 |
| >100k | 1 | 0 (0.0 %) | - | - | - | - | - | 70.9 |

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| genus 0 | 2 | 1 (50.0 %) | 0.034 | 1 | 0.0694 | 82 | 16.4 | 15.5 |
| genus 1 | 1 | 0 (0.0 %) | - | - | - | - | - | 35.1 |
| genus 2-3 | 5 | 0 (0.0 %) | - | - | - | - | - | 39.7 |

