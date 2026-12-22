# QuadRemesher against retries

Success = closed, manifold, the input's Euler characteristic (external tools: quadeval; ours: QuadRemesher's own status, which checks the same).

Clean = closed manifold of the input's topology, no folded or degenerate face, not inside out, certified two-sided distance at most one target edge (tools/QuadJudge). At density = within a factor 2 of area / edge^2 faces.

| tool | models | closed | closed, at density | clean | clean, at density | clean, at density, no self-intersection | folded | too far | folded or too far | median distance of the clean (edges) |
|---|---|---|---|---|---|---|---|---|---|---|
| ours | 40 | 13 (32.5 %) | 13 (32.5 %) | 0 (0.0 %) | 0 (0.0 %) | 0 (0.0 %) | 2 | 11 | 13 | - |
| retries | 40 | 39 (97.5 %) | 14 (35.0 %) | 35 (87.5 %) | 13 (32.5 %) | 5 (12.5 %) | 3 | 0 | 3 | 0.581 |

- ours, closed but not clean: distance 11, layered 1, crossed face 1; folds put into its clean results on purpose: 0 of 0 found
- retries, closed but not clean: layered 3, crossed face 1, against the input 1, degenerate face 1; folds put into its clean results on purpose: 636 of 651 found

## ours

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| all | 40 | 13 (32.5 %) | 0.819 | 0.853 | 0.144 | 22.8 | 1.52 | 3.55 |

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| 10-40k | 16 | 4 (25.0 %) | 0.81 | 0.861 | 0.127 | 23.3 | 1.48 | 3.51 |
| 2-10k | 10 | 3 (30.0 %) | 0.642 | 0.858 | 0.144 | 24.1 | 1.6 | 3.32 |
| 40-100k | 6 | 4 (66.7 %) | 0.81 | 0.846 | 0.155 | 22.6 | 1.54 | 5 |
| <2k | 6 | 1 (16.7 %) | 0.859 | 0.829 | 0.19 | 24.2 | 1.52 | 2.36 |
| >100k | 2 | 1 (50.0 %) | 0.832 | 0.94 | 0.0659 | 18.2 | 1.42 | 8.41 |

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| genus 0 | 14 | 9 (64.3 %) | 0.764 | 0.853 | 0.132 | 22.4 | 1.48 | 3.73 |
| genus 1 | 7 | 2 (28.6 %) | 0.926 | 0.858 | 0.138 | 23.1 | 1.56 | 3.54 |
| genus 2-3 | 5 | 2 (40.0 %) | 0.846 | 0.806 | 0.209 | 26.6 | 1.67 | 4.81 |
| genus 4+ | 14 | 0 (0.0 %) | - | - | - | - | - | 3.31 |

## retries

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| all | 40 | 39 (97.5 %) | 3.63 | 1 | 0.313 | 50.2 | 12.9 | 28.7 |

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| 10-40k | 16 | 16 (100.0 %) | 3.49 | 1 | 0.313 | 50 | 14.4 | 17.3 |
| 2-10k | 10 | 10 (100.0 %) | 2.63 | 1 | 0.334 | 55.7 | 16.9 | 36.8 |
| 40-100k | 6 | 5 (83.3 %) | 2.22 | 1 | 0.301 | 49.1 | 12 | 39.7 |
| <2k | 6 | 6 (100.0 %) | 5.74 | 1 | 0.259 | 49.4 | 9.6 | 26.3 |
| >100k | 2 | 2 (100.0 %) | 3.21 | 1 | 0.306 | 48.2 | 13.2 | 83.6 |

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| genus ? | 40 | 39 (97.5 %) | 3.63 | 1 | 0.313 | 50.2 | 12.9 | 28.7 |

