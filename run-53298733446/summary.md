# QuadRemesher against plain, quadriflow, quadwild

Success = closed, manifold, the input's Euler characteristic (external tools: quadeval; ours: QuadRemesher's own status, which checks the same).

Clean = closed manifold of the input's topology, no folded or degenerate face, not inside out, certified two-sided distance at most one target edge (tools/QuadJudge). At density = within a factor 2 of area / edge^2 faces.

| tool | models | closed | closed, at density | clean | clean, at density | clean, at density, no self-intersection | folded | too far | folded or too far | median distance of the clean (edges) |
|---|---|---|---|---|---|---|---|---|---|---|
| plain | 5 | 3 (60.0 %) | 3 (60.0 %) | 3 (60.0 %) | 3 (60.0 %) | 3 (60.0 %) | 0 | 0 | 0 | 0.552 |
| quadriflow | 5 | 3 (60.0 %) | 3 (60.0 %) | 2 (40.0 %) | 2 (40.0 %) | 2 (40.0 %) | 1 | 1 | 1 | 0.65 |
| quadwild | 5 | 4 (80.0 %) | 1 (20.0 %) | 1 (20.0 %) | 0 (0.0 %) | 0 (0.0 %) | 3 | 1 | 3 | 0.866 |

- plain, closed but not clean: none; folds put into its clean results on purpose: 35 of 36 found
- quadriflow, closed but not clean: crossed face 1, layered 1, distance 1; folds put into its clean results on purpose: 29 of 29 found
- quadwild, closed but not clean: layered 3, crossed face 2, against the input 2, degenerate face 1, distance 1; folds put into its clean results on purpose: 3 of 3 found

## plain

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| all | 5 | 3 (60.0 %) | 0.898 | 0.806 | 0.225 | 28.8 | 1.7 | 5.17 |

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| 10-40k | 1 | 0 (0.0 %) | - | - | - | - | - | 4.9 |
| 2-10k | 3 | 2 (66.7 %) | 1.27 | 0.731 | 0.274 | 33.3 | 1.72 | 5.17 |
| >100k | 1 | 1 (100.0 %) | 0.895 | 0.873 | 0.129 | 23.3 | 1.55 | 20 |

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| genus 0 | 1 | 1 (100.0 %) | 0.895 | 0.873 | 0.129 | 23.3 | 1.55 | 20 |
| genus 1 | 2 | 2 (100.0 %) | 1.27 | 0.731 | 0.274 | 33.3 | 1.72 | 3.87 |
| genus 4+ | 2 | 0 (0.0 %) | - | - | - | - | - | 5.19 |

## quadriflow

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| all | 5 | 3 (60.0 %) | 1.04 | 1 | 0.0138 | 19.6 | 1.61 | 0.731 |

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| 10-40k | 1 | 0 (0.0 %) | - | - | - | - | - | 0.731 |
| 2-10k | 3 | 2 (66.7 %) | 1.07 | 1 | 0.0815 | 36.8 | 2.28 | 0.67 |
| >100k | 1 | 1 (100.0 %) | 0.877 | 1 | 0.0107 | 19.6 | 1.61 | 18.3 |

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| genus 0 | 1 | 1 (100.0 %) | 0.877 | 1 | 0.0107 | 19.6 | 1.61 | 18.3 |
| genus 1 | 2 | 2 (100.0 %) | 1.07 | 1 | 0.0815 | 36.8 | 2.28 | 0.503 |
| genus 4+ | 2 | 0 (0.0 %) | - | - | - | - | - | 0.994 |

## quadwild

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| all | 5 | 4 (80.0 %) | 1.8 | 1 | 0.11 | 59 | 4.69 | 9.78 |

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| 10-40k | 1 | 1 (100.0 %) | 1.1 | 1 | 0.11 | 49.1 | 3.85 | 6.61 |
| 2-10k | 3 | 2 (66.7 %) | 3.36 | 1 | 0.117 | 69.2 | 6.4 | 17 |
| >100k | 1 | 1 (100.0 %) | 0.126 | 1 | 0.0734 | 31.3 | 1.96 | 8.55 |

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| genus 0 | 1 | 1 (100.0 %) | 0.126 | 1 | 0.0734 | 31.3 | 1.96 | 8.55 |
| genus 1 | 2 | 1 (50.0 %) | 2.51 | 1 | 0.124 | 68.9 | 5.54 | 13.4 |
| genus 4+ | 2 | 2 (100.0 %) | 2.66 | 1 | 0.11 | 59.3 | 5.56 | 74 |

