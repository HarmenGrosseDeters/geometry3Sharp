# QuadRemesher against retries

Success = closed, manifold, the input's Euler characteristic (external tools: quadeval; ours: QuadRemesher's own status, which checks the same).

Clean = closed manifold of the input's topology, no folded or degenerate face, not inside out, certified two-sided distance at most one target edge (tools/QuadJudge). At density = within a factor 2 of area / edge^2 faces.

| tool | models | closed | closed, at density | clean | clean, at density | clean, at density, no self-intersection | folded | too far | folded or too far | median distance of the clean (edges) |
|---|---|---|---|---|---|---|---|---|---|---|
| ours | 5 | 1 (20.0 %) | 1 (20.0 %) | 0 (0.0 %) | 0 (0.0 %) | 0 (0.0 %) | 0 | 1 | 1 | - |
| retries | 5 | 5 (100.0 %) | 3 (60.0 %) | 4 (80.0 %) | 3 (60.0 %) | 1 (20.0 %) | 1 | 0 | 1 | 0.676 |

- ours, closed but not clean: distance 1; folds put into its clean results on purpose: 0 of 0 found
- retries, closed but not clean: crossed face 1, layered 1; folds put into its clean results on purpose: 66 of 68 found

## ours

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| all | 5 | 1 (20.0 %) | 0.58 | 0.862 | 0.153 | 22.5 | 1.58 | 6.02 |

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| 10-40k | 1 | 0 (0.0 %) | - | - | - | - | - | 2.93 |
| 2-10k | 1 | 0 (0.0 %) | - | - | - | - | - | 2.85 |
| <2k | 1 | 0 (0.0 %) | - | - | - | - | - | 6.02 |
| >100k | 2 | 1 (50.0 %) | 0.58 | 0.862 | 0.153 | 22.5 | 1.58 | 9.74 |

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| genus 0 | 1 | 1 (100.0 %) | 0.58 | 0.862 | 0.153 | 22.5 | 1.58 | 8.32 |
| genus 2-3 | 2 | 0 (0.0 %) | - | - | - | - | - | 8.59 |
| genus 4+ | 2 | 0 (0.0 %) | - | - | - | - | - | 2.89 |

## retries

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| all | 5 | 5 (100.0 %) | 1.85 | 1 | 0.339 | 67.3 | 6.58 | 16.5 |

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| 10-40k | 1 | 1 (100.0 %) | 1.73 | 1 | 0.35 | 67.5 | 8.44 | 8.69 |
| 2-10k | 1 | 1 (100.0 %) | 2.76 | 1 | 0.374 | 67.3 | 7.03 | 14 |
| <2k | 1 | 1 (100.0 %) | 1 | 1 | 0.295 | 61.1 | 5.39 | 16.5 |
| >100k | 2 | 2 (100.0 %) | 3.49 | 1 | 0.295 | 66.2 | 6.09 | 183 |

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| genus ? | 5 | 5 (100.0 %) | 1.85 | 1 | 0.339 | 67.3 | 6.58 | 16.5 |

