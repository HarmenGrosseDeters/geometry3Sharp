# QuadRemesher against crease, plain

Success = closed, manifold, the input's Euler characteristic (external tools: quadeval; ours: QuadRemesher's own status, which checks the same).

Clean = closed manifold of the input's topology, no folded or degenerate face, not inside out, certified two-sided distance at most one target edge (tools/QuadJudge). At density = within a factor 2 of area / edge^2 faces.

| tool | models | closed | closed, at density | clean | clean, at density | clean, at density, no self-intersection | folded | too far | folded or too far | median distance of the clean (edges) |
|---|---|---|---|---|---|---|---|---|---|---|
| crease | 5 | 1 (20.0 %) | 1 (20.0 %) | 0 (0.0 %) | 0 (0.0 %) | 0 (0.0 %) | 0 | 1 | 1 | - |
| plain | 5 | 3 (60.0 %) | 3 (60.0 %) | 3 (60.0 %) | 3 (60.0 %) | 3 (60.0 %) | 0 | 0 | 0 | 0.437 |

- crease, closed but not clean: distance 1; folds put into its clean results on purpose: 0 of 0 found
- plain, closed but not clean: none; folds put into its clean results on purpose: 36 of 37 found

## crease

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| all | 5 | 1 (20.0 %) | 0.816 | 0.579 | 0.394 | 56 | 3.31 | 5.22 |

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| 10-40k | 1 | 0 (0.0 %) | - | - | - | - | - | 5.22 |
| 2-10k | 3 | 0 (0.0 %) | - | - | - | - | - | 3.63 |
| >100k | 1 | 1 (100.0 %) | 0.816 | 0.579 | 0.394 | 56 | 3.31 | 48.6 |

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| genus 0 | 1 | 1 (100.0 %) | 0.816 | 0.579 | 0.394 | 56 | 3.31 | 48.6 |
| genus 1 | 2 | 0 (0.0 %) | - | - | - | - | - | 3.53 |
| genus 4+ | 2 | 0 (0.0 %) | - | - | - | - | - | 5.26 |

## plain

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| all | 5 | 3 (60.0 %) | 1.17 | 0.806 | 0.225 | 23.3 | 1.58 | 6.07 |

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| 10-40k | 1 | 0 (0.0 %) | - | - | - | - | - | 6.07 |
| 2-10k | 3 | 2 (66.7 %) | 1.41 | 0.751 | 0.266 | 22.4 | 1.64 | 5.64 |
| >100k | 1 | 1 (100.0 %) | 0.895 | 0.873 | 0.129 | 23.3 | 1.55 | 19.1 |

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| genus 0 | 1 | 1 (100.0 %) | 0.895 | 0.873 | 0.129 | 23.3 | 1.55 | 19.1 |
| genus 1 | 2 | 2 (100.0 %) | 1.41 | 0.751 | 0.266 | 22.4 | 1.64 | 4.87 |
| genus 4+ | 2 | 0 (0.0 %) | - | - | - | - | - | 6.17 |

