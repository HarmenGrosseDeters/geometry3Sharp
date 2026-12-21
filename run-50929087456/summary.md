# QuadRemesher against 

Success = closed, manifold, the input's Euler characteristic (external tools: quadeval; ours: QuadRemesher's own status, which checks the same).

Clean = closed manifold of the input's topology, no folded or degenerate face, not inside out, certified two-sided distance at most one target edge (tools/QuadJudge). At density = within a factor 2 of area / edge^2 faces.

| tool | models | closed | closed, at density | clean | clean, at density | clean, at density, no self-intersection | folded | too far | folded or too far | median distance of the clean (edges) |
|---|---|---|---|---|---|---|---|---|---|---|
| ours | 11 | 11 (100.0 %) | 2 (18.2 %) | 2 (18.2 %) | 1 (9.1 %) | 0 (0.0 %) | 9 | 0 | 9 | 0.557 |

- ours, closed but not clean: layered 9, crossed face 7; folds put into its clean results on purpose: 39 of 40 found

## ours

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| all | 11 | 11 (100.0 %) | 3.37 | 1 | 0.583 | 83.6 | 9.5 | 4.04 |

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| 10-40k | 5 | 5 (100.0 %) | 6.46 | 1 | 0.602 | 83.7 | 9.54 | 4.04 |
| 2-10k | 2 | 2 (100.0 %) | 2.58 | 1 | 0.486 | 76.7 | 7.11 | 2.02 |
| 40-100k | 3 | 3 (100.0 %) | 3.32 | 1 | 0.599 | 75 | 7.09 | 6.52 |
| <2k | 1 | 1 (100.0 %) | 1.66 | 1 | 0.304 | 75 | 4.93 | 1.83 |

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| genus 0 | 5 | 5 (100.0 %) | 2.54 | 1 | 0.583 | 75 | 5.17 | 6.17 |
| genus 1 | 3 | 3 (100.0 %) | 3.59 | 1 | 0.569 | 83.6 | 9.5 | 3.74 |
| genus 2-3 | 1 | 1 (100.0 %) | 6.56 | 1 | 0.644 | 83.7 | 9.54 | 4.04 |
| genus 4+ | 2 | 2 (100.0 %) | 4.92 | 1 | 0.613 | 85.7 | 12.7 | 3.27 |

