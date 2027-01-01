# QuadRemesher against 

Success = closed, manifold, the input's Euler characteristic (external tools: quadeval; ours: QuadRemesher's own status, which checks the same).

Clean = closed manifold of the input's topology, no folded or degenerate face, not inside out, certified two-sided distance at most one target edge (tools/QuadJudge). At density = within a factor 2 of area / edge^2 faces.

| tool | models | closed | closed, at density | clean | clean, at density | clean, at density, no self-intersection | folded | too far | folded or too far | median distance of the clean (edges) |
|---|---|---|---|---|---|---|---|---|---|---|
| ours | 76 | 45 (59.2 %) | 45 (59.2 %) | 42 (55.3 %) | 42 (55.3 %) | 38 (50.0 %) | 0 | 3 | 3 | 0.613 |

- ours, closed but not clean: distance 3; folds put into its clean results on purpose: 608 of 630 found

## ours

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| all | 76 | 45 (59.2 %) | 0.965 | 0.823 | 0.183 | 24.1 | 1.59 | 0 |

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| 10-40k | 10 | 8 (80.0 %) | 0.993 | 0.859 | 0.178 | 24.7 | 1.56 | 0 |
| 2-10k | 44 | 26 (59.1 %) | 0.949 | 0.841 | 0.176 | 23.6 | 1.59 | 0 |
| <2k | 20 | 11 (55.0 %) | 0.928 | 0.811 | 0.205 | 24.7 | 1.61 | 0 |
| >100k | 2 | 0 (0.0 %) | - | - | - | - | - | 0 |

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| genus 0 | 34 | 28 (82.4 %) | 0.956 | 0.86 | 0.162 | 23.1 | 1.57 | 0 |
| genus 1 | 10 | 8 (80.0 %) | 0.946 | 0.834 | 0.204 | 24.6 | 1.62 | 0 |
| genus 2-3 | 2 | 1 (50.0 %) | 1.01 | 0.81 | 0.205 | 21.6 | 1.54 | 0 |
| genus 4+ | 30 | 8 (26.7 %) | 0.991 | 0.8 | 0.232 | 26.8 | 1.68 | 0 |

