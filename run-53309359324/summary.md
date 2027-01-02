# QuadRemesher against 

Success = closed, manifold, the input's Euler characteristic (external tools: quadeval; ours: QuadRemesher's own status, which checks the same).

Clean = closed manifold of the input's topology, no folded or degenerate face, not inside out, certified two-sided distance at most one target edge (tools/QuadJudge). At density = within a factor 2 of area / edge^2 faces.

| tool | models | closed | closed, at density | clean | clean, at density | clean, at density, no self-intersection | folded | too far | folded or too far | median distance of the clean (edges) |
|---|---|---|---|---|---|---|---|---|---|---|
| ours | 100 | 67 (67.0 %) | 67 (67.0 %) | 66 (66.0 %) | 66 (66.0 %) | 65 (65.0 %) | 0 | 1 | 1 | 0.576 |

- ours, closed but not clean: distance 1; folds put into its clean results on purpose: 908 of 943 found

## ours

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| all | 100 | 67 (67.0 %) | 0.938 | 0.857 | 0.16 | 23.5 | 1.56 | 0 |

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| 10-40k | 19 | 10 (52.6 %) | 0.953 | 0.869 | 0.132 | 21.4 | 1.51 | 0 |
| 2-10k | 59 | 41 (69.5 %) | 0.928 | 0.859 | 0.162 | 23.2 | 1.55 | 0 |
| <2k | 20 | 15 (75.0 %) | 0.965 | 0.841 | 0.179 | 23.7 | 1.59 | 0 |
| >100k | 2 | 1 (50.0 %) | 0.917 | 0.864 | 0.152 | 24 | 1.56 | 0 |

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| genus 0 | 45 | 36 (80.0 %) | 0.935 | 0.872 | 0.136 | 22.9 | 1.53 | 0 |
| genus 1 | 25 | 17 (68.0 %) | 0.946 | 0.83 | 0.181 | 24.7 | 1.61 | 0 |
| genus 2-3 | 11 | 10 (90.9 %) | 0.968 | 0.857 | 0.184 | 23.6 | 1.62 | 0 |
| genus 4+ | 19 | 4 (21.1 %) | 0.974 | 0.813 | 0.258 | 23.2 | 1.6 | 0 |

