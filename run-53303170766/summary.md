# QuadRemesher against 

Success = closed, manifold, the input's Euler characteristic (external tools: quadeval; ours: QuadRemesher's own status, which checks the same).

Clean = closed manifold of the input's topology, no folded or degenerate face, not inside out, certified two-sided distance at most one target edge (tools/QuadJudge). At density = within a factor 2 of area / edge^2 faces.

| tool | models | closed | closed, at density | clean | clean, at density | clean, at density, no self-intersection | folded | too far | folded or too far | median distance of the clean (edges) |
|---|---|---|---|---|---|---|---|---|---|---|
| ours | 100 | 59 (59.0 %) | 59 (59.0 %) | 56 (56.0 %) | 56 (56.0 %) | 54 (54.0 %) | 0 | 3 | 3 | 0.605 |

- ours, closed but not clean: distance 3; folds put into its clean results on purpose: 862 of 881 found

## ours

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| all | 100 | 59 (59.0 %) | 0.96 | 0.862 | 0.156 | 22.7 | 1.55 | 0 |

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| 10-40k | 24 | 13 (54.2 %) | 0.96 | 0.845 | 0.166 | 22.4 | 1.52 | 0 |
| 2-10k | 49 | 25 (51.0 %) | 0.96 | 0.863 | 0.156 | 22.4 | 1.54 | 0 |
| <2k | 24 | 19 (79.2 %) | 0.951 | 0.862 | 0.153 | 22.7 | 1.56 | 0 |
| >100k | 3 | 2 (66.7 %) | 0.967 | 0.851 | 0.165 | 23.3 | 1.55 | 0 |

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| genus 0 | 42 | 32 (76.2 %) | 0.96 | 0.867 | 0.148 | 21.1 | 1.55 | 0 |
| genus 1 | 14 | 13 (92.9 %) | 0.966 | 0.878 | 0.142 | 23 | 1.52 | 0 |
| genus 2-3 | 13 | 7 (53.8 %) | 0.951 | 0.86 | 0.154 | 22.4 | 1.52 | 0 |
| genus 4+ | 31 | 7 (22.6 %) | 0.964 | 0.772 | 0.257 | 26.2 | 1.63 | 0 |

