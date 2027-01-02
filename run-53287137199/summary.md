# QuadRemesher against 

Success = closed, manifold, the input's Euler characteristic (external tools: quadeval; ours: QuadRemesher's own status, which checks the same).

Clean = closed manifold of the input's topology, no folded or degenerate face, not inside out, certified two-sided distance at most one target edge (tools/QuadJudge). At density = within a factor 2 of area / edge^2 faces.

| tool | models | closed | closed, at density | clean | clean, at density | clean, at density, no self-intersection | folded | too far | folded or too far | median distance of the clean (edges) |
|---|---|---|---|---|---|---|---|---|---|---|
| ours | 100 | 61 (61.0 %) | 61 (61.0 %) | 59 (59.0 %) | 59 (59.0 %) | 56 (56.0 %) | 0 | 2 | 2 | 0.569 |

- ours, closed but not clean: distance 2; folds put into its clean results on purpose: 934 of 952 found

## ours

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| all | 100 | 61 (61.0 %) | 0.966 | 0.877 | 0.13 | 22.2 | 1.52 | 0 |

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| 10-40k | 15 | 8 (53.3 %) | 0.938 | 0.873 | 0.138 | 23.7 | 1.54 | 0 |
| 2-10k | 57 | 31 (54.4 %) | 0.987 | 0.879 | 0.12 | 21.1 | 1.5 | 0 |
| <2k | 26 | 20 (76.9 %) | 0.978 | 0.859 | 0.142 | 23.6 | 1.56 | 0 |
| >100k | 2 | 2 (100.0 %) | 0.955 | 0.899 | 0.101 | 19.4 | 1.49 | 0 |

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| genus 0 | 41 | 32 (78.0 %) | 0.964 | 0.878 | 0.126 | 21.5 | 1.52 | 0 |
| genus 1 | 21 | 17 (81.0 %) | 0.966 | 0.867 | 0.135 | 22.5 | 1.53 | 0 |
| genus 2-3 | 12 | 8 (66.7 %) | 0.978 | 0.909 | 0.107 | 20.2 | 1.49 | 0 |
| genus 4+ | 26 | 4 (15.4 %) | 0.948 | 0.853 | 0.172 | 26.1 | 1.63 | 0 |

