# QuadRemesher against 

Success = closed, manifold, the input's Euler characteristic (external tools: quadeval; ours: QuadRemesher's own status, which checks the same).

Clean = closed manifold of the input's topology, no folded or degenerate face, not inside out, certified two-sided distance at most one target edge (tools/QuadJudge). At density = within a factor 2 of area / edge^2 faces.

| tool | models | closed | closed, at density | clean | clean, at density | clean, at density, no self-intersection | folded | too far | folded or too far | median distance of the clean (edges) |
|---|---|---|---|---|---|---|---|---|---|---|
| ours | 53 | 39 (73.6 %) | 39 (73.6 %) | 38 (71.7 %) | 38 (71.7 %) | 33 (62.3 %) | 0 | 1 | 1 | 0.599 |

- ours, closed but not clean: distance 1; folds put into its clean results on purpose: 560 of 573 found

## ours

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| all | 53 | 39 (73.6 %) | 0.969 | 0.866 | 0.156 | 22.3 | 1.54 | 4.01 |

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| 10-40k | 10 | 8 (80.0 %) | 0.949 | 0.854 | 0.15 | 19.7 | 1.48 | 4.08 |
| 2-10k | 26 | 18 (69.2 %) | 0.983 | 0.859 | 0.164 | 22.8 | 1.57 | 4.19 |
| <2k | 16 | 12 (75.0 %) | 0.973 | 0.882 | 0.13 | 22.7 | 1.55 | 3.73 |
| >100k | 1 | 1 (100.0 %) | 0.974 | 0.856 | 0.139 | 22.1 | 1.73 | 4.52 |

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| genus 0 | 17 | 16 (94.1 %) | 0.968 | 0.873 | 0.132 | 21.5 | 1.51 | 3.25 |
| genus 1 | 9 | 8 (88.9 %) | 1.02 | 0.797 | 0.197 | 18.9 | 1.48 | 4.19 |
| genus 2-3 | 11 | 10 (90.9 %) | 0.936 | 0.882 | 0.131 | 23.2 | 1.53 | 3.86 |
| genus 4+ | 16 | 5 (31.2 %) | 1.05 | 0.858 | 0.18 | 23.3 | 1.63 | 4.87 |

