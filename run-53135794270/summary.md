# QuadRemesher against 

Success = closed, manifold, the input's Euler characteristic (external tools: quadeval; ours: QuadRemesher's own status, which checks the same).

Clean = closed manifold of the input's topology, no folded or degenerate face, not inside out, certified two-sided distance at most one target edge (tools/QuadJudge). At density = within a factor 2 of area / edge^2 faces.

| tool | models | closed | closed, at density | clean | clean, at density | clean, at density, no self-intersection | folded | too far | folded or too far | median distance of the clean (edges) |
|---|---|---|---|---|---|---|---|---|---|---|
| ours | 100 | 67 (67.0 %) | 67 (67.0 %) | 66 (66.0 %) | 66 (66.0 %) | 63 (63.0 %) | 0 | 1 | 1 | 0.57 |

- ours, closed but not clean: distance 1; folds put into its clean results on purpose: 1013 of 1031 found

## ours

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| all | 100 | 67 (67.0 %) | 0.961 | 0.869 | 0.141 | 21.9 | 1.54 | 0 |

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| 10-40k | 28 | 18 (64.3 %) | 0.994 | 0.851 | 0.17 | 24.2 | 1.58 | 0 |
| 2-10k | 33 | 22 (66.7 %) | 0.957 | 0.872 | 0.143 | 21.9 | 1.53 | 0 |
| 40-100k | 15 | 11 (73.3 %) | 0.983 | 0.873 | 0.127 | 21.1 | 1.55 | 0 |
| <2k | 17 | 11 (64.7 %) | 0.934 | 0.857 | 0.165 | 21.2 | 1.55 | 0 |
| >100k | 7 | 5 (71.4 %) | 0.924 | 0.916 | 0.0947 | 21.7 | 1.48 | 0 |

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| genus 0 | 47 | 41 (87.2 %) | 0.95 | 0.879 | 0.135 | 21.7 | 1.51 | 0 |
| genus 1 | 17 | 14 (82.4 %) | 0.955 | 0.866 | 0.135 | 20.1 | 1.53 | 0 |
| genus 2-3 | 13 | 7 (53.8 %) | 0.967 | 0.851 | 0.194 | 26.8 | 1.65 | 0 |
| genus 4+ | 23 | 5 (21.7 %) | 0.982 | 0.814 | 0.224 | 26.9 | 1.66 | 0 |

