# QuadRemesher against 

Success = closed, manifold, the input's Euler characteristic (external tools: quadeval; ours: QuadRemesher's own status, which checks the same).

Clean = closed manifold of the input's topology, no folded or degenerate face, not inside out, certified two-sided distance at most one target edge (tools/QuadJudge). At density = within a factor 2 of area / edge^2 faces.

| tool | models | closed | closed, at density | clean | clean, at density | clean, at density, no self-intersection | folded | too far | folded or too far | median distance of the clean (edges) |
|---|---|---|---|---|---|---|---|---|---|---|
| ours | 100 | 69 (69.0 %) | 69 (69.0 %) | 68 (68.0 %) | 68 (68.0 %) | 59 (59.0 %) | 0 | 1 | 1 | 0.593 |

- ours, closed but not clean: distance 1; folds put into its clean results on purpose: 954 of 974 found

## ours

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| all | 100 | 69 (69.0 %) | 0.963 | 0.858 | 0.151 | 22.3 | 1.56 | 4.37 |

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| 10-40k | 18 | 11 (61.1 %) | 0.964 | 0.87 | 0.146 | 22.3 | 1.56 | 5.07 |
| 2-10k | 53 | 35 (66.0 %) | 0.974 | 0.848 | 0.152 | 24 | 1.56 | 4.5 |
| <2k | 28 | 23 (82.1 %) | 0.937 | 0.863 | 0.152 | 22.3 | 1.58 | 3.33 |
| >100k | 1 | 0 (0.0 %) | - | - | - | - | - | 26.8 |

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| genus 0 | 33 | 31 (93.9 %) | 0.959 | 0.865 | 0.146 | 21.9 | 1.54 | 3.18 |
| genus 1 | 23 | 20 (87.0 %) | 0.971 | 0.873 | 0.136 | 21.5 | 1.51 | 3.88 |
| genus 2-3 | 12 | 10 (83.3 %) | 0.924 | 0.833 | 0.187 | 25.4 | 1.64 | 3.66 |
| genus 4+ | 32 | 8 (25.0 %) | 0.972 | 0.853 | 0.187 | 25.3 | 1.62 | 5.06 |

