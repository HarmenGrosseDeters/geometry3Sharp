# QuadRemesher against 

Success = closed, manifold, the input's Euler characteristic (external tools: quadeval; ours: QuadRemesher's own status, which checks the same).

Clean = closed manifold of the input's topology, no folded or degenerate face, not inside out, certified two-sided distance at most one target edge (tools/QuadJudge). At density = within a factor 2 of area / edge^2 faces.

| tool | models | closed | closed, at density | clean | clean, at density | clean, at density, no self-intersection | folded | too far | folded or too far | median distance of the clean (edges) |
|---|---|---|---|---|---|---|---|---|---|---|
| ours | 100 | 77 (77.0 %) | 77 (77.0 %) | 71 (71.0 %) | 71 (71.0 %) | 65 (65.0 %) | 0 | 6 | 6 | 0.597 |

- ours, closed but not clean: distance 6; folds put into its clean results on purpose: 1091 of 1117 found

## ours

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| all | 100 | 77 (77.0 %) | 0.965 | 0.853 | 0.157 | 22.3 | 1.54 | 0 |

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| 10-40k | 19 | 13 (68.4 %) | 0.969 | 0.874 | 0.129 | 21.8 | 1.52 | 0 |
| 2-10k | 54 | 44 (81.5 %) | 0.986 | 0.863 | 0.152 | 21.8 | 1.53 | 0 |
| <2k | 19 | 14 (73.7 %) | 0.931 | 0.8 | 0.212 | 24.6 | 1.63 | 0 |
| >100k | 8 | 6 (75.0 %) | 0.981 | 0.848 | 0.158 | 21.6 | 1.51 | 0 |

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| genus 0 | 36 | 34 (94.4 %) | 0.995 | 0.885 | 0.123 | 21.8 | 1.49 | 0 |
| genus 1 | 19 | 18 (94.7 %) | 0.94 | 0.847 | 0.151 | 22 | 1.56 | 0 |
| genus 2-3 | 24 | 18 (75.0 %) | 0.967 | 0.836 | 0.178 | 22.9 | 1.59 | 0 |
| genus 4+ | 21 | 7 (33.3 %) | 0.944 | 0.833 | 0.213 | 25.7 | 1.62 | 0 |

