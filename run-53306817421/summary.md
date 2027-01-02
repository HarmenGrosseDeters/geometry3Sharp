# QuadRemesher against 

Success = closed, manifold, the input's Euler characteristic (external tools: quadeval; ours: QuadRemesher's own status, which checks the same).

Clean = closed manifold of the input's topology, no folded or degenerate face, not inside out, certified two-sided distance at most one target edge (tools/QuadJudge). At density = within a factor 2 of area / edge^2 faces.

| tool | models | closed | closed, at density | clean | clean, at density | clean, at density, no self-intersection | folded | too far | folded or too far | median distance of the clean (edges) |
|---|---|---|---|---|---|---|---|---|---|---|
| ours | 100 | 63 (63.0 %) | 63 (63.0 %) | 60 (60.0 %) | 60 (60.0 %) | 56 (56.0 %) | 0 | 3 | 3 | 0.592 |

- ours, closed but not clean: distance 3; folds put into its clean results on purpose: 870 of 891 found

## ours

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| all | 100 | 63 (63.0 %) | 0.953 | 0.869 | 0.143 | 22.7 | 1.56 | 0 |

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| 10-40k | 24 | 18 (75.0 %) | 0.974 | 0.851 | 0.155 | 24.7 | 1.57 | 0 |
| 2-10k | 50 | 26 (52.0 %) | 0.945 | 0.878 | 0.131 | 22.5 | 1.52 | 0 |
| <2k | 25 | 18 (72.0 %) | 0.941 | 0.863 | 0.163 | 22.1 | 1.58 | 0 |
| >100k | 1 | 1 (100.0 %) | 0.921 | 0.787 | 0.23 | 28.7 | 1.67 | 0 |

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| genus 0 | 41 | 34 (82.9 %) | 0.96 | 0.873 | 0.139 | 21.9 | 1.52 | 0 |
| genus 1 | 16 | 11 (68.8 %) | 0.955 | 0.87 | 0.138 | 22.1 | 1.56 | 0 |
| genus 2-3 | 18 | 11 (61.1 %) | 0.944 | 0.855 | 0.149 | 25.6 | 1.6 | 0 |
| genus 4+ | 25 | 7 (28.0 %) | 0.961 | 0.772 | 0.252 | 26.6 | 1.68 | 0 |

