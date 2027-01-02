# QuadRemesher against crease, plain

Success = closed, manifold, the input's Euler characteristic (external tools: quadeval; ours: QuadRemesher's own status, which checks the same).

Clean = closed manifold of the input's topology, no folded or degenerate face, not inside out, certified two-sided distance at most one target edge (tools/QuadJudge). At density = within a factor 2 of area / edge^2 faces.

| tool | models | closed | closed, at density | clean | clean, at density | clean, at density, no self-intersection | folded | too far | folded or too far | median distance of the clean (edges) |
|---|---|---|---|---|---|---|---|---|---|---|
| crease | 150 | 36 (24.0 %) | 36 (24.0 %) | 32 (21.3 %) | 32 (21.3 %) | 29 (19.3 %) | 0 | 4 | 4 | 0.493 |
| plain | 150 | 99 (66.0 %) | 99 (66.0 %) | 93 (62.0 %) | 93 (62.0 %) | 86 (57.3 %) | 0 | 6 | 6 | 0.575 |

- crease, closed but not clean: distance 4; folds put into its clean results on purpose: 542 of 545 found
- plain, closed but not clean: distance 6; folds put into its clean results on purpose: 1476 of 1510 found

## crease

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| all | 150 | 36 (24.0 %) | 0.996 | 0.836 | 0.152 | 25 | 1.77 | 5.35 |

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| 10-40k | 22 | 4 (18.2 %) | 1.2 | 0.77 | 0.195 | 32.8 | 2 | 7.15 |
| 2-10k | 83 | 21 (25.3 %) | 0.995 | 0.836 | 0.151 | 24.6 | 1.75 | 5.19 |
| <2k | 38 | 9 (23.7 %) | 0.993 | 0.855 | 0.151 | 22.7 | 1.7 | 4.82 |
| >100k | 7 | 2 (28.6 %) | 1.13 | 0.82 | 0.158 | 29.5 | 1.91 | 15.3 |

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| genus 0 | 58 | 19 (32.8 %) | 1.01 | 0.863 | 0.143 | 22.7 | 1.7 | 4.78 |
| genus 1 | 30 | 12 (40.0 %) | 1 | 0.814 | 0.181 | 25.5 | 1.89 | 5.6 |
| genus 2-3 | 22 | 5 (22.7 %) | 0.917 | 0.818 | 0.167 | 27.8 | 1.96 | 5.54 |
| genus 4+ | 40 | 0 (0.0 %) | - | - | - | - | - | 5.87 |

## plain

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| all | 150 | 99 (66.0 %) | 0.966 | 0.867 | 0.139 | 22.3 | 1.52 | 5.57 |

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| 10-40k | 22 | 13 (59.1 %) | 0.939 | 0.88 | 0.127 | 22.7 | 1.52 | 5.59 |
| 2-10k | 83 | 53 (63.9 %) | 0.992 | 0.877 | 0.135 | 21.5 | 1.52 | 5.75 |
| <2k | 38 | 27 (71.1 %) | 0.953 | 0.851 | 0.15 | 24.3 | 1.59 | 4.13 |
| >100k | 7 | 6 (85.7 %) | 0.951 | 0.864 | 0.141 | 21.9 | 1.52 | 13.2 |

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| genus 0 | 58 | 48 (82.8 %) | 0.984 | 0.881 | 0.126 | 21.8 | 1.51 | 5.17 |
| genus 1 | 30 | 26 (86.7 %) | 0.961 | 0.863 | 0.141 | 22.8 | 1.54 | 3.83 |
| genus 2-3 | 22 | 16 (72.7 %) | 0.965 | 0.871 | 0.141 | 22.7 | 1.52 | 4.97 |
| genus 4+ | 40 | 9 (22.5 %) | 0.941 | 0.845 | 0.194 | 25.7 | 1.6 | 6.71 |

