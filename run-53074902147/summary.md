# QuadRemesher against 

Success = closed, manifold, the input's Euler characteristic (external tools: quadeval; ours: QuadRemesher's own status, which checks the same).

Clean = closed manifold of the input's topology, no folded or degenerate face, not inside out, certified two-sided distance at most one target edge (tools/QuadJudge). At density = within a factor 2 of area / edge^2 faces.

| tool | models | closed | closed, at density | clean | clean, at density | clean, at density, no self-intersection | folded | too far | folded or too far | median distance of the clean (edges) |
|---|---|---|---|---|---|---|---|---|---|---|
| ours | 100 | 67 (67.0 %) | 67 (67.0 %) | 67 (67.0 %) | 67 (67.0 %) | 60 (60.0 %) | 0 | 0 | 0 | 0.578 |

- ours, closed but not clean: none; folds put into its clean results on purpose: 1048 of 1070 found

## ours

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| all | 100 | 67 (67.0 %) | 0.969 | 0.852 | 0.151 | 22.8 | 1.55 | 4.94 |

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| 10-40k | 20 | 9 (45.0 %) | 0.981 | 0.852 | 0.149 | 22.4 | 1.54 | 5.96 |
| 2-10k | 57 | 39 (68.4 %) | 0.969 | 0.851 | 0.152 | 23.2 | 1.56 | 4.48 |
| <2k | 21 | 18 (85.7 %) | 0.967 | 0.863 | 0.154 | 21.9 | 1.51 | 4.29 |
| >100k | 2 | 1 (50.0 %) | 0.925 | 0.893 | 0.114 | 19.8 | 1.48 | 31.3 |

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| genus 0 | 40 | 32 (80.0 %) | 0.955 | 0.856 | 0.149 | 22.8 | 1.54 | 3.61 |
| genus 1 | 28 | 23 (82.1 %) | 0.976 | 0.849 | 0.162 | 22.5 | 1.54 | 4.58 |
| genus 2-3 | 7 | 6 (85.7 %) | 0.96 | 0.864 | 0.137 | 23.5 | 1.51 | 3.73 |
| genus 4+ | 25 | 6 (24.0 %) | 1.06 | 0.86 | 0.189 | 23.3 | 1.61 | 6.53 |

