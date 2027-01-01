# QuadRemesher against 

Success = closed, manifold, the input's Euler characteristic (external tools: quadeval; ours: QuadRemesher's own status, which checks the same).

Clean = closed manifold of the input's topology, no folded or degenerate face, not inside out, certified two-sided distance at most one target edge (tools/QuadJudge). At density = within a factor 2 of area / edge^2 faces.

| tool | models | closed | closed, at density | clean | clean, at density | clean, at density, no self-intersection | folded | too far | folded or too far | median distance of the clean (edges) |
|---|---|---|---|---|---|---|---|---|---|---|
| ours | 99 | 60 (60.6 %) | 60 (60.6 %) | 55 (55.6 %) | 55 (55.6 %) | 51 (51.5 %) | 0 | 5 | 5 | 0.628 |

- ours, closed but not clean: distance 5; folds put into its clean results on purpose: 833 of 853 found

## ours

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| all | 99 | 60 (60.6 %) | 0.965 | 0.863 | 0.149 | 22.8 | 1.57 | 0 |

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| 10-40k | 16 | 7 (43.8 %) | 0.931 | 0.879 | 0.129 | 22.4 | 1.49 | 0 |
| 2-10k | 54 | 33 (61.1 %) | 0.964 | 0.855 | 0.162 | 23.6 | 1.58 | 0 |
| <2k | 28 | 19 (67.9 %) | 0.978 | 0.879 | 0.134 | 22.5 | 1.53 | 0 |
| >100k | 1 | 1 (100.0 %) | 0.974 | 0.856 | 0.139 | 22.1 | 1.73 | 0 |

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| genus 0 | 31 | 25 (80.6 %) | 0.974 | 0.864 | 0.159 | 22.1 | 1.57 | 0 |
| genus 1 | 25 | 19 (76.0 %) | 0.961 | 0.87 | 0.124 | 19.5 | 1.51 | 0 |
| genus 2-3 | 14 | 9 (64.3 %) | 0.942 | 0.879 | 0.134 | 25.3 | 1.57 | 0 |
| genus 4+ | 29 | 7 (24.1 %) | 1 | 0.821 | 0.221 | 25.8 | 1.63 | 0 |

