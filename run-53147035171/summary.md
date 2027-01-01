# QuadRemesher against 

Success = closed, manifold, the input's Euler characteristic (external tools: quadeval; ours: QuadRemesher's own status, which checks the same).

Clean = closed manifold of the input's topology, no folded or degenerate face, not inside out, certified two-sided distance at most one target edge (tools/QuadJudge). At density = within a factor 2 of area / edge^2 faces.

| tool | models | closed | closed, at density | clean | clean, at density | clean, at density, no self-intersection | folded | too far | folded or too far | median distance of the clean (edges) |
|---|---|---|---|---|---|---|---|---|---|---|
| ours | 100 | 55 (55.0 %) | 55 (55.0 %) | 53 (53.0 %) | 53 (53.0 %) | 50 (50.0 %) | 0 | 2 | 2 | 0.572 |

- ours, closed but not clean: distance 2; folds put into its clean results on purpose: 816 of 834 found

## ours

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| all | 100 | 55 (55.0 %) | 0.948 | 0.874 | 0.136 | 22 | 1.53 | 0 |

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| 10-40k | 28 | 16 (57.1 %) | 0.966 | 0.856 | 0.145 | 23.5 | 1.54 | 0 |
| 2-10k | 33 | 17 (51.5 %) | 0.945 | 0.875 | 0.135 | 22 | 1.51 | 0 |
| 40-100k | 15 | 9 (60.0 %) | 0.983 | 0.858 | 0.145 | 21.2 | 1.56 | 0 |
| <2k | 17 | 8 (47.1 %) | 0.938 | 0.861 | 0.164 | 22.7 | 1.57 | 0 |
| >100k | 7 | 5 (71.4 %) | 0.924 | 0.916 | 0.0947 | 21.7 | 1.48 | 0 |

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| genus 0 | 47 | 36 (76.6 %) | 0.948 | 0.882 | 0.126 | 21.8 | 1.51 | 0 |
| genus 1 | 17 | 10 (58.8 %) | 0.946 | 0.873 | 0.135 | 19.9 | 1.53 | 0 |
| genus 2-3 | 13 | 6 (46.2 %) | 0.957 | 0.862 | 0.185 | 26.4 | 1.59 | 0 |
| genus 4+ | 23 | 3 (13.0 %) | 0.926 | 0.814 | 0.224 | 27.1 | 1.66 | 0 |

