# QuadRemesher against 

Success = closed, manifold, the input's Euler characteristic (external tools: quadeval; ours: QuadRemesher's own status, which checks the same).

Clean = closed manifold of the input's topology, no folded or degenerate face, not inside out, certified two-sided distance at most one target edge (tools/QuadJudge). At density = within a factor 2 of area / edge^2 faces.

| tool | models | closed | closed, at density | clean | clean, at density | clean, at density, no self-intersection | folded | too far | folded or too far | median distance of the clean (edges) |
|---|---|---|---|---|---|---|---|---|---|---|
| ours | 99 | 59 (59.6 %) | 59 (59.6 %) | 55 (55.6 %) | 55 (55.6 %) | 53 (53.5 %) | 0 | 4 | 4 | 0.584 |

- ours, closed but not clean: distance 4; folds put into its clean results on purpose: 872 of 893 found

## ours

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| all | 99 | 59 (59.6 %) | 0.966 | 0.864 | 0.149 | 23.4 | 1.55 | 0 |

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| 10-40k | 19 | 9 (47.4 %) | 0.964 | 0.859 | 0.149 | 22.4 | 1.55 | 0 |
| 2-10k | 57 | 34 (59.6 %) | 0.966 | 0.862 | 0.151 | 23.6 | 1.57 | 0 |
| <2k | 21 | 15 (71.4 %) | 0.97 | 0.88 | 0.126 | 23.4 | 1.53 | 0 |
| >100k | 2 | 1 (50.0 %) | 0.925 | 0.893 | 0.114 | 19.8 | 1.48 | 0 |

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| genus 0 | 42 | 28 (66.7 %) | 0.968 | 0.863 | 0.146 | 23.1 | 1.56 | 0 |
| genus 1 | 26 | 20 (76.9 %) | 0.967 | 0.857 | 0.164 | 23.2 | 1.57 | 0 |
| genus 2-3 | 8 | 7 (87.5 %) | 0.964 | 0.868 | 0.142 | 23.4 | 1.52 | 0 |
| genus 4+ | 23 | 4 (17.4 %) | 1.1 | 0.842 | 0.183 | 25 | 1.63 | 0 |

