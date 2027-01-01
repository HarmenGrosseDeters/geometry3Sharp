# QuadRemesher against 

Success = closed, manifold, the input's Euler characteristic (external tools: quadeval; ours: QuadRemesher's own status, which checks the same).

Clean = closed manifold of the input's topology, no folded or degenerate face, not inside out, certified two-sided distance at most one target edge (tools/QuadJudge). At density = within a factor 2 of area / edge^2 faces.

| tool | models | closed | closed, at density | clean | clean, at density | clean, at density, no self-intersection | folded | too far | folded or too far | median distance of the clean (edges) |
|---|---|---|---|---|---|---|---|---|---|---|
| ours | 54 | 32 (59.3 %) | 32 (59.3 %) | 32 (59.3 %) | 32 (59.3 %) | 24 (44.4 %) | 0 | 0 | 0 | 0.637 |

- ours, closed but not clean: none; folds put into its clean results on purpose: 474 of 493 found

## ours

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| all | 54 | 32 (59.3 %) | 0.966 | 0.857 | 0.164 | 22.9 | 1.59 | 4.92 |

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| 10-40k | 9 | 5 (55.6 %) | 1.03 | 0.876 | 0.128 | 22.5 | 1.56 | 5.22 |
| 2-10k | 24 | 13 (54.2 %) | 0.97 | 0.829 | 0.18 | 24.5 | 1.63 | 4.79 |
| <2k | 18 | 13 (72.2 %) | 0.944 | 0.876 | 0.16 | 21.8 | 1.58 | 3.38 |
| >100k | 3 | 1 (33.3 %) | 0.888 | 0.858 | 0.154 | 23.6 | 1.58 | 16.8 |

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| genus 0 | 19 | 14 (73.7 %) | 0.97 | 0.851 | 0.164 | 24 | 1.59 | 4.26 |
| genus 1 | 14 | 10 (71.4 %) | 0.945 | 0.862 | 0.135 | 22.4 | 1.54 | 3.29 |
| genus 2-3 | 7 | 3 (42.9 %) | 0.988 | 0.892 | 0.138 | 22.8 | 1.58 | 5.19 |
| genus 4+ | 14 | 5 (35.7 %) | 1.04 | 0.868 | 0.246 | 20 | 1.6 | 5.52 |

