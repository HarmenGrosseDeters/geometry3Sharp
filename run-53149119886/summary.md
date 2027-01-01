# QuadRemesher against 

Success = closed, manifold, the input's Euler characteristic (external tools: quadeval; ours: QuadRemesher's own status, which checks the same).

Clean = closed manifold of the input's topology, no folded or degenerate face, not inside out, certified two-sided distance at most one target edge (tools/QuadJudge). At density = within a factor 2 of area / edge^2 faces.

| tool | models | closed | closed, at density | clean | clean, at density | clean, at density, no self-intersection | folded | too far | folded or too far | median distance of the clean (edges) |
|---|---|---|---|---|---|---|---|---|---|---|
| ours | 76 | 38 (50.0 %) | 38 (50.0 %) | 37 (48.7 %) | 37 (48.7 %) | 34 (44.7 %) | 0 | 1 | 1 | 0.618 |

- ours, closed but not clean: distance 1; folds put into its clean results on purpose: 517 of 538 found

## ours

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| all | 76 | 38 (50.0 %) | 0.943 | 0.86 | 0.15 | 24 | 1.58 | 0 |

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| 10-40k | 14 | 9 (64.3 %) | 1.25 | 0.822 | 0.167 | 24 | 1.54 | 0 |
| 2-10k | 34 | 14 (41.2 %) | 0.931 | 0.827 | 0.171 | 25.4 | 1.64 | 0 |
| <2k | 25 | 14 (56.0 %) | 0.938 | 0.881 | 0.131 | 23 | 1.56 | 0 |
| >100k | 3 | 1 (33.3 %) | 0.888 | 0.858 | 0.154 | 23.6 | 1.58 | 0 |

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| genus 0 | 27 | 18 (66.7 %) | 0.949 | 0.824 | 0.171 | 24.7 | 1.59 | 0 |
| genus 1 | 19 | 13 (68.4 %) | 0.948 | 0.876 | 0.126 | 22.6 | 1.54 | 0 |
| genus 2-3 | 12 | 4 (33.3 %) | 0.959 | 0.898 | 0.128 | 22.9 | 1.55 | 0 |
| genus 4+ | 18 | 3 (16.7 %) | 0.914 | 0.868 | 0.16 | 24.1 | 1.59 | 0 |

