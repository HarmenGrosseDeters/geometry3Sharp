# QuadRemesher against 

Success = closed, manifold, the input's Euler characteristic (external tools: quadeval; ours: QuadRemesher's own status, which checks the same).

Clean = closed manifold of the input's topology, no folded or degenerate face, not inside out, certified two-sided distance at most one target edge (tools/QuadJudge). At density = within a factor 2 of area / edge^2 faces.

| tool | models | closed | closed, at density | clean | clean, at density | clean, at density, no self-intersection | folded | too far | folded or too far | median distance of the clean (edges) |
|---|---|---|---|---|---|---|---|---|---|---|
| ours | 53 | 38 (71.7 %) | 38 (71.7 %) | 35 (66.0 %) | 35 (66.0 %) | 29 (54.7 %) | 0 | 3 | 3 | 0.605 |

- ours, closed but not clean: distance 3; folds put into its clean results on purpose: 522 of 533 found

## ours

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| all | 53 | 38 (71.7 %) | 0.977 | 0.849 | 0.178 | 23.3 | 1.59 | 5.04 |

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| 10-40k | 4 | 2 (50.0 %) | 1 | 0.773 | 0.243 | 23.9 | 1.59 | 5.99 |
| 2-10k | 32 | 23 (71.9 %) | 0.989 | 0.843 | 0.18 | 24.1 | 1.62 | 5.18 |
| <2k | 17 | 13 (76.5 %) | 0.946 | 0.862 | 0.163 | 21.5 | 1.57 | 3.44 |

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| genus 0 | 14 | 13 (92.9 %) | 1 | 0.837 | 0.184 | 23.6 | 1.59 | 3.84 |
| genus 1 | 20 | 19 (95.0 %) | 0.961 | 0.862 | 0.14 | 20.8 | 1.58 | 4.09 |
| genus 2-3 | 3 | 1 (33.3 %) | 0.946 | 0.854 | 0.163 | 25.3 | 1.59 | 5.15 |
| genus 4+ | 16 | 5 (31.2 %) | 0.974 | 0.821 | 0.221 | 25.8 | 1.63 | 5.26 |

