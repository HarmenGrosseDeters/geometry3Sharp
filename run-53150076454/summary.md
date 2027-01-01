# QuadRemesher against 

Success = closed, manifold, the input's Euler characteristic (external tools: quadeval; ours: QuadRemesher's own status, which checks the same).

Clean = closed manifold of the input's topology, no folded or degenerate face, not inside out, certified two-sided distance at most one target edge (tools/QuadJudge). At density = within a factor 2 of area / edge^2 faces.

| tool | models | closed | closed, at density | clean | clean, at density | clean, at density, no self-intersection | folded | too far | folded or too far | median distance of the clean (edges) |
|---|---|---|---|---|---|---|---|---|---|---|
| ours | 99 | 51 (51.5 %) | 51 (51.5 %) | 47 (47.5 %) | 47 (47.5 %) | 46 (46.5 %) | 0 | 4 | 4 | 0.612 |

- ours, closed but not clean: distance 4; folds put into its clean results on purpose: 649 of 666 found

## ours

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| all | 99 | 51 (51.5 %) | 0.953 | 0.849 | 0.16 | 24.5 | 1.58 | 0 |

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| 10-40k | 17 | 8 (47.1 %) | 0.952 | 0.876 | 0.138 | 23 | 1.55 | 0 |
| 2-10k | 52 | 26 (50.0 %) | 0.966 | 0.844 | 0.162 | 24.6 | 1.58 | 0 |
| <2k | 29 | 17 (58.6 %) | 0.932 | 0.858 | 0.163 | 25.7 | 1.61 | 0 |
| >100k | 1 | 0 (0.0 %) | - | - | - | - | - | 0 |

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| genus 0 | 35 | 25 (71.4 %) | 0.957 | 0.869 | 0.136 | 23.9 | 1.56 | 0 |
| genus 1 | 22 | 14 (63.6 %) | 0.951 | 0.863 | 0.143 | 23.7 | 1.6 | 0 |
| genus 2-3 | 11 | 7 (63.6 %) | 0.926 | 0.822 | 0.21 | 25.7 | 1.65 | 0 |
| genus 4+ | 31 | 5 (16.1 %) | 0.97 | 0.847 | 0.205 | 27.2 | 1.67 | 0 |

