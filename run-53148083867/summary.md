# QuadRemesher against 

Success = closed, manifold, the input's Euler characteristic (external tools: quadeval; ours: QuadRemesher's own status, which checks the same).

Clean = closed manifold of the input's topology, no folded or degenerate face, not inside out, certified two-sided distance at most one target edge (tools/QuadJudge). At density = within a factor 2 of area / edge^2 faces.

| tool | models | closed | closed, at density | clean | clean, at density | clean, at density, no self-intersection | folded | too far | folded or too far | median distance of the clean (edges) |
|---|---|---|---|---|---|---|---|---|---|---|
| ours | 84 | 47 (56.0 %) | 47 (56.0 %) | 43 (51.2 %) | 43 (51.2 %) | 39 (46.4 %) | 0 | 4 | 4 | 0.614 |

- ours, closed but not clean: distance 4; folds put into its clean results on purpose: 620 of 644 found

## ours

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| all | 84 | 47 (56.0 %) | 0.967 | 0.823 | 0.183 | 24.4 | 1.59 | 0 |

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| 10-40k | 10 | 8 (80.0 %) | 0.993 | 0.859 | 0.178 | 24.7 | 1.56 | 0 |
| 2-10k | 48 | 26 (54.2 %) | 0.963 | 0.864 | 0.162 | 23.6 | 1.57 | 0 |
| <2k | 24 | 13 (54.2 %) | 0.916 | 0.812 | 0.195 | 25.2 | 1.63 | 0 |
| >100k | 2 | 0 (0.0 %) | - | - | - | - | - | 0 |

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| genus 0 | 36 | 28 (77.8 %) | 0.972 | 0.867 | 0.159 | 23.5 | 1.55 | 0 |
| genus 1 | 14 | 11 (78.6 %) | 0.924 | 0.812 | 0.195 | 25.2 | 1.64 | 0 |
| genus 2-3 | 2 | 1 (50.0 %) | 1.01 | 0.81 | 0.205 | 21.6 | 1.54 | 0 |
| genus 4+ | 32 | 7 (21.9 %) | 0.975 | 0.805 | 0.229 | 27.3 | 1.7 | 0 |

