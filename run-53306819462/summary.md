# QuadRemesher against 

Success = closed, manifold, the input's Euler characteristic (external tools: quadeval; ours: QuadRemesher's own status, which checks the same).

Clean = closed manifold of the input's topology, no folded or degenerate face, not inside out, certified two-sided distance at most one target edge (tools/QuadJudge). At density = within a factor 2 of area / edge^2 faces.

| tool | models | closed | closed, at density | clean | clean, at density | clean, at density, no self-intersection | folded | too far | folded or too far | median distance of the clean (edges) |
|---|---|---|---|---|---|---|---|---|---|---|
| ours | 100 | 50 (50.0 %) | 50 (50.0 %) | 47 (47.0 %) | 47 (47.0 %) | 44 (44.0 %) | 0 | 3 | 3 | 0.543 |

- ours, closed but not clean: distance 3; folds put into its clean results on purpose: 657 of 673 found

## ours

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| all | 100 | 50 (50.0 %) | 0.964 | 0.87 | 0.139 | 22.5 | 1.55 | 0 |

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| 10-40k | 19 | 9 (47.4 %) | 0.966 | 0.853 | 0.153 | 23 | 1.52 | 0 |
| 2-10k | 51 | 26 (51.0 %) | 0.96 | 0.873 | 0.135 | 22 | 1.55 | 0 |
| <2k | 30 | 15 (50.0 %) | 0.966 | 0.871 | 0.139 | 22.5 | 1.57 | 0 |

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| genus 0 | 35 | 25 (71.4 %) | 0.966 | 0.873 | 0.14 | 22.4 | 1.55 | 0 |
| genus 1 | 19 | 14 (73.7 %) | 0.959 | 0.855 | 0.152 | 22.4 | 1.56 | 0 |
| genus 2-3 | 19 | 7 (36.8 %) | 0.942 | 0.874 | 0.134 | 22.5 | 1.52 | 0 |
| genus 4+ | 27 | 4 (14.8 %) | 0.968 | 0.903 | 0.127 | 20.7 | 1.53 | 0 |

