# QuadRemesher against 

Success = closed, manifold, the input's Euler characteristic (external tools: quadeval; ours: QuadRemesher's own status, which checks the same).

Clean = closed manifold of the input's topology, no folded or degenerate face, not inside out, certified two-sided distance at most one target edge (tools/QuadJudge). At density = within a factor 2 of area / edge^2 faces.

| tool | models | closed | closed, at density | clean | clean, at density | clean, at density, no self-intersection | folded | too far | folded or too far | median distance of the clean (edges) |
|---|---|---|---|---|---|---|---|---|---|---|
| ours | 99 | 63 (63.6 %) | 63 (63.6 %) | 60 (60.6 %) | 60 (60.6 %) | 48 (48.5 %) | 0 | 3 | 3 | 0.59 |

- ours, closed but not clean: distance 3; folds put into its clean results on purpose: 847 of 879 found

## ours

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| all | 99 | 63 (63.6 %) | 0.965 | 0.823 | 0.182 | 24.1 | 1.58 | 4.33 |

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| 10-40k | 15 | 13 (86.7 %) | 1.09 | 0.822 | 0.182 | 24.1 | 1.54 | 4.45 |
| 2-10k | 54 | 32 (59.3 %) | 0.949 | 0.842 | 0.171 | 23 | 1.59 | 4.88 |
| <2k | 28 | 17 (60.7 %) | 0.944 | 0.814 | 0.189 | 24.4 | 1.58 | 3.82 |
| >100k | 2 | 1 (50.0 %) | 0.759 | 0.584 | 0.324 | 26.8 | 2.25 | 45.9 |

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| genus 0 | 41 | 35 (85.4 %) | 0.965 | 0.823 | 0.173 | 23.9 | 1.55 | 4.06 |
| genus 1 | 17 | 14 (82.4 %) | 0.964 | 0.866 | 0.14 | 22.7 | 1.51 | 4.03 |
| genus 2-3 | 7 | 3 (42.9 %) | 0.931 | 0.852 | 0.194 | 21.9 | 1.54 | 6.09 |
| genus 4+ | 34 | 11 (32.4 %) | 0.975 | 0.805 | 0.229 | 25.6 | 1.7 | 4.8 |

