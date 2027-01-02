# QuadRemesher against crease, plain

Success = closed, manifold, the input's Euler characteristic (external tools: quadeval; ours: QuadRemesher's own status, which checks the same).

Clean = closed manifold of the input's topology, no folded or degenerate face, not inside out, certified two-sided distance at most one target edge (tools/QuadJudge). At density = within a factor 2 of area / edge^2 faces.

| tool | models | closed | closed, at density | clean | clean, at density | clean, at density, no self-intersection | folded | too far | folded or too far | median distance of the clean (edges) |
|---|---|---|---|---|---|---|---|---|---|---|
| crease | 152 | 37 (24.3 %) | 37 (24.3 %) | 35 (23.0 %) | 35 (23.0 %) | 33 (21.7 %) | 0 | 2 | 2 | 0.477 |
| plain | 152 | 100 (65.8 %) | 100 (65.8 %) | 95 (62.5 %) | 95 (62.5 %) | 91 (59.9 %) | 0 | 5 | 5 | 0.593 |

- crease, closed but not clean: distance 2; folds put into its clean results on purpose: 556 of 562 found
- plain, closed but not clean: distance 5; folds put into its clean results on purpose: 1435 of 1465 found

## crease

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| all | 152 | 37 (24.3 %) | 0.995 | 0.816 | 0.183 | 25.4 | 1.81 | 4.84 |

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| 10-40k | 36 | 10 (27.8 %) | 1.03 | 0.748 | 0.218 | 27.9 | 1.81 | 5.3 |
| 2-10k | 79 | 15 (19.0 %) | 0.979 | 0.828 | 0.183 | 22.2 | 1.67 | 4.86 |
| <2k | 31 | 10 (32.3 %) | 0.988 | 0.826 | 0.173 | 26.5 | 1.82 | 3.61 |
| >100k | 6 | 2 (33.3 %) | 1.27 | 0.697 | 0.286 | 42.3 | 2.62 | 39.7 |

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| genus 0 | 61 | 23 (37.7 %) | 1 | 0.812 | 0.185 | 24.6 | 1.71 | 4.96 |
| genus 1 | 26 | 9 (34.6 %) | 0.995 | 0.816 | 0.182 | 28.1 | 1.93 | 5.14 |
| genus 2-3 | 27 | 4 (14.8 %) | 0.972 | 0.841 | 0.146 | 26.6 | 1.89 | 4.45 |
| genus 4+ | 38 | 1 (2.6 %) | 1.05 | 0.672 | 0.353 | 34.4 | 2.08 | 4.85 |

## plain

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| all | 152 | 100 (65.8 %) | 0.962 | 0.855 | 0.161 | 22.4 | 1.55 | 4.79 |

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| 10-40k | 36 | 21 (58.3 %) | 0.964 | 0.845 | 0.166 | 21.8 | 1.53 | 5.78 |
| 2-10k | 79 | 49 (62.0 %) | 0.966 | 0.86 | 0.157 | 21.3 | 1.54 | 4.76 |
| <2k | 31 | 26 (83.9 %) | 0.949 | 0.836 | 0.17 | 23.1 | 1.58 | 3.74 |
| >100k | 6 | 4 (66.7 %) | 1.02 | 0.851 | 0.165 | 21.5 | 1.5 | 17.9 |

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| genus 0 | 61 | 50 (82.0 %) | 0.962 | 0.87 | 0.148 | 21.3 | 1.52 | 4.59 |
| genus 1 | 26 | 24 (92.3 %) | 0.968 | 0.856 | 0.153 | 22 | 1.56 | 3.82 |
| genus 2-3 | 27 | 17 (63.0 %) | 0.959 | 0.803 | 0.194 | 22.4 | 1.54 | 4.7 |
| genus 4+ | 38 | 9 (23.7 %) | 0.96 | 0.832 | 0.213 | 26.2 | 1.63 | 5.91 |

