# QuadRemesher against retries

Success = closed, manifold, the input's Euler characteristic (external tools: quadeval; ours: QuadRemesher's own status, which checks the same).

Clean = closed manifold of the input's topology, no folded or degenerate face, not inside out, certified two-sided distance at most one target edge (tools/QuadJudge). At density = within a factor 2 of area / edge^2 faces.

| tool | models | closed | closed, at density | clean | clean, at density | clean, at density, no self-intersection | folded | too far | folded or too far | median distance of the clean (edges) |
|---|---|---|---|---|---|---|---|---|---|---|
| ours | 100 | 54 (54.0 %) | 54 (54.0 %) | 34 (34.0 %) | 34 (34.0 %) | 32 (32.0 %) | 0 | 20 | 20 | 0.72 |
| retries | 100 | 59 (59.0 %) | 59 (59.0 %) | 48 (48.0 %) | 48 (48.0 %) | 44 (44.0 %) | 0 | 11 | 11 | 0.62 |

- ours, closed but not clean: distance 20; folds put into its clean results on purpose: 534 of 543 found
- retries, closed but not clean: distance 11; folds put into its clean results on purpose: 695 of 720 found

## ours

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| all | 100 | 54 (54.0 %) | 0.938 | 0.867 | 0.137 | 21.9 | 1.52 | 3.83 |

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| 10-40k | 28 | 17 (60.7 %) | 0.944 | 0.887 | 0.12 | 21.1 | 1.48 | 3.78 |
| 2-10k | 29 | 12 (41.4 %) | 0.934 | 0.851 | 0.161 | 22.1 | 1.57 | 3.36 |
| 40-100k | 14 | 9 (64.3 %) | 0.865 | 0.834 | 0.169 | 22.8 | 1.52 | 6.07 |
| <2k | 17 | 8 (47.1 %) | 0.94 | 0.871 | 0.148 | 22.7 | 1.5 | 2.92 |
| >100k | 12 | 8 (66.7 %) | 0.933 | 0.89 | 0.116 | 18.7 | 1.48 | 9.82 |

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| genus 0 | 43 | 36 (83.7 %) | 0.91 | 0.873 | 0.127 | 21.1 | 1.5 | 5.78 |
| genus 1 | 17 | 9 (52.9 %) | 0.945 | 0.835 | 0.184 | 24.2 | 1.6 | 3.49 |
| genus 2-3 | 12 | 6 (50.0 %) | 0.929 | 0.885 | 0.126 | 21.2 | 1.49 | 5.21 |
| genus 4+ | 28 | 3 (10.7 %) | 0.953 | 0.774 | 0.262 | 27.5 | 1.67 | 3.43 |

## retries

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| all | 100 | 59 (59.0 %) | 0.946 | 0.85 | 0.16 | 24 | 1.57 | 4.81 |

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| 10-40k | 28 | 18 (64.3 %) | 0.991 | 0.882 | 0.119 | 21.7 | 1.49 | 4.64 |
| 2-10k | 29 | 13 (44.8 %) | 0.95 | 0.843 | 0.182 | 24 | 1.6 | 4.06 |
| 40-100k | 14 | 9 (64.3 %) | 0.925 | 0.795 | 0.227 | 25.6 | 1.65 | 7.39 |
| <2k | 17 | 11 (64.7 %) | 0.943 | 0.833 | 0.184 | 24.6 | 1.63 | 3.13 |
| >100k | 12 | 8 (66.7 %) | 0.915 | 0.878 | 0.129 | 22.4 | 1.55 | 9.51 |

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| genus 0 | 43 | 37 (86.0 %) | 0.95 | 0.853 | 0.153 | 23.5 | 1.56 | 4.96 |
| genus 1 | 17 | 11 (64.7 %) | 0.943 | 0.833 | 0.184 | 24.5 | 1.62 | 3.75 |
| genus 2-3 | 12 | 7 (58.3 %) | 0.966 | 0.879 | 0.133 | 20.1 | 1.52 | 5.88 |
| genus 4+ | 28 | 4 (14.3 %) | 0.944 | 0.774 | 0.281 | 28.1 | 1.73 | 4.65 |

