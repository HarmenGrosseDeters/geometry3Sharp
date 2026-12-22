# QuadRemesher against retries

Success = closed, manifold, the input's Euler characteristic (external tools: quadeval; ours: QuadRemesher's own status, which checks the same).

Clean = closed manifold of the input's topology, no folded or degenerate face, not inside out, certified two-sided distance at most one target edge (tools/QuadJudge). At density = within a factor 2 of area / edge^2 faces.

| tool | models | closed | closed, at density | clean | clean, at density | clean, at density, no self-intersection | folded | too far | folded or too far | median distance of the clean (edges) |
|---|---|---|---|---|---|---|---|---|---|---|
| ours | 422 | 224 (53.1 %) | 224 (53.1 %) | 109 (25.8 %) | 109 (25.8 %) | 105 (24.9 %) | 22 | 101 | 115 | 0.651 |
| retries | 422 | 224 (53.1 %) | 224 (53.1 %) | 166 (39.3 %) | 166 (39.3 %) | 159 (37.7 %) | 5 | 57 | 58 | 0.683 |

- ours, closed but not clean: distance 101, layered 17, crossed face 9, against the input 3; folds put into its clean results on purpose: 1675 of 1704 found
- retries, closed but not clean: distance 57, layered 3, crossed face 3, against the input 1; folds put into its clean results on purpose: 2677 of 2725 found

## ours

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| all | 422 | 224 (53.1 %) | 0.917 | 0.863 | 0.144 | 22.1 | 1.53 | 3.48 |

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| 10-40k | 124 | 69 (55.6 %) | 0.9 | 0.864 | 0.145 | 22.1 | 1.53 | 3.61 |
| 2-10k | 129 | 65 (50.4 %) | 0.934 | 0.863 | 0.142 | 22.5 | 1.55 | 3.21 |
| 40-100k | 68 | 33 (48.5 %) | 0.915 | 0.854 | 0.144 | 22.9 | 1.57 | 4.64 |
| <2k | 61 | 34 (55.7 %) | 0.905 | 0.871 | 0.146 | 22.1 | 1.53 | 2.58 |
| >100k | 40 | 23 (57.5 %) | 0.939 | 0.869 | 0.134 | 21.2 | 1.49 | 8.52 |

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| genus 0 | 197 | 150 (76.1 %) | 0.913 | 0.866 | 0.141 | 21.8 | 1.52 | 3.46 |
| genus 1 | 71 | 43 (60.6 %) | 0.919 | 0.85 | 0.145 | 22.9 | 1.57 | 3.36 |
| genus 2-3 | 54 | 17 (31.5 %) | 0.91 | 0.873 | 0.13 | 21.1 | 1.53 | 3.58 |
| genus 4+ | 100 | 14 (14.0 %) | 0.934 | 0.838 | 0.207 | 25.9 | 1.62 | 3.64 |

## retries

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| all | 422 | 224 (53.1 %) | 0.95 | 0.869 | 0.14 | 21.7 | 1.52 | 4.26 |

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| 10-40k | 124 | 69 (55.6 %) | 0.956 | 0.869 | 0.139 | 21.8 | 1.52 | 4.51 |
| 2-10k | 129 | 65 (50.4 %) | 0.973 | 0.866 | 0.133 | 21.6 | 1.53 | 3.44 |
| 40-100k | 68 | 33 (48.5 %) | 0.944 | 0.851 | 0.151 | 22.9 | 1.57 | 5.19 |
| <2k | 61 | 34 (55.7 %) | 0.926 | 0.884 | 0.132 | 21.7 | 1.5 | 2.85 |
| >100k | 40 | 23 (57.5 %) | 0.95 | 0.872 | 0.129 | 20.7 | 1.49 | 8.87 |

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| genus 0 | 197 | 150 (76.1 %) | 0.948 | 0.869 | 0.139 | 21.6 | 1.52 | 4.83 |
| genus 1 | 71 | 43 (60.6 %) | 0.97 | 0.85 | 0.143 | 22.5 | 1.56 | 4.09 |
| genus 2-3 | 54 | 17 (31.5 %) | 0.936 | 0.885 | 0.127 | 20.3 | 1.52 | 3.96 |
| genus 4+ | 100 | 14 (14.0 %) | 1.28 | 0.854 | 0.185 | 24.7 | 1.61 | 3.77 |

