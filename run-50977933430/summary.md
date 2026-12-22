# QuadRemesher against retries

Success = closed, manifold, the input's Euler characteristic (external tools: quadeval; ours: QuadRemesher's own status, which checks the same).

Clean = closed manifold of the input's topology, no folded or degenerate face, not inside out, certified two-sided distance at most one target edge (tools/QuadJudge). At density = within a factor 2 of area / edge^2 faces.

| tool | models | closed | closed, at density | clean | clean, at density | clean, at density, no self-intersection | folded | too far | folded or too far | median distance of the clean (edges) |
|---|---|---|---|---|---|---|---|---|---|---|
| ours | 105 | 67 (63.8 %) | 67 (63.8 %) | 40 (38.1 %) | 40 (38.1 %) | 38 (36.2 %) | 8 | 23 | 27 | 0.68 |
| retries | 105 | 67 (63.8 %) | 67 (63.8 %) | 49 (46.7 %) | 49 (46.7 %) | 47 (44.8 %) | 4 | 17 | 18 | 0.682 |

- ours, closed but not clean: distance 23, layered 5, against the input 2, crossed face 1; folds put into its clean results on purpose: 779 of 792 found
- retries, closed but not clean: distance 17, layered 2, against the input 2; folds put into its clean results on purpose: 959 of 972 found

## ours

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| all | 105 | 67 (63.8 %) | 0.941 | 0.903 | 0.109 | 18.9 | 1.47 | 5.34 |

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| 10-40k | 27 | 14 (51.9 %) | 0.944 | 0.883 | 0.133 | 21.8 | 1.52 | 5.67 |
| 2-10k | 34 | 22 (64.7 %) | 0.947 | 0.925 | 0.0793 | 17.1 | 1.42 | 5.14 |
| 40-100k | 16 | 12 (75.0 %) | 0.939 | 0.902 | 0.12 | 18.9 | 1.48 | 5.53 |
| <2k | 17 | 10 (58.8 %) | 0.913 | 0.914 | 0.0984 | 19 | 1.46 | 4.29 |
| >100k | 11 | 9 (81.8 %) | 0.972 | 0.897 | 0.101 | 18.9 | 1.47 | 8.5 |

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| genus 0 | 47 | 35 (74.5 %) | 0.94 | 0.905 | 0.101 | 18.6 | 1.46 | 4.78 |
| genus 1 | 20 | 13 (65.0 %) | 0.941 | 0.901 | 0.116 | 18 | 1.47 | 5.83 |
| genus 2-3 | 20 | 12 (60.0 %) | 0.939 | 0.903 | 0.111 | 19.3 | 1.48 | 6.41 |
| genus 4+ | 18 | 7 (38.9 %) | 0.955 | 0.881 | 0.136 | 21.9 | 1.5 | 5.17 |

## retries

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| all | 105 | 67 (63.8 %) | 0.948 | 0.903 | 0.106 | 18.9 | 1.47 | 7.04 |

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| 10-40k | 27 | 14 (51.9 %) | 0.955 | 0.883 | 0.133 | 21.8 | 1.5 | 7.4 |
| 2-10k | 34 | 22 (64.7 %) | 0.952 | 0.927 | 0.0793 | 17.1 | 1.42 | 5.93 |
| 40-100k | 16 | 12 (75.0 %) | 0.954 | 0.902 | 0.12 | 18.9 | 1.48 | 8.33 |
| <2k | 17 | 10 (58.8 %) | 0.913 | 0.914 | 0.0984 | 19 | 1.46 | 6.5 |
| >100k | 11 | 9 (81.8 %) | 0.972 | 0.897 | 0.101 | 18.9 | 1.47 | 8.93 |

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| genus 0 | 47 | 35 (74.5 %) | 0.947 | 0.905 | 0.101 | 18.6 | 1.46 | 7.1 |
| genus 1 | 20 | 13 (65.0 %) | 0.965 | 0.901 | 0.116 | 18 | 1.47 | 6.19 |
| genus 2-3 | 20 | 12 (60.0 %) | 0.941 | 0.91 | 0.101 | 19.1 | 1.46 | 7.8 |
| genus 4+ | 18 | 7 (38.9 %) | 0.955 | 0.881 | 0.136 | 21.9 | 1.5 | 5.21 |

