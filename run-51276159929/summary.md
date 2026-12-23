# QuadRemesher against retries

Success = closed, manifold, the input's Euler characteristic (external tools: quadeval; ours: QuadRemesher's own status, which checks the same).

Clean = closed manifold of the input's topology, no folded or degenerate face, not inside out, certified two-sided distance at most one target edge (tools/QuadJudge). At density = within a factor 2 of area / edge^2 faces.

| tool | models | closed | closed, at density | clean | clean, at density | clean, at density, no self-intersection | folded | too far | folded or too far | median distance of the clean (edges) |
|---|---|---|---|---|---|---|---|---|---|---|
| ours | 100 | 53 (53.0 %) | 53 (53.0 %) | 43 (43.0 %) | 43 (43.0 %) | 42 (42.0 %) | 0 | 10 | 10 | 0.634 |
| retries | 100 | 57 (57.0 %) | 57 (57.0 %) | 50 (50.0 %) | 50 (50.0 %) | 49 (49.0 %) | 0 | 7 | 7 | 0.579 |

- ours, closed but not clean: distance 10; folds put into its clean results on purpose: 711 of 730 found
- retries, closed but not clean: distance 7; folds put into its clean results on purpose: 763 of 788 found

## ours

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| all | 100 | 53 (53.0 %) | 0.944 | 0.868 | 0.14 | 21.5 | 1.52 | 4.3 |

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| 10-40k | 24 | 15 (62.5 %) | 1.03 | 0.875 | 0.14 | 22.4 | 1.52 | 3.93 |
| 2-10k | 27 | 17 (63.0 %) | 0.923 | 0.847 | 0.166 | 17.7 | 1.51 | 3.27 |
| 40-100k | 22 | 6 (27.3 %) | 0.882 | 0.869 | 0.14 | 20.3 | 1.5 | 5.73 |
| <2k | 16 | 9 (56.2 %) | 0.934 | 0.854 | 0.165 | 21.2 | 1.56 | 3 |
| >100k | 11 | 6 (54.5 %) | 0.887 | 0.891 | 0.107 | 18 | 1.45 | 14.6 |

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| genus 0 | 44 | 32 (72.7 %) | 0.944 | 0.868 | 0.128 | 19.2 | 1.52 | 5.49 |
| genus 1 | 24 | 14 (58.3 %) | 0.949 | 0.875 | 0.146 | 22.6 | 1.52 | 4.53 |
| genus 2-3 | 9 | 4 (44.4 %) | 0.888 | 0.866 | 0.155 | 23 | 1.54 | 2.84 |
| genus 4+ | 23 | 3 (13.0 %) | 0.911 | 0.842 | 0.191 | 22.4 | 1.57 | 4.1 |

## retries

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| all | 100 | 57 (57.0 %) | 0.94 | 0.855 | 0.153 | 22.9 | 1.56 | 5.18 |

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| 10-40k | 24 | 16 (66.7 %) | 0.99 | 0.86 | 0.152 | 22.9 | 1.57 | 4.51 |
| 2-10k | 27 | 17 (63.0 %) | 0.923 | 0.832 | 0.169 | 22.4 | 1.55 | 4.54 |
| 40-100k | 22 | 7 (31.8 %) | 0.903 | 0.893 | 0.113 | 22.9 | 1.5 | 7.38 |
| <2k | 16 | 10 (62.5 %) | 0.931 | 0.849 | 0.168 | 23.6 | 1.57 | 3.11 |
| >100k | 11 | 7 (63.6 %) | 0.906 | 0.841 | 0.159 | 23.1 | 1.58 | 10.9 |

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| genus 0 | 44 | 32 (72.7 %) | 0.931 | 0.85 | 0.149 | 22.8 | 1.56 | 6.33 |
| genus 1 | 24 | 18 (75.0 %) | 0.959 | 0.865 | 0.156 | 23.1 | 1.56 | 5.08 |
| genus 2-3 | 9 | 4 (44.4 %) | 0.895 | 0.854 | 0.177 | 23.4 | 1.63 | 3.47 |
| genus 4+ | 23 | 3 (13.0 %) | 0.965 | 0.83 | 0.191 | 22.6 | 1.62 | 5.63 |

