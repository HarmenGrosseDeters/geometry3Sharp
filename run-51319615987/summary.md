# QuadRemesher against retries

Success = closed, manifold, the input's Euler characteristic (external tools: quadeval; ours: QuadRemesher's own status, which checks the same).

Clean = closed manifold of the input's topology, no folded or degenerate face, not inside out, certified two-sided distance at most one target edge (tools/QuadJudge). At density = within a factor 2 of area / edge^2 faces.

| tool | models | closed | closed, at density | clean | clean, at density | clean, at density, no self-intersection | folded | too far | folded or too far | median distance of the clean (edges) |
|---|---|---|---|---|---|---|---|---|---|---|
| ours | 100 | 53 (53.0 %) | 53 (53.0 %) | 43 (43.0 %) | 43 (43.0 %) | 42 (42.0 %) | 0 | 10 | 10 | 0.634 |
| retries | 100 | 56 (56.0 %) | 56 (56.0 %) | 50 (50.0 %) | 50 (50.0 %) | 47 (47.0 %) | 0 | 6 | 6 | 0.565 |

- ours, closed but not clean: distance 10; folds put into its clean results on purpose: 711 of 730 found
- retries, closed but not clean: distance 6; folds put into its clean results on purpose: 772 of 796 found

## ours

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| all | 100 | 53 (53.0 %) | 0.944 | 0.868 | 0.14 | 21.5 | 1.52 | 5.57 |

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| 10-40k | 24 | 15 (62.5 %) | 1.03 | 0.875 | 0.14 | 22.4 | 1.52 | 5.35 |
| 2-10k | 27 | 17 (63.0 %) | 0.923 | 0.847 | 0.166 | 17.7 | 1.51 | 4.12 |
| 40-100k | 22 | 6 (27.3 %) | 0.882 | 0.869 | 0.14 | 20.3 | 1.5 | 6.95 |
| <2k | 16 | 9 (56.2 %) | 0.934 | 0.854 | 0.165 | 21.2 | 1.56 | 3.34 |
| >100k | 11 | 6 (54.5 %) | 0.887 | 0.891 | 0.107 | 18 | 1.45 | 16.1 |

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| genus 0 | 44 | 32 (72.7 %) | 0.944 | 0.868 | 0.128 | 19.2 | 1.52 | 6.08 |
| genus 1 | 24 | 14 (58.3 %) | 0.949 | 0.875 | 0.146 | 22.6 | 1.52 | 5.43 |
| genus 2-3 | 9 | 4 (44.4 %) | 0.888 | 0.866 | 0.155 | 23 | 1.54 | 3.58 |
| genus 4+ | 23 | 3 (13.0 %) | 0.911 | 0.842 | 0.191 | 22.4 | 1.57 | 5.53 |

## retries

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| all | 100 | 56 (56.0 %) | 0.956 | 0.836 | 0.17 | 23.4 | 1.58 | 7.34 |

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| 10-40k | 24 | 15 (62.5 %) | 1 | 0.843 | 0.168 | 23.9 | 1.58 | 5.67 |
| 2-10k | 27 | 17 (63.0 %) | 0.935 | 0.83 | 0.185 | 23 | 1.59 | 5.72 |
| 40-100k | 22 | 8 (36.4 %) | 0.982 | 0.842 | 0.162 | 23.4 | 1.58 | 9.27 |
| <2k | 16 | 10 (62.5 %) | 0.941 | 0.837 | 0.184 | 24.2 | 1.61 | 3.6 |
| >100k | 11 | 6 (54.5 %) | 0.883 | 0.874 | 0.124 | 20.9 | 1.51 | 15 |

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| genus 0 | 44 | 33 (75.0 %) | 0.944 | 0.845 | 0.168 | 23.3 | 1.57 | 8.4 |
| genus 1 | 24 | 16 (66.7 %) | 0.97 | 0.831 | 0.178 | 23.1 | 1.57 | 5.27 |
| genus 2-3 | 9 | 4 (44.4 %) | 0.931 | 0.824 | 0.193 | 26.3 | 1.64 | 4.78 |
| genus 4+ | 23 | 3 (13.0 %) | 1.33 | 0.83 | 0.191 | 23.9 | 1.62 | 8.02 |

