# QuadRemesher against quadriflow-fine, quadriflow-sharp-fine, quadriflow-sharp, quadriflow

Success = closed, manifold, the input's Euler characteristic (external tools: quadeval; ours: QuadRemesher's own status, which checks the same).

Clean = closed manifold of the input's topology, no folded or degenerate face, not inside out, certified two-sided distance at most one target edge (tools/QuadJudge). At density = within a factor 2 of area / edge^2 faces.

| tool | models | closed | closed, at density | clean | clean, at density | clean, at density, no self-intersection | folded | too far | folded or too far | median distance of the clean (edges) |
|---|---|---|---|---|---|---|---|---|---|---|
| quadriflow-fine | 100 | 69 (69.0 %) | 68 (68.0 %) | 18 (18.0 %) | 18 (18.0 %) | 15 (15.0 %) | 37 | 39 | 51 | 0.572 |
| quadriflow-sharp-fine | 100 | 49 (49.0 %) | 49 (49.0 %) | 10 (10.0 %) | 10 (10.0 %) | 10 (10.0 %) | 34 | 18 | 37 | 0.598 |
| quadriflow-sharp | 100 | 46 (46.0 %) | 44 (44.0 %) | 9 (9.0 %) | 9 (9.0 %) | 9 (9.0 %) | 31 | 26 | 36 | 0.596 |
| quadriflow | 100 | 66 (66.0 %) | 64 (64.0 %) | 15 (15.0 %) | 15 (15.0 %) | 15 (15.0 %) | 32 | 41 | 51 | 0.68 |

- quadriflow-fine, closed but not clean: distance 39, crossed face 29, layered 26, against the input 7, inside out 1; folds put into its clean results on purpose: 314 of 315 found
- quadriflow-sharp-fine, closed but not clean: crossed face 32, layered 30, distance 18, degenerate face 17, against the input 14; folds put into its clean results on purpose: 186 of 186 found
- quadriflow-sharp, closed but not clean: crossed face 30, distance 26, layered 24, degenerate face 16, against the input 10; folds put into its clean results on purpose: 150 of 151 found
- quadriflow, closed but not clean: distance 41, crossed face 28, layered 18, against the input 8, inside out 1; folds put into its clean results on purpose: 249 of 251 found

## quadriflow-fine

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| all | 100 | 69 (69.0 %) | 1.3 | 1 | 0.0587 | 31.3 | 2.01 | 1.81 |

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| 10-40k | 27 | 18 (66.7 %) | 1.33 | 1 | 0.0441 | 29.6 | 2.04 | 1.87 |
| 2-10k | 29 | 16 (55.2 %) | 1.28 | 1 | 0.069 | 31.8 | 2.18 | 1.2 |
| 40-100k | 16 | 12 (75.0 %) | 1.24 | 1 | 0.0488 | 29.7 | 2.07 | 1.95 |
| <2k | 16 | 13 (81.2 %) | 1.38 | 1 | 0.0732 | 30.5 | 1.81 | 0.684 |
| >100k | 12 | 10 (83.3 %) | 1.32 | 1 | 0.067 | 33.6 | 2.03 | 6.08 |

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| genus 0 | 38 | 34 (89.5 %) | 1.27 | 1 | 0.0468 | 30.5 | 1.96 | 2.41 |
| genus 1 | 19 | 16 (84.2 %) | 1.28 | 1 | 0.053 | 29.7 | 2.06 | 1.1 |
| genus 2-3 | 15 | 11 (73.3 %) | 1.35 | 1 | 0.0608 | 29 | 1.9 | 1.99 |
| genus 4+ | 28 | 8 (28.6 %) | 1.4 | 1 | 0.144 | 34.7 | 2.13 | 1.39 |

## quadriflow-sharp-fine

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| all | 100 | 49 (49.0 %) | 1.3 | 1 | 0.0461 | 32.1 | 2.09 | 1.98 |

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| 10-40k | 27 | 13 (48.1 %) | 1.31 | 1 | 0.0446 | 36 | 2.45 | 2.07 |
| 2-10k | 29 | 9 (31.0 %) | 1.3 | 1 | 0.037 | 31.9 | 2.42 | 1.49 |
| 40-100k | 16 | 11 (68.8 %) | 1.26 | 1 | 0.0421 | 32.2 | 2.03 | 1.93 |
| <2k | 16 | 9 (56.2 %) | 1.3 | 1 | 0.0628 | 31.3 | 1.91 | 0.708 |
| >100k | 12 | 7 (58.3 %) | 1.3 | 1 | 0.0495 | 35.3 | 2.25 | 6.79 |

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| genus 0 | 38 | 26 (68.4 %) | 1.29 | 1 | 0.0448 | 32.1 | 2.2 | 2.76 |
| genus 1 | 19 | 13 (68.4 %) | 1.26 | 1 | 0.0436 | 32.1 | 2.03 | 1.48 |
| genus 2-3 | 15 | 6 (40.0 %) | 1.3 | 1 | 0.0482 | 23.4 | 1.83 | 2.12 |
| genus 4+ | 28 | 4 (14.3 %) | 1.36 | 1 | 0.157 | 36.9 | 2.5 | 1.8 |

## quadriflow-sharp

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| all | 100 | 46 (46.0 %) | 0.929 | 1 | 0.0563 | 32.6 | 2.31 | 1.77 |

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| 10-40k | 27 | 14 (51.9 %) | 0.928 | 1 | 0.0479 | 31.5 | 2.4 | 1.71 |
| 2-10k | 29 | 10 (34.5 %) | 0.91 | 1 | 0.0868 | 43.6 | 2.93 | 1.19 |
| 40-100k | 16 | 11 (68.8 %) | 0.976 | 1 | 0.0479 | 29.7 | 2.3 | 1.89 |
| <2k | 16 | 5 (31.2 %) | 0.945 | 1 | 0.0448 | 24.7 | 1.9 | 0.558 |
| >100k | 12 | 6 (50.0 %) | 0.86 | 1 | 0.0738 | 34.2 | 2.26 | 6.62 |

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| genus 0 | 38 | 26 (68.4 %) | 0.905 | 1 | 0.0598 | 32.3 | 2.18 | 2.55 |
| genus 1 | 19 | 12 (63.2 %) | 0.963 | 1 | 0.05 | 32.6 | 2.32 | 1.02 |
| genus 2-3 | 15 | 5 (33.3 %) | 0.945 | 1 | 0.0432 | 29.4 | 2.02 | 1.83 |
| genus 4+ | 28 | 3 (10.7 %) | 0.868 | 1 | 0.152 | 45.3 | 3.06 | 1.45 |

## quadriflow

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| all | 100 | 66 (66.0 %) | 0.944 | 1 | 0.0733 | 32.1 | 2.12 | 1.54 |

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| 10-40k | 27 | 17 (63.0 %) | 0.932 | 1 | 0.0507 | 34.1 | 2.17 | 1.6 |
| 2-10k | 29 | 16 (55.2 %) | 0.952 | 1 | 0.0902 | 35.8 | 2.26 | 0.857 |
| 40-100k | 16 | 11 (68.8 %) | 0.879 | 1 | 0.0592 | 28.6 | 2.11 | 1.79 |
| <2k | 16 | 12 (75.0 %) | 0.949 | 1 | 0.0938 | 29.4 | 1.97 | 0.493 |
| >100k | 12 | 10 (83.3 %) | 0.936 | 1 | 0.0942 | 33.4 | 2.11 | 5.83 |

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| genus 0 | 38 | 35 (92.1 %) | 0.926 | 1 | 0.0592 | 32 | 2.09 | 2 |
| genus 1 | 19 | 14 (73.7 %) | 0.923 | 1 | 0.0589 | 30.5 | 2.03 | 1 |
| genus 2-3 | 15 | 9 (60.0 %) | 0.956 | 1 | 0.0819 | 29.9 | 1.97 | 1.61 |
| genus 4+ | 28 | 8 (28.6 %) | 0.986 | 1 | 0.18 | 36.7 | 2.43 | 1.01 |

