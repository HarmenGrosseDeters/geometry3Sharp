# QuadRemesher against creases, quadriflow-fine, quadriflow-mcf, quadriflow-sharp-fine, quadriflow-sharp-mcf, quadriflow-sharp, quadriflow

Success = closed, manifold, the input's Euler characteristic (external tools: quadeval; ours: QuadRemesher's own status, which checks the same).

Clean = closed manifold of the input's topology, no folded or degenerate face, not inside out, certified two-sided distance at most one target edge (tools/QuadJudge). At density = within a factor 2 of area / edge^2 faces.

| tool | models | closed | closed, at density | clean | clean, at density | clean, at density, no self-intersection | folded | too far | folded or too far | median distance of the clean (edges) |
|---|---|---|---|---|---|---|---|---|---|---|
| creases | 100 | 14 (14.0 %) | 13 (13.0 %) | 9 (9.0 %) | 9 (9.0 %) | 9 (9.0 %) | 2 | 5 | 5 | 0.611 |
| ours | 100 | 49 (49.0 %) | 49 (49.0 %) | 22 (22.0 %) | 22 (22.0 %) | 21 (21.0 %) | 5 | 25 | 27 | 0.608 |
| quadriflow-fine | 100 | 69 (69.0 %) | 68 (68.0 %) | 18 (18.0 %) | 18 (18.0 %) | 15 (15.0 %) | 37 | 39 | 51 | 0.572 |
| quadriflow-mcf | 100 | 63 (63.0 %) | 61 (61.0 %) | 16 (16.0 %) | 16 (16.0 %) | 13 (13.0 %) | 29 | 42 | 47 | 0.68 |
| quadriflow-sharp-fine | 100 | 49 (49.0 %) | 49 (49.0 %) | 10 (10.0 %) | 10 (10.0 %) | 10 (10.0 %) | 34 | 18 | 37 | 0.598 |
| quadriflow-sharp-mcf | 100 | 47 (47.0 %) | 46 (46.0 %) | 10 (10.0 %) | 10 (10.0 %) | 10 (10.0 %) | 29 | 27 | 36 | 0.642 |
| quadriflow-sharp | 100 | 46 (46.0 %) | 44 (44.0 %) | 9 (9.0 %) | 9 (9.0 %) | 9 (9.0 %) | 31 | 26 | 36 | 0.596 |
| quadriflow | 100 | 66 (66.0 %) | 64 (64.0 %) | 15 (15.0 %) | 15 (15.0 %) | 15 (15.0 %) | 32 | 41 | 51 | 0.68 |

- creases, closed but not clean: distance 5, crossed face 2, layered 2; folds put into its clean results on purpose: 142 of 142 found
- ours, closed but not clean: distance 25, layered 4, against the input 1, crossed face 1; folds put into its clean results on purpose: 336 of 340 found
- quadriflow-fine, closed but not clean: distance 39, crossed face 29, layered 26, against the input 7, inside out 1; folds put into its clean results on purpose: 314 of 315 found
- quadriflow-mcf, closed but not clean: distance 42, crossed face 25, layered 17, against the input 4; folds put into its clean results on purpose: 262 of 262 found
- quadriflow-sharp-fine, closed but not clean: crossed face 32, layered 30, distance 18, degenerate face 17, against the input 14; folds put into its clean results on purpose: 186 of 186 found
- quadriflow-sharp-mcf, closed but not clean: crossed face 28, distance 27, layered 25, degenerate face 16, against the input 10, inside out 1; folds put into its clean results on purpose: 147 of 147 found
- quadriflow-sharp, closed but not clean: crossed face 30, distance 26, layered 24, degenerate face 16, against the input 10; folds put into its clean results on purpose: 150 of 151 found
- quadriflow, closed but not clean: distance 41, crossed face 28, layered 18, against the input 8, inside out 1; folds put into its clean results on purpose: 249 of 251 found

## creases

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| all | 100 | 14 (14.0 %) | 0.953 | 0.807 | 0.194 | 28.7 | 1.89 | 3.18 |

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| 10-40k | 27 | 4 (14.8 %) | 0.904 | 0.783 | 0.197 | 30.7 | 2.09 | 3.08 |
| 2-10k | 29 | 1 (3.4 %) | 0.962 | 0.818 | 0.186 | 28.6 | 1.86 | 2.98 |
| 40-100k | 16 | 4 (25.0 %) | 0.943 | 0.812 | 0.198 | 27.9 | 1.94 | 4.46 |
| <2k | 16 | 2 (12.5 %) | 1.03 | 0.749 | 0.228 | 32 | 1.97 | 2.33 |
| >100k | 12 | 3 (25.0 %) | 0.977 | 0.822 | 0.16 | 27.4 | 1.76 | 6.97 |

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| genus 0 | 38 | 11 (28.9 %) | 0.942 | 0.796 | 0.203 | 31.9 | 1.92 | 3.59 |
| genus 1 | 19 | 2 (10.5 %) | 1.02 | 0.79 | 0.205 | 26.1 | 1.92 | 3.19 |
| genus 2-3 | 15 | 1 (6.7 %) | 0.962 | 0.818 | 0.186 | 28.6 | 1.86 | 2.95 |
| genus 4+ | 28 | 0 (0.0 %) | - | - | - | - | - | 3.13 |

## ours

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| all | 100 | 49 (49.0 %) | 0.917 | 0.845 | 0.154 | 22.8 | 1.54 | 3.11 |

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| 10-40k | 27 | 12 (44.4 %) | 0.926 | 0.837 | 0.154 | 22.8 | 1.57 | 2.89 |
| 2-10k | 29 | 12 (41.4 %) | 0.914 | 0.849 | 0.166 | 23 | 1.54 | 2.82 |
| 40-100k | 16 | 10 (62.5 %) | 0.942 | 0.875 | 0.138 | 22.4 | 1.52 | 4.37 |
| <2k | 16 | 6 (37.5 %) | 0.938 | 0.863 | 0.149 | 19.1 | 1.54 | 2.55 |
| >100k | 12 | 9 (75.0 %) | 0.87 | 0.869 | 0.151 | 22.9 | 1.53 | 7.21 |

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| genus 0 | 38 | 27 (71.1 %) | 0.913 | 0.845 | 0.152 | 22.8 | 1.54 | 3.49 |
| genus 1 | 19 | 10 (52.6 %) | 0.958 | 0.875 | 0.138 | 21.5 | 1.52 | 2.79 |
| genus 2-3 | 15 | 7 (46.7 %) | 0.937 | 0.872 | 0.138 | 20.4 | 1.49 | 2.82 |
| genus 4+ | 28 | 5 (17.9 %) | 0.917 | 0.763 | 0.281 | 26.7 | 1.68 | 3.14 |

## quadriflow-fine

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| all | 100 | 69 (69.0 %) | 1.3 | 1 | 0.0587 | 31.3 | 2.01 | 1.54 |

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| 10-40k | 27 | 18 (66.7 %) | 1.33 | 1 | 0.0441 | 29.6 | 2.04 | 1.43 |
| 2-10k | 29 | 16 (55.2 %) | 1.28 | 1 | 0.069 | 31.8 | 2.18 | 1.08 |
| 40-100k | 16 | 12 (75.0 %) | 1.24 | 1 | 0.0488 | 29.7 | 2.07 | 1.91 |
| <2k | 16 | 13 (81.2 %) | 1.38 | 1 | 0.0732 | 30.5 | 1.81 | 0.784 |
| >100k | 12 | 10 (83.3 %) | 1.32 | 1 | 0.067 | 33.6 | 2.03 | 6.43 |

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| genus 0 | 38 | 34 (89.5 %) | 1.27 | 1 | 0.0468 | 30.5 | 1.96 | 2.49 |
| genus 1 | 19 | 16 (84.2 %) | 1.28 | 1 | 0.053 | 29.7 | 2.06 | 1.32 |
| genus 2-3 | 15 | 11 (73.3 %) | 1.35 | 1 | 0.0608 | 29 | 1.9 | 1.89 |
| genus 4+ | 28 | 8 (28.6 %) | 1.4 | 1 | 0.144 | 34.7 | 2.13 | 1.13 |

## quadriflow-mcf

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| all | 100 | 63 (63.0 %) | 0.924 | 1 | 0.0792 | 31.1 | 2.08 | 2.11 |

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| 10-40k | 27 | 16 (59.3 %) | 0.928 | 1 | 0.0539 | 31.4 | 1.92 | 1.92 |
| 2-10k | 29 | 16 (55.2 %) | 0.937 | 1 | 0.0984 | 35.8 | 2.31 | 1.25 |
| 40-100k | 16 | 11 (68.8 %) | 0.874 | 1 | 0.0591 | 30.5 | 2.1 | 3.75 |
| <2k | 16 | 10 (62.5 %) | 0.96 | 1 | 0.101 | 28.5 | 2.05 | 0.817 |
| >100k | 12 | 10 (83.3 %) | 0.916 | 1 | 0.0909 | 34.1 | 2.05 | 19.7 |

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| genus 0 | 38 | 33 (86.8 %) | 0.896 | 1 | 0.0555 | 30.7 | 2.03 | 4.12 |
| genus 1 | 19 | 14 (73.7 %) | 0.892 | 1 | 0.0623 | 30.9 | 2.02 | 1.94 |
| genus 2-3 | 15 | 8 (53.3 %) | 0.975 | 1 | 0.0966 | 30.2 | 1.91 | 2.16 |
| genus 4+ | 28 | 8 (28.6 %) | 0.976 | 1 | 0.188 | 36.9 | 2.21 | 1.47 |

## quadriflow-sharp-fine

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| all | 100 | 49 (49.0 %) | 1.3 | 1 | 0.0461 | 32.1 | 2.09 | 1.93 |

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| 10-40k | 27 | 13 (48.1 %) | 1.31 | 1 | 0.0446 | 36 | 2.45 | 2.14 |
| 2-10k | 29 | 9 (31.0 %) | 1.3 | 1 | 0.037 | 31.9 | 2.42 | 1.21 |
| 40-100k | 16 | 11 (68.8 %) | 1.26 | 1 | 0.0421 | 32.2 | 2.03 | 2 |
| <2k | 16 | 9 (56.2 %) | 1.3 | 1 | 0.0628 | 31.3 | 1.91 | 0.909 |
| >100k | 12 | 7 (58.3 %) | 1.3 | 1 | 0.0495 | 35.3 | 2.25 | 6.73 |

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| genus 0 | 38 | 26 (68.4 %) | 1.29 | 1 | 0.0448 | 32.1 | 2.2 | 2.63 |
| genus 1 | 19 | 13 (68.4 %) | 1.26 | 1 | 0.0436 | 32.1 | 2.03 | 1.35 |
| genus 2-3 | 15 | 6 (40.0 %) | 1.3 | 1 | 0.0482 | 23.4 | 1.83 | 2.14 |
| genus 4+ | 28 | 4 (14.3 %) | 1.36 | 1 | 0.157 | 36.9 | 2.5 | 1.4 |

## quadriflow-sharp-mcf

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| all | 100 | 47 (47.0 %) | 0.883 | 1 | 0.0584 | 32 | 2.17 | 2.99 |

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| 10-40k | 27 | 14 (51.9 %) | 0.889 | 1 | 0.0534 | 32.6 | 2.33 | 3.2 |
| 2-10k | 29 | 11 (37.9 %) | 0.936 | 1 | 0.112 | 37.3 | 2.66 | 1.7 |
| 40-100k | 16 | 10 (62.5 %) | 0.971 | 1 | 0.0501 | 28.8 | 2.14 | 4.34 |
| <2k | 16 | 6 (37.5 %) | 0.931 | 1 | 0.047 | 24.4 | 1.82 | 1.12 |
| >100k | 12 | 6 (50.0 %) | 0.846 | 1 | 0.0804 | 32.3 | 2.34 | 49.1 |

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| genus 0 | 38 | 25 (65.8 %) | 0.859 | 1 | 0.0533 | 32 | 2.11 | 5.11 |
| genus 1 | 19 | 12 (63.2 %) | 0.944 | 1 | 0.0547 | 29.3 | 2.17 | 1.72 |
| genus 2-3 | 15 | 6 (40.0 %) | 0.916 | 1 | 0.0589 | 25.6 | 1.94 | 3.27 |
| genus 4+ | 28 | 4 (14.3 %) | 0.892 | 1 | 0.172 | 45.6 | 2.83 | 2.08 |

## quadriflow-sharp

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| all | 100 | 46 (46.0 %) | 0.929 | 1 | 0.0563 | 32.6 | 2.31 | 1.6 |

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| 10-40k | 27 | 14 (51.9 %) | 0.928 | 1 | 0.0479 | 31.5 | 2.4 | 1.54 |
| 2-10k | 29 | 10 (34.5 %) | 0.91 | 1 | 0.0868 | 43.6 | 2.93 | 0.964 |
| 40-100k | 16 | 11 (68.8 %) | 0.976 | 1 | 0.0479 | 29.7 | 2.3 | 1.91 |
| <2k | 16 | 5 (31.2 %) | 0.945 | 1 | 0.0448 | 24.7 | 1.9 | 0.609 |
| >100k | 12 | 6 (50.0 %) | 0.86 | 1 | 0.0738 | 34.2 | 2.26 | 6.59 |

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| genus 0 | 38 | 26 (68.4 %) | 0.905 | 1 | 0.0598 | 32.3 | 2.18 | 2.3 |
| genus 1 | 19 | 12 (63.2 %) | 0.963 | 1 | 0.05 | 32.6 | 2.32 | 1.1 |
| genus 2-3 | 15 | 5 (33.3 %) | 0.945 | 1 | 0.0432 | 29.4 | 2.02 | 1.67 |
| genus 4+ | 28 | 3 (10.7 %) | 0.868 | 1 | 0.152 | 45.3 | 3.06 | 1.18 |

## quadriflow

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| all | 100 | 66 (66.0 %) | 0.944 | 1 | 0.0733 | 32.1 | 2.12 | 1.37 |

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| 10-40k | 27 | 17 (63.0 %) | 0.932 | 1 | 0.0507 | 34.1 | 2.17 | 1.22 |
| 2-10k | 29 | 16 (55.2 %) | 0.952 | 1 | 0.0902 | 35.8 | 2.26 | 0.762 |
| 40-100k | 16 | 11 (68.8 %) | 0.879 | 1 | 0.0592 | 28.6 | 2.11 | 1.74 |
| <2k | 16 | 12 (75.0 %) | 0.949 | 1 | 0.0938 | 29.4 | 1.97 | 0.53 |
| >100k | 12 | 10 (83.3 %) | 0.936 | 1 | 0.0942 | 33.4 | 2.11 | 6.01 |

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| genus 0 | 38 | 35 (92.1 %) | 0.926 | 1 | 0.0592 | 32 | 2.09 | 2.08 |
| genus 1 | 19 | 14 (73.7 %) | 0.923 | 1 | 0.0589 | 30.5 | 2.03 | 1.12 |
| genus 2-3 | 15 | 9 (60.0 %) | 0.956 | 1 | 0.0819 | 29.9 | 1.97 | 1.44 |
| genus 4+ | 28 | 8 (28.6 %) | 0.986 | 1 | 0.18 | 36.7 | 2.43 | 0.94 |

