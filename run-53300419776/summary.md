# QuadRemesher against plain, quadriflow, quadwild

Success = closed, manifold, the input's Euler characteristic (external tools: quadeval; ours: QuadRemesher's own status, which checks the same).

Clean = closed manifold of the input's topology, no folded or degenerate face, not inside out, certified two-sided distance at most one target edge (tools/QuadJudge). At density = within a factor 2 of area / edge^2 faces.

| tool | models | closed | closed, at density | clean | clean, at density | clean, at density, no self-intersection | folded | too far | folded or too far | median distance of the clean (edges) |
|---|---|---|---|---|---|---|---|---|---|---|
| plain | 152 | 100 (65.8 %) | 100 (65.8 %) | 95 (62.5 %) | 95 (62.5 %) | 90 (59.2 %) | 0 | 5 | 5 | 0.603 |
| quadriflow | 152 | 100 (65.8 %) | 100 (65.8 %) | 44 (28.9 %) | 44 (28.9 %) | 41 (27.0 %) | 41 | 43 | 56 | 0.68 |
| quadwild | 152 | 123 (80.9 %) | 70 (46.1 %) | 8 (5.3 %) | 5 (3.3 %) | 5 (3.3 %) | 111 | 67 | 115 | 0.498 |

- plain, closed but not clean: distance 5; folds put into its clean results on purpose: 1426 of 1458 found
- quadriflow, closed but not clean: distance 43, crossed face 31, layered 23, against the input 3; folds put into its clean results on purpose: 743 of 743 found
- quadwild, closed but not clean: layered 103, crossed face 90, against the input 68, distance 67, degenerate face 12, inside out 4; folds put into its clean results on purpose: 111 of 111 found

## plain

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| all | 152 | 100 (65.8 %) | 0.951 | 0.855 | 0.161 | 22.9 | 1.55 | 4.54 |

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| 10-40k | 36 | 21 (58.3 %) | 0.96 | 0.845 | 0.166 | 22.2 | 1.53 | 5.6 |
| 2-10k | 79 | 49 (62.0 %) | 0.957 | 0.86 | 0.162 | 22.4 | 1.55 | 4.66 |
| <2k | 31 | 26 (83.9 %) | 0.943 | 0.841 | 0.16 | 23.5 | 1.58 | 2.93 |
| >100k | 6 | 4 (66.7 %) | 0.95 | 0.851 | 0.165 | 23.3 | 1.55 | 19.9 |

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| genus 0 | 61 | 50 (82.0 %) | 0.95 | 0.87 | 0.148 | 21.8 | 1.53 | 4.21 |
| genus 1 | 26 | 24 (92.3 %) | 0.953 | 0.847 | 0.157 | 23.2 | 1.56 | 3.54 |
| genus 2-3 | 27 | 17 (63.0 %) | 0.951 | 0.848 | 0.176 | 22.6 | 1.55 | 4.07 |
| genus 4+ | 38 | 9 (23.7 %) | 0.96 | 0.832 | 0.213 | 26.2 | 1.63 | 6.38 |

## quadriflow

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| all | 152 | 100 (65.8 %) | 0.929 | 1 | 0.0578 | 26.8 | 1.81 | 0.843 |

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| 10-40k | 36 | 25 (69.4 %) | 0.919 | 1 | 0.0865 | 29.2 | 1.92 | 1.07 |
| 2-10k | 79 | 46 (58.2 %) | 0.956 | 1 | 0.0523 | 25.4 | 1.78 | 0.848 |
| <2k | 31 | 24 (77.4 %) | 0.946 | 1 | 0.0597 | 27.5 | 1.79 | 0.4 |
| >100k | 6 | 5 (83.3 %) | 0.975 | 1 | 0.0498 | 27.4 | 1.71 | 14.9 |

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| genus 0 | 61 | 54 (88.5 %) | 0.912 | 1 | 0.0523 | 26.8 | 1.77 | 0.912 |
| genus 1 | 26 | 22 (84.6 %) | 0.973 | 1 | 0.0498 | 24.5 | 1.74 | 0.647 |
| genus 2-3 | 27 | 17 (63.0 %) | 0.975 | 1 | 0.0608 | 27 | 1.9 | 0.558 |
| genus 4+ | 38 | 7 (18.4 %) | 0.926 | 1 | 0.111 | 33.7 | 2.27 | 1.16 |

## quadwild

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| all | 152 | 123 (80.9 %) | 1.15 | 1 | 0.11 | 59.9 | 5.59 | 12.1 |

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| 10-40k | 36 | 28 (77.8 %) | 1.25 | 1 | 0.112 | 60.8 | 5.53 | 13.7 |
| 2-10k | 79 | 66 (83.5 %) | 1.25 | 1 | 0.11 | 62.2 | 5.5 | 16.1 |
| <2k | 31 | 25 (80.6 %) | 0.873 | 1 | 0.106 | 57.7 | 5.87 | 6.5 |
| >100k | 6 | 4 (66.7 %) | 12.7 | 1 | 0.109 | 55.2 | 5.33 | 56.2 |

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| genus 0 | 61 | 47 (77.0 %) | 1.03 | 1 | 0.118 | 59.9 | 5.7 | 11 |
| genus 1 | 26 | 21 (80.8 %) | 0.873 | 1 | 0.0801 | 57.7 | 4.96 | 8.34 |
| genus 2-3 | 27 | 23 (85.2 %) | 1.06 | 1 | 0.0887 | 63.6 | 7.27 | 8.63 |
| genus 4+ | 38 | 32 (84.2 %) | 2.43 | 1 | 0.115 | 59.3 | 5.32 | 27.6 |

