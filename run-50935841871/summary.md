# QuadRemesher against quadriflow, retries

Success = closed, manifold, the input's Euler characteristic (external tools: quadeval; ours: QuadRemesher's own status, which checks the same).

Clean = closed manifold of the input's topology, no folded or degenerate face, not inside out, certified two-sided distance at most one target edge (tools/QuadJudge). At density = within a factor 2 of area / edge^2 faces.

| tool | models | closed | closed, at density | clean | clean, at density | clean, at density, no self-intersection | folded | too far | folded or too far | median distance of the clean (edges) |
|---|---|---|---|---|---|---|---|---|---|---|
| ours | 850 | 452 (53.2 %) | 452 (53.2 %) | 251 (29.5 %) | 251 (29.5 %) | 242 (28.5 %) | 40 | 185 | 201 | 0.651 |
| quadriflow | 850 | 597 (70.2 %) | 587 (69.1 %) | 213 (25.1 %) | 213 (25.1 %) | 199 (23.4 %) | 231 | 328 | 383 | 0.7 |
| retries | 850 | 734 (86.4 %) | 574 (67.5 %) | 381 (44.8 %) | 293 (34.5 %) | 277 (32.6 %) | 127 | 278 | 353 | 0.616 |

- ours, closed but not clean: distance 185, layered 26, crossed face 12, against the input 9; folds put into its clean results on purpose: 3778 of 3846 found
- quadriflow, closed but not clean: distance 330, crossed face 190, layered 138, against the input 33, topology 5, inside out 4; folds put into its clean results on purpose: 3531 of 3548 found
- retries, closed but not clean: distance 278, layered 102, crossed face 38, against the input 9; folds put into its clean results on purpose: 6180 of 6318 found

## ours

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| all | 850 | 452 (53.2 %) | 0.915 | 0.862 | 0.146 | 22 | 1.54 | 3.26 |

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| 10-40k | 249 | 136 (54.6 %) | 0.923 | 0.86 | 0.145 | 22.1 | 1.54 | 3.23 |
| 2-10k | 251 | 119 (47.4 %) | 0.921 | 0.852 | 0.162 | 22.4 | 1.54 | 2.88 |
| 40-100k | 150 | 85 (56.7 %) | 0.919 | 0.856 | 0.156 | 22.3 | 1.55 | 4.29 |
| <2k | 120 | 66 (55.0 %) | 0.918 | 0.865 | 0.142 | 21.8 | 1.52 | 2.45 |
| >100k | 80 | 46 (57.5 %) | 0.895 | 0.89 | 0.116 | 18.9 | 1.48 | 7.89 |

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| genus 0 | 365 | 273 (74.8 %) | 0.91 | 0.864 | 0.141 | 21.5 | 1.53 | 3.17 |
| genus 1 | 177 | 106 (59.9 %) | 0.933 | 0.868 | 0.145 | 22 | 1.54 | 3.16 |
| genus 2-3 | 98 | 44 (44.9 %) | 0.91 | 0.855 | 0.163 | 23.9 | 1.56 | 3.46 |
| genus 4+ | 210 | 29 (13.8 %) | 0.914 | 0.83 | 0.191 | 25.6 | 1.62 | 3.48 |

## quadriflow

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| all | 850 | 597 (70.2 %) | 0.93 | 1 | 0.0639 | 28.9 | 1.96 | 1.11 |

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| 10-40k | 249 | 186 (74.7 %) | 0.931 | 1 | 0.0589 | 29.8 | 1.96 | 0.991 |
| 2-10k | 251 | 167 (66.5 %) | 0.94 | 1 | 0.0764 | 30.4 | 2.03 | 0.84 |
| 40-100k | 150 | 99 (66.0 %) | 0.917 | 1 | 0.0609 | 28.2 | 1.94 | 1.81 |
| <2k | 120 | 89 (74.2 %) | 0.94 | 1 | 0.0698 | 27.9 | 1.9 | 0.544 |
| >100k | 80 | 56 (70.0 %) | 0.879 | 1 | 0.0534 | 28.3 | 1.85 | 6.63 |

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| genus 0 | 365 | 344 (94.2 %) | 0.911 | 1 | 0.0608 | 28.7 | 1.9 | 1.08 |
| genus 1 | 177 | 143 (80.8 %) | 0.94 | 1 | 0.0554 | 28.1 | 1.96 | 1.03 |
| genus 2-3 | 98 | 60 (61.2 %) | 0.96 | 1 | 0.0821 | 28.6 | 2.05 | 1.22 |
| genus 4+ | 210 | 50 (23.8 %) | 0.955 | 1 | 0.104 | 34.5 | 2.23 | 1.14 |

## retries

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| all | 850 | 734 (86.4 %) | 0.968 | 0.868 | 0.143 | 21.7 | 1.53 | 5 |

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| 10-40k | 249 | 215 (86.3 %) | 0.987 | 0.867 | 0.143 | 21.8 | 1.53 | 4.3 |
| 2-10k | 251 | 214 (85.3 %) | 0.977 | 0.86 | 0.15 | 22 | 1.53 | 4.25 |
| 40-100k | 150 | 126 (84.0 %) | 0.959 | 0.867 | 0.148 | 21.7 | 1.54 | 5.52 |
| <2k | 120 | 108 (90.0 %) | 0.955 | 0.867 | 0.144 | 21.9 | 1.52 | 3.24 |
| >100k | 80 | 71 (88.8 %) | 0.928 | 0.891 | 0.116 | 19.2 | 1.48 | 15.2 |

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| genus 0 | 365 | 336 (92.1 %) | 0.931 | 0.866 | 0.141 | 21.4 | 1.53 | 3.51 |
| genus 1 | 177 | 166 (93.8 %) | 0.972 | 0.872 | 0.137 | 21.8 | 1.51 | 3.93 |
| genus 2-3 | 98 | 86 (87.8 %) | 1.01 | 0.879 | 0.138 | 21.7 | 1.52 | 5.1 |
| genus 4+ | 210 | 146 (69.5 %) | 3.47 | 0.86 | 0.168 | 22.3 | 1.55 | 23.3 |

