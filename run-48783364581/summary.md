# QuadRemesher against Instant Meshes and QuadriFlow

Success = closed, manifold, the input's Euler characteristic (the same judge for every tool).

## instant

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| all | 850 | 188 (22.1 %) | 0.988 | 1 | 0.0818 | 25.8 | 1.79 | 0.231 |

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| 10-40k | 250 | 65 (26.0 %) | 0.992 | 1 | 0.0893 | 27 | 1.82 | 0.242 |
| 2-10k | 250 | 39 (15.6 %) | 1.01 | 1 | 0.077 | 26.3 | 1.8 | 0.147 |
| 40-100k | 150 | 30 (20.0 %) | 0.986 | 1 | 0.0817 | 25.1 | 1.78 | 0.595 |
| <2k | 120 | 27 (22.5 %) | 1 | 1 | 0.0816 | 25.4 | 1.8 | 0.11 |
| >100k | 80 | 27 (33.8 %) | 0.936 | 1 | 0.0499 | 19 | 1.59 | 2.06 |

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| genus 0 | 365 | 138 (37.8 %) | 0.983 | 1 | 0.0778 | 25.3 | 1.76 | 0.27 |
| genus 1 | 177 | 40 (22.6 %) | 1.01 | 1 | 0.0855 | 26.8 | 1.82 | 0.215 |
| genus 2-3 | 97 | 8 (8.2 %) | 0.976 | 1 | 0.111 | 28.4 | 1.86 | 0.208 |
| genus 4+ | 211 | 2 (0.9 %) | 0.993 | 1 | 0.0957 | 28.6 | 1.89 | 0.216 |

## ours

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| all | 850 | 453 (53.3 %) | - | 0.862 | 0.145 | 22 | 1.54 | 3.52 |

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| 10-40k | 250 | 137 (54.8 %) | - | 0.859 | 0.145 | 22.2 | 1.55 | 3.47 |
| 2-10k | 250 | 119 (47.6 %) | - | 0.854 | 0.161 | 22.3 | 1.54 | 3.14 |
| 40-100k | 150 | 85 (56.7 %) | - | 0.856 | 0.156 | 22.3 | 1.55 | 4.68 |
| <2k | 120 | 66 (55.0 %) | - | 0.865 | 0.142 | 21.8 | 1.52 | 2.74 |
| >100k | 80 | 46 (57.5 %) | - | 0.89 | 0.116 | 18.9 | 1.48 | 9.45 |

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| genus 0 | 365 | 274 (75.1 %) | - | 0.864 | 0.141 | 21.5 | 1.53 | 3.23 |
| genus 1 | 177 | 106 (59.9 %) | - | 0.868 | 0.145 | 22 | 1.54 | 3.41 |
| genus 2-3 | 97 | 43 (44.3 %) | - | 0.858 | 0.162 | 23.8 | 1.56 | 3.6 |
| genus 4+ | 211 | 30 (14.2 %) | - | 0.829 | 0.194 | 25.5 | 1.63 | 3.91 |

## quadriflow

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| all | 850 | 597 (70.2 %) | 0.93 | 1 | 0.0639 | 28.9 | 1.96 | 1.23 |

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| 10-40k | 250 | 187 (74.8 %) | 0.931 | 1 | 0.0599 | 29.9 | 1.96 | 1.08 |
| 2-10k | 250 | 166 (66.4 %) | 0.938 | 1 | 0.0761 | 30.4 | 2.02 | 0.887 |
| 40-100k | 150 | 99 (66.0 %) | 0.917 | 1 | 0.0609 | 28.2 | 1.94 | 1.94 |
| <2k | 120 | 89 (74.2 %) | 0.94 | 1 | 0.0698 | 27.9 | 1.9 | 0.605 |
| >100k | 80 | 56 (70.0 %) | 0.879 | 1 | 0.0534 | 28.3 | 1.85 | 7.89 |

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| genus 0 | 365 | 344 (94.2 %) | 0.911 | 1 | 0.0608 | 28.7 | 1.9 | 1.2 |
| genus 1 | 177 | 143 (80.8 %) | 0.94 | 1 | 0.0554 | 28.1 | 1.96 | 1.16 |
| genus 2-3 | 97 | 59 (60.8 %) | 0.96 | 1 | 0.0819 | 28.6 | 2.04 | 1.27 |
| genus 4+ | 211 | 51 (24.2 %) | 0.956 | 1 | 0.105 | 34.5 | 2.22 | 1.25 |

