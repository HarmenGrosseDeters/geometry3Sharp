# QuadRemesher against Instant Meshes and QuadriFlow

Success = closed, manifold, the input's Euler characteristic (the same judge for every tool).

## instant

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| all | 779 | 176 (22.6 %) | 0.988 | 1 | 0.0825 | 25.8 | 1.79 | 0.223 |

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| 10-40k | 236 | 62 (26.3 %) | 0.991 | 1 | 0.0899 | 27.2 | 1.83 | 0.234 |
| 2-10k | 225 | 38 (16.9 %) | 1 | 1 | 0.0766 | 26.1 | 1.79 | 0.141 |
| 40-100k | 139 | 26 (18.7 %) | 0.986 | 1 | 0.0834 | 25.1 | 1.78 | 0.559 |
| <2k | 108 | 27 (25.0 %) | 1 | 1 | 0.0816 | 25.4 | 1.8 | 0.0995 |
| >100k | 71 | 23 (32.4 %) | 0.937 | 1 | 0.0499 | 19 | 1.59 | 1.93 |

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| genus 0 | 334 | 128 (38.3 %) | 0.986 | 1 | 0.0801 | 25.4 | 1.77 | 0.245 |
| genus 1 | 164 | 38 (23.2 %) | 1 | 1 | 0.0878 | 26.8 | 1.8 | 0.199 |
| genus 2-3 | 91 | 8 (8.8 %) | 0.976 | 1 | 0.111 | 28.4 | 1.86 | 0.206 |
| genus 4+ | 190 | 2 (1.1 %) | 0.993 | 1 | 0.0957 | 28.6 | 1.89 | 0.216 |

## ours

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| all | 779 | 418 (53.7 %) | - | 0.861 | 0.146 | 22 | 1.54 | 3.39 |

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| 10-40k | 236 | 131 (55.5 %) | - | 0.857 | 0.146 | 22.2 | 1.55 | 3.25 |
| 2-10k | 225 | 112 (49.8 %) | - | 0.857 | 0.152 | 22.1 | 1.54 | 3.04 |
| 40-100k | 139 | 75 (54.0 %) | - | 0.856 | 0.156 | 22.4 | 1.56 | 4.46 |
| <2k | 108 | 60 (55.6 %) | - | 0.865 | 0.142 | 21.4 | 1.53 | 2.51 |
| >100k | 71 | 40 (56.3 %) | - | 0.884 | 0.119 | 19 | 1.5 | 8.84 |

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| genus 0 | 334 | 250 (74.9 %) | - | 0.864 | 0.142 | 21.5 | 1.53 | 3.19 |
| genus 1 | 164 | 99 (60.4 %) | - | 0.867 | 0.146 | 21.9 | 1.54 | 3.23 |
| genus 2-3 | 91 | 42 (46.2 %) | - | 0.861 | 0.161 | 23.8 | 1.56 | 3.68 |
| genus 4+ | 190 | 27 (14.2 %) | - | 0.83 | 0.191 | 25.5 | 1.62 | 3.7 |

## quadriflow

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| all | 779 | 549 (70.5 %) | 0.932 | 1 | 0.0631 | 28.7 | 1.95 | 1.2 |

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| 10-40k | 236 | 175 (74.2 %) | 0.93 | 1 | 0.0579 | 29.6 | 1.96 | 1.02 |
| 2-10k | 225 | 154 (68.4 %) | 0.942 | 1 | 0.075 | 30.2 | 2.01 | 0.874 |
| 40-100k | 139 | 89 (64.0 %) | 0.919 | 1 | 0.0609 | 28.1 | 1.93 | 1.8 |
| <2k | 108 | 80 (74.1 %) | 0.94 | 1 | 0.0638 | 26.9 | 1.87 | 0.568 |
| >100k | 71 | 51 (71.8 %) | 0.886 | 1 | 0.0593 | 28.8 | 1.87 | 7.27 |

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| genus 0 | 334 | 315 (94.3 %) | 0.914 | 1 | 0.0599 | 28.6 | 1.89 | 1.19 |
| genus 1 | 164 | 134 (81.7 %) | 0.941 | 1 | 0.05 | 27.9 | 1.95 | 1.2 |
| genus 2-3 | 91 | 56 (61.5 %) | 0.96 | 1 | 0.0787 | 28.2 | 2.04 | 1.22 |
| genus 4+ | 190 | 44 (23.2 %) | 0.957 | 1 | 0.0999 | 34.5 | 2.19 | 1.18 |

