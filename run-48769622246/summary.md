# QuadRemesher against Instant Meshes and QuadriFlow

Success = closed, manifold, the input's Euler characteristic (the same judge for every tool).

## instant

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| all | 20 | 5 (25.0 %) | 0.996 | 1 | 0.0712 | 22.1 | 1.65 | 0.15 |

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| 10-40k | 2 | 0 (0.0 %) | - | - | - | - | - | 0.138 |
| 2-10k | 7 | 2 (28.6 %) | 1.02 | 1 | 0.0507 | 18.1 | 1.54 | 0.148 |
| 40-100k | 4 | 0 (0.0 %) | - | - | - | - | - | 0.593 |
| <2k | 5 | 1 (20.0 %) | 0.968 | 1 | 0.0752 | 23.9 | 1.81 | 0.072 |
| >100k | 2 | 2 (100.0 %) | 1.21 | 1 | 0.0852 | 26.4 | 1.85 | 1.94 |

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| genus 0 | 6 | 1 (16.7 %) | 0.968 | 1 | 0.0752 | 23.9 | 1.81 | 0.158 |
| genus 1 | 7 | 3 (42.9 %) | 1.05 | 1 | 0.0468 | 17.6 | 1.59 | 0.15 |
| genus 2-3 | 3 | 1 (33.3 %) | 0.984 | 1 | 0.124 | 35.3 | 2.11 | 0.067 |
| genus 4+ | 4 | 0 (0.0 %) | - | - | - | - | - | 0.282 |

## ours

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| all | 20 | 8 (40.0 %) | - | 0.889 | 0.122 | 20.6 | 1.53 | 2.67 |

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| 10-40k | 2 | 0 (0.0 %) | - | - | - | - | - | 2.34 |
| 2-10k | 7 | 3 (42.9 %) | - | 0.89 | 0.122 | 17.4 | 1.49 | 2.24 |
| 40-100k | 4 | 1 (25.0 %) | - | 0.888 | 0.11 | 19.8 | 1.48 | 4.49 |
| <2k | 5 | 2 (40.0 %) | - | 0.901 | 0.109 | 20.4 | 1.53 | 2.45 |
| >100k | 2 | 2 (100.0 %) | - | 0.779 | 0.239 | 28.4 | 1.82 | 9.2 |

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| genus 0 | 6 | 4 (66.7 %) | - | 0.892 | 0.115 | 19.5 | 1.49 | 3.05 |
| genus 1 | 7 | 3 (42.9 %) | - | 0.836 | 0.168 | 24.4 | 1.59 | 2.52 |
| genus 2-3 | 3 | 1 (33.3 %) | - | 0.834 | 0.201 | 25.5 | 1.68 | 1.69 |
| genus 4+ | 4 | 0 (0.0 %) | - | - | - | - | - | 3.35 |

## quadriflow

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| all | 20 | 11 (55.0 %) | 0.943 | 1 | 0.0492 | 24.1 | 1.81 | 1.06 |

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| 10-40k | 2 | 0 (0.0 %) | - | - | - | - | - | 0.387 |
| 2-10k | 7 | 4 (57.1 %) | 0.905 | 1 | 0.0394 | 21.3 | 1.74 | 1.03 |
| 40-100k | 4 | 2 (50.0 %) | 0.9 | 1 | 0.0623 | 33.1 | 2.1 | 2.19 |
| <2k | 5 | 4 (80.0 %) | 0.923 | 1 | 0.0549 | 25.5 | 1.84 | 0.447 |
| >100k | 2 | 1 (50.0 %) | 1.07 | 1 | 0.013 | 11.6 | 1.61 | 7.63 |

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| genus 0 | 6 | 5 (83.3 %) | 0.896 | 1 | 0.0516 | 26.9 | 1.87 | 1.01 |
| genus 1 | 7 | 5 (71.4 %) | 0.943 | 1 | 0.0372 | 18.9 | 1.69 | 1.09 |
| genus 2-3 | 3 | 1 (33.3 %) | 1.06 | 1 | 0.153 | 30.3 | 2.17 | 0.338 |
| genus 4+ | 4 | 0 (0.0 %) | - | - | - | - | - | 1.18 |

