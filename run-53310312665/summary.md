# QuadRemesher against plain, quadriflow, quadwild

Success = closed, manifold, the input's Euler characteristic (external tools: quadeval; ours: QuadRemesher's own status, which checks the same).

Clean = closed manifold of the input's topology, no folded or degenerate face, not inside out, certified two-sided distance at most one target edge (tools/QuadJudge). At density = within a factor 2 of area / edge^2 faces.

| tool | models | closed | closed, at density | clean | clean, at density | clean, at density, no self-intersection | folded | too far | folded or too far | median distance of the clean (edges) |
|---|---|---|---|---|---|---|---|---|---|---|
| plain | 12 | 5 (41.7 %) | 5 (41.7 %) | 4 (33.3 %) | 4 (33.3 %) | 4 (33.3 %) | 0 | 1 | 1 | 0.679 |
| quadriflow | 12 | 7 (58.3 %) | 7 (58.3 %) | 1 (8.3 %) | 1 (8.3 %) | 1 (8.3 %) | 5 | 3 | 6 | 0.439 |
| quadwild | 12 | 7 (58.3 %) | 3 (25.0 %) | 1 (8.3 %) | 0 (0.0 %) | 0 (0.0 %) | 6 | 1 | 6 | 0.166 |

- plain, closed but not clean: distance 1; folds put into its clean results on purpose: 47 of 47 found
- quadriflow, closed but not clean: crossed face 5, layered 4, distance 3; folds put into its clean results on purpose: 19 of 19 found
- quadwild, closed but not clean: crossed face 6, layered 5, against the input 2, distance 1; folds put into its clean results on purpose: 14 of 14 found

## plain

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| all | 12 | 5 (41.7 %) | 0.903 | 0.797 | 0.225 | 25.9 | 1.67 | 5.21 |

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| 10-40k | 2 | 0 (0.0 %) | - | - | - | - | - | 6.83 |
| 2-10k | 6 | 1 (16.7 %) | 1.64 | 0.806 | 0.225 | 28.8 | 1.7 | 5.21 |
| <2k | 4 | 4 (100.0 %) | 0.899 | 0.787 | 0.226 | 25.3 | 1.65 | 3.72 |

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| genus 0 | 3 | 1 (33.3 %) | 1.21 | 0.797 | 0.229 | 25.9 | 1.67 | 3.81 |
| genus 1 | 3 | 3 (100.0 %) | 0.903 | 0.777 | 0.225 | 28.4 | 1.7 | 3.63 |
| genus 2-3 | 2 | 0 (0.0 %) | - | - | - | - | - | 5.54 |
| genus 4+ | 4 | 1 (25.0 %) | 0.846 | 0.835 | 0.182 | 22.7 | 1.58 | 6.52 |

## quadriflow

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| all | 12 | 7 (58.3 %) | 0.966 | 1 | 0.115 | 34.4 | 2.08 | 0.411 |

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| 10-40k | 2 | 1 (50.0 %) | 0.919 | 1 | 0.216 | 52.2 | 3.04 | 1.21 |
| 2-10k | 6 | 2 (33.3 %) | 1.05 | 1 | 0.101 | 37.5 | 2.28 | 0.487 |
| <2k | 4 | 4 (100.0 %) | 0.907 | 1 | 0.108 | 33.8 | 2.02 | 0.375 |

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| genus 0 | 3 | 2 (66.7 %) | 0.922 | 1 | 0.173 | 27.2 | 1.71 | 0.367 |
| genus 1 | 3 | 3 (100.0 %) | 1.04 | 1 | 0.115 | 34.7 | 2.23 | 0.383 |
| genus 2-3 | 2 | 1 (50.0 %) | 0.919 | 1 | 0.216 | 52.2 | 3.04 | 0.436 |
| genus 4+ | 4 | 1 (25.0 %) | 0.966 | 1 | 0.102 | 33.2 | 2.08 | 1.12 |

## quadwild

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| all | 12 | 7 (58.3 %) | 3.03 | 1 | 0.106 | 70.3 | 5.41 | 21.8 |

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| 10-40k | 2 | 0 (0.0 %) | - | - | - | - | - | 35.4 |
| 2-10k | 6 | 5 (83.3 %) | 5.1 | 1 | 0.0743 | 70.3 | 5.39 | 35 |
| <2k | 4 | 2 (50.0 %) | 1.95 | 1 | 0.143 | 74 | 6.63 | 9.78 |

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| genus 0 | 3 | 3 (100.0 %) | 3.03 | 1 | 0.18 | 70.3 | 5.59 | 10.7 |
| genus 1 | 3 | 1 (33.3 %) | 5.1 | 1 | 0.061 | 70.5 | 5.41 | 9.06 |
| genus 2-3 | 2 | 0 (0.0 %) | - | - | - | - | - | 39.5 |
| genus 4+ | 4 | 3 (75.0 %) | 1.43 | 1 | 0.106 | 65.4 | 5.39 | 70.5 |

