# QuadRemesher against crease, plain, quadwild

Success = closed, manifold, the input's Euler characteristic (external tools: quadeval; ours: QuadRemesher's own status, which checks the same).

Clean = closed manifold of the input's topology, no folded or degenerate face, not inside out, certified two-sided distance at most one target edge (tools/QuadJudge). At density = within a factor 2 of area / edge^2 faces.

| tool | models | closed | closed, at density | clean | clean, at density | clean, at density, no self-intersection | folded | too far | folded or too far | median distance of the clean (edges) |
|---|---|---|---|---|---|---|---|---|---|---|
| crease | 12 | 5 (41.7 %) | 5 (41.7 %) | 5 (41.7 %) | 5 (41.7 %) | 5 (41.7 %) | 0 | 0 | 0 | 0.52 |
| plain | 12 | 6 (50.0 %) | 6 (50.0 %) | 6 (50.0 %) | 6 (50.0 %) | 6 (50.0 %) | 0 | 0 | 0 | 0.664 |
| quadwild | 12 | 8 (66.7 %) | 5 (41.7 %) | 3 (25.0 %) | 1 (8.3 %) | 1 (8.3 %) | 5 | 3 | 5 | 0.166 |

- crease, closed but not clean: none; folds put into its clean results on purpose: 86 of 87 found
- plain, closed but not clean: none; folds put into its clean results on purpose: 96 of 97 found
- quadwild, closed but not clean: layered 5, crossed face 4, distance 3, against the input 3; folds put into its clean results on purpose: 50 of 50 found

## crease

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| all | 12 | 5 (41.7 %) | 0.99 | 0.855 | 0.153 | 22.7 | 1.75 | 2.95 |

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| 10-40k | 1 | 0 (0.0 %) | - | - | - | - | - | 4.26 |
| 2-10k | 7 | 2 (28.6 %) | 1.03 | 0.805 | 0.217 | 25.1 | 1.68 | 4.22 |
| <2k | 4 | 3 (75.0 %) | 0.983 | 0.855 | 0.151 | 22.7 | 1.79 | 2.41 |

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| genus 0 | 6 | 4 (66.7 %) | 0.992 | 0.864 | 0.152 | 22.4 | 1.71 | 2.22 |
| genus 1 | 2 | 1 (50.0 %) | 0.896 | 0.828 | 0.182 | 23.1 | 1.83 | 2.1 |
| genus 2-3 | 2 | 0 (0.0 %) | - | - | - | - | - | 4.27 |
| genus 4+ | 2 | 0 (0.0 %) | - | - | - | - | - | 6.23 |

## plain

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| all | 12 | 6 (50.0 %) | 0.9 | 0.847 | 0.156 | 24.6 | 1.57 | 3.75 |

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| 10-40k | 1 | 0 (0.0 %) | - | - | - | - | - | 4.75 |
| 2-10k | 7 | 2 (28.6 %) | 0.952 | 0.847 | 0.156 | 23.8 | 1.59 | 4.34 |
| <2k | 4 | 4 (100.0 %) | 0.899 | 0.834 | 0.187 | 24.6 | 1.57 | 3.11 |

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| genus 0 | 6 | 4 (66.7 %) | 0.925 | 0.87 | 0.154 | 24.4 | 1.52 | 2.5 |
| genus 1 | 2 | 2 (100.0 %) | 0.899 | 0.777 | 0.227 | 26.5 | 1.71 | 2.44 |
| genus 2-3 | 2 | 0 (0.0 %) | - | - | - | - | - | 5.13 |
| genus 4+ | 2 | 0 (0.0 %) | - | - | - | - | - | 6.84 |

## quadwild

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| all | 12 | 8 (66.7 %) | 1.15 | 1 | 0.0833 | 39 | 4.22 | 11.2 |

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| 10-40k | 1 | 0 (0.0 %) | - | - | - | - | - | 28.3 |
| 2-10k | 7 | 6 (85.7 %) | 1.23 | 1 | 0.0833 | 36 | 4.22 | 29.4 |
| <2k | 4 | 2 (50.0 %) | 1.15 | 1 | 0.0747 | 54.2 | 6.46 | 4.54 |

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| genus 0 | 6 | 6 (100.0 %) | 1.04 | 1 | 0.0833 | 39 | 4.22 | 6.67 |
| genus 1 | 2 | 0 (0.0 %) | - | - | - | - | - | 7.73 |
| genus 2-3 | 2 | 0 (0.0 %) | - | - | - | - | - | 164 |
| genus 4+ | 2 | 2 (100.0 %) | 5.99 | 1 | 0.319 | 53.3 | 4.19 | 205 |

