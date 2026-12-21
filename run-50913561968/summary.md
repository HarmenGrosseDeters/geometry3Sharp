# QuadRemesher against quadriflow-sat, quadriflow, retries

Success = closed, manifold, the input's Euler characteristic (the same judge for every tool).

Clean = closed manifold of the input's topology, no folded or degenerate face, certified two-sided distance at most one target edge (tools/QuadJudge). At density = within a factor 2 of area / edge^2 faces.

| tool | models | closed | closed, at density | clean | clean, at density | folded | too far | folded or too far | median distance of the clean (edges) |
|---|---|---|---|---|---|---|---|---|---|
| ours | 5 | 3 (60.0 %) | 3 (60.0 %) | 2 (40.0 %) | 2 (40.0 %) | 1 | 1 | 1 | 0.572 |
| quadriflow-sat | 5 | 5 (100.0 %) | 5 (100.0 %) | 3 (60.0 %) | 3 (60.0 %) | 2 | 2 | 2 | 0.671 |
| quadriflow | 5 | 5 (100.0 %) | 5 (100.0 %) | 3 (60.0 %) | 3 (60.0 %) | 2 | 2 | 2 | 0.671 |
| retries | 5 | 5 (100.0 %) | 3 (60.0 %) | 2 (40.0 %) | 2 (40.0 %) | 2 | 2 | 3 | 0.572 |

- ours, closed but not clean: against the input 1, distance 1; folds put into its clean results on purpose: 40 of 40 found
- quadriflow-sat, closed but not clean: crossed face 2, layered 2, distance 2; folds put into its clean results on purpose: 60 of 60 found
- quadriflow, closed but not clean: crossed face 2, layered 2, distance 2; folds put into its clean results on purpose: 60 of 60 found
- retries, closed but not clean: distance 2, against the input 1, layered 1; folds put into its clean results on purpose: 40 of 40 found

## ours

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| all | 5 | 3 (60.0 %) | 0.934 | 0.904 | 0.108 | 17.6 | 1.51 | 2.92 |

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| 2-10k | 1 | 0 (0.0 %) | - | - | - | - | - | 2.14 |
| <2k | 3 | 3 (100.0 %) | 0.934 | 0.904 | 0.108 | 17.6 | 1.51 | 2.92 |
| >100k | 1 | 0 (0.0 %) | - | - | - | - | - | 14.3 |

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| genus 0 | 1 | 0 (0.0 %) | - | - | - | - | - | 14.3 |
| genus 1 | 3 | 2 (66.7 %) | 0.961 | 0.812 | 0.179 | 20.3 | 1.58 | 2.14 |
| genus 2-3 | 1 | 1 (100.0 %) | 0.848 | 0.904 | 0.108 | 17.6 | 1.44 | 3.99 |

## quadriflow-sat

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| all | 5 | 5 (100.0 %) | 0.943 | 1 | 0.0437 | 25.9 | 1.73 | 2.28 |

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| 2-10k | 1 | 1 (100.0 %) | 0.943 | 1 | 0.127 | 62.6 | 3.27 | 0.48 |
| <2k | 3 | 3 (100.0 %) | 1.02 | 1 | 0.0389 | 23.6 | 1.55 | 2.28 |
| >100k | 1 | 1 (100.0 %) | 0.842 | 1 | 0.0437 | 67.1 | 3.57 | 289 |

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| genus 0 | 1 | 1 (100.0 %) | 0.842 | 1 | 0.0437 | 67.1 | 3.57 | 289 |
| genus 1 | 3 | 3 (100.0 %) | 1.02 | 1 | 0.0758 | 23.6 | 1.73 | 0.49 |
| genus 2-3 | 1 | 1 (100.0 %) | 0.943 | 1 | 0.0389 | 25.9 | 1.55 | 3.29 |

## quadriflow

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| all | 5 | 5 (100.0 %) | 0.943 | 1 | 0.0434 | 25.9 | 1.73 | 1.99 |

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| 2-10k | 1 | 1 (100.0 %) | 0.943 | 1 | 0.127 | 62.6 | 3.27 | 0.259 |
| <2k | 3 | 3 (100.0 %) | 1.02 | 1 | 0.0389 | 23.6 | 1.55 | 1.99 |
| >100k | 1 | 1 (100.0 %) | 0.848 | 1 | 0.0434 | 66.1 | 3.41 | 8.38 |

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| genus 0 | 1 | 1 (100.0 %) | 0.848 | 1 | 0.0434 | 66.1 | 3.41 | 8.38 |
| genus 1 | 3 | 3 (100.0 %) | 1.02 | 1 | 0.0758 | 23.6 | 1.73 | 0.506 |
| genus 2-3 | 1 | 1 (100.0 %) | 0.943 | 1 | 0.0389 | 25.9 | 1.55 | 3 |

## retries

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| all | 5 | 5 (100.0 %) | 0.989 | 0.928 | 0.0694 | 15.6 | 1.44 | 3.99 |

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| 2-10k | 1 | 1 (100.0 %) | 31 | 0.946 | 0.0559 | 11.5 | 1.39 | 35.1 |
| <2k | 3 | 3 (100.0 %) | 0.934 | 0.904 | 0.108 | 17.6 | 1.51 | 2.92 |
| >100k | 1 | 1 (100.0 %) | 7.62 | 0.953 | 0.0451 | 11.7 | 1.35 | 61.9 |

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| genus 0 | 1 | 1 (100.0 %) | 7.62 | 0.953 | 0.0451 | 11.7 | 1.35 | 61.9 |
| genus 1 | 3 | 3 (100.0 %) | 0.989 | 0.928 | 0.0694 | 15.6 | 1.51 | 2.92 |
| genus 2-3 | 1 | 1 (100.0 %) | 0.848 | 0.904 | 0.108 | 17.6 | 1.44 | 3.99 |

