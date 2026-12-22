# QuadRemesher against quadriflow, retries

Success = closed, manifold, the input's Euler characteristic (external tools: quadeval; ours: QuadRemesher's own status, which checks the same).

Clean = closed manifold of the input's topology, no folded or degenerate face, not inside out, certified two-sided distance at most one target edge (tools/QuadJudge). At density = within a factor 2 of area / edge^2 faces.

| tool | models | closed | closed, at density | clean | clean, at density | clean, at density, no self-intersection | folded | too far | folded or too far | median distance of the clean (edges) |
|---|---|---|---|---|---|---|---|---|---|---|
| ours | 5 | 3 (60.0 %) | 3 (60.0 %) | 2 (40.0 %) | 2 (40.0 %) | 2 (40.0 %) | 1 | 1 | 1 | 0.572 |
| quadriflow | 5 | 5 (100.0 %) | 5 (100.0 %) | 2 (40.0 %) | 2 (40.0 %) | 2 (40.0 %) | 3 | 2 | 3 | 0.628 |
| retries | 5 | 5 (100.0 %) | 3 (60.0 %) | 2 (40.0 %) | 2 (40.0 %) | 2 (40.0 %) | 3 | 2 | 3 | 0.572 |

- ours, closed but not clean: against the input 1, layered 1, distance 1; folds put into its clean results on purpose: 40 of 40 found
- quadriflow, closed but not clean: layered 2, crossed face 2, distance 2; folds put into its clean results on purpose: 40 of 40 found
- retries, closed but not clean: layered 3, distance 2, against the input 1; folds put into its clean results on purpose: 40 of 40 found

## ours

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| all | 5 | 3 (60.0 %) | 0.934 | 0.904 | 0.108 | 17.6 | 1.51 | 2.78 |

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| 2-10k | 1 | 0 (0.0 %) | - | - | - | - | - | 2.07 |
| <2k | 3 | 3 (100.0 %) | 0.934 | 0.904 | 0.108 | 17.6 | 1.51 | 2.78 |
| >100k | 1 | 0 (0.0 %) | - | - | - | - | - | 14.8 |

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| genus 0 | 1 | 0 (0.0 %) | - | - | - | - | - | 14.8 |
| genus 1 | 3 | 2 (66.7 %) | 0.961 | 0.812 | 0.179 | 20.3 | 1.58 | 2.07 |
| genus 2-3 | 1 | 1 (100.0 %) | 0.848 | 0.904 | 0.108 | 17.6 | 1.44 | 3.95 |

## quadriflow

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| all | 5 | 5 (100.0 %) | 0.943 | 1 | 0.0434 | 25.9 | 1.73 | 2.2 |

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| 2-10k | 1 | 1 (100.0 %) | 0.943 | 1 | 0.127 | 62.6 | 3.27 | 0.291 |
| <2k | 3 | 3 (100.0 %) | 1.02 | 1 | 0.0389 | 23.6 | 1.55 | 2.2 |
| >100k | 1 | 1 (100.0 %) | 0.848 | 1 | 0.0434 | 66.1 | 3.41 | 9.11 |

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| genus 0 | 1 | 1 (100.0 %) | 0.848 | 1 | 0.0434 | 66.1 | 3.41 | 9.11 |
| genus 1 | 3 | 3 (100.0 %) | 1.02 | 1 | 0.0758 | 23.6 | 1.73 | 0.522 |
| genus 2-3 | 1 | 1 (100.0 %) | 0.943 | 1 | 0.0389 | 25.9 | 1.55 | 3.41 |

## retries

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| all | 5 | 5 (100.0 %) | 0.989 | 0.928 | 0.0694 | 15.6 | 1.44 | 3.95 |

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| 2-10k | 1 | 1 (100.0 %) | 31 | 0.946 | 0.0559 | 11.5 | 1.39 | 36.1 |
| <2k | 3 | 3 (100.0 %) | 0.934 | 0.904 | 0.108 | 17.6 | 1.51 | 2.78 |
| >100k | 1 | 1 (100.0 %) | 7.62 | 0.953 | 0.0451 | 11.7 | 1.35 | 65.6 |

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| genus 0 | 1 | 1 (100.0 %) | 7.62 | 0.953 | 0.0451 | 11.7 | 1.35 | 65.6 |
| genus 1 | 3 | 3 (100.0 %) | 0.989 | 0.928 | 0.0694 | 15.6 | 1.51 | 2.78 |
| genus 2-3 | 1 | 1 (100.0 %) | 0.848 | 0.904 | 0.108 | 17.6 | 1.44 | 3.95 |

