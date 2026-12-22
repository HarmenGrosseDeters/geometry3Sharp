# QuadRemesher against retries

Success = closed, manifold, the input's Euler characteristic (external tools: quadeval; ours: QuadRemesher's own status, which checks the same).

Clean = closed manifold of the input's topology, no folded or degenerate face, not inside out, certified two-sided distance at most one target edge (tools/QuadJudge). At density = within a factor 2 of area / edge^2 faces.

| tool | models | closed | closed, at density | clean | clean, at density | clean, at density, no self-intersection | folded | too far | folded or too far | median distance of the clean (edges) |
|---|---|---|---|---|---|---|---|---|---|---|
| ours | 100 | 49 (49.0 %) | 49 (49.0 %) | 22 (22.0 %) | 22 (22.0 %) | 21 (21.0 %) | 5 | 25 | 27 | 0.608 |
| retries | 100 | 49 (49.0 %) | 49 (49.0 %) | 22 (22.0 %) | 22 (22.0 %) | 21 (21.0 %) | 5 | 25 | 27 | 0.707 |

- ours, closed but not clean: distance 25, layered 4, crossed face 1, against the input 1; folds put into its clean results on purpose: 336 of 340 found
- retries, closed but not clean: distance 25, layered 4, crossed face 1, against the input 1; folds put into its clean results on purpose: 346 of 350 found

## ours

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| all | 100 | 49 (49.0 %) | 0.917 | 0.845 | 0.154 | 22.8 | 1.54 | 2.97 |

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| 10-40k | 27 | 12 (44.4 %) | 0.926 | 0.837 | 0.154 | 22.8 | 1.57 | 2.84 |
| 2-10k | 29 | 12 (41.4 %) | 0.914 | 0.849 | 0.166 | 23 | 1.54 | 2.88 |
| 40-100k | 16 | 10 (62.5 %) | 0.942 | 0.875 | 0.138 | 22.4 | 1.52 | 3.67 |
| <2k | 16 | 6 (37.5 %) | 0.938 | 0.863 | 0.149 | 19.1 | 1.54 | 2.1 |
| >100k | 12 | 9 (75.0 %) | 0.87 | 0.869 | 0.151 | 22.9 | 1.53 | 5.51 |

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| genus 0 | 38 | 27 (71.1 %) | 0.913 | 0.845 | 0.152 | 22.8 | 1.54 | 3.15 |
| genus 1 | 19 | 10 (52.6 %) | 0.958 | 0.875 | 0.138 | 21.5 | 1.52 | 2.69 |
| genus 2-3 | 15 | 7 (46.7 %) | 0.937 | 0.872 | 0.138 | 20.4 | 1.49 | 2.74 |
| genus 4+ | 28 | 5 (17.9 %) | 0.917 | 0.763 | 0.281 | 26.7 | 1.68 | 2.86 |

## retries

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| all | 100 | 49 (49.0 %) | 0.918 | 0.869 | 0.141 | 23.4 | 1.58 | 6.55 |

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| 10-40k | 27 | 12 (44.4 %) | 0.966 | 0.843 | 0.153 | 23.9 | 1.58 | 5.74 |
| 2-10k | 29 | 12 (41.4 %) | 0.914 | 0.874 | 0.132 | 26 | 1.65 | 5.35 |
| 40-100k | 16 | 10 (62.5 %) | 0.949 | 0.875 | 0.138 | 23.4 | 1.57 | 10.1 |
| <2k | 16 | 6 (37.5 %) | 0.953 | 0.863 | 0.149 | 19.1 | 1.5 | 3.89 |
| >100k | 12 | 9 (75.0 %) | 0.87 | 0.875 | 0.14 | 22.9 | 1.58 | 16.8 |

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| genus 0 | 38 | 27 (71.1 %) | 0.898 | 0.858 | 0.151 | 23.4 | 1.57 | 7.67 |
| genus 1 | 19 | 10 (52.6 %) | 0.971 | 0.88 | 0.127 | 21.1 | 1.54 | 4.98 |
| genus 2-3 | 15 | 7 (46.7 %) | 0.982 | 0.904 | 0.108 | 24 | 1.57 | 5.74 |
| genus 4+ | 28 | 5 (17.9 %) | 0.917 | 0.763 | 0.281 | 28 | 1.7 | 6.37 |

