# QuadRemesher against plain, quadriflow, quadwild

Success = closed, manifold, the input's Euler characteristic (external tools: quadeval; ours: QuadRemesher's own status, which checks the same).

Clean = closed manifold of the input's topology, no folded or degenerate face, not inside out, certified two-sided distance at most one target edge (tools/QuadJudge). At density = within a factor 2 of area / edge^2 faces.

| tool | models | closed | closed, at density | clean | clean, at density | clean, at density, no self-intersection | folded | too far | folded or too far | median distance of the clean (edges) |
|---|---|---|---|---|---|---|---|---|---|---|
| plain | 150 | 99 (66.0 %) | 99 (66.0 %) | 93 (62.0 %) | 93 (62.0 %) | 86 (57.3 %) | 0 | 6 | 6 | 0.576 |
| quadriflow | 150 | 102 (68.0 %) | 101 (67.3 %) | 48 (32.0 %) | 48 (32.0 %) | 41 (27.3 %) | 33 | 45 | 54 | 0.725 |
| quadwild | 150 | 124 (82.7 %) | 59 (39.3 %) | 4 (2.7 %) | 2 (1.3 %) | 2 (1.3 %) | 112 | 64 | 118 | 0.921 |

- plain, closed but not clean: distance 6; folds put into its clean results on purpose: 1470 of 1509 found
- quadriflow, closed but not clean: distance 45, crossed face 24, layered 15, against the input 7; folds put into its clean results on purpose: 810 of 813 found
- quadwild, closed but not clean: layered 107, crossed face 99, against the input 80, distance 64, degenerate face 17, inside out 4, not judged 2; folds put into its clean results on purpose: 47 of 47 found

## plain

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| all | 150 | 99 (66.0 %) | 0.96 | 0.867 | 0.139 | 22.5 | 1.52 | 5.12 |

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| 10-40k | 22 | 13 (59.1 %) | 0.939 | 0.88 | 0.127 | 22.7 | 1.52 | 5.47 |
| 2-10k | 83 | 53 (63.9 %) | 0.987 | 0.877 | 0.135 | 21.5 | 1.52 | 5.08 |
| <2k | 38 | 27 (71.1 %) | 0.943 | 0.851 | 0.15 | 24.3 | 1.59 | 3.52 |
| >100k | 7 | 6 (85.7 %) | 0.951 | 0.864 | 0.141 | 21.9 | 1.52 | 13.2 |

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| genus 0 | 58 | 48 (82.8 %) | 0.976 | 0.881 | 0.126 | 21.8 | 1.51 | 3.9 |
| genus 1 | 30 | 26 (86.7 %) | 0.961 | 0.863 | 0.141 | 23 | 1.54 | 3.5 |
| genus 2-3 | 22 | 16 (72.7 %) | 0.959 | 0.871 | 0.141 | 22.7 | 1.52 | 4.61 |
| genus 4+ | 40 | 9 (22.5 %) | 0.941 | 0.845 | 0.194 | 25.7 | 1.6 | 6.26 |

## quadriflow

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| all | 150 | 102 (68.0 %) | 0.93 | 1 | 0.0501 | 26 | 1.83 | 0.821 |

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| 10-40k | 22 | 16 (72.7 %) | 0.936 | 1 | 0.0508 | 26.8 | 1.84 | 1.04 |
| 2-10k | 83 | 54 (65.1 %) | 0.932 | 1 | 0.0461 | 27.3 | 1.86 | 0.844 |
| <2k | 38 | 26 (68.4 %) | 0.93 | 1 | 0.0625 | 25.9 | 1.83 | 0.686 |
| >100k | 7 | 6 (85.7 %) | 0.925 | 1 | 0.0297 | 21.6 | 1.78 | 5.81 |

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| genus 0 | 58 | 51 (87.9 %) | 0.912 | 1 | 0.0571 | 27.7 | 1.86 | 0.695 |
| genus 1 | 30 | 28 (93.3 %) | 0.933 | 1 | 0.0345 | 23.6 | 1.81 | 0.789 |
| genus 2-3 | 22 | 15 (68.2 %) | 0.964 | 1 | 0.0496 | 24.9 | 1.84 | 1.09 |
| genus 4+ | 40 | 8 (20.0 %) | 1 | 1 | 0.114 | 34.8 | 2.2 | 1 |

## quadwild

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| all | 150 | 124 (82.7 %) | 1.06 | 1 | 0.11 | 64 | 6.68 | 11.5 |

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| 10-40k | 22 | 14 (63.6 %) | 1.11 | 1 | 0.105 | 65.3 | 6.98 | 16.1 |
| 2-10k | 83 | 73 (88.0 %) | 1.09 | 1 | 0.111 | 66.5 | 7.7 | 14 |
| <2k | 38 | 31 (81.6 %) | 1.02 | 1 | 0.121 | 59.2 | 5.46 | 8.04 |
| >100k | 7 | 6 (85.7 %) | 0.541 | 1 | 0.0656 | 55.5 | 5.64 | 47 |

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| genus 0 | 58 | 47 (81.0 %) | 0.935 | 1 | 0.0992 | 63.5 | 6.58 | 8.67 |
| genus 1 | 30 | 24 (80.0 %) | 0.817 | 1 | 0.107 | 65.4 | 7.83 | 7.87 |
| genus 2-3 | 22 | 19 (86.4 %) | 0.844 | 1 | 0.0808 | 61.3 | 5.86 | 8.07 |
| genus 4+ | 40 | 34 (85.0 %) | 1.92 | 1 | 0.124 | 69 | 6.83 | 29.3 |

