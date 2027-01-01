# QuadRemesher against 

Success = closed, manifold, the input's Euler characteristic (external tools: quadeval; ours: QuadRemesher's own status, which checks the same).

Clean = closed manifold of the input's topology, no folded or degenerate face, not inside out, certified two-sided distance at most one target edge (tools/QuadJudge). At density = within a factor 2 of area / edge^2 faces.

| tool | models | closed | closed, at density | clean | clean, at density | clean, at density, no self-intersection | folded | too far | folded or too far | median distance of the clean (edges) |
|---|---|---|---|---|---|---|---|---|---|---|
| ours | 76 | 43 (56.6 %) | 43 (56.6 %) | 42 (55.3 %) | 42 (55.3 %) | 39 (51.3 %) | 0 | 1 | 1 | 0.62 |

- ours, closed but not clean: distance 1; folds put into its clean results on purpose: 597 of 619 found

## ours

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| all | 76 | 43 (56.6 %) | 0.941 | 0.858 | 0.16 | 23.6 | 1.58 | 0 |

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| 10-40k | 14 | 9 (64.3 %) | 1.25 | 0.822 | 0.167 | 24 | 1.54 | 0 |
| 2-10k | 34 | 15 (44.1 %) | 0.933 | 0.829 | 0.168 | 25 | 1.62 | 0 |
| <2k | 25 | 18 (72.0 %) | 0.936 | 0.878 | 0.142 | 22.9 | 1.58 | 0 |
| >100k | 3 | 1 (33.3 %) | 0.888 | 0.858 | 0.154 | 23.6 | 1.58 | 0 |

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| genus 0 | 27 | 19 (70.4 %) | 0.929 | 0.825 | 0.168 | 24.5 | 1.59 | 0 |
| genus 1 | 19 | 14 (73.7 %) | 0.955 | 0.876 | 0.122 | 22.6 | 1.52 | 0 |
| genus 2-3 | 12 | 5 (41.7 %) | 0.931 | 0.892 | 0.138 | 22.8 | 1.58 | 0 |
| genus 4+ | 18 | 5 (27.8 %) | 0.94 | 0.868 | 0.246 | 24.1 | 1.59 | 0 |

