# QuadRemesher against alts

Success = closed, manifold, the input's Euler characteristic (external tools: quadeval; ours: QuadRemesher's own status, which checks the same).

Clean = closed manifold of the input's topology, no folded or degenerate face, not inside out, certified two-sided distance at most one target edge (tools/QuadJudge). At density = within a factor 2 of area / edge^2 faces.

| tool | models | closed | closed, at density | clean | clean, at density | clean, at density, no self-intersection | folded | too far | folded or too far | median distance of the clean (edges) |
|---|---|---|---|---|---|---|---|---|---|---|
| alts | 202 | 202 (100.0 %) | 202 (100.0 %) | 1 (0.5 %) | 1 (0.5 %) | 1 (0.5 %) | 40 | 185 | 201 | 0.51 |

- alts, closed but not clean: distance 185, layered 26, crossed face 12, against the input 9; folds put into its clean results on purpose: 20 of 20 found

## alts

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| all | 202 | 202 (100.0 %) | 0.855 | 0.857 | 0.153 | 22.6 | 1.54 | 3.68 |

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| 10-40k | 56 | 56 (100.0 %) | 0.836 | 0.856 | 0.153 | 22.6 | 1.55 | 3.47 |
| 2-10k | 53 | 53 (100.0 %) | 0.863 | 0.857 | 0.162 | 23.4 | 1.54 | 3.38 |
| 40-100k | 41 | 41 (100.0 %) | 0.861 | 0.838 | 0.169 | 22.9 | 1.57 | 4.11 |
| <2k | 33 | 33 (100.0 %) | 0.878 | 0.88 | 0.135 | 21.2 | 1.51 | 2.81 |
| >100k | 19 | 19 (100.0 %) | 0.832 | 0.862 | 0.151 | 23.4 | 1.55 | 7.46 |

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| genus 0 | 125 | 125 (100.0 %) | 0.848 | 0.862 | 0.144 | 22.2 | 1.53 | 3.57 |
| genus 1 | 41 | 41 (100.0 %) | 0.857 | 0.856 | 0.156 | 23.4 | 1.56 | 3.48 |
| genus 2-3 | 21 | 21 (100.0 %) | 0.848 | 0.865 | 0.142 | 22 | 1.55 | 4.1 |
| genus 4+ | 15 | 15 (100.0 %) | 0.893 | 0.83 | 0.196 | 25.7 | 1.63 | 4.14 |

