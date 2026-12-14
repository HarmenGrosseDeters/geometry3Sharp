# QuadRemesher against Instant Meshes and QuadriFlow

Success = closed, manifold, the input's Euler characteristic (the same judge for every tool).

## ours

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| all | 287 | 267 (93.0 %) | - | 0.866 | 0.135 | 22.2 | 1.54 | 4.38 |

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| 10-40k | 222 | 207 (93.2 %) | - | 0.881 | 0.124 | 21.8 | 1.52 | 4.38 |
| 2-10k | 64 | 59 (92.2 %) | - | 0.812 | 0.188 | 23.3 | 1.56 | 4.43 |
| <2k | 1 | 1 (100.0 %) | - | 0.764 | 0.22 | 30.1 | 1.6 | 4.5 |

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| genus 0 | 113 | 110 (97.3 %) | - | 0.865 | 0.126 | 22.1 | 1.52 | 2.03 |
| genus 1 | 55 | 53 (96.4 %) | - | 0.871 | 0.131 | 23.2 | 1.57 | 3.6 |
| genus 2-3 | 37 | 36 (97.3 %) | - | 0.847 | 0.169 | 24.5 | 1.59 | 4.43 |
| genus 4+ | 82 | 68 (82.9 %) | - | 0.874 | 0.142 | 21.1 | 1.53 | 12.1 |

