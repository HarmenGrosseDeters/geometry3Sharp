# QuadRemesher against Instant Meshes and QuadriFlow

Success = closed, manifold, the input's Euler characteristic (the same judge for every tool).

## ours

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| all | 163 | 56 (34.4 %) | - | 0.888 | 0.137 | 18.9 | 1.51 | 68.1 |

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| 10-40k | 46 | 14 (30.4 %) | - | 0.866 | 0.164 | 21.4 | 1.56 | 68.2 |
| 2-10k | 58 | 25 (43.1 %) | - | 0.898 | 0.124 | 17.7 | 1.5 | 46.1 |
| 40-100k | 25 | 2 (8.0 %) | - | 0.836 | 0.188 | 21.3 | 1.56 | 179 |
| <2k | 23 | 13 (56.5 %) | - | 0.9 | 0.12 | 16.4 | 1.52 | 46.8 |
| >100k | 11 | 2 (18.2 %) | - | 0.952 | 0.0536 | 10.6 | 1.36 | 307 |

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| genus 0 | 34 | 9 (26.5 %) | - | 0.903 | 0.113 | 17.9 | 1.47 | 71.2 |
| genus 1 | 16 | 7 (43.8 %) | - | 0.934 | 0.0832 | 11.7 | 1.41 | 68 |
| genus 2-3 | 19 | 8 (42.1 %) | - | 0.899 | 0.113 | 16.9 | 1.49 | 51 |
| genus 4+ | 94 | 32 (34.0 %) | - | 0.866 | 0.164 | 20.4 | 1.56 | 71.5 |

