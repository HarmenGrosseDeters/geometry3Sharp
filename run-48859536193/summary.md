# QuadRemesher against Instant Meshes and QuadriFlow

Success = closed, manifold, the input's Euler characteristic (the same judge for every tool).

## ours

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| all | 850 | 567 (66.7 %) | - | 0.862 | 0.147 | 22.2 | 1.54 | 4.71 |

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| 10-40k | 250 | 168 (67.2 %) | - | 0.857 | 0.146 | 22.4 | 1.54 | 4.34 |
| 2-10k | 250 | 153 (61.2 %) | - | 0.854 | 0.161 | 22.7 | 1.54 | 4.04 |
| 40-100k | 150 | 104 (69.3 %) | - | 0.861 | 0.153 | 21.9 | 1.54 | 5.21 |
| <2k | 120 | 85 (70.8 %) | - | 0.864 | 0.143 | 22.6 | 1.54 | 3.12 |
| >100k | 80 | 57 (71.2 %) | - | 0.89 | 0.123 | 19.2 | 1.49 | 14.4 |

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| genus 0 | 365 | 304 (83.3 %) | - | 0.862 | 0.144 | 21.6 | 1.53 | 3.69 |
| genus 1 | 177 | 140 (79.1 %) | - | 0.87 | 0.141 | 21.9 | 1.52 | 4.03 |
| genus 2-3 | 97 | 69 (71.1 %) | - | 0.865 | 0.144 | 22.7 | 1.54 | 5.12 |
| genus 4+ | 211 | 54 (25.6 %) | - | 0.825 | 0.21 | 25.4 | 1.61 | 8.47 |

