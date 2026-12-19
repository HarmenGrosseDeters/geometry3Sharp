# QuadRemesher against 

Success = closed, manifold, the input's Euler characteristic (the same judge for every tool).

## ours

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| all | 850 | 453 (53.3 %) | - | 0.862 | 0.145 | 22 | 1.54 | 3.54 |

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| 10-40k | 250 | 137 (54.8 %) | - | 0.859 | 0.145 | 22.2 | 1.55 | 3.48 |
| 2-10k | 250 | 119 (47.6 %) | - | 0.854 | 0.161 | 22.3 | 1.54 | 3.09 |
| 40-100k | 150 | 85 (56.7 %) | - | 0.856 | 0.156 | 22.3 | 1.55 | 4.78 |
| <2k | 120 | 66 (55.0 %) | - | 0.865 | 0.142 | 21.8 | 1.52 | 2.86 |
| >100k | 80 | 46 (57.5 %) | - | 0.89 | 0.116 | 18.9 | 1.48 | 9.15 |

| group | models | success | faces / target (median) | quad share (median) | irregular/vertex | corner p95 | aspect p95 | time s (median) |
|---|---|---|---|---|---|---|---|---|
| genus 0 | 365 | 274 (75.1 %) | - | 0.864 | 0.141 | 21.5 | 1.53 | 3.34 |
| genus 1 | 177 | 106 (59.9 %) | - | 0.868 | 0.145 | 22 | 1.54 | 3.41 |
| genus 2-3 | 97 | 43 (44.3 %) | - | 0.858 | 0.162 | 23.8 | 1.56 | 3.74 |
| genus 4+ | 211 | 30 (14.2 %) | - | 0.829 | 0.194 | 25.5 | 1.63 | 3.84 |

