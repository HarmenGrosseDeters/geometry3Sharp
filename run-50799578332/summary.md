# alpha-defaults-800: summary

Meshes with a row in all 5 configurations (A, B, C, D, E): **395 of 395**. Times are the benchmark's own (ms) unless marked wall (wall clock per process, from `wall.tsv`).

## Guarantees, timeouts and crashes

| config | rows | results | timeouts | crashes | closed | manifold | no self-intersection (exact) | valid | wrap not Success |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| A (defaults) | 395 | 395 | 0 | 0 | 395 | 395 | 395 | 395 | 0 |
| B (features) | 395 | 395 | 0 | 0 | 395 | 395 | 395 | 395 | 0 |
| C (budget 300k) | 395 | 395 | 0 | 0 | 395 | 395 | 395 | 395 | 0 |
| D (budget 300k, coarsening <= 1.5) | 395 | 395 | 0 | 0 | 395 | 395 | 395 | 395 | 0 |
| E (budget 300k, coarsening <= 1.2) | 395 | 395 | 0 | 0 | 395 | 395 | 395 | 395 | 0 |

A timeout is a row with `timeout_or_crash` and wall time at or above 400 s, a crash any other such row.

## B (features) against A

Meshes with a result in both: 395.

Guarantees lost against A (A had it, B (features) does not): closed 0, manifold 0, no_self_int 0, valid 0.

| metric | n | median ratio | worst ratio | range (min-max) | worse | better | identical |
|---|---:|---:|---:|---|---:|---:|---:|
| triangles | 395 | 1.0000 | - | 0.1328-1.0000 | - | - | 328 |
| hausdorff_hi | 395 | 1.0000 | 47.0686 | 1.0000-47.0686 | 67 | 0 | 328 |
| p01 | 395 | 1.0000 | 0.9362 | 0.9362-1.1808 | 6 | 61 | 328 |
| min_angle | 395 | 1.0000 | 0.4446 | 0.4446-2.7045 | 38 | 29 | 328 |

Worse / better: Hausdorff bound (upper, relative to the diagonal) lower is better; p01 and min angle higher is better; triangles have no direction (their row counts only identical). Ratios are candidate / A (worst = largest Hausdorff ratio, smallest angle ratio).

Sharp-feature pass changed something (features not 0/0/0/0/0): 0 meshes.

## C (budget 300k) against A

Meshes with a result in both: 395.

Guarantees lost against A (A had it, C (budget 300k) does not): closed 0, manifold 0, no_self_int 0, valid 0.

| metric | n | median ratio | worst ratio | range (min-max) | worse | better | identical |
|---|---:|---:|---:|---|---:|---:|---:|
| triangles | 395 | 1.0000 | - | 0.1793-1.0372 | - | - | 265 |
| hausdorff_hi | 395 | 1.0000 | 47.0283 | 0.8840-47.0283 | 104 | 26 | 265 |
| p01 | 395 | 1.0000 | 0.9619 | 0.9619-1.0952 | 46 | 84 | 265 |
| min_angle | 395 | 1.0000 | 0.2753 | 0.2753-1.9642 | 62 | 68 | 265 |

Worse / better: Hausdorff bound (upper, relative to the diagonal) lower is better; p01 and min angle higher is better; triangles have no direction (their row counts only identical). Ratios are candidate / A (worst = largest Hausdorff ratio, smallest angle ratio).

Budget active (coarsening > 1): 130 meshes, median factor 1.064, max 1.750.

## D (budget 300k, coarsening <= 1.5) against A

Meshes with a result in both: 395.

Guarantees lost against A (A had it, D (budget 300k, coarsening <= 1.5) does not): closed 0, manifold 0, no_self_int 0, valid 0.

| metric | n | median ratio | worst ratio | range (min-max) | worse | better | identical |
|---|---:|---:|---:|---|---:|---:|---:|
| triangles | 395 | 0.9806 | - | 0.4320-1.1749 | - | - | 11 |
| hausdorff_hi | 395 | 1.0051 | 5.2071 | 0.7839-5.2071 | 256 | 128 | 11 |
| p01 | 395 | 1.0013 | 0.9676 | 0.9676-1.0839 | 150 | 234 | 11 |
| min_angle | 395 | 1.0000 | 0.2635 | 0.2635-2.0084 | 199 | 183 | 13 |

Worse / better: Hausdorff bound (upper, relative to the diagonal) lower is better; p01 and min angle higher is better; triangles have no direction (their row counts only identical). Ratios are candidate / A (worst = largest Hausdorff ratio, smallest angle ratio).

Budget active (coarsening > 1): 0 meshes.

## E (budget 300k, coarsening <= 1.2) against A

Meshes with a result in both: 395.

Guarantees lost against A (A had it, E (budget 300k, coarsening <= 1.2) does not): closed 0, manifold 0, no_self_int 0, valid 0.

| metric | n | median ratio | worst ratio | range (min-max) | worse | better | identical |
|---|---:|---:|---:|---|---:|---:|---:|
| triangles | 395 | 0.9738 | - | 0.4095-1.1460 | - | - | 0 |
| hausdorff_hi | 395 | 0.9006 | 4.2527 | 0.5892-4.2527 | 32 | 363 | 0 |
| p01 | 395 | 0.9976 | 0.9593 | 0.9593-1.0740 | 249 | 146 | 0 |
| min_angle | 395 | 0.9996 | 0.2371 | 0.2371-2.5471 | 207 | 188 | 0 |

Worse / better: Hausdorff bound (upper, relative to the diagonal) lower is better; p01 and min angle higher is better; triangles have no direction (their row counts only identical). Ratios are candidate / A (worst = largest Hausdorff ratio, smallest angle ratio).

Budget active (coarsening > 1): 0 meshes.

## Raw wrap: the derived bounds of the class doc

Meshes with the raw-wrap metrics in every configuration: 395. Below bound = triangles with a min angle below asin(min(offset, alpha - offset) / 2 alpha); separation = the smallest distance between two vertices of the triangulation; vertex distances to the input (AABB tree), all relative to the offset. Measured on MeshAlphaWrap's result, before the sharp-feature pass of B.

| config | meshes with a triangle below the bound | triangles below | min angle (min) | max angle (max) | vertex dist max (max) | vertex dist min (min) | separation (min) | raw closed + no bowties | manifold flips (sum) | raw triangles (sum) | wrap_ms (sum) | pipe_ms (sum) |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| A (defaults) | 7 | 25 | 0.514 | 178.48 | 11.021 | 1.0000 | 1.0006 | 395 | 1799 | 83883274 | 1375499 | 2294871 |
| B (features) | 7 | 19 | 1.863 | 170.91 | 1.000 | 1.0000 | 1.0006 | 395 | 1159 | 70205968 | 1611492 | 2412504 |
| C (budget 300k) | 6 | 17 | 1.492 | 170.69 | 1.000 | 1.0000 | 1.0006 | 395 | 1206 | 75655054 | 1695845 | 2548810 |
| D (budget 300k, coarsening <= 1.5) | 16 | 33 | 1.443 | 166.55 | 11.412 | 1.0000 | 1.0026 | 395 | 2168 | 74940672 | 1247672 | 2103288 |
| E (budget 300k, coarsening <= 1.2) | 8 | 26 | 0.798 | 170.54 | 11.181 | 1.0000 | 1.0009 | 395 | 1806 | 74809162 | 1338989 | 2290738 |

### B (features) against A, per mesh (6 meshes differ in the count below the bound or in clean; fewer below: 3)

All meshes: `raw_bounds_per_mesh.tsv` next to this summary.

| mesh | below A / B | min angle A / B | vertex dist max A / B | separation A / B | clean A / B | raw tris A / B | wrap_ms A / B |
|---|---|---|---|---|---|---|---|
| 111959.stl | 6 / 0 | 2.571 / 3.861 | 11.021 / 1.000 | 1.004 / 1.067 | True / True | 413188 / 70754 | 11488 / 7892 |
| 139429.stl | 0 / 1 | 3.957 / 2.802 | 1.000 / 1.000 | 1.072 / 1.051 | True / True | 320106 / 207578 | 6100 / 5152 |
| 175914.stl | 5 / 0 | 1.492 / 4.925 | 1.000 / 1.000 | 1.048 / 1.419 | True / True | 321910 / 122200 | 5470 / 8322 |
| 49742.stl | 0 / 7 | 4.433 / 2.015 | 1.000 / 1.000 | 1.133 / 1.014 | True / True | 299654 / 215222 | 6397 / 6724 |
| 68339.stl | 0 / 1 | 5.199 / 2.066 | 1.000 / 1.000 | 1.468 / 1.238 | True / True | 320878 / 109878 | 5892 / 9607 |
| 860049.stl | 4 / 0 | 0.514 / 3.086 | 1.000 / 1.000 | 1.022 / 1.034 | True / True | 841730 / 173050 | 28702 / 13857 |

### C (budget 300k) against A, per mesh (4 meshes differ in the count below the bound or in clean; fewer below: 3)

All meshes: `raw_bounds_per_mesh.tsv` next to this summary.

| mesh | below A / C | min angle A / C | vertex dist max A / C | separation A / C | clean A / C | raw tris A / C | wrap_ms A / C |
|---|---|---|---|---|---|---|---|
| 111959.stl | 6 / 0 | 2.571 / 4.085 | 11.021 / 1.000 | 1.004 / 1.082 | True / True | 413188 / 93678 | 11488 / 13343 |
| 51909.stl | 0 / 2 | 11.704 / 2.074 | 1.000 / 1.000 | 1.461 / 1.016 | True / True | 448494 / 197270 | 6022 / 8825 |
| 70563.stl | 1 / 0 | 2.452 / 3.224 | 1.000 / 1.000 | 1.017 / 1.116 | True / True | 156790 / 143642 | 3133 / 2729 |
| 860049.stl | 4 / 1 | 0.514 / 2.840 | 1.000 / 1.000 | 1.022 / 1.097 | True / True | 841730 / 232846 | 28702 / 21989 |

### D (budget 300k, coarsening <= 1.5) against A, per mesh (18 meshes differ in the count below the bound or in clean; fewer below: 5)

All meshes: `raw_bounds_per_mesh.tsv` next to this summary.

| mesh | below A / D | min angle A / D | vertex dist max A / D | separation A / D | clean A / D | raw tris A / D | wrap_ms A / D |
|---|---|---|---|---|---|---|---|
| 104559.stl | 0 / 1 | 5.028 / 2.287 | 1.000 / 1.000 | 1.325 / 1.056 | True / True | 164910 / 165006 | 5786 / 5627 |
| 109576.stl | 0 / 1 | 4.024 / 1.933 | 1.000 / 1.000 | 1.276 / 1.211 | True / True | 192682 / 192930 | 5802 / 4852 |
| 111959.stl | 6 / 2 | 2.571 / 2.163 | 11.021 / 11.412 | 1.004 / 1.011 | True / True | 413188 / 407940 | 11488 / 9948 |
| 139429.stl | 0 / 1 | 3.957 / 2.830 | 1.000 / 1.000 | 1.072 / 1.034 | True / True | 320106 / 319262 | 6100 / 5183 |
| 175914.stl | 5 / 4 | 1.492 / 2.260 | 1.000 / 1.000 | 1.048 / 1.009 | True / True | 321910 / 321546 | 5470 / 5456 |
| 267661.stl | 0 / 1 | 4.065 / 2.308 | 1.000 / 1.000 | 1.268 / 1.135 | True / True | 151776 / 151816 | 2962 / 3006 |
| 270322.stl | 4 / 0 | 2.418 / 5.396 | 1.000 / 1.000 | 1.005 / 1.486 | True / True | 252100 / 249300 | 4340 / 4016 |
| 37788.stl | 0 / 4 | 3.187 / 2.692 | 1.000 / 1.000 | 1.087 / 1.010 | True / True | 143438 / 142486 | 2208 / 2220 |
| 39368.stl | 0 / 1 | 3.790 / 1.833 | 1.000 / 1.000 | 1.040 / 1.010 | True / True | 340276 / 339682 | 10392 / 10706 |
| 424211.stl | 1 / 2 | 2.787 / 2.730 | 1.000 / 1.000 | 1.077 / 1.013 | True / True | 191284 / 188582 | 4157 / 4196 |
| 49742.stl | 0 / 6 | 4.433 / 1.451 | 1.000 / 1.000 | 1.133 / 1.005 | True / True | 299654 / 219254 | 6397 / 5693 |
| 500115.stl | 0 / 1 | 4.303 / 2.795 | 1.000 / 1.000 | 1.382 / 1.055 | True / True | 580772 / 478648 | 11101 / 11015 |
| 511803.stl | 0 / 1 | 3.178 / 1.915 | 1.000 / 1.000 | 1.137 / 1.085 | True / True | 150098 / 131176 | 3191 / 2715 |
| 51705.stl | 4 / 1 | 1.863 / 2.562 | 1.000 / 1.000 | 1.086 / 1.057 | True / True | 228864 / 211238 | 4036 / 3582 |
| 51909.stl | 0 / 1 | 11.704 / 2.671 | 1.000 / 1.000 | 1.461 / 1.056 | True / True | 448494 / 434066 | 6022 / 5972 |
| 70563.stl | 1 / 0 | 2.452 / 4.692 | 1.000 / 1.000 | 1.017 / 1.414 | True / True | 156790 / 133002 | 3133 / 2573 |
| 78968.stl | 0 / 1 | 4.688 / 2.813 | 1.000 / 1.000 | 1.396 / 1.091 | True / True | 487090 / 484078 | 12667 / 13951 |
| 860049.stl | 4 / 5 | 0.514 / 1.443 | 1.000 / 1.000 | 1.022 / 1.027 | True / True | 841730 / 836694 | 28702 / 28362 |

### E (budget 300k, coarsening <= 1.2) against A, per mesh (10 meshes differ in the count below the bound or in clean; fewer below: 4)

All meshes: `raw_bounds_per_mesh.tsv` next to this summary.

| mesh | below A / E | min angle A / E | vertex dist max A / E | separation A / E | clean A / E | raw tris A / E | wrap_ms A / E |
|---|---|---|---|---|---|---|---|
| 111959.stl | 6 / 2 | 2.571 / 2.793 | 11.021 / 11.181 | 1.004 / 1.001 | True / True | 413188 / 407518 | 11488 / 14507 |
| 213888.stl | 0 / 1 | 3.470 / 2.565 | 1.000 / 1.000 | 1.028 / 1.046 | True / True | 234654 / 234232 | 5422 / 5973 |
| 270322.stl | 4 / 0 | 2.418 / 5.779 | 1.000 / 1.000 | 1.005 / 1.419 | True / True | 252100 / 252768 | 4340 / 4005 |
| 39368.stl | 0 / 1 | 3.790 / 1.856 | 1.000 / 1.000 | 1.040 / 1.004 | True / True | 340276 / 339960 | 10392 / 10546 |
| 424211.stl | 1 / 5 | 2.787 / 2.224 | 1.000 / 1.000 | 1.077 / 1.040 | True / True | 191284 / 189138 | 4157 / 5153 |
| 49742.stl | 0 / 4 | 4.433 / 0.798 | 1.000 / 1.000 | 1.133 / 1.037 | True / True | 299654 / 219082 | 6397 / 6059 |
| 51705.stl | 4 / 0 | 1.863 / 3.299 | 1.000 / 1.000 | 1.086 / 1.073 | True / True | 228864 / 211980 | 4036 / 3606 |
| 70563.stl | 1 / 0 | 2.452 / 3.986 | 1.000 / 1.000 | 1.017 / 1.253 | True / True | 156790 / 133626 | 3133 / 2683 |
| 860049.stl | 4 / 7 | 0.514 / 1.614 | 1.000 / 1.000 | 1.022 / 1.014 | True / True | 841730 / 837300 | 28702 / 30153 |
| 95763.stl | 0 / 1 | 3.809 / 2.775 | 1.000 / 1.000 | 1.044 / 1.008 | True / True | 203540 / 188130 | 4136 / 3673 |

## Time

| config | pipe_ms sum | pipe_ms median | repair_ms sum | repair_ms median | wrap_ms sum | wall sum (s) | wall median (s) |
|---|---:|---:|---:|---:|---:|---:|---:|
| A (defaults) | 2294871 | 4821 | 3152167 | 6946 | 1375499 | 6504 | 13.93 |
| B (features) | 2412504 | 5791 | 3229844 | 7854 | 1611492 | 6454 | 14.71 |
| C (budget 300k) | 2548810 | 5895 | 3380027 | 7892 | 1695845 | 6665 | 14.92 |
| D (budget 300k, coarsening <= 1.5) | 2103288 | 4429 | 2874660 | 6349 | 1247672 | 6143 | 13.40 |
| E (budget 300k, coarsening <= 1.2) | 2290738 | 4683 | 3105569 | 6652 | 1338989 | 6061 | 12.88 |

B (features) pipe_ms sum / A: 1.051.

C (budget 300k) pipe_ms sum / A: 1.111.

D (budget 300k, coarsening <= 1.5) pipe_ms sum / A: 0.917.

E (budget 300k, coarsening <= 1.2) pipe_ms sum / A: 0.998.

## Meshes above 20 s

Listed when the benchmark's own repair time (`repair_ms`) or pipeline time (`pipe_ms`) is above 20 s, or the wall clock of the process is (wall includes start-up and the warm-up).

- A (defaults): 89: 103821.stl, 104559.stl, 106327.stl, 1085685.stl, 109458.stl, 109576.stl, 111959.stl, 112825.stl, 114437.stl, 1146188.stl, 119238.stl, 1288650.stl, 130049.stl, 135071.stl, 135220.stl, 1368068.stl, 1368069.stl, 139429.stl, 1396906.stl, 1432740.stl, 1458699.stl, 1473393.stl, 1505033.stl, 1514905.stl, 1601406.stl, 170179.stl, 175914.stl, 213388.stl, 213888.stl, 214482.stl, 222687.stl, 222695.stl, 224108.stl, 233335.stl, 239183.stl, 255241.stl, 282141.stl, 331803.stl, 356074.stl, 37275.stl, 38111.stl, 39108.stl, 39247.stl, 39368.stl, 39498.stl, 40085.stl, 40118.stl, 401467.stl, 42179.stl, 43390.stl, 439140.stl, 441719.stl, 44314.stl, 466329.stl, 472008.stl, 472117.stl, 47732.stl, 48123.stl, 49742.stl, 49901.stl, 49998.stl, 500097.stl, 500099.stl, 500115.stl, 50309.stl, 511803.stl, 51350.stl, 51909.stl, 520646.stl, 535629.stl, 58111.stl, 591242.stl, 60568.stl, 66112.stl, 677340.stl, 677342.stl, 679615.stl, 68339.stl, 69261.stl, 76198.stl, 779998.stl, 78968.stl, 82326.stl, 84042.stl, 860049.stl, 91280.stl, 91684.stl, 91734.stl, 97859.stl
- B (features): 85: 103821.stl, 104559.stl, 106327.stl, 1085685.stl, 109458.stl, 109576.stl, 111959.stl, 112825.stl, 114437.stl, 1146188.stl, 119238.stl, 1288650.stl, 130049.stl, 1312964.stl, 135071.stl, 135220.stl, 1368068.stl, 1368069.stl, 1396906.stl, 1432740.stl, 1454017.stl, 1458699.stl, 1473393.stl, 1505033.stl, 1514905.stl, 1582379.stl, 1601406.stl, 170179.stl, 213388.stl, 213888.stl, 214482.stl, 222695.stl, 225945.stl, 233335.stl, 239183.stl, 248188.stl, 255241.stl, 282141.stl, 331803.stl, 356074.stl, 37111.stl, 37275.stl, 38111.stl, 39108.stl, 39247.stl, 39368.stl, 39498.stl, 40085.stl, 401467.stl, 42179.stl, 43390.stl, 439140.stl, 441719.stl, 44314.stl, 466329.stl, 472008.stl, 472117.stl, 47732.stl, 47878.stl, 48123.stl, 49742.stl, 49998.stl, 500097.stl, 511803.stl, 51350.stl, 520646.stl, 535629.stl, 58111.stl, 591242.stl, 60568.stl, 66112.stl, 677340.stl, 68339.stl, 69261.stl, 697209.stl, 76198.stl, 779998.stl, 780000.stl, 78968.stl, 82326.stl, 84042.stl, 860049.stl, 91280.stl, 91734.stl, 97859.stl
- C (budget 300k): 101: 103821.stl, 1043436.stl, 104559.stl, 105171.stl, 106327.stl, 1085685.stl, 109458.stl, 109576.stl, 111959.stl, 112825.stl, 114437.stl, 1146188.stl, 119238.stl, 124185.stl, 1288650.stl, 130049.stl, 135071.stl, 135220.stl, 1368068.stl, 1368069.stl, 139429.stl, 1396906.stl, 1432740.stl, 1454017.stl, 1458699.stl, 1473393.stl, 1505033.stl, 1514905.stl, 1582379.stl, 1601406.stl, 170179.stl, 175914.stl, 213388.stl, 213888.stl, 214482.stl, 222695.stl, 225945.stl, 233335.stl, 239183.stl, 248188.stl, 255241.stl, 282141.stl, 331803.stl, 356074.stl, 37111.stl, 37275.stl, 39108.stl, 39247.stl, 39368.stl, 39498.stl, 40085.stl, 40118.stl, 401467.stl, 42179.stl, 42330.stl, 424211.stl, 43390.stl, 439140.stl, 441719.stl, 44314.stl, 464847.stl, 466329.stl, 472008.stl, 472117.stl, 47732.stl, 48123.stl, 49742.stl, 49998.stl, 500097.stl, 500099.stl, 500115.stl, 50309.stl, 511803.stl, 51350.stl, 520646.stl, 535629.stl, 58111.stl, 591242.stl, 60568.stl, 61198.stl, 636794.stl, 66112.stl, 677340.stl, 677342.stl, 68339.stl, 69261.stl, 697209.stl, 72658.stl, 75359.stl, 76198.stl, 779998.stl, 780000.stl, 78968.stl, 82326.stl, 84042.stl, 860049.stl, 91280.stl, 91684.stl, 91734.stl, 95763.stl, 97859.stl
- D (budget 300k, coarsening <= 1.5): 77: 104559.stl, 106327.stl, 1085685.stl, 109576.stl, 111959.stl, 112825.stl, 114437.stl, 1146188.stl, 119238.stl, 1288650.stl, 130049.stl, 135071.stl, 135220.stl, 1368068.stl, 1368069.stl, 139429.stl, 1396906.stl, 1432740.stl, 1458699.stl, 1505033.stl, 1514905.stl, 1601406.stl, 170179.stl, 175914.stl, 213388.stl, 214482.stl, 222687.stl, 222695.stl, 224108.stl, 233335.stl, 239183.stl, 255241.stl, 331803.stl, 37275.stl, 39108.stl, 39247.stl, 39368.stl, 39498.stl, 40085.stl, 40118.stl, 401467.stl, 42179.stl, 43390.stl, 439140.stl, 441719.stl, 44314.stl, 466329.stl, 472008.stl, 472117.stl, 48123.stl, 49742.stl, 49998.stl, 500097.stl, 500099.stl, 500115.stl, 511803.stl, 51909.stl, 520646.stl, 535629.stl, 58111.stl, 591242.stl, 60568.stl, 66112.stl, 677340.stl, 677342.stl, 68339.stl, 69261.stl, 76198.stl, 779998.stl, 78968.stl, 82326.stl, 84042.stl, 860049.stl, 91280.stl, 91684.stl, 91734.stl, 97859.stl
- E (budget 300k, coarsening <= 1.2): 74: 104559.stl, 106327.stl, 1085685.stl, 109576.stl, 111959.stl, 112825.stl, 114437.stl, 119238.stl, 130049.stl, 135071.stl, 135220.stl, 1368068.stl, 1368069.stl, 139429.stl, 1396906.stl, 1432740.stl, 1505033.stl, 1514905.stl, 1601406.stl, 170179.stl, 213388.stl, 214482.stl, 222687.stl, 222695.stl, 224108.stl, 233335.stl, 239183.stl, 255241.stl, 331803.stl, 356074.stl, 37275.stl, 39108.stl, 39247.stl, 39368.stl, 39498.stl, 40118.stl, 401467.stl, 42179.stl, 42330.stl, 43390.stl, 439140.stl, 441719.stl, 44314.stl, 466329.stl, 472008.stl, 472117.stl, 47732.stl, 48123.stl, 49742.stl, 49998.stl, 500097.stl, 500099.stl, 500115.stl, 51909.stl, 520646.stl, 535629.stl, 58111.stl, 591242.stl, 60568.stl, 66112.stl, 677340.stl, 677342.stl, 68339.stl, 69261.stl, 76198.stl, 779998.stl, 78968.stl, 82326.stl, 84042.stl, 860049.stl, 91280.stl, 91684.stl, 91734.stl, 97859.stl

