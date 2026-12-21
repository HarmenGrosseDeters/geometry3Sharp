# alpha-defaults-800: summary

Meshes with a row in all 7 configurations (A, B, C, D, E, F, G): **297 of 297**. Times are the benchmark's own (ms) unless marked wall (wall clock per process, from `wall.tsv`).

## Guarantees, timeouts and crashes

| config | rows | results | timeouts | crashes | closed | manifold | no self-intersection (exact) | valid | wrap not Success |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| A (defaults) | 297 | 297 | 0 | 0 | 297 | 297 | 297 | 297 | 0 |
| B (features) | 297 | 297 | 0 | 0 | 297 | 297 | 297 | 297 | 0 |
| C (budget 300k) | 297 | 297 | 0 | 0 | 297 | 297 | 297 | 297 | 0 |
| D (budget 300k, coarsening <= 1.5) | 297 | 297 | 0 | 0 | 297 | 297 | 297 | 297 | 0 |
| E (budget 300k, coarsening <= 1.2) | 297 | 297 | 0 | 0 | 297 | 297 | 294 | 297 | 0 |
| F (PullPinchPoints) | 297 | 297 | 0 | 0 | 297 | 297 | 294 | 297 | 0 |
| G (SnapToInput) | 297 | 297 | 0 | 0 | 297 | 297 | 296 | 297 | 0 |

A timeout is a row with `timeout_or_crash` and wall time at or above 400 s, a crash any other such row.

## B (features) against A

Meshes with a result in both: 297.

Guarantees lost against A (A had it, B (features) does not): closed 0, manifold 0, no_self_int 0, valid 0.

| metric | n | median ratio | worst ratio | range (min-max) | worse | better | identical |
|---|---:|---:|---:|---|---:|---:|---:|
| triangles | 297 | 1.0000 | - | 0.1328-1.0000 | - | - | 230 |
| hausdorff_hi | 297 | 1.0000 | 47.0686 | 1.0000-47.0686 | 67 | 0 | 230 |
| p01 | 297 | 1.0000 | 0.9362 | 0.9362-1.1808 | 6 | 61 | 230 |
| min_angle | 297 | 1.0000 | 0.4446 | 0.4446-2.7045 | 38 | 29 | 230 |

Worse / better: Hausdorff bound (upper, relative to the diagonal) lower is better; p01 and min angle higher is better; triangles have no direction (their row counts only identical). Ratios are candidate / A (worst = largest Hausdorff ratio, smallest angle ratio).

Sharp-feature pass changed something (features not 0/0/0/0/0): 0 meshes.

## C (budget 300k) against A

Meshes with a result in both: 297.

Guarantees lost against A (A had it, C (budget 300k) does not): closed 0, manifold 0, no_self_int 0, valid 0.

| metric | n | median ratio | worst ratio | range (min-max) | worse | better | identical |
|---|---:|---:|---:|---|---:|---:|---:|
| triangles | 297 | 1.0000 | - | 0.1793-1.0000 | - | - | 231 |
| hausdorff_hi | 297 | 1.0000 | 47.0283 | 0.9597-47.0283 | 61 | 5 | 231 |
| p01 | 297 | 1.0000 | 0.9619 | 0.9619-1.0952 | 18 | 48 | 231 |
| min_angle | 297 | 1.0000 | 0.2753 | 0.2753-1.8850 | 32 | 34 | 231 |

Worse / better: Hausdorff bound (upper, relative to the diagonal) lower is better; p01 and min angle higher is better; triangles have no direction (their row counts only identical). Ratios are candidate / A (worst = largest Hausdorff ratio, smallest angle ratio).

Budget active (coarsening > 1): 66 meshes, median factor 1.095, max 1.750.

## D (budget 300k, coarsening <= 1.5) against A

Meshes with a result in both: 297.

Guarantees lost against A (A had it, D (budget 300k, coarsening <= 1.5) does not): closed 0, manifold 0, no_self_int 0, valid 0.

| metric | n | median ratio | worst ratio | range (min-max) | worse | better | identical |
|---|---:|---:|---:|---|---:|---:|---:|
| triangles | 297 | 1.0000 | - | 0.2373-1.0074 | - | - | 195 |
| hausdorff_hi | 297 | 1.0000 | 46.8788 | 0.8549-46.8788 | 83 | 19 | 195 |
| p01 | 297 | 1.0000 | 0.9842 | 0.9842-1.1028 | 33 | 69 | 195 |
| min_angle | 297 | 1.0000 | 0.1291 | 0.1291-1.5408 | 57 | 45 | 195 |

Worse / better: Hausdorff bound (upper, relative to the diagonal) lower is better; p01 and min angle higher is better; triangles have no direction (their row counts only identical). Ratios are candidate / A (worst = largest Hausdorff ratio, smallest angle ratio).

Budget active (coarsening > 1): 102 meshes, median factor 1.064, max 1.627.

## E (budget 300k, coarsening <= 1.2) against A

Meshes with a result in both: 297.

Guarantees lost against A (A had it, E (budget 300k, coarsening <= 1.2) does not): closed 0, manifold 0, no_self_int 3, valid 0.

| metric | n | median ratio | worst ratio | range (min-max) | worse | better | identical |
|---|---:|---:|---:|---|---:|---:|---:|
| triangles | 297 | 1.2746 | - | 0.1171-3.6035 | - | - | 0 |
| hausdorff_hi | 297 | 0.9124 | 47.0731 | 0.1771-47.0731 | 57 | 240 | 0 |
| p01 | 297 | 0.9955 | 0.7324 | 0.7324-1.1876 | 218 | 79 | 0 |
| min_angle | 297 | 0.9989 | 0.0597 | 0.0597-3.0717 | 166 | 130 | 1 |

Worse / better: Hausdorff bound (upper, relative to the diagonal) lower is better; p01 and min angle higher is better; triangles have no direction (their row counts only identical). Ratios are candidate / A (worst = largest Hausdorff ratio, smallest angle ratio).

Budget active (coarsening > 1): 0 meshes.

## F (PullPinchPoints) against A

Meshes with a result in both: 297.

Guarantees lost against A (A had it, F (PullPinchPoints) does not): closed 0, manifold 0, no_self_int 3, valid 0.

| metric | n | median ratio | worst ratio | range (min-max) | worse | better | identical |
|---|---:|---:|---:|---|---:|---:|---:|
| triangles | 297 | 1.2700 | - | 0.1185-3.5784 | - | - | 0 |
| hausdorff_hi | 297 | 0.7679 | 32.8959 | 0.1624-32.8959 | 8 | 289 | 0 |
| p01 | 297 | 0.9908 | 0.7391 | 0.7391-1.1832 | 260 | 36 | 1 |
| min_angle | 297 | 0.9989 | 0.0815 | 0.0815-2.5923 | 176 | 121 | 0 |

Worse / better: Hausdorff bound (upper, relative to the diagonal) lower is better; p01 and min angle higher is better; triangles have no direction (their row counts only identical). Ratios are candidate / A (worst = largest Hausdorff ratio, smallest angle ratio).

## G (SnapToInput) against A

Meshes with a result in both: 297.

Guarantees lost against A (A had it, G (SnapToInput) does not): closed 0, manifold 0, no_self_int 1, valid 0.

| metric | n | median ratio | worst ratio | range (min-max) | worse | better | identical |
|---|---:|---:|---:|---|---:|---:|---:|
| triangles | 297 | 0.7653 | - | 0.3632-4.7571 | - | - | 0 |
| hausdorff_hi | 297 | 0.9803 | 6.7630 | 0.6377-6.7630 | 110 | 187 | 0 |
| p01 | 297 | 1.0016 | 0.9743 | 0.9743-1.1525 | 118 | 179 | 0 |
| min_angle | 297 | 0.9995 | 0.2870 | 0.2870-3.7698 | 163 | 133 | 1 |

Worse / better: Hausdorff bound (upper, relative to the diagonal) lower is better; p01 and min angle higher is better; triangles have no direction (their row counts only identical). Ratios are candidate / A (worst = largest Hausdorff ratio, smallest angle ratio).

Snap report present on 0 of 297 meshes (absent: the wrap was not Success, so it was not snapped).

## Raw wrap: the derived bounds of the class doc

Meshes with the raw-wrap metrics in every configuration: 297. Below bound = triangles with a min angle below asin(min(offset, alpha - offset) / 2 alpha); separation = the smallest distance between two vertices of the triangulation; vertex distances to the input (AABB tree), all relative to the offset. Measured on MeshAlphaWrap's result, before the sharp-feature pass of B.

| config | meshes with a triangle below the bound | triangles below | min angle (min) | max angle (max) | vertex dist max (max) | vertex dist min (min) | separation (min) | raw closed + no bowties | manifold flips (sum) | raw triangles (sum) | wrap_ms (sum) | pipe_ms (sum) |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| A (defaults) | 7 | 25 | 0.514 | 178.48 | 11.021 | 1.0000 | 1.0006 | 297 | 1694 | 70311938 | 1264034 | 2054672 |
| B (features) | 7 | 19 | 1.863 | 168.95 | 1.000 | 1.0000 | 1.0006 | 297 | 1054 | 56634632 | 1415621 | 2089086 |
| C (budget 300k) | 6 | 17 | 1.492 | 167.55 | 1.000 | 1.0000 | 1.0006 | 297 | 1067 | 62572086 | 1603403 | 2331641 |
| D (budget 300k, coarsening <= 1.5) | 8 | 24 | 0.715 | 167.59 | 11.021 | 1.0000 | 1.0006 | 297 | 1395 | 64216590 | 1452469 | 2191151 |
| E (budget 300k, coarsening <= 1.2) | 7 | 109 | 0.435 | 177.80 | 13.969 | 1.0000 | 1.0032 | 297 | 7667 | 91086712 | 1522019 | 2464638 |
| F (PullPinchPoints) | 11 | 83 | 0.385 | 173.19 | 14.300 | 1.0000 | 1.0007 | 297 | 7449 | 91099292 | 1639356 | 2700053 |
| G (SnapToInput) | 10 | 25 | 1.134 | 169.61 | 10.738 | 1.0000 | 1.0012 | 297 | 2401 | 46476624 | 947866 | 1633537 |

### B (features) against A, per mesh (6 meshes differ in the count below the bound or in clean; fewer below: 3)

All meshes: `raw_bounds_per_mesh.tsv` next to this summary.

| mesh | below A / B | min angle A / B | vertex dist max A / B | separation A / B | clean A / B | raw tris A / B | wrap_ms A / B |
|---|---|---|---|---|---|---|---|
| 111959.stl | 6 / 0 | 2.571 / 3.861 | 11.021 / 1.000 | 1.004 / 1.067 | True / True | 413188 / 70754 | 13245 / 11236 |
| 139429.stl | 0 / 1 | 3.957 / 2.802 | 1.000 / 1.000 | 1.072 / 1.051 | True / True | 320106 / 207578 | 6927 / 6177 |
| 175914.stl | 5 / 0 | 1.492 / 4.925 | 1.000 / 1.000 | 1.048 / 1.419 | True / True | 321910 / 122200 | 7062 / 10004 |
| 49742.stl | 0 / 7 | 4.433 / 2.015 | 1.000 / 1.000 | 1.133 / 1.014 | True / True | 299654 / 215222 | 5337 / 5581 |
| 68339.stl | 0 / 1 | 5.199 / 2.066 | 1.000 / 1.000 | 1.468 / 1.238 | True / True | 320878 / 109878 | 4588 / 6886 |
| 860049.stl | 4 / 0 | 0.514 / 3.086 | 1.000 / 1.000 | 1.022 / 1.034 | True / True | 841730 / 173050 | 18682 / 9218 |

### C (budget 300k) against A, per mesh (4 meshes differ in the count below the bound or in clean; fewer below: 3)

All meshes: `raw_bounds_per_mesh.tsv` next to this summary.

| mesh | below A / C | min angle A / C | vertex dist max A / C | separation A / C | clean A / C | raw tris A / C | wrap_ms A / C |
|---|---|---|---|---|---|---|---|
| 111959.stl | 6 / 0 | 2.571 / 4.085 | 11.021 / 1.000 | 1.004 / 1.082 | True / True | 413188 / 93678 | 13245 / 16863 |
| 51909.stl | 0 / 2 | 11.704 / 2.074 | 1.000 / 1.000 | 1.461 / 1.016 | True / True | 448494 / 197270 | 6529 / 9329 |
| 70563.stl | 1 / 0 | 2.452 / 3.224 | 1.000 / 1.000 | 1.017 / 1.116 | True / True | 156790 / 143642 | 3313 / 2858 |
| 860049.stl | 4 / 1 | 0.514 / 2.840 | 1.000 / 1.000 | 1.022 / 1.097 | True / True | 841730 / 232846 | 18682 / 13597 |

### D (budget 300k, coarsening <= 1.5) against A, per mesh (4 meshes differ in the count below the bound or in clean; fewer below: 2)

All meshes: `raw_bounds_per_mesh.tsv` next to this summary.

| mesh | below A / D | min angle A / D | vertex dist max A / D | separation A / D | clean A / D | raw tris A / D | wrap_ms A / D |
|---|---|---|---|---|---|---|---|
| 114437.stl | 0 / 2 | 7.859 / 0.715 | 1.000 / 1.000 | 1.344 / 1.172 | True / True | 200996 / 192520 | 3331 / 3294 |
| 424211.stl | 1 / 0 | 2.787 / 2.891 | 1.000 / 1.000 | 1.077 / 1.042 | True / True | 191284 / 175298 | 4012 / 3731 |
| 69261.stl | 0 / 1 | 11.311 / 1.310 | 1.000 / 1.000 | 1.431 / 1.017 | True / True | 723804 / 393574 | 18039 / 18016 |
| 860049.stl | 4 / 1 | 0.514 / 1.984 | 1.000 / 1.000 | 1.022 / 1.227 | True / True | 841730 / 264560 | 18682 / 18762 |

### E (budget 300k, coarsening <= 1.2) against A, per mesh (12 meshes differ in the count below the bound or in clean; fewer below: 6)

All meshes: `raw_bounds_per_mesh.tsv` next to this summary.

| mesh | below A / E | min angle A / E | vertex dist max A / E | separation A / E | clean A / E | raw tris A / E | wrap_ms A / E |
|---|---|---|---|---|---|---|---|
| 105171.stl | 0 / 1 | 10.543 / 2.658 | 1.000 / 1.000 | 1.385 / 1.178 | True / True | 313316 / 292290 | 8992 / 6217 |
| 111959.stl | 6 / 0 | 2.571 / 3.600 | 11.021 / 13.969 | 1.004 / 1.155 | True / True | 413188 / 756264 | 13245 / 21998 |
| 175914.stl | 5 / 28 | 1.492 / 0.853 | 1.000 / 1.000 | 1.048 / 1.004 | True / True | 321910 / 303828 | 7062 / 6759 |
| 213888.stl | 0 / 1 | 3.470 / 2.631 | 1.000 / 1.000 | 1.028 / 1.025 | True / True | 234654 / 337170 | 3993 / 6089 |
| 270322.stl | 4 / 0 | 2.418 / 8.262 | 1.000 / 1.000 | 1.005 / 1.429 | True / True | 252100 / 254378 | 4793 / 4375 |
| 424211.stl | 1 / 0 | 2.787 / 3.001 | 1.000 / 1.000 | 1.077 / 1.003 | True / True | 191284 / 279594 | 4012 / 5616 |
| 51705.stl | 4 / 2 | 1.863 / 2.571 | 1.000 / 1.000 | 1.086 / 1.084 | True / True | 228864 / 298540 | 6309 / 8042 |
| 51909.stl | 0 / 57 | 11.704 / 0.497 | 1.000 / 1.000 | 1.461 / 1.004 | True / True | 448494 / 403886 | 6529 / 8659 |
| 70563.stl | 1 / 0 | 2.452 / 6.130 | 1.000 / 1.000 | 1.017 / 1.454 | True / True | 156790 / 322592 | 3313 / 4854 |
| 76685.stl | 0 / 19 | 4.341 / 0.435 | 1.000 / 1.000 | 1.001 / 1.003 | True / True | 170452 / 362904 | 2779 / 5563 |
| 860049.stl | 4 / 0 | 0.514 / 3.584 | 1.000 / 1.000 | 1.022 / 1.066 | True / True | 841730 / 190630 | 18682 / 4028 |
| 95763.stl | 0 / 1 | 3.809 / 2.826 | 1.000 / 1.000 | 1.044 / 1.045 | True / True | 203540 / 280046 | 6696 / 9271 |

### F (PullPinchPoints) against A, per mesh (14 meshes differ in the count below the bound or in clean; fewer below: 5)

All meshes: `raw_bounds_per_mesh.tsv` next to this summary.

| mesh | below A / F | min angle A / F | vertex dist max A / F | separation A / F | clean A / F | raw tris A / F | wrap_ms A / F |
|---|---|---|---|---|---|---|---|
| 1043436.stl | 0 / 4 | 3.155 / 2.474 | 1.000 / 1.000 | 1.132 / 1.006 | True / True | 204170 / 303744 | 3287 / 5365 |
| 111959.stl | 6 / 4 | 2.571 / 1.690 | 11.021 / 14.300 | 1.004 / 1.045 | True / True | 413188 / 757148 | 13245 / 35739 |
| 139429.stl | 0 / 1 | 3.957 / 2.666 | 1.000 / 1.000 | 1.072 / 1.002 | True / True | 320106 / 267658 | 6927 / 5983 |
| 175914.stl | 5 / 16 | 1.492 / 1.568 | 1.000 / 1.000 | 1.048 / 1.014 | True / True | 321910 / 303116 | 7062 / 6938 |
| 270322.stl | 4 / 0 | 2.418 / 3.721 | 1.000 / 1.000 | 1.005 / 1.010 | True / True | 252100 / 255226 | 4793 / 4954 |
| 424211.stl | 1 / 3 | 2.787 / 2.611 | 1.000 / 1.000 | 1.077 / 1.025 | True / True | 191284 / 279496 | 4012 / 6064 |
| 51705.stl | 4 / 2 | 1.863 / 2.410 | 1.000 / 1.000 | 1.086 / 1.013 | True / True | 228864 / 298920 | 6309 / 8071 |
| 51909.stl | 0 / 33 | 11.704 / 0.385 | 1.000 / 1.000 | 1.461 / 1.001 | True / True | 448494 / 405786 | 6529 / 9340 |
| 70563.stl | 1 / 0 | 2.452 / 5.250 | 1.000 / 1.000 | 1.017 / 1.406 | True / True | 156790 / 323024 | 3313 / 5715 |
| 70922.stl | 0 / 1 | 4.750 / 2.787 | 1.000 / 1.000 | 1.386 / 1.119 | True / True | 169322 / 292514 | 3407 / 7114 |
| 76685.stl | 0 / 14 | 4.341 / 1.151 | 1.000 / 1.000 | 1.001 / 1.002 | True / True | 170452 / 361788 | 2779 / 6350 |
| 860049.stl | 4 / 0 | 0.514 / 4.543 | 1.000 / 1.000 | 1.022 / 1.076 | True / True | 841730 / 191104 | 18682 / 4384 |
| 91684.stl | 0 / 1 | 5.105 / 2.841 | 1.000 / 1.000 | 1.383 / 1.021 | True / True | 354476 / 288866 | 6952 / 6036 |
| 95763.stl | 0 / 4 | 3.809 / 2.530 | 1.000 / 1.000 | 1.044 / 1.034 | True / True | 203540 / 281028 | 6696 / 9656 |

### G (SnapToInput) against A, per mesh (15 meshes differ in the count below the bound or in clean; fewer below: 6)

All meshes: `raw_bounds_per_mesh.tsv` next to this summary.

| mesh | below A / G | min angle A / G | vertex dist max A / G | separation A / G | clean A / G | raw tris A / G | wrap_ms A / G |
|---|---|---|---|---|---|---|---|
| 111959.stl | 6 / 2 | 2.571 / 2.812 | 11.021 / 10.738 | 1.004 / 1.002 | True / True | 413188 / 385124 | 13245 / 19020 |
| 175914.stl | 5 / 6 | 1.492 / 1.309 | 1.000 / 1.000 | 1.048 / 1.017 | True / True | 321910 / 175930 | 7062 / 4770 |
| 213888.stl | 0 / 1 | 3.470 / 2.716 | 1.000 / 1.000 | 1.028 / 1.051 | True / True | 234654 / 173490 | 3993 / 3440 |
| 270322.stl | 4 / 0 | 2.418 / 10.398 | 1.000 / 1.000 | 1.005 / 1.458 | True / True | 252100 / 157188 | 4793 / 2408 |
| 40118.stl | 0 / 10 | 5.764 / 1.134 | 1.000 / 1.000 | 1.176 / 1.003 | True / True | 1205128 / 662234 | 46201 / 33567 |
| 424211.stl | 1 / 0 | 2.787 / 6.198 | 1.000 / 1.000 | 1.077 / 1.491 | True / True | 191284 / 125870 | 4012 / 3003 |
| 44398.stl | 0 / 1 | 5.743 / 2.694 | 1.000 / 1.000 | 1.468 / 1.130 | True / True | 226212 / 188504 | 4551 / 4387 |
| 47878.stl | 0 / 1 | 5.165 / 2.004 | 1.000 / 1.000 | 1.406 / 1.070 | True / True | 245558 / 184648 | 4215 / 3889 |
| 51705.stl | 4 / 0 | 1.863 / 3.487 | 1.000 / 1.000 | 1.086 / 1.092 | True / True | 228864 / 218696 | 6309 / 6290 |
| 693472.stl | 0 / 1 | 5.253 / 1.603 | 1.000 / 1.000 | 1.390 / 1.016 | True / True | 176486 / 106668 | 3109 / 2111 |
| 70563.stl | 1 / 0 | 2.452 / 3.930 | 1.000 / 1.000 | 1.017 / 1.022 | True / True | 156790 / 120922 | 3313 / 2708 |
| 860049.stl | 4 / 0 | 0.514 / 4.543 | 1.000 / 1.000 | 1.022 / 1.447 | True / True | 841730 / 383808 | 18682 / 8045 |
| 89163.stl | 0 / 1 | 4.800 / 1.278 | 1.000 / 1.000 | 1.274 / 1.018 | True / True | 208286 / 135422 | 3717 / 3020 |
| 90794.stl | 0 / 1 | 4.104 / 2.518 | 1.000 / 1.000 | 1.071 / 1.080 | True / True | 171066 / 145646 | 3636 / 3467 |
| 95763.stl | 0 / 1 | 3.809 / 2.856 | 1.000 / 1.000 | 1.044 / 1.035 | True / True | 203540 / 179280 | 6696 / 6380 |

## Time

| config | pipe_ms sum | pipe_ms median | repair_ms sum | repair_ms median | wrap_ms sum | wall sum (s) | wall median (s) |
|---|---:|---:|---:|---:|---:|---:|---:|
| A (defaults) | 2054672 | 5763 | 2774335 | 8210 | 1264034 | 5634 | 16.60 |
| B (features) | 2089086 | 6674 | 2768361 | 9012 | 1415621 | 5493 | 16.97 |
| C (budget 300k) | 2331641 | 7405 | 3023780 | 9873 | 1603403 | 5819 | 17.54 |
| D (budget 300k, coarsening <= 1.5) | 2191151 | 5785 | 2888410 | 8226 | 1452469 | 5704 | 16.82 |
| E (budget 300k, coarsening <= 1.2) | 2464638 | 7536 | 3297354 | 10331 | 1522019 | 6339 | 19.27 |
| F (PullPinchPoints) | 2700053 | 8268 | 3568201 | 11088 | 1639356 | 6330 | 19.15 |
| G (SnapToInput) | 1633537 | 4516 | 2316815 | 6830 | 947866 | 4692 | 13.32 |

B (features) pipe_ms sum / A: 1.017.

C (budget 300k) pipe_ms sum / A: 1.135.

D (budget 300k, coarsening <= 1.5) pipe_ms sum / A: 1.066.

E (budget 300k, coarsening <= 1.2) pipe_ms sum / A: 1.200.

F (PullPinchPoints) pipe_ms sum / A: 1.314.

G (SnapToInput) pipe_ms sum / A: 0.795.

## Meshes above 20 s

Listed when the benchmark's own repair time (`repair_ms`) or pipeline time (`pipe_ms`) is above 20 s, or the wall clock of the process is (wall includes start-up and the warm-up).

- A (defaults): 98: 1038438.stl, 104559.stl, 105171.stl, 1053378.stl, 106327.stl, 1085685.stl, 109576.stl, 1103939.stl, 111959.stl, 114437.stl, 119238.stl, 1228190.stl, 124185.stl, 130049.stl, 131090.stl, 1312954.stl, 1344056.stl, 135071.stl, 1368068.stl, 1368069.stl, 139429.stl, 1396906.stl, 1432740.stl, 1473393.stl, 1482988.stl, 1505033.stl, 1514905.stl, 1601406.stl, 162285.stl, 162898.stl, 170179.stl, 175914.stl, 213388.stl, 222687.stl, 222695.stl, 224108.stl, 233335.stl, 239183.stl, 248188.stl, 255241.stl, 282141.stl, 331803.stl, 356074.stl, 37111.stl, 37275.stl, 39247.stl, 39368.stl, 39498.stl, 40009.stl, 40118.stl, 401467.stl, 42179.stl, 439140.stl, 44314.stl, 44398.stl, 466329.stl, 472011.stl, 472092.stl, 472134.stl, 47732.stl, 47878.stl, 49998.stl, 500097.stl, 500099.stl, 500115.stl, 50309.stl, 509315.stl, 51140.stl, 511803.stl, 51297.stl, 51705.stl, 51909.stl, 520646.stl, 535629.stl, 565652.stl, 582284.stl, 591250.stl, 60513.stl, 60568.stl, 636794.stl, 66112.stl, 677340.stl, 677342.stl, 679615.stl, 69261.stl, 72326.stl, 76198.stl, 780000.stl, 78968.stl, 82380.stl, 84042.stl, 860049.stl, 91280.stl, 91684.stl, 91734.stl, 95763.stl, 97674.stl, 97859.stl
- B (features): 96: 1038438.stl, 104559.stl, 105171.stl, 1053378.stl, 106327.stl, 1085685.stl, 109576.stl, 1103939.stl, 110787.stl, 111959.stl, 113417.stl, 114437.stl, 118298.stl, 119238.stl, 1228190.stl, 124185.stl, 130049.stl, 131090.stl, 1312954.stl, 1344056.stl, 135071.stl, 1368068.stl, 1368069.stl, 139429.stl, 1396906.stl, 1417959.stl, 1432740.stl, 1473393.stl, 1482988.stl, 1505033.stl, 1514905.stl, 1601406.stl, 162285.stl, 170179.stl, 175914.stl, 213388.stl, 222687.stl, 222695.stl, 222782.stl, 225960.stl, 233335.stl, 239183.stl, 248188.stl, 255241.stl, 282141.stl, 331803.stl, 356074.stl, 37111.stl, 39247.stl, 39461.stl, 39498.stl, 40118.stl, 401467.stl, 42179.stl, 439140.stl, 442386.stl, 44398.stl, 466329.stl, 472011.stl, 472092.stl, 472134.stl, 47732.stl, 47878.stl, 48558.stl, 49998.stl, 500097.stl, 500115.stl, 509315.stl, 51140.stl, 511803.stl, 51297.stl, 51705.stl, 565652.stl, 582284.stl, 591242.stl, 591250.stl, 60568.stl, 636794.stl, 66112.stl, 677340.stl, 677342.stl, 69261.stl, 72326.stl, 75359.stl, 76198.stl, 780000.stl, 78968.stl, 82380.stl, 84042.stl, 860049.stl, 91280.stl, 91351.stl, 91734.stl, 95763.stl, 97674.stl, 97859.stl
- C (budget 300k): 113: 1038438.stl, 105171.stl, 1053378.stl, 106327.stl, 1085685.stl, 109576.stl, 1103939.stl, 110787.stl, 110928.stl, 111959.stl, 113417.stl, 114437.stl, 118298.stl, 119238.stl, 1228190.stl, 124185.stl, 130049.stl, 131090.stl, 1312954.stl, 1344056.stl, 135071.stl, 135220.stl, 1368068.stl, 1368069.stl, 139429.stl, 1396906.stl, 1417959.stl, 1432740.stl, 1473393.stl, 1482988.stl, 1505033.stl, 1514905.stl, 1601406.stl, 162285.stl, 162898.stl, 170179.stl, 175914.stl, 213388.stl, 222687.stl, 222695.stl, 224108.stl, 225960.stl, 233335.stl, 239183.stl, 248188.stl, 255241.stl, 278457.stl, 282141.stl, 331803.stl, 356074.stl, 37111.stl, 37275.stl, 38465.stl, 39108.stl, 39247.stl, 39368.stl, 39498.stl, 40009.stl, 40085.stl, 40118.stl, 401467.stl, 42179.stl, 439140.stl, 442386.stl, 44314.stl, 44398.stl, 466329.stl, 472011.stl, 472092.stl, 472134.stl, 47732.stl, 49742.stl, 49998.stl, 500097.stl, 500115.stl, 50309.stl, 509315.stl, 51140.stl, 511803.stl, 51297.stl, 51705.stl, 51909.stl, 535629.stl, 565652.stl, 582284.stl, 591242.stl, 591250.stl, 60513.stl, 60568.stl, 61198.stl, 636794.stl, 66112.stl, 677340.stl, 677342.stl, 69261.stl, 697209.stl, 70922.stl, 72326.stl, 75359.stl, 76198.stl, 780000.stl, 78968.stl, 79937.stl, 82380.stl, 84042.stl, 860049.stl, 91280.stl, 91351.stl, 91684.stl, 91734.stl, 95763.stl, 97674.stl, 97859.stl
- D (budget 300k, coarsening <= 1.5): 108: 1038438.stl, 104559.stl, 105171.stl, 1053378.stl, 106327.stl, 1085685.stl, 109576.stl, 1103939.stl, 111959.stl, 114437.stl, 119238.stl, 1228190.stl, 124185.stl, 130049.stl, 131090.stl, 1312954.stl, 1344056.stl, 135071.stl, 136235.stl, 1368068.stl, 1368069.stl, 139429.stl, 1396906.stl, 1432740.stl, 1473393.stl, 1482988.stl, 1505033.stl, 1514905.stl, 1601406.stl, 162285.stl, 162898.stl, 170179.stl, 175914.stl, 213388.stl, 222687.stl, 222695.stl, 224108.stl, 225960.stl, 233335.stl, 239183.stl, 248188.stl, 255241.stl, 282141.stl, 331803.stl, 356074.stl, 37111.stl, 37275.stl, 38465.stl, 39108.stl, 39247.stl, 39368.stl, 39498.stl, 40009.stl, 40118.stl, 42179.stl, 43390.stl, 439140.stl, 442386.stl, 44314.stl, 44398.stl, 466329.stl, 472011.stl, 472092.stl, 472134.stl, 47732.stl, 47878.stl, 49742.stl, 49998.stl, 500097.stl, 500099.stl, 500115.stl, 50309.stl, 509315.stl, 51140.stl, 511803.stl, 51297.stl, 51352.stl, 51705.stl, 51909.stl, 535629.stl, 565652.stl, 582284.stl, 58708.stl, 591242.stl, 591250.stl, 60513.stl, 60568.stl, 61198.stl, 636794.stl, 66112.stl, 677340.stl, 677342.stl, 679615.stl, 69261.stl, 69978.stl, 72326.stl, 779998.stl, 780000.stl, 78968.stl, 82380.stl, 84042.stl, 860049.stl, 91280.stl, 91684.stl, 91734.stl, 95763.stl, 97674.stl, 97859.stl
- E (budget 300k, coarsening <= 1.2): 140: 1005272.stl, 1036394.stl, 1043436.stl, 104559.stl, 105171.stl, 1053378.stl, 106327.stl, 106777.stl, 1085685.stl, 109459.stl, 109576.stl, 1103939.stl, 110787.stl, 110928.stl, 111959.stl, 113417.stl, 114437.stl, 118298.stl, 119238.stl, 1228190.stl, 124185.stl, 1288650.stl, 129907.stl, 130049.stl, 131090.stl, 1312954.stl, 1344056.stl, 135071.stl, 135218.stl, 135220.stl, 1368068.stl, 1368069.stl, 139429.stl, 1396906.stl, 1417959.stl, 1432740.stl, 1473393.stl, 1482988.stl, 1505033.stl, 1514905.stl, 1582405.stl, 1601406.stl, 1614065.stl, 162285.stl, 170179.stl, 175914.stl, 200963.stl, 213388.stl, 222687.stl, 222695.stl, 222782.stl, 224108.stl, 225960.stl, 233335.stl, 239183.stl, 248188.stl, 255241.stl, 278457.stl, 282141.stl, 331803.stl, 356074.stl, 37111.stl, 37275.stl, 38465.stl, 39247.stl, 39368.stl, 39461.stl, 39498.stl, 40009.stl, 40085.stl, 40118.stl, 401467.stl, 42179.stl, 424211.stl, 43390.stl, 439140.stl, 44314.stl, 44398.stl, 466329.stl, 472011.stl, 472092.stl, 472117.stl, 472134.stl, 47732.stl, 47878.stl, 48558.stl, 49998.stl, 500097.stl, 500115.stl, 509315.stl, 51140.stl, 511803.stl, 51297.stl, 51352.stl, 51705.stl, 51909.stl, 565652.stl, 582284.stl, 591242.stl, 591250.stl, 60513.stl, 60568.stl, 61198.stl, 636794.stl, 66112.stl, 677340.stl, 677342.stl, 68339.stl, 69261.stl, 697209.stl, 697219.stl, 697221.stl, 69978.stl, 70064.stl, 702203.stl, 70563.stl, 70922.stl, 72326.stl, 723895.stl, 72658.stl, 75359.stl, 76198.stl, 76685.stl, 77185.stl, 780000.stl, 78968.stl, 79937.stl, 82380.stl, 83577.stl, 84042.stl, 860049.stl, 89163.stl, 90794.stl, 91280.stl, 91351.stl, 91684.stl, 91734.stl, 95763.stl, 97674.stl, 97859.stl
- F (PullPinchPoints): 131: 1005272.stl, 104559.stl, 105171.stl, 1053378.stl, 106327.stl, 106777.stl, 1085685.stl, 109459.stl, 109576.stl, 1103939.stl, 110928.stl, 111959.stl, 113417.stl, 114437.stl, 118298.stl, 119238.stl, 121395.stl, 1228190.stl, 124185.stl, 1288650.stl, 129907.stl, 130049.stl, 131090.stl, 1312954.stl, 1344056.stl, 135071.stl, 135218.stl, 135220.stl, 1368068.stl, 1368069.stl, 139429.stl, 1396906.stl, 1417959.stl, 1432740.stl, 1473393.stl, 1482988.stl, 1505033.stl, 1514905.stl, 1601406.stl, 1614065.stl, 162285.stl, 162898.stl, 170179.stl, 175914.stl, 222687.stl, 222695.stl, 222782.stl, 224108.stl, 225960.stl, 233335.stl, 239183.stl, 248188.stl, 255241.stl, 278457.stl, 282141.stl, 331803.stl, 356074.stl, 37111.stl, 37275.stl, 38465.stl, 39247.stl, 39368.stl, 39461.stl, 39498.stl, 40009.stl, 40085.stl, 401467.stl, 42179.stl, 43390.stl, 439140.stl, 44314.stl, 44398.stl, 466329.stl, 472011.stl, 472092.stl, 472134.stl, 47732.stl, 47878.stl, 48558.stl, 49998.stl, 500097.stl, 500115.stl, 509315.stl, 51140.stl, 511803.stl, 51297.stl, 51352.stl, 51705.stl, 51909.stl, 565652.stl, 582284.stl, 591242.stl, 591250.stl, 60513.stl, 60568.stl, 61198.stl, 636794.stl, 66112.stl, 677340.stl, 677342.stl, 68339.stl, 69261.stl, 697209.stl, 697221.stl, 69978.stl, 70064.stl, 702203.stl, 70563.stl, 70922.stl, 72326.stl, 723895.stl, 72658.stl, 75359.stl, 76198.stl, 76685.stl, 77185.stl, 780000.stl, 78968.stl, 79937.stl, 82380.stl, 83577.stl, 84042.stl, 860049.stl, 90794.stl, 91280.stl, 91351.stl, 91684.stl, 91734.stl, 95763.stl, 97674.stl, 97859.stl
- G (SnapToInput): 59: 1038438.stl, 106327.stl, 1085685.stl, 109576.stl, 111959.stl, 119238.stl, 1228190.stl, 124185.stl, 135071.stl, 135220.stl, 1368068.stl, 1368069.stl, 139429.stl, 1396906.stl, 1432740.stl, 1473393.stl, 1505033.stl, 1514905.stl, 1601406.stl, 222687.stl, 222695.stl, 224108.stl, 233335.stl, 239183.stl, 248188.stl, 255241.stl, 331803.stl, 356074.stl, 37111.stl, 39247.stl, 39498.stl, 40009.stl, 40118.stl, 42179.stl, 439140.stl, 44398.stl, 466329.stl, 472092.stl, 49998.stl, 500097.stl, 500115.stl, 509315.stl, 51705.stl, 535629.stl, 591250.stl, 636794.stl, 66112.stl, 677340.stl, 677342.stl, 69261.stl, 78968.stl, 82380.stl, 84042.stl, 860049.stl, 91280.stl, 91684.stl, 95763.stl, 97674.stl, 97859.stl

