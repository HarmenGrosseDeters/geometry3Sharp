# alpha-defaults-800: summary

Meshes with a row in all 2 configurations (A, H): **800 of 800**. Times are the benchmark's own (ms) unless marked wall (wall clock per process, from `wall.tsv`).

## Guarantees, timeouts and crashes

| config | rows | results | timeouts | crashes | closed | manifold | no self-intersection (exact) | valid | wrap not Success |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| A (defaults) | 800 | 800 | 0 | 0 | 800 | 800 | 800 | 800 | 0 |
| H (LocalizedReplay) | 800 | 800 | 0 | 0 | 800 | 800 | 800 | 800 | 0 |

A timeout is a row with `timeout_or_crash` and wall time at or above 400 s, a crash any other such row.

## H (LocalizedReplay) against A

Meshes with a result in both: 800.

Guarantees lost against A (A had it, H (LocalizedReplay) does not): closed 0, manifold 0, no_self_int 0, valid 0.

| metric | n | median ratio | worst ratio | range (min-max) | worse | better | identical |
|---|---:|---:|---:|---|---:|---:|---:|
| triangles | 800 | 1.0000 | - | 1.0000-1.0000 | - | - | 800 |
| hausdorff_hi | 800 | 1.0000 | 1.0000 | 1.0000-1.0000 | 0 | 0 | 800 |
| p01 | 800 | 1.0000 | 1.0000 | 1.0000-1.0000 | 0 | 0 | 800 |
| min_angle | 800 | 1.0000 | 1.0000 | 1.0000-1.0000 | 0 | 0 | 800 |

Worse / better: Hausdorff bound (upper, relative to the diagonal) lower is better; p01 and min angle higher is better; triangles have no direction (their row counts only identical). Ratios are candidate / A (worst = largest Hausdorff ratio, smallest angle ratio).

## Raw wrap: the derived bounds of the class doc

Meshes with the raw-wrap metrics in every configuration: 800. Below bound = triangles with a min angle below asin(min(offset, alpha - offset) / 2 alpha); separation = the smallest distance between two vertices of the triangulation; vertex distances to the input (AABB tree), all relative to the offset. Measured on MeshAlphaWrap's result, before the sharp-feature pass of B.

| config | meshes with a triangle below the bound | triangles below | min angle (min) | max angle (max) | vertex dist max (max) | vertex dist min (min) | separation (min) | raw closed + no bowties | manifold flips (sum) | raw triangles (sum) | wrap_ms (sum) | pipe_ms (sum) |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| A (defaults) | 16 | 35 | 0.514 | 178.48 | 11.064 | 1.0000 | 1.0006 | 800 | 2733 | 120918236 | 2181903 | 4030877 |
| H (LocalizedReplay) | 16 | 35 | 0.514 | 178.48 | 11.064 | 1.0000 | 1.0006 | 800 | 2733 | 120918236 | 2195786 | 3633008 |

### H (LocalizedReplay) against A, per mesh (0 meshes differ in the count below the bound or in clean; fewer below: 0)

All meshes: `raw_bounds_per_mesh.tsv` next to this summary.

| mesh | below A / H | min angle A / H | vertex dist max A / H | separation A / H | clean A / H | raw tris A / H | wrap_ms A / H |
|---|---|---|---|---|---|---|---|

## Time

| config | pipe_ms sum | pipe_ms median | repair_ms sum | repair_ms median | wrap_ms sum | wall sum (s) | wall median (s) |
|---|---:|---:|---:|---:|---:|---:|---:|
| A (defaults) | 4030877 | 4186 | 5751999 | 6220 | 2181903 | 11865 | 12.95 |
| H (LocalizedReplay) | 3633008 | 3838 | 5337422 | 5845 | 2195786 | 11448 | 12.46 |

H (LocalizedReplay) pipe_ms sum / A: 0.901.

## Meshes above 20 s

Listed when the benchmark's own repair time (`repair_ms`) or pipeline time (`pipe_ms`) is above 20 s, or the wall clock of the process is (wall includes start-up and the warm-up).

- A (defaults): 122: 37275.stl, 37788.stl, 38111.stl, 39247.stl, 39368.stl, 39461.stl, 39498.stl, 40085.stl, 40118.stl, 42179.stl, 43390.stl, 44314.stl, 48558.stl, 49742.stl, 49901.stl, 49998.stl, 51140.stl, 51350.stl, 51705.stl, 51909.stl, 55928.stl, 60568.stl, 61134.stl, 61198.stl, 64891.stl, 66112.stl, 68339.stl, 68706.stl, 69261.stl, 70044.stl, 71920.stl, 72087.stl, 77319.stl, 78968.stl, 84042.stl, 90276.stl, 91280.stl, 91684.stl, 92896.stl, 95763.stl, 96772.stl, 97674.stl, 97859.stl, 100139.stl, 102028.stl, 103821.stl, 105171.stl, 106327.stl, 108785.stl, 111959.stl, 112825.stl, 114437.stl, 119238.stl, 124185.stl, 135071.stl, 135218.stl, 135220.stl, 139429.stl, 162285.stl, 175914.stl, 196124.stl, 213388.stl, 213888.stl, 222687.stl, 222695.stl, 224108.stl, 233335.stl, 239183.stl, 248188.stl, 255241.stl, 270401.stl, 318843.stl, 366249.stl, 439140.stl, 442386.stl, 464847.stl, 466329.stl, 472011.stl, 472012.stl, 472092.stl, 498456.stl, 500097.stl, 500099.stl, 500115.stl, 503407.stl, 511803.stl, 520646.stl, 535629.stl, 548877.stl, 591242.stl, 591250.stl, 649538.stl, 668421.stl, 677340.stl, 677342.stl, 679615.stl, 702390.stl, 723894.stl, 779998.stl, 860049.stl, 1038438.stl, 1053378.stl, 1063853.stl, 1083348.stl, 1083350.stl, 1085685.stl, 1179045.stl, 1228190.stl, 1312954.stl, 1312964.stl, 1368068.stl, 1368069.stl, 1368076.stl, 1432740.stl, 1473393.stl, 1505033.stl, 1514502.stl, 1514905.stl, 1582379.stl, 1582438.stl, 1601406.stl, 1620057.stl
- H (LocalizedReplay): 116: 37275.stl, 37788.stl, 38111.stl, 39247.stl, 39368.stl, 39461.stl, 39498.stl, 40118.stl, 42179.stl, 43390.stl, 44314.stl, 48558.stl, 49742.stl, 49901.stl, 49998.stl, 51140.stl, 51350.stl, 51705.stl, 51909.stl, 55928.stl, 60568.stl, 61134.stl, 61198.stl, 64891.stl, 66112.stl, 68339.stl, 68706.stl, 69261.stl, 71920.stl, 72087.stl, 77319.stl, 78968.stl, 84042.stl, 90276.stl, 91280.stl, 91684.stl, 92896.stl, 95763.stl, 96772.stl, 97674.stl, 97859.stl, 100139.stl, 102028.stl, 103821.stl, 105171.stl, 106327.stl, 108785.stl, 111959.stl, 112825.stl, 114437.stl, 119238.stl, 124185.stl, 135071.stl, 135220.stl, 139429.stl, 162285.stl, 175914.stl, 196124.stl, 213388.stl, 213888.stl, 222687.stl, 222695.stl, 224108.stl, 233335.stl, 239183.stl, 248188.stl, 255241.stl, 270401.stl, 318843.stl, 366249.stl, 439140.stl, 442386.stl, 466329.stl, 472011.stl, 472012.stl, 472092.stl, 498456.stl, 500097.stl, 500099.stl, 500115.stl, 511803.stl, 520646.stl, 535629.stl, 548877.stl, 591242.stl, 591250.stl, 649538.stl, 668421.stl, 677340.stl, 677342.stl, 679615.stl, 702390.stl, 723894.stl, 779998.stl, 860049.stl, 1053378.stl, 1063853.stl, 1083348.stl, 1083350.stl, 1085685.stl, 1179045.stl, 1228190.stl, 1312954.stl, 1312964.stl, 1368068.stl, 1368069.stl, 1368076.stl, 1432740.stl, 1473393.stl, 1505033.stl, 1514502.stl, 1514905.stl, 1582379.stl, 1582438.stl, 1601406.stl, 1620057.stl

