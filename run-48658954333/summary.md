# alpha-defaults-800: summary

Meshes with a row in all 2 configurations (A, C): **850 of 850**. Times are the benchmark's own (ms) unless marked wall (wall clock per process, from `wall.tsv`).

## Guarantees, timeouts and crashes

| config | rows | results | timeouts | crashes | closed | manifold | no self-intersection (exact) | valid | wrap not Success |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| A (defaults) | 850 | 0 | 0 | 850 | 0 | 0 | 0 | 0 | 0 |
| C (budget 300k) | 850 | 0 | 0 | 850 | 0 | 0 | 0 | 0 | 0 |

A timeout is a row with `timeout_or_crash` and wall time at or above 400 s, a crash any other such row.

## C (budget 300k) against A

Meshes with a result in both: 0.

Guarantees lost against A (A had it, C (budget 300k) does not): closed 0, manifold 0, no_self_int 0, valid 0.

| metric | n | median ratio | worst ratio | range (min-max) | worse | better | identical |
|---|---:|---:|---:|---|---:|---:|---:|
| triangles | 0 | - | - | - | - | - | 0 |
| hausdorff_hi | 0 | - | - | - | 0 | 0 | 0 |
| p01 | 0 | - | - | - | 0 | 0 | 0 |
| min_angle | 0 | - | - | - | 0 | 0 | 0 |

Worse / better: Hausdorff bound (upper, relative to the diagonal) lower is better; p01 and min angle higher is better; triangles have no direction (their row counts only identical). Ratios are candidate / A (worst = largest Hausdorff ratio, smallest angle ratio).

Budget active (coarsening > 1): 0 meshes.

## Time

| config | pipe_ms sum | pipe_ms median | repair_ms sum | repair_ms median | wrap_ms sum | wall sum (s) | wall median (s) |
|---|---:|---:|---:|---:|---:|---:|---:|
| A (defaults) | - | - | - | - | - | 9531 | 6.68 |
| C (budget 300k) | - | - | - | - | - | 16324 | 11.16 |

## Meshes above 20 s

Listed when the benchmark's own repair time (`repair_ms`) or pipeline time (`pipe_ms`) is above 20 s, or the wall clock of the process is (wall includes start-up and the warm-up).

- A (defaults): 78: 461115.stl, 518093.stl, 796150.stl, 399566.stl, 354371.stl, 99272.stl, 129937.stl, 518091.stl, 551074.stl, 39295.stl, 500100.stl, 99265.stl, 551021.stl, 42194.stl, 78295.stl, 1501548.stl, 77508.stl, 548860.stl, 518029.stl, 518090.stl, 518079.stl, 472173.stl, 548875.stl, 257178.stl, 1036653.stl, 601647.stl, 960066.stl, 815483.stl, 906891.stl, 500118.stl, 520647.stl, 73416.stl, 518086.stl, 518089.stl, 763718.stl, 1517923.stl, 518082.stl, 518092.stl, 793565.stl, 103194.stl, 101330.stl, 518039.stl, 87687.stl, 1255206.stl, 518088.stl, 472205.stl, 1036429.stl, 518095.stl, 518084.stl, 135066.stl, 688367.stl, 472002.stl, 136639.stl, 668056.stl, 372055.stl, 1085685.stl, 1717685.stl, 488048.stl, 488051.stl, 399562.stl, 501148.stl, 59197.stl, 105171.stl, 1172870.stl, 95037.stl, 1396898.stl, 390936.stl, 535691.stl, 76477.stl, 221686.stl, 518032.stl, 762586.stl, 815485.stl, 66480.stl, 69696.stl, 425600.stl, 55914.stl, 99275.stl
- C (budget 300k): 242: 511803.stl, 461115.stl, 1411699.stl, 77928.stl, 161461.stl, 1681124.stl, 518093.stl, 66484.stl, 384373.stl, 1458685.stl, 796150.stl, 399566.stl, 101340.stl, 109015.stl, 55177.stl, 1514502.stl, 103141.stl, 354371.stl, 248189.stl, 99272.stl, 441719.stl, 591243.stl, 135059.stl, 472172.stl, 399564.stl, 129937.stl, 69701.stl, 518091.stl, 95502.stl, 822696.stl, 551074.stl, 95180.stl, 69685.stl, 1036318.stl, 434512.stl, 94146.stl, 1582387.stl, 762603.stl, 313879.stl, 91408.stl, 54725.stl, 94148.stl, 99265.stl, 203218.stl, 133078.stl, 697215.stl, 409633.stl, 1063852.stl, 1399249.stl, 551021.stl, 1396885.stl, 70043.stl, 762604.stl, 43399.stl, 1315845.stl, 601644.stl, 134543.stl, 579371.stl, 108771.stl, 314442.stl, 77508.stl, 94674.stl, 200083.stl, 271875.stl, 693473.stl, 238413.stl, 1706472.stl, 73417.stl, 82526.stl, 471998.stl, 496671.stl, 78736.stl, 518029.stl, 518090.stl, 38464.stl, 83255.stl, 472123.stl, 78251.stl, 518079.stl, 472173.stl, 95185.stl, 80414.stl, 84623.stl, 636798.stl, 567038.stl, 257178.stl, 591217.stl, 1454387.stl, 78253.stl, 1329188.stl, 270940.stl, 472182.stl, 85430.stl, 106558.stl, 67856.stl, 601647.stl, 94664.stl, 960066.stl, 105765.stl, 815483.stl, 1582393.stl, 218731.stl, 97473.stl, 57942.stl, 203344.stl, 133079.stl, 73416.stl, 1489676.stl, 518086.stl, 518089.stl, 763718.stl, 1517923.stl, 789085.stl, 248193.stl, 518082.stl, 472069.stl, 140511.stl, 471988.stl, 95498.stl, 518092.stl, 94059.stl, 1036402.stl, 286160.stl, 72960.stl, 697213.stl, 59333.stl, 793565.stl, 914490.stl, 702426.stl, 472101.stl, 101330.stl, 518039.stl, 87687.stl, 956446.stl, 84621.stl, 1255206.stl, 472165.stl, 375257.stl, 89634.stl, 105762.stl, 762601.stl, 68199.stl, 121869.stl, 518088.stl, 88053.stl, 135064.stl, 73986.stl, 230909.stl, 509316.stl, 271869.stl, 178194.stl, 96752.stl, 1368076.stl, 1146196.stl, 472185.stl, 1396897.stl, 472205.stl, 548862.stl, 1087135.stl, 93543.stl, 814665.stl, 734278.stl, 54161.stl, 932612.stl, 762600.stl, 518095.stl, 518084.stl, 472203.stl, 135066.stl, 688367.stl, 276936.stl, 106784.stl, 101339.stl, 1458699.stl, 372055.stl, 90358.stl, 471987.stl, 472067.stl, 40915.stl, 75116.stl, 75653.stl, 914686.stl, 1706462.stl, 1717685.stl, 488048.stl, 488051.stl, 734279.stl, 72100.stl, 399562.stl, 267659.stl, 60866.stl, 257585.stl, 59197.stl, 756802.stl, 299291.stl, 69697.stl, 1099667.stl, 1172870.stl, 280280.stl, 601645.stl, 1514496.stl, 103355.stl, 74690.stl, 63245.stl, 470464.stl, 95037.stl, 486859.stl, 567041.stl, 70044.stl, 106786.stl, 1179042.stl, 1228189.stl, 1411700.stl, 90275.stl, 124043.stl, 390936.stl, 94144.stl, 75121.stl, 43391.stl, 153959.stl, 86593.stl, 76477.stl, 822697.stl, 221686.stl, 95496.stl, 518032.stl, 1396900.stl, 723900.stl, 762586.stl, 225956.stl, 815485.stl, 66480.stl, 96776.stl, 425600.stl, 106787.stl, 57500.stl, 368147.stl, 1146195.stl, 55914.stl, 472136.stl, 90207.stl, 99275.stl

