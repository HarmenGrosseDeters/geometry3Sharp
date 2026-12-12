| class | method | pairs | operations | success | clean | empty (volume-consistent) | not clean / not ok | max identity error | median ms | p90 ms | max ms | ops > 5 s | ops > 20 s |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| thingi-pairs | cgal_epeck | 100 | 300 | 300 | 225 | 24 | degenerate triangles 51 | 2.94e-14 | 50 | 170 | 390 | 0 | 0 |
| thingi-pairs | manifold | 1000 | 3000 | 3000 | 1751 | 228 | degenerate triangles 1021 | 3.55e-10 | 34 | 81 | 1569 | 0 | 0 |
| thingi-pairs | ours | 1000 | 3000 | 3000 | 2772 | 228 | – | 7.10e-09 | 201 | 455 | 1629 | 0 | 0 |
| thingi-pairs-size | manifold | 100 | 300 | 300 | 43 | 17 | degenerate triangles 240 | 2.98e-08 | 445 | 1174 | 20609 | 6 | 3 |
| thingi-pairs-size | ours | 100 | 300 | 300 | 283 | 17 | – | 2.80e-10 | 1670 | 3501 | 6169 | 1 | 0 |
