| class | method | pairs | operations | success | clean | empty (volume-consistent) | not clean / not ok | max identity error | median ms | p90 ms | max ms | ops > 5 s | ops > 20 s |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| thingi-pairs | manifold | 100 | 300 | 300 | 185 | 30 | degenerate triangles 85 | 5.91e-14 | 33 | 83 | 407 | 0 | 0 |
| thingi-pairs | ours | 100 | 300 | 300 | 270 | 30 | – | 1.88e-09 | 162 | 457 | 1251 | 0 | 0 |
| thingi-pairs-size | manifold | 100 | 300 | 300 | 43 | 17 | degenerate triangles 240 | 2.98e-08 | 461 | 1107 | 27581 | 6 | 3 |
| thingi-pairs-size | ours | 100 | 300 | 300 | 283 | 17 | – | 2.80e-10 | 1496 | 3313 | 6093 | 2 | 0 |

Cold against warm (operations with a warm time):

| class | method | operations | cold median ms | warm median ms | cold p90 ms | warm p90 ms | JIT median ms in the cold call |
|---|---|---|---|---|---|---|---|
| thingi-pairs | ours | 300 | 162 | 103 | 457 | 339 | 52 |
| thingi-pairs-size | ours | 300 | 1496 | 1010 | 3313 | 2347 | 92 |
