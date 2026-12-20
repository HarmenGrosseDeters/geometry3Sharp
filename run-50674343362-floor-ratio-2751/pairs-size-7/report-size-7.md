| class | method | pairs | operations | success | clean | empty (volume-consistent) | not clean / not ok | max identity error | median ms | p90 ms | max ms | ops > 5 s | ops > 20 s |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| thingi-pairs-size | manifold | 10 | 30 | 30 | 3 | 2 | degenerate triangles 25 | 8.26e-14 | 411 | 1018 | 1156 | 0 | 0 |
| thingi-pairs-size | ours | 10 | 30 | 30 | 28 | 2 | – | 1.30e-10 | 1583 | 3634 | 3848 | 0 | 0 |

Cold against warm (operations with a warm time):

| class | method | operations | cold median ms | warm median ms | cold p90 ms | warm p90 ms | JIT median ms in the cold call |
|---|---|---|---|---|---|---|---|
| thingi-pairs-size | ours | 30 | 1583 | 1108 | 3634 | 2533 | 115 |
