| class | method | pairs | operations | success | clean | empty (volume-consistent) | not clean / not ok | max identity error | median ms | p90 ms | max ms | ops > 5 s | ops > 20 s |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| thingi-pairs | manifold | 50 | 150 | 150 | 90 | 13 | degenerate triangles 47 | 5.91e-14 | 37 | 103 | 469 | 0 | 0 |
| thingi-pairs | ours | 50 | 150 | 150 | 137 | 13 | – | 1.88e-09 | 175 | 552 | 1221 | 0 | 0 |

Cold against warm (operations with a warm time):

| class | method | operations | cold median ms | warm median ms | cold p90 ms | warm p90 ms | JIT median ms in the cold call |
|---|---|---|---|---|---|---|---|
| thingi-pairs | ours | 150 | 175 | 116 | 552 | 431 | 54 |
