| class | method | pairs | operations | success | clean | empty (volume-consistent) | not clean / not ok | max identity error | median ms | p90 ms | max ms | ops > 5 s | ops > 20 s |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| thingi-pairs | manifold | 50 | 150 | 150 | 95 | 17 | degenerate triangles 38 | 3.38e-14 | 27 | 55 | 272 | 0 | 0 |
| thingi-pairs | ours | 50 | 150 | 150 | 133 | 17 | – | 1.78e-11 | 94 | 247 | 601 | 0 | 0 |

Cold against warm (operations with a warm time):

| class | method | operations | cold median ms | warm median ms | cold p90 ms | warm p90 ms | JIT median ms in the cold call |
|---|---|---|---|---|---|---|---|
| thingi-pairs | manifold | 150 | 27 | 21 | 55 | 52 | nan |
| thingi-pairs | ours | 150 | 94 | 60 | 247 | 172 | 37 |
