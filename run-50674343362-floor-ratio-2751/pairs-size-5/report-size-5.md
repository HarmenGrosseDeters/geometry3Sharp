| class | method | pairs | operations | success | clean | empty (volume-consistent) | not clean / not ok | max identity error | median ms | p90 ms | max ms | ops > 5 s | ops > 20 s |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| thingi-pairs-size | manifold | 10 | 30 | 30 | 4 | 2 | degenerate triangles 24 | 6.13e-14 | 754 | 1443 | 1797 | 0 | 0 |
| thingi-pairs-size | ours | 10 | 30 | 30 | 28 | 2 | – | 2.41e-11 | 1333 | 3284 | 3462 | 0 | 0 |

Cold against warm (operations with a warm time):

| class | method | operations | cold median ms | warm median ms | cold p90 ms | warm p90 ms | JIT median ms in the cold call |
|---|---|---|---|---|---|---|---|
| thingi-pairs-size | ours | 30 | 1333 | 875 | 3284 | 2238 | 78 |
