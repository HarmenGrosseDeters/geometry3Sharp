| class | method | pairs | operations | success | clean | empty (volume-consistent) | not clean / not ok | max identity error | median ms | p90 ms | max ms | ops > 5 s | ops > 20 s |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| thingi-pairs | manifold | 50 | 150 | 150 | 95 | 17 | degenerate triangles 38 | 3.34e-14 | 31 | 60 | 248 | 0 | 0 |
| thingi-pairs | ours | 50 | 150 | 150 | 133 | 17 | – | 1.78e-11 | 105 | 272 | 631 | 0 | 0 |

Cold against warm (operations with a warm time):

| class | method | operations | cold median ms | warm median ms | cold p90 ms | warm p90 ms | JIT median ms in the cold call |
|---|---|---|---|---|---|---|---|
| thingi-pairs | manifold | 150 | 31 | 24 | 60 | 57 | nan |
| thingi-pairs | ours | 150 | 105 | 68 | 272 | 189 | 40 |
