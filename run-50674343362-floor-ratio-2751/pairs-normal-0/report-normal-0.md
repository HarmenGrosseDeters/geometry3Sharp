| class | method | pairs | operations | success | clean | empty (volume-consistent) | not clean / not ok | max identity error | median ms | p90 ms | max ms | ops > 5 s | ops > 20 s |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| thingi-pairs | manifold | 50 | 150 | 150 | 95 | 17 | degenerate triangles 38 | 3.42e-14 | 32 | 66 | 287 | 0 | 0 |
| thingi-pairs | ours | 50 | 150 | 150 | 133 | 17 | – | 1.78e-11 | 144 | 379 | 898 | 0 | 0 |

Cold against warm (operations with a warm time):

| class | method | operations | cold median ms | warm median ms | cold p90 ms | warm p90 ms | JIT median ms in the cold call |
|---|---|---|---|---|---|---|---|
| thingi-pairs | ours | 150 | 144 | 99 | 379 | 286 | 50 |
