| class | method | pairs | operations | success | clean | empty (volume-consistent) | not clean / not ok | max identity error | median ms | p90 ms | max ms | ops > 5 s | ops > 20 s |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| thingi-pairs-size | manifold | 10 | 30 | 30 | 5 | 2 | degenerate triangles 23 | 2.98e-08 | 417 | 884 | 967 | 0 | 0 |
| thingi-pairs-size | ours | 10 | 30 | 30 | 28 | 2 | – | 2.80e-10 | 1383 | 3120 | 4306 | 0 | 0 |

Cold against warm (operations with a warm time):

| class | method | operations | cold median ms | warm median ms | cold p90 ms | warm p90 ms | JIT median ms in the cold call |
|---|---|---|---|---|---|---|---|
| thingi-pairs-size | ours | 30 | 1383 | 885 | 3120 | 1934 | 90 |
