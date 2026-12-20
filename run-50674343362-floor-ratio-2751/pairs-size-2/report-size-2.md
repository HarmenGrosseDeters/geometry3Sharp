| class | method | pairs | operations | success | clean | empty (volume-consistent) | not clean / not ok | max identity error | median ms | p90 ms | max ms | ops > 5 s | ops > 20 s |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| thingi-pairs-size | manifold | 10 | 30 | 30 | 4 | 2 | degenerate triangles 24 | 6.42e-14 | 600 | 1116 | 1165 | 0 | 0 |
| thingi-pairs-size | ours | 10 | 30 | 30 | 28 | 2 | – | 1.59e-11 | 1620 | 3019 | 3534 | 0 | 0 |

Cold against warm (operations with a warm time):

| class | method | operations | cold median ms | warm median ms | cold p90 ms | warm p90 ms | JIT median ms in the cold call |
|---|---|---|---|---|---|---|---|
| thingi-pairs-size | ours | 30 | 1620 | 1090 | 3019 | 2312 | 69 |
