| class | method | pairs | operations | success | clean | empty (volume-consistent) | not clean / not ok | max identity error | median ms | p90 ms | max ms | ops > 5 s | ops > 20 s |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| thingi-pairs-size | manifold | 10 | 30 | 30 | 4 | 0 | degenerate triangles 26 | 7.04e-14 | 478 | 920 | 1010 | 0 | 0 |
| thingi-pairs-size | ours | 10 | 30 | 30 | 30 | 0 | – | 1.44e-10 | 1692 | 3167 | 3345 | 0 | 0 |

Cold against warm (operations with a warm time):

| class | method | operations | cold median ms | warm median ms | cold p90 ms | warm p90 ms | JIT median ms in the cold call |
|---|---|---|---|---|---|---|---|
| thingi-pairs-size | ours | 30 | 1692 | 1059 | 3167 | 2293 | 125 |
