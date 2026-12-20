| class | method | pairs | operations | success | clean | empty (volume-consistent) | not clean / not ok | max identity error | median ms | p90 ms | max ms | ops > 5 s | ops > 20 s |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| thingi-pairs-size | manifold | 10 | 30 | 30 | 6 | 3 | degenerate triangles 21 | 1.06e-13 | 478 | 773 | 989 | 0 | 0 |
| thingi-pairs-size | ours | 10 | 30 | 30 | 27 | 3 | – | 1.35e-10 | 1365 | 2815 | 3600 | 0 | 0 |

Cold against warm (operations with a warm time):

| class | method | operations | cold median ms | warm median ms | cold p90 ms | warm p90 ms | JIT median ms in the cold call |
|---|---|---|---|---|---|---|---|
| thingi-pairs-size | ours | 30 | 1365 | 891 | 2815 | 2091 | 87 |
