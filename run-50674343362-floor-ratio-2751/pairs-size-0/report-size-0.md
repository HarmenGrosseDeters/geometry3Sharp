| class | method | pairs | operations | success | clean | empty (volume-consistent) | not clean / not ok | max identity error | median ms | p90 ms | max ms | ops > 5 s | ops > 20 s |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| thingi-pairs-size | manifold | 10 | 30 | 30 | 5 | 1 | degenerate triangles 24 | 2.49e-13 | 431 | 1376 | 1621 | 0 | 0 |
| thingi-pairs-size | ours | 10 | 30 | 30 | 29 | 1 | – | 3.09e-11 | 1775 | 3750 | 4606 | 0 | 0 |

Cold against warm (operations with a warm time):

| class | method | operations | cold median ms | warm median ms | cold p90 ms | warm p90 ms | JIT median ms in the cold call |
|---|---|---|---|---|---|---|---|
| thingi-pairs-size | ours | 30 | 1775 | 1131 | 3750 | 2686 | 98 |
