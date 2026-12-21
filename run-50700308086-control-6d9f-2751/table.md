| class | method | pairs | operations | success | clean | empty (volume-consistent) | not clean / not ok | max identity error | median ms | p90 ms | max ms | ops > 5 s | ops > 20 s |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| thingi-pairs | manifold | 100 | 300 | 300 | 185 | 30 | degenerate triangles 85 | 5.91e-14 | 33 | 80 | 388 | 0 | 0 |
| thingi-pairs | ours | 100 | 300 | 300 | 270 | 30 | – | 1.88e-09 | 159 | 449 | 1137 | 0 | 0 |

Cold against warm (operations with a warm time):

| class | method | operations | cold median ms | warm median ms | cold p90 ms | warm p90 ms | JIT median ms in the cold call |
|---|---|---|---|---|---|---|---|
| thingi-pairs | ours | 300 | 159 | 101 | 449 | 340 | 50 |
