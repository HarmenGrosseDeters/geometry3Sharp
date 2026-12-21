| class | method | pairs | operations | success | clean | empty (volume-consistent) | not clean / not ok | max identity error | median ms | p90 ms | max ms | ops > 5 s | ops > 20 s |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| thingi-pairs | manifold | 50 | 150 | 150 | 90 | 13 | degenerate triangles 47 | 5.91e-14 | 36 | 77 | 296 | 0 | 0 |
| thingi-pairs | ours | 50 | 150 | 150 | 137 | 13 | – | 1.88e-09 | 110 | 334 | 681 | 0 | 0 |

Cold against warm (operations with a warm time):

| class | method | operations | cold median ms | warm median ms | cold p90 ms | warm p90 ms | JIT median ms in the cold call |
|---|---|---|---|---|---|---|---|
| thingi-pairs | manifold | 150 | 36 | 24 | 77 | 67 | nan |
| thingi-pairs | ours | 150 | 110 | 70 | 334 | 235 | 39 |
