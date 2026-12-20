| class | method | pairs | operations | success | clean | empty (volume-consistent) | not clean / not ok | max identity error | median ms | p90 ms | max ms | ops > 5 s | ops > 20 s |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| thingi-pairs-size | manifold | 10 | 30 | 30 | 3 | 0 | degenerate triangles 27 | 5.05e-13 | 634 | 1234 | 1472 | 0 | 0 |
| thingi-pairs-size | ours | 10 | 30 | 30 | 30 | 0 | – | 1.15e-10 | 1857 | 4576 | 6093 | 2 | 0 |

Cold against warm (operations with a warm time):

| class | method | operations | cold median ms | warm median ms | cold p90 ms | warm p90 ms | JIT median ms in the cold call |
|---|---|---|---|---|---|---|---|
| thingi-pairs-size | ours | 30 | 1857 | 1198 | 4576 | 3425 | 109 |
