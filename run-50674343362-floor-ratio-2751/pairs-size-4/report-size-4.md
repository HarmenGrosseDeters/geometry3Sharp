| class | method | pairs | operations | success | clean | empty (volume-consistent) | not clean / not ok | max identity error | median ms | p90 ms | max ms | ops > 5 s | ops > 20 s |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| thingi-pairs-size | manifold | 10 | 30 | 30 | 6 | 3 | degenerate triangles 21 | 5.02e-13 | 266 | 776 | 930 | 0 | 0 |
| thingi-pairs-size | ours | 10 | 30 | 30 | 27 | 3 | – | 4.54e-11 | 1116 | 3076 | 3279 | 0 | 0 |

Cold against warm (operations with a warm time):

| class | method | operations | cold median ms | warm median ms | cold p90 ms | warm p90 ms | JIT median ms in the cold call |
|---|---|---|---|---|---|---|---|
| thingi-pairs-size | ours | 30 | 1116 | 788 | 3076 | 2029 | 82 |
