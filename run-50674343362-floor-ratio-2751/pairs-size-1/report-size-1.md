| class | method | pairs | operations | success | clean | empty (volume-consistent) | not clean / not ok | max identity error | median ms | p90 ms | max ms | ops > 5 s | ops > 20 s |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| thingi-pairs-size | manifold | 10 | 30 | 30 | 3 | 2 | degenerate triangles 25 | 1.37e-13 | 515 | 26678 | 27581 | 6 | 3 |
| thingi-pairs-size | ours | 10 | 30 | 30 | 28 | 2 | – | 9.68e-12 | 1715 | 3579 | 3672 | 0 | 0 |

Cold against warm (operations with a warm time):

| class | method | operations | cold median ms | warm median ms | cold p90 ms | warm p90 ms | JIT median ms in the cold call |
|---|---|---|---|---|---|---|---|
| thingi-pairs-size | ours | 30 | 1715 | 1193 | 3579 | 2549 | 107 |
