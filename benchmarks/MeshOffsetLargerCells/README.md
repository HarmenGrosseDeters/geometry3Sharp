# MeshOffsetLargerCells

`MeshOffset` with and without its option `LargerCells` ([#3201](https://github.com/HarmenGrosseDeters/geometry3Sharp/issues/3201)): time, peak memory, triangles, certificate and thin triangles of one offset. One process per run, one JSON row, no geometry in it.

```
dotnet run -c Release --project benchmarks/MeshOffsetLargerCells -- <mesh> <Outward|Inward> <fraction of the diagonal> <plain|larger>
```

## Result on fresh models

Twenty Thingi10K models that nobody had used while building the option, offset by 0.5 % of the diagonal in both directions with default settings, three rounds in turn on one CI runner (runs 52098684245 and 52098687436; bars, cases and rows on #3201). Thin means area / volume^(2/3) of at least 16.

| models | time, sum | offsets that used larger cells | those alone |
|---|---|---|---|
| ordinary (10) | 0.56 | 17 of 20 | 0.29 to 0.54 |
| thin (10) | 0.82 | 9 of 20 | 0.27 to 0.75 |

- No certified or complete result was lost, no certificate was wrong (judged by code that shares nothing with the library's proofs), and runs repeat bit for bit.
- Where larger cells were used, the result has 55 to 83 % fewer triangles.
- In the other 14 offsets the mesh is the one without the option. Two of them took 15 % and 40 % longer, because the larger cells were tried first; the rest is within 4 %.

Known models at other distances: at 1 % of the diagonal thin models gain nothing in sum, at 2 % they are slower. The option pays for a distance that is small against the model.
