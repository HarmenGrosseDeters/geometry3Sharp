# SortedSetReplacementBenchmark

End-to-end timing of the operations whose `SortedSet` priority queues and ordered sets became binary heaps
(`MeshChartSegmentation.GrowHeap`) and bit arrays (`IdBitSet`): `RemeshSizing.FromCurvature`, `MeshDiscCut`,
`MeshGeodesicPath`, `Remesher` with `MaxDeviation` and with `PreventSelfIntersections`. Procedural meshes (a torus, a bumpy
grid); best of 5 runs after a warm-up; each line prints a hash of the result, which must be equal before and after.

```
dotnet run --project benchmarks/SortedSetReplacementBenchmark -c Release
```

Run it on the base library and on the changed one, on the same machine, one after the other.

## Result (2026-12-10, cloud container, net10.0, one run each, best of 5 per case)

| Case | base (SortedSet) | heap / bit array | result hash |
|---|---|---|---|
| `FromCurvature`, torus 36k vertices | 125.1 ms | 113.6 ms | equal |
| `MeshDiscCut`, torus 36k vertices | 115.1 ms | 100.5 ms | equal |
| `MeshDiscCut`, grid 40k vertices, FeatureWeight 1 | 137.5 ms | 122.5 ms | equal |
| `MeshGeodesicPath`, one long path, grid 40k | 129.6 ms | 123.5 ms | equal |
| `MeshGeodesicPath`, 20 short legs, grid 40k | 927.9 ms | 926.1 ms | equal |
| `Remesher` with `MaxDeviation`, grid 40k, 2 passes | 11654 ms | 11359 ms | equal |
| `Remesher` with `PreventSelfIntersections`, grid 10k, 2 passes | 219.1 ms | 200.7 ms | equal |

The gains are 0 to 13 % of the whole operation: the queue is a small part of each of them (the rest is the curvature
estimate, the intrinsic triangulation set-up of every `Compute`, the deviation and intersection tests). Per-phase gains are
larger than these, but only the end-to-end numbers were measured; one run on one shared machine, so differences below
about 5 % are within noise.
