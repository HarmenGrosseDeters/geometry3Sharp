# TerrainTileDigBenchmark

Interleaved benchmark comparing a fresh full `TerrainTilePyramid.Compute()` against incremental
`TerrainTilePyramid.UpdateRegion(...)` for small procedural digs (`16×16` cells) on a large terrain
(`2049×2049`, `TileSize=128`, `LevelCount=4`, `HeightError=0.1`). Verifies bit-for-bit equality
against the full rebuild on every run.

## Run

```powershell
$env:DOTNET_PROCESSOR_COUNT="4"
dotnet build benchmarks/TerrainTileDigBenchmark/TerrainTileDigBenchmark.csproj -c Release -m:4
dotnet benchmarks/TerrainTileDigBenchmark/bin/Release/net10.0/TerrainTileDigBenchmark.dll 2049 128 4 0.1 3
```

Optional positional arguments: `<n> <tileSize> <levels> <eps> <runs>`.

## Measured results (Windows, AMD Ryzen 5 3500U, `net10.0`, `processorCount=4`, commit `4d9a8d7a7`)

Command: `TerrainTileDigBenchmark.dll 2049 128 4 0.1 3` (interleaved full vs incremental order across 3 runs; measured before the small `531ae8f81` `BothSidesHaveDataStep` mask check and live rescued-counter scan):

| Case | Full median (ms) | Incremental median (ms) | Speedup | Ideal tile ratio (`total / rebuilt`) | Rebuilt tiles | Rebuilt / changed seams | Walls | Rescues | Bit-identical |
|---|---|---|---|---|---|---|---|---|---|
| `interior_16x16` | 13,152.3 | 96.8 | 135.9× | 256.0× | 4 / 1,024 | 0 / 0 | 4 | 0 | true |
| `seam_16x16` | 11,380.7 | 142.6 | 79.8× | 128.0× | 8 / 1,024 | 4 / 3 | 8 | 0 | true |
| `corner_16x16` | 11,031.7 | 331.7 | 33.3× | 60.2× | 17 / 1,024 | 16 / 12 | 17 | 1 | true |

Measured speedups are within ~1.6–1.9× of the ideal tile ratio; the gap comes from fixed per-call array cloning,
per-tile min/max scan over `tilesX * tilesY`, seam strip rebuilds, and parallel scheduling overhead.
Note: `corner_16x16` pulled in 1 extra coupled tile via synchronous seam rescue (`17` instead of `16`) and still matched the full rebuild bit-for-bit.

