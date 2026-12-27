# MeshLayoutBenchmark

Measures `MeshLayoutOptimizer` (Forsyth 2006 post-transform LRU vertex cache optimization plus first-use sequential
vertex-fetch remap) on procedural normalized-cube spheres (`Sphere3Generator_NormalizedCube`) of roughly 50k triangles
(`EdgeVertices = 65`, `49,152` triangles) and 200k triangles (`EdgeVertices = 130`, `199,692` triangles), in both natural
generator order and deterministically shuffled triangle order.

Run in Release mode:

```bash
dotnet run --project benchmarks/MeshLayoutBenchmark -c Release
```

Pass custom `EdgeVertices` lists as a comma-separated argument (e.g. `-- 40,65,130`).

Target check: `after_acmr_lru < 0.75` for `cache = 32` while preserving triangle count.

## Results

Measured on Linux x64 (.NET 10.0, 4-core container, Release build, median of 3 rounds after 1 warm-up):

```bash
dotnet build benchmarks/MeshLayoutBenchmark/MeshLayoutBenchmark.csproj -c Release -m:2 -p:UseSharedCompilation=false
dotnet benchmarks/MeshLayoutBenchmark/bin/Release/net10.0/MeshLayoutBenchmark.dll 10,65,130
```

| mesh | triangles | order | cache | before ACMR (LRU) | after ACMR (LRU) | before ATVR (LRU) | after ATVR (LRU) | before ACMR (FIFO) | after ACMR (FIFO) | median ms | target (`< 0.75`) |
|---|---:|---|---:|---:|---:|---:|---:|---:|---:|---:|---|
| `sphere_ev10` | 972 | natural | 32 | 0.6173 | 0.6831 | 1.2295 | 1.3607 | 0.6173 | 0.6800 | 1.14 | PASS |
| `sphere_ev10` | 972 | shuffled | 32 | 2.8447 | 0.6831 | 5.6660 | 1.3607 | 2.8447 | 0.6811 | 0.93 | PASS |
| `sphere_ev65` | 49,152 | natural | 32 | 1.0156 | 0.6917 | 2.0311 | 1.3833 | 1.0156 | 0.6911 | 38.61 | PASS |
| `sphere_ev65` | 49,152 | shuffled | 32 | 2.9967 | 0.6914 | 5.9928 | 1.3827 | 2.9967 | 0.6909 | 47.44 | PASS |
| `sphere_ev130` | 199,692 | natural | 32 | 1.0078 | 0.6892 | 2.0155 | 1.3783 | 1.0078 | 0.6890 | 156.83 | PASS |
| `sphere_ev130` | 199,692 | shuffled | 32 | 2.9991 | 0.6914 | 5.9981 | 1.3827 | 2.9991 | 0.6914 | 203.63 | PASS |

Notes:

- On tiny grids (`sphere_ev10`, 9x9 faces), the generator's row width fits inside the 32-entry cache (`0.6173`), while Forsyth still hits `0.6831` identically on both natural and shuffled inputs.
- Scaling from `49,152` to `199,692` triangles (`4.06x`) takes `38.61 ms -> 156.83 ms` (`4.06x`, linear) on natural order and `47.44 ms -> 203.63 ms` (`4.29x`) on shuffled order.
