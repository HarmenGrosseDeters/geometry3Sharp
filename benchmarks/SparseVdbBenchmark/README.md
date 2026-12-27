# SparseVdbBenchmark

Measures peak estimated memory footprint, build time, and active-leaf Marching Cubes extraction time for `SparseVoxelGrid<float>` against the equivalent dense `DenseGrid3f` allocation at `256³` (`64 MiB`) and `512³` (`512 MiB`) resolution on procedural solids (sphere and hollow box).

Run in Release mode:

```bash
dotnet run --project benchmarks/SparseVdbBenchmark -c Release
```

Pass an optional single resolution (for example `256` or `512`) as the first argument.

## Results

Measured on Linux (`net10.0`, Release, `HalfWidthVoxels = 3`, `AllowParallel = true`):

```bash
dotnet build benchmarks/SparseVdbBenchmark/SparseVdbBenchmark.csproj -c Release -m:2 -p:UseSharedCompilation=false
dotnet run --project benchmarks/SparseVdbBenchmark/SparseVdbBenchmark.csproj -c Release --no-build --no-restore
```

| Shape | Resolution | Dense `DenseGrid3f` | Sparse `SparseVoxelGrid<float>` | Memory reduction | Active leaves | Build (ms) | MC extract (ms) | Triangles | Closed |
|---|---|---:|---:|---:|---:|---:|---:|---:|---|
| Sphere (`r = 0.35`) | `256³` | `64.0 MiB` (`36.6 ms alloc`) | `7.26 MiB` | `8.8x` | `3,264` | `319.4` | `511.7` | `302,408` | `True` |
| HollowBox (`0.76` / `0.44`) | `256³` | `64.0 MiB` (`21.2 ms alloc`) | `19.96 MiB` | `3.2x` | `9,296` | `64.1` | `352.4` | `609,520` | `True` |
| Sphere (`r = 0.35`) | `512³` | `512.0 MiB` (analytical) | `29.77 MiB` | `17.2x` | `12,995` | `338.0` | `741.5` | `1,209,272` | `True` |
| HollowBox (`0.76` / `0.44`) | `512³` | `512.0 MiB` (analytical) | `67.51 MiB` | `7.6x` | `30,601` | `271.1` | `1,415.7` | `2,423,344` | `True` |

Memory figures report `SparseVoxelGrid<float>.EstimatedMemoryBytes` (value arrays, active/child masks, internal nodes, and root entries) versus the exact `res³ * sizeof(float)` dense buffer size. At `512³`, the dense baseline is analytical (`512.0 MiB`) to avoid allocating half a gigabyte transiently on CI runners.

