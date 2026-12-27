# SparseVdbBenchmark

Measures peak estimated memory footprint, build time, and active-leaf Marching Cubes extraction time for `SparseVoxelGrid<float>` against the equivalent dense `DenseGrid3f` allocation at `256³` (`64 MiB`) and `512³` (`512 MiB`) resolution on procedural solids (sphere and hollow box).

Run in Release mode:

```bash
dotnet run --project benchmarks/SparseVdbBenchmark -c Release
```

Pass an optional single resolution (for example `256` or `512`) as the first argument.

## Results

Measured on Linux (`.NET 10.0.15`, 4 cores, Release, base `bf7e8d92`, `HalfWidthVoxels = 3`, `AllowParallel = true`, after `64³` sphere warmup):

```bash
dotnet build benchmarks/SparseVdbBenchmark/SparseVdbBenchmark.csproj -c Release -m:2 -p:UseSharedCompilation=false
dotnet run --project benchmarks/SparseVdbBenchmark/SparseVdbBenchmark.csproj -c Release --no-build --no-restore
```

| Shape | Resolution | Dense `DenseGrid3f` | Sparse `SparseVoxelGrid<float>` | Memory reduction | Active leaves | Build (ms) | MC extract (ms) | Triangles | `cleanNoSi` |
|---|---|---:|---:|---:|---:|---:|---:|---:|---|
| Sphere (`r = 0.35`) | `256³` | `64.0 MiB` (`36.4 ms alloc`) | `7.26 MiB` | `8.8x` | `3,264` | `319.8` | `456.3` | `302,408` | `OK` |
| HollowBox (`0.76` / `0.44`) | `256³` | `64.0 MiB` (`34.3 ms alloc`) | `19.96 MiB` | `3.2x` | `9,296` | `65.5` | `366.5` | `609,520` | `OK` |
| Sphere (`r = 0.35`) | `512³` | `512.0 MiB` (analytical) | `29.77 MiB` | `17.2x` | `12,995` | `303.8` | `697.7` | `1,209,272` | `OK` |
| HollowBox (`0.76` / `0.44`) | `512³` | `512.0 MiB` (analytical) | `67.51 MiB` | `7.6x` | `30,601` | `208.8` | `1,504.4` | `2,423,344` | `OK` |

Memory figures report post-build retained tree memory (`SparseVoxelGrid<float>.EstimatedMemoryBytes`: value arrays, active/child masks, internal nodes, and root entries), not transient peak allocation, versus the exact `res³ * sizeof(float)` dense buffer size. At `512³`, the dense baseline is analytical (`512.0 MiB`) to avoid allocating half a gigabyte transiently on CI runners. `cleanNoSi=OK` confirms `gs.MeshRobustRepair.NotCleanReason(extracted, checkSelfIntersections: false) == ""`.

