# MeshTrimLoopBenchmark

Interleaved before/after timing and output-hash verification for **R58** (`MeshTrimLoop.Trim` rollback guard).

## What it measures

Three variants of `MeshTrimLoop.Trim` are run in rotating interleaved order (2 warmup runs + `N` timed runs, default `11`) on procedural spheres (`Sphere3Generator_NormalizedCube`, trimmed by a 64-vertex circular `TrimLine` at `y = 0.7`, seed `(0, 1, 0)`):

1. **`master` (no probe):** in-process reference of the upstream 1.0.324 `Trim()` body without pre-cut validation.
2. **`copy-probe`:** in-process reference with an unconditional full-mesh copy probe (`can_extract_single_trim_loop`) before cutting `Mesh`.
3. **`fast-path` (HEAD):** `Trim()` as it is: it checks on the uncut mesh that the cut leaves one simple loop (`extend_to_single_trim_loop`), without copying `Mesh`.

Every run hashes the trimmed mesh (counts, `MaxVertexID`/`MaxTriangleID`, vertex IDs and IEEE-754 coordinate bits, triangle IDs and vertex triples) with SHA-256 and aborts if any variant differs.

## Run

```bash
dotnet run -c Release --project benchmarks/MeshTrimLoopBenchmark/MeshTrimLoopBenchmark.csproj -- 11
```

## Measured results (Linux x64, .NET 10.0, Release, 11 interleaved runs)

| Case | `master` median (range) | `copy-probe` median (range) | `fast-path` median (range) | Output SHA-256 (prefix) |
|---|---|---|---|---|
| `sphere-100k prebuilt-spatial` (`V=49688, T=99372`) | 165.97 ms (153.56..236.43) | 209.02 ms (191.27..240.58; +25.9%) | 160.02 ms (146.49..200.64; -3.6% vs master, -23.4% vs copy-probe) | `E59CAACA159038EA` (identical) |
| `sphere-100k default-spatial` (`V=49688, T=99372`) | 220.26 ms (195.97..239.68) | 247.65 ms (230.89..289.02; +12.4%) | 201.75 ms (187.80..239.18; -8.4% vs master, -18.5% vs copy-probe) | `E59CAACA159038EA` (identical) |
| `sphere-1.5k prebuilt-spatial` (`V=728, T=1452`) | 15.84 ms (15.74..18.71) | 16.29 ms (16.11..17.32; +2.8%) | 15.87 ms (15.56..27.94; +0.2% vs master, -2.6% vs copy-probe) | `C58F5F11276EC24B` (identical) |

The unconditional copy probe adds +25.9% (+43 ms) with pre-built `Spatial` and +12.4% (+27 ms) with default `Spatial` on 99,372 triangles; the read-only fast path removes that overhead and runs slightly faster than `master` (-3.6% / -8.4%) with bit-identical output.

These numbers are of the first version of the check. `Trim()` now also follows far curve points, keeps sharp edges, other parts and open borders (#3930); on these spheres it gives the same mesh as the two references and takes the same time (5 runs, another machine: 90 against 91 ms, 125 against 121 ms, 9.2 against 9.0 ms).
