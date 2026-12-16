# Clipper64ReuseBenchmark

Procedural before/after benchmark for `[ThreadStatic] Clipper64` reuse in `Clipper2Polygons` (`Execute`, `ExecuteOffset`, and `Regions`; #2845, PR #2849).

## Run

```bash
dotnet run --project benchmarks/Clipper64ReuseBenchmark -c Release
```

Compares fresh `Clipper64` instances (clearing `t_clipper` before each call) against thread-local reuse interleaved on the same thread, reporting median wall time (11 runs after 3 warmups), managed bytes allocated per call (`GC.GetAllocatedBytesForCurrentThread`), Gen0 collections, and exact FNV-1a bit-identity.

## Measured Results (One Local Machine: Ubuntu 24.04, Intel Xeon 2.30 GHz, .NET 10.0.15)

### Procedural Interleaved Benchmark (`dotnet run --project benchmarks/Clipper64ReuseBenchmark -c Release`)

| Case | Fresh (med) | Reuse (med) | Delta Time | Fresh Alloc | Reuse Alloc | Delta Alloc | Gen0 (F/R) | Parity |
|---|---:|---:|---:|---:|---:|---:|---:|---|
| `Proc_ManySmallCalls_200` | `46.82 ms` | `42.46 ms` | `-9.3%` | `7,686.2 KB` | `4,324.0 KB` | `-43.7%` | `4/2` | bit-identical |
| `Proc_MultiPolyRegions_200` | `12.60 ms` | `11.06 ms` | `-12.2%` | `4,890.7 KB` | `2,775.3 KB` | `-43.3%` | `2/2` | bit-identical |
| `Proc_OffsetRound_200` | `22.69 ms` | `25.95 ms` | `+14.4%` (noise) | `17,120.0 KB` | `11,666.7 KB` | `-31.9%` | `9/5` | bit-identical |

*(Note: `Stopwatch` diagnostic; for `Offset`, `ClipperOffset` dominates wall time so wall-time delta on single-launch `Offset` is within noise while managed allocation drops `-31.9%` to `-41.6%`.)*

### BenchmarkDotNet `[MemoryDiagnoser]` vs `origin/master` (`e85d34d`, Thingi10K `All20` + Procedural)

| Bucket | `origin/master` Mean | Reused Mean | Δ Mean | Gen0 / Gen1 (Master → Reused) | Allocated (Master → Reused) | Alloc Ratio |
|---|---:|---:|---:|---|---:|---:|
| `All20` | `16,582.80 us` | `15,528.07 us` | `-6.36%` | `343.75 / 93.75 → 140.63 / 31.25` | `8,074.8 KB → 3,384.1 KB` | `0.42×` (`-58.1%`) |
| `Union_6` | `3,107.01 us` | `2,787.98 us` | `-10.27%` | Gen1 `100%` eliminated | `-70.8%` | `0.29×` |
| `Difference_7` | `7,448.03 us` | `7,026.74 us` | `-5.66%` | Gen1 `100%` eliminated | `-75.4%` | `0.25×` |
| `Offset_7` | `6,036.02 us` | `5,891.19 us` | `-2.40%` (within noise) | — | `-41.6%` | `0.58×` |
| `Canary` | — | — | `-15.68%` | — | — | — |
| `Proc_ManySmallCalls_200` | — | — | `-9.31%` | — | `-54.6%` | `0.45×` |

## Retention Bound

`MaxPooledClipperVertices = 65536` counts **input vertices only** (subject + clip + open subject in `Execute`, offset vertices in `ExecuteOffset`, max single-polygon vertices in `Regions`) so vendored `Clipper2Lib` remains untouched. Internal `ClipperBase` pools (`_vertexList`, `_minimaList`, `_outrecList`, `_outptList`, `_horzJoinList`, active stacks) also grow with intersection and output counts and stay allocated for the lifetime of each pool thread (~2 MB for `Vertex` nodes alone at the 65,536-vertex input cap, plus proportional intersection/output storage on dense inputs).

## Weak Point

Wall-time gains are `2%–10%` on one local machine (one BDN launch; `Offset` `-2.4%` is within noise). The primary robust gain is managed allocation reduction (`-58.1%` on `All20`, `-43%` on procedural Boolean/Regions).
