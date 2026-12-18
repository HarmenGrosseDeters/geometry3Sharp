# SnapRoundingIncrementalBenchmark

Procedural before/after benchmark for incremental SRR rounds (`r >= 2`) and 1-step pixel-adjacency skipping in `SnapRounding2` (#2852, PR #2859).

## Run

```bash
dotnet run --project benchmarks/SnapRoundingIncrementalBenchmark -c Release
```

Compares full-round SRR (`DisableIncrementalForTests = true`) against incremental SRR (default) interleaved on the same thread across three procedural multi-round networks, checking exact FNV-1a bit-identity on every run.

## Measured Results (One Local Machine: Ubuntu 24.04, Intel Xeon 2.30 GHz, .NET 10.0.15)

### Procedural Interleaved Benchmark (`dotnet run --project benchmarks/SnapRoundingIncrementalBenchmark -c Release`)

| Case | `R` | Full (med) | Incremental (med) | Δ Time | Full Alloc | Inc Alloc | Δ Alloc | Parity |
|---|---:|---:|---:|---:|---:|---:|---:|---|
| `Proc_MultiRound_GridAndFan` | 6 | `151.25 ms` | `45.51 ms` | **`-69.9%`** | `14.67 MB` | `7.79 MB` | `-46.9%` | bit-identical |
| `Proc_MultiRound_LargeBg` | 6 | `121.97 ms` | `41.46 ms` | **`-66.0%`** | `24.72 MB` | `13.83 MB` | `-44.1%` | bit-identical |
| `Proc_DenseStarSoup_180` | 3 | `45.37 ms` | `29.92 ms` | **`-34.1%`** | `9.20 MB` | `5.82 MB` | `-36.7%` | bit-identical |

### BenchmarkDotNet `[MemoryDiagnoser]` vs `origin/master` (`0434aa0`, Thingi10K + Procedural)

Measured on an idle machine (build servers shut down, `IterationCount=6, WarmupCount=2, LaunchCount=1`, Thingi10K meshes cached locally outside the repository):

| Bucket (Cases) | `origin/master` Mean | Incremental Mean | Δ Mean | Ratio ± SD | Gen0 / Gen1 / Gen2 (Master → Inc) | Allocated (Master → Inc) | Alloc Ratio |
|---|---:|---:|---:|---:|---|---:|---:|
| `Real_668056_Fine` (1 multi-round Thingi10K, `R=9`) | `8,253.81 ms` | `2,927.59 ms` | **`-64.53%`** | `0.35 ± 0.00` | `27k / 23k / 12k → 14k / 11k / 7k` | `1,383.8 MB → 610.4 MB` | `0.44×` (`-55.9%`) |
| `RealMultiRound` (9 multi-round Thingi10K, `R=2..8`) | `3,035.22 ms` | `1,769.75 ms` | **`-41.69%`** | `0.58 ± 0.01` | `30k / 25k / 16k → 17k / 14k / 7k` | `623.6 MB → 441.1 MB` | `0.71×` (`-29.3%`) |
| **Combined 10 multi-round Thingi10K cases** | **`11,289.03 ms`** | **`4,697.34 ms`** | **`-58.39%`** | **`0.42×`** | — | **`2,007.5 MB → 1,051.5 MB`** | **`0.52×`** (`-47.6%`) |
| `Proc_MultiRound_GridAndFan` (procedural, `R=6`) | `55.19 ms` | `20.61 ms` | **`-62.66%`** | `0.37 ± 0.01` | `375 / 125 / 0 → 312.5 / 125 / 31.25` | `15.00 MB → 7.97 MB` | `0.53×` (`-46.8%`) |
| `RealSingleRound` (4 single-round Thingi10K, `R=1`) | `1,015.78 ms` | `996.00 ms` | `-1.95%` (noise) | `0.98 ± 0.04` | `11k / 6k / 2k → 11k / 6k / 2k` | `333.2 MB → 329.1 MB` | `0.99×` (`-1.2%`) |
| `Canary` (Thingi10K `37326` slice) | `279.3 us` | `275.7 us` | `-1.29%` (noise) | `0.99 ± 0.01` | `5.86 / 0.49 / 0 → 5.86 / 0.49 / 0` | `137.42 KB → 137.77 KB` | `1.00×` |

### Full 350-Model Thingi10K Interleaved A/B vs `origin/master` (`0434aa0`)

- **Bit-identity:** `5,530 / 5,530` calls (`0` mismatches, `0` exceptions).
- **All `5,530` calls total:** `68.648 s → 50.859 s` (`-25.91%`).
- **All `966` multi-round calls total:** `42.127 s → 25.227 s` (`-40.12%`).
- **Per-call quantiles (Median / P90 / P99):** `2.140 / 20.097 / 168.739 ms → 2.025 / 17.174 / 130.047 ms`.

## Weak Points

All timings come from one local machine (one BDN launch of 6 iterations; single-round deltas are within noise). The 350-model A/B requires local Thingi10K meshes outside the repository, and `Critical()` multi-tree scan cost near the `MaxRoundTrees = 16` compaction limit is not exercised on natural Thingi10K inputs (max 9 rounds observed).
