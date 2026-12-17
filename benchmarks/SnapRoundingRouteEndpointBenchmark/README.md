# SnapRoundingRouteEndpointBenchmark

Procedural before/after wall-time, allocation, and fast-hit benchmark for `SnapRounding2` (#2743):
1. Round-1 endpoint-only fast paths in `RouteAll` (`ka == kb` early exit before `QueryHotTree`, `qCount == 2` and `hitCount == 2` direct `[ka, kb]` chain construction, and guaranteed-endpoint `Meets`/`MeetsFilter`/`MeetsContactLong` skips).
2. $O(H \log H)$ deterministic integer midpoint partition in `BuildPixelNode` (`PartitionPixels`) with a `depth >= 32` `MergeSortPixels` fallback (replacing per-level $O(H \log^2 H)$ sorting in `IndexHot`, `IndexDeltaHot`, and `Restore`).

In-process mode compares `DisableRouteEndpointFastPathForTests = true` (which disables lever 1 while keeping lever 2 active) against the default fast path in interleaved order and verifies exact 64-bit FNV-1a output hash parity. For the combined `origin/master` (`ae860b86`) before/after comparison covering both levers, see the BenchmarkDotNet table below.

## How to Run

```bash
dotnet run --project benchmarks/SnapRoundingRouteEndpointBenchmark/SnapRoundingRouteEndpointBenchmark.csproj -c Release
```

## Measured Results (Linux x64, .NET 10.0.15, Intel Xeon 2.30 GHz, single local machine)

### In-Process RouteAll Fast-Path Toggle (`DisableRouteEndpointFastPathForTests = true` vs `false`)

Command:

```bash
dotnet run --no-build --project benchmarks/SnapRoundingRouteEndpointBenchmark/SnapRoundingRouteEndpointBenchmark.csproj -c Release
```

- **Timing:** interleaved 7 repetitions per case, median wall-clock milliseconds (`Stopwatch`).
- **Allocation scope:** single-threaded managed bytes allocated per call via `GC.GetAllocatedBytesForCurrentThread()` (median KB across the 7 repetitions).

| Case | Toggle-Off ms | Fast ms | Wall Delta | Toggle-Off KB | Fast KB | Alloc Delta | Route Fast Hits | Output Hash |
|---|---:|---:|---:|---:|---:|---:|---:|---|
| `Proc_FineSliceContours_20k` | `127.35` | `110.69` | **`-13.1%`** | `46,888.9` | `44,701.2` | **`-4.7%`** | `20,000` | `A946C88BA712C8FF` (exact match) |
| `Proc_StackedRings_12k` | `57.07` | `50.40` | **`-11.7%`** | `25,364.2` | `24,051.6` | **`-5.2%`** | `12,000` | `C21D2C7EA86F6B74` (exact match) |
| `Proc_CrossingGrid_4k` | `55.93` | `55.34` | **`-1.0%`** | `24,151.4` | `24,134.5` | **`-0.1%`** | `214` | `104E971F4E70BFAF` (exact match) |

### Combined Both Levers vs `origin/master` (`ae860b86`, BenchmarkDotNet v0.14.0 `[MemoryDiagnoser]`)

Measured on an idle machine using an external local two-assembly BenchmarkDotNet harness compiling `origin/master` (`ae860b86`) alongside this branch on Thingi10K slice/silhouette cases and the procedural fixtures (`IterationCount=6`, `WarmupCount=2`, `LaunchCount=1`, `17/17` bit-identical):

| Bucket | `origin/master` (`ae860b86`) | Branch | Ratio (`± SD`) | Allocated (`Master -> Branch`, Ratio) |
|---|---:|---:|---:|---|
| `RealSlices_6` | `938.64 ms` | `708.92 ms` | **`0.76 ± 0.02` (`-24.5%`)** | `272,409 -> 251,889 KB` (**`0.92`**) |
| `RealSilhouettes_7` | `1,646.41 ms` | `1,480.72 ms` | **`0.90 ± 0.03` (`-10.1%`)** | `385,933 -> 379,954 KB` (`0.98`) |
| `RealSuite_13` | `2,549.27 ms` | `2,242.69 ms` | **`0.88 ± 0.04` (`-12.0%`)** | `658,371 -> 631,859 KB` (`0.96`) |
| `Proc_StackedRings_12k` | `78.55 ms` | `64.20 ms` | **`0.82 ± 0.02` (`-18.3%`)** | `25,552 -> 24,052 KB` (**`0.94`**) |
| `Proc_CrossingGrid_4k` | `70.08 ms` | `59.39 ms` | **`0.85 ± 0.05` (`-15.3%`)** | `24,334 -> 24,135 KB` (`0.99`) |
| `Canary` (`SteppedHollowTower`) | `274.2 us` | `286.0 us` | `1.04 ± 0.02` | `135.42 -> 132.29 KB` (`0.98`) |

For the full 350-model Thingi10K A/B (`5,530 / 5,530` bit-identical calls, `-12.60%` total wall time), see [docs/perf/REAL_DATA_2D_THINGI10K.md](../../docs/perf/REAL_DATA_2D_THINGI10K.md) and issue #2743.

*Weak point:* All timings come from one local machine.
