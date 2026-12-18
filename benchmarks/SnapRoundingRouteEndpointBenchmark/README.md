# SnapRoundingRouteEndpointBenchmark

Procedural wall-time, allocation, and fast-hit benchmark for `SnapRounding2` (#2743):
1. Round-1 endpoint-only fast paths in `RouteAll` (`ka == kb` early exit before `QueryHotTree`, `qCount == 2` and `hitCount == 2` direct `[ka, kb]` chain construction, and guaranteed-endpoint `Meets`/`MeetsFilter`/`MeetsContactLong` skips).
2. $O(H \log H)$ deterministic integer midpoint partition in `BuildPixelNode` (`PartitionPixels`) with a `depth >= 32` `MergeSortPixels` fallback (replacing per-level $O(H \log^2 H)$ sorting in `IndexHot`, `IndexDeltaHot`, and `Restore`).

In-process mode compares `DisableRouteEndpointFastPathForTests = true` (which disables lever 1 while keeping lever 2 active) against the default fast path in interleaved order and verifies exact 64-bit FNV-1a output hash parity. Passing `-p:G3Assembly=<path/to/geometry3Sharp.dll>` loads a base `geometry3Sharp.dll` cleanly (falling back to `SnapRounding2.Apply` when the internal toggle is absent) so separate-assembly before/after runs compare identical cases and hashes.

## How to Run

```bash
dotnet run --project benchmarks/SnapRoundingRouteEndpointBenchmark/SnapRoundingRouteEndpointBenchmark.csproj -c Release
```

Against an external base `geometry3Sharp.dll`:

```bash
dotnet run --project benchmarks/SnapRoundingRouteEndpointBenchmark/SnapRoundingRouteEndpointBenchmark.csproj -c Release -p:G3Assembly=<path/to/base/geometry3Sharp.dll>
```

## Measured Results (Single Local Machine — Runner Confirmation Pending)

Command:

```bash
dotnet run --no-build --project benchmarks/SnapRoundingRouteEndpointBenchmark/SnapRoundingRouteEndpointBenchmark.csproj -c Release
```

- **Timing:** interleaved 7 repetitions per case, median wall-clock milliseconds (`Stopwatch`) on Linux x64 (.NET 10.0.15, Intel Xeon 2.30 GHz).
- **Allocation scope:** single-threaded managed bytes allocated per call via `GC.GetAllocatedBytesForCurrentThread()` (median KB across the 7 repetitions).

| Case | Toggle-Off ms | Fast ms | Wall Delta | Toggle-Off KB | Fast KB | Alloc Delta | Route Fast Hits | Output Hash |
|---|---:|---:|---:|---:|---:|---:|---:|---|
| `Proc_FineSliceContours_20k` | `127.35` | `110.69` | **`-13.1%`** | `46,888.9` | `44,701.2` | **`-4.7%`** | `20,000` | `A946C88BA712C8FF` (exact match) |
| `Proc_StackedRings_12k` | `57.07` | `50.40` | **`-11.7%`** | `25,364.2` | `24,051.6` | **`-5.2%`** | `12,000` | `C21D2C7EA86F6B74` (exact match) |
| `Proc_CrossingGrid_4k` | `55.93` | `55.34` | **`-1.0%`** | `24,151.4` | `24,134.5` | **`-0.1%`** | `214` | `104E971F4E70BFAF` (exact match) |

Separate-assembly before/after timings on the pushed head await confirmation on the GitHub runner A/B workflow against `origin/master`. For the 350-model Thingi10K exactness and parity audit (`0` defects, `5,530 / 5,530` bit-identical `SnapRounding2` calls), see [docs/perf/REAL_DATA_2D_THINGI10K.md](../../docs/perf/REAL_DATA_2D_THINGI10K.md) and issue #2743.

*Weak point:* In-process timings above come from one local machine and are sensitive to host noise; runner-confirmed cross-assembly timings at the pushed head are pending.
