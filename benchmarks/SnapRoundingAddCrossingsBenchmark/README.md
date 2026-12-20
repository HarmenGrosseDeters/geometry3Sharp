# SnapRoundingAddCrossingsBenchmark

Procedural before/after wall-time, allocation, and work-count benchmark for `SnapRounding2` (#2880):
1. Zero-allocation `DecomposeLong` + `SnapGrid.Pixel` fast path in the `SnapRounding2` constructor (`PixelOfInput`).
2. Shared-endpoint guard in `TestCrossingPair` (skipping pairs sharing an input endpoint that would trigger exact `BigInteger` `Orient` fallbacks).
3. Packed `SegBox[]` deterministic 2D segment BVH in `AddCrossings` (`m > 64`), replacing the 1D axis sweep.

Every run compares the default fast path against `DisableFastAddCrossingsForTests = true` (which disables the #2880 constructor `DecomposeLong`/`SnapGrid.Pixel` path, shared-endpoint guard, and 2D segment BVH in-process on the current assembly) in interleaved order and verifies exact 64-bit FNV-1a output hash parity. For the true separate-assembly `origin/master` BenchmarkDotNet comparison, see issue #2880.

## How to Run

```bash
dotnet run --project benchmarks/SnapRoundingAddCrossingsBenchmark/SnapRoundingAddCrossingsBenchmark.csproj -c Release
```

## Measured Results (Linux x64, .NET 10.0.15, Intel Xeon 2.30 GHz, single local machine)

Command:

```bash
dotnet run --no-build --project benchmarks/SnapRoundingAddCrossingsBenchmark/SnapRoundingAddCrossingsBenchmark.csproj -c Release
```

- **Timing:** interleaved 7 repetitions per case, median wall-clock milliseconds (`Stopwatch`).
- **Allocation scope:** single-threaded managed bytes allocated per call via `GC.GetAllocatedBytesForCurrentThread()` (median KB across the 7 repetitions).

| Case | Baseline ms | Fast ms | Wall Delta | Base KB | Fast KB | Alloc Delta | Box Tests (Base -> Fast) | Shared-Endpoint Skips | Output Hash |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---|
| `Proc_StackedRings_12k` | `194.62` | `96.20` | **`-50.6%`** | `31,095.3` | `25,535.6` | **`-17.9%`** | `463,600 -> 42,039` (`11.0x`) | `12,000` | `C21D2C7EA86F6B74` (exact match) |
| `Proc_CrossingGrid_4k` | `183.30` | `114.05` | **`-37.8%`** | `33,575.2` | `31,243.5` | **`-6.9%`** | `350,000 -> 21,856` (`16.0x`) | `3,200` | `104E971F4E70BFAF` (exact match) |
| `Proc_StarAndChords_400` | `198.81` | `192.47` | **`-3.2%`** | `32,294.4` | `28,062.3` | **`-13.1%`** | `69,386 -> 72,810` | `64,620` | `BA8642465CD9627C` (exact match) |

For the local Thingi10K 350-model corpus A/B (`5,530 / 5,530` bit-identical calls) and BenchmarkDotNet `[MemoryDiagnoser]` real-data measurements against `origin/master`, see issue #2880.

*Weak point:* All timings come from one local machine.
