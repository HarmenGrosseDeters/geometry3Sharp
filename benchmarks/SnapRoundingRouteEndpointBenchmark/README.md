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

## Deterministic Verification (Runner A/B Pending)

Command:

```bash
dotnet run --no-build --project benchmarks/SnapRoundingRouteEndpointBenchmark/SnapRoundingRouteEndpointBenchmark.csproj -c Release
```

Exact 64-bit FNV-1a output hash parity (verified against both `DisableRouteEndpointFastPathForTests = true` and an external `origin/master` `ae860b86` `geometry3Sharp.dll` via `-p:G3Assembly=...` on `b62a62a7`):

| Case | Route Fast Hits | Output Hash |
|---|---:|---|
| `Proc_FineSliceContours_20k` | `20,000` | `A946C88BA712C8FF` (exact match) |
| `Proc_StackedRings_12k` | `12,000` | `C21D2C7EA86F6B74` (exact match) |
| `Proc_CrossingGrid_4k` | `214` | `104E971F4E70BFAF` (exact match) |

Wall-time and allocation timings are intentionally omitted until confirmed by a GitHub runner A/B workflow against `origin/master`. For the 350-model Thingi10K exactness and parity audit (`0` defects, `5,530 / 5,530` bit-identical `SnapRounding2` calls), see [docs/internal/perf/REAL_DATA_2D_THINGI10K.md](https://github.com/HarmenGrosseDeters/geometry3Sharp/blob/f30fc4b172493fbbe0a9ee4e6cbbd556a96aa0eb/docs/internal/perf/REAL_DATA_2D_THINGI10K.md) and issue #2743.

*Weak point:* No runner-confirmed timing numbers exist yet on this head; only deterministic fast-hit counts and output hash parity are reported here.
