# SweptVolumeBenchmark

Procedural parity and runtime baseline for `ExactMeshSweptVolume` (PR 1: exact translational swept volumes, `M ⊕ polyline`).

> **Scope note:** These are procedural canary and parity baselines only. The PR 1 translational real-data verdict (Thingi10K cutters and the Bagger 288 bucket-wheel translational hub trajectory) is pre-registered on issue #3083; PR 2 rotation stays gated separately.

## Command

```bash
dotnet build benchmarks/SweptVolumeBenchmark/SweptVolumeBenchmark.csproj -c Release -f net10.0
dotnet run --project benchmarks/SweptVolumeBenchmark -c Release -f net10.0 --no-build
```

Per case: one JIT warm-up followed by 3 interleaved rounds (reporting median wall time in ms) comparing:

1. **Naive sequential baseline:** segment-by-segment `ExactMeshSweptVolume` chained with `ExactMeshBoolean.Union`.
2. **Single arrangement (`BatchSegments = 0`):** one cancelled positive 2-cycle fed to `ExactMeshBoolean`.
3. **Batched merge tree (`BatchSegments = 4` or `16`):** chunked closed 2-cycles merged in a balanced binary tree.

Exit code is `1` if any result fails `NotCleanReason(result, true) == ""` (or pure touching contacts with `RoundingClean && IsWindingClosed`) or exceeds `1e-9` relative volume difference against the naive baseline.

## Measured (net10.0, Release, Linux VM, rounds=3, interleaved)

| case | tris | segs | batch | naive ms | single ms | batched ms | single/naive | batch/naive | cancel | vol relDiff | clean |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---|
| Box 8-seg zigzag | 12 | 8 | 4 | 45.9 | 7.6 | 18.0 | 6.02x | 2.55x | 22 | 0.00E+00 | PASS |
| Box 32-seg raster | 12 | 32 | 16 | 239.0 | 26.7 | 33.7 | 8.96x | 7.09x | 94 | 0.00E+00 | PASS |
| Cylinder24 12-seg slot+rev | 96 | 12 | 4 | 460.5 | 166.0 | 236.0 | 2.77x | 1.95x | 696 | 1.72E-16 | PASS |
| Cylinder24 32-seg raster | 96 | 32 | 16 | 933.7 | 420.0 | 406.6 | 2.22x | 2.30x | 1896 | 7.16E-16 | PASS |
| L-Bracket 16-seg loop | 20 | 16 | 4 | 70.4 | 7.5 | 19.7 | 9.39x | 3.58x | 88 | 0.00E+00 | PASS |

Direct unrounded subtraction vs. two-stage (`Stock - Cylinder24 12-seg zigzag`):

| mode | median ms | tris | volume | relDiff | clean |
|---|---:|---:|---:|---:|---|
| Two-stage sweep-then-subtract | 160.2 | 920 | 53.841115 | 0.00E+00 | PASS |
| Direct unrounded `ToExactMesh` | 161.6 | 920 | 53.841115 | 0.00E+00 | PASS |

## Local Real-Data Check (Issue #3083, Release, net10.0)

Run via `benchmarks/RealDataModulesThingi` (`sweep` module, zero mesh files committed):

| target | cases | verdicts | sweep ms (p50 / max) | oracle | notes |
|---|---:|---|---|---|---|
| `canary-cube` | 1 | ok (1/1) | 604 | exact vol `3.0` | `rounding_clean: true`, deterministic |
| Thingi10K (`--count 60 --max-tris 5000`) | 25 | ok (25/25) | 1790 / 4410 | 0 mismatches (1200 probes) | 0 defects, p50 `11.4k` cancelled pairs |
| `lignite-bucket-wheel` (23 segs, mine coords) | 1 | ok (1/1) | 1176 | 0 mismatches (64 probes) | `ToExactMesh` subtract `78 ms`, `vol_removed = 27848.66` |
