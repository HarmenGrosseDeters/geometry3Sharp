# MeshMiteredOffsetInwardCaps Benchmark (#1806 Option C)

Measures `MeshMiteredOffset` (`Mode = Inward`, `Distance = 0.05`) on procedural non-convex solids with sharp locally convex needle protrusions where `UsedConvexInset = false` (Option A cannot fire), comparing Option C local convex-cap hollow-shell replacement (`InwardCapsEnabled = true`, default) against the general prism path (`InwardCapsEnabled = false` and unmodified `origin/master`).

## Commands

In-process 3-repeat interleaved A/B:
```bash
dotnet run -c Release --project benchmarks/MeshMiteredOffsetInwardCaps/MeshMiteredOffsetInwardCaps.csproj -- --repeats 3
```

Default-only mode (for cross-build comparison against `origin/master`):
```bash
dotnet run -c Release --project benchmarks/MeshMiteredOffsetInwardCaps/MeshMiteredOffsetInwardCaps.csproj -- --default-only --repeats 3
```

## Measured Results (`net10.0` Release, Linux x64, 2 vCPUs)

### Interleaved cross-build comparison vs. unmodified `origin/master` (`0e84a277`, 3 alternating rounds per case)

| Case | `master` pieces | Branch pieces | Piece ratio | `master` median | Branch median | Speedup | Volume relDiff | Clean |
|---|---:|---:|---:|---:|---:|---:|---:|:---:|
| `flanged_16` | 55,362 | 18,038 | 3.07× | 1,543.0 ms | 1,176.4 ms | 1.31× | 5.0e-10 | clean |
| `flanged_24` | 169,528 | 26,424 | 6.42× | 6,487.3 ms | 2,157.7 ms | 3.01× | 2.0e-09 | clean |
| `flanged_32` | 387,086 | 34,368 | **11.26×** | 14,254.0 ms | 3,139.2 ms | **4.54×** | 2.7e-09 | clean |
| `two_needles_24` | 338,576 | 50,798 | 6.67× | 10,362.3 ms | 4,138.7 ms | 2.50× | 1.8e-09 | clean |
| `sphere_needle_24` | 193,188 | 49,096 | 3.93× | 7,804.9 ms | 3,561.5 ms | 2.19× | 1.1e-09 | clean |
| `blunt_control_32` | 14,602 | 14,602 | 1.00× | 790.6 ms | 904.2 ms | 0.87×* | 0.00 | clean |

\*Fresh-process `--repeats 1` timings include process-level JIT jitter on sub-second cases; in-process JIT-warmed interleaved A/B below measures `blunt_control_32` at `417.0 ms` (OFF) vs `363.6 ms` (ON, bit-identical).

### In-process JIT-warmed interleaved A/B (`--repeats 3`, includes 48/64-slice linear scaling)

| Case | OFF pieces | ON pieces | Piece ratio | OFF median | ON median | Speedup | Volume relDiff | Clean |
|---|---:|---:|---:|---:|---:|---:|---:|:---:|
| `flanged_16` | 55,362 | 18,038 | 3.07× | 1,419.0 ms | 898.6 ms | 1.58× | 5.00e-10 | clean |
| `flanged_24` | 169,528 | 26,424 | 6.42× | 5,752.0 ms | 1,232.6 ms | 4.67× | 2.03e-09 | clean |
| `flanged_32` | 387,086 | 34,368 | **11.26×** | 13,695.9 ms | 2,303.8 ms | **5.94×** | 2.71e-09 | clean |
| `flanged_48` | *(O(n³))* | 51,820 | — | — | 3,089.4 ms | — | — | clean |
| `flanged_64` | *(O(n³))* | 67,000 | — | — | 3,637.2 ms | — | — | clean |
| `two_needles_24` | 338,576 | 50,798 | 6.67× | 9,530.6 ms | 2,936.3 ms | 3.25× | 1.80e-09 | clean |
| `sphere_needle_24` | 193,188 | 49,096 | 3.93× | 8,131.2 ms | 2,536.7 ms | 3.21× | 1.11e-09 | clean |
| `blunt_control_32` | 14,602 | 14,602 | 1.00× | 417.0 ms | 363.6 ms | 1.15× | 0.00 | clean |
