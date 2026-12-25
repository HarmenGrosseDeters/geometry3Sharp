# PathSectionBench

Verification, scaling, and real-data check runner for `gs.PathSection` (Issue #3923).

## Commands

```bash
dotnet build benchmarks/PathSectionBench/PathSectionBench.csproj -c Release

# 1. Cross-check 14 procedural scenes against the standalone exact Python Fraction judge:
dotnet run --project benchmarks/PathSectionBench/PathSectionBench.csproj -c Release --no-build -- \
    judge-procedural tools/PathSectionJudge/judge.py

# 2. Three-size scaling benchmark on 37-deg tilted terrain grids (~20k, ~80k, ~320k tris):
dotnet run --project benchmarks/PathSectionBench/PathSectionBench.csproj -c Release --no-build -- scaling

# 3. Real-data check on temporary USGS 3DEP DEM windows and public CC0/CC-BY Objaverse .glb models
#    (downloaded strictly outside the repository and deleted immediately afterwards):
python3 benchmarks/PathSectionBench/fetch_real_data.py --out <temp-dir> --usgs-count 100 --web-count 10
dotnet run --project benchmarks/PathSectionBench/PathSectionBench.csproj -c Release --no-build -- \
    real tools/PathSectionJudge/judge.py <temp-dir>
rm -rf <temp-dir>
```

## Expected-Time Model (`docs/qa/benchmark-rules.md`)

- Cold `Compute()` (includes `DMeshAABBTree3` build + vertex validation + traversal + exact clipping):
  `cold_expected_ms = (0.5 * N + 2.0 * K + 0.5 * C) / 1000`
- Warm `Compute()` (reusing cached `DMeshAABBTree3` on a new `Path`):
  `warm_expected_ms = (2.0 * K + 0.5 * C) / 1000`

## Measured Scaling (4 logical cores, .NET 10.0.15, 37-deg tilted grids, K = 20 zigzag)

Before vs after adding the zero-allocation `g3.DoubleWord` middle filter in `ComputeOrientRatioFast` before the `BigInteger` fallback:

| Triangles `N` | Output segs | Cold before | Cold after | Cold expected | Cold factor | Warm before (alloc) | Warm after (alloc) | Warm expected | Warm factor |
|---|---|---|---|---|---|---|---|---|---|
| 20,000 | 986 | 44.73 ms | 32.95 ms | 11.03 ms | 2.99 | 8.53 ms (930 KB) | 6.22 ms (252 KB) | 1.03 ms | 6.06 |
| 80,000 | 1,952 | 68.77 ms | 56.44 ms | 41.99 ms | 1.34 | 18.97 ms (2,563 KB) | 17.87 ms (439 KB) | 1.99 ms | 8.97 |
| 320,000 | 3,884 | 200.50 ms | 187.50 ms | 163.92 ms | 1.14 | 20.10 ms (6,046 KB) | 13.62 ms (814 KB) | 3.92 ms | 3.47 |

## Measured Real-Data Check (Issue #3923, verified 100% by `tools/PathSectionJudge/judge.py`)

- **5-case pilot** (1 procedural canary + 3 USGS 3DEP Rockies windows + 1 Objaverse CC BY 4.0 `.glb`): **5/5 passed, 0 violations, 0.0% wasted**.
- **100 public USGS 3DEP 1/3-arc-second windows** (20 CONUS regions, 80×80 nodes = 12,482 tris each, 50% UTM 10 m / 50% raw geographic, 25% whole-metre rounded, 2 paths per window = 200 exact-judge checks): **100/100 passed, 0 violations**, total cold `1,219.8 ms` vs expected `650.5 ms` (**aggregate factor 1.88, median factor 1.24**, max cold `84.41 ms`, median warm `1.33 ms`).
- **10 public Objaverse `.glb` models** (CC BY 4.0 / CC0 1.0, 1–22 mesh parts, 380–30,438 tris, 2 paths per model = 20 exact-judge checks): **10/10 passed, 0 violations**, total cold `211.7 ms` vs expected `63.2 ms` (**aggregate factor 3.35, median factor 3.47**, max cold `54.74 ms`).
- **Shared points carry one number** (later change): 10 real cases (6 windows, 4 web models) pass the judge with the equality rule; the 100-window figures above are from the version before it. Rerun with the manual workflow `path-section-realdata.yml`.
- All temporary real-data downloads were stored outside the repository and deleted immediately after verification.
