# Lignite Surface Change Radar (`SurfaceChangeRadar`, #3133)

> **Status:** Demo-only feature (zero changes in `math/` or `mesh_ops/`).
> **Pre-registration:** #3133 (locked before running real-data measurements).
> **API:** `demos/LigniteDesktop/SurfaceChangeRadar.cs`

## 1. Purpose & Data Caveat

`SurfaceChangeRadar` compares two aligned elevation rasters (`EpochB - EpochA`) over a mine block, masks vegetation and buildings using an **independent** height-above-ground layer, classifies each cell (`Masked`, `Stable`, `Cut`, `Fill`), computes exact sorted-sample robust statistics on known-stable ground, and integrates cut/fill volumes with Neumaier compensated summation.

**Important NRW data caveat (checked on `opengeodata.nrw.de/produkte/geobasis/hm/index.json`):** NRW does **not** publish a 2025 bare-earth `DGM1` for Hambach (`327_5642`). Only `DGM1 2022` (bare earth lidar), `DOM1 2022` (surface lidar), `nDOM50 2023` (image-matched surface minus 2022 DGM1), and `bDOM50 2025` (image-matched **surface** model) exist. We therefore **never** mask with `bDOM50_2025 - DGM1_2022` (which would circularly erase real 2022→2025 dump fills), and instead compare:
- **Primary mask:** `DOM1_2022 - DGM1_2022 > 1.0 m` (2022-only lidar canopy/building mask).
- **Secondary mask:** `nDOM50_2023 > 1.0 m` (2023 image-matched `bDOM - DGM1`).

## 2. Method

- **Known-stable ground mask:** `EpochA` central-difference slope `<= 5°`, `>= 50 m` inside the block edge, unmasked by vegetation/buildings, and passing the caller's `excludeFromStableMask` callback (in the `#3133` Hambach test, this excludes the 2022-only pit depression + `100 m` rim buffer).
- **Robust statistics (`RadarRobustStats`):** exact sorted arrays (deterministic, serial) yielding `Median`, `MAD` (`1.4826 * median(|dz - median|)`), `P5`, `P95`, `P95Abs`, and `ShareWithinNoiseBand` (`±0.7 m`).
- **Threshold:** `tau = max(MinNoiseM, StableGroundStats.P95Abs)` (derived strictly from known-stable ground; throws loudly if 0 stable cells exist and no `FixedThresholdM` is given). Fixed `±0.7 m` volume totals are reported side-by-side. No silent bias subtraction.
- **Pre-registered masking pass line (#3133):** `P95Abs < 1.5 m` (`PassMaxP95AbsM`), `|Median| <= 0.25 m` (`PassMaxAbsMedianM`), and `ShareWithin070M >= 75.0%` (`PassMinShareWithinNoise`). Secondary `Partial` bound: `P95Abs < 3.0 m` (`PartialMaxP95AbsM`) when `|Median|` passes.

## 3. Real-Data Results (Hambach `10×10 km`, `cellM = 10 m`)

Command: `G3_REAL_TERRAIN=1 G3_EPOCH_DIR=<epochs> dotnet test tests/geometry3Sharp.Tests/geometry3Sharp.Tests.csproj -c Release -f net10.0 --no-restore --filter "FullyQualifiedName~SurfaceChangeRadarTests" --logger "console;verbosity=detailed"`

| Mask | Valid cells | Masked | Stable `n` | Median | MAD σ | `p5` | `p95` | `p95\|dz\|` | Within `±0.70 m` | `tau` | Cut (`M m³`) | Fill (`M m³`) | Net (`M m³`) | Fixed `±0.70 m` Cut / Fill (`M m³`) | Verdict (`#3133`) |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---|
| Unmasked (slope-only) | `1,000,000` | `0.0%` | `415,944` | `0.083 m` | `0.214 m` | `-0.469 m` | `+10.505 m` | `16.417 m` | `77.6%` | `16.417 m` | `234.2` | `207.2` | `-27.0` | `268.1 / 294.5` | `PARTIAL` |
| `DOM1_2022 - DGM1_2022 > 1.0 m` (primary) | `830,086` | `17.0%` | `327,669` | `0.047 m` | `0.167 m` | `-0.675 m` | `+1.092 m` | `3.565 m` | `88.6%` | `3.565 m` | `257.7` | `207.6` | `-50.1` | `263.1 / 215.0` | `PARTIAL` |
| `nDOM50_2023 > 1.0 m` (secondary) | `757,289` | `24.3%` | `301,164` | `0.044 m` | `0.162 m` | `-0.749 m` | `+0.685 m` | `2.408 m` | `89.9%` | `2.408 m` | `259.3` | `63.8` | `-195.5` | `263.5 / 67.4` | `PARTIAL` |

Runtimes (1,000,000 cells, single-threaded deterministic): `989 ms` (unmasked), `926 ms` (primary), `606 ms` (secondary).

### Key findings
- **Mask effectiveness:** `DOM1_2022 - DGM1_2022 > 1.0 m` cut the `p95` upper tail by **9.6×** (`+10.505 m -> +1.092 m`), raised `within ±0.70 m` from `77.6%` to `88.6%`, lowered `|Median|` to `0.047 m`, and removed `79.5 M m³` of false canopy/building fill from the fixed `±0.70 m` band (`294.5 -> 215.0 M m³`).
- **Pre-registered verdict stays `PARTIAL` (honest miss on `p95|dz| < 1.5 m`):** `p95|dz|` dropped `16.417 m -> 3.565 m` (primary) and `2.408 m` (secondary), still above the `1.5 m` pass bar. Because `p5` and `p95` are both inside `±3.565 m` (`-0.675 m` / `+1.092 m` primary; `-0.749 m` / `+0.685 m` secondary) while `p95|dz|` exceeds both, the remaining `>= 5%` outliers are necessarily two-sided (combined bare-earth changes/new structures outside the 2022 pit mask).
- **Why `nDOM50_2023` is unsuitable as a 2022→2025 mask:** `Fill` dropped from `207.6 M m³` to `63.8 M m³` because the 2023 image-matching layer already contains 2022→2023 dump fills and masks out `143.8 M m³` of real fill.

