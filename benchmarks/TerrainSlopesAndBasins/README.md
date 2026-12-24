# TerrainSlopesAndBasins

Independent real-data benchmark for `gs.TerrainBasins` and `gs.TerrainSlopeDesign` (Group C of tracking issue [#3423](https://github.com/HarmenGrosseDeters/geometry3Sharp/issues/3423), G2).

## Data Source, License & Pinned Sample

- **Open elevation dataset:** Geobasis NRW Digitales Geländemodell 1 m (`DGM1`, single 1 km² GeoTIFF tiles, `https://www.opengeodata.nrw.de/produkte/geobasis/hm/dgm1_tiff/dgm1_tiff/index.json`).
- **License:** **Datenlizenz Deutschland – Zero – Version 2.0** (`dl-de/zero-2-0`, `https://www.govdata.de/dl-de/zero-2-0`). No elevation tiles or geometry are committed, and no places, sites, or companies are named.
- **Pinned catalog & per-tile hashes (`results/sample_manifest.json`):**
  - `plan` auto-downloads `index.json` into an empty directory and enforces `catalog_count == 35,860` and sorted-names SHA-256 `9ff35dc6dccdd20a78751b0b44fe29f848a8c47980288f7d96d4abf7c97db5ed` (failing fast if the upstream survey catalog shifts, unless `--allow-live-catalog` is explicitly passed).
  - `fetch` and `run` verify the SHA-256 of every real GeoTIFF tile (`125` tiles total) against `results/sample_manifest.json` and abort on any mismatch.
- **Seed & splits (`SEED_TERRAIN = 2026122403`, deterministic SplitMix64 shuffle of the sorted `35,860`-tile catalog):**
  - `pilot`: `10` random tiles (`idx 0..9`, kept separate from unseen results).
  - `main`: `100` unseen random tiles (`idx 10..109`) drawn uniformly over the entire catalog.
  - `stress` (`20` flat / equal-height & raw-UTM stress cases, `idx 110..129`):
    - `10` additional unseen tiles quantized to `0.25 m` elevation steps (`quantized_flat`, producing large connected flat plateaus and multi-way equal-height saddles),
    - `5` additional unseen tiles evaluated with `LocalFrame = false` directly in raw UTM coordinates (`raw_utm`),
    - `5` procedural flat / equal-height stress TINs (`syn_flat_sheet`, `syn_terraced_bowl`, `syn_triple_equal_saddle`, `syn_flat_rim_shelf`, `syn_stepped_plateau`).
- **TIN patch:** From each `1000 x 1000` tile, `run_terrain.py` deterministically extracts a nodata-free `81 x 81` vertex (`80 x 80 m`, `12,800` triangles, 1 m spacing) TIN patch in UTM coordinates.

## Scenarios Tested Per Tile

1. `basins` — `gs.TerrainBasins` (`UpAxis = TerrainUpAxis.Z`) on the full `12,800`-triangle patch.
2. `cut_pad` — `gs.TerrainSlopeDesign` (`Direction = Cut`, closed `20 x 20 m` interior pad, `Side = Outside`, `z_toe = z_min_pad - 3.0 m`, `SlopeSpec.Ratio(1.5)`, `Tolerance = 0.05`, `BuildComposite = true`, `LocalFrame = true` except `raw_utm`).
3. `fill_pad` — `gs.TerrainSlopeDesign` (`Direction = Fill`, closed `20 x 20 m` interior pad, `Side = Outside`, `z_toe = z_max_pad + 3.0 m`, `SlopeSpec.Ratio(2.0)`, `Tolerance = 0.05`, `BuildComposite = true`).
4. `auto_open` — `gs.TerrainSlopeDesign` (`Direction = Auto`, open 3-segment `24 m` zigzag polyline across the patch center, `Side = Left`, `z_toe = z_median_toe`, `SlopeSpec.Ratio(1.5)`, `Tolerance = 0.05`, `BuildComposite = true`).

## Independent Judge (Zero `geometry3Sharp` Code, Zero GPL)

`Program.cs` only reads raw `G3TB` binary TINs, invokes `TerrainBasins` or `TerrainSlopeDesign`, and exports raw outputs. Every verdict comes from the independent C++17 Boost-1.0 binary (`judge_terrain.cpp`) and `run_terrain.py`:

- **Basins (`TerrainBasins`) independent judge:** Independent sublevel-set flood-fill / union-find merge tree on the raw TIN graph with BFS flat-region grouping and open boundary outlets, plus 80-bit (`long double`) exact closed-form per-triangle water volume and area integration at `SpillLevel` and `50%` depth for every closed depression (`Depth > 0`). Checks exact `LeafCount`, exact closed-node and closed-leaf counts, exact `(MinHeight, Level, SpillLevel)` multiset equality (`max_spill_err == 0.0`), and relative volume/area error `<= 1e-9` (abs `<= 1e-12`).
- **Slopes (`TerrainSlopeDesign`) independent judge (`judge_terrain slope` receives `<spec.json>`):**
  1. **Slope angle (registered limit restored):** Exact 80-bit normal gradient `rise/run <= s_spec * (1 + 1e-6)` and upward orientation (`nz > 0`) on every triangle of `SlopeRegion`.
  2. **Non-empty region & catch lines:** Refuses empty `SlopeRegion` (`reg_n_tris == 0`) or empty `CatchLines` (`n_catch_pts == 0`) whenever earthwork is ordered or moved (`oracle_total > 0.01` or `ref_total > 0.01`).
  3. **Registered toe support on `SlopeRegion` & catch line on terrain:** Samples every toe vertex plus 3 interior points per toe segment; every active sample (`|z_toe - z_terrain| > 1e-3` in the active direction) must be supported by `SlopeRegion` within `UsedToeLowering + Tolerance + 1e-3`. Independent 2D BVH barycentric terrain lookup checks every catch-line vertex (`|z_catch - z_terrain(x, y)| <= max(1e-3, Tolerance)`) and `UsedToeLowering <= Tolerance + 1e-6`.
  4. **Ordered-surface agreement (ordered toe, side, direction, ratio):** Evaluates the independent ordered cone-envelope surface on a `0.25 m` cell-center grid restricted to the ordered side and 8-connected to the toe, verifying `oracle_wrong_side_vol <= max(0.05, 0.005 * oracle_total)`, `oracle_p99_z_err <= max(2 * Tolerance, 0.10)`, `oracle_max_z_err <= max(4 * Tolerance, 0.25)` (for `d_toe > 0.02 m`), and `oracle_l1_vol_diff <= max(0.25, 0.05 * oracle_total)`.
  5. **Height-field & composite shape:** All coordinates finite, every `Composite` triangle strictly upward-oriented in XY (`orient2d > 0`), zero XY-overlapping triangle pairs (independent 2D BVH + exact 2D polygon intersection area check), and exact XY area & bounding-box preservation (`area2d_rel_err <= 1e-5`).
  6. **Independent cut & fill volume calculation:** Independent exact 2D Sutherland–Hodgman polygon-clipping overlay between every `Composite` triangle and every overlapping `Terrain` triangle via 2D BVH, splitting each convex intersection polygon along `z_comp - z_orig = 0` and integrating cut and fill analytically in 80-bit `long double` (`rel_tol = 1e-3`, `abs_tol = 1e-3 m^3`), plus `sum(Pieces.Volume) == CutVolume + FillVolume`.
  7. **Independent `NoDaylight` verification (`judge_terrain check_daylight`):** Every `Status == NoDaylight` refusal runs the independent ordered cone-envelope connected-component check to verify whether the ordered surface geometrically reaches the patch boundary (`oracle_reaches_boundary`).
- **Verdict classes (all stay in denominator; `not_judged` is its own class):** `timeout` (`60 s`), `crash`, `not_judged` (tile/nodata failure, missing/malformed judge key, overlay area mismatch, `120 s` judge limit), `refused` (`Compute() == false`, `Status != Success`, or `IsComplete == false`), `wrong_basins`, `wrong_slope_angle`, `wrong_toe_or_catch`, `wrong_volume`, `wrong_shape`, `right`.

## Provenance & Judge Change History

The initial `82a3ffdb` run (on `master` `f30fc4b1`) had loosened the slope-angle limit from the registered `1 + 1e-6` to `1 + 1e-5` without documentation, omitted the registered toe-support check on `SlopeRegion`, and did not pass `<spec.json>` to `judge_terrain slope` or verify `NoDaylight` refusals geometrically. Following review `#3820`, all of these were fixed, pre-registered on [#3423](https://github.com/HarmenGrosseDeters/geometry3Sharp/issues/3423#issuecomment-8047087881), and **all `520` runs (`pilot` `40` + `main` `400` + `stress` `80`) were re-measured cleanly on one single commit** on merged `origin/master` `9ca7df4d`:

- `origin/master` measured: `9ca7df4d` (clean merge commit `8eb24800`)
- `library_commit`: `3f7f7a8395487de39923eabf158ae1e33085f067`
- `harness_sha256`: `77119caa21503daccb4cdf0e9d2b9f793e8fe0f104991993b32261c6b92b90ff`
- `driver_sha256`: `50b8783d05c3834c0c2a6ff52cb08b583925795f9a2785b187b7c93634e360ea`
- `judge_cpp_sha256`: `726ac1d87e013e2fc3d586b1517238dfdff75fe1f6d6db75358ff1fbd4b93474`
- `library_dll_sha256`: `c14e801fea5053fbdbbffb97f6d882246204cf512789de380f9dac2d8e0e1c70`

All `520` sanitized result rows (no geometry, no local paths) are published in:
- `results/rows_pilot.jsonl` (`40` rows)
- `results/rows_main.jsonl` (`400` rows)
- `results/rows_stress.jsonl` (`80` rows)
- `results/sample_manifest.json` (`35,860`-entry catalog hash, `125` tile SHA-256 hashes, `130` planned cases)

## Selfcheck, Canaries & Mutants

- `selfcheck` passes C++ selftest (80-bit triangle volume vs fine quadrature, 2D overlay linear cut/fill split with untouched `d == 0` area check, 2D triangle overlap, terraced bowl merge tree, malformed terrain index rejection, steep tiny-area needle rejection, and ordered-surface analytical cut-pad + boundary-exit checks), basins canary (`21 x 21` double-bowl + flat bottom: `0.0` spill/vol/area error), `3/3` slope canaries, `2/2` `check_daylight` canaries (`False` daylighting, `True` boundary-exit), and **`24/24` planted wrong results (`P01`–`P24`)** through the real `judge_terrain` binary:
  - `P01`–`P05`: basin leaf count, closed count, spill height, volume, area.
  - `P06`–`P14`: steep triangle, inverted triangle, catch line lifted `+1 m`, cut volume `+15%`, piece-volume mismatch, XY-overlapping composite, interior crack, NaN coord, empty composite.
  - `P15`–`P24` (on an `81 x 81` smooth hill, matching every row of review `#3820`'s wrong-result table plus the restored `1 + 1e-6` limit): nothing built (`P15`), toe shifted `6 m` (`P16`), toe `+2 m` higher (`P17`), wrong side on `cut_pad` (`P18`) and `auto_open` (`P19`), one toe point dropped (`P20`), slope `3x` flatter (`P21`), catch line missing (`P22`), slope region missing (`P23`), and a triangle at `1 + 5e-6` of specified gradient (`P24`).
- Unit tests (`python3 -W default -m unittest benchmarks/TerrainSlopesAndBasins/test_run_terrain.py -v`): `6/6` passed (zero warnings).
- Hand-applied C++ judge mutants (`M1` loosen `1e-6` to `1e-5`, `M2` disable `toe_missing_on_region`, `M3` disable `max_toe_region_err`, `M4` disable `oracle_wrong_side_vol`, `M5` disable `oracle_p99_z_err`, `M6` disable `oracle_reaches_boundary`): `6/6` killed by `test_run_terrain.py`.

## Results (`3f7f7a83` on `origin/master` `9ca7df4d`)

Zero silent wrong answers across all `520` runs (`0` wrong basins, `0` wrong angles, `0` wrong toes/catch lines, `0` wrong volumes, `0` wrong shapes, `0` timeouts, `0` crashes, `0` `not_judged`, `0` runs `> 20 s`).

### Pilot (`10` Tiles, `40` Runs — Excluded from Unseen Tables)

| Mode | Right | 95% Wilson CI | Refused | Wrong | Med ms | Slowest ms |
|---|---:|---|---:|---:|---:|---:|
| `basins` | **10/10 (100.0%)** | [72.2%, 100.0%] | 0 | 0 | 77.9 | 83.5 |
| `cut_pad` | **9/10 (90.0%)** | [59.6%, 98.2%] | 1 | 0 | 1,215.9 | 3,327.1 |
| `fill_pad` | **9/10 (90.0%)** | [59.6%, 98.2%] | 1 | 0 | 1,749.0 | 3,266.5 |
| `auto_open` | **10/10 (100.0%)** | [72.2%, 100.0%] | 0 | 0 | 803.4 | 1,365.1 |

(`pilot` `basins`: `2,145` closed nodes, `0.0` spill/vol/area error; `pilot` slopes: `max_slope_ratio = 0.9999990`, `max_toe_err = 3.93e-6 m`, `oracle_max_z_err = 0.0249 m`, `oracle_wrong_side_vol = 2.56e-10 m^3`; `2/2` `NoDaylight` verified `oracle_reaches_boundary = True`. No harness or judge changes were made after this pilot.)

### Unseen Main (`100` Random NRW DGM1 Tiles, `400` Runs)

| Mode | Right | 95% Wilson CI | Refused | W.Basin | W.Angle | W.Catch | W.Vol | W.Shape | TO | Crash | NJ | Med ms | Slowest ms |
|---|---:|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| `basins` | **100/100 (100.0%)** | [96.3%, 100.0%] | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 78.1 | 97.1 |
| `cut_pad` | **95/100 (95.0%)** | [88.8%, 97.8%] | 5 | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 1,253.3 | 3,998.4 |
| `fill_pad` | **90/100 (90.0%)** | [82.6%, 94.5%] | 10 | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 1,505.1 | 4,527.0 |
| `auto_open` | **89/100 (89.0%)** | [81.4%, 93.7%] | 11 | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 830.0 | 1,640.9 |

**Verified accuracy across all `right` unseen runs (`100` basins + `274` slopes):**
- `basins` (`21,203` closed nodes, `18,283` closed leaves, `90,010` multi-vertex flats up to `376` vertices): `max_spill_err = 0.00e+00`, `max_vol_rel = 2.07e-15`, `max_area_rel = 1.32e-15`.
- `cut_pad` (`95` right): `max_slope_ratio = 0.9999991`, `max_toe_err = 9.27e-07 m`, `max_catch_err = 1.14e-13 m`, `oracle_max_z_err = 0.0311 m`, `oracle_p99_z_err = 0.0111 m`, `oracle_wrong_side_vol = 0.00e+00`, `max_cut_rel = 6.48e-15`, `max_area2d_rel = 6.94e-19`.
- `fill_pad` (`90` right): `max_slope_ratio = 0.9999991`, `max_toe_err = 3.81e-05 m`, `max_catch_err = 1.14e-13 m`, `oracle_max_z_err = 0.0299 m`, `oracle_p99_z_err = 0.0117 m`, `oracle_wrong_side_vol = 0.00e+00`, `max_fill_rel = 1.23e-14`, `max_area2d_rel = 7.63e-19`.
- `auto_open` (`89` right): `max_slope_ratio = 0.9999990`, `max_toe_err = 8.47e-08 m`, `max_catch_err = 1.14e-13 m`, `oracle_max_z_err = 0.0185 m`, `oracle_p99_z_err = 0.0087 m`, `oracle_wrong_side_vol = 1.65e-08 m^3`, `max_cut_rel = 6.97e-12`, `max_fill_rel = 1.66e-07`, `max_area2d_rel = 1.03e-17`.

**Slowest unseen runs (`0/400` over `20 s`):**
- `idx=55` (`fill_pad`, `39.1 m` relief, `NoDaylight`): `4,527.0 ms`.
- `idx=52` (`cut_pad`, `35.1 m` relief, `NoDaylight`): `3,998.4 ms`.
- `idx=95` (`fill_pad`, `44.2 m` relief, `NoDaylight`): `3,940.9 ms`.

### Flat / Equal-Height & Raw-UTM Stress (`20` Cases, `80` Runs)

| Mode | Right | 95% Wilson CI | Refused | Quantized Flat (10) | Raw UTM (5) | Synthetic Flat (5) | Med ms | Slowest ms |
|---|---:|---|---:|---:|---:|---:|---:|---:|
| `basins` | **20/20 (100.0%)** | [83.9%, 100.0%] | 0 | 10/10 | 5/5 | 5/5 | 79.1 | 120.9 |
| `cut_pad` | **18/20 (90.0%)** | [69.9%, 97.2%] | 2 | 9/10 (`1` ND) | 4/5 (`1` ND) | 5/5 | 1,342.0 | 3,791.5 |
| `fill_pad` | **17/20 (85.0%)** | [64.0%, 94.8%] | 3 | 9/10 (`1` ND) | 3/5 (`2` ND) | 5/5 | 1,511.9 | 4,682.9 |
| `auto_open` | **11/20 (55.0%)** | [34.2%, 74.2%] | 9 | 5/10 (`4` CF, `1` SV) | 4/5 (`1` CF) | 2/5 (`2` CF, `1` SV) | 863.3 | 1,250.9 |

(`ND` = `NoDaylight`, `CF` = `CompositeFailed`, `SV` = `SlopeViolation`; `basins` on stress verified `1,087` closed nodes and `6,537` flats up to `6,561` vertices with `0.00e+00` spill/vol/area error; across `46` passing stress slopes: `max_slope_ratio = 0.9999991`, `max_toe_err = 2.46e-06 m`, `oracle_max_z_err = 0.0299 m`, `oracle_wrong_side_vol = 1.13e-08 m^3`; `raw_utm` had `max_catch_err = 6.82e-10 m`, `max_cut_rel = 4.47e-06`, `oracle_max_z_err = 0.0280 m`.)

## Independent `NoDaylight` Verification (`22/22` Genuine)

Every `Status == NoDaylight` refusal across `pilot` (`2`), `main` (`15`), and `stress` (`5`) was checked by `judge_terrain check_daylight`; all `22/22` (`100%`) independently reach the `80 x 80 m` patch boundary (`oracle_reaches_boundary = True`):

| Split | `idx` | Tile ID | Kind | Mode | Relief (m) | `oracle_reaches_boundary` | Oracle Cut (m³) | Oracle Fill (m³) |
|---|---:|---|---|---|---:|---|---:|---:|
| pilot | 5 | `dgm1_32_403_5682_1_nw_2021` | `real_utm` | `cut_pad` | 43.71 | `True` | 24,433.4 | 0.0 |
| pilot | 5 | `dgm1_32_403_5682_1_nw_2021` | `real_utm` | `fill_pad` | 43.71 | `True` | 0.0 | 29,263.1 |
| main | 17 | `dgm1_32_490_5747_1_nw_2022` | `real_utm` | `fill_pad` | 29.61 | `True` | 0.0 | 13,795.9 |
| main | 38 | `dgm1_32_379_5680_1_nw_2025` | `real_utm` | `fill_pad` | 40.36 | `True` | 0.0 | 25,465.4 |
| main | 52 | `dgm1_32_368_5690_1_nw_2025` | `real_utm` | `cut_pad` | 35.10 | `True` | 6,992.1 | 0.0 |
| main | 55 | `dgm1_32_444_5638_1_nw_2021` | `real_utm` | `cut_pad` | 39.07 | `True` | 12,309.6 | 0.0 |
| main | 55 | `dgm1_32_444_5638_1_nw_2021` | `real_utm` | `fill_pad` | 39.07 | `True` | 0.0 | 24,137.0 |
| main | 62 | `dgm1_32_449_5677_1_nw_2021` | `real_utm` | `fill_pad` | 22.49 | `True` | 0.0 | 6,837.3 |
| main | 83 | `dgm1_32_451_5641_1_nw_2021` | `real_utm` | `fill_pad` | 31.74 | `True` | 0.0 | 9,214.1 |
| main | 85 | `dgm1_32_457_5664_1_nw_2021` | `real_utm` | `cut_pad` | 52.71 | `True` | 19,059.9 | 0.0 |
| main | 85 | `dgm1_32_457_5664_1_nw_2021` | `real_utm` | `fill_pad` | 52.71 | `True` | 0.0 | 40,028.4 |
| main | 95 | `dgm1_32_371_5619_1_nw_2021` | `real_utm` | `cut_pad` | 44.15 | `True` | 9,938.8 | 0.0 |
| main | 95 | `dgm1_32_371_5619_1_nw_2021` | `real_utm` | `fill_pad` | 44.15 | `True` | 0.0 | 21,085.4 |
| main | 98 | `dgm1_32_319_5597_1_nw_2021` | `real_utm` | `fill_pad` | 23.47 | `True` | 0.0 | 7,514.1 |
| main | 100 | `dgm1_32_453_5663_1_nw_2021` | `real_utm` | `fill_pad` | 32.35 | `True` | 0.0 | 11,434.8 |
| main | 107 | `dgm1_32_379_5688_1_nw_2025` | `real_utm` | `cut_pad` | 36.72 | `True` | 25,653.5 | 0.0 |
| main | 107 | `dgm1_32_379_5688_1_nw_2025` | `real_utm` | `fill_pad` | 36.72 | `True` | 0.0 | 55,595.0 |
| stress | 111 | `dgm1_32_404_5663_1_nw_2021` | `quantized_flat` | `cut_pad` | 34.00 | `True` | 10,635.1 | 0.0 |
| stress | 111 | `dgm1_32_404_5663_1_nw_2021` | `quantized_flat` | `fill_pad` | 34.00 | `True` | 0.0 | 16,356.1 |
| stress | 122 | `dgm1_32_423_5694_1_nw_2021` | `raw_utm` | `fill_pad` | 27.21 | `True` | 0.0 | 41,178.3 |
| stress | 124 | `dgm1_32_405_5681_1_nw_2021` | `raw_utm` | `cut_pad` | 39.76 | `True` | 15,379.4 | 0.0 |
| stress | 124 | `dgm1_32_405_5681_1_nw_2021` | `raw_utm` | `fill_pad` | 39.76 | `True` | 0.0 | 23,099.6 |

## Causes & Filed Defect Issues

All `42` non-right rows across the `520` runs are clean `refused` verdicts (`22` verified `NoDaylight`, `16` `CompositeFailed`, `4` `SlopeViolation`):

1. **`CompositeFailed` on `auto_open` (`9/100` `main`, `7/20` `stress` — `16` total) splits into three distinct sub-causes from the untruncated error messages:**
   - **`y = 0` signed-zero (`-0.0` vs `+0.0`) boundary crossing (`4/16`) — filed as [#3817](https://github.com/HarmenGrosseDeters/geometry3Sharp/issues/3817):** `main` `idx=81` (`real_utm`), `stress` `idx=118` (`quantized_flat`), `idx=125` (`syn_flat_sheet`), and `idx=127` (`syn_triple_equal_saddle`) — all with `LocalFrame = true`, all hitting `terrain triangle 6293` (`segments -14.0 -1.0 -13.0 -0.0 and -13.0 -0.0 -14.0 0.0 cross`).
   - **Non-`y = 0` micro-sliver / zero-length boundary segment collapse after rounding (`9/16`):** `main` `idx=24` (`tri 6167`, `(3.0, -1.5)`), `idx=31` & `idx=33` (`tri 6171`, `(6.0, -1.0)`), `idx=74` (`tri 6478`, `(-0.6667, 0.3333)`), `idx=91` (`tri 6634`, `(-2.2143, 1.1072)`); `stress` `idx=111` (`tri 6335`, `(7.0, -0.5)`), `idx=113` (`tri 6323`, `(1.0, -0.5)`), `idx=115` (`tri 6322`, `(1.3333, -0.6667)`), AND `raw_utm` `idx=120` (`LocalFrame = false`, `tri 6633`, `466495.50000021 5692502.49999990` vs `466495.50000002 5692502.50000000`) — showing that boundary rounding self-crossings occur at arbitrary non-zero coordinates and even with `LocalFrame = false`.
   - **Non-manifold / XY-overlapping composite triangles (`3/16`):** `main` `idx=37` (`tri 6298`, `"overlaps one already built (non-manifold composite)"`), `idx=70` (`"5 pairs of composite triangles overlap in XY"`), and `idx=94` (`tri 6636`, `"overlaps one already built (non-manifold composite)"`).
2. **`SlopeViolation` refusal on flat-rim / coplanar-toe terrain (`Direction = Auto`, `4` total) — filed as [#3818](https://github.com/HarmenGrosseDeters/geometry3Sharp/issues/3818):**
   - `main` `idx=15` (catch point shifted `8.55e-10` with infinite slope-envelope bound) and `idx=80` (`cut: 1 triangles failed the exact check`), `stress` `idx=112` (`quantized_flat`, `cut: 11 triangles failed`) and `idx=128` (`syn_flat_rim_shelf`, `fill: 9 triangles failed`). Note: the exact certificate correctly refuses rather than returning a violating triangle (`0` silent violations).
3. **Verified geometric `NoDaylight` on steep hillsides (`2` `pilot`, `15` `main`, `5` `stress` — `22/22` `oracle_reaches_boundary = True`):**
   - Kept in the denominator; all `22` independently confirmed to exit the `80 x 80 m` patch footprint.

## Weakest Point

- **Library weakest point:** `TerrainSlopeDesign` refuses `auto_open` with `CompositeFailed` on `9/100` unseen tiles and `7/20` flat/UTM stress cases (`3` distinct composite-clipping sub-causes including `#3817`) and `SlopeViolation` on `2/100` unseen + `2/20` flat stress cases (`#3818`), pulling `auto_open` down to `89.0%` on unseen tiles and `55.0%` on stress despite `0` silent wrong answers across all `520` runs.
- **Measurement weakest point:** Each tile was evaluated on an `80 x 80 m` (`12,800`-triangle) 1 m grid patch rather than a full `1000 x 1000 m` (`2M`-triangle) tile — which keeps local runtime tractable (`~12 min` for `520` runs) but causes `5%` (`cut_pad`) and `10%` (`fill_pad`) verified `NoDaylight` exits on steep hillsides (`22–53 m` relief) and does not stress multi-million-triangle scaling; `TerrainSlopeDesign` was also tested with constant slopes (`1:1.5`, `1:2.0`) without ramps or variable slopes.

## Usage & Reproduction

```bash
dotnet build benchmarks/TerrainSlopesAndBasins/TerrainSlopesAndBasins.csproj -c Release -v minimal
mkdir -p benchmarks/TerrainSlopesAndBasins/bin/Release
g++ -O3 -std=c++17 -Wall -Wextra -Werror \
  -o benchmarks/TerrainSlopesAndBasins/bin/Release/judge_terrain \
  benchmarks/TerrainSlopesAndBasins/judge_terrain.cpp
python3 -W default -m unittest benchmarks/TerrainSlopesAndBasins/test_run_terrain.py -v
python3 benchmarks/TerrainSlopesAndBasins/run_terrain.py selfcheck
# plan auto-downloads index.json into an empty directory and verifies the pinned 35,860-tile hash:
python3 benchmarks/TerrainSlopesAndBasins/run_terrain.py plan --data-dir /tmp/g3tb_data
python3 benchmarks/TerrainSlopesAndBasins/run_terrain.py fetch --data-dir /tmp/g3tb_data
python3 benchmarks/TerrainSlopesAndBasins/run_terrain.py run --data-dir /tmp/g3tb_data --split main --out /tmp/g3tb_data/rows_main.jsonl
python3 benchmarks/TerrainSlopesAndBasins/run_terrain.py report --rows /tmp/g3tb_data/rows_main.jsonl
```
