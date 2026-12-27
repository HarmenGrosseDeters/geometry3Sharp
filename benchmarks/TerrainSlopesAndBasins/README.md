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
  4. **Ordered-surface agreement (ordered toe, side, direction, ratio):** Evaluates the independent ordered cone-envelope surface on a `0.25 m` cell-center grid restricted to the ordered side and joined to the toe, verifying `oracle_wrong_side_vol <= max(0.05, 0.005 * oracle_total)`, `oracle_p99_z_err <= Tolerance / 2`, `oracle_max_z_err <= Tolerance` (for `d_toe > 0.02 m`), and `oracle_l1_vol_diff <= max(0.005, 0.01 * oracle_total)`.
     - A larger height difference counts only if a grid of `0.05 m` has it too, and a slope that reaches the boundary (check 9) only on a grid of `0.1 m`.
     - Joined is taken twice: over steps between neighbouring cells that are open at 15 points between them, and over all steps. Where the two differ, a ridge or neck is narrower than a cell (a few centimetres), both heights pass, and `oracle_undecided_vol` has the volume.
  5. **Slope region vs. composite (`1e-6 m`):** Compares `SlopeRegion` height against `Composite` at every referenced vertex (handling vertical steps at the toe) and every triangle midpoint (`max_reg_comp_z_err <= 1e-6 m + 2 * UsedToeLowering`, `reg_comp_missing == 0`; where cut and fill meet at the toe, `SlopeRegion` has both heights).
  6. **Catch lines vs. slope region border (`1e-5 m`, bidirectional):** Checks every finite `CatchLines` point and 7 interior samples per catch segment (including closing segments of closed catch lines) lie within `1e-5 m` (3D) of a `SlopeRegion` border edge (`max_catch_to_reg_border_err <= 1e-5 m`), and every `SlopeRegion` border edge not on the toe (or open-toe perpendicular end-limit rays) lies within `1e-5 m` of `CatchLines` at both endpoints and its midpoint (`max_reg_border_to_catch_err <= 1e-5 m`).
  7. **Height-field & composite shape:** All coordinates finite, every `Composite` triangle strictly upward-oriented in XY (`orient2d > 0`), zero XY-overlapping triangle pairs (independent 2D BVH + exact 2D polygon intersection area check), and exact XY area & bounding-box preservation (`area2d_rel_err <= 1e-5`).
  8. **Independent cut & fill volume calculation:** Independent exact 2D Sutherland–Hodgman polygon-clipping overlay between every `Composite` triangle and every overlapping `Terrain` triangle via 2D BVH, splitting along `z_comp - z_orig = 0` and integrating analytically in 80-bit `long double` (`rel_tol = 1e-3`, `abs_tol = 1e-3 m^3`; `ref_cut_area`/`ref_fill_area` start counting at `1e-9 m`), plus `sum(Pieces.Volume) == CutVolume + FillVolume`.
  9. **Independent `NoDaylight` verification (`judge_terrain check_daylight`):** Every `Status == NoDaylight` refusal runs the independent ordered cone-envelope connected-component check to verify whether the ordered surface geometrically reaches the patch boundary (`oracle_reaches_boundary`).
- **Verdict classes (all stay in denominator; `not_judged` is its own class):** `timeout` (`60 s`), `crash`, `not_judged` (tile/nodata failure, missing/malformed judge key, overlay area mismatch, `120 s` judge limit), `refused` (`Compute() == false`, `Status != Success`, or `IsComplete == false`), `wrong_basins`, `wrong_slope_angle`, `wrong_toe_or_catch`, `wrong_volume`, `wrong_shape`, `right`.

## Provenance & Judge Change History

**2026-12-27, after the run on 100 USGS tiles.** The judge had marked 17 designs of which none was wrong (counter-checked; one is an exact tie), and its height and volume limits (0.25 m, 0.25 m³) said little
about small designs. Changed: a finer grid decides about hollows behind narrow ridges, and what it cannot decide is named instead of marked (canary: a 7 mm ridge), the level at half depth of a basin is the double that the
library was asked for, two heights at a toe crossing are allowed as documented, and the limits for height and volume are 5 and 50 times tighter. The results below are from the judge before.
Without `LocalFrame` it marks strips of about a litre that the composite leaves out, as before (the guide states them), and it marks an exact tie.


After the initial `82a3ffdb` run (`f30fc4b1`), round-1 hardening (`3f7f7a83` on `9ca7df4d`), and round-2 bidirectional border/composite checks (`c087add9`), round-3 review on PR `#3820` closed the remaining segment-interior gap in Direction A by sampling 7 interior points along every catch segment (including closing segments of closed catch lines) against `SlopeRegion`'s border. All `520` runs (`pilot` `40` + `main` `400` + `stress` `80`) were re-measured cleanly on one commit (`46f041ec`) on merged `origin/master` `9ca7df4d`; **zero verdicts changed** across all `520` runs (`468` `right`, `42` `refused`, `10` `wrong_toe_or_catch` on `raw_utm` only):

- `origin/master` measured: `9ca7df4d` (clean merge commit `8eb24800`)
- `library_commit`: `46f041ecd98ff705b3990753283e5cc54c8f1444`
- `harness_sha256`: `f466fc9cb9d354509cb09d32171c5d1a85791487a003722745266fc47d70b1c4`
- `driver_sha256`: `50b8783d05c3834c0c2a6ff52cb08b583925795f9a2785b187b7c93634e360ea`
- `judge_cpp_sha256`: `36b6a9e583b82f667435e494839737e905d616c82c8a93d6bbcf6701332037ee`
- `library_dll_sha256`: `5807c4adcdd6185af1f9ce8b5b4e5651a25c2dab71acf757406d9ad83a7ab64e`

All `520` sanitized result rows (no geometry, no local paths) are published in:
- `results/rows_pilot.jsonl` (`40` rows)
- `results/rows_main.jsonl` (`400` rows)
- `results/rows_stress.jsonl` (`80` rows)
- `results/sample_manifest.json` (`35,860`-entry catalog hash, `125` tile SHA-256 hashes, `130` planned cases)

## Selfcheck, Canaries & Mutants

- `selfcheck` passes C++ selftest (80-bit triangle volume vs fine quadrature, 2D overlay linear cut/fill split with untouched `d == 0` and `1e-12 m` rounding-noise area check, 2D triangle overlap, terraced bowl merge tree, malformed terrain index rejection, steep tiny-area needle rejection, ordered-surface analytical cut-pad + boundary-exit checks, and `SegBvh2D` 3D point-to-segment distance), basins canary (`21 x 21` double-bowl + flat bottom: `0.0` spill/vol/area error), `3/3` slope canaries, `2/2` `check_daylight` canaries, and **`37/37` planted wrong results (`P01`–`P37`)**:
  - `P01`–`P05`: basin leaf count, closed count, spill height, volume, area.
  - `P06`–`P14`: steep triangle, inverted triangle, catch line lifted `+1 m`, cut volume `+15%`, piece-volume mismatch, XY-overlapping composite, interior crack, NaN coord, empty composite.
  - `P15`–`P24` (on an `81 x 81` smooth hill): nothing built (`P15`), toe shifted `6 m` (`P16`), toe `+2 m` higher (`P17`), wrong side on `cut_pad` (`P18`) and `auto_open` (`P19`), one toe point dropped (`P20`), slope `3x` flatter (`P21`), catch line missing (`P22`), slope region missing (`P23`), and a triangle at `1 + 5e-6` of specified gradient (`P24`).
  - `P25`–`P33` (round-2 review cases across all three scenarios `cut_pad`, `fill_pad`, `auto_open`): `SlopeRegion` half as steep as `Composite` (`P25`, `P28`, `P31` -> `wrong_shape` via `max_reg_comp_z_err`), `CatchLines` replaced by a terrain-Z line in a corner (`P26`, `P29`, `P32` -> `wrong_toe_or_catch` via `max_catch_to_reg_border_err`), and only the first three points of `CatchLines` kept (`P27`, `P30`, `P33` -> `wrong_toe_or_catch` via `max_reg_border_to_catch_err`).
  - `P34`–`P37` (round-3 review cases on `hill_81`): one extra two-point line connecting two real catch points across `SlopeRegion` (`P34` `cut_pad`, `P35` `fill_pad`, `P36` `auto_open` -> `wrong_toe_or_catch` via `max_catch_to_reg_border_err`), and `auto_open` open catch lines marked `closed = true` adding chords across the region (`P37` -> `wrong_toe_or_catch` via `max_catch_to_reg_border_err`).
- Unit tests (`python3 -W default -m unittest benchmarks/TerrainSlopesAndBasins/test_run_terrain.py -v`): `6/6` passed (zero warnings).
- Hand-applied C++ judge mutants (`M1` loosen `1e-6` to `1e-5`, `M2` disable `toe_missing_on_region`, `M3` disable `max_toe_region_err`, `M4` disable `oracle_wrong_side_vol`, `M5` disable `oracle_p99_z_err`, `M6` disable `oracle_reaches_boundary`, `M7` disable `max_reg_comp_z_err`, `M8` disable `max_catch_to_reg_border_err`, `M9` disable `max_reg_border_to_catch_err`, `M10` disable Direction A catch-segment interior 7-point sampling loop): `10/10` killed by `test_run_terrain.py`.

## Results (`46f041ec` on `origin/master` `9ca7df4d`)

**Not current.** Measured on 2026-12-25 with a library that lacks that day's changes to `TerrainSlopeDesign` (#3859, #3875, #3886, #3892). Do not quote these slope rates as today's; the current ones are under [Random USGS lidar ground](#random-usgs-lidar-ground-cloud-runners).

Zero silent wrong answers across all `40` `pilot` runs, all `400` unseen `main` runs, and all `60` `LocalFrame = true` `stress` runs (`quantized_flat` + `synthetic`). On the `raw_utm` (`LocalFrame = false`) stress subset, the bidirectional catch-vs-region-border check (`1e-5 m`) catches `10/11` `Success` runs where `CatchLines` diverges from `SlopeRegion`'s border by `0.22 mm`–`5.06 mm` (filed as [#3908](https://github.com/HarmenGrosseDeters/geometry3Sharp/issues/3908)); `0` timeouts, `0` crashes, `0` `not_judged`, `0` runs `> 20 s`.

### Pilot (`10` Tiles, `40` Runs — Excluded from Unseen Tables)

| Mode | Right | 95% Wilson CI | Refused | Wrong | Med ms | Slowest ms |
|---|---:|---|---:|---:|---:|---:|
| `basins` | **10/10 (100.0%)** | [72.2%, 100.0%] | 0 | 0 | 93.4 | 198.2 |
| `cut_pad` | **9/10 (90.0%)** | [59.6%, 98.2%] | 1 | 0 | 2,116.2 | 12,746.3 |
| `fill_pad` | **9/10 (90.0%)** | [59.6%, 98.2%] | 1 | 0 | 2,736.9 | 12,194.5 |
| `auto_open` | **10/10 (100.0%)** | [72.2%, 100.0%] | 0 | 0 | 1,175.6 | 3,404.0 |

(`pilot` `basins`: `2,145` closed nodes, `0.0` spill/vol/area error; `pilot` slopes: `max_slope_ratio = 0.9999990`, `max_reg_comp_z_err = 1.28e-13 m`, `max_catch_to_reg_border_err = 9.14e-10 m`, `max_reg_border_to_catch_err = 5.22e-10 m`, `max_toe_err = 3.93e-6 m`, `oracle_max_z_err = 0.0249 m`, `oracle_wrong_side_vol = 2.56e-10 m^3`; `2/2` `NoDaylight` verified `oracle_reaches_boundary = True`. No harness or judge changes were made after this pilot.)

### Unseen Main (`100` Random NRW DGM1 Tiles, `400` Runs)

| Mode | Right | 95% Wilson CI | Refused | W.Basin | W.Angle | W.Catch | W.Vol | W.Shape | TO | Crash | NJ | Med ms | Slowest ms |
|---|---:|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| `basins` | **100/100 (100.0%)** | [96.3%, 100.0%] | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 85.9 | 190.7 |
| `cut_pad` | **95/100 (95.0%)** | [88.8%, 97.8%] | 5 | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 1,372.7 | 5,641.7 |
| `fill_pad` | **90/100 (90.0%)** | [82.6%, 94.5%] | 10 | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 1,620.1 | 4,956.6 |
| `auto_open` | **89/100 (89.0%)** | [81.4%, 93.7%] | 11 | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 886.1 | 3,968.9 |

**Verified accuracy across all `right` unseen runs (`100` basins + `274` slopes):**
- `basins` (`21,203` closed nodes, `18,283` closed leaves, `90,010` multi-vertex flats up to `376` vertices): `max_spill_err = 0.00e+00`, `max_vol_rel = 2.07e-15`, `max_area_rel = 1.32e-15`.
- `cut_pad` (`95` right): `max_slope_ratio = 0.9999991`, `max_reg_comp_z = 1.99e-13 m`, `max_c2b = 1.71e-13 m`, `max_b2c = 1.71e-13 m`, `max_toe_err = 9.27e-07 m`, `oracle_max_z_err = 0.0311 m`, `oracle_wrong_side_vol = 0.00e+00`, `max_cut_rel = 6.48e-15`, `max_area2d_rel = 6.94e-19`.
- `fill_pad` (`90` right): `max_slope_ratio = 0.9999991`, `max_reg_comp_z = 3.69e-13 m`, `max_c2b = 1.70e-11 m`, `max_b2c = 8.51e-12 m`, `max_toe_err = 3.81e-05 m`, `oracle_max_z_err = 0.0299 m`, `oracle_wrong_side_vol = 0.00e+00`, `max_fill_rel = 1.23e-14`, `max_area2d_rel = 7.63e-19`.
- `auto_open` (`89` right): `max_slope_ratio = 0.9999990`, `max_reg_comp_z = 1.14e-13 m`, `max_c2b = 1.36e-07 m`, `max_b2c = 8.47e-08 m`, `max_toe_err = 8.47e-08 m`, `oracle_max_z_err = 0.0185 m`, `oracle_wrong_side_vol = 1.65e-08 m^3`, `max_cut_rel = 6.97e-12`, `max_fill_rel = 1.66e-07`, `max_area2d_rel = 1.03e-17`.

**Slowest unseen runs (`0/400` over `20 s`):**
- `idx=95` (`cut_pad`, `44.2 m` relief, `NoDaylight`): `5,641.7 ms`.
- `idx=97` (`cut_pad`, `1.5 m` relief, `Success`): `5,610.9 ms`.
- `idx=55` (`fill_pad`, `39.1 m` relief, `NoDaylight`): `4,956.6 ms`.

### Flat / Equal-Height & Raw-UTM Stress (`20` Cases, `80` Runs)

| Mode | Right | 95% Wilson CI | Refused | W.Catch | Quantized Flat (10) | Raw UTM (5) | Synthetic Flat (5) | Med ms | Slowest ms |
|---|---:|---|---:|---:|---:|---:|---:|---:|---:|
| `basins` | **20/20 (100.0%)** | [83.9%, 100.0%] | 0 | 0 | 10/10 | 5/5 | 5/5 | 86.4 | 128.6 |
| `cut_pad` | **14/20 (70.0%)** | [48.1%, 85.5%] | 2 | 4 | 9/10 (`1` ND) | 0/5 (`4` WC, `1` ND) | 5/5 | 1,411.0 | 3,596.4 |
| `fill_pad` | **14/20 (70.0%)** | [48.1%, 85.5%] | 3 | 3 | 9/10 (`1` ND) | 0/5 (`3` WC, `2` ND) | 5/5 | 1,675.2 | 5,353.7 |
| `auto_open` | **8/20 (40.0%)** | [21.9%, 61.3%] | 9 | 3 | 5/10 (`4` CF, `1` SV) | 1/5 (`3` WC, `1` CF) | 2/5 (`2` CF, `1` SV) | 874.3 | 1,280.3 |

(`ND` = `NoDaylight`, `CF` = `CompositeFailed`, `SV` = `SlopeViolation`, `WC` = `wrong_toe_or_catch`; `basins` on stress verified `1,087` closed nodes and `6,537` flats up to `6,561` vertices with `0.00e+00` spill/vol/area error; across the `36` passing stress slopes: `max_slope_ratio = 0.9999991`, `max_reg_comp_z = 8.28e-10 m`, `max_c2b = 2.18e-08 m`, `max_b2c = 1.25e-08 m`, `max_toe_err = 2.46e-06 m`, `oracle_max_z_err = 0.0299 m`.)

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

Across all `520` runs, `42` are clean `refused` verdicts (`22` verified `NoDaylight`, `16` `CompositeFailed`, `4` `SlopeViolation`) and `10` (`raw_utm`, `LocalFrame = false` only) are `wrong_toe_or_catch`:

1. **`CatchLines` vs. `SlopeRegion` border divergence at UTM coordinates with `LocalFrame = false` (`10/11` passing `raw_utm` stress runs) — filed as [#3908](https://github.com/HarmenGrosseDeters/geometry3Sharp/issues/3908):**
   - `stress` `idx=120` (`cut_pad` `0.83 mm`, `fill_pad` `0.35 mm`), `idx=121` (`cut_pad` `0.70 mm`, `fill_pad` `1.35 mm`, `auto_open` `0.48 mm`), `idx=122` (`cut_pad` `2.34 mm`, `auto_open` `5.06 mm`), and `idx=123` (`cut_pad` `0.48 mm`, `fill_pad` `0.51 mm`, `auto_open` `0.22 mm`). `SlopeRegion` and `Composite` still agree to `<= 8.28e-10 m`, but `LocalFrame = false` raises `UsedMinFeatureSize` to `~0.015 m` and collapses short `SlopeRegion` border edges without updating `CatchLines`. All `312/312` passing `LocalFrame = true` runs stay `<= 1.36e-7 m`.
2. **`CompositeFailed` on `auto_open` (`9/100` `main`, `7/20` `stress` — `16` total) splits into three distinct sub-causes from the untruncated error messages:**
   - **`y = 0` signed-zero (`-0.0` vs `+0.0`) boundary crossing (`4/16`) — filed as [#3817](https://github.com/HarmenGrosseDeters/geometry3Sharp/issues/3817):** `main` `idx=81` (`real_utm`), `stress` `idx=118` (`quantized_flat`), `idx=125` (`syn_flat_sheet`), and `idx=127` (`syn_triple_equal_saddle`) — all with `LocalFrame = true`, all hitting `terrain triangle 6293` (`segments -14.0 -1.0 -13.0 -0.0 and -13.0 -0.0 -14.0 0.0 cross`).
   - **Non-`y = 0` micro-sliver / zero-length boundary segment collapse after rounding (`9/16`):** `main` `idx=24` (`tri 6167`), `idx=31` & `idx=33` (`tri 6171`), `idx=74` (`tri 6478`), `idx=91` (`tri 6634`); `stress` `idx=111` (`tri 6335`), `idx=113` (`tri 6323`), `idx=115` (`tri 6322`), and `raw_utm` `idx=120` (`LocalFrame = false`, `tri 6633`).
   - **Non-manifold / XY-overlapping composite triangles (`3/16`):** `main` `idx=37` (`tri 6298`), `idx=70` (`5` overlapping pairs), and `idx=94` (`tri 6636`).
3. **`SlopeViolation` refusal on flat-rim / coplanar-toe terrain (`Direction = Auto`, `4` total) — filed as [#3818](https://github.com/HarmenGrosseDeters/geometry3Sharp/issues/3818):**
   - `main` `idx=15` and `idx=80`, `stress` `idx=112` (`quantized_flat`) and `idx=128` (`syn_flat_rim_shelf`). Note: the exact certificate refuses rather than returning a violating triangle (`0` silent violations).
4. **Verified geometric `NoDaylight` on steep hillsides (`2` `pilot`, `15` `main`, `5` `stress` — `22/22` `oracle_reaches_boundary = True`):**
   - Kept in the denominator; all `22` independently confirmed to exit the `80 x 80 m` patch footprint.

## Weakest Point

- **Library weakest point:** With `LocalFrame = true`, `TerrainSlopeDesign` has `0` silent wrong answers across `440` pilot+main and `60` flat stress runs, but refuses `auto_open` with `CompositeFailed` (`9/100` unseen, `6/15` flat stress, `#3817`) and `SlopeViolation` (`2/100` unseen, `2/15` flat stress, `#3818`); with `LocalFrame = false` at UTM coordinates (`raw_utm`), `CatchLines` diverges from `SlopeRegion`'s border by `0.22–5.06 mm` on `10/11` `Success` runs (`#3908`).
- **Measurement weakest point:** Each tile was evaluated on an `80 x 80 m` (`12,800`-triangle) 1 m grid patch rather than a full `1000 x 1000 m` (`2M`-triangle) tile — keeping local runtime tractable (`~12 min` for `520` runs) but causing `5%` (`cut_pad`) and `10%` (`fill_pad`) verified `NoDaylight` exits on steep hillsides (`22–53 m` relief); `TerrainSlopeDesign` was also tested with constant slopes (`1:1.5`, `1:2.0`) without ramps or variable slopes.

## Random USGS lidar ground (cloud runners)

The NRW survey server refuses GitHub runners. `run_usgs.py` draws its tiles from the USGS 3D Elevation Program instead (public domain, open bucket of about
2,300 point clouds) and runs the same driver, judge, scenarios and canaries on them. A draw is a data set, a random cell of at most 700 m and the ground around its middle; it is
dropped if less than half of the 1 m squares have a ground point. Tile `i` depends on the seed, its group and `i` only; a download that fails ends the run.

Random ground is mostly flat (median relief 2 to 5 m), so half of the tiles are a group of their own, `steep`: random among the ground with at least 15 m between
the lowest and highest point of its middle 80 m. Steep patches are 240 m wide, because a slope up or down a hillside leaves 80 m of ground. The two rates are reported apart, with
the relief; slopes that leave the patch (`NoDaylight`, confirmed by the judge) are counted apart. Every tile runs in three frames: `main` (map coordinates,
`LocalFrame`), `stress` (heights in steps of 0.25 m) and `pilot` (map coordinates without `LocalFrame`). The log has the SHA-256 of the data set list and of all heights: equal values mean equal ground.

Workflow `terrain-usgs-sample.yml` (manual; `ref` is the library commit, `tiles` 6 for a pilot). Locally, with `numpy`, `laspy` and `lazrs`:

```bash
python3 benchmarks/TerrainSlopesAndBasins/run_usgs.py fetch --data-dir /tmp/usgs --tiles 6
python3 benchmarks/TerrainSlopesAndBasins/run_usgs.py run --data-dir /tmp/usgs --out /tmp/usgs/rows.jsonl
```

### Results of 2026-12-27 (library `e6bcd15c`)

[Run 52080990671](https://github.com/HarmenGrosseDeters/geometry3Sharp/actions/runs/52080990671): harness `137feb17`, seed `2026122604`, 50 random and 50 steep tiles, canaries right.
"Right of built" counts the three slope designs without those that leave the patch (`NoDaylight`, confirmed by the judge). The judge's verdicts as reported:

| Group | Frame | Slopes right of built | Leave the patch | Basins right |
|---|---|---:|---:|---:|
| random | `LocalFrame` | 133 of 133 | 17 | 50 of 50 |
| random | `LocalFrame`, heights in 0.25 m steps | 133 of 134 | 16 | 50 of 50 |
| random | map coordinates, no `LocalFrame` | 126 of 133 | 17 | 50 of 50 |
| steep | `LocalFrame` | 118 of 119 | 31 | 48 of 50 |
| steep | `LocalFrame`, heights in 0.25 m steps | 118 of 119 | 31 | 50 of 50 |
| steep | map coordinates, no `LocalFrame` | 117 of 120 | 30 | 48 of 50 |

A separate blind check drew the 15 tiles with a reported case again and got the same 17 verdicts. It found no wrong slope:

- One exact tie on a quantized tile (a hollow joined at depth exactly 0).
- One quantized `fill_pad` where the judge's grid is too coarse for a 7 mm ridge.
- Four basin rows where the judge's half level lies 1.4e-14 above the level the library was asked for, on a flat.
- The rest are documented limits: two heights at a toe crossing, catch lines and composite volume without `LocalFrame` at map coordinates, and one refusal whose true answer is `NoDaylight`.

Checked since with the limits of today (5 cm, 5 litres or 1 %):

- The 41 tiles with a reported case or a refusal: judged again, three frames, 492 cases. With `LocalFrame` everything is right except the exact tie. Without it, the documented limits above are still marked.
- The other 59 tiles: the errors in the rows of the run are within the new limits in all 531 slopes (largest height error 3.2 cm).
- The partial slopes of all 142 `NoDaylight` designs of the three frames: within 2.3 cm of the ordered slope, volume within 0.05 %.

Weak point: a hollow behind a ridge or neck narrower than about 5 cm passes both ways; `oracle_undecided_vol` says how much that is (at most 22 litres in these cases).
The two groups are never added into one rate.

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
