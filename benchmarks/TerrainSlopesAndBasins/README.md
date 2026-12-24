# TerrainSlopesAndBasins

Independent real-data benchmark for `gs.TerrainBasins` and `gs.TerrainSlopeDesign` (Group C of tracking issue [#3423](https://github.com/HarmenGrosseDeters/geometry3Sharp/issues/3423), G2).

## Data Source, License & Sampling

- **Open elevation dataset:** Geobasis NRW Digitales Geländemodell 1 m (`DGM1`, single 1 km² GeoTIFF tiles, `https://www.opengeodata.nrw.de/produkte/geobasis/hm/dgm1_tiff/dgm1_tiff/index.json`, `35,860` tiles covering the full region).
- **License:** **Datenlizenz Deutschland – Zero – Version 2.0** (`dl-de/zero-2-0`, `https://www.govdata.de/dl-de/zero-2-0`). No elevation tiles or geometry are committed, and no places, sites, or companies are named.
- **Seed & splits (`SEED_TERRAIN = 2026122403`, deterministic SplitMix64 shuffle of the full `35,860`-tile catalog):**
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
- **Slopes (`TerrainSlopeDesign`) independent judge:**
  1. **Slope angle:** Exact 80-bit normal gradient `rise/run <= s_spec * (1 + 1e-5)` and upward orientation (`nz > 0`) on every triangle of `SlopeRegion`.
  2. **Toe & catch line on terrain:** Independent 2D BVH barycentric terrain lookup on every catch-line vertex (`|z_catch - z_terrain(x, y)| <= max(1e-3, Tolerance)`) and `UsedToeLowering <= Tolerance + 1e-6`.
  3. **Height-field & composite shape:** All coordinates finite, every `Composite` triangle strictly upward-oriented in XY (`orient2d > 0`), zero XY-overlapping triangle pairs (independent 2D BVH + exact 2D polygon intersection area check), and exact XY area & bounding-box preservation (`area2d_rel_err <= 1e-5`).
  4. **Independent cut & fill volume calculation:** Independent exact 2D Sutherland–Hodgman polygon-clipping overlay between every `Composite` triangle and every overlapping `Terrain` triangle via 2D BVH, splitting each convex intersection polygon along `z_comp - z_orig = 0` and integrating cut and fill analytically in 80-bit `long double` (`rel_tol = 1e-3`, `abs_tol = 1e-3 m^3`), plus `sum(Pieces.Volume) == CutVolume + FillVolume`.
- **Verdict classes (all stay in denominator; `not_judged` is its own class):** `timeout` (`60 s`), `crash`, `not_judged` (tile/nodata failure, missing/malformed judge key, overlay area mismatch, `120 s` judge limit), `refused` (`Compute() == false`, `Status != Success`, or `IsComplete == false`), `wrong_basins`, `wrong_slope_angle`, `wrong_toe_or_catch`, `wrong_volume`, `wrong_shape`, `right`.

## Provenance

All pilot (`40` rows), unseen `main` (`400` rows), and `stress` (`80` rows) measurements ran locally on one clean commit:

- `library_commit`: `82a3ffdbe00cf29906057ecae55c6b71a4a01dca` (branched from `master` `f30fc4b172493fbbe0a9ee4e6cbbd556a96aa0eb`)
- `harness_sha256`: `555efe130313e9cc8a5cb4d69566b01012714ae3f9c7c7e1d7c70ff16b83c4dc`
- `driver_sha256`: `50b8783d05c3834c0c2a6ff52cb08b583925795f9a2785b187b7c93634060ea`
- `judge_cpp_sha256`: `520e3c76640a8feb505834043a734c459809afc1fa7f76961b983a837cc94d03`
- `library_dll_sha256`: `7f2c49e69887b2c6b8fc3e5612aca6d93341cbde578ca0acff2ec593cad2bf5d`

Post-review hardening added defensive validation guards in `judge_terrain.cpp` (OOB terrain-index checks, `d > 0` guard on reference cut/fill area accumulation, strict finite CLI parsing, and removal of the tiny-area edge-slope fallback so steep slivers are always judged by their exact 80-bit normal gradient) and `run_terrain.py` (pre-sort basin node validation, empty-composite ordering before `bbox_err`, finite `used_origin` / GeoTIFF checks, and `P14_empty_composite`). These guards affect only malformed/degenerate edge cases and do not change any of the `520` recorded `82a3ffdb` verdicts (re-verified on the `pilot` split and `selfcheck`), so no full rerun is needed.

## Selfcheck, Canaries & Mutants

- `selfcheck` passes C++ selftest (80-bit triangle volume vs fine quadrature, 2D overlay linear cut/fill split with untouched `d == 0` area check, 2D triangle overlap, terraced bowl merge tree, malformed terrain index rejection, and steep tiny-area needle normal-gradient rejection), basins canary (`21 x 21` double-bowl + flat bottom: `0.0` spill/vol/area error), `3/3` slope canaries (`cut_pad`: `631.1754504111907` vs independent `631.1754504111906 m^3`; `fill_pad`: `908.7561429526124` vs `908.7561429526125 m^3`; `auto_open`: `1.369207405491` vs `1.369207405491 m^3`), and `14/14` planted wrong results (`P01`–`P14`) through the real `judge_terrain` binary.
- Unit tests (`python3 -W default -m unittest benchmarks/TerrainSlopesAndBasins/test_run_terrain.py -v`): `5/5` passed (zero warnings).
- Hand-applied mutants on `run_terrain.py`: `18/18` killed, `0` survived (`M01`–`M18`).

## Results (`82a3ffdb`)

Zero silent wrong answers across all `520` runs (`0` wrong basins, `0` wrong angles, `0` wrong catch lines, `0` wrong volumes, `0` wrong shapes, `0` timeouts, `0` crashes, `0` `not_judged`, `0` runs `> 20 s`).

### Pilot (`10` Tiles, `40` Runs — Excluded from Unseen Tables)

- `basins`: `10/10` (`100.0%`, `2,145` closed nodes, `max_spill_err = 0.0`, `max_vol_rel = 0.0`, `med 79.0 ms`).
- `cut_pad`: `9/10` (`90.0%`, `1` `NoDaylight` on `43.7 m`-relief slope, `med 1,242.0 ms`).
- `fill_pad`: `9/10` (`90.0%`, `1` `NoDaylight` on `43.7 m`-relief slope, `med 1,851.1 ms`).
- `auto_open`: `10/10` (`100.0%`, `med 813.4 ms`).
- No harness or judge changes were made after the pilot.

### Unseen Main (`100` Random NRW DGM1 Tiles, `400` Runs)

| Mode | Right | 95% Wilson CI | Refused | W.Basin | W.Angle | W.Catch | W.Vol | W.Shape | TO | Crash | NJ | Med ms | Slowest ms |
|---|---:|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| `basins` | **100/100 (100.0%)** | [96.3%, 100.0%] | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 78.5 | 139.6 |
| `cut_pad` | **95/100 (95.0%)** | [88.8%, 97.8%] | 5 | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 1,295.4 | 3,952.6 |
| `fill_pad` | **90/100 (90.0%)** | [82.6%, 94.5%] | 10 | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 1,492.8 | 4,315.5 |
| `auto_open` | **89/100 (89.0%)** | [81.4%, 93.7%] | 11 | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 826.2 | 1,616.7 |

**Verified accuracy across all `right` unseen runs:**
- `basins` (`21,203` closed nodes, `18,283` closed leaves, `90,010` multi-vertex flats up to `376` vertices): `max_spill_err = 0.00e+00`, `max_vol_rel = 2.07e-15`, `max_area_rel = 1.32e-15`.
- `cut_pad`: `max_slope_ratio = 0.9999991`, `max_catch_err = 1.14e-13 m`, `max_cut_rel = 6.48e-15`, `max_area2d_rel = 6.94e-19`.
- `fill_pad`: `max_slope_ratio = 0.9999991`, `max_catch_err = 1.14e-13 m`, `max_fill_rel = 1.23e-14`, `max_area2d_rel = 7.63e-19`.
- `auto_open`: `max_slope_ratio = 0.9999990`, `max_catch_err = 1.14e-13 m`, `max_cut_rel = 6.97e-12`, `max_fill_rel = 1.66e-07`, `max_area2d_rel = 1.03e-17`.

**Slowest unseen runs (`0/400` over `20 s`):**
- `idx=55` (`fill_pad`, `39.1 m` relief, `NoDaylight`): `4,315.5 ms`.
- `idx=52` (`cut_pad`, `35.1 m` relief, `NoDaylight`): `3,952.6 ms`.
- `idx=100` (`cut_pad`, `32.4 m` relief, `right`): `3,847.9 ms`.

### Flat / Equal-Height & Raw-UTM Stress (`20` Cases, `80` Runs)

| Mode | Right | 95% Wilson CI | Refused | Quantized Flat (10) | Raw UTM (5) | Synthetic Flat (5) | Med ms | Slowest ms |
|---|---:|---|---:|---:|---:|---:|---:|---:|
| `basins` | **20/20 (100.0%)** | [83.9%, 100.0%] | 0 | 10/10 | 5/5 | 5/5 | 78.5 | 108.0 |
| `cut_pad` | **18/20 (90.0%)** | [69.9%, 97.2%] | 2 | 9/10 (`1` ND) | 4/5 (`1` ND) | 5/5 | 1,354.7 | 3,134.8 |
| `fill_pad` | **17/20 (85.0%)** | [64.0%, 94.8%] | 3 | 9/10 (`1` ND) | 3/5 (`2` ND) | 5/5 | 1,442.2 | 4,844.8 |
| `auto_open` | **11/20 (55.0%)** | [34.2%, 74.2%] | 9 | 5/10 (`4` CF, `1` SV) | 4/5 (`1` CF) | 2/5 (`2` CF, `1` SV) | 839.3 | 1,255.8 |

(`ND` = `NoDaylight`, `CF` = `CompositeFailed`, `SV` = `SlopeViolation`; `basins` on stress verified `1,087` closed nodes and `6,537` flats up to `6,561` vertices with `0.00e+00` spill/vol/area error; `raw_utm` had `max_catch_err = 6.82e-10 m` and `max_cut_rel = 1.51e-07`.)

## Causes & Filed Defect Issues

1. **`CompositeFailed` on flat / low-relief terrain with `LocalFrame = true` along `y = 0` (`-0.0` vs `+0.0` crossing) — filed as [#3817](https://github.com/HarmenGrosseDeters/geometry3Sharp/issues/3817):**
   - Accounts for `9/100` refusals on `main` `auto_open` (`idx=24, 31, 33, 37, 70, 74, 81, 91, 94`, predominantly low-relief `0.63–3.43 m`), `4/10` on `quantized_flat`, `1/5` on `raw_utm`, and `2/5` on synthetic flat grids (`syn_flat_sheet`, `syn_triple_equal_saddle`).
   - Reproduced on a flat `41 x 41` horizontal grid (`z = 100 m`): `LocalFrame = true` fails with `CompositeFailed` ("region boundary in terrain triangle 1533 is not simple after rounding: segments ... -0.00000000 and ... 0.00000000 cross") for both `Cut` and `Auto`, while `LocalFrame = false` on the identical UTM grid returns `Success`.
2. **`SlopeViolation` refusal on flat-rim / coplanar-toe terrain (`Direction = Auto`) — filed as [#3818](https://github.com/HarmenGrosseDeters/geometry3Sharp/issues/3818):**
   - Accounts for `2/100` refusals on `main` `auto_open` (`idx=15, 80`, `1.3–1.9 m` relief), `1/10` on `quantized_flat` (`idx=112`), and `1/5` on synthetic flat (`syn_flat_rim_shelf`, `idx=128`). Reproduced on an `81 x 81` flat-rim shelf grid (`cut: 4 triangles failed the exact check`). Note: the exact certificate correctly refuses rather than returning a violating triangle (`0` silent violations).
3. **Genuine geometric `NoDaylight` on steep hillsides (`5/100` `cut_pad`, `10/100` `fill_pad` on `main`, `2/20` `cut_pad`, `3/20` `fill_pad` on `stress`):**
   - All `20` `NoDaylight` refusals occurred on high-relief tiles (`22.5–52.7 m` relief across the `80 x 80 m` patch) where a `1:1.5` or `1:2.0` slope from a `20 x 20 m` interior pad geometrically exits the `30 m` patch margin before intersecting the hillside. Kept in the denominator.

## Weakest Point

- **Library weakest point:** `TerrainSlopeDesign` fails with `CompositeFailed` on `9/100` unseen `auto_open` tiles and `7/20` flat/stress cases (#3817 — triggered even on a completely flat horizontal grid with `LocalFrame = true` along `y = 0`) and `SlopeViolation` on `2/100` unseen + `2/20` flat stress cases (#3818), pulling `auto_open` down to `89.0%` on unseen tiles and `55.0%` on flat stress despite `0` silent wrong answers across all `520` runs.
- **Measurement weakest point:** Each tile was evaluated on an `80 x 80 m` (`12,800`-triangle) 1 m grid patch rather than a full `1000 x 1000 m` (`2M`-triangle) tile — which keeps local runtime tractable (`~10 min` for `520` runs) but causes `5%` (`cut_pad`) and `10%` (`fill_pad`) genuine `NoDaylight` exits on steep hillsides (`22–53 m` relief) and does not stress multi-million-triangle scaling; `TerrainSlopeDesign` was also tested with constant slopes (`1:1.5`, `1:2.0`) without ramps or variable slopes.

## Usage & Reproduction

```bash
dotnet build benchmarks/TerrainSlopesAndBasins/TerrainSlopesAndBasins.csproj -c Release -v minimal
mkdir -p benchmarks/TerrainSlopesAndBasins/bin/Release
g++ -O3 -std=c++17 -Wall -Wextra -Werror \
  -o benchmarks/TerrainSlopesAndBasins/bin/Release/judge_terrain \
  benchmarks/TerrainSlopesAndBasins/judge_terrain.cpp
python3 -W default -m unittest benchmarks/TerrainSlopesAndBasins/test_run_terrain.py -v
python3 benchmarks/TerrainSlopesAndBasins/run_terrain.py selfcheck
# Download NRW DGM1 catalog index.json into /tmp/g3tb_data/index.json, then:
python3 benchmarks/TerrainSlopesAndBasins/run_terrain.py plan --data-dir /tmp/g3tb_data
python3 benchmarks/TerrainSlopesAndBasins/run_terrain.py fetch --data-dir /tmp/g3tb_data
python3 benchmarks/TerrainSlopesAndBasins/run_terrain.py run --data-dir /tmp/g3tb_data --split main --out /tmp/g3tb_data/rows_main.jsonl
python3 benchmarks/TerrainSlopesAndBasins/run_terrain.py report --rows /tmp/g3tb_data/rows_main.jsonl
```
