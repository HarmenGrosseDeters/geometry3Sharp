# MinkowskiConvolutionSpike

Bench spike record evaluating exact 3D **reduced convolution** (`FG-VC` boundary-edge decomposition + redundant-skipped `VG-FC` + strictly convex normal-cone `EG-EC` → single-pass exact 2D Cyrus-Beck planar union per `PlaneKey` emitting `ExactPoint3` directly → single `ExactMeshArrangement` with exact `RationalMesh` inputs → manifold patch grouping + iterative dangling-patch pruning → exact 3D `Orient3d` cell-graph classification) against PR #3080 Path 2b (`tree8`).

The `internal` `ExactMeshArrangement.RationalMesh` hook and its tests were **removed from this PR** and archived on branch [`g3/exact-arrangement-rational-hook-archive`](https://github.com/HarmenGrosseDeters/geometry3Sharp/tree/g3/exact-arrangement-rational-hook-archive) (`fb813447132f0bb7bb69f505cbfb2b4217e16cb3`). This project still **compiles** against `master` (it locates `RationalMesh` via reflection), but **running** the Round 3 benchmark requires checking out `g3/exact-arrangement-rational-hook-archive` until the pre-registered follow-up PR ([issue #3077](https://github.com/HarmenGrosseDeters/geometry3Sharp/issues/3077#issuecomment-7884021508)) lands.

See [docs/internal/design/MINKOWSKI_REDUCED_CONVOLUTION_SPIKE.md](https://github.com/HarmenGrosseDeters/geometry3Sharp/blob/f30fc4b172493fbbe0a9ee4e6cbbd556a96aa0eb/docs/internal/design/MINKOWSKI_REDUCED_CONVOLUTION_SPIKE.md) and [issue #3077](https://github.com/HarmenGrosseDeters/geometry3Sharp/issues/3077#issuecomment-7879551480).

**Verdict (Round 3): `stopped; kill-rule causes diagnosed (not confirmed by a fix); side-swap root cause not isolated`.** Against the `#3077` pre-registration, the kill rule fired on `1601406.stl` (**`34.56 s > 30 s`** at `3a3eee81`, `37.28 s` at `fb813447`, dominated by `patchGrp = 30.65 s`; diagnosed from timers/key construction as .NET `Int64.GetHashCode()` `a ^ b` hash collisions in `Dictionary<long, ...>`, not confirmed by a fix-and-rerun), and real-data cleanliness missed the `100 %` bar (**`12/14` clean** on Suite 1, **`23/26` clean** across all real runs; `196194`: `dropped=6, bEdges=10`, `904481`: `dropped=187, bEdges=243`, `112230`: `dropped=17, bEdges=17`, all `nmEdges=0`, all drops `NonManifoldID (-2)` on `(2,2)` pinch edges indicating a `z_min` side-swap whose root cause is not isolated, plus unsplit `DMesh3.AppendTriangle`). What the Round 3 measurements (collected on **`3a3eee81`**, before `bc05166c` moved rational pairs to serial `intersect_rational`) show: `32/32` finished without timeout, `6/6` canaries clean, `4/4` clean on `tet` (`770.0 ms`) and `ico` (`938.0 ms`), `0/1,917` membership mismatches, `0` arrangement-stage deduplicated boundary edges (`bE=0`, measured before patch extraction/`DMesh3` assembly) and `fb=0` on `32/32`, and Suite 1 median `1,888.5 ms` (`4.32×` vs Round 2 `9c0b7cdc` `8.16 s`; **`5.82×` non-interleaved ref** vs PR #3080 Path 2b `10.99 s`).

## Usage

When run against `master` without the archived hook, the program exits with code `1` and prints `ExactMeshArrangement.RationalMesh hook not found in geometry3Sharp; check out archive branch g3/exact-arrangement-rational-hook-archive (commit fb813447132f0bb7bb69f505cbfb2b4217e16cb3) to run Round 3.` To **run** Round 3, check out [`g3/exact-arrangement-rational-hook-archive`](https://github.com/HarmenGrosseDeters/geometry3Sharp/tree/g3/exact-arrangement-rational-hook-archive) (`fb813447132f0bb7bb69f505cbfb2b4217e16cb3`), then:

```bash
dotnet run -c Release --project benchmarks/MinkowskiConvolutionSpike -- --canaries-only
dotnet run -c Release --project benchmarks/MinkowskiConvolutionSpike -- --dir <thingi10k-dir> --files "<csv>" --tool cube|tet|ico --scale 0.02 --max-tris 2500 --timeout-sec 60 --repair-open
```

## Round 3 Measured Results (commit `3a3eee81`, 2026-12-20, Release, `net10.0`, Exact `RationalMesh`)

No mesh files or local paths are committed; `<thingi10k-dir>` denotes the local STL directory. All tables in this section come from commit **`3a3eee81`** (before `bc05166c` moved rational pairs to serial `intersect_rational`). Path 2b comparisons are **non-interleaved ref** runs from PR #3080.

### Procedural Canaries (commit `3a3eee81`, `--canaries-only`)

| Canary | TrisG | ExpectedVol | Superset (FG/VG/EG;P/fb) | ArrOut | Dedup (bE) | Patches/Cells (kept/flip/tiny) | Status | ms (conv/arr/cls/tot) | OutTris | Clean | Vol | RelVolErr | SupErr | Mem |
|---|---:|---:|---|---:|---:|---|---|---:|---:|---|---:|---:|---:|---|
| `cube+cube` | 12 | `8` | 12 (60/0/96;6/0) | 12 | 12 (0) | 1/2 (1/0/0) | `Success` | 258 (142/43/72) | 12 | clean | `8` | `0.00E+00` | `0.00E+00` | 0/60 |
| `lshape+cube` | 24 | `5.078125` | 20 (104/0/152;8/0) | 36 | 36 (0) | 1/2 (1/0/0) | `Success` | 24 (5/7/11) | 30 | clean | `5.078125` | `0.00E+00` | `4.44E-16` | 0/60 |
| `hollowbox+smallcube` | 24 | `87.75` | 72 (120/48/96;18/0) | 168 | 168 (0) | 10/20 (2/0/0) | `Success` | 137 (5/23/107) | 24 | clean | `87.75` | `0.00E+00` | `8.88E-16` | 0/60 |
| `hollowbox+largecube` | 24 | `343` | 36 (120/48/96;18/0) | 228 | 228 (0) | 81/30 (1/0/0) | `Success` | 55 (9/12/32) | 12 | clean | `343` | `0.00E+00` | `1.78E-15` | 0/60 |
| `sphere300+cube` (5 %, `CubeMapping`) | 300 | n/a | 300 (540/0/288;246/0) | 300 | 300 (0) | 1/2 (1/0/0) | `Success` | 147 (128/9/9) | 300 | clean | `5.731999436` | `0.00E+00` | `2.22E-16` | 0/60 |
| `sphere300+ico12` (5 %, `CubeMapping`) | 300 | n/a | 476 (372/32/264;338/0) | 476 | 476 (0) | 1/2 (1/0/0) | `Success` | 367 (330/16/21) | 476 | clean | `5.036986351` | `0.00E+00` | `4.44E-16` | 0/60 |

### 14 Thingi10K Models `<= 2,500` Triangles (commit `3a3eee81`, `--tool cube --scale 0.02 --timeout-sec 60 --repair-open`)

| Model | Tris | Superset (FG/VG/EG;P/fb) | ArrOut | Dedup (bE) | Patches/Cells (kept/flip/tiny) | Status | ms (conv/arr/cls/tot) | OutTris | Clean | Vol | SupErr | Mem |
|---|---:|---|---:|---:|---|---|---:|---:|---|---:|---:|---|
| `105338.stl` | 1044 | 1346 (2738/176/2920;623/0) | 2135 | 2135 (0) | 3/3 (2/0/0) | `Success` | 2077 (1082/761/234) | 1290 | clean | `4213.040461` | `7.11E-15` | 0/60 |
| `89518.stl` | 1048 | 2357 (1312/56/1620;1635/0) | 12773 | 12773 (0) | 273/93 (3/0/0) | `Success` | 1960 (303/491/1165) | 3568 | clean | `47922.33492` | `7.11E-15` | 0/60 |
| `106705.stl` | 1090 | 1819 (3358/184/3966;942/0) | 6437 | 6437 (0) | 31/15 (10/0/0) | `Success` | 1074 (559/404/110) | 3444 | clean | `24331.62048` | `1.42E-14` | 0/60 |
| `212133.stl` | 1152 | 2193 (2832/444/3336;942/0) | 5489 | 5489 (0) | 1/2 (1/0/0) | `Success` | 854 (382/259/212) | 2988 | clean | `0.254230375` | `2.22E-16` | 0/60 |
| `107068.stl` | 1214 | 1166 (4416/234/5164;269/0) | 3399 | 3399 (0) | 15/16 (3/0/0) | `Success` | 1296 (827/366/102) | 1740 | clean | `32209.87803` | `1.42E-14` | 0/60 |
| `196194.stl` | 1254 | 1917 (3564/428/3000;884/0) | 11550 | 11550 (0) | 230/77 (17/2/0) | `Success` | 1636 (737/448/451) | 2206 | not closed | `16816.88525` | `1.49E-13` | 0/60 |
| `1120771.stl` | 1416 | 2042 (4900/234/5604;741/0) | 10296 | 10296 (0) | 135/43 (33/0/0) | `Success` | 1637 (740/522/373) | 4074 | clean | `16606.97278` | `1.42E-14` | 0/60 |
| `904481.stl` | 1520 | 3020 (3984/634/5362;1323/0) | 12220 | 12220 (0) | 89/32 (70/46/0) | `Success` | 2479 (751/966/762) | 5561 | not closed | `42078.69476` | `2.84E-14` | 0/60 |
| `40614.stl` | 1544 | 2293 (4632/112/5494;1188/0) | 4665 | 4665 (0) | 12/5 (4/0/0) | `Success` | 2485 (1347/937/201) | 2962 | clean | `20398.98614` | `1.42E-14` | 0/60 |
| `44058.stl` | 1732 | 1754 (6880/256/8496;471/0) | 5352 | 5352 (0) | 1/2 (1/0/0) | `Success` | 2560 (1575/698/286) | 3728 | clean | `9615.918162` | `3.55E-15` | 0/60 |
| `129892.stl` | 1784 | 3060 (1790/36/1272;2386/0) | 7201 | 7201 (0) | 34/13 (1/0/0) | `Success` | 963 (310/211/441) | 4190 | clean | `0.07567439904` | `8.88E-16` | 0/60 |
| `78324.stl` | 2278 | 3955 (9056/1188/6924;770/0) | 17039 | 17039 (0) | 88/35 (23/0/0) | `Success` | 3433 (1535/1030/867) | 5438 | clean | `21726.63761` | `1.42E-14` | 0/60 |
| `110370.stl` | 2346 | 4437 (3758/362/3440;2981/0) | 21118 | 21118 (0) | 226/82 (16/0/0) | `Success` | 1817 (366/520/931) | 6292 | clean | `1477.462175` | `7.11E-15` | 0/60 |
| `98019.stl` | 2484 | 2630 (5690/1488/3990;749/0) | 13731 | 13731 (0) | 352/120 (21/0/0) | `Success` | 2092 (793/753/546) | 3202 | clean | `2054.095188` | `1.78E-15` | 0/60 |

Summary (`3a3eee81`): **`14/14` Success**, **`12/14` clean**, median **`1,888.5 ms`** (`5.82×` non-interleaved ref vs PR #3080 Path 2b `10.99 s`), max **`3,433 ms`**, mem mismatches **`0/840`** (`196194.stl`: `dropped=6 bEdges=10 nmEdges=0`; `904481.stl`: `dropped=187 bEdges=243 nmEdges=0`).

### Curved Scaling-Knee Models (commit `3a3eee81`, `--tool cube --scale 0.02 --timeout-sec 90 --repair-open`)

| Model | Tris | Superset (FG/VG/EG;P/fb) | ArrOut | Dedup (bE) | Patches/Cells (kept/flip/tiny) | Status | ms (conv/arr/cls/tot) | OutTris | Clean | Vol | SupErr | Mem |
|---|---:|---|---:|---:|---|---|---:|---:|---|---:|---:|---|
| `112230.stl` | 2692 | 2452 (10668/1234/8872;641/0) | 55523 | 55523 (0) | 3116/954 (287/2/0) | `Success` | 5983 (1253/1174/3556) | 4713 | not closed | `44882.69219` | `1.42E-14` | 0/60 |
| `129918.stl` | 3536 | 4546 (3536/36/974;4033/0) | 7483 | 7483 (0) | 1/2 (1/0/0) | `Success` | 691 (402/97/191) | 5522 | clean | `0.04284133926` | `1.78E-15` | 0/60 |
| `852088.stl` | 5434 | 5920 (6460/20/2134;5428/0) | 7037 | 7037 (0) | 1/2 (1/0/0) | `Success` | 1125 (638/139/347) | 6388 | clean | `72406.64674` | `1.42E-14` | 0/60 |
| `1601406.stl` | 14802 | 30439 (17678/986/16826;21812/0) | 130399 | 130399 (0) | 584/226 (25/0/0) | `Success` | 34562 (1567/1830/31164) | 45298 | clean | `2363105.66` | `5.68E-14` | 0/58 |

Summary (`3a3eee81`): **`4/4` Success**, **`3/4` clean**, median **`3,554.0 ms`**, max **`34,562 ms`**, mem mismatches **`0/238`** (`112230.stl`: `dropped=17 bEdges=17 nmEdges=0`). Non-interleaved ref ratios vs PR #3080 Path 2b: `112230.stl` `3.16×`, `129918.stl` `28.9×`, `852088.stl` `27.1×`, `1601406.stl` completes clean vs Path 2b Timeout `> 90 s`.

### Alternate Tools (`tet` and `ico`, commit `3a3eee81`, 4 models `<= 1,160` tris, `--scale 0.02 --timeout-sec 60 --repair-open`)

| Tool | Model | Tris | Superset (FG/VG/EG;P/fb) | ArrOut | Dedup (bE) | Patches/Cells (kept/flip/tiny) | Status | ms (conv/arr/cls/tot) | OutTris | Clean | Vol | SupErr | Mem |
|---|---|---:|---|---:|---:|---|---|---:|---:|---|---:|---:|---|
| `tet` | `105338.stl` | 1044 | 1119 (1884/11/822;655/0) | 1728 | 1728 (0) | 3/3 (2/0/0) | `Success` | 981 (368/368/244) | 1302 | clean | `4185.299215` | `3.55E-15` | 0/60 |
| `tet` | `89518.stl` | 1048 | 1843 (1130/12/842;1402/0) | 11332 | 11332 (0) | 56/24 (3/0/0) | `Success` | 1100 (153/310/636) | 2826 | clean | `47348.52657` | `7.11E-15` | 0/60 |
| `tet` | `106705.stl` | 1090 | 1876 (1694/36/1364;1044/0) | 6068 | 6068 (0) | 28/11 (1/0/0) | `Success` | 559 (245/219/95) | 3272 | clean | `23517.34837` | `7.11E-15` | 0/60 |
| `tet` | `212133.stl` | 1152 | 1845 (1696/8/1090;1008/0) | 4349 | 4349 (0) | 1/2 (1/0/0) | `Success` | 482 (171/183/127) | 2768 | clean | `0.2491993873` | `2.22E-16` | 0/60 |
| `ico` | `105338.stl` | 1044 | 1579 (1866/64/1256;887/0) | 2532 | 2532 (0) | 1/2 (1/0/0) | `Success` | 1124 (580/377/166) | 1850 | clean | `3934.645394` | `3.55E-15` | 0/60 |
| `ico` | `89518.stl` | 1048 | 2663 (1154/58/1642;1833/0) | 10920 | 10920 (0) | 27/12 (2/0/0) | `Success` | 959 (214/248/496) | 4832 | clean | `44686.02938` | `7.11E-15` | 0/59 |
| `ico` | `106705.stl` | 1090 | 2921 (1842/222/2446;1598/0) | 7810 | 7810 (0) | 4/3 (1/0/0) | `Success` | 917 (492/233/191) | 4632 | clean | `20595.06981` | `7.11E-15` | 0/60 |
| `ico` | `212133.stl` | 1152 | 2539 (1872/46/1864;1363/0) | 5656 | 5656 (0) | 1/2 (1/0/0) | `Success` | 552 (224/128/199) | 3626 | clean | `0.2298341085` | `2.22E-16` | 0/60 |

Summary (`3a3eee81`): **`tet` `4/4` Success, `4/4` clean, median `770.0 ms` (`8.30×` non-interleaved ref vs Path 2b), `0/240` mem**; **`ico` `4/4` Success, `4/4` clean, median `938.0 ms` (`8.45×` non-interleaved ref vs Path 2b), `0/239` mem**.

## Local Diagnosis (`#3077`, commit `fb813447`, `Release`, `net10.0`, `cube` 2 %)

Full output posted on [issue #3077](https://github.com/HarmenGrosseDeters/geometry3Sharp/issues/3077#issuecomment-7884021508).

### `cls` Sub-Phase Timers (commit `fb813447`)

| Model | `conv` (ms) | `arr` (ms) | `cls` (ms) | `tot` (ms) | `patchGrp` | `fanSort` | `rayBuild` | `rayCasts` | `isInSum` | `assemble` |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| `1601406.stl` | 1,844 | 2,383 | 33,054 | 37,282 | **30,651.6** (92.7 %) | 106.0 | 188.1 | 45.6 | 20.7 | 1,146.7 |
| `112230.stl` | 1,264 | 1,249 | 3,534 | 6,047 | **2,445.1** (69.2 %) | 125.1 | 117.5 | 350.4 | 49.8 | 352.2 |
| `904481.stl` | 517 | 707 | 908 | 2,133 | 203.8 (22.4 %) | 7.9 | 9.6 | 1.2 | 0.2 | **586.9** (64.6 %) |
| `196194.stl` | 693 | 637 | 806 | 2,136 | 311.8 (38.7 %) | 32.0 | 66.2 | 31.1 | 6.6 | 308.6 |
| `105338.stl` | 798 | 344 | 129 | 1,271 | 36.5 | 0.7 | 24.5 | 0.5 | 0.1 | 55.2 |

Diagnosed cause (not confirmed by a fix): `Dictionary<long, ...>` keyed by `UndirectedKey(a, b) = ((long)min << 32) | (uint)max` triggers .NET `Int64.GetHashCode() == a ^ b` hash-table collisions on adjacent vertex indices (no fix-and-rerun recorded here). On `1601406.stl`, `arr` also rose `+0.55 s` (`1,830 ms` at `3a3eee81` → `2,383 ms` at `fb813447`) from moving rational pairs to serial `intersect_rational`.

### Pre-Assembly `keptTris` Closedness Audit (commit `fb813447`)

| Model | `kept` | `deg1` | `d2_good` | `d2_sameDir` | `deg3` | `d4_pinch (2,2)` | `drop` (`errNM=-2`) | `dropFlip` | `crossGe3` |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| `196194.stl` | 2,228 | 0 | 3,336 | 0 | 0 | **3** | **6** | 6 | 3 |
| `904481.stl` | 6,078 | 0 | 8,913 | 0 | 0 | **102** | **187** | 184 | 102 |
| `112230.stl` | 4,766 | 0 | 7,129 | 0 | 0 | **10** | **17** | 17 | 10 |
| `1601406.stl` | 45,408 | 0 | 68,112 | 0 | 0 | 0 | 0 | 0 | 0 |
| `105338.stl` | 1,290 | 0 | 1,935 | 0 | 0 | 0 | 0 | 0 | 0 |

All dropped triangles fail with `DMesh3.NonManifoldID` (`-2`) strictly on `(2,2)` degree-4 pinch edges between `dec = +1` and `dec = -1` patches (`crossGe3 == d4_pinch`), with sampled flipped patches on global `z_min` exterior planes (`inP=True`, `inN=False`), indicating a cell-graph/orientation side-swap on coplanar/sliver seam edges compounded by raw `DMesh3.AppendTriangle` lacking seam vertex splitting.

## Prior Baselines (Rounds 1 & 2)

- **Round 2 (commit `9c0b7cdc`, dirty-polygon peeling into `double` `DMesh3`):** Suite 1 `12/14` Success (`2` timeouts: `1120771`, `78324`), `10/14` clean, completed median `8,157.0 ms` (max `59,483 ms`), mem `2/720`; Suite 2 median `26,680.5 ms` (`112230`: `50,323 ms`, `129918`: `649 ms`, `852088`: `3,038 ms`, `1601406`: `78,862 ms` clean); `tet` `4/4` Success (`3/4` clean, `873.0 ms`); `ico` `4/4` Success (`3/4` clean, `958.5 ms`).
- **Pre-peel `PlanarUnion2D` (`fb = 0`, rounding `ep.W > 1` directly to `double`):** Suite 1 ran `14/14` Success in `852 ms` median, `1601406.stl` in `17.80 s`, but only `3/14` clean (`189/840` mem mismatches) due to 0.5-ulp rounding cracks.
- **Round 1 baseline (commit `8316c69f`, no `PlanarUnion2D`, no cell graph):** Suite 1 `7/14` Success (`7` Timeout `> 60 s`), `5/14` clean, completed median `23,581 ms`, mem `1/420`; `129918.stl` `1,518 ms`; `852088.stl` `43,727 ms`; `112230.stl` / `1601406.stl` Timeout `> 45 s`.
