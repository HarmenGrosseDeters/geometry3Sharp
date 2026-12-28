# Feature 2 Robustness Baseline: `PointCloudSurface` and `PointCloudNormals` (`#3426`)

- **Branch / data commit:** `bughunt-g5-pointcloud-robust` (base `origin/master` `517c78be7b4c4fe340b926405160a89a6cb65d64`; harness `dce7ca1a6e9b4a73d1bb424b427bf6646a78fa4c`; raw census `gh_rows.jsonl` `54037cb0d43d30219c936d6ce147199529b4aa41`). Zero library changes in this branch (`mesh_ops/`, `math/`, `clean_models.csv` untouched).
- **Pre-registration:** `#3426`, comment `8158383604` (posted before measuring).
- **GitHub Actions census:** run `52352367763` (`10/10` jobs `success`, `2,400 / 2,400` rows, `0` timeouts / errors / `GridTooLarge`; preceded by 5-model pilot `52346713730`, `4/4` `success`).
- **Synthetic judge gate (`PointCloudRobustHarness --gate` / `canary-pc`):** `15/15` PASS, `0` FAIL (5 known-answer + 10 planted wrong results including `planted_self_crossing`).
- **Sample:** `100` unique models from `clean_models.csv` (`tools/PointCloudRobustHarness/sample_100_clean.csv`, `1,010` to `17,988` triangles, median `2,628`, zero overlap with earlier `#3426`/`#3444` models). `24` arms per model: `3` densities (`3000`, `10000`, `25000`) x `4` patterns (`even`, `random`, `scan-line`, `scan-line+sc`) x `2` noise levels (`0`, `0.25` nominal spacings). Sampling seed `101`.
- **Held-out data:** YCB objects `002, 004, 007, 010, 022, 029, 036, 052, 056, 077` were not opened or touched.
- **Stopped ideas (not repeated):** rigid ICP alignment of views, MLS merging of doubled layers, opposite-normals signal, Hoppe 1992 MST propagation, winding-number sign flipping, `ProbeFactor = 0.5`, iPSR.
- **Mark:** `[Experimental("G3EXP001")]` stays on `PointCloudNormals` and `PointCloudSurface`.

## 1. Exact Calls and Options

Matching `docs/examples/PointCloudExample.cs`, every arm ran plain defaults:

- `even`, `random`, `scan-line`: `new PointCloudSurface(points).Compute()`
- `scan-line+sc`: `new PointCloudSurface(points) { ScannerPositions = cloud.ScannerPositions }.Compute()`

All options left at their defaults:
- `PointCloudSurface`: `CubeSize = 0` (`Spacing / 2.5`), `HoleFactor = 1.5`, `MinComponentAreaFraction = 0.05`, `MaxGridNodes = 20000000`, `MaxUncoveredFraction = 0.01`, `CoverFactor = 4`, `Alpha = 0`, `Offset = 0`, `Parallel = true`.
- `PointCloudNormals` (constructed internally by `PointCloudSurface`): `Neighbors = 16`, `Orient = true`, `Alpha = 0`, `Offset = 0`, `OffsetDivisor = 30`, `SpacingFactor = 2.5`, `NoiseFactor = 6.5`, `ProbeFactor = 1.5`, `MinConfidentFraction = 0.9`, `MaxEscalations = 3`, `EscalationFactor = 1.6`, `MaxSteinerPoints = 2000000`, `MaxBlockedFraction = 0.04`, `CheckScannerAgainstProbes = true`, `Parallel = true`.

## 2. Headline Counts and Judge Blind-Spot Disclosure

| Metric | Pre-registered judge | Adjusted for hollow-shell defect |
|---|---|---|
| Total rows (`100` models x `24` arms) | `2,400` | `2,400` |
| `ok` (`Success` and passes judge) | `1,081` (`45.0%`) | `950` (`39.6%`) |
| `refused` (non-`Success` status) | `1,261` (`52.5%`) | `1,261` (`52.5%`) |
| `silent-wrong` (`Success` and fails) | `58` (`2.4%`, `19` unique models) | `189` (`7.9%`, `52` unique models) |

Pre-registered `silent-wrong` breakdown (`58` rows): `45 silent-wrong-normals`, `7 silent-wrong-surface`, `6 silent-wrong-both`.

Refusal breakdown (`1,261` rows): `1,060 AmbiguousOrientation`, `88 ScannerContradicts` (of which `84` exceeded `MaxBlockedFraction = 4%` and `4` fired `CheckScannerAgainstProbes`), `73 NotClean`, `40 DataDropped`, `0 GridTooLarge`.

**Hollow-shell judge blind spot discovered after the run:**
On `scan-line+sc`, `137 / 398` (`34.4%`; `45` unique models) `Success` rows have both `vol_rel_err < -0.25` (range `-0.869` to `-0.255`, median `-0.563`) and `wrap_area_frac > 0.30` (range `0.310` to `0.516`, median `0.452`). Of these `137` rows, **`135 / 137` have accurate normals (`wrong_frac <= 0.02`)**, yet **`131 / 137` passed the pre-registered distance-only judge as `ok`** because both the outer skin and the spurious inner skin sit within `3` point spacings of the true surface. Only `6` failed `out-to-in-p95`. By density in `scan-line+sc`:
- `n = 3000`: `13 / 119` (`10.9%`) hollow
- `n = 10000`: `49 / 136` (`36.0%`) hollow
- `n = 25000`: `75 / 143` (`52.4%`) hollow
- `even` (`0/290`), `random` (`0/293`), and `scan-line` without scanners (`0/158`): **`0` hollow shells.**

**Geometry invariants on all `1,139` `Success` rows (standalone exact `BigInteger` judge):**
- `open_edges == 0`: **`1,139 / 1,139`**
- `crossing_pairs == 0`: **`1,139 / 1,139`**
- `coplanar_pairs == 0`: **`1,139 / 1,139`**
- `comp_count == 1`: **`1,139 / 1,139`**

**`SecondSheetSuspected` mark on normal-wrong `Success` rows:**
- All normal-wrong `Success` rows: `9 / 51` marked (`42 / 51` unmarked).
- Without scanners (where the mark is active): `9 / 43` marked (`34 / 43` unmarked).
- False alarms on `ok` rows without scanners: `24 / 697`.

## 3. Thick-Clean Bar Check (`>= 95%` Right and `0` Silent Wrong, `noise = 0`)

**Bar NOT met** on any slice definition:

| Slice (`noise = 0`) | Pattern | Total | `ok` (pre-reg) | `refused` | `sw` (pre-reg) | Hollow (`vErr<-0.25 & wrap>0.30`) |
|---|---|---:|---:|---:|---:|---:|
| `min_wall_s > 3` | all | 175 | 130 (`74.3%`) | 44 | 1 | 22 |
| `min_wall_s > 3` | `even` | 35 | 33 (`94.3%`) | 2 | 0 | 0 |
| `min_wall_s > 3` | `random` | 32 | 30 (`93.8%`) | 2 | 0 | 0 |
| `min_wall_s > 3` | `scan-line` | 54 | 24 (`44.4%`) | 30 | 0 | 0 |
| `min_wall_s > 3` | `scan-line+sc` | 54 | 43 (`79.6%`) | 10 | 1 | 22 |
| `thick_frac >= 0.99` | all | 356 | 271 (`76.1%`) | 83 | 2 | 42 |
| `thick_frac >= 0.99` | `even` | 86 | 78 (`90.7%`) | 8 | 0 | 0 |
| `thick_frac >= 0.99` | `random` | 84 | 77 (`91.7%`) | 7 | 0 | 0 |
| `thick_frac >= 0.99` | `scan-line` | 93 | 41 (`44.1%`) | 52 | 0 | 0 |
| `thick_frac >= 0.99` | `scan-line+sc` | 93 | 75 (`80.6%`) | 16 | 2 | 42 |
| `p05_wall_s > 3` | all | 559 | 398 (`71.2%`) | 150 | 11 | 54 |
| `p05_wall_s > 3` | `even` | 137 | 118 (`86.1%`) | 15 | 4 | 0 |
| `p05_wall_s > 3` | `random` | 136 | 119 (`87.5%`) | 15 | 2 | 0 |
| `p05_wall_s > 3` | `scan-line` | 143 | 53 (`37.1%`) | 89 | 1 | 0 |
| `p05_wall_s > 3` | `scan-line+sc` | 143 | 108 (`75.5%`) | 31 | 4 | 54 |

Even excluding unassisted `scan-line` (`even` + `random` + `scan-line+sc`), `min_wall_s > 3` is `106/121` (`87.6%`, `1` pre-reg `sw`, `22` hollow) and `thick_frac >= 0.99` is `230/263` (`87.5%`, `2` pre-reg `sw`, `42` hollow).

## 4. Quality Metrics on `Success` Rows (by Pattern x Density x Noise)

Distances are in units of `Spacing` (`p50o_m` = median of `p50_out_s`, `p95o_m` = median of `p95_out_s`, `p95o_95` = 95th percentile of `p95_out_s`, `p50i_m` = median of `p50_in_s`, `p95i_m` = median of `p95_in_s`, `|vE|_m` = median `|vol_rel_err|`, `wrap_m` = median `wrap_area_frac`, `strict` = strict surface pass without missing-patch allowance).

| Pattern | `n` | Noise | `ok` | `sw` | `ref` | Hollow | `p50o_m` | `p95o_m` | `p95o_95` | `p50i_m` | `p95i_m` | `|vE|_m` | `wrap_m` | `strict` |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| `even` | 3000 | 0.00 | 23 | 5 | 72 | 0 | 0.024 | 0.173 | 0.378 | 0.023 | 0.249 | 0.010 | 0.000 | 28/28 |
| `even` | 3000 | 0.25 | 25 | 4 | 71 | 0 | 0.108 | 0.335 | 1.627 | 0.101 | 0.334 | 0.004 | 0.000 | 29/29 |
| `even` | 10000 | 0.00 | 49 | 3 | 48 | 0 | 0.022 | 0.144 | 0.295 | 0.023 | 0.185 | 0.008 | 0.000 | 51/52 |
| `even` | 10000 | 0.25 | 46 | 2 | 52 | 0 | 0.103 | 0.322 | 0.409 | 0.094 | 0.303 | 0.006 | 0.000 | 47/48 |
| `even` | 25000 | 0.00 | 63 | 3 | 34 | 0 | 0.023 | 0.117 | 0.219 | 0.023 | 0.142 | 0.006 | 0.000 | 65/66 |
| `even` | 25000 | 0.25 | 65 | 2 | 33 | 0 | 0.100 | 0.311 | 0.371 | 0.092 | 0.290 | 0.004 | 0.000 | 67/67 |
| `random` | 3000 | 0.00 | 23 | 6 | 71 | 0 | 0.037 | 0.229 | 2.243 | 0.037 | 0.300 | 0.017 | 0.002 | 29/29 |
| `random` | 3000 | 0.25 | 25 | 3 | 72 | 0 | 0.118 | 0.363 | 1.502 | 0.108 | 0.386 | 0.017 | 0.002 | 28/28 |
| `random` | 10000 | 0.00 | 49 | 3 | 48 | 0 | 0.035 | 0.194 | 0.333 | 0.037 | 0.250 | 0.013 | 0.002 | 51/52 |
| `random` | 10000 | 0.25 | 49 | 2 | 49 | 0 | 0.108 | 0.352 | 0.569 | 0.101 | 0.333 | 0.011 | 0.002 | 50/51 |
| `random` | 25000 | 0.00 | 63 | 3 | 34 | 0 | 0.036 | 0.161 | 0.273 | 0.037 | 0.185 | 0.010 | 0.002 | 65/66 |
| `random` | 25000 | 0.25 | 65 | 2 | 33 | 0 | 0.106 | 0.331 | 0.387 | 0.102 | 0.314 | 0.008 | 0.002 | 67/67 |
| `scan-line` | 3000 | 0.00 | 23 | 1 | 76 | 0 | 0.044 | 0.420 | 1.415 | 0.055 | 1.406 | 0.096 | 0.009 | 18/24 |
| `scan-line` | 3000 | 0.25 | 25 | 2 | 73 | 0 | 0.091 | 0.406 | 1.629 | 0.105 | 1.358 | 0.061 | 0.007 | 21/27 |
| `scan-line` | 10000 | 0.00 | 25 | 1 | 74 | 0 | 0.054 | 0.349 | 2.464 | 0.057 | 0.681 | 0.031 | 0.021 | 20/26 |
| `scan-line` | 10000 | 0.25 | 26 | 0 | 74 | 0 | 0.092 | 0.399 | 2.509 | 0.093 | 0.636 | 0.029 | 0.019 | 21/26 |
| `scan-line` | 25000 | 0.00 | 27 | 1 | 72 | 0 | 0.059 | 0.522 | 2.415 | 0.061 | 0.529 | 0.021 | 0.045 | 21/28 |
| `scan-line` | 25000 | 0.25 | 26 | 1 | 73 | 0 | 0.097 | 0.457 | 2.545 | 0.091 | 0.519 | 0.024 | 0.042 | 21/27 |
| `scan-line+sc` | 3000 | 0.00 | 57 | 5 | 38 | 6 | 0.084 | 0.669 | 2.152 | 0.075 | 0.594 | 0.124 | 0.015 | 61/62 |
| `scan-line+sc` | 3000 | 0.25 | 57 | 0 | 43 | 7 | 0.127 | 0.645 | 2.214 | 0.133 | 0.619 | 0.104 | 0.022 | 56/57 |
| `scan-line+sc` | 10000 | 0.00 | 65 | 4 | 31 | 25 | 0.097 | 1.259 | 2.280 | 0.067 | 0.719 | 0.184 | 0.244 | 65/69 |
| `scan-line+sc` | 10000 | 0.25 | 66 | 1 | 33 | 24 | 0.144 | 1.165 | 2.290 | 0.110 | 0.696 | 0.203 | 0.285 | 64/67 |
| `scan-line+sc` | 25000 | 0.00 | 71 | 2 | 27 | 41 | 0.136 | 1.440 | 2.129 | 0.066 | 0.622 | 0.498 | 0.425 | 58/73 |
| `scan-line+sc` | 25000 | 0.25 | 68 | 2 | 30 | 34 | 0.206 | 1.657 | 2.306 | 0.101 | 0.618 | 0.241 | 0.411 | 58/70 |

**Timings (GH runner):** model wall time (`100` models, `24` arms each) `min = 7.8 s`, `p50 = 195.7 s`, `p90 = 300.0 s`, `max = 429.9 s`; single `PointCloudSurface.Compute()` eval (`2,400` rows) `p50 = 885 ms`, `p95 = 18.1 s`, `max = 43.9 s`.

## 5. Sorted Table of Causes (Largest First, with Verified Diagnostics)

| # | Cause | Census count | Actionable? | Verified root cause |
|---|---|---:|---|---|
| 1 | **`scan-line+sc` hollow double-walled shell (`Wrap` never escalated with `ScannerPositions`)** | **`137` `Success` rows (`45` models; `6` pre-reg `sw`, `131` missed by distance-only judge; `42/77` thick-clean)** | **Yes (largest defect)** | `mesh_ops/PointCloudNormals.cs:371` skips alpha escalation whenever `toScanner != null`. With small `Alpha = 2.5 * Spacing`, the wrap dives through scan-shadow gaps and hugs the surface as a hollow skin (`wrapVolErr = -95%..-97%`). `PointCloudSurface` then uses `wrapField > 0` outside the `HoleFactor * spacing` data band, hollowing out the solid while normals are right (`135/137` have `wf <= 0.02`). **Confirmed by synthetic reproducer and A/B on real model `67408`:** see below. |
| 2 | **`even`/`random` `2–6%` wrong normals on local creases / thin ends (unconfident fallback passes `90%` threshold)** | **`15` pre-reg `sw` rows** (`135218`, `37272`, `67408`, `44058`, `255172`, `118290`) | Partially (contract / warning) | Diagnosed `135218` `even` `n=10000` (`wf = 0.0582`, `2nd = False`): `conf = 0.9115 >= 0.90` (`unconf = 885`). Of `582` wrong points, **`529` (`91%`) were already marked `Confident = false`** and got their wrong sign from the ambiguous nearest-wrap-point fallback; only `53` were confident. Surface error stayed tiny (`vErr = -0.002`). |
| 3 | **Thin/hollow shells `< 1` spacing filled solid (known `< 2.5 * Spacing` limit, `SecondSheetSuspected` misses some)** | **`15` pre-reg `sw` rows** (`84737`, `296801`, `130788`) | Warning / documented limit | `84737` (`p05_wall_s = 0.24–0.70`, `wf = 0.49–0.51`, `vErr = +8.91..+10.31`); `296801` (`even`/`random` `n=3000, noise=0.25`, `wf = 0.44`, `vErr = +3.0`, `SecondSheetSuspected = False`); `130788` (`vErr = +4.86..+5.63`). `SecondSheetSuspected` marks `8/10` on `84737`, `1/3` on `130788`, `0/2` on `296801`. |
| 4 | **Thin-region PCA straddle (`even`/`random`, `thick_wrong_frac < 2%`)** | **`10` pre-reg `sw` rows** (`1582393`, `44951`) | Documented limit | Only points in regions thinner than `3` spacings flip; thick regions have `twf = 0.0000–0.0075` and `|vErr| <= 1.3%`. |
| 5 | **`scan-line+sc` grazing-angle PCA tilt flipping `dot(n_pca, toScanner)`** | **`8` pre-reg `sw` rows** (`124041`, `109130`, `97660`, `39025`, `1207664`, `67408`; incl. thick-clean `124041`) | Minor / borderline | Diagnosed `124041` `scan-line+sc` `n=3000` (`pts = 450`, `thick_frac = 1.0`, `wf = 0.0467`, `conf = 0.9000`): all `21/21` wrong points truly face the scanner (`n_true.toSc > 0`), `19/21` are grazing (`n_true.toSc < 0.2`, median `0.065`), and slight PCA tilt (`|n_pca.n_true|` median `0.977`) flips the sign. `16/21` were already marked unconfident (`|cos| < 0.2`); `conf` hit `0.9000` exactly. |
| 6 | **`scan-line` (no scanners) normals/surface** | **`4` pre-reg `sw` rows** (`37272`, `225977`, `78733`) | Over-bridged shadows | Unassisted `scan-line` escalates `Alpha` aggressively to bridge missing views (`37272` `n=10000`: `esc=3`, `alpha=12.78`, `inwardInWrap=1.000`, `vErr=+0.273`), filling deep cavities/slots. |
| 7 | **Thick-clean refusals: `ScannerContradicts` on grazing rays** | **`6` thick-clean `scan-line+sc` refusals** (`88` total across all rows) | Known trade-off (documented) | Diagnosed `65612` `scan-line+sc` `n=10000` (`pts = 8034`, `blk = 391`): **`302/302` (`100%`)** brute-force-checked blocked points are grazing rays (`n_true.toSc` `p10/p50/p90 = 0.094/0.126/0.128`) hitting a coplanar neighbor on the **same face** (`n_i.n_blocker` `p10/p50/p90 = 0.997/1.000/1.000`) at `1.60–2.36` spacings (`< 3s`). |
| 8 | **Thick-clean refusals: `AmbiguousOrientation` / `NotClean` on multi-component models** | **`15` thick-clean `even`/`random` refusals** (`75282`, `39025`, `106784`, `37289`, `37967`, `67408`, `70043`) | Honest contract refusals | Diagnosed `75282` `even` `n=25000`: `3` disconnected components merged into `1` wrap (`esc=3`, `probe=10.54`, `bothOut=4761`, `bothIn=3991`, `conf=0.5657`, `3094/10857` unconfident points wrong — refusal was right). Diagnosed `39025` `even` `n=25000`: `2` equal valid closed components (`areas = 1116, 1116`, `wf = 0.0004`, `uncov = 0`) — honest single-component contract refusal. |

### Verified Cause #1 Evidence (Hollow-Shell Reproducer & Controlled A/B)

| Case | `useScanners` | `Status` | `esc` | `UsedAlpha` | `Spacing` | `wrong_frac` | `wrapVolErr` | `resVolErr` | `WrapAreaFraction` | `inwardInWrap` |
|---|---|---|---:|---:|---:|---:|---:|---:|---:|---:|
| Synthetic sphere `R=10`, cap hole `r=2.5` (`4,330` pts) | `false` | `Success` | 2 | 3.4593 | 0.5405 | 0.0000 | +0.017 | -0.007 | 0.0077 | 1.0000 |
| Synthetic sphere `R=10`, cap hole `r=2.5` (`4,330` pts) | `true` | `Success` | **0** | **1.3513** | 0.5405 | 0.0000 | **-0.973** | **-0.771** | **0.4849** | **0.0000** |
| Real `67408` `scan-line` `n=25000` (same `13,210` pts) | `false` | `Success` | 1 | 2.3656 | 0.5914 | 0.0003 | +0.067 | +0.018 | 0.0377 | 0.9999 |
| Real `67408` `scan-line` `n=25000` (same `13,210` pts) | `true` | `Success` | **0** | **1.4785** | 0.5914 | 0.0004 | **-0.951** | **-0.810** | **0.4781** | **0.1466** |
| Real `37272` `scan-line` `n=25000` (`26,208` pts) | `true` | `Success` | **0** | **1.9792** | 0.7917 | 0.0008 | **-0.970** | **-0.769** | **0.4772** | **0.1108** |
| Real `37272` `scan-line` `n=10000` (`10,742` pts) | `false` | `Success` | 3 | 12.7838 | 1.2484 | 0.0367 | +0.364 | +0.273 | 0.1274 | 1.0000 |

## 6. Visual Inspection of Cut Pictures (`8` Random + Diagnostic Cuts)

Rendered orthogonally (`Z` and `X` center planes; truth in dark gray, `PointCloudSurface` result in blue, `NormalsStage.Wrap` in orange dashed) and inspected visually; PNGs were kept only in scratch and not committed. Random selection used seed `20261228`, `density = 10000`, `noise = 0`, `2` `Success` rows per arm from `sample_100_clean.csv`.

| Cut | Model / Arm | `vErr` | `wrapArea` | `wf` | What a user sees |
|---|---|---:|---:|---:|---|
| 1/8 | `135218` `even` | -0.002 | 0.002 | 0.0582 | Tight match to U-bracket; visibly sharper than wrap in the concave semicircle despite 5.8% unconfident/corner wrong normals. |
| 2/8 | `131602` `even` | -0.010 | 0.000 | 0.0057 | **Clear gain over wrap:** orange wrap fillets diagonally across T-junction inside corners; blue snaps crisply into corners. |
| 3/8 | `343544` `random` | -0.024 | 0.002 | 0.0039 | Crescent outline and mounting hole match well; tiny embossed cutout text is partially rounded/bridged; sharp thickness corners round to `CubeSize`. |
| 4/8 | `894833` `random` | -0.013 | 0.002 | 0.0000 | **Clear gain over wrap:** tracks all three concave lobes and inner notches cleanly where the wrap bridges across them. |
| 5/8 | `37967` `scan-line` | +0.295 | 0.107 | 0.0178 | Outer silhouette tightens over wrap, **but** both un-scanned interior rectangular pockets are filled solid (one tiny bubble inside right pocket). |
| 6/8 | `697211` `scan-line` | +0.074 | 0.056 | 0.0084 | Outer contour hugs truth cleanly, **but** un-scanned circular through-holes are filled/plugged. |
| 7/8 | `243015` `scan-line+sc` | +0.165 | 0.011 | 0.0048 | Much tighter than the jagged bridged wrap above the channels, **but** deep un-scanned undercut channels and holes are filled. |
| 8/8 | `254558` `scan-line+sc` | +0.031 | 0.021 | 0.0000 | Outer silhouette beats wrap at T-junction fillets, **but** narrow through-slots are bridged shut (tiny pinch inside gap). |
| diag | synth sphere hole `no-sc` vs `+sc` | -0.007 vs -0.771 | 0.008 vs 0.485 | 0.0000 | Solid sphere bridging the cap hole vs **completely hollow double-walled shell** entered through the cap hole. |
| diag | `37272` `scan-line` `10k` vs `+sc 25k` | +0.273 vs -0.769 | 0.127 vs 0.477 | 0.0367 vs 0.0008 | Filled interior slot (`esc=3`) vs **razor-thin hollow double-walled shell** with scalloped inner lobes (`esc=0`). |
| diag | `67408` `scan-line` `25k` `no-sc` vs `+sc` | +0.018 vs -0.810 | 0.038 vs 0.478 | 0.0003 vs 0.0004 | Solid faithful part (`esc=1`) vs **completely hollow box shell** (`esc=0`) on the exact same cloud. |

**User-visible verdict:** On clean `even`/`random` clouds (`4/4`), users clearly see the gain over the raw alpha wrap (`|vErr| <= 2.4%`, crisp concave features). On `scan-line` clouds, occluded pockets fill, and when `ScannerPositions` prevents alpha escalation (`137/398` `scan-line+sc` `Success` rows), the part visibly collapses into a hollow shell — an unmistakable silent fault.

## 7. Next Steps Completed

1. Fixed **Cause #1** in PR `#4568` (`fix/g5-pointcloud-hollow-wrap` @ `2343f0ee4f330ed67231bd7bdc003e62ddd21b91`, merged into `bughunt-g5-pointcloud-robust` for re-measurement).
2. Re-measured all `2,400` cases with the upgraded `hollow-volume-loss` judge (`vol_rel_err < -0.25`, `16/16` canary gate) on GitHub Actions run `52379774767` (Section 8).
3. Evaluated Phase 2 real scans with known scanner positions, strictly excluding held-out YCB objects `002, 004, 007, 010, 022, 029, 036, 052, 056, 077` (Section 9).

## 8. Before vs After PR `#4568` — 100-Model GH Census

Both runs evaluated the exact same `100` Thingi10K IDs (`sample_100_clean.csv`, `2,400` rows, `8` shards, plain defaults matching `docs/examples/PointCloudExample.cs`):

- **Before (`master` baseline):** GH run `52352367763` (`10/10` jobs `success`, `15/15` canary gate, `~65 min`), saved in `gh_rows.jsonl`.
- **After (`PR #4568` + upgraded judge):** GH run `52379774767` (`10/10` jobs `success`, `20:31:54Z -> 21:19:45Z`, `~48 min`, `GATE SUMMARY: 16/16 PASS, 0 FAIL` in all `8` shard logs, `0` errors/timeouts), saved in `gh_rows_after_pr4568.jsonl`.

### Headline Verdicts (`N = 2,400`, same upgraded judge incl. `vol_rel_err < -0.25`)

| Metric | Before (`52352367763`) | After PR `#4568` (`52379774767`) | Delta |
|---|---:|---:|---:|
| `ok` | `938` (`39.1%`) | **`1,053` (`43.9%`)** | **`+115`** |
| `refused` | `1,261` (`52.5%`) | `1,264` (`52.7%`) | `+3` |
| `silent-wrong-normals` | `43` | `43` | `0` |
| `silent-wrong-surface` | `150` | **`33`** | **`-117`** |
| `silent-wrong-both` | `8` | `7` | `-1` |
| Total `silent-wrong` | `201` (`8.4%`) | **`83` (`3.5%`)** | **`-118` (`-58.7%`)** |
| `hollow` (`Success` & `vol_rel_err < -0.25`) | `149` *(145 wrap-entered, 4 `wrapA=0`)* | **`4`** *(all 4 `wrapA=0` at `n=3000`)* | **`-145` (`100%` of wrap-entered fixed)** |
| `open_edges > 0` / `crossing_pairs > 0` / `coplanar_pairs > 0` / `comp_count != 1` | `0 / 0 / 0 / 0` (`1,139` `Success`) | **`0 / 0 / 0 / 0` (`1,136` `Success`)** | clean |

*(Under the original pre-registered judge without `hollow-volume-loss`: `ok` `1,081 -> 1,057`, `refused` `1,261 -> 1,264`, `silent-wrong` `58 -> 79`. Earlier Section 5 cited `137` hollow shells using the tighter `wrap_area_frac > 0.30` filter; across all `Success` rows with `vol_rel_err < -0.25`, `145` had `wrap_area_frac > 0` and all `145` were eliminated with `0` new hollow shells.)*

### By Pattern (Upgraded Judge)

| Pattern | `N` | `ok` (B → A) | `refused` (B → A) | `sw` (B → A) | `hollow` (B → A) | `succ_med_ms` (B → A) | `p95o_med` (B → A) | `|vErr|_p95` (B → A) | `wrapA_med` (B → A) |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| `even` | `600` | `271 → 271` | `310 → 310` | `19 → 19` | `0 → 0` | `8,453 → 8,119` | `0.287 → 0.287` | `0.019 → 0.019` | `0.0001 → 0.0001` |
| `random` | `600` | `274 → 274` | `307 → 307` | `19 → 19` | `0 → 0` | `8,489 → 8,508` | `0.309 → 0.309` | `0.028 → 0.028` | `0.0017 → 0.0017` |
| `scan-line` | `600` | `152 → 152` | `442 → 442` | `6 → 6` | `0 → 0` | `2,028 → 2,128` | `0.448 → 0.448` | `0.461 → 0.461` | `0.0192 → 0.0192` |
| `scan-line+sc` | `600` | **`241 → 356`** | `202 → 205` | **`157 → 39`** | **`149 → 4`** | **`2,431 → 1,954`** | **`1.308 → 0.430`** | `0.764 → 2.026` | **`0.1993 → 0.0000`** |

- **Non-scanner invariance:** **`0 / 1,800`** rows in `even`, `random`, or `scan-line` (`no-sc`) changed status, verdict, `vol_rel_err`, `wrap_area_frac`, or `p95_out_s`.
- **Speed on `scan-line+sc`:** across `384` paired `Success` rows, total runtime dropped **`1,640.5 s → 1,076.8 s` (`0.66x`, `34%` faster)**.
- **`vol_rel_err` quantiles on `scan-line+sc` `Success`:**
  - Before (`N = 398`): `min = -0.869`, `p05 = -0.729`, `p25 = -0.484`, `p50 = -0.094`, `p75 = -0.011`, `p95 = +0.299`, `max = +10.092`.
  - After (`N = 395`): `min = -0.290`, `p05 = -0.145`, `p25 = -0.025`, **`p50 = +0.012`**, `p75 = +0.149`, `p95 = +2.026`, `max = +10.092`.

### Thick-Clean Slice (`noise == 0`, `p05_wall_s > 3.0`, Upgraded Judge)

| Pattern | `N` | `ok` (B → A) | `%` (B → A) | `refused` (B → A) | `sw` (B → A) | `hollow` (B → A) |
|---|---:|---:|---:|---:|---:|---:|
| `even` | `137` | `118 → 118` | `86.1% → 86.1%` | `15 → 15` | `4 → 4` | `0 → 0` |
| `random` | `136` | `119 → 119` | `87.5% → 87.5%` | `15 → 15` | `2 → 2` | `0 → 0` |
| `scan-line` | `143` | `53 → 53` | `37.1% → 37.1%` | `89 → 89` | `1 → 1` | `0 → 0` |
| `scan-line+sc` | `143` | **`54 → 106`** | **`37.8% → 74.1%`** | `31 → 30` | **`58 → 7`** | **`56 → 0`** |

### Paired Transitions on `scan-line+sc` (`600` rows)

- `silent-wrong-surface → ok`: **`125`**
- `silent-wrong-surface → refused`: `9`
- `refused → ok`: `8`
- `ok → refused`: `4`
- `silent-wrong-both → refused`: `1`, `silent-wrong-both → silent-wrong-normals`: `1`, `silent-wrong-normals → silent-wrong-both`: `1`
- `ok → silent-wrong-surface`: `14` and `refused → silent-wrong-surface`: `3` (**all `17` switched from broken wrap `wrapA = 0.29–0.46` to pure FWN `wrapA = 0.000` and failed `out-to-in-p95`**)

### Remaining Silent-Wrong Causes After PR `#4568` (`83` rows, `28` distinct models)

- **Surface / both (`40` rows):**
  - `out-to-in-p95` (`36` rows):
    - Pure-FWN outward ballooning on occluded/thin `scan-line+sc` models (`29` rows, `wrapA = 0.000`, `vErr = +0.071` to `+4.978`): `97660` (`5`, `+4.20` to `+4.98`), `754638` (`6`, `+1.75` to `+2.16`), `39028` (`6`, `+0.61` to `+1.95`), `1454016` (`3`, `+2.60` to `+2.85`), `95500` (`2`, `+0.78` to `+1.67`), `472000` (`4`, `+0.07` to `+0.19`), `37967` (`1`, `+0.21`), `1082231` (`1`, `+0.15`), `1411169` (`1`, `+0.20`).
    - Thin shell `84737` (`6` `even`/`random` rows, `p05_wall_s = 0.44–0.70`, `vErr = +9.54` to `+10.31`).
    - `37272` `scan-line_nosc_10000_n0` (`1` row, `vErr = +0.273`).
  - `hollow-volume-loss` (`4` rows, `wrapA = 0.000`): `343535` (`n=3000`, `-0.290` / `-0.268`) and `343536` (`n=3000`, `-0.286` / `-0.262`) — coarse-3k FWN shrinkage, not wrap-entered hollow shells.
- **Normals (`50` rows across `18` models, including `7` `both`):** `84737` (`10`, thin shell), `135218` (`8`, unconfident corners), `1582393` (`5`), `44951` (`4`), `67408` (`3`), `130788` (`3`), `37272` (`2`), `44058` (`2`), `225977` (`2`), `296801` (`2`), `1207664` (`2`), and `1` row each on `39025`, `78733`, `97660`, `109130`, `118290`, `124041`, `255172`.

## 9. Phase 2 — Real Scans with Known Scanner Positions

Evaluated at `bughunt-g5-pointcloud-robust` @ `9c1921030d4d2d09bae8d3ac405c17982832ea31` (includes PR `#4568`, plain defaults matching `docs/examples/PointCloudExample.cs`, no default/limit changes). Pre-registration: `#3426` comment `8163471360`; results: `#3426` comment `8164044118`.

**Held-out YCB objects:** `002, 004, 007, 010, 022, 029, 036, 052, 056, 077` were **NOT opened** (enforced by an explicit forbidden-ID assertion). All downloaded scan data was deleted immediately afterwards.

- **Headline:** **`0` silent wrong `Success` surface results** across Stanford Bunny (`4` runs) and `9` allowed YCB tuning objects (`27` runs).
- **Stanford Bunny** (`10` Cyberware range scans + `bun.conf`, vs `bun_zipper`):
  - `bunny_10k+sc`: Normals `Success` (`conf = 0.9232`, `blocked = 3.64%`, `wrong = 1.19%`); Surface bypassed hollow wrap (`WrapAreaFraction = 0.000`, `vol_rel_err = -0.030`), refused `NotClean` (`not closed` at open bottom rim).
  - `bunny_10k_nosc`: Normals `AmbiguousOrientation` (`conf = 0.8522`, `wrong = 0.84%`).
  - `bunny_25k+sc` / `no-sc`: Normals `Success` (`wrong = 0.78%` / `0.03%`); Surface refused `GridTooLarge` (`22.0M` / `22.2M > 20M`).
- **YCB tuning set (`9` allowed objects, CC BY 4.0):**
  - Single-view `PointCloudNormals +sc`: **`9/9` `Success`**, `0.00%` blocked on all `9` (`0.00%–0.86%` wrong vs ref on `6/8` non-bowl objects: `003` `0.30%`, `005` `0.86%`, `006` `0.00%`, `011` `0.00%`, `021` `0.23%`, `035` `0.17%`; `019` `3.11%`, `048` `5.56%`; `024_bowl` flagged bad closed-top ref mesh `80.2%`).
  - Multi-view `60` views `10k` `+sc`: `9/9` honestly refused as `ScannerContradicts` (`6.51%–13.47%` blocked from `1.3–2.1 mm` inter-view misregistration).
  - Multi-view `60` views `10k` `no-sc`: `003_cracker_box` **`Success`** (`wrong = 0.64%`, `vol_rel_err = +0.041`, `WrapAreaFraction = 0.050`, `open = 0`, `cross = 0`; cut check crisp vs alpha wrap); `8/9` refused as `AmbiguousOrientation`.

