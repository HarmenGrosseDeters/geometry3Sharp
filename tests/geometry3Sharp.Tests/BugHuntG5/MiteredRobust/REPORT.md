# MeshMiteredOffset Robustness Measurement Report (`#2363`, `#3134`)

> **CORRECTION (2026-12-28 18:00 Berlin):** The original loose-bound judge (`7 * d`) in Section 2 missed real spikes. See **Section 7** below for the corrected tight local-geometry re-judge (GH run `52304245168`): **`957 ok` + `76 empty` + `11 refused` + `756 spiked` (`192 / 300` models)**, `0` other oracle failures.

**Date:** 2026-12-28 11:57 (Berlin)  
**Branch:** `bughunt-g5-mitered-robust`  
**Base (`origin/master`):** `042f6b1e02fc241d62f3a343603481761d971ea6`  
**GitHub Actions run ref:** `485fb5c04d429e7374aefbb998034a2058c5ce87` (run `52256836896`, `mitered-offset-thingi.yml`, 16 shards, `max_tris=10000`, `timeout_s=300`, `run_canary=true`, overall `success`)  
**Pre-registration:** `#3134` comment `8139201756` (addendum `8144277368`)  
**Independent harness commit:** `648edd61f301cde6b4350d5f474df489bf7a9cef` (`tools/MiteredRobustHarness/MiteredIndependentJudge.cs`, unmodified since pre-registration)  
**Scope note:** Default parameters (`MiterLimit = 4`, `SafeRounding = true`, `SimplifyFlatRegions = true`, `RepairRetryOrders = 0`). No changes to `mesh_ops/` or `benchmarks/`. Speed on thin parts (`#1806`) is parked and out of scope. No mesh files or rendered PNGs are committed.

## 1. Sample & Independent Judge Gate

- **Real-model sample (`sample_300_unused.csv`):** 300 clean Thingi10K models (`<= 10,000` triangles) drawn deterministically with `SplitMix64(20261228)` from 1,349 unused models out of 2,079 eligible (`730` previously used excluded, `0` overlap). Triangle counts: `min=1000`, `median=3054`, `mean=3750`, `p90=7822`, `max=9892`.
- **Matrix:** 3 modes (`Outward`, `Inward`, `DoubleSided`) × 2 distances (`0.005`, `0.02` of bbox diagonal) = **1,800 offsets**.
- **Judge gate (`MiteredRobustHarness --gate` at `648edd61`):** **`20/20` PASS, `0` FAIL** — 7/7 known-answer analytic checks (cube `Outward`, `Inward`, `DoubleSided`, thin plate `Empty`, flat sheet `DoubleSided`, `MiterLimit=1.2` beveled vs `MiterLimit=2.0`, pure edge-contact boxes) and 13/13 planted wrong results caught (face notch, centroid dip, miter spike `1.04`, missing body, wrong side, false empty, open hole, crossing self-intersection, coplanar overlap, inside-out, degenerate sliver, filled `DoubleSided`, open-sheet notch).
- **Canary checks in run `52256836896`:** `16/16` shard canary files present, **`0` canary failures**.

## 2. Headline Result vs Bar

**Bar:** `>= 99.00 %` succeed (`ok` or verified `empty-ok`) and **`0` silent wrong** results.

| Metric | Count | Share | Bar | Result |
|---|---:|---:|---|---|
| `ok` (`Success`, oracle clean) | `1,713` | `95.17 %` | — | — |
| `empty` (`Empty`, all `76/76` verified `empty-ok` independently) | `76` | `4.22 %` | — | — |
| **Total succeeded (`ok + empty-ok`)** | **`1,789 / 1,800`** | **`99.39 %`** | `>= 99.00 %` | **PASS** |
| `refused` (cleanly reported `InvalidInput` / `Failed`) | `11` | `0.61 %` | — | `3` distinct models |
| Silent wrong (`oracle-fail` / `not-clean` / `false-empty`) | **`0`** | `0.00 %` | `0` | **PASS** |
| `timeout` / `error` | `0` | `0.00 %` | — | — |

Run-time and memory on the 1,789 `ok + empty` rows (GitHub Actions runners): `wall_s` `p50=10.1 s`, `p90=36.9 s`, `p99=95.5 s`, `max=263.8 s`; `peak_mb` `p50=603`, `p90=1870`, `max=4814`.  
Surface distance ratios across all 1,713 GH `ok` rows: `min_surface_dist_over_d` in `[0.998067, 1.000000]`, `max_surface_dist_over_d` in `[1.000000, 6.581256]`.

### Breakdown by `(Mode, Fraction)`

| Mode | Fraction | Total | `ok + empty` | Rate | Wrong | Refused | Timeout/Err |
|---|---:|---:|---:|---:|---:|---:|---:|
| `DoubleSided` | `0.005` | `300` | `298` | `99.33 %` | `0` | `2` | `0` |
| `DoubleSided` | `0.020` | `300` | `298` | `99.33 %` | `0` | `2` | `0` |
| `Inward` | `0.005` | `300` | `299` | `99.67 %` | `0` | `1` | `0` |
| `Inward` | `0.020` | `300` | `299` | `99.67 %` | `0` | `1` | `0` |
| `Outward` | `0.005` | `300` | `298` | `99.33 %` | `0` | `2` | `0` |
| `Outward` | `0.020` | `300` | `297` | `99.00 %` | `0` | `3` | `0` |

Every `(mode, fraction)` slice individually meets the `>= 99.00 %` and `0` silent wrong bars.

### Cases `> 120 s` on GitHub Runners (`10` cases, all `ok`)

| Model ID | Mode | Fraction | Input Tris | `ms` | `wall_s` | Verdict |
|---:|---|---:|---:|---:|---:|---|
| `60101` | `DoubleSided` | `0.02` | `9,190` | `261,461` | `263.8` | `ok` |
| `69406` | `DoubleSided` | `0.005` | `7,244` | `153,883` | `154.6` | `ok` |
| `104738` | `DoubleSided` | `0.005` | `7,480` | `150,062` | `151.1` | `ok` |
| `92614` | `Outward` | `0.005` | `7,680` | `140,708` | `142.2` | `ok` |
| `472126` | `Outward` | `0.005` | `8,582` | `139,136` | `141.4` | `ok` |
| `69406` | `DoubleSided` | `0.02` | `7,244` | `132,710` | `133.1` | `ok` |
| `60101` | `DoubleSided` | `0.005` | `9,190` | `129,126` | `131.4` | `ok` |
| `472126` | `Outward` | `0.02` | `8,582` | `129,803` | `131.4` | `ok` |
| `97590` | `DoubleSided` | `0.02` | `9,364` | `128,191` | `129.7` | `ok` |
| `97590` | `DoubleSided` | `0.005` | `9,364` | `123,920` | `125.4` | `ok` |

## 3. Cross-Check & Targeted `MiteredIndependentJudge` Audit

- **Local partial sweep (`rows.jsonl`, stopped after switching to GH runners):** `747` overlapping rows (`676 ok`, `36 empty-ok`, `11 refused`, `24 timeout` at 180 s local cap, `0` silent wrong).
- **Overlap cross-check (`747` rows):** `0` non-timeout disagreements. The `24` pass/fail differences are exclusively the `24` local 180 s timeouts completing cleanly as `ok` on the GitHub Actions runners (300 s cap).
- **Targeted independent-judge audit (`MiteredIndependentJudge`, zero `g3` spatial/boolean/repair calls):**
  - All `40/40` unseen `empty` rows from GH run `52256836896` verified **`empty-ok`** (combined with `36/36` local: **`76/76` `Empty` results verified truly empty**).
  - All `0` `oracle-fail` / `not-clean` rows (none occurred on GH).
  - All `20/20` randomly sampled unseen `ok` rows (`spot_ok_20`) passed **`ok`** with `g3_not_clean == ""`, `min_surf_d` in `[0.999582, 1.000000]`, `max_surf_d` in `[1.000494, 4.861576]`.
  - All `11/11` GH `refused` rows were already audited locally and match the exact same 3 models, statuses, and messages.

## 4. Table of Causes (Sorted by Frequency, Separate Runs)

### 4a. Real 300-Model Run (`gh_rows.jsonl`, `1,800` cases — `11` refusals total)

| Rank | Cases | Models | Status | Cause & Verified Root Cause |
|---:|---:|---:|---|---|
| 1 | `6` | `1` (`1224387`, all 6 combos) | `InvalidInput` | **Dirty input listed in `clean_models.csv`:** ASCII STL has 3 degenerate triangles (`t=920`: `4.798e-17`, `t=954`: `1.406e-17`, `t=973`: `1.794e-17 * diag^2`, aspect `5.92e12`). `MeshRobustRepair.NotCleanReason` reports `"degenerate triangles"`. Secondary wording bug: `MeshMiteredOffset.WorkFrame.cs:160` emits `"open sheet contains uncancelled degenerate or sliver triangles"` for closed `DoubleSided` input. |
| 2 | `4` | `1` (`235279`, `Outward`/`DoubleSided` × `0.005`/`0.02`) | `Failed` | **Missing corner polyhedron leaving `0*d` notch at float-quantized `val=43` vertex:** Clean hollow 2-component shell. Around `v=608` (work frame `(0, -0.5394, 0.2223)`, `val=43`), 3 true face clusters (22, 20, 1 tris; max intra-cluster angle `0.00218°` and `0.01162°`) split into 12 distinct normals at `CoplanarDotThreshold = 1 - 1e-10` (`0.00081°`), giving `conv=16, refl=12, flat=15` (25 float-quantized `0.00083°–0.01191°` edges). `refl=12` bypasses C1; `PiecesStage` winding check confirms `combined` is uncovered (`wComb=0.00` at `r=0.05d..0.90d` along `(0,-0.6,0.8)`, `(-0.5,-0.5,0.71)`, `(0.5,-0.5,0.71)`, and `0.75` along `(0,0,1)`). Refused cleanly (`0*d < 0.95*d`). |
| 3 | `1` | `1` (`70832`, `Outward 0.02`) | `Failed` | **Diagonal mismatch between `MeshRoundingRepair` and post-boolean `NotCleanReason`:** Clean input (`min_area/diag^2 = 4.53e-8`). Both `bool[0]` and `bool[1]` return `Rounding.IsClean = True`, `RemainingDegenerate = 0`, `RemainingIntersections = 0`, `RemainingFalseContacts = 0`, `roundingClean = True`, using `largestDiagonal = 1.9260128526456983`. Immediately after return, `res.CachedBounds.DiagonalLength = 1.926012879400967` (`+2.675e-8` larger), placing **2 triangles** at `minA/diag^2 ≈ 1.000e-12` just below `1e-12 * diag^2` inside `MeshRobustRepair.NotCleanReason` at `MeshMiteredOffset.cs:1156`. Reproduces identically with `SimplifyFlatRegions = false, RepairRetryOrders = 3`. |

*(All `24` local 180 s timeouts resolved to `ok` on GitHub Actions runners at 300 s and are not failures on the runner sweep.)*

### 4b. Generated-Shape Search v1 (`generated_search.jsonl`, `1,407` cases)

| Verdict | Count | Details |
|---|---:|---|
| `ok` | `1,393` | All clean (`g3_not_clean == ""`), including `MiterLimit` `1.2` and `2`, nearly flat corners, turned copies, open rims, `DoubleSided`. |
| `ok-refused-open` | `10` | Open sheets (`flat_sheet`, `wave_sheet`, `open_tube`, `annular_hole`, `mobius_strip`) cleanly refused `NotClosed` in `Outward`/`Inward` modes as expected. |
| `empty-ok` | `4` | Thin plates verified truly empty. |
| `refused` / silent wrong / timeout / error | `0` | — |

*(Note: `76` `invariance_diff` flags in v1 came from rotating AABBs before computing `d = 0.02 * diag`, which changed the absolute offset distance; corrected in v2 below.)*

### 4c. Generated-Shape Adversarial Search v2 (`generated_search_v2.jsonl`, `900` cases)

| Verdict | Count | Details |
|---|---:|---|
| `ok` | `878` | `0` invariance diffs across 513 turned/mirrored/scaled/UTM/permuted copies at identical absolute `d` (max rel vol diff `8.983e-9`). Four exact touching-contact cases (`two_edge_2d_{Outward,DoubleSided}` with `Contacts=4`, `two_vert_2d_{Outward,DoubleSided}` with `Contacts=1`) flagged `g3_not_clean="self-intersections"` yet passed `MiteredIndependentJudge` cleanly. |
| `empty-ok` | `16` | Verified truly empty. |
| `refused` | `6` | `mobius_3twist_DS` (`f ∈ {0.005, 0.02, 0.06}` × `ml ∈ {1.2, 4}`): cleanly refused `Failed` (`result vertex distance (0.7338*d) is below offset distance bound (0.95*d)`). |
| Silent wrong / timeout / error | `0` | — |

## 5. Visual Cut Inspection (`8` Random Real Results)

Eight random `ok` results were sliced across orthogonal planes and inspected visually (images kept in scratch only, not committed):

| Model ID | Mode | Fraction | Comps | `min_surf_d` | `max_surf_d` | Visual observation |
|---:|---|---:|---:|---:|---:|---|
| `663109` | `DoubleSided` | `0.005` | `2` | `0.99998` | `1.77949` | Uniform thin wall, sharp mitered outer & inner corners, cavity intact. |
| `58007` | `DoubleSided` | `0.020` | `2` | `0.99996` | `2.68007` | Clean thickened shell with crisp bevels and preserved internal cutout. |
| `77921` | `Inward` | `0.005` | `1` | `1.00000` | `1.41421` | Exact inset across flat and angled walls (`sqrt(2)` miter peak). |
| `839694` | `Inward` | `0.020` | `3` | `1.00000` | `1.41422` | Clean split into 3 valid inset components where thin neck pinched off. |
| `472154` | `Outward` | `0.005` | `1` | `1.00000` | `1.73499` | Crisp outward contour (`sqrt(3)` corner miter), zero stray geometry. |
| `777040` | `Outward` | `0.020` | `1` | `0.99998` | `1.93638` | Thick uniform expansion preserving sharp step transitions. |
| `92415` | `DoubleSided` | `0.020` | `5` | `1.00000` | `2.11169` | All 5 thin architectural wall components thickened uniformly without bridging. |
| `103146` | `Outward` | `0.005` | `1` | `0.99998` | `2.65222` | Embossed ring teeth and cutouts preserved cleanly with uniform clearance. |

**User-visible gain:** Clearly visible on every slice — uniform `1.000 d` wall thickness, crisp mitered corners rather than rounded blobs, intact thin architectural walls (`92415`), and clean cavity/tooth preservation (`58007`, `103146`).

## 6. Reproducing

- Run full census: GitHub Actions workflow `mitered-offset-thingi.yml` (run `52256836896`, ref `485fb5c04d429e7374aefbb998034a2058c5ce87`).
- Judge gate: `dotnet run -c Release --project tools/MiteredRobustHarness -- --gate`.
- Generated searches: `--generated-search` (v1) and `--generated-search-v2` (v2).

## 7. Corrected Tight-Zone Re-Judge (`#3134` Comment `8148778202`, Run `52304245168`)

**Date:** 2026-12-28 18:00 (Berlin)  
**GitHub Actions run:** `52304245168` (`mitered-offset-thingi.yml`, 16 shards + `plan` + `report`, all `18/18` jobs `success`, `112/112` canaries pass across all 16 shards, `0` duplicates, `0` timeouts/errors)  
**Harness commit:** `d8ef7666dc4a3ce2938e0befc3659b7075697e9c` (`tools/MiteredRobustHarness/MiteredIndependentJudge.cs` `ZoneIndex`, `TightGate.cs`)  
**Rows file:** `tests/geometry3Sharp.Tests/BugHuntG5/MiteredRobust/gh_rows_tight.jsonl` (`1,800` rows, deterministic sort by `(id, mode, fraction)`)  
**Scope:** Measurement only — the spike itself is **not** cured here (a cloud thread handles the cure). PR `#4465` remains separate and minimal (`4cfe5b4947035956e82ee71f249aa43417009061`).

The original judge in Section 2 allowed any point up to `7 * d` from the input surface, so real spikes (such as `636811`, `86241`, `1018276`, and `70832`) passed silently. The updated `ZoneIndex` judge derives the allowed region from the input faces meeting at each feature (face prisms, convex edge wedges, and convex-fan vertex corners via minimum enclosing spherical cap and `MiterLimit`, with `2%` + rounding slack).

- **Tight gate (`MiteredRobustHarness --gate-tight`):** `33/33` PASS, `0` FAIL (26-triangle chamfered box from `#3134` comment `8148778202`, 6 planted faults, 14 valid sharp miters/clean cases).
- **Runner canaries (`52304245168`):** `112/112` PASS across all 16 shards (including `canary-box26-spike` caught on every shard).
- **Corrected headline:** **`957 ok` + `76 empty-ok` = `1,033 / 1,800` (`57.39 %`)**, **`11 refused` (`0.61 %`)**, **`756 spiked` (`42.00 %` of all rows; `44.13 %` of `1,713` `Success` results; `192 / 300` unique models = `64.00 %`)**, **`0` other oracle failures**, **`0` timeouts/errors**. The `>= 99 %` / `0 silent wrong` bar is **NOT met** until the spike is cured.

### Corrected Breakdown by `(Mode, Fraction)` vs Loose `7*d` Run (`52256836896`)

| Mode | Fraction | Loose `ok+empty` (`52256836896`) | Tight `ok` | Tight `empty` | Tight `refused` | Tight `spike` | Other fail | Total |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| `DoubleSided` | `0.005` | `298` | `142` | `0` | `2` | **`156`** | `0` | `300` |
| `DoubleSided` | `0.020` | `298` | `119` | `0` | `2` | **`179`** | `0` | `300` |
| `Inward` | `0.005` | `299` | `232` | `6` | `1` | **`61`** | `0` | `300` |
| `Inward` | `0.020` | `299` | `189` | `70` | `1` | **`40`** | `0` | `300` |
| `Outward` | `0.005` | `298` | `152` | `0` | `2` | **`146`** | `0` | `300` |
| `Outward` | `0.020` | `297` | `123` | `0` | `3` | **`174`** | `0` | `300` |
| **Total** | | **`1789`** | **`957`** | **`76`** | **`11`** | **`756`** | **`0`** | **`1800`** |

### Spike Magnitude Distribution (`756` Rows, `192` Unique Models)

- `max_zone_fail_dist_over_d`: `min=1.0217`, `p10=1.0968`, `median=1.9322`, `p90=3.7641`, `max=6.5813`.
- Containment violations (`inside_violations > 0` or `outside_violations > 0`) alongside the spike: **`285 / 756`** rows.
- Non-zone/non-containment failures (`self-intersection-*`, `dist-below-bound`, `wrong-side-surface`, `false-empty-interior`, `not-closed`, `inverted-*`, `degenerate-tri`): **`0`**.

| Range (`max_zone_fail_dist_over_d`) | Rows |
|---|---:|
| `[1.00, 1.05)` | `31` |
| `[1.05, 1.15)` | `76` |
| `[1.15, 1.50)` | `144` |
| `[1.50, 2.00)` | `147` |
| `[2.00, 3.00)` | `176` |
| `[3.00, 5.00)` | `174` |
| `[5.00, 10.00)` | `8` |

### Spot-Checks Confirming Real Spikes (No `ZoneIndex` False Positives Observed)

- **Smallest flagged row — `137976` `Outward 0.005` (`1.0217*d`):** exact result vertex (`12` result vertex violations), shifted to `sd=1.2260*d` / `1.2342*d` from two local faces while `sd=0.9741*d` / `0.9943*d` from the other two (`17.6°` bend -> valid miter `<= 1.012*d`).
- **Largest flagged row — `1505022` `Outward 0.005` (`6.5813*d`):** exact result vertex (`299` result vertex violations, `outside_violations=2`), `8.7767*d` from nearest input vertex, `0` input planes within `6*d` having `sd` in `[0.98, 1.02]*d`.
- **`70832` `Inward 0.005` (`2.4151*d`) & `0.02` (`1.1266*d`):** `0.005` is a pointed spike of `6` triangles (`13` vertex violations, `inside_violations=2`); `0.02` reproduces with `SimplifyFlatRegions=false` (`1.1269*d`, `zViol=25`) and `SafeRounding=false` / `MiterLimit=8` (`1.1269*d`, `zViol=28`).
- **Counter-check models from `#3134` comment `8148778202`:** `636811` `Outward/DoubleSided 0.02` (`2.0724*d` in run `52304245168`), and in the 5-model pilot (`52299070096`) `86241` `Outward/DoubleSided 0.02` (`2.706*d`) and `1018276` `Outward/DoubleSided 0.02` (`3.152*d`), all match the counter-check to 2 decimal places.

### Complete List of All `192` Spiked Models

Sorted by descending worst `max_zone_fail_dist_over_d`. Mode abbreviations: `O`=Outward, `I`=Inward, `D`=DoubleSided (`0.005`/`0.02`).

| Model ID | Worst `maxFailD` | Worst Case | Max `zViol` | Max `inV/outV` | All Spiked Cases |
|---:|---:|---|---:|---:|---|
| `1505022` | `6.5813` | `D0.005` | `28242` | `0/95` | D0.005 (6.58d), D0.02 (4.74d), I0.005 (1.04d), O0.005 (6.58d), O0.02 (4.74d) |
| `70829` | `5.2774` | `D0.005` | `496` | `6/10` | D0.005 (5.28d), D0.02 (4.82d), I0.005 (1.65d), I0.02 (2.03d), O0.005 (5.28d), O0.02 (4.82d) |
| `43208` | `5.2709` | `D0.02` | `2109` | `0/40` | D0.005 (3.99d), D0.02 (5.27d), O0.005 (3.99d), O0.02 (5.27d) |
| `762606` | `5.1494` | `D0.005` | `15353` | `12/290` | D0.005 (5.15d), D0.02 (4.60d), I0.005 (1.35d), I0.02 (1.37d), O0.005 (5.15d), O0.02 (4.60d) |
| `100349` | `4.8854` | `D0.005` | `6915` | `4/25` | D0.005 (4.89d), D0.02 (3.16d), I0.005 (1.49d), I0.02 (1.84d), O0.005 (4.89d), O0.02 (3.16d) |
| `521303` | `4.8616` | `D0.005` | `2450` | `4/6` | D0.005 (4.86d), D0.02 (2.28d), I0.005 (3.43d), I0.02 (1.31d), O0.005 (4.86d), O0.02 (2.28d) |
| `62571` | `4.7328` | `D0.02` | `1596` | `0/25` | D0.005 (3.72d), D0.02 (4.73d), O0.005 (3.72d), O0.02 (4.73d) |
| `669978` | `4.7310` | `D0.02` | `4013` | `0/3` | D0.005 (3.73d), D0.02 (4.73d), O0.005 (3.73d), O0.02 (4.73d) |
| `200009` | `4.6228` | `D0.02` | `8092` | `10/27` | D0.005 (2.54d), D0.02 (4.62d), I0.005 (2.54d), O0.005 (2.00d), O0.02 (4.62d) |
| `70832` | `4.4569` | `D0.02` | `16554` | `2/93` | D0.005 (4.19d), D0.02 (4.46d), I0.005 (2.42d), I0.02 (1.13d), O0.005 (4.19d) |
| `1582424` | `4.3382` | `D0.02` | `2933` | `0/122` | D0.005 (3.29d), D0.02 (4.34d), I0.005 (1.10d), I0.02 (1.51d), O0.005 (3.29d), O0.02 (4.34d) |
| `132441` | `4.2243` | `D0.005` | `1774` | `0/16` | D0.005 (4.22d), D0.02 (3.86d), O0.005 (4.22d), O0.02 (3.86d) |
| `296804` | `4.1658` | `D0.02` | `2384` | `0/15` | D0.005 (3.43d), D0.02 (4.17d), O0.005 (3.43d), O0.02 (4.17d) |
| `111011` | `4.0560` | `D0.02` | `1344` | `0/6` | D0.005 (4.06d), D0.02 (4.06d), O0.005 (4.06d), O0.02 (4.06d) |
| `472068` | `4.0078` | `D0.005` | `1720` | `2/2` | D0.005 (4.01d), D0.02 (3.46d), I0.005 (1.09d), I0.02 (1.31d), O0.005 (4.01d), O0.02 (3.46d) |
| `77948` | `4.0006` | `D0.02` | `1062` | `0/8` | D0.005 (3.95d), D0.02 (4.00d), O0.005 (3.95d), O0.02 (4.00d) |
| `65757` | `3.9558` | `D0.02` | `633` | `0/21` | D0.005 (1.62d), D0.02 (3.96d), O0.005 (1.62d), O0.02 (3.96d) |
| `271873` | `3.9486` | `D0.005` | `118` | `0/0` | D0.005 (3.95d), D0.02 (1.35d), I0.005 (3.95d), I0.02 (1.35d), O0.005 (1.11d), O0.02 (1.15d) |
| `1036398` | `3.9388` | `D0.02` | `766` | `0/0` | D0.005 (3.94d), D0.02 (3.94d), O0.005 (3.94d), O0.02 (3.94d) |
| `239188` | `3.9355` | `D0.005` | `953` | `0/5` | D0.005 (3.94d), D0.02 (3.49d), I0.005 (1.14d), O0.005 (3.94d), O0.02 (3.49d) |
| `73135` | `3.8897` | `D0.02` | `3381` | `23/59` | D0.005 (3.72d), D0.02 (3.89d), I0.005 (3.72d), I0.02 (3.76d), O0.005 (3.52d), O0.02 (3.89d) |
| `113865` | `3.8777` | `D0.02` | `24228` | `1/79` | D0.005 (3.66d), D0.02 (3.88d), I0.005 (2.06d), I0.02 (1.19d), O0.005 (3.66d), O0.02 (3.88d) |
| `225945` | `3.8536` | `D0.02` | `1153` | `0/1` | D0.005 (3.75d), D0.02 (3.85d), O0.005 (3.75d), O0.02 (3.85d) |
| `116877` | `3.8410` | `D0.005` | `2073` | `1/1` | D0.005 (3.84d), D0.02 (2.29d), I0.005 (3.84d), I0.02 (2.29d), O0.005 (1.94d), O0.02 (2.11d) |
| `1158265` | `3.8040` | `D0.02` | `3029` | `0/23` | D0.005 (3.13d), D0.02 (3.80d), O0.005 (3.13d), O0.02 (3.80d) |
| `697207` | `3.7818` | `D0.005` | `3357` | `6/11` | D0.005 (3.78d), D0.02 (2.18d), I0.005 (3.78d), I0.02 (1.88d), O0.005 (1.79d), O0.02 (2.18d) |
| `58007` | `3.7736` | `D0.005` | `1553` | `0/5` | D0.005 (3.77d), D0.02 (2.68d), O0.005 (3.77d), O0.02 (2.68d) |
| `97488` | `3.7728` | `D0.02` | `1623` | `0/35` | D0.005 (3.57d), D0.02 (3.77d), O0.005 (3.57d), O0.02 (3.77d) |
| `636795` | `3.7646` | `D0.02` | `2071` | `0/0` | D0.005 (2.96d), D0.02 (3.76d), I0.005 (1.10d), O0.005 (2.96d), O0.02 (3.76d) |
| `100640` | `3.7512` | `D0.02` | `823` | `15/25` | D0.005 (2.70d), D0.02 (3.75d), I0.005 (1.40d), O0.005 (2.70d), O0.02 (3.75d) |
| `91224` | `3.6748` | `D0.02` | `162` | `0/2` | D0.005 (3.49d), D0.02 (3.67d), O0.005 (3.49d), O0.02 (3.67d) |
| `44395` | `3.6095` | `D0.02` | `5800` | `10/36` | D0.005 (3.27d), D0.02 (3.61d), I0.005 (3.04d), I0.02 (1.44d), O0.005 (3.27d), O0.02 (3.61d) |
| `118292` | `3.5920` | `D0.02` | `2413` | `1/24` | D0.005 (3.19d), D0.02 (3.59d), I0.005 (1.31d), I0.02 (1.15d), O0.005 (3.19d), O0.02 (3.59d) |
| `985161` | `3.5910` | `D0.02` | `5879` | `1/11` | D0.005 (2.76d), D0.02 (3.59d), I0.005 (1.41d), O0.005 (2.76d), O0.02 (3.59d) |
| `230153` | `3.5846` | `D0.02` | `2856` | `0/10` | D0.005 (2.81d), D0.02 (3.58d), O0.005 (2.81d), O0.02 (3.58d) |
| `196126` | `3.5816` | `D0.02` | `868` | `0/12` | D0.005 (2.68d), D0.02 (3.58d), O0.005 (2.68d), O0.02 (3.58d) |
| `54471` | `3.5760` | `D0.02` | `1560` | `2/23` | D0.005 (2.94d), D0.02 (3.58d), I0.005 (1.49d), I0.02 (1.23d), O0.005 (2.94d), O0.02 (3.58d) |
| `130962` | `3.5684` | `D0.02` | `151` | `0/1` | D0.005 (3.42d), D0.02 (3.57d), O0.005 (3.42d), O0.02 (3.57d) |
| `67987` | `3.5574` | `D0.02` | `1078` | `0/8` | D0.005 (2.92d), D0.02 (3.56d), O0.005 (2.92d), O0.02 (3.56d) |
| `98660` | `3.5426` | `D0.005` | `2059` | `1/1` | D0.005 (3.54d), D0.02 (2.60d), I0.005 (3.54d), O0.005 (1.08d), O0.02 (2.60d) |
| `250393` | `3.5219` | `D0.02` | `2285` | `0/40` | D0.005 (1.70d), D0.02 (3.52d), I0.005 (1.55d), O0.005 (1.70d), O0.02 (3.52d) |
| `263225` | `3.5112` | `D0.02` | `19532` | `0/10` | D0.005 (3.25d), D0.02 (3.51d), I0.005 (1.61d), O0.005 (3.25d), O0.02 (3.51d) |
| `650181` | `3.4611` | `D0.02` | `4851` | `0/3` | D0.005 (2.08d), D0.02 (3.46d), O0.005 (2.08d), O0.02 (3.46d) |
| `39158` | `3.4538` | `D0.02` | `974` | `0/25` | D0.005 (2.35d), D0.02 (3.45d), O0.005 (2.35d), O0.02 (3.45d) |
| `211915` | `3.3551` | `D0.005` | `1599` | `1/41` | D0.005 (3.36d), D0.02 (2.93d), I0.005 (3.36d), I0.02 (2.16d), O0.005 (1.56d), O0.02 (2.93d) |
| `153961` | `3.3514` | `D0.005` | `1783` | `0/3` | D0.005 (3.35d), D0.02 (3.00d), O0.005 (3.35d), O0.02 (3.00d) |
| `472126` | `3.2749` | `D0.02` | `2955` | `0/3` | D0.005 (1.99d), D0.02 (3.27d), I0.005 (1.55d), O0.005 (1.99d), O0.02 (3.27d) |
| `130046` | `3.2563` | `D0.02` | `26714` | `241/239` | D0.005 (3.21d), D0.02 (3.26d), I0.005 (2.89d), O0.005 (3.21d), O0.02 (3.26d) |
| `777037` | `3.2376` | `D0.02` | `105` | `0/2` | D0.005 (2.40d), D0.02 (3.24d), O0.005 (2.40d), O0.02 (3.24d) |
| `250042` | `3.1964` | `D0.02` | `270` | `0/0` | D0.005 (1.14d), D0.02 (3.20d), O0.005 (1.14d), O0.02 (3.20d) |
| `73155` | `3.1942` | `D0.02` | `1752` | `1/21` | D0.005 (1.92d), D0.02 (3.19d), I0.02 (2.02d), O0.005 (1.92d), O0.02 (3.19d) |
| `375245` | `3.1900` | `D0.02` | `925` | `0/6` | D0.005 (2.55d), D0.02 (3.19d), O0.005 (2.55d), O0.02 (3.19d) |
| `130017` | `3.1766` | `D0.02` | `3484` | `0/2` | D0.005 (1.29d), D0.02 (3.18d), O0.005 (1.29d), O0.02 (3.18d) |
| `55506` | `3.1486` | `D0.005` | `5086` | `14/30` | D0.005 (3.15d), D0.02 (1.74d), I0.005 (3.15d), O0.005 (3.04d), O0.02 (1.74d) |
| `269126` | `3.1443` | `D0.02` | `5074` | `0/19` | D0.005 (2.02d), D0.02 (3.14d), O0.005 (2.02d), O0.02 (3.14d) |
| `225960` | `3.1109` | `D0.02` | `941` | `0/3` | D0.005 (1.89d), D0.02 (3.11d), I0.005 (1.89d), O0.02 (3.11d) |
| `68742` | `3.0586` | `D0.02` | `121` | `0/0` | D0.005 (1.44d), D0.02 (3.06d), O0.005 (1.44d), O0.02 (3.06d) |
| `68812` | `3.0449` | `D0.02` | `332` | `0/1` | D0.005 (3.02d), D0.02 (3.04d), O0.005 (3.02d), O0.02 (3.04d) |
| `60101` | `3.0256` | `D0.02` | `1540` | `0/1` | D0.005 (1.90d), D0.02 (3.03d), O0.005 (1.90d), O0.02 (3.03d) |
| `1582387` | `3.0240` | `D0.02` | `116` | `0/0` | D0.02 (3.02d), O0.02 (3.02d) |
| `99469` | `2.9820` | `D0.02` | `2972` | `0/0` | D0.005 (2.62d), D0.02 (2.98d), O0.005 (2.62d), O0.02 (2.98d) |
| `1120780` | `2.9210` | `D0.02` | `597` | `0/0` | D0.005 (1.93d), D0.02 (2.92d), I0.005 (1.19d), I0.02 (1.04d), O0.005 (1.93d), O0.02 (2.92d) |
| `100642` | `2.9156` | `D0.005` | `791` | `1/2` | D0.005 (2.92d), D0.02 (2.03d), I0.02 (1.07d), O0.005 (2.92d), O0.02 (2.03d) |
| `1341742` | `2.8683` | `D0.005` | `3488` | `4/21` | D0.005 (2.87d), D0.02 (2.08d), I0.005 (1.62d), I0.02 (1.99d), O0.005 (2.87d), O0.02 (2.08d) |
| `196194` | `2.8593` | `D0.02` | `420` | `0/0` | D0.005 (1.24d), D0.02 (2.86d), I0.005 (1.24d), I0.02 (1.04d), O0.02 (2.86d) |
| `1307400` | `2.8441` | `D0.02` | `2481` | `0/1` | D0.005 (1.47d), D0.02 (2.84d), I0.005 (1.03d), O0.005 (1.47d), O0.02 (2.84d) |
| `107041` | `2.7820` | `D0.02` | `5298` | `0/12` | D0.005 (1.04d), D0.02 (2.78d), O0.005 (1.04d), O0.02 (2.78d) |
| `39010` | `2.7645` | `D0.02` | `3776` | `0/11` | D0.005 (1.75d), D0.02 (2.76d), O0.005 (1.75d), O0.02 (2.76d) |
| `178193` | `2.7549` | `D0.02` | `3271` | `0/30` | D0.005 (2.44d), D0.02 (2.75d), I0.005 (1.13d), O0.005 (2.44d), O0.02 (2.75d) |
| `96076` | `2.7494` | `D0.005` | `315` | `0/0` | D0.005 (2.75d), D0.02 (1.53d), I0.005 (2.75d), I0.02 (1.36d), O0.005 (1.34d), O0.02 (1.58d) |
| `113863` | `2.7442` | `D0.005` | `3451` | `0/1` | D0.005 (2.74d), D0.02 (2.36d), O0.005 (2.74d), O0.02 (2.36d) |
| `92420` | `2.6870` | `D0.02` | `53` | `0/0` | D0.005 (1.67d), D0.02 (2.69d), O0.005 (1.67d), O0.02 (2.69d) |
| `472190` | `2.6863` | `D0.02` | `8856` | `0/0` | D0.005 (1.31d), D0.02 (2.69d), I0.005 (1.31d), O0.005 (1.09d), O0.02 (2.69d) |
| `650178` | `2.6517` | `D0.02` | `10560` | `15/48` | D0.005 (1.79d), D0.02 (2.65d), I0.005 (1.07d), O0.005 (1.79d), O0.02 (2.65d) |
| `200011` | `2.6503` | `D0.02` | `396` | `0/0` | D0.005 (1.52d), D0.02 (2.65d), O0.005 (1.52d), O0.02 (2.65d) |
| `97590` | `2.6478` | `D0.005` | `500` | `0/0` | D0.005 (2.65d), I0.005 (2.65d), O0.005 (1.11d) |
| `60927` | `2.6255` | `D0.02` | `343` | `0/1` | D0.005 (2.12d), D0.02 (2.63d), I0.005 (2.12d), O0.02 (2.63d) |
| `68335` | `2.6006` | `D0.005` | `309` | `0/0` | D0.005 (2.60d), D0.02 (1.37d), O0.005 (2.60d), O0.02 (1.40d) |
| `113418` | `2.5793` | `D0.02` | `1687` | `0/4` | D0.005 (2.30d), D0.02 (2.58d), I0.005 (1.04d), O0.005 (2.30d), O0.02 (2.58d) |
| `77916` | `2.5134` | `D0.02` | `1035` | `0/0` | D0.02 (2.51d), O0.02 (2.51d) |
| `251402` | `2.4637` | `D0.005` | `320` | `0/0` | D0.005 (2.46d), D0.02 (1.40d), I0.005 (2.46d), O0.005 (2.18d), O0.02 (1.40d) |
| `113861` | `2.4531` | `D0.02` | `1307` | `0/0` | D0.005 (2.25d), D0.02 (2.45d), O0.005 (2.25d), O0.02 (2.45d) |
| `591250` | `2.4462` | `D0.02` | `94` | `0/0` | D0.005 (2.00d), D0.02 (2.45d), I0.005 (2.00d), O0.02 (2.45d) |
| `914672` | `2.4279` | `D0.02` | `2198` | `0/14` | D0.005 (2.22d), D0.02 (2.43d), O0.005 (2.22d), O0.02 (2.43d) |
| `73464` | `2.3626` | `D0.02` | `340` | `0/1` | D0.02 (2.36d), I0.02 (1.19d), O0.02 (2.36d) |
| `1223675` | `2.3485` | `D0.02` | `385` | `0/0` | D0.005 (1.08d), D0.02 (2.35d), O0.005 (1.08d), O0.02 (2.35d) |
| `139765` | `2.2751` | `O0.02` | `21` | `0/0` | O0.02 (2.28d) |
| `137976` | `2.2683` | `D0.02` | `867` | `0/5` | D0.005 (1.02d), D0.02 (2.27d), O0.005 (1.02d), O0.02 (2.27d) |
| `472078` | `2.2602` | `D0.02` | `593` | `0/0` | D0.005 (1.04d), D0.02 (2.26d), O0.005 (1.04d), O0.02 (2.26d) |
| `89538` | `2.2307` | `D0.02` | `74` | `0/0` | D0.005 (1.73d), D0.02 (2.23d), O0.005 (1.73d), O0.02 (2.23d) |
| `663109` | `2.2215` | `D0.02` | `88` | `0/0` | D0.02 (2.22d), O0.02 (2.22d) |
| `103146` | `2.2102` | `D0.02` | `257` | `0/0` | D0.005 (1.97d), D0.02 (2.21d), O0.005 (1.97d), O0.02 (2.21d) |
| `520647` | `2.1979` | `D0.02` | `97` | `0/0` | D0.02 (2.20d), O0.02 (2.20d) |
| `37886` | `2.1888` | `D0.005` | `738` | `0/2` | D0.005 (2.19d), D0.02 (1.71d), O0.005 (2.19d), O0.02 (1.71d) |
| `105120` | `2.1677` | `D0.02` | `98` | `0/0` | D0.02 (2.17d), O0.02 (2.17d) |
| `1307396` | `2.1625` | `D0.02` | `183` | `0/0` | D0.005 (1.05d), D0.02 (2.16d), I0.005 (1.05d), I0.02 (1.07d), O0.005 (1.05d), O0.02 (2.16d) |
| `567038` | `2.1587` | `D0.02` | `306` | `0/0` | D0.005 (1.63d), D0.02 (2.16d), O0.005 (1.63d), O0.02 (2.16d) |
| `96069` | `2.1563` | `D0.02` | `586` | `0/2` | D0.005 (1.38d), D0.02 (2.16d), O0.005 (1.38d), O0.02 (2.16d) |
| `697220` | `2.1522` | `D0.02` | `926` | `0/4` | D0.005 (1.38d), D0.02 (2.15d), O0.005 (1.38d), O0.02 (2.15d) |
| `62593` | `2.1511` | `D0.005` | `474` | `0/0` | D0.005 (2.15d), D0.02 (1.67d), I0.005 (1.03d), I0.02 (1.30d), O0.005 (2.15d), O0.02 (1.67d) |
| `65604` | `2.1390` | `D0.02` | `28` | `0/0` | D0.02 (2.14d), O0.02 (2.14d) |
| `375281` | `2.1145` | `D0.02` | `607` | `0/0` | D0.02 (2.11d), O0.02 (2.11d) |
| `92415` | `2.1117` | `D0.02` | `2683` | `0/2` | D0.005 (1.90d), D0.02 (2.11d), I0.005 (1.90d), O0.005 (1.71d), O0.02 (2.11d) |
| `73738` | `2.0966` | `D0.02` | `4384` | `0/0` | D0.02 (2.10d), O0.02 (2.10d) |
| `99836` | `2.0925` | `D0.02` | `254` | `0/0` | D0.005 (1.54d), D0.02 (2.09d), O0.005 (1.54d), O0.02 (2.09d) |
| `132536` | `2.0917` | `D0.02` | `2230` | `0/19` | D0.005 (1.70d), D0.02 (2.09d), O0.005 (1.70d), O0.02 (2.09d) |
| `636811` | `2.0724` | `D0.02` | `841` | `0/3` | D0.005 (1.58d), D0.02 (2.07d), O0.005 (1.58d), O0.02 (2.07d) |
| `135677` | `2.0580` | `D0.02` | `538` | `0/2` | D0.005 (1.49d), D0.02 (2.06d), I0.005 (1.21d), I0.02 (2.03d), O0.005 (1.49d), O0.02 (2.06d) |
| `37991` | `2.0534` | `D0.02` | `752` | `0/0` | D0.005 (1.51d), D0.02 (2.05d), I0.005 (1.51d), I0.02 (2.05d), O0.005 (1.08d) |
| `133993` | `2.0478` | `D0.02` | `77` | `0/0` | D0.005 (1.73d), D0.02 (2.05d), O0.005 (1.73d), O0.02 (2.05d) |
| `48940` | `2.0475` | `D0.005` | `600` | `0/1` | D0.005 (2.05d), D0.02 (1.65d), O0.005 (2.05d), O0.02 (1.65d) |
| `39353` | `2.0423` | `D0.005` | `28` | `0/1` | D0.005 (2.04d), D0.02 (1.22d), O0.005 (2.04d), O0.02 (1.22d) |
| `693471` | `2.0404` | `D0.02` | `357` | `0/0` | D0.005 (1.11d), D0.02 (2.04d), I0.005 (1.02d), O0.005 (1.11d), O0.02 (2.04d) |
| `472032` | `2.0276` | `D0.02` | `989` | `0/0` | D0.005 (1.26d), D0.02 (2.03d), I0.005 (1.10d), O0.005 (1.26d), O0.02 (2.03d) |
| `1417955` | `2.0173` | `D0.02` | `824` | `0/0` | D0.005 (1.46d), D0.02 (2.02d), I0.005 (1.41d), I0.02 (1.32d), O0.005 (1.46d), O0.02 (2.02d) |
| `635751` | `1.9673` | `D0.02` | `75` | `0/0` | D0.02 (1.97d), O0.02 (1.97d) |
| `779996` | `1.9596` | `D0.02` | `133` | `0/0` | D0.02 (1.96d), O0.02 (1.96d) |
| `97503` | `1.9547` | `D0.02` | `1127` | `0/3` | D0.005 (1.84d), D0.02 (1.95d), I0.02 (1.60d), O0.005 (1.84d), O0.02 (1.95d) |
| `702404` | `1.9530` | `D0.02` | `118` | `0/0` | D0.005 (1.63d), D0.02 (1.95d), O0.005 (1.63d), O0.02 (1.95d) |
| `1458688` | `1.9512` | `D0.02` | `2793` | `0/10` | D0.005 (1.42d), D0.02 (1.95d), O0.005 (1.42d), O0.02 (1.95d) |
| `777040` | `1.9364` | `D0.02` | `461` | `0/0` | D0.005 (1.14d), D0.02 (1.94d), O0.005 (1.14d), O0.02 (1.94d) |
| `37881` | `1.9322` | `D0.02` | `222` | `0/0` | D0.005 (1.91d), D0.02 (1.93d), O0.005 (1.91d), O0.02 (1.93d) |
| `500120` | `1.9154` | `D0.02` | `12` | `0/0` | D0.02 (1.92d), O0.02 (1.92d) |
| `1315832` | `1.8748` | `D0.02` | `95` | `0/0` | D0.02 (1.87d), O0.02 (1.87d) |
| `98625` | `1.8699` | `D0.005` | `61` | `0/0` | D0.005 (1.87d), D0.02 (1.19d), I0.005 (1.87d), I0.02 (1.19d) |
| `1129074` | `1.8689` | `D0.02` | `1121` | `0/0` | D0.005 (1.18d), D0.02 (1.87d), O0.005 (1.18d), O0.02 (1.87d) |
| `110203` | `1.8252` | `D0.02` | `155` | `0/0` | D0.02 (1.83d), O0.02 (1.83d) |
| `94731` | `1.7750` | `D0.02` | `62` | `0/0` | D0.005 (1.19d), D0.02 (1.78d), O0.005 (1.19d), O0.02 (1.78d) |
| `39677` | `1.7749` | `D0.02` | `117` | `0/0` | D0.02 (1.77d), O0.02 (1.77d) |
| `129908` | `1.7677` | `D0.02` | `381` | `0/1` | D0.005 (1.21d), D0.02 (1.77d), O0.005 (1.21d), O0.02 (1.77d) |
| `215990` | `1.7668` | `D0.02` | `3538` | `0/0` | D0.02 (1.77d), O0.02 (1.77d) |
| `110782` | `1.7665` | `D0.005` | `37` | `0/0` | D0.005 (1.77d), D0.02 (1.76d), O0.005 (1.77d), O0.02 (1.76d) |
| `212094` | `1.7557` | `D0.02` | `614` | `0/5` | D0.005 (1.17d), D0.02 (1.76d), O0.005 (1.17d), O0.02 (1.76d) |
| `375277` | `1.7520` | `D0.02` | `413` | `0/0` | D0.005 (1.46d), D0.02 (1.75d), O0.005 (1.46d), O0.02 (1.75d) |
| `1315830` | `1.7446` | `D0.02` | `206` | `0/0` | D0.02 (1.74d), O0.02 (1.74d) |
| `225958` | `1.7024` | `D0.02` | `528` | `8/7` | D0.005 (1.53d), D0.02 (1.70d), I0.005 (1.48d), I0.02 (1.70d), O0.005 (1.53d) |
| `66478` | `1.6767` | `D0.02` | `68` | `0/1` | D0.005 (1.14d), D0.02 (1.68d), I0.005 (1.04d), O0.005 (1.14d), O0.02 (1.68d) |
| `86593` | `1.6732` | `D0.02` | `2951` | `0/6` | D0.005 (1.10d), D0.02 (1.67d), O0.005 (1.10d), O0.02 (1.67d) |
| `1458674` | `1.6726` | `D0.02` | `3290` | `0/0` | D0.005 (1.35d), D0.02 (1.67d), O0.005 (1.35d), O0.02 (1.67d) |
| `61585` | `1.6475` | `D0.005` | `631` | `0/0` | D0.005 (1.65d), D0.02 (1.37d), O0.005 (1.65d), O0.02 (1.37d) |
| `1458694` | `1.6154` | `D0.02` | `146` | `0/0` | D0.02 (1.62d), O0.02 (1.62d) |
| `52733` | `1.6070` | `D0.005` | `244` | `0/2` | D0.005 (1.61d), D0.02 (1.19d), O0.005 (1.61d), O0.02 (1.19d) |
| `611676` | `1.6068` | `D0.02` | `173` | `0/0` | D0.02 (1.61d), O0.02 (1.61d) |
| `215992` | `1.6020` | `D0.02` | `28` | `0/0` | D0.02 (1.60d), O0.02 (1.60d) |
| `958472` | `1.5979` | `D0.02` | `219` | `0/1` | D0.005 (1.13d), D0.02 (1.60d), O0.005 (1.13d), O0.02 (1.60d) |
| `88580` | `1.5780` | `D0.02` | `408` | `0/1` | D0.005 (1.34d), D0.02 (1.58d), O0.005 (1.34d), O0.02 (1.58d) |
| `270392` | `1.5643` | `D0.02` | `16` | `0/0` | D0.02 (1.56d), O0.02 (1.56d) |
| `96967` | `1.5470` | `D0.02` | `49` | `0/0` | D0.02 (1.55d), O0.02 (1.55d) |
| `472031` | `1.5456` | `D0.005` | `973` | `0/11` | D0.005 (1.55d), D0.02 (1.21d), O0.005 (1.55d), O0.02 (1.21d) |
| `86235` | `1.5152` | `D0.005` | `256` | `0/0` | D0.005 (1.52d), D0.02 (1.27d), O0.005 (1.52d), O0.02 (1.27d) |
| `44952` | `1.5107` | `D0.005` | `859` | `2/2` | D0.005 (1.51d), D0.02 (1.30d), I0.005 (1.51d), I0.02 (1.30d), O0.02 (1.08d) |
| `105230` | `1.4573` | `D0.005` | `158` | `0/0` | D0.005 (1.46d), O0.005 (1.46d) |
| `81148` | `1.4529` | `D0.02` | `658` | `0/2` | D0.005 (1.26d), D0.02 (1.45d), I0.005 (1.10d), I0.02 (1.05d), O0.005 (1.26d), O0.02 (1.45d) |
| `814667` | `1.4506` | `D0.02` | `134` | `0/0` | D0.005 (1.36d), D0.02 (1.45d), O0.005 (1.36d), O0.02 (1.45d) |
| `47774` | `1.4443` | `D0.02` | `1` | `0/0` | D0.02 (1.44d), O0.02 (1.44d) |
| `129926` | `1.4410` | `D0.02` | `30` | `0/0` | D0.005 (1.05d), D0.02 (1.44d), I0.005 (1.05d), I0.02 (1.44d) |
| `267666` | `1.4350` | `D0.005` | `16` | `0/0` | D0.005 (1.44d), O0.005 (1.44d) |
| `92614` | `1.4142` | `D0.005` | `483` | `0/0` | D0.005 (1.41d), O0.005 (1.41d) |
| `703558` | `1.3964` | `D0.02` | `56` | `0/0` | D0.005 (1.09d), D0.02 (1.40d), O0.005 (1.09d), O0.02 (1.40d) |
| `37883` | `1.3956` | `D0.02` | `826` | `0/1` | D0.005 (1.27d), D0.02 (1.40d), O0.005 (1.27d), O0.02 (1.40d) |
| `188495` | `1.3853` | `D0.02` | `123` | `0/0` | D0.005 (1.06d), D0.02 (1.39d), O0.005 (1.06d), O0.02 (1.39d) |
| `1036311` | `1.3763` | `D0.02` | `120` | `0/0` | D0.02 (1.38d), O0.02 (1.38d) |
| `105765` | `1.3579` | `D0.02` | `3256` | `0/2` | D0.005 (1.07d), D0.02 (1.36d), I0.02 (1.12d), O0.005 (1.07d), O0.02 (1.36d) |
| `1158263` | `1.3290` | `D0.005` | `100` | `0/0` | D0.005 (1.33d), O0.005 (1.33d) |
| `71046` | `1.3012` | `D0.02` | `31` | `0/0` | D0.02 (1.30d), O0.02 (1.30d) |
| `118032` | `1.2671` | `D0.02` | `960` | `0/2` | D0.005 (1.15d), D0.02 (1.27d), O0.005 (1.15d), O0.02 (1.27d) |
| `135676` | `1.2553` | `D0.005` | `773` | `0/0` | D0.005 (1.26d), D0.02 (1.17d), I0.005 (1.20d), I0.02 (1.15d), O0.005 (1.26d), O0.02 (1.17d) |
| `91013` | `1.2452` | `O0.02` | `91` | `0/0` | D0.005 (1.21d), O0.005 (1.21d), O0.02 (1.25d) |
| `472201` | `1.2394` | `D0.005` | `1038` | `0/1` | D0.005 (1.24d), D0.02 (1.08d), O0.005 (1.24d), O0.02 (1.08d) |
| `1458682` | `1.2363` | `D0.02` | `78` | `0/0` | D0.005 (1.13d), D0.02 (1.24d), O0.005 (1.13d), O0.02 (1.24d) |
| `110358` | `1.2351` | `O0.02` | `58` | `0/0` | D0.02 (1.23d), O0.02 (1.24d) |
| `1501547` | `1.2332` | `D0.02` | `109` | `0/0` | D0.005 (1.20d), D0.02 (1.23d), O0.005 (1.20d), O0.02 (1.23d) |
| `96065` | `1.2317` | `D0.02` | `118` | `0/0` | D0.02 (1.23d), O0.02 (1.23d) |
| `958471` | `1.2306` | `D0.005` | `33` | `0/0` | D0.005 (1.23d), D0.02 (1.07d), I0.005 (1.23d), O0.005 (1.07d), O0.02 (1.07d) |
| `100894` | `1.2265` | `D0.005` | `2356` | `3/3` | D0.005 (1.23d), D0.02 (1.02d), I0.005 (1.23d), O0.02 (1.02d) |
| `57656` | `1.2007` | `D0.02` | `163` | `0/2` | D0.02 (1.20d), O0.02 (1.20d) |
| `821369` | `1.1909` | `D0.02` | `47` | `0/0` | D0.02 (1.19d), I0.02 (1.07d), O0.02 (1.19d) |
| `67929` | `1.1663` | `D0.02` | `114` | `0/2` | D0.005 (1.11d), D0.02 (1.17d), O0.005 (1.11d), O0.02 (1.17d) |
| `72203` | `1.1355` | `D0.005` | `25` | `0/0` | D0.005 (1.14d), O0.005 (1.14d) |
| `314590` | `1.0922` | `D0.02` | `358` | `0/0` | D0.02 (1.09d), O0.02 (1.09d) |
| `41984` | `1.0920` | `D0.005` | `300` | `0/0` | D0.005 (1.09d), D0.02 (1.07d), O0.005 (1.09d), O0.02 (1.07d) |
| `736024` | `1.0822` | `D0.005` | `16` | `0/0` | D0.005 (1.08d), I0.005 (1.08d) |
| `104738` | `1.0794` | `D0.02` | `26` | `0/0` | D0.02 (1.08d), O0.02 (1.08d) |
| `134601` | `1.0740` | `D0.02` | `29` | `0/0` | D0.02 (1.07d), O0.02 (1.07d) |
| `827640` | `1.0694` | `D0.005` | `4` | `0/0` | D0.005 (1.07d), D0.02 (1.07d), O0.005 (1.07d), O0.02 (1.07d) |
| `238638` | `1.0576` | `D0.005` | `13` | `0/0` | D0.005 (1.06d), O0.005 (1.06d) |
| `54820` | `1.0337` | `D0.02` | `6` | `0/0` | D0.02 (1.03d), I0.02 (1.03d) |
| `41521` | `1.0303` | `D0.02` | `16` | `0/0` | D0.005 (1.03d), D0.02 (1.03d), I0.005 (1.03d), I0.02 (1.03d) |
| `263199` | `1.0254` | `D0.02` | `2` | `0/0` | D0.02 (1.03d), I0.02 (1.03d) |
| `77932` | `1.0249` | `O0.02` | `2` | `0/0` | O0.02 (1.02d) |
| `200005` | `1.0244` | `D0.005` | `1` | `0/0` | D0.005 (1.02d), O0.005 (1.02d) |
| `38639` | `1.0218` | `D0.005` | `2` | `0/0` | D0.005 (1.02d), O0.005 (1.02d) |
