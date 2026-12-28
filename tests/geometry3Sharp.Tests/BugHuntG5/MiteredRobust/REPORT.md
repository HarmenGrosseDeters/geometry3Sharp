# MeshMiteredOffset Robustness Measurement Report (`#2363`, `#3134`)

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
