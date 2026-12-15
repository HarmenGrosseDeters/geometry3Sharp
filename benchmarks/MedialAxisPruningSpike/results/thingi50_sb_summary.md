# Thingi10K 50-Model Evaluation Summary (Round 3 — Sphere-Shrinking Medial Axis)

- **Canary gate:** `VALID`
- **Verdict:** stopped, cause understood: extraction dominates runtime (~98 %); branch reduction holds on noisy input (0.47 vs LP5x) but not on clean input; coverage collapse on 985343/1505021/1601406 (per [GX counter-review](https://github.com/HarmenGrosseDeters/geometry3Sharp/pull/2786#issuecomment-7742863428); `89518` resolved; re-openable lead: carried-flow pruning on noisy input, conditional on a faster medial extractor).
- **Dataset & selection:** `50/50` closed manifold Thingi10K meshes (`1044`–`14802` tris, median `3548` tris; seed `20261214`), `delta = 0.01 * diag`, registered `1%` boundary noise (`amp = 1.0 * delta`).
- **Remesh pairs & timeouts:** `50/50` closed `iso1x -> iso2x` pairs (`iso1x` fail=0, `iso2x` fail=0; triangle ratio median `1.97x`, p90 `2.17x`); timeouts = `0`.

## Timing & Runtime Baselines (ms on Clean Variants)

| Stage / Routine | Median (ms) | p90 (ms) | Max (ms) |
|---|---|---|---|
| `Extract (ShrinkingBall + Consolidation + 3CellCollapse)` | `2094.9` | `5789.1` | `15007.8` |
| `Consolidation + 3CellCollapse (within Extract)` | `1038.2` | `3831.4` | `12673.5` |
| `Rule only: LambdaMA1x (skeleton baseline)` | `7.2` | `39.8` | `71.2` |
| `Rule only: CarriedFlowExcl (0.5x)` | `26.6` | `129.0` | `296.6` |
| `Total Extract + LambdaMA1x` | `2118.9` | `5832.0` | `15032.6` |
| `Total Extract + CarriedFlowExcl` | `2127.2` | `5838.3` | `15284.1` |
| `Existing MeshWallThickness(InscribedSphere)` | `269.6` | `782.0` | `2077.8` |

- **Runtime ratios:** Total `(Extract + CarriedFlowExcl) / (Extract + LambdaMA1x)` = `1.01x` median (`1.03x` p90); rule-only `CarriedFlowExcl / LambdaMA1x` = `2.82x` median; `(Extract + CarriedFlowExcl) / MeshWallThickness(IS)` = `7.97x` median (`20.01x` p90).

## Pre-Collapse vs. Post-BaseCollapse Census (`Clean` & `Iso2x`)

- Clean `RawPre` median (`3405`N, `12024`F, `1`B) -> post `BaseCollapse` `RawBase` median (`3290`N, `10648`F, `1`B); `iso2x` branch drift drops `12.5% -> 0.0%`.

## All-Methods Thingi10K Benchmark Table (Unconditional Across All Models, 1% Noise)

| Method | Clean `N/F/B/L` (med) | Noisy `SpurB` (med/p90) | `SpurB` Pool vs `Len2x` | Noisy `Cov%` / `Gap` | Noisy `Chmf%` / `2SHaus%` | `Iso2x B%` (med/p90) | `Iso2x Chmf%` / `2SHaus%` | `Sheets (S/L)` / `Curve/Chord` | Rule `ms` (med/p90) |
|---|---|---|---|---|---|---|---|---|---|
| `RawVoronoi` | `3290/10648/1/0` | `69.5/599` | `-37.4%` | `85.29%` / `0.0195` | `0.84%` / `4.90%` | `0.0%/50.0%` | `0.54%` / `2.86%` | `0/1` / `0/0` | `13.3/74.0` |
| `LengthPrune0_5x` | `3284/10548/1/0` | `62.0/549` | `-23.2%` | `85.29%` / `0.0195` | `0.84%` / `4.90%` | `0.0%/28.6%` | `0.54%` / `2.86%` | `0/1` / `0/0` | `31.2/136.2` |
| `LengthPrune1x` | `3247/10115/1/0` | `58.0/495` | `-14.8%` | `85.22%` / `0.0195` | `0.86%` / `4.90%` | `0.0%/80.0%` | `0.55%` / `2.86%` | `0/1` / `0/0` | `33.2/124.8` |
| `LengthPrune2x` | `3090/9414/2/0` | `59.0/429` | `0.0%` | `84.66%` / `0.0200` | `0.87%` / `4.90%` | `0.0%/200.0%` | `0.57%` / `2.93%` | `0/1` / `1/0` | `48.9/144.8` |
| `LengthPrune3x` | `2877/8440/4/1` | `53.0/402` | `7.1%` | `82.34%` / `0.0208` | `0.90%` / `4.77%` | `39.1%/200.0%` | `0.61%` / `2.89%` | `0/1` / `3/0` | `36.4/151.8` |
| `LengthPrune5x` | `2418/6462/7/2` | `52.5/398` | `16.2%` | `76.73%` / `0.0237` | `0.94%` / `4.80%` | `75.0%/400.0%` | `0.68%` / `3.17%` | `0/1` / `5/0` | `48.6/183.4` |
| `LengthPrune8x` | `1716/4174/16/4` | `58.5/304` | `27.2%` | `69.81%` / `0.0306` | `1.08%` / `5.54%` | `69.0%/200.0%` | `0.77%` / `4.23%` | `1/1` / `12/0` | `50.6/207.9` |
| `LambdaMA1x` | `1588/4758/4/1` | `11.5/61` | `87.0%` | `63.86%` / `0.0477` | `0.94%` / `5.75%` | `50.0%/116.7%` | `0.65%` / `3.00%` | `0/1` / `10/6` | `7.2/39.8` |
| `LambdaMA2x` | `554/1732/2/0` | `8.5/26` | `93.0%` | `36.41%` / `0.0944` | `1.16%` / `6.59%` | `54.2%/200.0%` | `0.71%` / `3.45%` | `0/1` / `5/2` | `3.5/10.2` |
| `ThetaSMA30` | `3290/10648/1/0` | `69.5/599` | `-37.4%` | `85.29%` / `0.0195` | `0.84%` / `4.90%` | `0.0%/50.0%` | `0.54%` / `2.86%` | `0/1` / `0/0` | `11.2/67.2` |
| `ThetaSMA60` | `3236/10229/4/0` | `114.0/639` | `-61.5%` | `84.43%` / `0.0204` | `0.87%` / `5.04%` | `29.2%/200.0%` | `0.54%` / `2.77%` | `0/1` / `16/12` | `13.4/52.2` |
| `CarriedFlowTet` | `2747/9626/1/0` | `25.0/156` | `61.7%` | `78.98%` / `0.0254` | `0.98%` / `5.93%` | `0.0%/55.6%` | `0.60%` / `3.49%` | `0/1` / `1/0` | `34.8/118.2` |
| `CarriedFlowExcl0_25x` | `2912/10344/1/0` | `21.0/141` | `66.9%` | `79.63%` / `0.0231` | `0.91%` / `5.55%` | `0.0%/40.0%` | `0.58%` / `3.25%` | `0/1` / `0/0` | `27.0/162.6` |
| `CarriedFlowExcl` | `2644/9472/1/0` | `25.5/183` | `61.9%` | `77.78%` / `0.0282` | `0.97%` / `6.24%` | `0.0%/66.7%` | `0.60%` / `3.62%` | `0/1` / `0/0` | `26.6/129.0` |
| `CarriedFlowExcl1x` | `2302/7772/2/0` | `34.5/122` | `59.8%` | `73.64%` / `0.0411` | `1.12%` / `7.40%` | `0.0%/75.0%` | `0.64%` / `3.88%` | `0/1` / `2/0` | `35.2/144.4` |
| `CarriedFlowExcl1_5x` | `1726/5048/4/0` | `31.0/140` | `58.2%` | `65.69%` / `0.0574` | `1.28%` / `8.67%` | `0.0%/66.7%` | `0.71%` / `3.93%` | `0/1` / `3/0` | `35.2/142.7` |
| `CarriedFlowExcl2x` | `1316/3098/5/0` | `35.5/146` | `55.5%` | `57.87%` / `0.0646` | `1.67%` / `10.72%` | `5.1%/66.7%` | `0.85%` / `4.95%` | `0/1` / `4/0` | `39.6/182.8` |
| `CarriedFlowExclLegacyLune` | `2644/9472/1/0` | `25.5/183` | `61.9%` | `77.78%` / `0.0282` | `0.97%` / `6.24%` | `0.0%/66.7%` | `0.60%` / `3.62%` | `0/1` / `0/0` | `25.6/135.8` |

## Betti Homology Preservation Across Clean, 1%-Noisy, and Remeshed Variants

| Method | Clean vs Raw `Brk%` | Clean vs Solid `Brk%` | Noisy vs Raw `Brk%` | Noisy vs Solid `Brk%` | Iso1x vs Raw `Brk%` | Iso1x vs Solid `Brk%` | Iso2x vs Raw `Brk%` | Iso2x vs Solid `Brk%` |
|---|---|---|---|---|---|---|---|---|
| `RawVoronoi` | `0.0%` | `60.0%` | `0.0%` | `98.0%` | `0.0%` | `44.0%` | `0.0%` | `42.0%` |
| `LengthPrune0_5x` | `0.0%` | `60.0%` | `0.0%` | `98.0%` | `0.0%` | `44.0%` | `0.0%` | `42.0%` |
| `LengthPrune1x` | `0.0%` | `60.0%` | `0.0%` | `98.0%` | `0.0%` | `44.0%` | `0.0%` | `42.0%` |
| `LengthPrune2x` | `0.0%` | `60.0%` | `0.0%` | `98.0%` | `0.0%` | `44.0%` | `0.0%` | `42.0%` |
| `LengthPrune3x` | `0.0%` | `60.0%` | `0.0%` | `98.0%` | `0.0%` | `44.0%` | `0.0%` | `42.0%` |
| `LengthPrune5x` | `0.0%` | `60.0%` | `0.0%` | `98.0%` | `0.0%` | `44.0%` | `0.0%` | `42.0%` |
| `LengthPrune8x` | `0.0%` | `60.0%` | `0.0%` | `98.0%` | `0.0%` | `44.0%` | `0.0%` | `42.0%` |
| `LambdaMA1x` | `92.0%` | `94.0%` | `100.0%` | `100.0%` | `96.0%` | `98.0%` | `94.0%` | `96.0%` |
| `LambdaMA2x` | `94.0%` | `92.0%` | `100.0%` | `100.0%` | `96.0%` | `98.0%` | `98.0%` | `100.0%` |
| `ThetaSMA30` | `0.0%` | `60.0%` | `0.0%` | `98.0%` | `0.0%` | `44.0%` | `0.0%` | `42.0%` |
| `ThetaSMA60` | `84.0%` | `92.0%` | `98.0%` | `100.0%` | `96.0%` | `98.0%` | `96.0%` | `98.0%` |
| `CarriedFlowTet` | `0.0%` | `60.0%` | `0.0%` | `98.0%` | `0.0%` | `44.0%` | `0.0%` | `42.0%` |
| `CarriedFlowExcl0_25x` | `0.0%` | `60.0%` | `0.0%` | `98.0%` | `0.0%` | `44.0%` | `0.0%` | `42.0%` |
| `CarriedFlowExcl` | `0.0%` | `60.0%` | `0.0%` | `98.0%` | `0.0%` | `44.0%` | `0.0%` | `42.0%` |
| `CarriedFlowExcl1x` | `0.0%` | `60.0%` | `0.0%` | `98.0%` | `0.0%` | `44.0%` | `0.0%` | `42.0%` |
| `CarriedFlowExcl1_5x` | `0.0%` | `60.0%` | `0.0%` | `98.0%` | `0.0%` | `44.0%` | `0.0%` | `42.0%` |
| `CarriedFlowExcl2x` | `0.0%` | `60.0%` | `0.0%` | `98.0%` | `0.0%` | `44.0%` | `0.0%` | `42.0%` |
| `CarriedFlowExclLegacyLune` | `0.0%` | `60.0%` | `0.0%` | `98.0%` | `0.0%` | `44.0%` | `0.0%` | `42.0%` |

## `SphereLuneVolume` Cancellation Fix Quantification (`CarriedFlowExcl` vs. `CarriedFlowExclLegacyLune`)

- Evaluated pairs across all Thingi10K variants (`clean`, `1% noisy`, `iso1x`, `iso2x`): `200`.
- Pairs with ANY metric difference: `0/200` (`0` with branch-count delta); `max|dNodes| = 0`, `max|dBranches| = 0`, `max|dGap/Diag| = 0.000E+000`.

## Per-Model Matched-Coverage `LengthPrune` & 10,000-Resample Bootstrap Analysis (`seed 20261215`)

- **Paired models:** `50` (`CovFrac` strictly bracketed: `40/50`, clamped to closest ladder point: `10/50`; `MaxGap` strictly bracketed: `27/50`, clamped: `23/50`).
- **Pooled `SpurB` reduction vs fixed `LengthPrune2x`:** `61.9%` (95% CI `[36.2%, 78.9%]`; sums `3095` vs `8130`).
- **Pooled `SpurB` reduction at per-model matched `CovFrac`:** **`48.1%`** (95% CI **`[23.7%, 68.6%]`**; sums `3095` vs `5962.6`).
- **Per-model `CovFrac`-matched sign test (`CarriedFlowExcl < LenMatched`):** `37` wins, `2` ties, `11` losses (`p = 2.222E-004`), median per-model `(Flow - LenMatched)` = `-10.3` (95% CI `[-29.0, -5.2]`).
- **Pooled `SpurB` reduction at per-model matched `MaxGapDiag`:** **`57.2%`** (95% CI **`[32.2%, 75.2%]`**; sums `3095` vs `7225.4`; `37` wins / `4` ties / `9` losses, `p = 4.056E-005`).
- **Iso2x branch drift 95% CIs:** `RawVoronoi` median `0.0%` (`[0.0%, 0.0%]`); `CarriedFlowExcl` median `0.0%` (`[0.0%, 0.0%]`); `LengthPrune (CovFrac-matched)` median `57.0%`.
- **Runtime ratio 95% CIs:** Total `(Extract + CarriedFlowExcl) / MeshWallThickness(IS)` median `7.97x` (`[6.77x, 10.51x]`); Total vs `Extract + LambdaMA1x` median `1.01x` (`[1.01x, 1.01x]`).

## Diagnosed Round 2 Failure Cases Under Round 3 Sphere-Shrinking Medial Axis

| Model ID | Solid Betti | `Raw` Clean `N/F/B` | `Raw` Iso1x->Iso2x `B` (`Drift%`) | `Flow` Iso1x->Iso2x `B` (`Drift%`) | `Raw` Betti (clean / iso1x / iso2x) | `Flow` Noisy `SpurB` (`Cov%`) |
|---|---|---|---|---|---|---|
| `118916` | `(1,7,0)` | `7455/26385/1` | `1->1 (0.0%)` | `1->1 (0.0%)` | `(1,20,0) / (1,7,0) / (1,7,0)` | `71 (50.80%)` |
| `1501547` | `(1,3,0)` | `5294/15589/13` | `1->1 (0.0%)` | `1->1 (0.0%)` | `(1,29,0) / (1,3,0) / (1,4,0)` | `17 (76.69%)` |
| `985343` | `(1,21,0)` | `8706/24611/1` | `1->1 (0.0%)` | `134->140 (4.5%)` | `(1,21,0) / (1,47,0) / (1,50,0)` | `0 (15.61%)` |
| `89518` | `(1,5,0)` | `1662/5474/1` | `1->1 (0.0%)` | `1->1 (0.0%)` | `(1,5,0) / (1,5,0) / (1,5,0)` | `5 (78.93%)` |
