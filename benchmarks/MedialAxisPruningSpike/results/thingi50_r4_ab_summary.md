# Thingi50 Round 4 A/B & Coverage-Guard Regression (50 Models) Summary

- **Canary gate:** `VALID`
- **Dataset census:** `50` closed solids (`1044`–`14802` tris, med `3548`; repaired=`0`, max boundary pre-weld=`0`, post-weld=`0`; `iso1x -> iso2x` pairs=`50/50`, ratio med `1.97x`; timeouts=`0`).

## Timing Breakdown (clean, 5x Shuffled `rule_ms` Medians)

| Stage / Method | Median (ms) | p90 (ms) | Max (ms) |
|---|---|---|---|
| `Stage 1: Shrinking Balls + Seeds` | `506.39` | `2433.73` | `5914.00` |
| `Stage 2: Consolidation + Contact MEB` | `67.24` | `233.73` | `602.58` |
| `Stage 3: 2-Complex + GF(2) + BaseCollapse` | `1021.66` | `3847.49` | `12817.24` |
| `Extract Total (Stages 1+2+3)` | `2056.80` | `5901.85` | `14498.89` |
| `Rule: LambdaMA1x (med5)` | `7.08` | `26.73` | `51.38` |
| `Rule: LengthPrune3x (med5)` | `40.95` | `167.61` | `416.42` |
| `Rule: CarriedFlowExcl (med5)` | `35.46` | `145.19` | `374.35` |
| `Rule: CarriedFlowGuarded (med5)` | `43.72` | `161.28` | `334.02` |
| `Total Extract + CarriedFlowGuarded` | `2086.04` | `5989.59` | `14717.63` |
| `Existing MeshWallThickness(InscribedSphere)` | `232.30` | `710.69` | `1971.84` |

- **End-to-end runtime ratio `(Extract + CarriedFlowGuarded) / MeshWallThickness(IS)`:** **`8.32x`** median (`p10 3.18x`, `p90 21.06x`, `max 105.96x`); max total time `14717.6 ms`.

| `rule_ms_med5` Ratio (on `clean`) | Identical Outputs? | Median | gm | p10 – p90 | Max |
|---|---|---|---|---|---|
| `CarriedFlowExcl / CarriedFlowExclLegacyLune` | `50/50 identical (A/A floor)` | `1.00` | `0.87` | `0.40 – 1.29` | `2.16` |
| `CarriedFlowGuarded / CarriedFlowExcl` | `1/50` | `1.08` | `1.12` | `0.74 – 1.98` | `2.78` |
| `CarriedFlowGuarded / LengthPrune3x` | `0/50` | `0.92` | `0.90` | `0.60 – 1.40` | `1.75` |
| `CarriedFlowGuarded / LambdaMA1x` | `1/50` | `4.91` | `5.91` | `2.19 – 20.14` | `114.90` |

## All-Methods Summary (`noisy` vs `clean` & `iso1x -> iso2x`)

| Method | `clean` `N/F/B` (med) | `noisy` `B` (med/max) | `SpurB` (med/sum) | `noisy` `Cov%` / `Gap` | `iso2x B-Drift%` (med/p90) | `iso2x 2SHaus%` (med/max) | `CovDrop > 5%` | `Betti Brk%` vs Raw/Solid | `rule_ms` med5 |
|---|---|---|---|---|---|---|---|---|---|
| `RawVoronoi` | `3352/10990/1` | `72/1871` | `70.5/11390` | `85.19%` / `0.0194` | `0.0%/40.0%` | `2.90%/8.59%` | `0/50` | `0.0%/98.0%` | `13.18` |
| `LengthPrune0_5x` | `3348/10898/1` | `68/1633` | `66.5/10287` | `85.17%` / `0.0194` | `0.0%/28.6%` | `2.90%/8.59%` | `0/50` | `0.0%/98.0%` | `44.78` |
| `LengthPrune1x` | `3286/10625/1` | `61/1392` | `59.0/9506` | `85.15%` / `0.0194` | `0.0%/77.8%` | `2.90%/8.59%` | `0/50` | `0.0%/98.0%` | `24.81` |
| `LengthPrune1_5x` | `3235/10176/1` | `68/1284` | `67.0/8840` | `85.13%` / `0.0194` | `0.0%/100.0%` | `2.90%/8.59%` | `1/50` | `0.0%/98.0%` | `42.24` |
| `LengthPrune2x` | `3152/9456/2` | `64/1257` | `62.5/8273` | `84.81%` / `0.0197` | `45.0%/200.0%` | `2.90%/8.59%` | `2/50` | `0.0%/98.0%` | `31.25` |
| `LengthPrune2_5x` | `3114/9049/2` | `64/1241` | `59.5/7966` | `83.88%` / `0.0200` | `50.0%/200.0%` | `2.86%/8.59%` | `2/50` | `0.0%/98.0%` | `36.32` |
| `LengthPrune3x` | `3046/8493/4` | `64/1227` | `57.0/7791` | `82.24%` / `0.0208` | `50.0%/200.0%` | `3.11%/8.59%` | `9/50` | `0.0%/98.0%` | `40.95` |
| `LengthPrune3_5x` | `2928/8033/5` | `64/1222` | `51.0/7582` | `80.72%` / `0.0222` | `32.8%/180.0%` | `3.05%/8.59%` | `15/50` | `0.0%/98.0%` | `39.54` |
| `LengthPrune4x` | `2769/7478/7` | `66/1220` | `54.0/7380` | `79.54%` / `0.0222` | `50.0%/157.1%` | `3.05%/8.59%` | `18/50` | `0.0%/98.0%` | `59.30` |
| `LengthPrune4_5x` | `2563/6938/7` | `68/1117` | `58.0/7225` | `79.05%` / `0.0227` | `50.0%/250.0%` | `3.17%/8.59%` | `23/50` | `0.0%/98.0%` | `44.73` |
| `LengthPrune5x` | `2462/6508/8` | `73/1051` | `66.5/6934` | `76.73%` / `0.0237` | `44.9%/250.0%` | `3.17%/8.59%` | `29/50` | `0.0%/98.0%` | `46.84` |
| `LengthPrune6x` | `2236/5681/11` | `80/1079` | `68.5/6602` | `74.40%` / `0.0269` | `88.2%/350.0%` | `3.50%/8.59%` | `40/50` | `0.0%/98.0%` | `46.02` |
| `LengthPrune8x` | `1736/4168/17` | `94/1067` | `64.0/6155` | `69.89%` / `0.0306` | `63.6%/240.0%` | `4.22%/8.61%` | `47/50` | `0.0%/98.0%` | `66.15` |
| `LambdaMA1x` | `1584/4757/4` | `25/100` | `14.0/1180` | `63.58%` / `0.0477` | `50.0%/100.0%` | `3.04%/18.03%` | `49/50` | `100.0%/100.0%` | `7.08` |
| `LambdaMA2x` | `555/1732/1` | `12/59` | `8.5/566` | `36.41%` / `0.0944` | `50.0%/200.0%` | `3.37%/100.00%` | `50/50` | `100.0%/100.0%` | `3.26` |
| `ThetaSMA30` | `3352/10990/1` | `72/1871` | `70.5/11390` | `85.19%` / `0.0194` | `0.0%/40.0%` | `2.90%/8.59%` | `0/50` | `0.0%/98.0%` | `12.44` |
| `ThetaSMA60` | `3287/10330/4` | `134/1964` | `129.0/13514` | `84.38%` / `0.0200` | `50.7%/300.0%` | `2.69%/9.63%` | `1/50` | `100.0%/100.0%` | `13.21` |
| `CarriedFlowTet` | `2822/10042/1` | `36/551` | `29.5/3274` | `78.85%` / `0.0257` | `0.0%/66.7%` | `3.69%/16.47%` | `21/50` | `0.0%/98.0%` | `39.73` |
| `CarriedFlowExcl0_25x` | `3060/10384/1` | `28/505` | `24.5/2734` | `79.57%` / `0.0231` | `0.0%/50.0%` | `3.61%/13.68%` | `15/50` | `0.0%/98.0%` | `32.94` |
| `CarriedFlowExcl` | `2699/9953/1` | `40/559` | `27.5/3295` | `77.62%` / `0.0282` | `0.0%/75.0%` | `3.76%/22.84%` | `24/50` | `0.0%/98.0%` | `35.46` |
| `CarriedFlowExcl1x` | `2316/7738/2` | `50/554` | `34.5/3406` | `73.80%` / `0.0390` | `0.0%/75.0%` | `4.11%/30.19%` | `39/50` | `0.0%/98.0%` | `49.67` |
| `CarriedFlowExcl1_5x` | `1698/4892/4` | `53/552` | `31.5/3527` | `65.86%` / `0.0574` | `0.0%/63.2%` | `4.36%/30.19%` | `42/50` | `0.0%/98.0%` | `40.00` |
| `CarriedFlowExcl2x` | `1340/3134/5` | `55/550` | `36.0/3767` | `57.41%` / `0.0657` | `1.4%/50.0%` | `4.70%/62.27%` | `46/50` | `0.0%/98.0%` | `46.95` |
| `CarriedFlowExclLegacyLune` | `2699/9953/1` | `40/559` | `27.5/3295` | `77.62%` / `0.0282` | `0.0%/75.0%` | `3.76%/22.84%` | `24/50` | `0.0%/98.0%` | `54.80` |
| `CarriedFlowGuarded` | `3215/10522/1` | `71/2101` | `69.5/10548` | `84.82%` / `0.0197` | `0.0%/50.0%` | `2.90%/8.59%` | `0/50` | `0.0%/98.0%` | `43.72` |
| `CarriedFlowGuarded1x` | `3156/10223/1` | `71/2101` | `69.5/10631` | `84.79%` / `0.0197` | `0.0%/66.7%` | `2.90%/8.59%` | `0/50` | `0.0%/98.0%` | `47.98` |

## Fine `0.5x` `LengthPrune` Oracle & 10,000-Resample Bootstrap Analysis

### All Usable Models (50) — `CarriedFlowGuarded` (`n = 50`)
- **Interpolation support:** `CovFrac` bracketed `50/50` (clamped `0/50`); `MaxGapDiag` bracketed `50/50` (clamped `0/50`).
- **`gm((b + 1) / (b_LP_oracle + 1))` at matched `CovFrac`:** **`1.040`** (95% CI **`[0.958, 1.128]`**; W/T/L = `20/3/27`, sign-test `p = 3.817E-001`).
- **`gm((b + 1) / (b_LP_oracle + 1))` at matched `MaxGapDiag`:** **`0.898`** (95% CI `[0.808, 0.994]`).
- **Pooled `SpurB` reduction at matched `CovFrac`:** **`-21.3%`** (95% CI **`[-32.9%, -8.0%]`**; sums `10548` vs `8698.2`); at matched `MaxGapDiag`: `0.7%` (sums `10548` vs `10623.0`).
- **Context vs fixed `LengthPrune3x`:** `gm((b + 1)/(b_LP3x + 1))` = `1.135`.

### Multi-Branch Subset (RawB >= 2, 49) — `CarriedFlowGuarded` (`n = 49`)
- **Interpolation support:** `CovFrac` bracketed `49/49` (clamped `0/49`); `MaxGapDiag` bracketed `49/49` (clamped `0/49`).
- **`gm((b + 1) / (b_LP_oracle + 1))` at matched `CovFrac`:** **`1.041`** (95% CI **`[0.955, 1.133]`**; W/T/L = `20/2/27`, sign-test `p = 3.817E-001`).
- **`gm((b + 1) / (b_LP_oracle + 1))` at matched `MaxGapDiag`:** **`0.896`** (95% CI `[0.804, 0.995]`).
- **Pooled `SpurB` reduction at matched `CovFrac`:** **`-21.3%`** (95% CI **`[-33.0%, -8.2%]`**; sums `10548` vs `8698.2`); at matched `MaxGapDiag`: `0.7%` (sums `10548` vs `10623.0`).
- **Context vs fixed `LengthPrune3x`:** `gm((b + 1)/(b_LP3x + 1))` = `1.138`.

### Unguarded A/B — All Usable Models (50) — `CarriedFlowExcl` (`n = 50`)
- **Interpolation support:** `CovFrac` bracketed `40/50` (clamped `10/50`); `MaxGapDiag` bracketed `27/50` (clamped `23/50`).
- **`gm((b + 1) / (b_LP_oracle + 1))` at matched `CovFrac`:** **`0.519`** (95% CI **`[0.398, 0.649]`**; W/T/L = `42/1/7`, sign-test `p = 3.625E-007`).
- **`gm((b + 1) / (b_LP_oracle + 1))` at matched `MaxGapDiag`:** **`0.407`** (95% CI `[0.308, 0.516]`).
- **Pooled `SpurB` reduction at matched `CovFrac`:** **`46.5%`** (95% CI **`[23.7%, 66.4%]`**; sums `3295` vs `6156.6`); at matched `MaxGapDiag`: `55.8%` (sums `3295` vs `7457.8`).
- **Context vs fixed `LengthPrune3x`:** `gm((b + 1)/(b_LP3x + 1))` = `0.522`.

### Unguarded A/B — Multi-Branch Subset (49) — `CarriedFlowExcl` (`n = 49`)
- **Interpolation support:** `CovFrac` bracketed `39/49` (clamped `10/49`); `MaxGapDiag` bracketed `26/49` (clamped `23/49`).
- **`gm((b + 1) / (b_LP_oracle + 1))` at matched `CovFrac`:** **`0.512`** (95% CI **`[0.390, 0.644]`**; W/T/L = `42/0/7`, sign-test `p = 3.625E-007`).
- **`gm((b + 1) / (b_LP_oracle + 1))` at matched `MaxGapDiag`:** **`0.399`** (95% CI `[0.299, 0.510]`).
- **Pooled `SpurB` reduction at matched `CovFrac`:** **`46.5%`** (95% CI **`[23.3%, 66.3%]`**; sums `3295` vs `6156.6`); at matched `MaxGapDiag`: `55.8%` (sums `3295` vs `7457.8`).
- **Context vs fixed `LengthPrune3x`:** `gm((b + 1)/(b_LP3x + 1))` = `0.516`.

## Round 4 Coverage-Guard & Inward-Orientation Focus Cases (`985343 / 1505021 / 1601406 / 128344`)

| Model ID | `wall_med / delta` | `Raw` Clean `N/F/B` (`Cov%`) | Unguarded `CFE` Clean `N/F/B` (`Cov%`) | Guarded `CFG` Clean `N/F/B` (`Cov%`) | Guarded `CFG` `iso2x` `B` (`2SHaus%`) | `CFG` Clean `Betti` |
|---|---|---|---|---|---|---|
| `985343` | `0.34` | `8697/24451/1` (`100.0%`) | `619/5/64` (`8.2%`) | `7898/16091/2` (`100.0%`) | `1` (`1.65%`) | `(1,21,0)` |
| `1505021` | `0.99` | `11049/33994/18` (`97.2%`) | `2501/5588/97` (`38.8%`) | `10632/27418/19` (`97.2%`) | `12` (`2.11%`) | `(1,27,0)` |
| `1601406` | `0.60` | `20680/51469/2` (`93.6%`) | `1722/782/248` (`36.4%`) | `17533/32277/8` (`93.3%`) | `5` (`1.69%`) | `(1,72,0)` |
| `128344` | `1.68` | `9591/27590/18` (`77.6%`) | `6589/17906/72` (`63.7%`) | `8867/23896/24` (`75.9%`) | `5` (`1.93%`) | `(1,60,0)` |

