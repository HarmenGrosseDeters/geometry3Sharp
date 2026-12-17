# GSO Real Physical Scans (30 Models) — Round 4 Evaluation Summary

- **Canary gate:** `VALID`
- **Dataset census:** `30` closed solids (`4484`–`27882` tris, med `14234`; repaired=`2`, max boundary pre-weld=`9978`, post-weld=`4`; `iso1x -> iso2x` pairs=`30/30`, ratio med `1.80x`; timeouts=`0`).
- **Intrinsic real-scan roughness (vs 5-pass Taubin `smooth_ref`):** RMS/diag med `0.2857%` (p90 `0.4717%`), P90/diag med `0.4258%`, Max/diag med `2.3826%`.

## Timing Breakdown (raw_scan, 5x Shuffled `rule_ms` Medians)

| Stage / Method | Median (ms) | p90 (ms) | Max (ms) |
|---|---|---|---|
| `Stage 1: Shrinking Balls + Seeds` | `1386.64` | `2110.71` | `3396.39` |
| `Stage 2: Consolidation + Contact MEB` | `130.77` | `236.19` | `267.92` |
| `Stage 3: 2-Complex + GF(2) + BaseCollapse` | `1513.25` | `3892.85` | `6634.76` |
| `Extract Total (Stages 1+2+3)` | `3396.49` | `5588.48` | `8744.78` |
| `Rule: LambdaMA1x (med5)` | `8.94` | `54.62` | `78.26` |
| `Rule: LengthPrune3x (med5)` | `139.83` | `327.39` | `493.49` |
| `Rule: CarriedFlowExcl (med5)` | `106.06` | `230.71` | `384.96` |
| `Rule: CarriedFlowGuarded (med5)` | `108.73` | `242.21` | `398.91` |
| `Total Extract + CarriedFlowGuarded` | `3461.19` | `5875.95` | `8939.25` |
| `Existing MeshWallThickness(InscribedSphere)` | `1241.12` | `1960.21` | `3250.62` |

- **End-to-end runtime ratio `(Extract + CarriedFlowGuarded) / MeshWallThickness(IS)`:** **`2.96x`** median (`p10 1.71x`, `p90 7.24x`, `max 14.74x`); max total time `8939.2 ms`.

| `rule_ms_med5` Ratio (on `raw_scan`) | Identical Outputs? | Median | gm | p10 – p90 | Max |
|---|---|---|---|---|---|
| `CarriedFlowExcl / CarriedFlowExclLegacyLune` | `30/30 identical (A/A floor)` | `0.96` | `1.01` | `0.66 – 1.62` | `3.12` |
| `CarriedFlowGuarded / CarriedFlowExcl` | `4/30` | `1.05` | `1.05` | `0.79 – 1.35` | `2.34` |
| `CarriedFlowGuarded / LengthPrune3x` | `0/30` | `0.68` | `0.71` | `0.51 – 1.05` | `1.91` |
| `CarriedFlowGuarded / LambdaMA1x` | `0/30` | `6.94` | `7.11` | `3.59 – 15.11` | `64.51` |

## All-Methods Summary (`raw_scan` vs `smooth_ref` & `iso1x -> iso2x`)

| Method | `smooth_ref` `N/F/B` (med) | `raw_scan` `B` (med/max) | `SpurB` (med/sum) | `raw_scan` `Cov%` / `Gap` | `iso2x B-Drift%` (med/p90) | `iso2x 2SHaus%` (med/max) | `CovDrop > 5%` | `Betti Brk%` vs Raw/Solid | `rule_ms` med5 |
|---|---|---|---|---|---|---|---|---|---|
| `RawVoronoi` | `5685/24690/1` | `1/21` | `0.0/10` | `100.00%` / `0.0000` | `0.0%/100.0%` | `3.38%/9.02%` | `0/30` | `0.0%/40.0%` | `36.88` |
| `LengthPrune0_5x` | `5567/23788/1` | `1/21` | `0.0/10` | `100.00%` / `0.0000` | `0.0%/66.7%` | `3.38%/9.02%` | `0/30` | `0.0%/40.0%` | `94.97` |
| `LengthPrune1x` | `4855/18282/3` | `2/23` | `0.0/17` | `100.00%` / `0.0000` | `31.0%/100.0%` | `3.38%/9.02%` | `0/30` | `0.0%/40.0%` | `129.09` |
| `LengthPrune1_5x` | `4128/14684/4` | `4/43` | `0.0/27` | `100.00%` / `0.0000` | `46.5%/200.0%` | `3.49%/9.02%` | `0/30` | `0.0%/40.0%` | `131.52` |
| `LengthPrune2x` | `3736/11957/4` | `5/43` | `0.0/24` | `100.00%` / `0.0000` | `60.0%/300.0%` | `3.49%/9.02%` | `0/30` | `0.0%/40.0%` | `147.27` |
| `LengthPrune2_5x` | `3523/9796/7` | `6/48` | `0.0/31` | `100.00%` / `0.0000` | `42.9%/179.2%` | `3.49%/9.02%` | `0/30` | `0.0%/40.0%` | `145.90` |
| `LengthPrune3x` | `3220/8120/10` | `7/58` | `0.0/53` | `100.00%` / `0.0000` | `47.2%/266.7%` | `3.49%/9.02%` | `0/30` | `0.0%/40.0%` | `139.83` |
| `LengthPrune3_5x` | `2954/7323/10` | `8/62` | `0.0/36` | `99.89%` / `0.0115` | `69.3%/200.0%` | `3.49%/9.02%` | `0/30` | `0.0%/40.0%` | `156.48` |
| `LengthPrune4x` | `2730/6708/13` | `13/87` | `0.0/52` | `99.63%` / `0.0144` | `50.0%/233.3%` | `3.49%/9.02%` | `0/30` | `0.0%/40.0%` | `171.22` |
| `LengthPrune4_5x` | `2548/6142/18` | `14/86` | `0.0/72` | `99.17%` / `0.0158` | `50.1%/233.3%` | `3.49%/9.02%` | `2/30` | `0.0%/40.0%` | `161.34` |
| `LengthPrune5x` | `2407/5674/20` | `16/104` | `0.0/86` | `98.46%` / `0.0187` | `57.7%/350.0%` | `3.49%/9.02%` | `3/30` | `0.0%/40.0%` | `153.37` |
| `LengthPrune6x` | `2166/4957/20` | `18/103` | `0.0/71` | `96.30%` / `0.0236` | `100.0%/275.0%` | `3.95%/9.02%` | `11/30` | `0.0%/40.0%` | `175.56` |
| `LengthPrune8x` | `1868/4231/27` | `20/106` | `0.0/52` | `91.01%` / `0.0348` | `55.7%/188.2%` | `4.49%/9.02%` | `22/30` | `0.0%/40.0%` | `172.86` |
| `LambdaMA1x` | `2172/6604/10` | `10/61` | `0.5/147` | `96.56%` / `0.0272` | `50.0%/233.3%` | `4.10%/9.96%` | `14/30` | `96.7%/96.7%` | `8.94` |
| `LambdaMA2x` | `1002/2866/7` | `6/45` | `0.0/50` | `64.81%` / `0.1453` | `50.0%/200.0%` | `3.41%/16.40%` | `20/30` | `93.3%/96.7%` | `5.79` |
| `ThetaSMA30` | `5685/24690/1` | `1/21` | `0.0/10` | `100.00%` / `0.0000` | `0.0%/100.0%` | `3.38%/9.02%` | `0/30` | `0.0%/40.0%` | `28.26` |
| `ThetaSMA60` | `4743/18703/20` | `28/71` | `9.5/299` | `100.00%` / `0.0000` | `25.3%/62.5%` | `3.29%/8.79%` | `0/30` | `100.0%/100.0%` | `23.25` |
| `CarriedFlowTet` | `4432/17030/1` | `2/87` | `0.0/33` | `100.00%` / `0.0000` | `0.0%/50.0%` | `3.93%/18.90%` | `3/30` | `0.0%/40.0%` | `117.58` |
| `CarriedFlowExcl0_25x` | `5556/20116/1` | `2/115` | `0.0/86` | `100.00%` / `0.0000` | `5.0%/100.0%` | `3.93%/16.07%` | `3/30` | `0.0%/40.0%` | `101.96` |
| `CarriedFlowExcl` | `4354/16710/2` | `2/88` | `0.0/39` | `100.00%` / `0.0000` | `0.0%/48.1%` | `3.84%/21.94%` | `3/30` | `0.0%/40.0%` | `106.06` |
| `CarriedFlowExcl1x` | `3593/11112/5` | `6/70` | `0.0/67` | `99.43%` / `0.0189` | `11.1%/88.2%` | `4.56%/38.89%` | `11/30` | `0.0%/40.0%` | `125.14` |
| `CarriedFlowExcl1_5x` | `2194/7138/4` | `6/81` | `0.0/77` | `94.68%` / `0.0355` | `0.0%/60.0%` | `4.74%/37.28%` | `15/30` | `0.0%/40.0%` | `138.47` |
| `CarriedFlowExcl2x` | `1686/5253/5` | `6/83` | `0.0/60` | `84.84%` / `0.0488` | `7.8%/66.7%` | `5.38%/37.28%` | `18/30` | `0.0%/40.0%` | `149.37` |
| `CarriedFlowExclLegacyLune` | `4354/16710/2` | `2/88` | `0.0/39` | `100.00%` / `0.0000` | `0.0%/48.1%` | `3.84%/21.94%` | `3/30` | `0.0%/40.0%` | `100.04` |
| `CarriedFlowGuarded` | `5166/20670/1` | `1/23` | `0.0/7` | `100.00%` / `0.0000` | `0.0%/86.7%` | `3.38%/9.02%` | `0/30` | `0.0%/40.0%` | `108.73` |
| `CarriedFlowGuarded1x` | `4632/16842/1` | `1/23` | `0.0/6` | `100.00%` / `0.0000` | `0.0%/86.7%` | `3.42%/9.02%` | `0/30` | `0.0%/40.0%` | `132.26` |

## Fine `0.5x` `LengthPrune` Oracle & 10,000-Resample Bootstrap Analysis

### All Usable Models (30) — `CarriedFlowGuarded` (`n = 30`)
- **Interpolation support:** `CovFrac` bracketed `30/30` (clamped `0/30`); `MaxGapDiag` bracketed `30/30` (clamped `0/30`).
- **`gm((b + 1) / (b_LP_oracle + 1))` at matched `CovFrac`:** **`1.270`** (95% CI **`[1.049, 1.600]`**; W/T/L = `3/19/8`, sign-test `p = 2.266E-001`).
- **`gm((b + 1) / (b_LP_oracle + 1))` at matched `MaxGapDiag`:** **`1.270`** (95% CI `[1.049, 1.600]`).
- **Pooled `SpurB` reduction at matched `CovFrac`:** **`30.0%`** (95% CI **`[-120.0%, 66.7%]`**; sums `7` vs `10.0`); at matched `MaxGapDiag`: `30.0%` (sums `7` vs `10.0`).
- **Context vs fixed `LengthPrune3x`:** `gm((b + 1)/(b_LP3x + 1))` = `0.354`.

### Multi-Branch Subset (RawB >= 2, 10) — `CarriedFlowGuarded` (`n = 10`)
- **Interpolation support:** `CovFrac` bracketed `10/10` (clamped `0/10`); `MaxGapDiag` bracketed `10/10` (clamped `0/10`).
- **`gm((b + 1) / (b_LP_oracle + 1))` at matched `CovFrac`:** **`1.272`** (95% CI **`[0.917, 1.861]`**; W/T/L = `3/3/4`, sign-test `p = 1.000E+000`).
- **`gm((b + 1) / (b_LP_oracle + 1))` at matched `MaxGapDiag`:** **`1.272`** (95% CI `[0.917, 1.861]`).
- **Pooled `SpurB` reduction at matched `CovFrac`:** **`50.0%`** (95% CI **`[0.0%, 85.7%]`**; sums `5` vs `10.0`); at matched `MaxGapDiag`: `50.0%` (sums `5` vs `10.0`).
- **Context vs fixed `LengthPrune3x`:** `gm((b + 1)/(b_LP3x + 1))` = `0.420`.

### Unguarded A/B — All Usable Models (30) — `CarriedFlowExcl` (`n = 30`)
- **Interpolation support:** `CovFrac` bracketed `27/30` (clamped `3/30`); `MaxGapDiag` bracketed `24/30` (clamped `6/30`).
- **`gm((b + 1) / (b_LP_oracle + 1))` at matched `CovFrac`:** **`0.749`** (95% CI **`[0.538, 1.014]`**; W/T/L = `9/16/5`, sign-test `p = 4.240E-001`).
- **`gm((b + 1) / (b_LP_oracle + 1))` at matched `MaxGapDiag`:** **`0.730`** (95% CI `[0.525, 0.992]`).
- **Pooled `SpurB` reduction at matched `CovFrac`:** **`1.1%`** (95% CI **`[-385.3%, 80.6%]`**; sums `39` vs `39.4`); at matched `MaxGapDiag`: `13.1%` (sums `39` vs `44.9`).
- **Context vs fixed `LengthPrune3x`:** `gm((b + 1)/(b_LP3x + 1))` = `0.442`.

### Unguarded A/B — Multi-Branch Subset (10) — `CarriedFlowExcl` (`n = 10`)
- **Interpolation support:** `CovFrac` bracketed `9/10` (clamped `1/10`); `MaxGapDiag` bracketed `6/10` (clamped `4/10`).
- **`gm((b + 1) / (b_LP_oracle + 1))` at matched `CovFrac`:** **`0.537`** (95% CI **`[0.256, 1.037]`**; W/T/L = `5/3/2`, sign-test `p = 4.531E-001`).
- **`gm((b + 1) / (b_LP_oracle + 1))` at matched `MaxGapDiag`:** **`0.510`** (95% CI `[0.270, 0.982]`).
- **Pooled `SpurB` reduction at matched `CovFrac`:** **`50.9%`** (95% CI **`[-215.5%, 84.7%]`**; sums `14` vs `28.5`); at matched `MaxGapDiag`: `61.4%` (sums `14` vs `36.3`).
- **Context vs fixed `LengthPrune3x`:** `gm((b + 1)/(b_LP3x + 1))` = `0.510`.

