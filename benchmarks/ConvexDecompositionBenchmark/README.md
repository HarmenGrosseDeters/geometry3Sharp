# ConvexDecompositionBenchmark

Benchmarks and pre-registration harness for `gs.MeshConvexDecomposition` (issue `#3084`).

All procedural fixtures are generated at runtime; no mesh files are stored in the repository.

## Commands

```bash
# Milestone-0 cut-cost probes (15-cut / 16-piece tree)
dotnet run --project benchmarks/ConvexDecompositionBenchmark -c Release -- --probe-partition
dotnet run --project benchmarks/ConvexDecompositionBenchmark -c Release -- --probe-cut

# Interleaved procedural A/B suite (Mcts/Greedy, Auto/WorldAxes, CertOn/CertOff)
dotnet run --project benchmarks/ConvexDecompositionBenchmark -c Release -- --ab

# Pre-registered Thingi10K + CoACD black-box comparison (local datasets only)
dotnet run --project benchmarks/ConvexDecompositionBenchmark -c Release -- \
  --thingi <thingi_dir> --manifest <manifest.csv> \
  --coacd-py <coacd_venv>/bin/python \
  --coacd-script benchmarks/ConvexDecompositionBenchmark/run_coacd.py \
  --coacd-real-metric \
  --out results.csv --seed 3084 --threads 1 --concavity 0.05 --timeout-sec 60 --resume --max-models 4
```

## Milestone-0 Cut-Cost Probe Results (`net10.0` Release, Linux)

Gate: `Torus_12k` 15-cut tree `<= 3,000 ms` with 100% clean watertight pieces.

### Option 1C: `ExactMeshPartition([piece, halfBox])` — FAIL

Command: `dotnet run --project benchmarks/ConvexDecompositionBenchmark -c Release -- --probe-partition`

| Fixture | Tris | Cuts | Pieces | TotalCutMs | MedianCutMs | MaxCutMs | Clean | Fail | RelVolErr | HullMs | TotalHullVerts |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| `LBracket` | 28 | 15 | 16 | 363.1 | 9.8 | 216.4 | 16/16 | 0 | 4.81E-013 | 18.5 | 209 |
| `HollowOpenBox` | 32 | 15 | 16 | 354.5 | 8.3 | 162.0 | 16/16 | 0 | 3.97E-012 | 18.9 | 228 |
| `SlottedToaster` | 44 | 15 | 16 | 675.9 | 15.2 | 252.5 | 16/16 | 0 | 3.81E-012 | 31.0 | 260 |
| `Torus_2k` | 1920 | 15 | 16 | 3205.7 | 56.1 | 2391.2 | 16/16 | 0 | 1.95E-011 | 192.1 | 1429 |
| `Torus_12k` | 12000 | 15 | 16 | 7316.8 | 87.8 | 5787.2 | 16/16 | 0 | 1.10E-011 | 238.4 | 5103 |
| `NestedHollowSphere` | 12696 | 15 | 16 | 1295.5 | 61.6 | 251.5 | 16/16 | 0 | 4.81E-014 | 141.8 | 5020 |

### Option 1B: `MeshConvexDecomposition.ExactPlaneCut` — PASS

Command: `dotnet run --project benchmarks/ConvexDecompositionBenchmark -c Release -- --probe-cut`

| Fixture | Tris | Cuts | Pieces | TotalCutMs | MedianCutMs | MaxCutMs | Clean | Fail | RelVolErr | HullMs | TotalHullVerts |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| `LBracket` | 28 | 15 | 16 | 59.0 | 3.1 | 12.0 | 16/16 | 0 | 1.27E-016 | 14.1 | 193 |
| `HollowOpenBox` | 32 | 15 | 16 | 56.3 | 2.9 | 8.1 | 16/16 | 0 | 8.71E-016 | 13.0 | 206 |
| `SlottedToaster` | 44 | 15 | 16 | 107.9 | 5.5 | 21.3 | 16/16 | 0 | 2.28E-016 | 20.4 | 229 |
| `Torus_2k` | 1920 | 15 | 16 | 629.7 | 25.4 | 261.9 | 16/16 | 0 | 1.49E-015 | 171.3 | 1361 |
| `Torus_12k` | 12000 | 15 | 16 | 1246.4 | 32.7 | 643.1 | 16/16 | 0 | 8.47E-015 | 400.4 | 4957 |
| `NestedHollowSphere` | 12696 | 15 | 16 | 953.4 | 55.7 | 150.7 | 16/16 | 0 | 4.82E-014 | 393.1 | 5019 |

## Interleaved Procedural A/B Results (`net10.0` Release, Linux)

Command: `dotnet run --project benchmarks/ConvexDecompositionBenchmark -c Release -- --ab` (`MaxThreads = 1`, alternating run order per fixture).

### A: `Mcts` vs `Greedy` (`Auto`, certified)

| Fixture | Tris | Tau | Config | Status | Hulls | MaxRelConc | HullVol/InVol | CleanParts | CleanHulls | WallMs |
|---|---:|---:|---|---|---:|---:|---:|---|---|---:|
| `LBracket` | 28 | 0.05 | Mcts | Success | 2 | 0.0000 | 1.000 | yes | yes | 539.2 |
| `LBracket` | 28 | 0.05 | Greedy | Success | 2 | 0.0000 | 1.000 | yes | yes | 104.5 |
| `HollowOpenBox` | 32 | 0.05 | Mcts | Success | 4 | 0.0000 | 1.000 | yes | yes | 585.0 |
| `HollowOpenBox` | 32 | 0.05 | Greedy | Success | 4 | 0.0325 | 1.054 | yes | yes | 656.8 |
| `HollowOpenBox_Rot` | 32 | 0.05 | Mcts | Success | 4 | 0.0013 | 1.000 | yes | yes | 1399.3 |
| `HollowOpenBox_Rot` | 32 | 0.05 | Greedy | Success | 32 | 0.0280 | 1.032 | yes | yes | 44114.4 |
| `SlottedToaster` | 44 | 0.05 | Mcts | Success | 10 | 0.0149 | 1.003 | yes | yes | 2085.6 |
| `SlottedToaster` | 44 | 0.05 | Greedy | Success | 3 | 0.0446 | 1.231 | yes | yes | 401.3 |
| `Arch` | 28 | 0.05 | Mcts | Success | 3 | 0.0000 | 1.000 | yes | yes | 259.6 |
| `Arch` | 28 | 0.05 | Greedy | Success | 3 | 0.0010 | 1.000 | yes | yes | 268.9 |
| `HollowCube` | 24 | 0.05 | Mcts | Success | 10 | 0.0321 | 1.025 | yes | yes | 1613.1 |
| `HollowCube` | 24 | 0.05 | Greedy | Success | 7 | 0.0255 | 1.038 | yes | yes | 1063.6 |
| `Torus_576` | 576 | 0.06 | Mcts | Success | 11 | 0.0305 | 1.042 | yes | yes | 8164.9 |
| `Torus_576` | 576 | 0.06 | Greedy | Success | 7 | 0.0556 | 1.108 | yes | yes | 3427.1 |
| `NestedHollowSphere` | 600 | 0.16 | Mcts | BudgetExceeded | 19 | 0.2206 | 1.269 | yes | yes | 27224.8 |
| `NestedHollowSphere` | 600 | 0.16 | Greedy | Success | 22 | 0.1399 | 1.136 | yes | yes | 16141.4 |

An earlier run of Suite A also captured `Torus_2k` (`1920` tris, `tau = 0.05`) before the run was canceled on `NestedHollowSphere(12)`: `Mcts` `Success` (`26` hulls, `0.0393`, `1.049`, `23454.8 ms`) vs `Greedy` `BudgetExceeded` (`59` hulls, `0.2392`, `1.102`, `97673.8 ms`), both with clean parts and hulls.

### B: `Auto` vs `WorldAxes` (`Mcts`, certified)

| Fixture | Tris | Tau | Config | Status | Hulls | MaxRelConc | HullVol/InVol | CleanParts | CleanHulls | WallMs |
|---|---:|---:|---|---|---:|---:|---:|---|---|---:|
| `LBracket` | 28 | 0.05 | Auto | Success | 2 | 0.0000 | 1.000 | yes | yes | 227.7 |
| `LBracket` | 28 | 0.05 | WorldAxes | Success | 2 | 0.0068 | 1.001 | yes | yes | 580.3 |
| `HollowOpenBox` | 32 | 0.05 | Auto | Success | 4 | 0.0000 | 1.000 | yes | yes | 514.4 |
| `HollowOpenBox` | 32 | 0.05 | WorldAxes | Success | 4 | 0.0328 | 1.061 | yes | yes | 294.1 |
| `HollowOpenBox_Rot` | 32 | 0.05 | Auto | Success | 4 | 0.0013 | 1.000 | yes | yes | 1047.7 |
| `HollowOpenBox_Rot` | 32 | 0.05 | WorldAxes | Success | 48 | 0.0494 | 1.099 | yes | yes | 14373.0 |
| `SlottedToaster` | 44 | 0.05 | Auto | Success | 10 | 0.0149 | 1.003 | yes | yes | 2071.0 |
| `SlottedToaster` | 44 | 0.05 | WorldAxes | Success | 12 | 0.0431 | 1.171 | yes | yes | 2148.2 |
| `Arch` | 28 | 0.05 | Auto | Success | 3 | 0.0000 | 1.000 | yes | yes | 264.6 |
| `Arch` | 28 | 0.05 | WorldAxes | Success | 3 | 0.0214 | 1.019 | yes | yes | 131.7 |
| `HollowCube` | 24 | 0.05 | Auto | Success | 10 | 0.0321 | 1.025 | yes | yes | 1618.6 |
| `HollowCube` | 24 | 0.05 | WorldAxes | Success | 21 | 0.0500 | 1.034 | yes | yes | 2770.1 |
| `Torus_576` | 576 | 0.06 | Auto | Success | 11 | 0.0305 | 1.042 | yes | yes | 8017.9 |
| `Torus_576` | 576 | 0.06 | WorldAxes | Success | 24 | 0.0570 | 1.100 | yes | yes | 14225.3 |
| `NestedHollowSphere` | 600 | 0.16 | Auto | BudgetExceeded | 19 | 0.2206 | 1.269 | yes | yes | 27301.7 |
| `NestedHollowSphere` | 600 | 0.16 | WorldAxes | BudgetExceeded | 64 | 0.2224 | 1.276 | yes | yes | 162837.9 |

### C: `CertOn` vs `CertOff` (`Mcts`, `Auto`)

| Fixture | Tris | Tau | Config | Status | Hulls | MaxRelConc | HullVol/InVol | CleanParts | CleanHulls | WallMs |
|---|---:|---:|---|---|---:|---:|---:|---|---|---:|
| `LBracket` | 28 | 0.05 | CertOn | Success | 2 | 0.0000 | 1.000 | yes | yes | 223.8 |
| `LBracket` | 28 | 0.05 | CertOff | Success | 2 | 0.0000 | 1.000 | yes | yes | 241.1 |
| `HollowOpenBox` | 32 | 0.05 | CertOn | Success | 4 | 0.0000 | 1.000 | yes | yes | 494.9 |
| `HollowOpenBox` | 32 | 0.05 | CertOff | Success | 4 | 0.0000 | 1.000 | yes | yes | 519.7 |
| `HollowOpenBox_Rot` | 32 | 0.05 | CertOn | Success | 4 | 0.0013 | 1.000 | yes | yes | 1082.6 |
| `HollowOpenBox_Rot` | 32 | 0.05 | CertOff | Success | 4 | 0.0013 | 1.000 | yes | yes | 964.9 |
| `SlottedToaster` | 44 | 0.05 | CertOn | Success | 10 | 0.0149 | 1.003 | yes | yes | 2165.2 |
| `SlottedToaster` | 44 | 0.05 | CertOff | Success | 10 | 0.0141 | 1.003 | yes | yes | 2138.8 |
| `Arch` | 28 | 0.05 | CertOn | Success | 3 | 0.0000 | 1.000 | yes | yes | 271.7 |
| `Arch` | 28 | 0.05 | CertOff | Success | 3 | 0.0000 | 1.000 | yes | yes | 260.0 |
| `HollowCube` | 24 | 0.05 | CertOn | Success | 10 | 0.0321 | 1.025 | yes | yes | 1645.0 |
| `HollowCube` | 24 | 0.05 | CertOff | Success | 10 | 0.0313 | 1.025 | yes | yes | 1637.7 |
| `Torus_576` | 576 | 0.06 | CertOn | Success | 11 | 0.0305 | 1.042 | yes | yes | 8166.7 |
| `Torus_576` | 576 | 0.06 | CertOff | Success | 10 | 0.0577 | 1.060 | yes | yes | 8119.4 |
| `NestedHollowSphere` | 600 | 0.16 | CertOn | BudgetExceeded | 19 | 0.2206 | 1.269 | yes | yes | 27174.9 |
| `NestedHollowSphere` | 600 | 0.16 | CertOff | BudgetExceeded | 16 | 0.2206 | 1.277 | yes | yes | 22870.4 |

## Thingi10K + CoACD `1.0.14` (MIT) Real-Data Verdict (`f89a4fe`, issue `#3084`)

Raw data (`manifest.csv`, `thingi_results.csv`, SHA-256 pinned, no meshes) is published on the orphan branch `runs/convex-decomposition` (commit `2ed9dd4`).

### Exact Commands

```bash
# CoACD 1.0.14 (MIT) installed in a virtualenv outside the repository
python3 -m venv <coacd_venv>
<coacd_venv>/bin/pip install coacd==1.0.14 numpy

# Fetch candidate clean Thingi10K meshes outside the repository (SplitMix64 seed 3084)
python3 benchmarks/ConvexDecompositionBenchmark/fetch_thingi10k.py \
  --data-dir <cache_dir> --seed 3084 --tiny 60 --small 160 --med 85 --large 35 --jobs 8

# Build pinned 130-model manifest (50 A, 50 B, 20 C, 10 ConvexControls; NotCleanReason == "")
dotnet run --project benchmarks/ConvexDecompositionBenchmark -c Release -- \
  --build-manifest <cache_dir>/meshes --out <cache_dir>/manifest.csv --seed 3084

# Interleaved benchmark (threads=1, concavity=0.05, timeout=60s, pure decomposition time)
dotnet run --project benchmarks/ConvexDecompositionBenchmark -c Release -- \
  --thingi <cache_dir> --manifest <cache_dir>/manifest.csv \
  --coacd-py <coacd_venv>/bin/python \
  --coacd-script benchmarks/ConvexDecompositionBenchmark/run_coacd.py \
  --out <cache_dir>/thingi_results.csv --resume --threads 1 --concavity 0.05 --seed 3084 --timeout-sec 60 --max-models 4
```

Environment: Linux x86_64, 4 cores, 15 GiB RAM, .NET SDK `10.0.115`, CoACD `1.0.14` (`preprocess_mode="off"`, `merge=True`, `max_convex_hull=-1`, `seed=3084`).

### Per-Stratum Summary

`g3` Status = `Success / BudgetExceeded / CutFailed / Cancelled (60 s)`; CoACD Status = `Success / Timeout (60 s)`.

| Stratum | `n` | `g3` Status (`S/B/CF/C`) | `g3` CleanP (`S`) | `g3` ConvH (`S`) | `g3` `ov=0` (`S`) | `g3` Cert `<=0.05` | `g3` Med ms (all) | `g3` `>20s` | CoACD (`S/TO`) | CoACD All-WT | CoACD All-Conv | CoACD `ov>0` | CoACD Med ms (all) | CoACD `>20s` |
|---|---:|---|---|---|---|---|---:|---:|---|---|---|---|---:|---:|
| `A_<=2k` | 50 | `44/3/1/2` | `44/44` | `44/44` | `41/44` | `44/44` | 3,143.8 | 7 | `49/1` | `49/49` | `40/49` (`789/816`) | `24/49` | 7,311.3 | 12 |
| `B_2k-10k` | 50 | `26/2/0/22` | `26/26` | `26/26` | `24/26` | `26/26` | 50,343.1 | 36 | `35/15` | `35/35` | `6/35` (`750/829`) | `26/35` | 36,158.8 | 42 |
| **`A+B`** | **100** | **`70/5/1/24`** | **`70/70`** | **`70/70`** | **`65/70`** | **`70/70`** | **15,127.5** | **43** | **`84/16`** | **`84/84`** | **`46/84` (`1539/1645`)** | **`50/84`** | **21,547.0** | **54** |
| `C_10k-30k` | 20 | `3/0/0/17` | `3/3` | `3/3` | `3/3` | `3/3` | 60,048.2 | 18 | `9/11` | `9/9` | `0/9` (`85/151`) | `5/9` | 60,000.0 | 19 |
| `ConvexControls` | 10 | `10/0/0/0` | `10/10` | `10/10` | `10/10` | `10/10` | 3.8 | 0 | `10/0` | `10/10` | `10/10` (`10/10`) | `0/10` | 70.2 | 0 |

### Matched-Model Hull Count, Shared Black-Box Concavity & `g3` Phase Breakdown

| Stratum | Matched `n` | `g3` Hulls med (p90/max) | CoACD Hulls med (p90/max) | Med Hull Ratio (`g3/CoACD`) | Med Time Ratio (`g3/CoACD`) | `g3` `ext_hb` med (max) | CoACD `ext_hb` med (max) | `g3` agg `R_v` med (max) | CoACD agg `R_v` med (max) | `g3` Phases med ms (`search / cut / certify / merge`) |
|---|---:|---|---|---:|---:|---|---|---|---|---|
| `A_<=2k` | 44 | 7.5 (32.7/60) | 14.0 (37.6/55) | 0.962 | 0.504 | 0.0341 (0.0489) | 0.0163 (0.0237) | 0.0244 (0.0589) | 0.0179 (0.0385) | `1536 / 101 / 73 / 32` |
| `B_2k-10k` | 23 | 10.0 (29.5/44) | 19.0 (49.0/62) | 0.714 | 0.771 | 0.0376 (0.0475) | 0.0186 (0.0248) | 0.0278 (0.0582) | 0.0229 (0.0400) | `11656 / 938 / 470 / 1486` |
| **`A+B`** | **67** | **9.0 (33.2/60)** | **16.5 (42.1/62)** | **0.900** | **0.621** | **0.0354 (0.0489)** | **0.0174 (0.0248)** | **0.0270 (0.0589)** | **0.0210 (0.0400)** | **`4972 / 339 / 307 / 256`** |
| `C_10k-30k` | 3 | 5.0 (9.8/11) | 16.0 (27.0/39) | 0.294 | 0.247 | 0.0274 (0.0414) | 0.0168 (0.0188) | 0.0380 (0.0416) | 0.0255 (0.0367) | `6475 / 746 / 437 / 1193` |
| `ConvexControls` | 10 | 1.0 (1.0/1) | 1.0 (1.0/1) | 1.000 | 0.167 | 0.0000 (0.0000) | 0.0000 (0.0000) | 0.0000 (0.0000) | 0.0000 (0.0000) | `0 / 0 / 0 / 0` |

Notes on metrics:
- **CoACD normalization mismatch:** At `-t 0.05`, CoACD normalizes concavity in a smaller coordinate frame than convex-hull diameter (`shared_ext_hb_rel` median `0.0174` vs `0.0354` on `g3`), so H2 hull-count comparisons are **not** yet at matched effective concavity.
- **Aggregate `R_v` vs per-piece `R_v`:** `shared_rv_rel` aggregates excess volume across all hulls simultaneously; per-piece certified concavity was `<= 0.05` on `83/83` `g3` `Success` runs, and `shared_ext_hb_rel` was `<= 0.05` on `83/83` (`max = 0.0489`).
- **CoACD strict hull cleanliness:** CoACD returned `100%` watertight / strict-clean hulls (`1806/1806`) on these already-clean inputs, **but** frequently returned non-convex hulls (`46/84` all-convex models in `A+B`, `0/9` in `C`) and overlapping hull pairs (`50/84` in `A+B`, `5/9` in `C`). `g3` returned `100%` strictly convex hulls (`83/83`) with `strictH = 15/70` in `A+B` (the rest only hit `DegenerateTriangles` slivers `< 1e-12 * diag^2` from exact `ConvexHull3` facets).
- **`g3` `Success` models with `overlap_pairs > 0` (`5/70` in `A+B`):** `66902` (`comps=2`, `ov=1`), `77934` (`comps=2`, `ov=3`), `89517` (`comps=1`, `ov=2`), `225970` (`comps=1`, `ov=2`), `131730` (`comps=1`, `ov=1`). `PreventHullOverlap` currently guards only `MergePass`, not non-convex sibling hulls created during splitting.
- **Volume conservation:** max `rel_vol_err` across all `83` `g3` `Success` outputs was `1.871e-7` (`<= 1e-4`).
- **Single `CutFailed`:** `A_<=2k` `389251` (`404` tris, `11.8 s`) returned `CutFailed` honestly (1/32 parts failed caller-frame `NotCleanReason`).

### Pre-Registered Verdict (`#3084`)

- **H1 (watertightness & invariants):** **Partial / fail on strict 0-overlap kill rule** — `100%` watertight clean cut parts (`70/70` `A+B`, `83/83` all `Success`, `88/88` incl. `BudgetExceeded`), `100%` strictly convex clean hulls (`83/83`), `maxRelVolErr = 1.87e-7`, `100%` certified `<= 0.05` (`83/83`), `0` `shared_ext_hb_rel > 0.05`; **failed** strict `0`-overlap on `5/70` `A+B` `Success` models (`ov = 1..3`) and `1` honest `CutFailed` (`389251`).
- **H2 (hull count at matched concavity):** **Inconclusive (unmatched effective threshold)** — nominal matched `A+B` median ratio is `0.900` (`n=67`), but CoACD ran at ~`2x` tighter effective `shared_ext_hb_rel` (`0.0174` vs `0.0354`). Re-run CoACD at matched effective concavity before making any H2 claim.
- **H3 (runtime bar):** **Fail (`<= 10 s` bar) / Pass (vs CoACD)** — `A+B` all-model median is `15.1 s` (`43/100` `> 20 s`, `24/100` cancelled at `60 s`), which exceeds the `10 s` bar and barely crosses the `15 s` kill rule (`15.13 s`); however, `g3` beats CoACD's `21.5 s` all-model median (`54/100` `> 20 s`) and is `1.6x` faster on matched `A+B` (`0.621x`). The `search` phase accounts for **`~85%`** of total `g3` runtime (`4,972 ms` of `5,874 ms` summed medians in `A+B`), making Tier-1 probe / MCTS optimization the clear top lever.

## Follow-up Levers & Matched-Concavity Verdict (`dc6b2b6` vs `f89a4fe` & CoACD `1.0.14` `real_metric=True`)

Raw CSV (`thingi_results_v2_realmetric.csv`) and updated metadata are published on orphan branch `runs/convex-decomposition` (commit `f86a50c`, alongside baseline `thingi_results.csv` and `manifest.csv`; zero mesh files).

Changes in `dc6b2b6` (vs `f89a4fe`, reviewed independently in blind review):
- **Lever 1 (speedup):** 26-direction Akl-Toussaint inner-polytope vertex culling confirmed by `ExactPredicates.Orient3d`, `TriAreas` caching, `maxCutoff` early exit, spatial-coherence facet hint, adaptive MCTS sizing (`> 1,500` / `> 2,000` tris), depth-1 early exit, leaner `RolloutScore`, `MergePairCache` with convex-hull monotonicity invariant, fast `BuildMesh=false` combined hull check, and collinear-safe `ExceedsHullPlaneLowerBound`.
- **Lever 2a (clean caller-frame repair):** fixed double-scaling of `MeshRoundingRepair.MaxDisplacement` (`1e-5`) and `DegenerateArea` (`1e-12`) in both `Cut.cs` and caller-frame repair; added 2-stage repair (`UlpFactor=0` first, then `UlpFactor=256` with `<= 1e-4` volume guard) and unconditional failure propagation when `ranCallerRepair && !partClean` (even if `EmitParts == false`).
- **Lever 2b (strict `PreventHullOverlap`):** added deterministic `ResolveHullOverlaps` before `MergePass` and extended final caller-frame pairwise overlap verification to all `PreventHullOverlap == true` runs (returning `BudgetExceeded` or `CutFailed` instead of silently succeeding with overlaps).
- **Lever 3 (matched-concavity harness):** added optional `real_metric` (`0`/`1`) arg to `run_coacd.py` and `--coacd-real-metric` to `ConvexDecompositionBenchmark`, passing `0.05 * ReferenceScale` to CoACD `1.0.14` with `real_metric=True`.

### Before (`f89a4fe`) vs After (`dc6b2b6`) on Thingi10K (`n=130`)

| Stratum | `n` | `g3` Status Before → After (`S/B/CF/C`) | `g3` `ov=0` (`S`) Before → After | `g3` Med ms (all) Before → After | `>20 s` Before → After | Matched `n` | Med Time Ratio (`After/Before`) | Med Hull Ratio (`After/Before`) |
|---|---:|---|---|---|---|---:|---:|---:|
| `A_<=2k` | 50 | `44/3/1/2` → `45/5/0/0` | `41/44` → `45/45` | 3,143.8 → 2,720.8 | 7 → 7 | 43 | 0.739 | 1.000 |
| `B_2k-10k` | 50 | `26/2/0/22` → `35/4/1/10` | `24/26` → `35/35` | 50,343.1 → 24,836.2 | 36 → 28 | 23 | 0.580 | 1.000 |
| **`A+B`** | **100** | **`70/5/1/24` → `80/9/1/10`** | **`65/70` → `80/80`** | **15,127.5 → 9,943.4** | **43 → 35** | **66** | **0.720** | **1.000** |
| `C_10k-30k` | 20 | `3/0/0/17` → `7/2/0/11` | `3/3` → `7/7` | 60,048.2 → 60,005.9 | 18 → 18 | 3 | 1.100 | 1.000 |
| `ConvexControls` | 10 | `10/0/0/0` → `10/0/0/0` | `10/10` → `10/10` | 3.8 → 7.2 | 0 → 0 | 10 | 0.937 | 1.000 |

### Matched-Concavity Comparison (`dc6b2b6` vs CoACD `1.0.14`, `real_metric=True`)

| Stratum | `n` | `g3` Status (`S/B/CF/C`) | `g3` CleanP / ConvH / `ov=0` (`S`) | `g3` Med ms (all) | CoACD Status (`S/TO`) | CoACD All-WT / All-Conv / `ov>0` (`S`) | CoACD Med ms (all) | Matched `n` | Med `ext_hb_rel` (`g3` / CoACD) | Med Hull Ratio (`g3/CoACD`) | Med Time Ratio (`g3/CoACD`) |
|---|---:|---|---|---:|---|---|---:|---:|---|---:|---:|
| `A_<=2k` | 50 | `45/5/0/0` | `45/45`, `45/45`, `45/45` | 2,720.8 | `50/0` | `50/50`, `40/50`, `24/50` | 4,065.6 | 45 | 0.0370 / 0.0324 | 1.077 | 0.440 |
| `B_2k-10k` | 50 | `35/4/1/10` | `35/35`, `35/35`, `35/35` | 24,836.2 | `46/4` | `46/46`, `11/46`, `28/46` | 22,609.5 | 34 | 0.0412 / 0.0348 | 1.240 | 0.852 |
| **`A+B`** | **100** | **`80/9/1/10`** | **`80/80`, `80/80`, `80/80`** | **9,943.4** | **`96/4`** | **`96/96`, `51/96`, `52/96`** | **12,166.6** | **79** | **0.0378 / 0.0334** | **1.167** | **0.745** |
| `C_10k-30k` | 20 | `7/2/0/11` | `7/7`, `7/7`, `7/7` | 60,005.9 | `14/6` | `14/14`, `2/14`, `8/14` | 35,570.0 | 5 | 0.0292 / 0.0313 | 1.696 | 0.708 |
| `ConvexControls` | 10 | `10/0/0/0` | `10/10`, `10/10`, `10/10` | 7.2 | `10/0` | `10/10`, `10/10`, `0/10` | 70.3 | 10 | 0.0000 / 0.0000 | 1.000 | 0.148 |

### Updated Pre-Registered Verdict (`#3084`)

- **H1 (watertightness & invariants):** **PASS** — `97/97` `g3` `Success` outputs across all 130 models have clean watertight parts (`97/97`), strictly convex clean hulls (`97/97`), certified concavity `<= 0.05` (`97/97`), **zero pairwise interior hull overlaps (`97/97`, `0%` violating)**, and `maxRelVolErr = 6.926e-8` (`A+B`). `389251` improved `CutFailed (h=32, 11.8 s)` → `Success (h=22, 8.0 s, ov=0)`. One model (`53835`) changed `Success (h=9, ov=0)` → `CutFailed (h=43, ov=14)` with `Pieces` still populated because the final overlap check refused to return `Success` with unresolved interior overlap (follow-up: consider `MergePass` before `ResolveHullOverlaps` in [#3129](https://github.com/HarmenGrosseDeters/geometry3Sharp/issues/3129)).
- **H2 (hull count at matched concavity):** **Moderate / trade-off** — with CoACD `real_metric=True` at `0.05 * ReferenceScale` (`shared_ext_hb_rel` median `0.0378` vs `0.0334` on `A+B`), `g3` produces `1.167x` median hulls (`1,192` vs `807` total across `n=79` matched `A+B` pairs; `A`: `1.077x`, `B`: `1.240x`) while enforcing `0` interior overlaps, `100%` convex hulls, and `cert <= 0.05` (CoACD had `52/96` overlapping models, `51/96` all-convex models with `108/1154` non-convex hulls, and `96/96` models with vertices outside hulls, median `358`).
- **H3 (runtime bar):** **PASS (`<= 10 s` bar & vs CoACD)** — `A+B` all-model median dropped from `15.1 s` to **`9.94 s`** (`>20 s`: `43` → `35` — `search` `62.9%` / `31/35`, `merge` `20.4%` / `3/35`, `cut` `7.9%`; profiling & diagnosis issue: [#3130](https://github.com/HarmenGrosseDeters/geometry3Sharp/issues/3130); `Cancelled`: `24` → `10`, `16` `Cancelled → Success` vs `1` `Success → Cancelled`), beating CoACD's `12.2 s` all-model median and running **`0.745x`** faster on matched `A+B` (`5,088.6` vs `9,575.3 ms`). `g3` `A+B` `Success` phase medians: `search=3,624 ms`, `cut=518 ms`, `certify=330 ms`, `merge=550 ms`.


