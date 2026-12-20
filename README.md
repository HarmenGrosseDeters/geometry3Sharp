# `runs/convex-decomposition` — Thingi10K vs CoACD 1.0.14 (issue #3084)

- **Date:** 2026-12-20 (Berlin CET)
- **Baseline library commit:** `f89a4fe` (`thingi_results.csv`, CoACD default `real_metric=False`)
- **Follow-up library commit:** `dc6b2b6` (`thingi_results_v2_realmetric.csv`, CoACD matched world-unit `real_metric=True`, `threshold = 0.05 * ReferenceScale`)
- **Baseline:** CoACD `1.0.14` (MIT, PyPI wheel, `preprocess_mode="off"`, `merge=True`, `max_convex_hull=-1`, `seed=3084`)
- **Machine:** Linux x86_64, 4 cores, 15 GiB RAM, .NET SDK `10.0.115`
- **Protocol:** 130 clean closed manifold Thingi10K solids (`50 A_<=2k`, `50 B_2k-10k`, `20 C_10k-30k`, `10 ConvexControls`), SplitMix64 seed `3084`, `threads=1`, `concavity=0.05`, `timeout=60 s`, interleaved execution order per model, pure decomposition timing (`COACD_MS=` vs `d.Compute()`). No mesh files stored.

## Files

- `manifest.csv` — 130 pinned Thingi10K model IDs, filenames, triangle counts, convexity flags, and SHA-256 digests.
- `thingi_results.csv` — baseline run (`f89a4fe` vs CoACD `1.0.14`, default `real_metric=False`).
- `thingi_results_v2_realmetric.csv` — follow-up run (`dc6b2b6` vs CoACD `1.0.14`, matched concavity `real_metric=True`, `threshold = 0.05 * ReferenceScale`).

## Exact Commands

```bash
# Baseline (f89a4fe, CoACD real_metric=False)
dotnet run --project benchmarks/ConvexDecompositionBenchmark -c Release -- \
  --thingi <cache_dir> --manifest <cache_dir>/manifest.csv \
  --coacd-py <coacd_venv>/bin/python \
  --coacd-script benchmarks/ConvexDecompositionBenchmark/run_coacd.py \
  --out <cache_dir>/thingi_results.csv --resume --threads 1 --concavity 0.05 --seed 3084 --timeout-sec 60 --max-models 4

# Follow-up (dc6b2b6, CoACD real_metric=True at threshold = 0.05 * ReferenceScale)
benchmarks/ConvexDecompositionBenchmark/bin/Release/net10.0/ConvexDecompositionBenchmark \
  --thingi <cache_dir> --manifest <cache_dir>/manifest.csv \
  --coacd-py <coacd_venv>/bin/python \
  --coacd-script benchmarks/ConvexDecompositionBenchmark/run_coacd.py \
  --coacd-real-metric \
  --out <cache_dir>/thingi_results_v2_realmetric.csv --resume --threads 1 --concavity 0.05 --seed 3084 --timeout-sec 60 --max-models 4
```

## Follow-up (`dc6b2b6`) vs Baseline (`f89a4fe`)

| Stratum | `n` | `g3` Status Before → After (`S/B/CF/C`) | `g3` `ov=0` (`S`) Before → After | `g3` Med ms (all) Before → After | `>20 s` Before → After | Matched `n` | Med Time Ratio (`After/Before`) | Med Hull Ratio (`After/Before`) |
|---|---:|---|---|---|---|---:|---:|---:|
| `A_<=2k` | 50 | `44/3/1/2` → `45/5/0/0` | `41/44` → `45/45` | 3,143.8 → 2,720.8 | 7 → 7 | 43 | 0.739 | 1.000 |
| `B_2k-10k` | 50 | `26/2/0/22` → `35/4/1/10` | `24/26` → `35/35` | 50,343.1 → 24,836.2 | 36 → 28 | 23 | 0.580 | 1.000 |
| **`A+B`** | **100** | **`70/5/1/24` → `80/9/1/10`** | **`65/70` → `80/80`** | **15,127.5 → 9,943.4** | **43 → 35** | **66** | **0.720** | **1.000** |
| `C_10k-30k` | 20 | `3/0/0/17` → `7/2/0/11` | `3/3` → `7/7` | 60,048.2 → 60,005.9 | 18 → 18 | 3 | 1.100 | 1.000 |
| `ConvexControls` | 10 | `10/0/0/0` → `10/0/0/0` | `10/10` → `10/10` | 3.8 → 7.2 | 0 → 0 | 10 | 0.937 | 1.000 |

Every `g3` `Success` across all 130 models (`97/97`): `AllPartsClean = True`, `AllHullsConvexAndClean = True`, `overlap_pairs = 0`, `cert <= 0.05`, `maxRelVolErr = 6.926e-8` (`A+B`). Notable transitions: `389251` (`CutFailed` `h=32`, 11.8 s → `Success` `h=22`, 8.0 s, `ov=0`), `40118` (`BudgetExceeded` → `Success`), `Cancelled → Success`: `16`, `Success → Cancelled`: `1`. One model (`53835`) changed from `Success` (`h=9`, `ov=0`) to `CutFailed` (`h=43`, `ov=14`) because the final overlap check rejected an unresolved interior overlap.

## Matched-Concavity Comparison (`dc6b2b6` vs CoACD `1.0.14`, `real_metric=True`)

| Stratum | `n` | `g3` Status (`S/B/CF/C`) | `g3` CleanP / ConvH / `ov=0` (`S`) | `g3` Med ms (all) | CoACD Status (`S/TO`) | CoACD All-WT / All-Conv / `ov>0` (`S`) | CoACD Med ms (all) | Matched `n` | Med `ext_hb_rel` (`g3` / CoACD) | Med Hull Ratio (`g3/CoACD`) | Med Time Ratio (`g3/CoACD`) |
|---|---:|---|---|---:|---|---|---:|---:|---|---:|---:|
| `A_<=2k` | 50 | `45/5/0/0` | `45/45`, `45/45`, `45/45` | 2,720.8 | `50/0` | `50/50`, `40/50`, `24/50` | 4,065.6 | 45 | 0.0370 / 0.0324 | 1.077 | 0.440 |
| `B_2k-10k` | 50 | `35/4/1/10` | `35/35`, `35/35`, `35/35` | 24,836.2 | `46/4` | `46/46`, `11/46`, `28/46` | 22,609.5 | 34 | 0.0412 / 0.0348 | 1.240 | 0.852 |
| **`A+B`** | **100** | **`80/9/1/10`** | **`80/80`, `80/80`, `80/80`** | **9,943.4** | **`96/4`** | **`96/96`, `51/96`, `52/96`** | **12,166.6** | **79** | **0.0378 / 0.0334** | **1.167** | **0.745** |
| `C_10k-30k` | 20 | `7/2/0/11` | `7/7`, `7/7`, `7/7` | 60,005.9 | `14/6` | `14/14`, `2/14`, `8/14` | 35,570.0 | 5 | 0.0292 / 0.0313 | 1.696 | 0.708 |
| `ConvexControls` | 10 | `10/0/0/0` | `10/10`, `10/10`, `10/10` | 7.2 | `10/0` | `10/10`, `10/10`, `0/10` | 70.3 | 10 | 0.0000 / 0.0000 | 1.000 | 0.148 |

At matched world-unit concavity (`shared_ext_hb_rel` median `0.0378` vs `0.0334` on `A+B`), `g3` is faster (`0.745×` matched median time ratio, `5,088.6` vs `9,575.3 ms`) and strictly guarantees watertight clean parts, convex clean hulls, `cert <= 0.05`, and zero interior hull overlaps (`80/80` vs CoACD `51/96` all-convex and `52/96` overlapping), at the cost of `1.167×` median hulls (`1,192` vs `807` total across `n=79` matched `A+B` pairs).
