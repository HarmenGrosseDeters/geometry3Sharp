# `runs/convex-decomposition` — Thingi10K vs CoACD 1.0.14 (issue #3084)

- **Date:** 2026-12-20 (Berlin CET)
- **Library commit:** `f89a4fe` (`feat/convex-decomposition`, draft PR #3091, depends on #3081)
- **Baseline:** CoACD `1.0.14` (MIT, PyPI wheel, `preprocess_mode="off"`, `merge=True`, `max_convex_hull=-1`, `seed=3084`)
- **Machine:** Linux x86_64, 4 cores, 15 GiB RAM, .NET SDK `10.0.115`
- **Protocol:** 130 clean closed manifold Thingi10K solids (`50 A_<=2k`, `50 B_2k-10k`, `20 C_10k-30k`, `10 ConvexControls`), SplitMix64 seed `3084`, `threads=1`, `concavity=0.05`, `timeout=60 s`, interleaved execution order per model, pure decomposition timing (`COACD_MS=` vs `d.Compute()`). No mesh files stored.

## Files

- `manifest.csv` — 130 pinned Thingi10K model IDs, filenames, triangle counts, convexity flags, and SHA-256 digests.
- `thingi_results.csv` — full per-model outputs for `gs.MeshConvexDecomposition` and CoACD `1.0.14` (statuses, hull counts, cleanliness/convexity/watertight/self-intersection counts, overlap counts, volume conservation, certified concavity, shared black-box exterior Hausdorff and aggregate `R_v`, wall times, and `g3` phase breakdown).

## Exact Commands

```bash
python3 benchmarks/ConvexDecompositionBenchmark/fetch_thingi10k.py \
  --data-dir <cache_dir> --seed 3084 --tiny 60 --small 160 --med 85 --large 35 --jobs 8

dotnet run --project benchmarks/ConvexDecompositionBenchmark -c Release -- \
  --build-manifest <cache_dir>/meshes --out <cache_dir>/manifest.csv --seed 3084

dotnet run --project benchmarks/ConvexDecompositionBenchmark -c Release -- \
  --thingi <cache_dir> --manifest <cache_dir>/manifest.csv \
  --coacd-py <coacd_venv>/bin/python \
  --coacd-script benchmarks/ConvexDecompositionBenchmark/run_coacd.py \
  --out <cache_dir>/thingi_results.csv --resume --threads 1 --concavity 0.05 --seed 3084 --timeout-sec 60 --max-models 4
```

## Summary

| Stratum | `n` | `g3` Status (`S/B/CF/C`) | `g3` CleanP (`S`) | `g3` ConvH (`S`) | `g3` `ov=0` (`S`) | `g3` Med ms (all) | CoACD Status (`S/TO`) | CoACD All-Conv | CoACD `ov>0` | CoACD Med ms (all) | Matched `n` | Med Hull Ratio (`g3/CoACD`) | Med Time Ratio (`g3/CoACD`) |
|---|---:|---|---|---|---|---:|---|---|---|---:|---:|---:|---:|
| `A_<=2k` | 50 | `44/3/1/2` | `44/44` | `44/44` | `41/44` | 3,143.8 | `49/1` | `40/49` | `24/49` | 7,311.3 | 44 | 0.962 | 0.504 |
| `B_2k-10k` | 50 | `26/2/0/22` | `26/26` | `26/26` | `24/26` | 50,343.1 | `35/15` | `6/35` | `26/35` | 36,158.8 | 23 | 0.714 | 0.771 |
| **`A+B`** | **100** | **`70/5/1/24`** | **`70/70`** | **`70/70`** | **`65/70`** | **15,127.5** | **`84/16`** | **`46/84`** | **`50/84`** | **21,547.0** | **67** | **0.900** | **0.621** |
| `C_10k-30k` | 20 | `3/0/0/17` | `3/3` | `3/3` | `3/3` | 60,048.2 | `9/11` | `0/9` | `5/9` | 60,000.0 | 3 | 0.294 | 0.247 |
| `ConvexControls` | 10 | `10/0/0/0` | `10/10` | `10/10` | `10/10` | 3.8 | `10/0` | `10/10` | `0/10` | 70.2 | 10 | 1.000 | 0.167 |

Caveat: CoACD normalizes `-t 0.05` in a smaller frame than convex-hull diameter (`shared_ext_hb_rel` median `0.0174` vs `0.0354` for `g3` on `A+B`), so hull-count ratios are **not** yet at matched effective concavity.
