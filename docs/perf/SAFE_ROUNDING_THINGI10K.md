# SafeRounding on the self-intersecting Thingi10K models

`MeshRobustRepair` with `SafeRounding` off and on, on the self-intersecting Thingi10K models with at most 1M triangles (4476 of
the metadata's 4524). This is the comparison with Valque and Lazard 2025 ([SAFE_ROUNDING.md §7](../design/SAFE_ROUNDING.md),
[sources](../sources/exact-arithmetic-and-booleans.md)).

## How it was measured

- Tool: `BooleanComparison rounding-thingi <mesh> off|on`, one model per process. The model list is
  `benchmarks/BooleanComparison/thingi-pairs/selfint_models.csv`. The driver is `data/certify_thingi.py`.
- Runs: three hosted shards of `.github/workflows/certify-thingi.yml` (`rounding_count` 1500@0, 1500@1500, 1476@3000).
  The run ids are 48056982019, 48056994918 and 48057008562, all on 2026-12-08, at head f96a488b of #2414.
- Results: the rows are in the job logs (`row| <json>`). `certify_thingi.py summary <logs>` builds the tables below.
- Verdict: `MeshRobustRepair.NotCleanReason` of the result, with the self-intersection check. "Failed" means `Apply()`
  returned false.
- Drift: the largest movement of a rounding pass in the last round, in the input's units, divided by the input's diagonal.

## Results

| SafeRounding | models | clean | not clean | failed | load error |
|---|---:|---:|---:|---:|---:|
| off | 4476 | 4411 | 0 | 63 | 2 |
| on | 4476 | 4439 | 0 | 35 | 2 |

- **No result has defects.** No accepted result is "not clean" in either mode. Every failure is a refusal with a reason.
- **SafeRounding never turns a clean model into a failure.** It turns 28 failures into clean results. In 17 of them, the
  degenerate triangles came only from the scale disparity on the exact path. In 10, solidify lost a part. In one (87674),
  the solidify grid did not resolve a part.
- **The remaining failures are not about rounding.** The 35 failures with SafeRounding on are:
  - 21 "nesting ambiguous" (inner shells taken as cavities);
  - 13 "scale disparity" (a part of the input would be lost);
  - 1 coordinate outside the supported range (102626).

  In 34 of the 35, the result itself is clean; the repair refuses it by its contract.
- **Load errors.** The two models that fail to load (285440, 293590) fail in both modes.
- **More models stay on the exact path.** The rounding keeps 2520 models on the exact resolve with SafeRounding on, against
  2291 off. Solidify drops from 431 to 205.
- **Fewer rounds.** With SafeRounding on, 2464 of the 2520 exact results need one round and the rest need two. Off, 289
  need 2 to 8 rounds.
- **Drift.** The drift is at most 1.0e-5 of the diagonal (p99 9.8e-6), which is about 84·2^-23. The maximum is the rounding's
  bound, `RoundingMaxDisplacement` = 1e-5. The rounding removed 9206 triangles in 130 models.

| time (ms) | median | p95 | max | above 10 s | above 20 s |
|---|---:|---:|---:|---:|---:|
| off | 1457 | 12742 | 214381 | 324 | 107 |
| on | 1456 | 11220 | 218670 | 278 | 79 |

The exact resolve with SafeRounding on, less the same phase off, over 2715 models: median 79 ms, p95 697 ms, max 13.1 s
(789801). This bounds the cost of the rounding, net of the rounds it saves.

## Next to Valque and Lazard 2025

Valque and Lazard solve a narrower problem. They keep the whole arrangement and move each vertex to floats. On these 4524
models, naive rounding of their arrangement fails on 527 (12 %). Their method resolves 4523 with the default grid; the last
one (996816) needs a coarser grid. Their drift is k·2^-23 of the box.

`MeshRobustRepair` computes a closed, manifold solid and refuses a result whose contract fails. With SafeRounding on, it gives
a clean solid for 4439 of the 4474 loaded models (99.2 %). It refuses 34 models by contract and one by range. None of the
failures is a rounding failure. The drift bound is about 84 times their default.

## The time rule

Of the 79 models above 20 s with SafeRounding on, 75 are also above 20 s with it off. The time is in solidify, in the exact
path's arrangement and in the alpha wrap, not in the rounding. SafeRounding lowers the count from 107 to 79, because fewer
models fall back to solidify.

Some inputs are small but slow in solidify or the wrap:

| model | triangles | slow stage | time |
|---|---:|---|---:|
| 98925 | 702 | solidify | 19 s |
| 101952 | 1094 | wrap | 22 s |
| 47567 | 1888 | solidify | 31 s |

The slowest is 113906 (48k triangles): 205 s in solidify.

In some rows, up to 94 s are in no phase of the row (105693 off, 59323). These stage 2 rows left out the dotted top-level
phases `solidify.check`, `solidify.finish` and `wrap.*`; the tool now writes them. The diagnosis and the cases are in
issue #2427.
