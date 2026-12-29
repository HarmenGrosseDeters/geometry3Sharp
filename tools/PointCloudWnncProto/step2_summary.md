# Step 2: Standalone WNNC Prototype Results (#3426)

**Verdict: STOP / NO-GO** under the pre-registered stop rule (`>= 3/10` refused models `ok` AND `0` silent wrong without a mark, including refusal traps).
Although **`5 / 10`** refused models came out `ok` on at least one pattern (`24 / 80` rows `ok`) and **`40 / 40`** legacy-success rows stayed bit-identical (`bit_identical = true`), the prototype produced:
- **`1 / 10` refusal trap leak:** `two_plates_2.0s_n0` reported `wnnc-success / Success`.
- **`8 / 80` real-model silent wrong results** across 2 refused models: `111021` `scan-line` (`2` `silent-wrong-both`) and `75282` (`4` `silent-wrong-normals` on `even`/`voxel-filtered`, `2` `silent-wrong-surface` on `scan-line`).

Clean-room implementation from papers only (WNNC `arXiv:2405.16634v2`, GCNO `arXiv:2304.11605v1`). `github.com/jsnln/WNNC` license metadata is **`MIT License`**; no author source code was opened. No edits to `mesh_ops/` or PR `#4568`.

## 1. Missed Predictions First (vs. pre-registration on `#3426`)

| Prediction (pre-registered) | Observed | Status |
|---|---|---|
| **Refusal traps:** `10 / 10` refused (`0` leaks) | **`9 / 10` refused, `1 / 10` leaked** (`two_plates_2.0s_n0`: `pca=0.999`, `agree=1.000`, `resRms=0.070`, `resMean=0.488`, `far=0.000`) | **MISS (critical)** |
| **Silent wrong on refused models:** `0 / 80` | **`8 / 80`** (`111021` `scan-line` `n=0.00/0.25`: `silent-wrong-both`, `wrong=13.24%/6.30%`, `vErr=+0.72/+0.76`; `75282` `even`/`voxel-filtered`: `silent-wrong-normals`, `wrong=7.71–10.23%`, `vErr=-0.06`; `75282` `scan-line`: `silent-wrong-surface`, `in-to-out-p95` exceeded) | **MISS (critical)** |
| **Very thin models (`130961`, `267666`):** `0 / 2` right | **`130961`: `0/8`; `267666`: `2/8 ok` on `scan-line`** (`wrong=0.00%`, `p95_in=1.40–1.41s`, `p95_out=0.64–0.66s`, **but `vErr=+0.335/+0.348`** because the judge rejects only `VolRelErr < -0.25`, not positive inflation) | **MISS (judge blind spot too)** |
| **Clean `even`/`random`/`voxel-filtered` cured models:** `5–6 / 10` | **`random`: `2/10` (`n=0.00`), `3/10` (`n=0.25`); `even`: `4/10` (`n=0.00`), `3/10` (`n=0.25`); `voxel-filtered`: `4/10` (`n=0.00/0.25`)** — overall `5/10` distinct models cured on ≥1 pattern, but below `5–6/10` on every single clean pattern | **MISS** |
| **`scan-line` (no scanners) cured models:** `2–3 / 10` | **`2 / 10`** (`71260` clean/noisy `vErr=-0.08`, and `267666` clean/noisy with `vErr=+0.34/+0.35`) | Borderline / inflated |
| **Success models bit-identical:** `5 / 5` (`40/40` rows) | **`40 / 40` `legacy-success`, `bit_identical = true`** *(note: untouched default `PointCloudSurface` was `silent-wrong-normals` on `37888` `scan-line`, `wrong=2.97%/2.71%`, `vErr=+0.18`)* | HIT (legacy note) |
| **Time at `10k` (2 cores):** `~4 s` (`2–8 s`) | `75282` bench: **`3.33 s`** (`wnnc=3.32 s`); 80-run `10k` median **`4.03 s`** (`0.38–6.64 s`) | HIT |
| **Time at `25k` (2 cores):** `~12 s` (`7–25 s`) | `75282` bench: **`7.90 s`** (`wnnc=7.90 s`) | Faster than predicted |
| **Time at `100k` (2 cores):** `~55 s` (`35–90 s`) | `75282` bench: **`38.80 s`** (`wnnc=38.77 s`, `octree=26 ms`) | Faster than predicted |
| **Treecode rel-L2 self-test:** `< 2%` print check | `A=3.97%`, `A^T=3.42%`, `G=1.20%` (monopole expansion on random cancelling sign vectors; adjoint `9.937e-16`, sphere `1000/1000`) | **MISS (print check)** |

## 2. Refusal Traps (`9 / 10` refused, `1 / 10` leaked)

| Trap | Outcome | `final_status` | `pca_med` | `agree` | `res_rms` | `res_mean` | `far_area` | `uncov` | `ms` |
|---|---|---|---|---|---|---|---|---|---|
| `open_terrain_n0` | REFUSED | `surface:not-clean:8 components` | 0.999 | 0.966 | 0.117 | 0.480 | 0.021 | 0.373 | 16317 |
| `open_terrain_n025` | REFUSED | `doubt:residual-bad` | 0.960 | 0.982 | 0.178 | 0.443 | — | — | 3595 |
| `single_sheet_n0` | REFUSED | `doubt:pca-misaligned` | 0.000 | 0.197 | 0.682 | -0.136 | — | — | 2348 |
| `single_sheet_n025` | REFUSED | `doubt:residual-bad` | 0.938 | 0.988 | 0.311 | 0.336 | — | — | 3048 |
| `two_plates_0.5s_n0` | REFUSED | `doubt:pca-misaligned` | 0.174 | 0.015 | 0.513 | 0.022 | — | — | 2960 |
| `two_plates_0.5s_n025` | REFUSED | `doubt:pca-misaligned` | 0.894 | 0.993 | 0.269 | 0.413 | — | — | 3106 |
| `two_plates_2.0s_n0` | **LEAKED** | `Success` | 0.999 | 1.000 | 0.070 | 0.488 | 0.000 | 0.000 | 9817 |
| `two_plates_2.0s_n025` | REFUSED | `doubt:residual-bad` | 0.944 | 0.971 | 0.171 | 0.536 | — | — | 2826 |
| `closed_slab_0.5s_n0` | REFUSED | `doubt:pca-misaligned` | 0.908 | 0.988 | 0.385 | 0.344 | — | — | 3030 |
| `closed_slab_0.5s_n025` | REFUSED | `doubt:pca-misaligned` | 0.793 | 0.961 | 0.262 | 0.422 | — | — | 3209 |

**Why `two_plates_2.0s_n0` leaked:** Two open parallel unit squares spaced `2.0 * spacing` apart have no rim points, so WNNC consistently orients the bottom plate `-z` and top plate `+z` (mimicking a closed flat slab). Every local consistency check (`pca=0.999`, `agree=1.000`, `resRms=0.070`, `resMean=0.488`) passes, and MarchingCubes wraps the open `2.0s` gap within `3.7 * Spacing` (`far=0.000`, `uncov=0.000`). The same trap with `0.25` noise was caught only because `resRms=0.171` barely exceeded `0.15`.

## 3. Timing & Scaling (`75282`, `even`, `n=0.00`, 2 of 4 CPU cores)

| `raw_n` | `n` (unique) | `octree_ms` | `wnnc_ms` | `orient_total_ms` | `surf_ms` | `status` | `wrong_frac` | `wnnc_agree` | `res_rms` |
|---:|---:|---:|---:|---:|---:|---|---:|---:|---:|
| 10,000 | 10,000 | 10 | 3,318 | 3,330 | 6,925 | `Success` | 10.230% | 0.9804 | 0.0550 |
| 25,000 | 25,000 | 3 | 7,899 | 7,903 | 17,346 | `Success` | 5.812% | 0.9840 | 0.0447 |
| 100,000 | 100,000 | 26 | 38,767 | 38,799 | 0 | `orient-only` | 0.001% | 0.9993 | 0.0449 |

Across all 80 WNNC runs at `~10k` points (2 cores): `octree` min=0 ms, median=1 ms, max=16 ms; `wnnc` min=376 ms, median=4034 ms, max=6643 ms; `surface` (34 runs that reached MC) min=1051 ms, median=10785 ms, max=18469 ms.
Notably, on 3-component model `75282`, normal errors dropped cleanly with density: `10.23%` (`10k`) → `5.81%` (`25k`) → **`0.001%` (`1 / 100,000` at `100k`)**.

## 4. Compact Summary Grid (per model × pattern, clean / noise `0.25`)

Legend: `OK` = right normals & surface, `REF` = refused, `SWN` = silent-wrong-normals, `SWS` = silent-wrong-surface, `SWB` = silent-wrong-both. Suffix `*` marks `legacy-success` (all `bit_identical = true`).

| Model | Group | Note | `random` (`0/0.25`) | `even` (`0/0.25`) | `voxel-filt` (`0/0.25`) | `scan-line` (`0/0.25`) | `ok/8` | `sw/8` | `wrong%` range |
|---:|---|---|---|---|---|---|---:|---:|---|
| `130961` | refused | very-thin p05=0.18s (fresh) | REF / REF | REF / REF | REF / REF | REF / REF | 0/8 | 0/8 | 9.03–16.05% |
| `267666` | refused | very-thin p05=0.27s (fresh) | REF / REF | REF / REF | REF / REF | OK / OK | 2/8 | 0/8 | 0.00–19.33% |
| `76581` | refused | mod-thin p05=1.51s (fresh) | REF / REF | REF / REF | REF / REF | REF / REF | 0/8 | 0/8 | 0.02–4.97% |
| `111021` | refused | mod-thin p05=1.67s min=1.61s (fresh) | REF / REF | OK / REF | OK / OK | SWB / SWB | 3/8 | 2/8 | 0.00–13.24% |
| `71260` | refused | mod-thin p05=1.77s (fresh) | OK / OK | OK / OK | OK / OK | OK / OK | 8/8 | 0/8 | 0.22–1.39% |
| `1454016` | refused | mod-thin concave p05=1.52s (old) | REF / REF | REF / REF | REF / REF | REF / REF | 0/8 | 0/8 | 1.96–35.27% |
| `225957` | refused | mod-thin p05=1.53s (fresh) | REF / REF | REF / REF | REF / REF | REF / REF | 0/8 | 0/8 | 0.55–4.28% |
| `69403` | refused | thick p05=3.12s (fresh) | REF / OK | OK / OK | OK / OK | REF / REF | 5/8 | 0/8 | 0.00–1.13% |
| `126820` | refused | thick p05=3.39s min=2.00s (fresh) | OK / OK | OK / OK | OK / OK | REF / REF | 6/8 | 0/8 | 0.00–7.41% |
| `75282` | refused | thick p05=4.82s min=4.53s (old) | REF / REF | SWN / SWN | SWN / SWN | SWS / SWS | 0/8 | 6/8 | 0.05–10.23% |
| `37888` | success | p05=3.03s (fresh) | OK* / OK* | OK* / OK* | OK* / OK* | SWN* / SWN* | 6/8 | 2/8 | 0.14–2.97% |
| `63245` | success | p05=3.13s (fresh) | OK* / OK* | OK* / OK* | OK* / OK* | OK* / OK* | 8/8 | 0/8 | 0.00–0.20% |
| `498714` | success | p05=3.39s (fresh) | OK* / OK* | OK* / OK* | OK* / OK* | OK* / OK* | 8/8 | 0/8 | 0.00–0.17% |
| `375277` | success | p05=4.88s (fresh) | OK* / OK* | OK* / OK* | OK* / OK* | OK* / OK* | 8/8 | 0/8 | 0.00–0.32% |
| `131602` | success | p05=5.62s (old) | OK* / OK* | OK* / OK* | OK* / OK* | OK* / OK* | 8/8 | 0/8 | 0.00–0.63% |

### Counts by pattern and noise (refused group, out of 10 models)
| Pattern | Noise | `ok` | `refused` | `silent-wrong` | `ok` IDs | `silent-wrong` IDs |
|---|---:|---:|---:|---:|---|---|
| `random` | 0.00 | 2 | 8 | 0 | `71260`, `126820` | — |
| `random` | 0.25 | 3 | 7 | 0 | `71260`, `69403`, `126820` | — |
| `even` | 0.00 | 4 | 5 | 1 | `111021`, `71260`, `69403`, `126820` | `75282` (normals) |
| `even` | 0.25 | 3 | 6 | 1 | `71260`, `69403`, `126820` | `75282` (normals) |
| `voxel-filtered` | 0.00 | 4 | 5 | 1 | `111021`, `71260`, `69403`, `126820` | `75282` (normals) |
| `voxel-filtered` | 0.25 | 4 | 5 | 1 | `111021`, `71260`, `69403`, `126820` | `75282` (normals) |
| `scan-line` | 0.00 | 2 | 6 | 2 | `267666`, `71260` | `111021` (both), `75282` (surface) |
| `scan-line` | 0.25 | 2 | 6 | 2 | `267666`, `71260` | `111021` (both), `75282` (surface) |

## 5. Per-Model Causes (10 Refused Models)

1. **`130961`** (`p05=0.18s`, 1 comp, closed) — `0/8 ok`, `8/8` refused (`doubt:residual-bad`). Very thin wall; both sides sit `0.18` spacings apart, so WNNC flips `9.03–16.05%` and residual RMS stays `0.171–0.236`.
2. **`267666`** (`p05=0.27s`, 1 comp, closed) — `0/6` on `random`/`even`/`voxel-filtered` (`doubt:pca-misaligned`, `wrong=15.72–19.33%`). On `scan-line` (`n=0.00/0.25`), reported `ok` with `wrong=0.00%` (`p05` jumped to `4.95s` because scan-line sampling hit thicker parts), **but `vErr=+0.335/+0.348`** (`p95_in=1.40–1.41s`, `p95_out=0.64–0.66s`). The judge currently rejects only `VolRelErr < -0.25`, hiding positive volume bloat.
3. **`76581`** (`p05=1.51s`, 2 comps, closed) — `0/8 ok`, `0` silent wrong. On `random`/`even`/`voxel-filtered`, WNNC actually got **`wrong=0.02–0.59%`** with `pca=0.962–0.988`, `agree=1.000`, `rms=0.071–0.126`, but the **legacy wrap-probe veto** (`doubt:probe-disagrees`) rejected all 6! On `scan-line`, `wrong=4.04–4.97%` (`doubt:pca-misaligned`).
4. **`111021`** (`p05=1.67s`, 1 comp, closed) — `3/8 ok`, `3` refused (`random n=0`: `residual-bad` at `0.01%`; `random/even n=0.25`: `probe-disagrees` at `0.80%/0.31%`), **`2/8 silent-wrong-both` on `scan-line`** (`wrong=13.24%/6.30%`, **`thick_wrong=0.00%`**, `vErr=+0.721/+0.760`, `far=0.0425/0.0384`, just under `0.05`). All wrong normals lie on thin walls (`<= 3s`) where scan-line gaps remove one side's support.
5. **`71260`** (`p05=1.77s`, 1 comp, closed) — **`8/8 ok`** across all 4 patterns and both noise levels (`wrong=0.22–1.39%`, `vErr=-0.020..-0.080`).
6. **`1454016`** (`p05=1.52s` concave, 1 comp, closed) — `0/8 ok`, `8/8` refused (`random`/`even`/`voxel-filtered`: `doubt:pca-misaligned`, `wrong=4.08–35.27%`; `scan-line`: `surface:far-area` `0.060/0.069`, `wrong=1.96–2.92%`).
7. **`225957`** (`p05=1.53s`, 1 comp, closed) — `0/8 ok`, `8/8` refused by `doubt:probe-disagrees` (`random`/`even`: `wrong=0.55–2.15%`, `pca=0.927–0.948`, `agree=0.998–1.000`; `voxel-filtered`/`scan-line`: `wrong=2.56–4.28%`).
8. **`69403`** (`p05=3.12s`, 1 comp, closed) — `5/8 ok` (`wrong=0.05–1.13%`, `vErr=-0.019..-0.050`). Refused on `random n=0` (`residual-bad` `0.179`, despite `wrong=0.09%`) and `scan-line` (`probe-disagrees`, despite `wrong=0.00%/0.04%`).
9. **`126820`** (`p05=3.39s`, 1 comp, closed) — `6/8 ok` (`random`/`even`/`voxel-filtered`, `wrong=0.00–1.01%`, `vErr=-0.025..-0.067`). Refused on `scan-line` (`pca-misaligned`, `wrong=0.17%/7.41%`).
10. **`75282`** (`p05=4.82s`, **3 closed comps `[2100, 1164, 1156]`**) — `0/8 ok`, **`6/8` silent wrong**: `random` caught by `probe-disagrees` (`wrong=9.66%/9.37%`), but `even`/`voxel-filtered` passed every doubt check and surface check (`pca=0.958–0.992`, `agree=0.980–0.995`, `rms=0.049–0.105`, `vErr=-0.055..-0.058`, `p95_in=0.54–0.69s`) with **`wrong=7.71–10.23%`** (`silent-wrong-normals`). `scan-line` got `wrong=0.05%/0.09%` but `in-to-out-p95` exceeded tolerance (`4.162>3.641`, `4.468>3.653`, `silent-wrong-surface`). At `N=100,000` (`even`), `wrong` fell to **`0.001%` (`1/100,000`)**.

*(Note on `voxel-filtered` `p05_wall_s`: `Samplers.cs` shoots the wall-thickness ray from slightly inside the voxel centroid, so curved centroids hit the same wall immediately and report `p05=0.00–0.04s`. Evaluation uses `wrong_frac` across **all** normals, so verdicts are unaffected.)*

## 6. Weakest Point & Suggested Next Experiment

- **Weakest point:** **Silent wrong acceptance without a global visibility/rim check.** Local WNNC self-consistency (`resRms`, `resMean`, `wnnc_agree`, `pca_med`) cannot distinguish (a) two open parallel plates at `2.0s` from a closed slab, (b) a flipped sub-component in a multi-component model (`75282` at `10k`: `8–10%` wrong normals with `vErr=-0.06` and `resRms=0.05`), or (c) scan-line gaps bridging thin walls (`111021` `scan-line`: `far=0.038–0.043` vs `0.05` limit, `vErr=+0.72/+0.76`). Meanwhile, the legacy wrap-probe veto (`doubt:probe-disagrees`) simultaneously **protects** `75282` `random` (`wrong=9.4–9.7%`) and **over-rejects** clean solutions on `76581` (`wrong=0.02–0.59%`) and `69403` `scan-line` (`wrong=0.00–0.04%`).
- **Fundamental Step 1 limit:** `61.7%` (`37/60`) of `AmbiguousOrientation` refusals have `p05 < 1.5s`; at `10k` points, `< 0.5s` thin walls (`130961`, `267666`) remained mostly unsolvable.
- **Suggested next experiment (for the largest group, thin/gap/multi-component refusals):** Before any library integration, test **two concrete guardrails + one density/solver question** in the standalone prototype on the same 15 models + traps (plus symmetric `|VolRelErr|` reporting in the judge):
  1. **Rim / open-boundary / multi-scale check:** detect open parallel plates (`two_plates_2.0s_n0`) via missing-rim / tangent-extent-vs-normal-slab or half-resolution cross-consistency (compare `w_coarse` vs `w_fine` or two disjoint subsets of points — a multi-component flip like `75282` and open-gap bridging like `111021` change sign across scale/density as shown by `75282` dropping `10.23% → 5.81% → 0.001%`).
  2. **Per-component sign check / wrap-probe calibration:** only trust `probe-disagrees` on thick regions (`wall >> probe_dist`), AND separately flag `far-area` / high-gradient FWN shells (`111021` `scan-line` had `vErr=+0.72` and `far=0.04`) using a tighter surface-distance check before deciding whether `jsnln/WNNC` (`MIT License`) should be inspected.

## 7. Full 120-Row Matrix

| ID | Grp | Pattern | `n` | Path | Verdict | `bi` | `wrong%` | `p_co` | `ae_pcd` | `surf` | `vErr` | `p95_o/s` | `p95_i/s` | `final_status` |
|---:|---|---|---:|---|---|---|---:|---:|---:|---|---:|---:|---:|---|
| `130961` | r | `random` | 0.00 | `wnnc-refused` | `refused` | — | 16.05 | 0.8395 | 0.1673 | — | +0.000 | 0.000 | 0.000 | `doubt:residual-bad` |
| `130961` | r | `random` | 0.25 | `wnnc-refused` | `refused` | — | 15.77 | 0.8423 | 0.1904 | — | +0.000 | 0.000 | 0.000 | `doubt:residual-bad` |
| `130961` | r | `even` | 0.00 | `wnnc-refused` | `refused` | — | 13.72 | 0.8628 | 0.1474 | — | +0.000 | 0.000 | 0.000 | `doubt:residual-bad` |
| `130961` | r | `even` | 0.25 | `wnnc-refused` | `refused` | — | 12.90 | 0.8710 | 0.1622 | — | +0.000 | 0.000 | 0.000 | `doubt:residual-bad` |
| `130961` | r | `voxel-filtered` | 0.00 | `wnnc-refused` | `refused` | — | 10.30 | 0.8970 | 0.1140 | — | +0.000 | 0.000 | 0.000 | `doubt:residual-bad` |
| `130961` | r | `voxel-filtered` | 0.25 | `wnnc-refused` | `refused` | — | 9.03 | 0.9097 | 0.1212 | — | +0.000 | 0.000 | 0.000 | `doubt:residual-bad` |
| `130961` | r | `scan-line` | 0.00 | `wnnc-refused` | `refused` | — | 13.43 | 0.8657 | 0.1737 | — | +0.000 | 0.000 | 0.000 | `doubt:residual-bad` |
| `130961` | r | `scan-line` | 0.25 | `wnnc-refused` | `refused` | — | 13.99 | 0.8601 | 0.1772 | — | +0.000 | 0.000 | 0.000 | `doubt:residual-bad` |
| `267666` | r | `random` | 0.00 | `wnnc-refused` | `refused` | — | 18.81 | 0.8119 | 0.2231 | — | +0.000 | 0.000 | 0.000 | `doubt:pca-misaligned` |
| `267666` | r | `random` | 0.25 | `wnnc-refused` | `refused` | — | 19.33 | 0.8067 | 0.2324 | — | +0.000 | 0.000 | 0.000 | `doubt:pca-misaligned` |
| `267666` | r | `even` | 0.00 | `wnnc-refused` | `refused` | — | 18.38 | 0.8162 | 0.2116 | — | +0.000 | 0.000 | 0.000 | `doubt:pca-misaligned` |
| `267666` | r | `even` | 0.25 | `wnnc-refused` | `refused` | — | 18.29 | 0.8171 | 0.2182 | — | +0.000 | 0.000 | 0.000 | `doubt:pca-misaligned` |
| `267666` | r | `voxel-filtered` | 0.00 | `wnnc-refused` | `refused` | — | 15.72 | 0.8428 | 0.1936 | — | +0.000 | 0.000 | 0.000 | `doubt:pca-misaligned` |
| `267666` | r | `voxel-filtered` | 0.25 | `wnnc-refused` | `refused` | — | 16.53 | 0.8347 | 0.2002 | — | +0.000 | 0.000 | 0.000 | `doubt:pca-misaligned` |
| `267666` | r | `scan-line` | 0.00 | `wnnc-success` | `ok` | — | 0.00 | 1.0000 | 0.0136 | ok | +0.335 | 0.658 | 1.413 | `Success` |
| `267666` | r | `scan-line` | 0.25 | `wnnc-success` | `ok` | — | 0.00 | 1.0000 | 0.0331 | ok | +0.348 | 0.637 | 1.401 | `Success` |
| `76581` | r | `random` | 0.00 | `wnnc-refused` | `refused` | — | 0.07 | 0.9993 | 0.0270 | — | +0.000 | 0.000 | 0.000 | `doubt:probe-disagrees` |
| `76581` | r | `random` | 0.25 | `wnnc-refused` | `refused` | — | 0.59 | 0.9941 | 0.0576 | — | +0.000 | 0.000 | 0.000 | `doubt:probe-disagrees` |
| `76581` | r | `even` | 0.00 | `wnnc-refused` | `refused` | — | 0.05 | 0.9995 | 0.0262 | — | +0.000 | 0.000 | 0.000 | `doubt:probe-disagrees` |
| `76581` | r | `even` | 0.25 | `wnnc-refused` | `refused` | — | 0.21 | 0.9979 | 0.0478 | — | +0.000 | 0.000 | 0.000 | `doubt:probe-disagrees` |
| `76581` | r | `voxel-filtered` | 0.00 | `wnnc-refused` | `refused` | — | 0.02 | 0.9998 | 0.0277 | — | +0.000 | 0.000 | 0.000 | `doubt:probe-disagrees` |
| `76581` | r | `voxel-filtered` | 0.25 | `wnnc-refused` | `refused` | — | 0.16 | 0.9984 | 0.0457 | — | +0.000 | 0.000 | 0.000 | `doubt:probe-disagrees` |
| `76581` | r | `scan-line` | 0.00 | `wnnc-refused` | `refused` | — | 4.97 | 0.9503 | 0.2264 | — | +0.000 | 0.000 | 0.000 | `doubt:pca-misaligned` |
| `76581` | r | `scan-line` | 0.25 | `wnnc-refused` | `refused` | — | 4.04 | 0.9597 | 0.2160 | — | +0.000 | 0.000 | 0.000 | `doubt:pca-misaligned` |
| `111021` | r | `random` | 0.00 | `wnnc-refused` | `refused` | — | 0.01 | 0.9999 | 0.0450 | — | +0.000 | 0.000 | 0.000 | `doubt:residual-bad` |
| `111021` | r | `random` | 0.25 | `wnnc-refused` | `refused` | — | 0.80 | 0.9920 | 0.0509 | — | +0.000 | 0.000 | 0.000 | `doubt:probe-disagrees` |
| `111021` | r | `even` | 0.00 | `wnnc-success` | `ok` | — | 0.00 | 1.0000 | 0.0109 | ok | -0.022 | 0.149 | 0.162 | `Success` |
| `111021` | r | `even` | 0.25 | `wnnc-refused` | `refused` | — | 0.31 | 0.9969 | 0.0439 | — | +0.000 | 0.000 | 0.000 | `doubt:probe-disagrees` |
| `111021` | r | `voxel-filtered` | 0.00 | `wnnc-success` | `ok` | — | 0.00 | 1.0000 | 0.0084 | ok | -0.021 | 0.098 | 0.125 | `Success` |
| `111021` | r | `voxel-filtered` | 0.25 | `wnnc-success` | `ok` | — | 0.05 | 0.9995 | 0.0304 | ok | -0.026 | 0.362 | 0.348 | `Success` |
| `111021` | r | `scan-line` | 0.00 | `wnnc-success` | `silent-wrong-both` | — | 13.24 | 0.8676 | 0.1350 | — | +0.721 | 1.950 | 3.405 | `Success` |
| `111021` | r | `scan-line` | 0.25 | `wnnc-success` | `silent-wrong-both` | — | 6.30 | 0.9370 | 0.0858 | — | +0.760 | 1.737 | 3.487 | `Success` |
| `71260` | r | `random` | 0.00 | `wnnc-success` | `ok` | — | 0.25 | 0.9975 | 0.0292 | ok | -0.032 | 0.247 | 0.318 | `Success` |
| `71260` | r | `random` | 0.25 | `wnnc-success` | `ok` | — | 1.39 | 0.9861 | 0.0655 | ok | -0.039 | 0.451 | 0.440 | `Success` |
| `71260` | r | `even` | 0.00 | `wnnc-success` | `ok` | — | 0.22 | 0.9978 | 0.0232 | ok | -0.020 | 0.195 | 0.224 | `Success` |
| `71260` | r | `even` | 0.25 | `wnnc-success` | `ok` | — | 1.04 | 0.9896 | 0.0575 | ok | -0.026 | 0.374 | 0.421 | `Success` |
| `71260` | r | `voxel-filtered` | 0.00 | `wnnc-success` | `ok` | — | 0.26 | 0.9974 | 0.0207 | ok | -0.020 | 0.132 | 0.209 | `Success` |
| `71260` | r | `voxel-filtered` | 0.25 | `wnnc-success` | `ok` | — | 0.58 | 0.9942 | 0.0466 | ok | -0.024 | 0.402 | 0.359 | `Success` |
| `71260` | r | `scan-line` | 0.00 | `wnnc-success` | `ok` | — | 1.30 | 0.9870 | 0.0530 | ok | -0.080 | 0.326 | 0.484 | `Success` |
| `71260` | r | `scan-line` | 0.25 | `wnnc-success` | `ok` | — | 0.91 | 0.9909 | 0.0583 | ok | -0.077 | 0.341 | 0.491 | `Success` |
| `1454016` | r | `random` | 0.00 | `wnnc-refused` | `refused` | — | 4.08 | 0.9592 | 0.0974 | — | +0.000 | 0.000 | 0.000 | `doubt:pca-misaligned` |
| `1454016` | r | `random` | 0.25 | `wnnc-refused` | `refused` | — | 14.49 | 0.8551 | 0.1872 | — | +0.000 | 0.000 | 0.000 | `doubt:pca-misaligned` |
| `1454016` | r | `even` | 0.00 | `wnnc-refused` | `refused` | — | 17.78 | 0.8222 | 0.2085 | — | +0.000 | 0.000 | 0.000 | `doubt:pca-misaligned` |
| `1454016` | r | `even` | 0.25 | `wnnc-refused` | `refused` | — | 12.79 | 0.8721 | 0.1699 | — | +0.000 | 0.000 | 0.000 | `doubt:pca-misaligned` |
| `1454016` | r | `voxel-filtered` | 0.00 | `wnnc-refused` | `refused` | — | 35.27 | 0.6473 | 0.3350 | — | +0.000 | 0.000 | 0.000 | `doubt:pca-misaligned` |
| `1454016` | r | `voxel-filtered` | 0.25 | `wnnc-refused` | `refused` | — | 17.26 | 0.8274 | 0.2009 | — | +0.000 | 0.000 | 0.000 | `doubt:pca-misaligned` |
| `1454016` | r | `scan-line` | 0.00 | `wnnc-refused` | `refused` | — | 2.92 | 0.9708 | 0.0454 | — | +0.000 | 0.000 | 0.000 | `surface:far-area` |
| `1454016` | r | `scan-line` | 0.25 | `wnnc-refused` | `refused` | — | 1.96 | 0.9804 | 0.0527 | — | +0.000 | 0.000 | 0.000 | `surface:far-area` |
| `225957` | r | `random` | 0.00 | `wnnc-refused` | `refused` | — | 0.55 | 0.9945 | 0.0537 | — | +0.000 | 0.000 | 0.000 | `doubt:probe-disagrees` |
| `225957` | r | `random` | 0.25 | `wnnc-refused` | `refused` | — | 1.76 | 0.9824 | 0.0791 | — | +0.000 | 0.000 | 0.000 | `doubt:probe-disagrees` |
| `225957` | r | `even` | 0.00 | `wnnc-refused` | `refused` | — | 0.95 | 0.9905 | 0.0647 | — | +0.000 | 0.000 | 0.000 | `doubt:probe-disagrees` |
| `225957` | r | `even` | 0.25 | `wnnc-refused` | `refused` | — | 2.15 | 0.9785 | 0.0842 | — | +0.000 | 0.000 | 0.000 | `doubt:probe-disagrees` |
| `225957` | r | `voxel-filtered` | 0.00 | `wnnc-refused` | `refused` | — | 2.56 | 0.9744 | 0.0834 | — | +0.000 | 0.000 | 0.000 | `doubt:probe-disagrees` |
| `225957` | r | `voxel-filtered` | 0.25 | `wnnc-refused` | `refused` | — | 3.94 | 0.9606 | 0.1035 | — | +0.000 | 0.000 | 0.000 | `doubt:probe-disagrees` |
| `225957` | r | `scan-line` | 0.00 | `wnnc-refused` | `refused` | — | 4.00 | 0.9600 | 0.0907 | — | +0.000 | 0.000 | 0.000 | `doubt:probe-disagrees` |
| `225957` | r | `scan-line` | 0.25 | `wnnc-refused` | `refused` | — | 4.28 | 0.9572 | 0.0978 | — | +0.000 | 0.000 | 0.000 | `doubt:probe-disagrees` |
| `69403` | r | `random` | 0.00 | `wnnc-refused` | `refused` | — | 0.09 | 0.9991 | 0.0318 | — | +0.000 | 0.000 | 0.000 | `doubt:residual-bad` |
| `69403` | r | `random` | 0.25 | `wnnc-success` | `ok` | — | 1.13 | 0.9887 | 0.0639 | ok | -0.050 | 0.482 | 0.453 | `Success` |
| `69403` | r | `even` | 0.00 | `wnnc-success` | `ok` | — | 0.05 | 0.9995 | 0.0239 | ok | -0.024 | 0.155 | 0.213 | `Success` |
| `69403` | r | `even` | 0.25 | `wnnc-success` | `ok` | — | 0.65 | 0.9935 | 0.0514 | ok | -0.031 | 0.404 | 0.371 | `Success` |
| `69403` | r | `voxel-filtered` | 0.00 | `wnnc-success` | `ok` | — | 0.06 | 0.9994 | 0.0131 | ok | -0.019 | 0.113 | 0.159 | `Success` |
| `69403` | r | `voxel-filtered` | 0.25 | `wnnc-success` | `ok` | — | 0.08 | 0.9992 | 0.0362 | ok | -0.023 | 0.386 | 0.336 | `Success` |
| `69403` | r | `scan-line` | 0.00 | `wnnc-refused` | `refused` | — | 0.00 | 1.0000 | 0.0193 | — | +0.000 | 0.000 | 0.000 | `doubt:probe-disagrees` |
| `69403` | r | `scan-line` | 0.25 | `wnnc-refused` | `refused` | — | 0.04 | 0.9996 | 0.0211 | — | +0.000 | 0.000 | 0.000 | `doubt:probe-disagrees` |
| `126820` | r | `random` | 0.00 | `wnnc-success` | `ok` | — | 0.00 | 1.0000 | 0.0190 | ok | -0.049 | 0.225 | 0.214 | `Success` |
| `126820` | r | `random` | 0.25 | `wnnc-success` | `ok` | — | 1.01 | 0.9899 | 0.0577 | ok | -0.067 | 0.484 | 0.439 | `Success` |
| `126820` | r | `even` | 0.00 | `wnnc-success` | `ok` | — | 0.01 | 0.9999 | 0.0126 | ok | -0.028 | 0.159 | 0.120 | `Success` |
| `126820` | r | `even` | 0.25 | `wnnc-success` | `ok` | — | 0.47 | 0.9953 | 0.0486 | ok | -0.043 | 0.414 | 0.371 | `Success` |
| `126820` | r | `voxel-filtered` | 0.00 | `wnnc-success` | `ok` | — | 0.00 | 1.0000 | 0.0081 | ok | -0.025 | 0.106 | 0.086 | `Success` |
| `126820` | r | `voxel-filtered` | 0.25 | `wnnc-success` | `ok` | — | 0.03 | 0.9997 | 0.0286 | ok | -0.031 | 0.345 | 0.331 | `Success` |
| `126820` | r | `scan-line` | 0.00 | `wnnc-refused` | `refused` | — | 0.17 | 0.9983 | 0.1426 | — | +0.000 | 0.000 | 0.000 | `doubt:pca-misaligned` |
| `126820` | r | `scan-line` | 0.25 | `wnnc-refused` | `refused` | — | 7.41 | 0.9259 | 0.1897 | — | +0.000 | 0.000 | 0.000 | `doubt:pca-misaligned` |
| `75282` | r | `random` | 0.00 | `wnnc-refused` | `refused` | — | 9.66 | 0.9034 | 0.1122 | — | +0.000 | 0.000 | 0.000 | `doubt:probe-disagrees` |
| `75282` | r | `random` | 0.25 | `wnnc-refused` | `refused` | — | 9.37 | 0.9063 | 0.1325 | — | +0.000 | 0.000 | 0.000 | `doubt:probe-disagrees` |
| `75282` | r | `even` | 0.00 | `wnnc-success` | `silent-wrong-normals` | — | 10.23 | 0.8977 | 0.1145 | ok | -0.058 | 0.465 | 0.555 | `Success` |
| `75282` | r | `even` | 0.25 | `wnnc-success` | `silent-wrong-normals` | — | 9.62 | 0.9038 | 0.1299 | ok | -0.056 | 0.581 | 0.687 | `Success` |
| `75282` | r | `voxel-filtered` | 0.00 | `wnnc-success` | `silent-wrong-normals` | — | 8.13 | 0.9187 | 0.0942 | ok | -0.056 | 0.396 | 0.543 | `Success` |
| `75282` | r | `voxel-filtered` | 0.25 | `wnnc-success` | `silent-wrong-normals` | — | 7.71 | 0.9229 | 0.1041 | ok | -0.055 | 0.476 | 0.692 | `Success` |
| `75282` | r | `scan-line` | 0.00 | `wnnc-success` | `silent-wrong-surface` | — | 0.05 | 0.9995 | 0.0144 | — | +0.069 | 0.421 | 3.429 | `Success` |
| `75282` | r | `scan-line` | 0.25 | `wnnc-success` | `silent-wrong-surface` | — | 0.09 | 0.9991 | 0.0285 | — | +0.067 | 0.622 | 3.669 | `Success` |
| `37888` | s | `random` | 0.00 | `legacy-success` | `ok` | T | 0.15 | 0.9985 | 0.0140 | ok | -0.013 | 0.193 | 0.243 | `Success` |
| `37888` | s | `random` | 0.25 | `legacy-success` | `ok` | T | 0.40 | 0.9960 | 0.0192 | ok | -0.011 | 0.352 | 0.329 | `Success` |
| `37888` | s | `even` | 0.00 | `legacy-success` | `ok` | T | 0.14 | 0.9986 | 0.0125 | ok | -0.008 | 0.142 | 0.166 | `Success` |
| `37888` | s | `even` | 0.25 | `legacy-success` | `ok` | T | 0.38 | 0.9962 | 0.0176 | ok | -0.007 | 0.311 | 0.286 | `Success` |
| `37888` | s | `voxel-filtered` | 0.00 | `legacy-success` | `ok` | T | 0.17 | 0.9983 | 0.0136 | ok | -0.009 | 0.101 | 0.185 | `Success` |
| `37888` | s | `voxel-filtered` | 0.25 | `legacy-success` | `ok` | T | 0.40 | 0.9960 | 0.0178 | ok | -0.007 | 0.316 | 0.287 | `Success` |
| `37888` | s | `scan-line` | 0.00 | `legacy-success` | `silent-wrong-normals` | T | 2.97 | 0.9703 | 0.0379 | ok | +0.179 | 1.581 | 2.796 | `Success` |
| `37888` | s | `scan-line` | 0.25 | `legacy-success` | `silent-wrong-normals` | T | 2.71 | 0.9729 | 0.0361 | ok | +0.178 | 1.816 | 2.776 | `Success` |
| `63245` | s | `random` | 0.00 | `legacy-success` | `ok` | T | 0.00 | 1.0000 | 0.0187 | ok | -0.008 | 0.153 | 0.296 | `Success` |
| `63245` | s | `random` | 0.25 | `legacy-success` | `ok` | T | 0.01 | 0.9999 | 0.0231 | ok | -0.006 | 0.349 | 0.352 | `Success` |
| `63245` | s | `even` | 0.00 | `legacy-success` | `ok` | T | 0.00 | 1.0000 | 0.0184 | ok | -0.005 | 0.131 | 0.197 | `Success` |
| `63245` | s | `even` | 0.25 | `legacy-success` | `ok` | T | 0.00 | 1.0000 | 0.0212 | ok | -0.002 | 0.325 | 0.314 | `Success` |
| `63245` | s | `voxel-filtered` | 0.00 | `legacy-success` | `ok` | T | 0.00 | 1.0000 | 0.0179 | ok | -0.006 | 0.113 | 0.211 | `Success` |
| `63245` | s | `voxel-filtered` | 0.25 | `legacy-success` | `ok` | T | 0.00 | 1.0000 | 0.0204 | ok | -0.004 | 0.317 | 0.314 | `Success` |
| `63245` | s | `scan-line` | 0.00 | `legacy-success` | `ok` | T | 0.02 | 0.9998 | 0.0265 | ok | +0.016 | 0.231 | 0.303 | `Success` |
| `63245` | s | `scan-line` | 0.25 | `legacy-success` | `ok` | T | 0.20 | 0.9980 | 0.0271 | ok | +0.017 | 0.282 | 0.311 | `Success` |
| `498714` | s | `random` | 0.00 | `legacy-success` | `ok` | T | 0.03 | 0.9997 | 0.0307 | ok | -0.012 | 0.176 | 0.280 | `Success` |
| `498714` | s | `random` | 0.25 | `legacy-success` | `ok` | T | 0.17 | 0.9983 | 0.0355 | ok | -0.010 | 0.398 | 0.355 | `Success` |
| `498714` | s | `even` | 0.00 | `legacy-success` | `ok` | T | 0.00 | 1.0000 | 0.0282 | ok | -0.007 | 0.175 | 0.270 | `Success` |
| `498714` | s | `even` | 0.25 | `legacy-success` | `ok` | T | 0.03 | 0.9997 | 0.0316 | ok | -0.006 | 0.329 | 0.312 | `Success` |
| `498714` | s | `voxel-filtered` | 0.00 | `legacy-success` | `ok` | T | 0.00 | 1.0000 | 0.0295 | ok | -0.009 | 0.170 | 0.220 | `Success` |
| `498714` | s | `voxel-filtered` | 0.25 | `legacy-success` | `ok` | T | 0.06 | 0.9994 | 0.0324 | ok | -0.008 | 0.361 | 0.322 | `Success` |
| `498714` | s | `scan-line` | 0.00 | `legacy-success` | `ok` | T | 0.00 | 1.0000 | 0.0238 | ok | -0.025 | 0.182 | 0.310 | `Success` |
| `498714` | s | `scan-line` | 0.25 | `legacy-success` | `ok` | T | 0.00 | 1.0000 | 0.0255 | ok | -0.024 | 0.237 | 0.313 | `Success` |
| `375277` | s | `random` | 0.00 | `legacy-success` | `ok` | T | 0.00 | 1.0000 | 0.0176 | ok | -0.013 | 0.190 | 0.309 | `Success` |
| `375277` | s | `random` | 0.25 | `legacy-success` | `ok` | T | 0.01 | 0.9999 | 0.0216 | ok | -0.011 | 0.337 | 0.374 | `Success` |
| `375277` | s | `even` | 0.00 | `legacy-success` | `ok` | T | 0.00 | 1.0000 | 0.0164 | ok | -0.008 | 0.132 | 0.227 | `Success` |
| `375277` | s | `even` | 0.25 | `legacy-success` | `ok` | T | 0.00 | 1.0000 | 0.0197 | ok | -0.006 | 0.327 | 0.313 | `Success` |
| `375277` | s | `voxel-filtered` | 0.00 | `legacy-success` | `ok` | T | 0.00 | 1.0000 | 0.0167 | ok | -0.010 | 0.157 | 0.222 | `Success` |
| `375277` | s | `voxel-filtered` | 0.25 | `legacy-success` | `ok` | T | 0.00 | 1.0000 | 0.0190 | ok | -0.008 | 0.344 | 0.308 | `Success` |
| `375277` | s | `scan-line` | 0.00 | `legacy-success` | `ok` | T | 0.00 | 1.0000 | 0.0306 | ok | +0.042 | 0.804 | 0.376 | `Success` |
| `375277` | s | `scan-line` | 0.25 | `legacy-success` | `ok` | T | 0.32 | 0.9968 | 0.0338 | ok | +0.051 | 0.480 | 0.432 | `Success` |
| `131602` | s | `random` | 0.00 | `legacy-success` | `ok` | T | 0.62 | 0.9938 | 0.0243 | ok | -0.016 | 0.232 | 0.266 | `Success` |
| `131602` | s | `random` | 0.25 | `legacy-success` | `ok` | T | 0.63 | 0.9937 | 0.0279 | ok | -0.014 | 0.354 | 0.339 | `Success` |
| `131602` | s | `even` | 0.00 | `legacy-success` | `ok` | T | 0.57 | 0.9943 | 0.0227 | ok | -0.010 | 0.167 | 0.209 | `Success` |
| `131602` | s | `even` | 0.25 | `legacy-success` | `ok` | T | 0.56 | 0.9944 | 0.0249 | ok | -0.008 | 0.289 | 0.301 | `Success` |
| `131602` | s | `voxel-filtered` | 0.00 | `legacy-success` | `ok` | T | 0.45 | 0.9955 | 0.0232 | ok | -0.013 | 0.166 | 0.200 | `Success` |
| `131602` | s | `voxel-filtered` | 0.25 | `legacy-success` | `ok` | T | 0.56 | 0.9943 | 0.0255 | ok | -0.010 | 0.381 | 0.310 | `Success` |
| `131602` | s | `scan-line` | 0.00 | `legacy-success` | `ok` | T | 0.00 | 1.0000 | 0.0097 | ok | -0.023 | 0.127 | 0.154 | `Success` |
| `131602` | s | `scan-line` | 0.25 | `legacy-success` | `ok` | T | 0.02 | 0.9998 | 0.0149 | ok | -0.022 | 0.255 | 0.272 | `Success` |
