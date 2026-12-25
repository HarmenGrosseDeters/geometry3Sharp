# CollisionThingi — Group B Real-Data Benchmark (#3423)

Real-data success rates for `MeshSweepCollision` (conservative and `ExactCertification = true`), `ContinuousCollision` (`MinSeparation = 0` and `MinSeparation = 1e-3`), and `ExactContinuousCollision` (`MinSeparation = 0`) on random unseen Thingi10K mesh pairs, judged by an independent exact/bounded algebraic oracle.

Tracking issue and pre-registration: [#3423](https://github.com/HarmenGrosseDeters/geometry3Sharp/issues/3423).

---

## 1. Scope, Contracts & Verdicts

Each operation is judged strictly against its documented contract (`intersection/ContinuousCollision.cs`, `intersection/ExactContinuousCollision.cs`, `spatial/MeshSweepCollision.cs`):

- **Conservative (`MeshSweepCollision`, `ContinuousCollision`):**
  - `missed_hit`: ground truth is `hit`, library returns `NoCollision` (worst error — counted separately).
  - `false_hit`: ground truth is `miss`, library returns `Collision` whose witness violates G3 (`d_inf(NearContactTime) > MinSeparation + 2 * ErrorBound + ToleranceReached`) or has non-finite / out-of-range `TimeOfImpact` or `NearContactTime` (`not (0 <= TimeOfImpact <= NearContactTime <= 1)`).
  - `false_hit_within_g3` (`g3_fp`): ground truth is `miss`, library returns `Collision` with valid `[0, 1]` timestamps whose witness satisfies G3 (documented conservative false positive).
  - `wrong_toi`: ground truth is `hit`, library returns `Collision` with `TimeOfImpact > t*`, `TimeOfImpact` out of `[0, 1]`, `NearContactTime < TimeOfImpact`, `NearContactTime` violating G3, or `t* - TimeOfImpact > 1e-4` without a G3-near contact near `TimeOfImpact`; or returns `IterationLimit` with an invalid or late `TimeOfImpact > t*` (G2 violation).
  - `refused`: `InvalidInput` on valid finite input, or `IterationLimit` on a proven `miss` or on a proven `hit` whose returned `TimeOfImpact` satisfies G2 (`<= t*`).
  - `timeout` / `crash` / `judge_timeout` / `judge_uncertain` / `judge_crash`: wall-clock limit exceeded, non-zero exit/exception, judge time budget exceeded, unconverged positive-separation bracket (`width > 1e-6`), or unexpected judge state. Empty, degenerate, and uncertain cases never count as `right`.
- **Exact (`MeshSweepCollision(ExactCertification = true)`, `ExactContinuousCollision`):**
  - `missed_hit`: true `hit`, library returns `NoCollision`.
  - `false_hit`: true `miss`, library returns `Collision` (zero false positives permitted).
  - `wrong_toi`: true `hit`, library returns `Collision` with non-finite/out-of-range `[TimeLo, TimeHi]`, `TimeLo > t*`, `TimeHi < t*`, or `TimeHi - TimeLo > 2 * ulp(t*)` (checked against the exact algebraic root `t*`).
  - `refused`: `InvalidInput` or unexpected `IterationLimit` in exact mode.
- **Static `t = 0` interior piercing (diagnostic):** recorded separately against exact static triangle–triangle intersection (`exact_static_tri_tri_intersect`) because VF/EE CCD only tests vertex–face and edge–edge contacts.

### Enforced Time Limits

| Limit | Constant | Value |
|---|---|---:|
| Per sweep (`MeshSweepCollision` per mode) | `SWEEP_TIMEOUT_S` | `60 s` |
| Per direct-query batch (`ContinuousCollision` / `ExactContinuousCollision`) | `QUERY_BATCH_TIMEOUT_S` | `60 s` |
| Per independent judge invocation (`judge_ccd` / Python exact judge) | `JUDGE_TIMEOUT_S` | `120 s` (for query judging, capped at `min(120 s, remaining 60 s batch budget)`) |
| Per pair wall-clock budget (all motions + queries) | `PAIR_TIMEOUT_S` | `300 s` |

---

## 2. Independent Judge, Selfcheck & Mutation Verification

The judge shares zero code with `geometry3Sharp` collision or predicate classes:

1. **`judge_ccd.cpp` (C++17, own code):** independent BVH with deterministic `i < j` tie-breaking + `K_FINE = 64` fine temporal substeps + 4-level sound outward-rounded dyadic bisection (`1/1024`) + exact `frexp`/`ldexp` power-of-2 normal rescaling (`rescale_normal_pow2`) to prevent subnormal underflow in SAT separation margins + `max(|s|, |e|)` overflow-safe interval rounding + exact static triangle–triangle candidate search (`G3CD v2` binary protocol).
2. **`run_group_b.py` (Python + NumPy/SciPy/SymPy, BSD-3-Clause):**
   - `MinSeparation = 0`: exact `int`/`Fraction` integer-polynomial coplanarity + SymPy `Poly.factor_list()` and `Poly.intervals()` (Vincent–Collins–Akritas real-root isolation) + exact rational/algebraic barycentric inclusion (`exact_ccd_zero_sep`). Sampling never proves a miss.
   - `MinSeparation = 1e-3`: sound 1D exact-`Fraction` Lipschitz branch-and-bound + exact-`Fraction` LP vertex enumeration (`independent_ccd_positive_sep`). Sampling never proves a miss; unconverged wide brackets (`width > 1e-6`) fail closed to `judge_uncertain`.
3. **`selfcheck` (`12/12` passed, run automatically at the start of every `run`):**
   - 2 known canaries (exact dyadic VF hit `t* = 1/4`; irreducible cubic VF hit `8t^3 - t^2 - 9t + 3 = 0`, `t* ≈ 0.341315838`) + 10 planted errors (missed hits, false hits, G3 violations, wrong TOIs, positive-separation errors, and exact bracket errors).
4. **Unit & verdict-path tests (`test_run_group_b.py`, not run by CI):**
   - Bare stdlib: `18 passed, 5 skipped` (`python3 -W default -m unittest benchmarks/CollisionThingi/test_run_group_b.py -v`).
   - Full dependencies: `23/23 passed` (including `12/12` `selfcheck`, wide-bracket/floor-hit positive-sep regressions, fail-closed verdict/provenance tests, CLI `allow_abbrev=False` checks, subnormal normal rescaling, EE-only and B-vertex-into-A-face contacts through `judge_sweep_exact` [BVH vs brute force], and an exact dyadic-boundary `t* = 1/16` IEEE-754 rounding-bound contact).
5. **Hand-applied verdict & judge mutation checks (`28/28` Python + `4/4` `judge_ccd.cpp` review mutants killed, `0` survived):**
   - Conservative verdict path: `M01` uncertain→right, `M02` invalid→right, `M03` missed hit→right, `M04` `IterationLimit` skips G2, `M05` skips `[0, 1]` range check, `M06` strict G2 allows late TOI, `M07` `NCT < TOI` ignored, `M08` `NCT` G3 check on hit ignored, `M09` loose TOI allows unjustified gap, `M10` miss G3 check flipped, `M25` unexpected `true_state` falls through, `M27` false `Collision` skips `[0, 1]` TOI/NCT check.
   - Exact verdict path: `M11` uncertain→right, `M12` invalid→right, `M13` missed hit→right, `M14` `TimeLo > t*` ignored, `M15` `TimeHi < t*` ignored, `M16` `2 * ulp` width relaxed, `M17` false hit→right, `M26` unexpected `true_state` falls through.
   - G3, positive-sep & provenance guards: `M18` G3 distance bound always true, `M19` sweep G3 ignores earliest NCT match, `M20` positive-sep budget exhaustion returns miss, `M21` dirty-tree guard disabled, `M22` mixed-hash summary rejection disabled, `M23` wide positive-sep bracket certifies right, `M24` `time_tol=0` drops left half on floor hit, `M28` `_dedup_jsonl` ignores missing/empty provenance keys.
   - `judge_ccd.cpp` candidate-stream & rounding-bound mutants (killed by `test_run_group_b.py` without modifying `judge_ccd.cpp` or `run_group_b.py`): `J2` (drop EE candidates) and `J3` (drop B-vertex/A-triangle candidates) killed by `test_judge_sweep_exact_ee_only_and_b_vertex_into_a_face_bvh_vs_bruteforce`; `J5` (`separated_along` `tol = 0`) and `J6` (`outward_interval_coord` margin `= 0`) killed by `test_judge_sweep_exact_dyadic_boundary_rounding_bounds`.

---

## 3. Provenance & Post-Pilot / Post-Review Changes

All unseen `main` (`100` pairs, `idx 10..109`) and `stress` (`20` pairs, `idx 110..129`) rows were produced from scratch on **one clean committed tree** (`dirty = false`, verified single provenance tuple across all 5 JSONL files; subsequent commits touched only `README.md` and `test_run_group_b.py`, so every measured SHA-256 hash below matches `HEAD` bit-for-bit):

| Field | Value |
|---|---|
| Measurement commit | `8313f329c9a3ef60fc3a6f419ea483834ac4e89e` (first unseen run before post-hoc `ms=1e-3` balancing: `6115b454b5021693d219afef180ea43614ec08bf`) |
| Library commit | `df09b5ad272f3e0448f033cd60f29ffd33407acf` |
| `harness_sha256` (`run_group_b.py`) | `a5f2d0f108004694bd8861722729cce559955e63346c43327895b291a914eec0` |
| `driver_sha256` (`Program.cs`) | `6236f32dcef286c7f238fb40530af28de90fc5d829d7a0d427e5bceae52434f6` |
| `judge_cpp_sha256` (`judge_ccd.cpp`) | `42574b7ef6cf41ea6f3550184b8fb2ff712913e98fe155f3b0aba08866b52a72` |
| `library_dll_sha256` (`geometry3Sharp.dll`) | `e8cb17859febf9cee39e376ef73323594d6be7206ff4cc037e5620aa8cc50441` |
| Machine & toolchain | Local Linux VM, 4-core Intel Xeon @ 2.00 GHz, .NET SDK 10.0.115, g++ 13.3.0, Python 3.12.16 |
| Sample seed & eligibility | `SEED_GROUP_B = 2026122301`, Thingi10K `1..20,000` faces (`MIN_TRIS = 1`, `MAX_TRIS = 20000`), `DEV_EXCLUDED_IDS` removed, disjoint splits |
| Sample face counts | Pilot: 10 pairs (20 models, 36–17,940 faces, med 1,996) · Main: 100 pairs (200 models, 28–19,308 faces, med 2,188) · Stress: 20 pairs (40 models, 16–18,978 faces, med 2,680) |

### Post-pilot & post-review judge/harness changes (pilot `idx 0..9` excluded from unseen results)

1. **Post-pilot (recorded in the `#3423` Pilot Addendum before unseen runs, `6115b454`):**
   - Upgraded `judge_ccd.cpp` to `K_FINE = 64` fine buckets + 4-level sound exact-dyadic bisection (`1/1024`) + exact `--max-substep` cutoff; replaced 3D positive-separation subdivision with sound 1D exact-`Fraction` Lipschitz B&B.
   - Aligned `classify_conservative_verdict` for `MinSeparation > 0` with `ContinuousCollision.cs`'s documented contract: enforce G3 at `NearContactTime` on every `Collision` verdict instead of requiring unpromised `NearContactTime <= t* + 1e-5`.
   - Retained compact `int32` NumPy arrays in `read_g3cd` and O(1)-memory index sampling in `_select_direct_queries` to handle `62.5M` `fast_motion` candidates.
   - Overlap start shift sign correction: the pre-registration text wrote `s0 - 0.15` by typo; because `s0` is the first-contact shift along `+u`, overlapping starts require advancing into `B` at `s0 + 0.15`, which the code used from the first run onward.
2. **Post-independent-review hardening (`8313f329`, full unseen `main` + `stress` rerun from scratch):**
   - `judge_ccd.cpp`: exact power-of-2 normal rescaling (`rescale_normal_pow2`) in `separated_along` and `static_tri_separated` to prevent subnormal underflow, `max(|s|, |e|)` with `64 * DBL_EPSILON` and finite clamping in `outward_interval_coord`, and deterministic `i < j` tie-breaking in BVH `nth_element`.
   - `Program.cs`: strict `--modes` validation, `G3Q1` `kind` (`0`/`1`) validation, and 64-bit overflow-checked triangle index reads.
   - `run_group_b.py`: fixed `time_tol=0` drop in `independent_ccd_positive_sep`, rejected wide positive-sep brackets (`width > 1e-6 -> judge_uncertain`), failed closed (`judge_crash`) on unexpected `true_state` in both classifiers, validated `0 <= toi <= nct <= 1` on `miss + Collision`, enforced every provenance key (including `library_dll_sha256` and non-empty values) in `_dedup_jsonl`, asserted exact driver query-count parity, set `allow_abbrev=False` on all CLI parsers, and rejected `--sweeps-only` + `--queries-only` together.
   - **Post-hoc `MinSeparation = 1e-3` query-balance change (`8313f329` vs `6115b454`):** `8313f329` changed `MinSeparation = 1e-3` query selection from `selected[:n_qms]` (which drew `2 VF / 0 EE` on `clear_hit`) to balanced `400 VF / 600 EE`. Because that dropped the second VF query of each `clear_hit` batch (including `idx=67`, which was `wrong_toi` in `6115b454`, and `idx=91`, filed in `#3526`), Section 5.3 headlines the **first unseen `6115b454` run (`989/1,000` right, `1` `wrong_toi`)** and reports the balanced `8313f329` rerun (`990/1,000`, `0` `wrong_toi`) explicitly as a post-hoc supplement.

---

## 4. Commands

```bash
# Build C# driver and independent C++ candidate engine
dotnet build benchmarks/CollisionThingi/CollisionThingi.csproj -c Release -v minimal
g++ -O3 -std=c++17 -Wall -Wextra -Werror \
    -o benchmarks/CollisionThingi/bin/Release/judge_ccd \
    benchmarks/CollisionThingi/judge_ccd.cpp

# Unit & verdict-path tests (stdlib-only or full venv with numpy/scipy/sympy)
python3 -W default -m unittest benchmarks/CollisionThingi/test_run_group_b.py -v

# Selfcheck (2 canaries + 10 planted errors)
python3 benchmarks/CollisionThingi/run_group_b.py selfcheck

# Plan, fetch (runtime only, outside repo), run (sweeps + queries by default), and summarize
python3 benchmarks/CollisionThingi/run_group_b.py plan    --data-dir <data_dir>
python3 benchmarks/CollisionThingi/run_group_b.py fetch   --data-dir <data_dir> --split main
python3 benchmarks/CollisionThingi/run_group_b.py run     --data-dir <data_dir> --split main
python3 benchmarks/CollisionThingi/run_group_b.py summary --data-dir <data_dir> --splits main
python3 benchmarks/CollisionThingi/run_group_b.py fetch   --data-dir <data_dir> --split stress
python3 benchmarks/CollisionThingi/run_group_b.py run     --data-dir <data_dir> --split stress
python3 benchmarks/CollisionThingi/run_group_b.py summary --data-dir <data_dir> --splits stress
```

---

## 5. Results (Unseen Main: 100 Pairs, `8313f329` / First-Run `6115b454`)

Zero models or pairs were dropped. One pair (`idx=96`, Thingi10K `1064467 × 449906`) timed out in `pair_setup` (`judge_timeout` — the `JUDGE_TIMEOUT_S = 120 s` timer inside `find_exact_contact_shift_along_u -> judge_sweep_exact`: `28.33 s` C++ broad phase + `91.67 s` Python exact phase = `120.00 s`, affecting `4` sweeps / `20` `ms=0` queries / `10` `ms=1e-3` queries) and stays in every denominator below; evaluated-only rates are noted beside each table.

### 5.1 Unseen Main Sweeps (`n = 400`, 100 pairs × 4 motions)

| Mode & Motion | Right | 95% Wilson CI | Missed | False | G3 FP | Wrong TOI | Refused | Timeout | Crash | Judge TO | Median | Slowest |
|---|---:|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| **`MeshSweepCollision` (conservative) — ALL** | **385/400 (96.2%)** | **[93.9%, 97.7%]** | **0** | **0** | **11** | **0** | **0** | **0** | **0** | **4** | **320.8 ms** | **3,537.6 ms** |
| └ `clear_hit` | 99/100 (99.0%) | [94.6%, 99.8%] | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 1 | 859.8 ms | 3,537.6 ms |
| └ `grazing` | 88/100 (88.0%) | [80.2%, 93.0%] | 0 | 0 | 11 | 0 | 0 | 0 | 0 | 1 | 202.9 ms | 1,203.5 ms |
| └ `near_miss` | 99/100 (99.0%) | [94.6%, 99.8%] | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 1 | 237.3 ms | 2,594.9 ms |
| └ `start_touch_or_overlap` | 99/100 (99.0%) | [94.6%, 99.8%] | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 1 | 331.4 ms | 2,232.8 ms |
| **`MeshSweepCollision` (`ExactCertification=true`) — ALL** | **396/400 (99.0%)** | **[97.5%, 99.6%]** | **0** | **0** | **0** | **0** | **0** | **0** | **0** | **4** | **315.8 ms** | **4,989.3 ms** |
| └ `clear_hit` | 99/100 (99.0%) | [94.6%, 99.8%] | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 1 | 1,881.3 ms | 4,989.3 ms |
| └ `grazing` | 99/100 (99.0%) | [94.6%, 99.8%] | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 1 | 212.3 ms | 1,724.5 ms |
| └ `near_miss` | 99/100 (99.0%) | [94.6%, 99.8%] | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 1 | 243.8 ms | 3,217.2 ms |
| └ `start_touch_or_overlap` | 99/100 (99.0%) | [94.6%, 99.8%] | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 1 | 604.9 ms | 4,231.3 ms |

- **Evaluated-only (excluding `idx=96` `judge_timeout`):** conservative `385/396` (`97.2%`, `[95.1%, 98.4%]`) + `11` contract-compliant `g3_fp` (`396/396` G1/G2/G3 compliant); `ExactCertification = true` **`396/396` (`100.0%`, `[99.0%, 100.0%]`)**.
- **Grazing sub-regime breakdown (`n = 99` evaluated):** `exact_hit`: `49/49` right (both); `miss_1e-05`: `25/25` right (both); `miss_1e-07`: conservative `14/25` (`56.0%`) + `11/25` `g3_fp` (because default `RelativeTolerance = 1e-6 > 1e-7`), `ExactCertification = true` **`25/25` (`100.0%`)**.
- **TOI accuracy across all 247 exact hits:** `ExactCertification = true` enclosed the exact algebraic root `t*` in `[TimeLo, TimeHi]` on `247/247` hits with `max(TimeHi - TimeLo) = 5.55e-17` (0.5–1 ULP); conservative had `max(t* - TOI) = 8.35e-7`.

### 5.2 Unseen Main Direct Queries (`MinSeparation = 0`, `n = 2,000`, 400 batches)

| Class & Slice | Right | 95% Wilson CI | Missed | False | G3 FP | Wrong TOI | Refused | Timeout | Crash | Judge TO | Median | Slowest |
|---|---:|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| **`ContinuousCollision` — ALL** | **1,980/2,000 (99.0%)** | **[98.5%, 99.4%]** | **0** | **0** | **0** | **0** | **0** | **0** | **0** | **20** | **0.20 ms** | **36.64 ms** |
| └ `VF` | 792/800 (99.0%) | [98.0%, 99.5%] | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 8 | 7.77 ms | 36.64 ms |
| └ `EE` | 1,188/1,200 (99.0%) | [98.3%, 99.4%] | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 12 | 0.16 ms | 7.98 ms |
| **`ExactContinuousCollision` — ALL** | **1,980/2,000 (99.0%)** | **[98.5%, 99.4%]** | **0** | **0** | **0** | **0** | **0** | **0** | **0** | **20** | **0.09 ms** | **50.89 ms** |
| └ `VF` | 792/800 (99.0%) | [98.0%, 99.5%] | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 8 | 11.21 ms | 50.89 ms |
| └ `EE` | 1,188/1,200 (99.0%) | [98.3%, 99.4%] | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 12 | 0.04 ms | 33.92 ms |

Evaluated-only (`n = 1,980`, `418` hits / `1,562` misses): **`1,980/1,980` (`100.0%`, `[99.8%, 100.0%]`)** for both classes.

### 5.3 Unseen Main Direct Queries (`MinSeparation = 1e-3`, `n = 1,000`, 400 batches)

**Headline (first unseen run `6115b454`, pre-balancing `796 VF / 204 EE`):**

| Class & Slice | Right | 95% Wilson CI | Missed | False | G3 FP | Wrong TOI | Refused | Timeout | Crash | Judge TO | Median | Slowest |
|---|---:|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| **`ContinuousCollision` — ALL (`6115b454` first unseen)** | **989/1,000 (98.9%)** | **[98.0%, 99.4%]** | **0** | **0** | **0** | **1** | **0** | **0** | **0** | **10** | **2.31 ms** | **259.51 ms** |
| └ `VF` | 791/796 (99.4%) | [98.5%, 99.7%] | 0 | 0 | 0 | 1 | 0 | 0 | 0 | 4 | 8.11 ms | 259.51 ms |
| └ `EE` | 198/204 (97.1%) | [93.7%, 98.6%] | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 6 | 1.27 ms | 9.84 ms |
| └ `clear_hit` | 197/200 (98.5%) | [95.7%, 99.5%] | 0 | 0 | 0 | 1 | 0 | 0 | 0 | 2 | 14.74 ms | 259.51 ms |
| └ `grazing` | 297/300 (99.0%) | [97.1%, 99.7%] | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 3 | 1.66 ms | 35.55 ms |
| └ `near_miss` | 297/300 (99.0%) | [97.1%, 99.7%] | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 3 | 1.50 ms | 43.75 ms |
| └ `start_touch_or_overlap` | 198/200 (99.0%) | [96.4%, 99.7%] | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 2 | 7.85 ms | 36.64 ms |

**Post-hoc balanced supplement (`8313f329`, `400 VF / 600 EE` across all 4 motions):**

| Class & Slice | Right | 95% Wilson CI | Missed | False | G3 FP | Wrong TOI | Refused | Timeout | Crash | Judge TO | Median | Slowest |
|---|---:|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| **`ContinuousCollision` — ALL (`8313f329` post-hoc balanced)** | **990/1,000 (99.0%)** | **[98.2%, 99.5%]** | **0** | **0** | **0** | **0** | **0** | **0** | **0** | **10** | **2.75 ms** | **44.35 ms** |
| └ `VF` | 396/400 (99.0%) | [97.5%, 99.6%] | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 4 | 20.26 ms | 44.35 ms |
| └ `EE` | 594/600 (99.0%) | [97.8%, 99.5%] | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 6 | 0.88 ms | 12.42 ms |

- In the first unseen `6115b454` run (`989/990 = 99.9%` evaluated, `[99.4%, 100.0%]`), `clear_hit` drew `2 VF / 0 EE` and surfaced `1` `wrong_toi` (`idx=67`, loose conservative TOI `1.64e-4` after exhausting `MaxTighteningIterations = 1,024`) plus `idx=91` (`159,806` boxes / `259.51 ms`), both filed with a standalone procedural C# reproducer in [#3526](https://github.com/HarmenGrosseDeters/geometry3Sharp/issues/3526) (Section 7.1). The post-hoc `8313f329` VF/EE balancing (`990/990 = 100.0%` evaluated, `519` hits / `471` misses) dropped the second VF query of each `clear_hit` batch and therefore did not re-select `idx=67` or `idx=91`.

---

## 6. Results (Stress Split: 20 Unseen Pairs, `8313f329`)

Separate group testing grazing cubic rotations (`grazing_cubic`), `1e-4` thin parts (`thin_parts`), `50x` fast movement (`fast_motion`), initial contact/piercing (`start_in_contact`), and UTM coordinates `(500,000, 5,600,000, 350)` (`far_utm`).

### 6.1 Stress Sweeps (`n = 100`, 20 pairs × 5 regimes)

**Headline (first pass under the registered `300 s` pair budget, `8313f329`):**

| Mode & Regime | Right | 95% Wilson CI | Missed | False | G3 FP | Wrong TOI | Refused | Timeout | Crash | Judge TO | Median | Slowest |
|---|---:|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| **`MeshSweepCollision` (conservative) — ALL** | **96/100 (96.0%)** | **[90.2%, 98.4%]** | **0** | **0** | **1** | **0** | **0** | **3** | **0** | **0** | **278.4 ms** | **27,986.6 ms** |
| └ `grazing_cubic` | 19/20 (95.0%) | [76.4%, 99.1%] | 0 | 0 | 1 | 0 | 0 | 0 | 0 | 0 | 217.3 ms | 521.6 ms |
| └ `thin_parts` | 20/20 (100.0%) | [83.9%, 100.0%] | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 426.4 ms | 11,620.0 ms |
| └ `fast_motion` | 19/20 (95.0%) | [76.4%, 99.1%] | 0 | 0 | 0 | 0 | 0 | 1 | 0 | 0 | 1,398.0 ms | 27,986.6 ms |
| └ `start_in_contact` | 19/20 (95.0%) | [76.4%, 99.1%] | 0 | 0 | 0 | 0 | 0 | 1 | 0 | 0 | 197.8 ms | 609.4 ms |
| └ `far_utm` | 19/20 (95.0%) | [76.4%, 99.1%] | 0 | 0 | 0 | 0 | 0 | 1 | 0 | 0 | 472.4 ms | 1,334.6 ms |
| **`MeshSweepCollision` (`ExactCertification=true`) — ALL** | **97/100 (97.0%)** | **[91.5%, 99.0%]** | **0** | **0** | **0** | **0** | **0** | **3** | **0** | **0** | **309.4 ms** | **35,033.9 ms** |
| └ `grazing_cubic` | 20/20 (100.0%) | [83.9%, 100.0%] | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 206.7 ms | 501.6 ms |
| └ `thin_parts` | 20/20 (100.0%) | [83.9%, 100.0%] | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 784.1 ms | 15,639.9 ms |
| └ `fast_motion` | 19/20 (95.0%) | [76.4%, 99.1%] | 0 | 0 | 0 | 0 | 0 | 1 | 0 | 0 | 2,966.5 ms | 35,033.9 ms |
| └ `start_in_contact` | 19/20 (95.0%) | [76.4%, 99.1%] | 0 | 0 | 0 | 0 | 0 | 1 | 0 | 0 | 213.6 ms | 663.5 ms |
| └ `far_utm` | 19/20 (95.0%) | [76.4%, 99.1%] | 0 | 0 | 0 | 0 | 0 | 1 | 0 | 0 | 708.7 ms | 2,594.3 ms |

- **Note on `"0` missed hits":** `"missed"` means VF/EE contacts only; `9` resting interpenetrating pairs (`static_piercing`) returned `NoCollision` and are counted as `right` under the VF/EE contract ([#3527](https://github.com/HarmenGrosseDeters/geometry3Sharp/issues/3527)), and `50` overlapping `main` starts are `right` with a late `t > 0` (Section 6.3).
- **Registered `300 s` pair-budget accounting vs fresh-timer diagnostic on `idx=122`:**
  - On the first `8313f329` pass under the registered `300 s` pair budget, `idx=122` `fast_motion` (`#3528`) spent `60 s` conservative + `60 s` exact + `120 s` query selection (`240 s`), exhausting the `300 s` pair timer before `start_in_contact` and `far_utm`, so the harness wrote `timeout` (`pair exceeded 300.0s limit`) for both (`3` timeouts total -> **`96/100`** conservative, **`97/100`** exact; on the earlier `6115b454` run under the same `300 s` limit, `start_in_contact` finished before the budget expired, giving `97/100` conservative and `98/100` exact).
  - **Fresh-timer diagnostic (separate from the headline above):** a follow-up diagnostic run evaluated `idx=122` `start_in_contact` (`touch_apart_0.5`, `right`, `0.5 ms` judge) and `far_utm` (`utm_hit`, `right`, `568.4 ms` judge; sweep `4,465.9 ms` conservative / `7,035.1 ms` exact) under a fresh timer and appended those rows to the local JSONL (where `_dedup_jsonl`'s last-write-wins produced `98/100` conservative `[93.0%, 99.4%]` and `99/100` exact `[94.6%, 99.8%]`, `1` `timeout` on `fast_motion`, `49/49` exact stress hits enclosed with `max(TimeHi - TimeLo) = 1.11e-16` including all `20/20` UTM sweeps, conservative `max(t* - TOI) = 6.86e-8`).

### 6.2 Stress Direct Queries (`MinSeparation = 0`, `n = 1,000`, 100 batches)

**Headline (first pass under the registered `300 s` pair budget, `8313f329`):**

| Class & Slice | Right | 95% Wilson CI | Missed | False | G3 FP | Wrong TOI | Timeout | Judge TO | Median | Slowest |
|---|---:|---|---:|---:|---:|---:|---:|---:|---:|---:|
| **`ContinuousCollision` — ALL** | **969/1,000 (96.9%)** | **[95.6%, 97.8%]** | **0** | **0** | **1** | **0** | **20** | **10** | **0.02 ms** | **36.72 ms** |
| └ `VF` | 484/500 (96.8%) | [94.9%, 98.0%] | 0 | 0 | 1 | 0 | 10 | 5 | 0.02 ms | 36.72 ms |
| └ `EE` | 485/500 (97.0%) | [95.1%, 98.2%] | 0 | 0 | 0 | 0 | 10 | 5 | 0.02 ms | 12.22 ms |
| **`ExactContinuousCollision` — ALL** | **970/1,000 (97.0%)** | **[95.7%, 97.9%]** | **0** | **0** | **0** | **0** | **20** | **10** | **0.02 ms** | **57.29 ms** |
| └ `VF` | 485/500 (97.0%) | [95.1%, 98.2%] | 0 | 0 | 0 | 0 | 10 | 5 | 0.03 ms | 57.29 ms |
| └ `EE` | 485/500 (97.0%) | [95.1%, 98.2%] | 0 | 0 | 0 | 0 | 10 | 5 | 0.02 ms | 32.38 ms |

- All `30` non-`right` exact rows under the registered `300 s` budget come from `idx=122`: `10` `judge_timeout` on `fast_motion` (`select_queries_timeout` at `120 s`) plus `20` `timeout` on `start_in_contact` and `far_utm` (`pair exceeded 300.0s limit`; on `6115b454` under `300 s`, `979/1,000` conservative and `980/1,000` exact).
- **Fresh-timer diagnostic on `idx=122` `start_in_contact` and `far_utm`:** both batches scored `10/10` `right`, giving `989/1,000` (`98.9%`, `[98.0%, 99.4%]`) conservative and `990/1,000` (`99.0%`, `[98.2%, 99.5%]`) exact (`178` hits / `812` misses evaluated; `1` conservative `g3_fp` on `idx=113` `grazing_cubic/cubic_miss_1e-7` `vf_a:5:22`, resolved to `NoCollision` by `ExactContinuousCollision`).

### 6.3 Static `t = 0` Interior Triangle–Triangle Piercing vs VF/EE Contact

| Split & Sub-regime | `n` | Static `t=0` piercing | VF/EE hit | VF/EE hit at `t=0` | Piercing with **no** VF/EE hit | Piercing with **late** VF/EE (`t > 0`) |
|---|---:|---:|---:|---:|---:|---:|
| Main `overlap_rigid` | 25 | 25/25 | 25/25 | **0/25** | 0/25 | **25/25** |
| Main `overlap_rot5` | 25 | 25/25 | 25/25 | **0/25** | 0/25 | **25/25** |
| Main `touch_apart` | 24 | 24/24 | 24/24 | 24/24 | 0/24 | 0/24 |
| Main `touch_tangent` | 25 | 25/25 | 25/25 | 25/25 | 0/25 | 0/25 |
| Stress `static_piercing` | 10 | 9/10 | **0/10** | **0/10** | **9/10** | 0/10 |
| Stress `touch_apart_0.5` | 10 | 10/10 | 10/10 | 10/10 | 0/10 | 0/10 |

(On 1 of 10 `static_piercing` pairs, `idx=123`, shifting `s0 + 0.15` along `u` landed in a concavity without piercing; on all `9/9` verified piercing pairs, both conservative and exact `MeshSweepCollision` returned `NoCollision`.)

---

## 7. Hand-Inspected Anomalies & Filed Issues

Zero missed hits (`0`) and zero G3-violating false hits (`0`) occurred in any evaluated sweep or direct query — where `"missed"` means VF/EE contacts only (`9` resting interpenetrating pairs returned `NoCollision` and are counted as `right` under the VF/EE contract, [#3527](https://github.com/HarmenGrosseDeters/geometry3Sharp/issues/3527), and `50` overlapping `main` starts are `right` with `t > 0`). Every non-`right` row was traced by hand:

1. **`ContinuousCollision.VertexTriangle` with `MinSeparation > 0`: 1M-box `IterationLimit` and loose TOI on tilted thin/needle triangles — filed as [#3526](https://github.com/HarmenGrosseDeters/geometry3Sharp/issues/3526):**
   - Discovered in the first unseen `6115b454` `MinSeparation = 1e-3` direct-query run (`clear_hit` drew `2 VF / 0 EE`):
     - `idx=67` (`479931 × 95812`, `clear_hit/rot10`, `vf_a:2442:9`) is a `43:1` tilted triangle (normal `[-0.685, 0.657, -0.314]`). `ContinuousCollision.VertexTriangle` returned `Collision` after `1,123` iterations (`99` dive + `1,024 = MaxTighteningIterations` exhausted), with `TOI = 0.466704` vs exact `t* = 0.466868` (`t* - TOI = 1.64e-4 > 1e-4`, `NCT - TOI = 6.92e-3`). Exact `d_inf(TOI) = 1.072e-3`, `d_inf(NCT) = 4.25e-4 <= 1e-3` (G2 and G3 hold; documented behavior in `CcdOptions.MaxTighteningIterations`).
     - `idx=91` (`110357 × 472102`, `446:1` needle triangle) took `159,806` boxes (`222–260 ms`) for a single `NoCollision` VF query.
   - Root cause: `CcdSolver.separated_by_normals` omits in-plane triangle edge normals `e_i × n` for `VertexTriangle` (`intersection/ContinuousCollision.cs:512–530`). The standalone procedural C# reproducer in `#3526` hits `IterationLimit` (`1,000,000` boxes, `768–873 ms`) on a clear miss (`min L_inf = 1.054e-3 > 1e-3`).
2. **`MeshSweepCollision` broad-phase quadratic blowup (`idx=122` timeout `> 60 s`, `idx=126` `28.0 s / 35.0 s`, `idx=96` `45.4 s / 49.1 s`) — filed as [#3528](https://github.com/HarmenGrosseDeters/geometry3Sharp/issues/3528):**
   - `idx=122` (`37415 × 145502`, `13,340 × 7,706` faces) `fast_motion` (`50x`) exceeded the `60 s` sweep limit in both modes (and `120 s` query-candidate selection), exhausting the `300 s` pair timer on `start_in_contact` and `far_utm`.
   - `idx=126` (`1437919 × 288609`, `4,900 × 7,944` faces) `fast_motion` emitted `62.5M` candidates (`28.0 s` conservative / `35.0 s` exact).
   - `idx=96` (`1064467 × 449906`, `12,497 × 13,228` faces, flat plates with `p99` edge lengths `0.23` and `0.34`) timed out in `pair_setup` (`JUDGE_TIMEOUT_S = 120 s`: `28.33 s` C++ broad phase + `91.67 s` Python exact phase); tested standalone on a normal `1.21x` rigid translation, `MeshSweepCollision` emitted `72.7M` candidates (`45.4 s` conservative / `49.1 s` exact, both returning exact `t* = 0.3743984481586003`).
   - Root cause: default `SubSteps = 4` (hard cap `64`) plus primitive-index job order instead of earliest-substep-first traversal. The procedural sphere reproducer in `#3528` reaches `116.6M` candidates (`53.2 s`) at `11,532` triangles per sphere (`SubSteps = 64` reduces this to `22.2M` / `13.4 s`).
3. **Static `t = 0` interior triangle–triangle piercing (`9/9` stationary piercing → `NoCollision`, `50/50` moving overlap → late `t > 0`) — filed as [#3527](https://github.com/HarmenGrosseDeters/geometry3Sharp/issues/3527):**
   - Contract-compliant for VF/EE CCD, but undocumented on `MeshSweepCollision` and lacking an opt-in `CheckInitialOverlap` option.
4. **Conservative G3 false positives on `1e-7` grazing misses (`11/25` main + `1/10` stress):**
   - Expected when `gap = 1e-7 < RelativeTolerance = 1e-6`; every single case satisfied G3 (`g3_ok = True`), and `ExactCertification = true` resolved `12/12` (`100%`) to `NoCollision` with minimal median overhead (`212.3 ms` vs `202.9 ms` on main `grazing`).

### Wasted-time accounting (Rule 10 of `docs/internal/qa/benchmark-rules.md`)

- **Main (`100` pairs):** 1 pair (`idx=96`, `120.0 s` `JUDGE_TIMEOUT_S` in `pair_setup`, `91.67 s` remaining in Python phase) out of `758.1 s` recorded sweep + query + timeout time (`12.1%` on Python phase / `15.8%` on full `120 s` — well below the 20% threshold).
- **Stress (`20` pairs):** 1 pair (`idx=122`, `fast_motion` `60 s` conservative + `60 s` exact + `120 s` query selection = `240 s`) out of `717.1 s` recorded sweep + query + timeout time (`33.5%`, dominated by the single `idx=122` `50x` fast-motion timeout documented in `#3528`).

---

## 8. Pilot Reference (Excluded from Unseen Results)

Pilot (`idx 0..9`, 10 pairs, local pre-push commit `e67333c7` prior to `6115b454` on GitHub, `library_commit = df09b5ad`, `harness_sha256 = 7cd9941e4ebb...`) — kept strictly separate from unseen `main` and `stress`:

- Sweeps (`n = 40`): conservative `39/40` (`97.5%`, `1` `g3_fp` on `grazing`, `0` missed, med `371.9 ms`, max `3,166.6 ms`); exact `40/40` (`100.0%`, `0` missed/false, med `349.7 ms`, max `5,616.9 ms`).
- Direct queries `ms = 0` (`n = 200`): `ContinuousCollision` `199/200` (`1` `g3_fp`), `ExactContinuousCollision` `200/200` (`100.0%`).
- Direct queries `ms = 1e-3` (`n = 100`): `ContinuousCollision` `100/100` (`100.0%`, med `1.27 ms`, max `28.67 ms`).

---

## 9. Weakest Point

1. **In the library:** Broad-phase scaling of `MeshSweepCollision` at default `SubSteps = 4` under fast motion (`50x`) or wide-triangle overlaps (`#3528`, exceeding `20 s` / `60 s` at ~11k–13k triangles per mesh), and `ContinuousCollision.VertexTriangle` box explosion / tightening-budget exhaustion on tilted thin/needle triangles with `MinSeparation > 0` (`#3526`).
2. **In the measurement:** `1` of `100` main pairs (`idx=96`) timed out in `pair_setup` (`JUDGE_TIMEOUT_S = 120 s`, leaving 99 evaluated main pairs), `1` of `20` stress pairs (`idx=122`) timed out in `fast_motion` (`> 60 s` sweeps and `> 120 s` query selection, exhausting the `300 s` pair budget before `start_in_contact` and `far_utm`), and only `MinSeparation = 0` and `1e-3` (no `SelfSweep` mode and no `> 20k`-triangle meshes) were measured.
