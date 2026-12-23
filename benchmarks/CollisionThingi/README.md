# CollisionThingi — Group B Real-Data Benchmark (#3423)

Real-data success rates for `MeshSweepCollision` (conservative and `ExactCertification = true`), `ContinuousCollision` (`MinSeparation = 0` and `MinSeparation = 1e-3`), and `ExactContinuousCollision` (`MinSeparation = 0`) on random unseen Thingi10K mesh pairs, judged by an independent exact/bounded algebraic oracle.

Tracking issue and pre-registration: [#3423](https://github.com/HarmenGrosseDeters/geometry3Sharp/issues/3423).

---

## 1. Scope, Contracts & Verdicts

Each operation is judged strictly against its documented contract (`intersection/ContinuousCollision.cs`, `intersection/ExactContinuousCollision.cs`, `spatial/MeshSweepCollision.cs`):

- **Conservative (`MeshSweepCollision`, `ContinuousCollision`):**
  - `missed_hit`: ground truth is `hit`, library returns `NoCollision` (worst error — counted separately).
  - `false_hit`: ground truth is `miss`, library returns `Collision` whose witness violates G3 (`d_inf(NearContactTime) > MinSeparation + 2 * ErrorBound + ToleranceReached`) or returns `IterationLimit` without proving separation.
  - `false_hit_within_g3` (`g3_fp`): ground truth is `miss`, library returns `Collision` whose witness satisfies G3 (documented conservative false positive).
  - `wrong_toi`: ground truth is `hit`, library returns `Collision`/`IterationLimit` with `TimeOfImpact > t*`, `TimeOfImpact` out of `[0, 1]`, `NearContactTime < TimeOfImpact`, `NearContactTime` violating G3, or `t* - TimeOfImpact > 1e-4` without a G3-near contact near `TimeOfImpact`.
  - `refused` / `timeout` / `crash` / `judge_timeout`: `InvalidInput`, wall-clock limit exceeded, non-zero exit/exception, or judge time budget exceeded. Empty/degenerate/uncertain cases never count as `right`.
- **Exact (`MeshSweepCollision(ExactCertification = true)`, `ExactContinuousCollision`):**
  - `missed_hit`: true `hit`, library returns `NoCollision`.
  - `false_hit`: true `miss`, library returns `Collision` (zero false positives permitted).
  - `wrong_toi`: true `hit`, library returns `Collision` with `TimeLo > t*`, `TimeHi < t*`, or `TimeHi - TimeLo > 2 * ulp(t*)`.
- **Static `t = 0` interior piercing (diagnostic):** recorded separately against exact static triangle–triangle intersection (`exact_static_tri_tri_intersect`) because VF/EE CCD only tests vertex–face and edge–edge contacts.

### Enforced Time Limits

| Limit | Constant | Value |
|---|---|---:|
| Per sweep (`MeshSweepCollision` per mode) | `SWEEP_TIMEOUT_S` | `60 s` |
| Per direct-query batch (`ContinuousCollision` / `ExactContinuousCollision`) | `QUERY_BATCH_TIMEOUT_S` | `60 s` |
| Per independent judge invocation (`judge_ccd` / Python exact judge) | `JUDGE_TIMEOUT_S` | `120 s` |
| Per pair wall-clock budget (all motions + queries) | `PAIR_TIMEOUT_S` | `300 s` |

---

## 2. Independent Judge, Selfcheck & Mutation Verification

The judge shares zero code with `geometry3Sharp` collision or predicate classes:

1. **`judge_ccd.cpp` (C++17, own code):** independent BVH + `K_FINE = 64` fine temporal substeps + 4-level sound outward-rounded dyadic bisection (`1/1024`) + exact static triangle–triangle candidate search (`G3CD v2` binary protocol).
2. **`run_group_b.py` (Python + NumPy/SciPy/SymPy, BSD-3-Clause):**
   - `MinSeparation = 0`: exact `Fraction` integer-polynomial coplanarity + SymPy `CRootOf` / Sturm real-root isolation + exact rational/algebraic barycentric inclusion (`exact_ccd_zero_sep`). Sampling never proves a miss.
   - `MinSeparation = 1e-3`: sound 1D exact-`Fraction` Lipschitz branch-and-bound + exact-`Fraction` LP vertex enumeration (`independent_ccd_positive_sep`). Sampling never proves a miss.
3. **`selfcheck` (`12/12` passed, run automatically at the start of every `run`):**
   - 2 known canaries (exact dyadic VF hit `t* = 1/4`; irreducible cubic VF hit `8t^3 - t^2 - 9t + 3 = 0`, `t* ≈ 0.341315838`) + 10 planted errors (missed hits, false hits, G3 violations, wrong TOIs, positive-separation errors, and exact bracket errors).
4. **Unit & verdict-path tests (`test_run_group_b.py`):**
   - Bare stdlib: `15 passed, 2 skipped` (`python3 -W default -m unittest benchmarks/CollisionThingi/test_run_group_b.py`).
   - Full dependencies: `17/17 passed` (including `12/12` `selfcheck`).
5. **Hand-applied verdict & judge mutation check (`22/22` killed, `0` survived):**
   - Conservative verdict path: `M01` uncertain→right, `M02` invalid→right, `M03` missed hit→right, `M04` `IterationLimit` skips G2, `M05` skips `[0, 1]` range check, `M06` strict G2 allows late TOI, `M07` `NCT < TOI` ignored, `M08` `NCT` G3 check on hit ignored, `M09` loose TOI allows unjustified gap, `M10` miss G3 check flipped.
   - Exact verdict path: `M11` uncertain→right, `M12` invalid→right, `M13` missed hit→right, `M14` `TimeLo > t*` ignored, `M15` `TimeHi < t*` ignored, `M16` `2 * ulp` width relaxed, `M17` false hit→right.
   - G3, positive-sep & provenance guards: `M18` G3 distance bound always true, `M19` sweep G3 ignores earliest NCT match, `M20` positive-sep budget exhaustion returns miss, `M21` dirty-tree guard disabled, `M22` mixed-hash summary rejection disabled.

---

## 3. Provenance & Post-Pilot Changes

All unseen `main` (`100` pairs, `idx 10..109`) and `stress` (`20` pairs, `idx 110..129`) rows were produced on **one clean committed tree** (`dirty = false`, verified single provenance hash across all 5 JSONL files; documentation added in a subsequent docs-only commit without modifying any harness, driver, or judge code):

| Field | Value |
|---|---|
| Measurement commit | `6115b454b5021693d219afef180ea43614ec08bf` |
| Library commit | `df09b5ad272f3e0448f033cd60f29ffd33407acf` |
| `harness_sha256` (`run_group_b.py`) | `8e5db30fb603405ae942d3f9e5fe7cbc21f77d3989853f76b6890ddcffb696b6` |
| `driver_sha256` (`Program.cs`) | `493591ca4975e0b83d83a000768b7ada9fda84da135c68244e47c0d055810604` |
| `judge_cpp_sha256` (`judge_ccd.cpp`) | `a9a599ae3f75e362bdd2647d23d7ef5c38ef5dbf50ac65abb07d2ce0e08bb1be` |
| `library_dll_sha256` (`geometry3Sharp.dll`) | `3fbd8f43772f01b3675f75c59f96f456cdafa6c35b7393c9657c31a297baa17e` |
| Machine & toolchain | Local Linux VM, 4-core Intel Xeon @ 2.00 GHz, .NET SDK 10.0.115, g++ 13.3.0, Python 3.12.16 |
| Sample seed & eligibility | `SEED_GROUP_B = 2026122301`, Thingi10K `10..20,000` faces, `DEV_EXCLUDED_IDS` removed, disjoint splits |
| Sample face counts | Pilot: 10 pairs (20 models, 36–17,940 faces, med 1,996) · Main: 100 pairs (200 models, 28–19,308 faces, med 2,188) · Stress: 20 pairs (40 models, 16–18,978 faces, med 2,679) |

### Post-pilot judge & harness changes (pilot `idx 0..9` excluded from main results)

Recorded in the `#3423` Pilot Addendum prior to unseen evaluation:

1. Upgraded `judge_ccd.cpp` to `K_FINE = 64` fine buckets + 4-level sound exact-dyadic bisection (`1/1024`) + exact `--max-substep` cutoff; replaced 3D positive-separation subdivision with sound 1D exact-`Fraction` Lipschitz B&B.
2. Aligned `classify_conservative_verdict` for `MinSeparation > 0` with `ContinuousCollision.cs`'s documented contract: enforce G3 at `NearContactTime` on every `Collision` verdict instead of requiring unpromised `NearContactTime <= t* + 1e-5`.
3. Fixed high-candidate memory usage (`62.5M` pairs in `fast_motion`) by retaining compact `int32` NumPy arrays in `read_g3cd` and using O(1)-memory index sampling in `_select_direct_queries` (`6115b454`), then ran both `main` and `stress` cleanly from scratch.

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

# Plan, fetch (runtime only, outside repo), run, and summarize
python3 benchmarks/CollisionThingi/run_group_b.py plan    --data /path/to/data_group_b
python3 benchmarks/CollisionThingi/run_group_b.py fetch   --data /path/to/data_group_b --split main
python3 benchmarks/CollisionThingi/run_group_b.py run     --data /path/to/data_group_b --split main --sweeps --queries
python3 benchmarks/CollisionThingi/run_group_b.py summary --data /path/to/data_group_b --split main
python3 benchmarks/CollisionThingi/run_group_b.py fetch   --data /path/to/data_group_b --split stress
python3 benchmarks/CollisionThingi/run_group_b.py run     --data /path/to/data_group_b --split stress --sweeps --queries
python3 benchmarks/CollisionThingi/run_group_b.py summary --data /path/to/data_group_b --split stress
```

---

## 5. Results (Unseen Main: 100 Pairs, `6115b454`)

Zero models or pairs were dropped. One pair (`idx=96`, Thingi10K `1064467 × 449906`) timed out in `pair_setup` (`judge_timeout`, `4` sweeps / `20` `ms=0` queries / `10` `ms=1e-3` queries) and stays in every denominator below; evaluated-only rates are noted beside each table.

### 5.1 Unseen Main Sweeps (`n = 400`, 100 pairs × 4 motions)

| Mode & Motion | Right | 95% Wilson CI | Missed | False | G3 FP | Wrong TOI | Refused | Timeout | Crash | Judge TO | Median | Slowest |
|---|---:|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| **`MeshSweepCollision` (conservative) — ALL** | **385/400 (96.2%)** | **[93.9%, 97.7%]** | **0** | **0** | **11** | **0** | **0** | **0** | **0** | **4** | **309.6 ms** | **3,392.3 ms** |
| └ `clear_hit` | 99/100 (99.0%) | [94.6%, 99.8%] | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 1 | 807.8 ms | 3,392.3 ms |
| └ `grazing` | 88/100 (88.0%) | [80.2%, 93.0%] | 0 | 0 | 11 | 0 | 0 | 0 | 0 | 1 | 193.5 ms | 1,061.5 ms |
| └ `near_miss` | 99/100 (99.0%) | [94.6%, 99.8%] | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 1 | 225.7 ms | 2,822.8 ms |
| └ `start_touch_or_overlap` | 99/100 (99.0%) | [94.6%, 99.8%] | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 1 | 336.7 ms | 2,303.5 ms |
| **`MeshSweepCollision` (`ExactCertification=true`) — ALL** | **396/400 (99.0%)** | **[97.5%, 99.6%]** | **0** | **0** | **0** | **0** | **0** | **0** | **0** | **4** | **321.1 ms** | **4,877.0 ms** |
| └ `clear_hit` | 99/100 (99.0%) | [94.6%, 99.8%] | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 1 | 1,820.1 ms | 4,877.0 ms |
| └ `grazing` | 99/100 (99.0%) | [94.6%, 99.8%] | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 1 | 209.0 ms | 1,680.8 ms |
| └ `near_miss` | 99/100 (99.0%) | [94.6%, 99.8%] | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 1 | 236.8 ms | 3,418.1 ms |
| └ `start_touch_or_overlap` | 99/100 (99.0%) | [94.6%, 99.8%] | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 1 | 550.4 ms | 4,264.2 ms |

- **Evaluated-only (excluding `idx=96` `judge_timeout`):** conservative `385/396` (`97.2%`, `[95.1%, 98.4%]`) + `11` contract-compliant `g3_fp` (`396/396` G1/G2/G3 compliant); `ExactCertification = true` **`396/396` (`100.0%`, `[99.0%, 100.0%]`)**.
- **Grazing sub-regime breakdown (`n = 99` evaluated):** `exact_hit`: `49/49` right (both); `miss_1e-05`: `25/25` right (both); `miss_1e-07`: conservative `14/25` (`56.0%`) + `11/25` `g3_fp` (because default `RelativeTolerance = 1e-6 > 1e-7`), `ExactCertification = true` **`25/25` (`100.0%`)**.
- **TOI accuracy across all 247 exact hits:** `ExactCertification = true` enclosed `t*` in `[TimeLo, TimeHi]` on `247/247` hits with `max(TimeHi - TimeLo) = 5.55e-17` (0.5–1 ULP); conservative had `max(t* - TOI) = 8.35e-7`.

### 5.2 Unseen Main Direct Queries (`MinSeparation = 0`, `n = 2,000`, 400 batches)

| Class & Slice | Right | 95% Wilson CI | Missed | False | G3 FP | Wrong TOI | Refused | Timeout | Crash | Judge TO | Median | Slowest |
|---|---:|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| **`ContinuousCollision` — ALL** | **1,980/2,000 (99.0%)** | **[98.5%, 99.4%]** | **0** | **0** | **0** | **0** | **0** | **0** | **0** | **20** | **0.19 ms** | **41.73 ms** |
| └ `VF` | 792/800 (99.0%) | [98.0%, 99.5%] | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 8 | 7.46 ms | 41.73 ms |
| └ `EE` | 1,188/1,200 (99.0%) | [98.3%, 99.4%] | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 12 | 0.15 ms | 8.00 ms |
| **`ExactContinuousCollision` — ALL** | **1,980/2,000 (99.0%)** | **[98.5%, 99.4%]** | **0** | **0** | **0** | **0** | **0** | **0** | **0** | **20** | **0.09 ms** | **53.47 ms** |
| └ `VF` | 792/800 (99.0%) | [98.0%, 99.5%] | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 8 | 11.05 ms | 53.47 ms |
| └ `EE` | 1,188/1,200 (99.0%) | [98.3%, 99.4%] | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 12 | 0.04 ms | 36.53 ms |

Evaluated-only (`n = 1,980`, `425` hits / `1,555` misses): **`1,980/1,980` (`100.0%`, `[99.8%, 100.0%]`)** for both classes.

### 5.3 Unseen Main Direct Queries (`MinSeparation = 1e-3`, `n = 1,000`, 400 batches)

| Class & Slice | Right | 95% Wilson CI | Missed | False | G3 FP | Wrong TOI | Refused | Timeout | Crash | Judge TO | Median | Slowest |
|---|---:|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| **`ContinuousCollision` — ALL** | **989/1,000 (98.9%)** | **[98.0%, 99.4%]** | **0** | **0** | **0** | **1** | **0** | **0** | **0** | **10** | **2.31 ms** | **259.51 ms** |
| └ `VF` | 791/796 (99.4%) | [98.5%, 99.7%] | 0 | 0 | 0 | 1 | 0 | 0 | 0 | 4 | 8.11 ms | 259.51 ms |
| └ `EE` | 198/204 (97.1%) | [93.7%, 98.6%] | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 6 | 1.27 ms | 9.84 ms |
| └ `clear_hit` | 197/200 (98.5%) | [95.7%, 99.5%] | 0 | 0 | 0 | 1 | 0 | 0 | 0 | 2 | 14.74 ms | 259.51 ms |
| └ `grazing` | 297/300 (99.0%) | [97.1%, 99.7%] | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 3 | 1.66 ms | 35.55 ms |
| └ `near_miss` | 297/300 (99.0%) | [97.1%, 99.7%] | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 3 | 1.50 ms | 43.75 ms |
| └ `start_touch_or_overlap` | 198/200 (99.0%) | [96.4%, 99.7%] | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 2 | 7.85 ms | 36.64 ms |

Evaluated-only (`n = 990`, `558` hits / `432` misses): **`989/990` (`99.9%`, `[99.4%, 100.0%]`)**, `0` missed hits, `0` false hits, `1` loose conservative TOI (`idx=67`, traced in Section 7.1).

---

## 6. Results (Stress Split: 20 Unseen Pairs, `6115b454`)

Separate group testing grazing cubic rotations (`grazing_cubic`), `1e-4` thin parts (`thin_parts`), `50x` fast movement (`fast_motion`), initial contact/piercing (`start_in_contact`), and UTM coordinates `(500,000, 5,600,000, 350)` (`far_utm`).

### 6.1 Stress Sweeps (`n = 100`, 20 pairs × 5 regimes)

| Mode & Regime | Right | 95% Wilson CI | Missed | False | G3 FP | Wrong TOI | Refused | Timeout | Crash | Judge TO | Median | Slowest |
|---|---:|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| **`MeshSweepCollision` (conservative) — ALL** | **97/100 (97.0%)** | **[91.5%, 99.0%]** | **0** | **0** | **1** | **0** | **0** | **1** | **0** | **1** | **259.7 ms** | **27,448.1 ms** |
| └ `grazing_cubic` | 19/20 (95.0%) | [76.4%, 99.1%] | 0 | 0 | 1 | 0 | 0 | 0 | 0 | 0 | 207.2 ms | 501.8 ms |
| └ `thin_parts` | 20/20 (100.0%) | [83.9%, 100.0%] | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 454.9 ms | 11,118.3 ms |
| └ `fast_motion` | 19/20 (95.0%) | [76.4%, 99.1%] | 0 | 0 | 0 | 0 | 0 | 1 | 0 | 0 | 1,401.6 ms | 27,448.1 ms |
| └ `start_in_contact` | 20/20 (100.0%) | [83.9%, 100.0%] | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 189.8 ms | 651.2 ms |
| └ `far_utm` | 19/20 (95.0%) | [76.4%, 99.1%] | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 1 | 480.4 ms | 1,242.5 ms |
| **`MeshSweepCollision` (`ExactCertification=true`) — ALL** | **98/100 (98.0%)** | **[93.0%, 99.4%]** | **0** | **0** | **0** | **0** | **0** | **2** | **0** | **0** | **305.8 ms** | **32,147.3 ms** |
| └ `grazing_cubic` | 20/20 (100.0%) | [83.9%, 100.0%] | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 209.0 ms | 583.1 ms |
| └ `thin_parts` | 20/20 (100.0%) | [83.9%, 100.0%] | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 755.4 ms | 14,938.1 ms |
| └ `fast_motion` | 19/20 (95.0%) | [76.4%, 99.1%] | 0 | 0 | 0 | 0 | 0 | 1 | 0 | 0 | 2,899.1 ms | 32,147.3 ms |
| └ `start_in_contact` | 20/20 (100.0%) | [83.9%, 100.0%] | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 190.9 ms | 594.1 ms |
| └ `far_utm` | 19/20 (95.0%) | [76.4%, 99.1%] | 0 | 0 | 0 | 0 | 0 | 1 | 0 | 0 | 640.2 ms | 2,648.1 ms |

- **Evaluated-only (`n = 98`):** conservative `97/98` (`99.0%`, `[94.4%, 99.8%]`) + `1` `g3_fp` (`idx=113`, `grazing_cubic/cubic_miss_1e-7`); `ExactCertification = true` **`98/98` (`100.0%`, `[96.2%, 100.0%]`)** with `max(TimeHi - TimeLo) = 1.11e-16` across all 48 exact stress hits (including UTM coordinates `5.6e6`).

### 6.2 Stress Direct Queries (`MinSeparation = 0`, `n = 1,000`, 100 batches)

| Class | Right | 95% Wilson CI | Missed | False | G3 FP | Wrong TOI | Timeout | Judge TO | Median | Slowest |
|---|---:|---|---:|---:|---:|---:|---:|---:|---:|---:|
| **`ContinuousCollision`** | **979/1,000 (97.9%)** | **[96.8%, 98.6%]** | **0** | **0** | **1** | **0** | **10** | **10** | **0.02 ms** | **26.39 ms** |
| **`ExactContinuousCollision`** | **980/1,000 (98.0%)** | **[96.9%, 98.7%]** | **0** | **0** | **0** | **0** | **10** | **10** | **0.02 ms** | **42.52 ms** |

All `20` non-`right` exact rows come from the single pair `idx=122` (`fast_motion` `select_queries_timeout` + `far_utm` `300 s` pair cap cascade); the 1 conservative `g3_fp` is `idx=113` `grazing_cubic/cubic_miss_1e-7` `vf_a:5:22`, resolved cleanly to `NoCollision` by `ExactContinuousCollision`. Evaluated-only (`n = 980`): `ExactContinuousCollision` **`980/980` (`100.0%`, `[99.6%, 100.0%]`)**.

### 6.3 Static `t = 0` Interior Triangle–Triangle Piercing vs VF/EE Contact

| Split & Sub-regime | `n` | Static `t=0` piercing | VF/EE hit | VF/EE hit at `t=0` | Piercing with **no** VF/EE hit | Piercing with **late** VF/EE (`t > 0`) |
|---|---:|---:|---:|---:|---:|---:|
| Main `overlap_rigid` | 25 | 25/25 | 25/25 | **0/25** | 0/25 | **25/25** |
| Main `overlap_rot5` | 25 | 25/25 | 25/25 | **0/25** | 0/25 | **25/25** |
| Main `touch_apart` | 24 | 24/24 | 24/24 | 24/24 | 0/24 | 0/24 |
| Main `touch_tangent` | 25 | 25/25 | 25/25 | 25/25 | 0/25 | 0/25 |
| Stress `static_piercing` | 10 | 9/10 | **0/10** | **0/10** | **9/10** | 0/10 |
| Stress `touch_apart_0.5` | 10 | 10/10 | 10/10 | 10/10 | 0/10 | 0/10 |

(On 1 of 10 `static_piercing` pairs, `idx=123`, shifting `0.25` along `u` landed in a concavity without piercing; on all `9/9` verified piercing pairs, both conservative and exact `MeshSweepCollision` returned `NoCollision`.)

---

## 7. Hand-Inspected Anomalies & Filed Issues

Zero missed hits (`0`) and zero G3-violating false hits (`0`) occurred in any evaluated sweep or direct query. Every non-`right` row was traced by hand:

1. **Loose conservative TOI on `MinSeparation = 1e-3` (`idx=67`, `479931 × 95812`, `clear_hit/rot10`, `vf_a:2442:9`) + needle-triangle box explosion (`idx=91`, `110357 × 472102`, `259.5 ms`) — filed as [#3526](https://github.com/HarmenGrosseDeters/geometry3Sharp/issues/3526):**
   - `idx=67` is a `43:1` tilted triangle (normal `[-0.685, 0.657, -0.314]`). `ContinuousCollision.VertexTriangle` returned `Collision` after `1,123` iterations (`99` dive + `1,024 = MaxTighteningIterations` exhausted), with `TOI = 0.466704` vs exact `t* = 0.466868` (`t* - TOI = 1.64e-4 > 1e-4`, `NCT - TOI = 6.92e-3`). Exact `d_inf(TOI) = 1.072e-3`, `d_inf(NCT) = 4.25e-4 <= 1e-3` (G2 and G3 hold; documented behavior in `CcdOptions.MaxTighteningIterations`).
   - `idx=91` (`446:1` needle triangle) took `159,806` boxes (`222–260 ms`) for a single `NoCollision` VF query. Root cause: `CcdSolver.separated_by_normals` omits in-plane triangle edge normals `e_i × n` for `VertexTriangle` (`intersection/ContinuousCollision.cs:512–530`). Procedural reproducer in `#3526` hits `IterationLimit` (`1,000,000` boxes, `873 ms`) on a clear miss (`min L_inf = 1.054e-3 > 1e-3`).
2. **`MeshSweepCollision` broad-phase quadratic blowup (`idx=122` timeout `> 60 s`, `idx=126` `27.4 s / 32.1 s`, `idx=96` `45.4 s / 49.1 s`) — filed as [#3528](https://github.com/HarmenGrosseDeters/geometry3Sharp/issues/3528):**
   - `idx=122` (`37415 × 145502`, `13,340 × 7,706` faces) `fast_motion` (`50x`) exceeded the `60 s` sweep limit in both modes and exhausted the `300 s` pair budget (cascading to `far_utm`; tested standalone, `idx=122 far_utm` succeeds in `4.61 s` conservative / `6.47 s` exact with exact `t* = 0.375`).
   - `idx=126` (`1437919 × 288609`, `4,900 × 7,944` faces) `fast_motion` emitted `62.5M` candidates (`27.4 s` / `32.1 s`).
   - `idx=96` (`1064467 × 449906`, `12,497 × 13,228` faces, flat plates with `p99` edge lengths `0.23` and `0.34`) timed out in `pair_setup` (`100.44 s` judge timeout); tested standalone on a normal `1.21x` rigid translation, `MeshSweepCollision` emitted `72.7M` candidates (`45.4 s` conservative / `49.1 s` exact, both returning exact `t* = 0.3743984481586003`).
   - Root cause: default `SubSteps = 4` (hard cap `64`) plus primitive-index job order instead of earliest-substep-first traversal. Procedural reproducer in `#3528` reaches `116.6M` candidates (`53.2 s`) at `11,532` triangles per sphere (`SubSteps = 64` reduces this to `22.2M` / `13.4 s`).
3. **Static `t = 0` interior triangle–triangle piercing (`9/9` stationary piercing → `NoCollision`, `50/50` moving overlap → late `t > 0`) — filed as [#3527](https://github.com/HarmenGrosseDeters/geometry3Sharp/issues/3527):**
   - Contract-compliant for VF/EE CCD, but undocumented on `MeshSweepCollision` and lacking an opt-in `CheckInitialOverlap` option.
4. **Conservative G3 false positives on `1e-7` grazing misses (`11/25` main + `1/10` stress):**
   - Expected when `gap = 1e-7 < RelativeTolerance = 1e-6`; every single case satisfied G3 (`g3_ok = True`), and `ExactCertification = true` resolved `12/12` (`100%`) to `NoCollision` with minimal median overhead (`209.0 ms` vs `193.5 ms` on main `grazing`).

### Wasted-time accounting (Rule 10 of `docs/qa/benchmark-rules.md`)

- **Main (`100` pairs):** 1 pair (`idx=96`, ~`100.4 s` setup timeout) out of ~`1,050 s` total sweep + query wall time (~`9.5%`, below the 20% threshold).
- **Stress (`20` pairs):** 1 pair (`idx=122`, `fast_motion` `60 s` conservative + `60 s` exact + `120 s` query selection + `far_utm` pair-cap cascade ≈ `300 s`) out of ~`750 s` total (~`40%`, dominated by the single `idx=122` `50x` fast-motion timeout documented in `#3528`).

---

## 8. Pilot Reference (Excluded from Unseen Results)

Pilot (`idx 0..9`, 10 pairs, commit `e67333c7`, `library_commit = df09b5ad`, `harness_sha256 = 7cd9941e4ebb...`) — kept strictly separate from unseen `main` and `stress`:

- Sweeps (`n = 40`): conservative `39/40` (`97.5%`, `1` `g3_fp` on `grazing`, `0` missed, med `371.9 ms`, max `3,166.6 ms`); exact `40/40` (`100.0%`, `0` missed/false, med `349.7 ms`, max `5,616.9 ms`).
- Direct queries `ms = 0` (`n = 200`): `ContinuousCollision` `199/200` (`1` `g3_fp`), `ExactContinuousCollision` `200/200` (`100.0%`).
- Direct queries `ms = 1e-3` (`n = 100`): `ContinuousCollision` `100/100` (`100.0%`, med `1.27 ms`, max `28.67 ms`).

---

## 9. Weakest Point

1. **In the library:** Broad-phase scaling of `MeshSweepCollision` at default `SubSteps = 4` under fast motion (`50x`) or wide-triangle overlaps (`#3528`, exceeding 20 s / 60 s at ~11k–13k triangles per mesh), and `ContinuousCollision.VertexTriangle` box explosion / tightening-budget exhaustion on tilted thin/needle triangles with `MinSeparation > 0` (`#3526`).
2. **In the measurement:** `1` of `100` main pairs (`idx=96`) timed out in `pair_setup` (judge timeout, leaving 99 evaluated main pairs), `1` of `20` stress pairs (`idx=122`) timed out in `fast_motion` and starved `far_utm` of the `300 s` pair budget, and only `MinSeparation = 0` and `1e-3` (no `SelfSweep` mode and no `> 20k`-triangle meshes) were measured.
