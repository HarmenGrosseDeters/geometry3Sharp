# HoleFillThingi — Real-Data Hole Filling Benchmark (#3423, G2)

Real-data success rates, shape accuracy, and runtimes for six hole-filling entry points in `geometry3Sharp` on unseen Thingi10K meshes, judged by an independent exact geometry and shape oracle.

Tracking issue and pre-registration: [#3423](https://github.com/HarmenGrosseDeters/geometry3Sharp/issues/3423).

---

## 1. Fillers Under Test & Verdicts

Each filler runs in its own subprocess on a fresh `DMesh3` copy of the holed mesh (`TargetEdgeLength = meanLoopEdge` for `SmoothedHoleFill` and `AutoHoleFill`, since their `2.5` default is arbitrary model units; `BiharmonicHoleFill` defaults `TargetEdgeLength = 0` = mean loop edge):

1. **`minimal`**: `MinimalHoleFill` (`CheckFill = true`, defaults)
2. **`liepa`**: `LiepaHoleFill` (`CheckFill = true`, `AvoidMeshIntersections = true`, `MaxLoopVertices = 500`, defaults)
3. **`smoothed`**: `SmoothedHoleFill` (`KeepSurroundings = true` [default], `TargetEdgeLength = meanLoopEdge`)
4. **`smoothed_rf`**: `SmoothedHoleFill` (`ConstrainToHoleInterior = true`, `RefineAndFair = true`, `TargetEdgeLength = meanLoopEdge`)
5. **`biharmonic`**: `BiharmonicHoleFill` (`TargetEdgeLength = 0`, `CheckFill = true`, `MaxFillTriangles = 4096`, defaults)
6. **`auto`**: `AutoHoleFill` (`TargetEdgeLength = meanLoopEdge`, defaults; records `UsedFill`)

### Verdicts (All Failures & `not_judged` Stay in the Denominator)

- **`right`**: `Apply() == true`, closed/manifold/consistently oriented (target loop closed on `natural_stress`), surroundings intact where promised, `0` new exact triangle–triangle self-intersections involving fill/changed triangles, `0` degenerate zero-area fill triangles (`area <= 1e-12 * D_model^2`), AND shape passes (`hd_hole <= 0.50`, `0.10 <= A_fill / A_removed <= 4.0`, `V_filled > 0` when `V_orig > 0`, no unprovoked seam fold `> 175°`).
- **`refused`**: `Apply() == false` with verified bit-exact rollback to `M_holed`.
- **`wrong_topology`**: `Apply() == true` with open boundary, non-manifold edge, bowtie vertex, inverted edge orientation, non-finite coordinate, or unauthorized modification of surroundings; OR `Apply() == false` that failed to roll back cleanly.
- **`wrong_self_intersection`**: `Apply() == true`, topologically valid, exact tri–tri intersection involving any fill/changed triangle.
- **`wrong_degenerate`**: `Apply() == true`, topologically valid & intersection-free, contains zero-area/degenerate fill triangles (`area <= 1e-12 * D_model^2`).
- **`wrong_shape`**: `Apply() == true`, topologically valid & intersection-free & non-degenerate, fails shape bounds (`hd_hole > 0.50`, `A_fill / A_removed` outside `[0.10, 4.0]`, volume inversion, or unprovoked `> 175°` seam fold).
- **`timeout` / `crash` / `not_judged`**: exceeded `60 s` filler / `300 s` model timeout, unhandled exception/crash, or unjudged (`120 s` judge limit, load failure, or no valid open loop after load — kept in denominator as its own class).

---

## 2. Independent Judge, Selfcheck & Mutation Verification

The judge shares zero code with `geometry3Sharp` and uses zero GPL/LGPL libraries or external Python packages:

1. **`run_holefill.py` (pure Python stdlib):** deterministic BFS topological-disk hole punching on raw `(V, F)` (`G3HF` binary), natural simple boundary-loop extraction, provenance enforcement, and verdict classification.
2. **`judge_holefill.cpp` (own C++17, Boost-1.0):** independent topology analysis (edge counts, orientation consistency, vertex-star bowtie walk, exact coordinate-key rollback & surroundings diff), BVH + power-of-2-rescaled filtered **exact multi-precision integer (`BigInt` + IEEE-754 `frexp` dyadic exponent) `orient2d`/`orient3d` triangle–triangle intersection engine** (disjoint crossings, edge-sharing coplanar folds, vertex-sharing crossings), exact point-to-triangle BVH symmetric sampled Hausdorff distance (`16` barycentric samples per triangle, Ericson §5.1.5 Voronoi distance), centroid-shifted divergence-theorem signed volume, and seam/inner dihedrals.
3. **`selfcheck` (run automatically before every `run`):**
   - C++ exact predicate selftest (`selftest_predicates`).
   - **Canary (6/6 fillers):** procedural unit icosphere (`1,280` tris) with a `24`-tri cap hole; all 6 fillers pass as `right` (`hd_hole = 0.0014–0.0207`).
   - **13 planted wrong results** routed end-to-end through `judge_holefill` + `classify_holefill_verdict`: open hole (`P01`), non-manifold duplicate (`P02`), flipped triangle (`P03`), bowtie vertex (`P04`), failed rollback (`P05`), piercing SI (`P06`), coplanar fold SI (`P07`), vertex-sharing SI (`P08`), zero-area needle (`P09`), spike shape blow-up (`P10`), wrinkled area blow-up (`P11`), unprovoked `179.3°` seam fold (`P12`), and `NaN` vertex (`P13`).
4. **Unit & verdict-path tests (`test_run_holefill.py`):** `7/7` passed in bare Python 3 stdlib (`2.2 s`, including full `selfcheck`, degenerate `point_tri_dist2` guards, fail-closed missing-key checks, resume provenance mismatch rejection, and `--help` formatting).
5. **Hand-applied mutants (`18/18` killed, `0` survived):** `M01` unknown filler, `M02` broken rollback accepted, `M03` non-finite ignored, `M04` open output ignored, `M05` non-manifold ignored, `M06` orientation mismatch ignored, `M07` bowtie ignored, `M08` surroundings contract ignored, `M09` exact SI ignored, `M10` zero-area degenerate ignored, `M11` `hd_hole` threshold ignored, `M12` area ratio ignored, `M13` volume inversion ignored, `M14` seam fold ignored, `M15` `_CaseTimeout(Exception)` caught by `except Exception`, `M16` mixed provenance ignored, `M17` empty provenance ignored, `M18` `is_git_dirty` fails open.

---

## 3. Provenance & Sample

All pilot (`10` models, `idx 0..9`), unseen `main` (`100` models, `idx 10..109`), and `natural_stress` (`20` models, `idx 110..129`) rows ran on one clean committed tree (`0b1bbb0e`, `dirty = false`, single verified provenance tuple across every JSONL log). The complete per-hole result rows (dataset IDs, verdicts, provenance hashes, timings, and scalar metrics — zero geometry and zero local paths) are published in [`results/`](results/) (`holefill_pilot.jsonl`, `holefill_main.jsonl`, `holefill_natural_stress.jsonl`) so every table below can be recounted directly.

Two post-measurement hardening commits updated `run_holefill.py` and `judge_holefill.cpp` (`--help` `%`-escaping, zero-denominator guards in `point_tri_dist2`, resume mixed-provenance refusal, fail-closed missing-key checks, paginated `Link` header fetching in `_ensure_metadata` with a strict `10,000`-entry check, and including `minimal` / `auto` in `must_keep_surroundings`). These changes update `harness_sha256` and `judge_cpp_sha256` on `HEAD` without changing any of the `780` recorded `0b1bbb0e` verdicts (`0/780` `right` rows had `missing_holed_tris > 0`, no measured mesh had zero-length edges in `R`/`P`, every JSON key was emitted, and `plan` from a clean empty folder produces the byte-identical `models_plan.csv`), so no rerun was needed:

| Field | Value |
|---|---|
| Measurement commit | `0b1bbb0ec405a3eb798a6c4620c669d1905e10a8` |
| Library commit | `6aaeb3c4f15a` (master `0771d22c`, zero library changes in PR) |
| `harness_sha256` (`run_holefill.py`) | `e1e3cefd3438a5d0d2762864bdf7b6f27a780f92c04953a67562dc4db861cbeb` |
| `driver_sha256` (`Program.cs`) | `902c1ce5624e51bab45d8e1e370de50ded25fd0f6b3b5662623e4e1eed66c6e8` |
| `judge_cpp_sha256` (`judge_holefill.cpp`) | `780918467727b916049c4155ebb75884f93549d835840470e64b2da3485066f3` |
| `library_dll_sha256` (`geometry3Sharp.dll`) | `1e191e50b99d8f992606561271004944d79bfbf4a0c084e07906968397c0e69e` |
| Seed & pools | `SEED_HOLEFILL = 2026122401`, `DEV_EXCLUDED_IDS` excluded; `main` from `3,470` clean closed single-component Thingi10K models (`200..30,000` faces, `0` SI, `0` degen); `natural_stress` from `83` manifold oriented `0`-SI models with `num_boundary_edges >= 3` (`50..30,000` faces) |
| Face counts | Pilot: 10 models (`506..18,628`, med `3,227`) · Main: 100 models (`208..27,392`, med `2,227`) · Natural stress: 20 models (`165..21,361`, med `2,833`) |
| Enforced time limits | `60 s` per filler, `120 s` per judge invocation, `300 s` per model |
| Published per-row logs | `benchmarks/HoleFillThingi/results/holefill_pilot.jsonl` (`60` rows), `holefill_main.jsonl` (`600` rows), `holefill_natural_stress.jsonl` (`120` rows) |

---

## 4. Commands

```bash
# Recount all published tables directly from the committed per-hole rows
python3 benchmarks/HoleFillThingi/run_holefill.py summary \
    --data-dir benchmarks/HoleFillThingi/results --splits pilot main natural_stress

# Build C# driver and independent C++17 exact judge
dotnet build benchmarks/HoleFillThingi/HoleFillThingi.csproj -c Release -v minimal
g++ -O3 -std=c++17 -Wall -Wextra -Werror \
    -o benchmarks/HoleFillThingi/bin/Release/judge_holefill \
    benchmarks/HoleFillThingi/judge_holefill.cpp

# Unit tests & selfcheck (pure Python 3 stdlib, no external Python packages)
python3 -W default -m unittest benchmarks/HoleFillThingi/test_run_holefill.py -v
python3 benchmarks/HoleFillThingi/run_holefill.py selfcheck

# Plan from a clean empty folder, fetch (outside repo), run, and summarize
python3 benchmarks/HoleFillThingi/run_holefill.py plan    --data-dir <data_dir>
python3 benchmarks/HoleFillThingi/run_holefill.py fetch   --data-dir <data_dir> --split main
python3 benchmarks/HoleFillThingi/run_holefill.py run     --data-dir <data_dir> --split main
python3 benchmarks/HoleFillThingi/run_holefill.py summary --data-dir <data_dir> --splits main
python3 benchmarks/HoleFillThingi/run_holefill.py fetch   --data-dir <data_dir> --split natural_stress
python3 benchmarks/HoleFillThingi/run_holefill.py run     --data-dir <data_dir> --split natural_stress
python3 benchmarks/HoleFillThingi/run_holefill.py summary --data-dir <data_dir> --splits natural_stress
```

---

## 5. Results — Unseen Main (`100` Models, `600` Filler Runs, `0b1bbb0e`)

Zero models dropped (`0` timeouts, `0` crashes, `0` `not_judged`, `0%` wasted time, `0` runs `> 20 s`). Stratified across `small` (`33` models, ~20 tris), `medium` (`34` models, ~100 tris), and `large` (`33` models, ~350 tris, `<= 15%` of faces).

| Filler | Right | 95% Wilson CI | Refused | Wrong Topo | Wrong SI | Wrong Degen | Wrong Shape | Timeout | Crash | Not Judged | Median ms | Slowest ms | Median `hd_hole` |
|---|---:|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| **`minimal`** | **44/100 (44.0%)** | [34.7%, 53.8%] | 55 | 0 | 0 | 0 | 1 | 0 | 0 | 0 | 62.9 | 422.5 | 0.0155 |
| **`liepa`** | **93/100 (93.0%)** | [86.3%, 96.6%] | 6 | 0 | 0 | 0 | 1 | 0 | 0 | 0 | 69.3 | 2,278.2 | 0.0317 |
| **`smoothed`** | **93/100 (93.0%)** | [86.3%, 96.6%] | 6 | 0 | 0 | 0 | 1 | 0 | 0 | 0 | 338.4 | 12,269.3 | 0.0397 |
| **`smoothed_rf`** | **93/100 (93.0%)** | [86.3%, 96.6%] | 6 | 0 | 0 | 0 | 1 | 0 | 0 | 0 | 366.9 | 12,806.1 | 0.0275 |
| **`biharmonic`** | **42/100 (42.0%)** | [32.8%, 51.8%] | 57 | 0 | 0 | 0 | 1 | 0 | 0 | 0 | 59.2 | 415.2 | **0.0117** |
| **`auto`** | **93/100 (93.0%)** | [86.3%, 96.6%] | 6 | 0 | 0 | 0 | 1 | 0 | 0 | 0 | 82.5 | 4,990.9 | 0.0317 |

- **By hole-size stratum (`small` / `medium` / `large`):**
  - `liepa`, `smoothed`, `smoothed_rf`, `auto`: `33/33` small, `31/34` medium, `29/33` large.
  - `minimal`: `26/33` small, `9/34` medium, `9/33` large (all `55` refusals: `"the fill intersects the mesh"`).
  - `biharmonic`: `23/33` small, `14/34` medium, `5/33` large (`56` refusals: `"the fill is degenerate, intersects the mesh, or folds over the loop"`, `1` refusal: `"remeshed patch exceeded MaxFillTriangles"`).
- **Internal mode diagnostics (among `right` fills):**
  - `auto` `UsedFill`: `44` `minimal`, `49` `liepa`, `0` `smoothed` (every hole refused by `liepa` was also refused by `smoothed`!).
  - `smoothed` `SurroundingsRemeshed`: `0/93`.
  - `smoothed_rf` `RefinedAndFaired`: `40/93` (improving median `hd_hole` from `0.0397` to `0.0275` over plain `smoothed`).
- **Shape metrics across `right` fills:** `0` slivers (`alt < 1e-6 * lmax`) across all 6 fillers; `biharmonic` achieved the best shape fidelity when it succeeded (`med hd_hole = 0.0117`, `med vol_delta_hole = 0.0003`, `area_ratio ∈ [0.45, 1.10]`), followed by `minimal` (`0.0155`), `smoothed_rf` (`0.0275`), `liepa` / `auto` (`0.0317`), and `smoothed` (`0.0397`).
- **Shape gate strictness (`hd_hole <= 0.50`):** The `hd_hole <= 0.50` threshold (relative to the hole loop diagonal) is a coarse outlier filter rather than a tight surface-accuracy bar — for example, a flat cap across a hemisphere would pass — and `natural_stress` holes have no ground-truth surface, so shape there is judged only by the unprovoked seam-fold check (`<= 175°`). On `main`, **`63/458` (`13.8%`)** of `right` fills have `hd_hole > 0.10` (`minimal` `4/44` [`9.1%`], `liepa` `12/93` [`12.9%`], `smoothed` `17/93` [`18.3%`], `smoothed_rf` `12/93` [`12.9%`], `biharmonic` `4/42` [`9.5%`], `auto` `14/93` [`15.1%`]), `9/458` (`2.0%`) exceed `0.20`, and the largest `hd_hole` among `right` fills is `0.3373`.
- **Slowest calls (`main`):** `idx=14` (`215990`, `loop=274`) `smoothed_rf` `12,806 ms` / `smoothed` `12,269 ms`; `idx=74` (`76755`, `loop=132`) `auto` `4,991 ms` (refused); `idx=98` (`135674`, `loop=130`) `smoothed` `4,537 ms`; `idx=80` (`1382601`, `loop=151`) `auto` `4,305 ms` (refused).

---

## 6. Results — Natural-Hole Stress Split (`20` Models, `120` Runs, `0b1bbb0e`)

Of the 20 models whose Thingi10K metadata reported `num_boundary_edges >= 3`, `11` `.stl` files had zero-gap duplicate vertices that `StandardMeshReader.ReadMergedMesh` welded completely closed (`0` boundary edges after load), so they are reported as **`not_judged`** and kept in the denominator below. Among the `9` models with genuine open boundary loops after load:

| Filler | Right (all 20) | 95% Wilson CI (all 20) | Right (9 open) | 95% Wilson CI (9 open) | Refused | Wrong Degen | Not Judged | Median ms | Slowest ms |
|---|---:|---|---:|---|---:|---:|---:|---:|---:|
| **`minimal`** | 5/20 (25.0%) | [11.2%, 46.9%] | 5/9 (55.6%) | [26.7%, 81.1%] | 3 | **1** | 11 | 28.8 | 151.0 |
| **`liepa`** | 8/20 (40.0%) | [21.9%, 61.3%] | 8/9 (88.9%) | [56.5%, 98.0%] | 0 | **1** | 11 | 24.0 | 328.0 |
| **`smoothed`** | 8/20 (40.0%) | [21.9%, 61.3%] | 8/9 (88.9%) | [56.5%, 98.0%] | 1 | 0 | 11 | 75.2 | 7,688.4 |
| **`smoothed_rf`** | 8/20 (40.0%) | [21.9%, 61.3%] | 8/9 (88.9%) | [56.5%, 98.0%] | 0 | **1** | 11 | 70.1 | 4,894.7 |
| **`biharmonic`** | 5/20 (25.0%) | [11.2%, 46.9%] | 5/9 (55.6%) | [26.7%, 81.1%] | 3 | **1** | 11 | 37.3 | 515.1 |
| **`auto`** | 8/20 (40.0%) | [21.9%, 61.3%] | 8/9 (88.9%) | [56.5%, 98.0%] | 0 | **1** | 11 | 35.1 | 561.6 |

---

## 7. Causes, Hand-Traced Defects & Filed Issues

1. **Degenerate fill triangles returned with `Apply() == true` (`#3789`, library quality weakness):**
   - **`natural_stress` `idx=116` (Thingi10K `53241`, `d_model = 51.60`, `1e-12 * diag^2 = 2.663e-9`):** 4-vertex narrow slit (`waist = 4.0e-6`, `length = 0.125`). Five fillers (`minimal`, `liepa`, `smoothed_rf`, `biharmonic`, `auto`) returned `Apply() == true` picking the short diagonal, producing two degenerate triangles (`2.08e-9` and `5.68e-10`) that fail `MeshRobustRepair.NotCleanReason` even though the alternate diagonal yields clean areas `4.02e-8` and `4.13e-8`, while `smoothed` spent `7,688 ms` on this 4-vertex slit before refusing.
   - **`pilot` `idx=2` (Thingi10K `55963`, `d_model = 147.03`, `1e-12 * diag^2 = 2.162e-8`):** `LiepaHoleFill` (and `AutoHoleFill` via `LiepaHoleFill`) accepted a collinear straight-edge needle triangle (`area = 2.194e-9`, `altitude / max_edge = 6.17e-8 > ThinTolerance = 1e-8`).
   - Filed as [#3789](https://github.com/HarmenGrosseDeters/geometry3Sharp/issues/3789) with a standalone 18-triangle procedural C# reproducer that has a clean diagonal on its 4 loop vertices yet receives a degenerate diagonal today.
2. **Missing protrusion cap (`main` `idx=43`, Thingi10K `472150`, inherent hole-filling limit):**
   - The seeded 100-triangle hole removed an entire protruding finger of bounding-box diagonal `11.12 = 2.48 * D_hole` connected by a narrow neck (`D_hole = 4.48`). All 6 fillers produced clean, smooth, intersection-free caps across the neck (`hd_hole = 1.83–1.89`, `area_ratio = 0.16–0.17`); no surface-only hole filler can reconstruct a missing 2.5× protrusion. Kept in the denominator as `wrong_shape` per pre-registration.
3. **Clean refusals on curved/thin-walled holes (`6/100` for `liepa`/`smoothed`/`auto`, `55/100` for `minimal`, `57/100` for `biharmonic`):**
   - All refusals rolled back bit-identically (`0` rollback corruptions, `0` silent self-intersections). Cross-tabulation on `main`: `37` holes refused by `minimal` and `biharmonic` succeeded under `liepa`; `14` holes where even `minimal` succeeded were refused by `biharmonic` (C^1 overshoot/remesh triggering `CheckFill`); `12` holes refused by `minimal` succeeded under `biharmonic`; `6` complex thin-walled holes (`111046`, `1601406`, `53750`, `76755`, `1382601`, `58069`) were refused cleanly by all 6 fillers.

---

## 8. Pilot Reference (`idx 0..9`, Excluded from Unseen Counts)

Pilot ran on the same commit `0b1bbb0e` (`57.4 s` total, `0` timeouts/crashes/`not_judged`): `minimal` `6/10` (`4` ref), `liepa` `9/10` (`1` `wrong_degenerate` on `55963`, `#3789`), `smoothed` `10/10`, `smoothed_rf` `10/10`, `biharmonic` `4/10` (`6` ref), `auto` `9/10` (`1` `wrong_degenerate` on `55963`).

---

## 9. Weakest Point

1. **In the library:** All six hole fillers can return `Apply() == true` with degenerate triangles (`area <= 1e-12 * diag^2`, failing `NotCleanReason`) on narrow slits even when a clean diagonal exists (`#3789`), and `BiharmonicHoleFill` refuses `57/100` real holes (vs `6/100` for `LiepaHoleFill`) despite having the best shape accuracy (`med hd_hole = 0.0117`) when it succeeds.
2. **In the measurement:** `hd_hole <= 0.50` is a loose shape gate (`13.8%` of `right` fills on `main` exceed `0.10`, and `natural_stress` has no ground-truth surface so only seam folds are judged); `11/20` `natural_stress` models had their metadata-reported open STL seams welded closed by `StandardMeshReader.ReadMergedMesh`, leaving only `9` genuinely open natural-hole models; `main` tested single punched disk holes (`<= 350` tris) on clean closed models up to `30,000` faces (not multi-hole meshes, bowties, or `> 30k`-face meshes).
