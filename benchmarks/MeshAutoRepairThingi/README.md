# MeshAutoRepairThingi

Independent real-data benchmark for `gs.MeshAutoRepair` on unseen broken Thingi10K models (tracking issue [#3423](https://github.com/HarmenGrosseDeters/geometry3Sharp/issues/3423), G2).

## Overview & Modes Measured

Each broken Thingi10K mesh is loaded once via `StandardMeshReader.ReadMergedMesh` (standard user entry point), optionally transformed for the coordinate/scale stress split, exported as raw IEEE-754 float64/int32 binary (`G3AR`), and repaired on a fresh `DMesh3` copy under three configurations:

1. `default` — `new MeshAutoRepair(mesh)` with library defaults (`ToleranceMode = Relative`, `PostRepairCleanup = false`, `HoleFillMode = Minimal`, `CutOrientationSeams = true`, `ErosionIterations = 5`, `RemoveMode = None`).
2. `cleanup` — `PostRepairCleanup = true`, `HoleFillMode = Minimal`.
3. `cleanup_liepa` — `PostRepairCleanup = true`, `HoleFillMode = Liepa`.

No mesh files, geometry, or local paths are committed.

## Sampling & Exclusion of Development Sets

- **Pool:** Thingi10K models (`geometry_data.csv`, `input_summary.csv`, `raw_files.tsv`) with `20 <= num_faces <= 30,000` and at least one Thingi10K defect flag `FALSE` (`Closed`, `Edge manifold`, `Vertex manifold`, `No degenerate faces`, `No duplicated faces`, `PWN`).
- **Disjoint from development sets:** All `860` IDs from `benchmarks/MeshRepairBenchmark/fetch_data.py` default (`seed=42/7`) and holdout (`seed=2026/2027`) sets are excluded prior to sampling (`1,818` eligible unseen broken models remain).
- **Seed & splits (`SEED_AUTOREPAIR = 2026122402`, deterministic SplitMix64 shuffle of sorted eligible IDs):**
  - `pilot`: `10` unseen broken models (`idx 0..9`, kept separate from unseen tables).
  - `main`: `100` unseen broken models (`idx 10..109`), stratified across the 6 defect flags (`20` `Closed == FALSE` + `16` each of `Edge manifold`, `Vertex manifold`, `No degenerate faces`, `No duplicated faces`, `PWN == FALSE`).
  - `stress`: `20` additional unseen broken models (`idx 110..129`): `10` translated to synthetic UTM coordinates `+(500000, 5712043.5, 0)` (`utm`) and `10` uniformly scaled by `1e-4` (`tiny`).

## Independent Judge (Zero `geometry3Sharp` Code, Zero GPL)

`Program.cs` only loads/transforms meshes and invokes `MeshAutoRepair.Apply()`. Every verdict is computed by the independent C++17 Boost-1.0 binary (`judge_autorepair.cpp`) and pure Python 3 stdlib harness (`run_autorepair.py`):

- **Topology:** Coordinate finiteness, index validity, boundary edges, non-manifold edges, bowtie vertices (independent vertex-star face-fan walk), inconsistent orientation seams, duplicate triangles, and outer inverted closed components (vertex-shifted signed volume plus exact solid-angle containment against all other components so legitimate hollow cavities pass while inverted outer shells fail).
- **Degeneracy:** `area <= 1e-12 * D_out^2`.
- **Exact self-intersections:** BVH + power-of-2-rescaled exact dyadic `BigInt` `orient2d`/`orient3d` triangle–triangle intersection test (disjoint, shared-vertex, shared-edge, and coplanar overlaps). Because `MeshAutoRepair` documents that pre-existing self-intersections are not removed, introducing *new* self-intersections (`out_exact_si_pairs > in_exact_si_pairs`) is classified as `wrong_self_intersection`; absolute zero-SI clean-solid rates (`right` and `out_exact_si_pairs == 0`) are reported alongside `right`.
- **Shape fidelity:**
  - Directed BVH point-to-triangle Hausdorff distance (vertices + 7 barycentric samples/tri): `hd_in_to_out_rel <= 0.02` (catches erosion, lost parts, and filled cavities) and `hd_out_to_in_rel <= max(0.02, 0.55 * in_max_bdr_comp_diag / in_diag)` (catches wild/ballooned fills while allowing flat fills across genuine input holes).
  - Exact solid-angle generalized winding number IoU (`wn_iou`, Van Oosterom & Strackee 1983 / Jacobson et al. 2013) over `1,024` deterministic SplitMix64 points (`512` uniform in union box + `512` near-surface offsets, `|w_in| > 0.5` vs `w_out > 0.5`): `wn_iou >= 0.90` whenever the input has `<= 5%` inconsistent edges and `>= 20` interior samples.
- **Verdict priority (all failures stay in denominator, `not_judged` is its own class):**
  `timeout` (`60 s` driver limit) > `crash` > `not_judged` (load/judge failure, `120 s` judge limit, missing or malformed judge key, empty input) > `refused` (`Apply() == false`) > `wrong_empty` > `open_unrepaired` (`out_boundary_edges > 0`) > `wrong_topology` > `wrong_degenerate` > `not_judged` (exact SI capped) > `wrong_self_intersection` > `not_judged` (non-finite shape metrics) > `wrong_shape` > `right`.

## Provenance

All pilot (`30` rows), unseen `main` (`300` rows), and `stress` (`60` rows) measurements ran locally on one clean commit based on `master` `0771d22c91c80a82c1bb369d8b9a28dbaf85cfb5`:

- `master_commit_measured`: `0771d22c91c80a82c1bb369d8b9a28dbaf85cfb5`
- `library_commit`: `b7548c83282c7b0f14a5d8e86978d45474913c5a` (branch commit adding the harness on top of `master` `0771d22c`)
- `harness_sha256`: `43c0103e3a8595827b11c23a386156bfeef5824c1040bbab32f13d5c90d6b977`
- `driver_sha256`: `3fff671ddebbd2bb159458cdaa20639d317e7d04a5c7a95c658dc77fb4e2aa86`
- `judge_cpp_sha256`: `31db946c58f63b940c957724cfaa8e98bc6fe9e1e5a95666cfaafe17f88137e1`
- `library_dll_sha256`: `1e191e50b99d8f992606561271004944d79bfbf4a0c084e07906968397c0e69e`
- **Published per-model result rows (zero geometry, zero local paths):** [`results/rows_pilot.jsonl`](results/rows_pilot.jsonl) (`30` rows), [`results/rows_main.jsonl`](results/rows_main.jsonl) (`300` rows), [`results/rows_stress.jsonl`](results/rows_stress.jsonl) (`60` rows) — every table below recounts directly via `run_autorepair.py report`.

Subsequent hardening commits guarded duplicate-vertex triangles in `tri_tri_improper_intersect`, enforced strict bool/int type checks in `classify_autorepair_verdict`, checked negative counts in `ReadG3ar`, tracked judge-phase wall-clock timeouts and resume splits, and added paginated Hugging Face `Link`-header fetching (`10,000`-entry check) so `plan` draws the identical `cases_autorepair.jsonl` from a clean empty folder. After merging `origin/master` (`9ca7df4d`, post-`f30fc4b1` mesh-repair merge batch), re-running the full `10`-model (`30`-run) `pilot` split against `9ca7df4d` produced **`0/30` verdict diffs and `0/30` detail diffs** (`selfcheck` `15/15` + `3/3` canary OK), so no full sample rerun was needed.

## Selfcheck, Canary & Mutants

- `selfcheck` passes C++ predicate/solid-angle/hollow-cavity selftest, `3/3` canary modes (4×4-subdivided broken unit cube repaired to exact `V = 1.0`, `hd_in_to_out_rel = 6.4e-17`, `wn_iou = 0.9936`, `0` SI), and `15/15` planted checks (`P01`–`P15`) through the real `judge_autorepair` binary and `classify_autorepair_verdict` (including hollow-cavity valid control `P14` and open balloon fill `P15`).
- Bare-stdlib unit tests (`python3 -W default -m unittest benchmarks/MeshAutoRepairThingi/test_run_autorepair.py -v`): `8/8` passed (`1.19 s`, zero warnings, including empty-folder Thingi10K `Link`-header pagination and `10,000`-entry count guard).
- Hand-applied mutants on `run_autorepair.py`: `18/18` killed, `0` survived (`M01`–`M18`).

## Results (`b7548c83`)

Zero models dropped (`0` timeouts, `0` crashes, `0` `not_judged`, `0` `open_unrepaired`, `0` runs `> 20 s`).

### Pilot (`10` Models, `30` Runs — Excluded from Unseen Tables)

- `default`: `3/10` (`30.0%`, `[10.8%, 60.3%]`), `5` `wrong_degenerate`, `2` `wrong_self_intersection` (`med 155.5 ms`, `max 828.7 ms`).
- `cleanup`: `7/10` (`70.0%`, `[39.7%, 89.2%]`), `2` `wrong_degenerate`, `1` `wrong_self_intersection` (`med 253.6 ms`, `max 1,139.8 ms`).
- `cleanup_liepa`: `7/10` (`70.0%`, `[39.7%, 89.2%]`), `2` `wrong_degenerate`, `1` `wrong_self_intersection` (`med 242.0 ms`, `max 1,522.0 ms`).
- No harness or judge changes were made after the pilot.

### Unseen Main (`100` Models, `300` Runs)

| Mode | Right | 95% Wilson CI | Clean 0-SI | Open | W.Topo | W.Degen | W.SI | W.Shape | W.Empty | Ref | TO | Crash | NJ | Med ms | Slowest ms | Med `hd_sym` | Med `wn_iou` |
|---|---:|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| `default` | **25/100 (25.0%)** | [17.5%, 34.3%] | 20/100 (20.0%) | 0 | 4 | 57 | 14 | 0 | 0 | 0 | 0 | 0 | 0 | 400.4 | 1,736.9 | 0.0000 | 1.0000 |
| `cleanup` | **60/100 (60.0%)** | [50.2%, 69.1%] | 49/100 (49.0%) | 0 | 1 | 23 | 15 | 1 | 0 | 0 | 0 | 0 | 0 | 514.9 | 2,314.0 | 0.0000 | 1.0000 |
| `cleanup_liepa` | **62/100 (62.0%)** | [52.2%, 70.9%] | 51/100 (51.0%) | 0 | 1 | 23 | 13 | 1 | 0 | 0 | 0 | 0 | 0 | 546.2 | 2,403.4 | 0.0000 | 1.0000 |

**Loaded-with-defect subset** (`83/100` models that still had topology or degeneracy defects after `StandardMeshReader.ReadMergedMesh` vertex welding):
- `default`: **`8/83` (`9.6%`, `[5.0%, 17.9%]`)**
- `cleanup`: **`43/83` (`51.8%`, `[41.2%, 62.2%]`)**
- `cleanup_liepa`: **`45/83` (`54.2%`, `[43.6%, 64.5%]`)**

**Slowest unseen runs (`0/300` over `20 s`):**
- `idx=27` (`61320`, `5,081 -> 6,652` tris): `2,403.4 ms` (`cleanup_liepa`), `2,314.0 ms` (`cleanup`), `1,736.9 ms` (`default`).
- `idx=107` (`40357`, `28,206 -> 28,156` tris): `1,916.3 ms` (`cleanup_liepa`, `right`), `1,706.2 ms` (`cleanup`, `right`).
- `idx=34` (`130049`, `21,486 -> 21,178` tris): `1,819.7 ms` (`cleanup_liepa`), `1,817.1 ms` (`cleanup`).

### Coordinate & Scale Stress (`20` Unseen Models: `10` UTM + `10` Tiny, `60` Runs)

| Mode | Right | 95% Wilson CI | Clean 0-SI | UTM Right | Tiny Right | W.Degen | W.SI | Med ms | Slowest ms |
|---|---:|---|---:|---:|---:|---:|---:|---:|---:|
| `default` | **8/20 (40.0%)** | [21.9%, 61.3%] | 5/20 (25.0%) | 2/10 | 6/10 | 9 | 3 | 426.4 | 1,351.8 |
| `cleanup` | **14/20 (70.0%)** | [48.1%, 85.5%] | 8/20 (40.0%) | 6/10 | 8/10 | 3 | 3 | 583.2 | 1,814.7 |
| `cleanup_liepa` | **14/20 (70.0%)** | [48.1%, 85.5%] | 8/20 (40.0%) | 6/10 | 8/10 | 3 | 3 | 563.0 | 2,197.8 |

`ToleranceMode = Relative` handled both synthetic UTM coordinates (`+(500000, 5712043.5, 0)`) and `1e-4` scaling with `0` timeouts, `0` crashes, `0` `open_unrepaired`, and `0` `wrong_shape`.

## Causes & Filed Defect Issues

1. **Permanent zero-area triangles on staggered crease T-junctions & slits (`23/100` `wrong_degenerate` in `cleanup`/`cleanup_liepa`, of which `16/100` had `0` input degenerates) — filed as [#3809](https://github.com/HarmenGrosseDeters/geometry3Sharp/issues/3809):**
   - `MergeCoincidentEdges` cannot stitch staggered T-junction vertices along a shared edge, so hole filling creates exact zero-area triangles (`area == 0`) along the crease (`132427`, `71692`, `130049`, `131020`), and `MeshPostRepairCleanup` cannot flip them across a 90-degree crease or collapse them within `MaxCollapseDisplacement`. Reproduced on a 14-triangle procedural box (`CreaseTJunctionBox`) across all three modes.
2. **Default `Minimal` hole fill (`CheckFill = false`) creates self-intersections on clean `0`-SI open meshes — filed as [#3810](https://github.com/HarmenGrosseDeters/geometry3Sharp/issues/3810):**
   - On clean `0`-SI non-convex open models Thingi10K `40010` (`0 -> 46` `default`, `0 -> 15` `cleanup`, `0 -> 0` `cleanup_liepa`) and `40011` (`0 -> 123` `default`, `0 -> 16` `cleanup`, `0 -> 0` `cleanup_liepa`), `MinimalHoleFill` bridges across concavities; `HoleFillMode = Liepa` eliminates `2/2` cleanly. Reproduced on a 22-triangle procedural C-prism (`IndentedOpenBox`).
3. **Default `PostRepairCleanup = false` leaves duplicates and pre-existing degenerates (`default` `25%` vs `cleanup` `60%`):**
   - Without `PostRepairCleanup = true`, `default` leaves `3` duplicate-triangle outputs (`388629`, `72213`, `388630`) and `57` degenerate-triangle outputs (`42` pre-existing, `15` newly created). Enabling `PostRepairCleanup = true` removes all duplicate triangles and resolves `34/57` degenerate outputs.
4. **In-place bowtie disconnection converts topological vertex contacts into coincident-vertex geometric self-intersections (`pilot` `40892` `0 -> 12`, `stress` `108313` `0 -> 63`):**
   - `DisconnectAllBowties()` duplicates bowtie vertices at identical coordinates, so two closed shells that previously shared a vertex ID now touch at a coincident point with distinct vertex IDs (flagged by both `judge_autorepair` and `MeshRepairMetrics.SelfIntersections`).
5. **Heavily self-intersecting fragment soup (`main` `idx=27`, `61320`, `26,413 -> 69,715` SIs, `1,285 -> 46` components):**
   - One small `8`-triangle component (`vol = -0.00213`) remained negatively oriented inside the dense self-intersecting region where winding number varies across faces.
6. **Partially-flipped multi-patch input (`main` `idx=50`, `75959`, `wrong_shape`, `wn_iou = 0.2643`):**
   - Input had `208` inconsistent orientation edges (`1.68% <= 5%` threshold) partitioning the solid into oppositely-oriented patches whose raw input solid angles partially canceled (`in_vol = -1.72e4` vs `out_vol = +6.41e4`, while `hd_in_to_out_rel = 0.0000`, `hd_out_to_in_rel = 0.0004`). Kept in the denominator as a documented judge limitation on partially-inverted inputs.

## Weakest Point

- **Library weakest point:** `MeshAutoRepair` succeeds cleanly on only `25%` (`[17.5%, 34.3%]`) with default settings (`9.6%` on models still broken after load) and `60%–62%` (`[50.2%, 70.9%]`) even with `PostRepairCleanup = true` and `Liepa`, primarily because staggered crease T-junctions and slits produce permanent zero-area triangles (#3809, `16/100` newly created) and pre-existing self-intersecting meshes frequently gain additional self-intersections during repair (`13–15/100`).
- **Measurement weakest point:** `17/100` Thingi10K broken files were already topology- and degeneracy-clean after `StandardMeshReader.ReadMergedMesh` vertex welding (hence both overall `N=100` and loaded-with-defect `N=83` rates are reported), and `1/100` (`75959`) triggered a conservative `wn_iou` false alarm because `1.68%` inconsistent edges partitioned the unoriented input into oppositely-oriented patches.

## Usage & Reproduction

```bash
dotnet build benchmarks/MeshAutoRepairThingi/MeshAutoRepairThingi.csproj -c Release -v minimal
mkdir -p benchmarks/MeshAutoRepairThingi/bin/Release
g++ -O3 -std=c++17 -Wall -Wextra -Werror \
  -o benchmarks/MeshAutoRepairThingi/bin/Release/judge_autorepair \
  benchmarks/MeshAutoRepairThingi/judge_autorepair.cpp
python3 -W default -m unittest benchmarks/MeshAutoRepairThingi/test_run_autorepair.py -v
python3 benchmarks/MeshAutoRepairThingi/run_autorepair.py selfcheck
python3 benchmarks/MeshAutoRepairThingi/run_autorepair.py plan --data-dir /tmp/g3ar_data
python3 benchmarks/MeshAutoRepairThingi/run_autorepair.py fetch --data-dir /tmp/g3ar_data
python3 benchmarks/MeshAutoRepairThingi/run_autorepair.py run --data-dir /tmp/g3ar_data --split main --out /tmp/g3ar_data/rows_main.jsonl
python3 benchmarks/MeshAutoRepairThingi/run_autorepair.py report --rows /tmp/g3ar_data/rows_main.jsonl
```
