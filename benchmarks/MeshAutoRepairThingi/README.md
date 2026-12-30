# MeshAutoRepairThingi

Independent real-data benchmark for `gs.MeshAutoRepair` on unseen broken Thingi10K models (tracking issue [#3423](https://github.com/HarmenGrosseDeters/geometry3Sharp/issues/3423), G2).

## Overview & Modes Measured

Each broken Thingi10K mesh is loaded once via `StandardMeshReader.ReadMergedMesh` (standard user entry point), optionally transformed for the coordinate/scale stress split, exported as raw IEEE-754 float64/int32 binary (`G3AR`), and repaired on a fresh `DMesh3` copy under three configurations:

1. `default` — `new MeshAutoRepair(mesh)` with library defaults (`ToleranceMode = Relative`, `PostRepairCleanup = false`, `HoleFillMode = Minimal`, `CutOrientationSeams = true`, `ErosionIterations = 5`, `RemoveMode = None`).
2. `cleanup` — `PostRepairCleanup = true`, `HoleFillMode = Minimal`.
3. `cleanup_liepa` — `PostRepairCleanup = true`, `HoleFillMode = Liepa`.

No mesh files, geometry, or local paths are committed.

## Sampling, Empty-Folder Metadata & Stratified-Sample Scope

- **Empty-folder reproduction:** `run_autorepair.py plan --data-dir <dir>` automatically downloads `geometry_data.csv` and `input_summary.csv` from `Thingi10K/Thingi10K` on Hugging Face and fetches the complete `10,000`-entry `raw_meshes` file listing (`raw_files.tsv`) by following HTTP `Link: <...>; rel="next"` pagination headers (failing closed if fewer than `10,000` entries are returned).
- **Pool:** Thingi10K models with `20 <= num_faces <= 30,000` and at least one Thingi10K defect flag `FALSE` (`Closed`, `Edge manifold`, `Vertex manifold`, `No degenerate faces`, `No duplicated faces`, `PWN`).
- **Disjoint from development sets:** All `860` IDs from `benchmarks/MeshRepairBenchmark/fetch_data.py` default (`seed=42/7`) and holdout (`seed=2026/2027`) sets are excluded prior to sampling (`1,818` eligible unseen broken models remain).
- **Seed & splits (`SEED_AUTOREPAIR = 2026122402`, deterministic SplitMix64 shuffle of sorted eligible IDs):**
  - `pilot`: `10` unseen broken models (`idx 0..9`, kept separate from unseen tables).
  - `main`: `100` unseen broken models (`idx 10..109`), stratified across the 6 defect flags (`20` `Closed == FALSE` + `16` each of `Edge manifold`, `Vertex manifold`, `No degenerate faces`, `No duplicated faces`, `PWN == FALSE`).
  - `stress`: `20` additional unseen broken models (`idx 110..129`): `10` translated to synthetic UTM coordinates `+(500000, 5712043.5, 0)` (`utm`) and `10` uniformly scaled by `1e-4` (`tiny`).
- **Stratified-sample caveat (applies to every rate and Wilson interval below):** Because `main` is stratified across the 6 defect flags and capped at `30,000` faces, harder defects are more common in this sample than in the `1,818`-model eligible pool (and models `> 30,000` faces — `911` of all `3,330` broken Thingi10K models — are excluded):
  - `Vertex manifold == FALSE`: `76.0%` in `main` vs `57.2%` in the eligible `<= 30k` pool (`67.3%` in all `3,330` broken Thingi10K models).
  - `Edge manifold == FALSE`: `51.0%` in `main` vs `34.3%` in eligible `<= 30k` (`42.4%` in all `3,330`).
  - `No duplicated faces == FALSE`: `32.0%` in `main` vs `17.8%` in eligible `<= 30k` (`24.5%` in all `3,330`).
  - `PWN == FALSE`: `44.0%` in `main` vs `34.5%` in eligible `<= 30k` (`41.4%` in all `3,330`).
  - `Closed == FALSE`: `28.0%` in `main` vs `27.0%` in eligible `<= 30k` (`34.1%` in all `3,330`).
  - `No degenerate faces == FALSE`: `44.0%` in `main` vs `52.8%` in eligible `<= 30k` (`48.4%` in all `3,330`).
  - **Do not read these unweighted stratified rates as the rate for an average broken Thingi10K model.**

## Independent Judge (Zero `geometry3Sharp` Code, Zero GPL)

`Program.cs` only loads/transforms meshes and invokes `MeshAutoRepair.Apply()`. Every verdict is computed by the independent C++17 Boost-1.0 binary (`judge_autorepair.cpp`) and pure Python 3 stdlib harness (`run_autorepair.py`):

- **Topology:** Coordinate finiteness, index validity, boundary edges, non-manifold edges, bowtie vertices (independent vertex-star face-fan walk), inconsistent orientation seams, duplicate triangles, and outer inverted closed components (vertex-shifted signed volume plus exact solid-angle containment against all other components so legitimate hollow cavities pass while standalone or side-by-side inverted outer shells fail).
- **Degeneracy:** `area <= 1e-12 * D_out^2`.
- **Exact self-intersections (non-degenerate pairs only):** BVH + power-of-2-rescaled exact dyadic `BigInt` `orient2d`/`orient3d` triangle–triangle intersection test (disjoint, shared-vertex, shared-edge, and coplanar overlaps) restricted to pairs where **both** triangles have `area > 1e-12 * D^2` on both input and output, so zero-area input triangles cannot inflate `in_exact_si_pairs` and mask newly introduced non-degenerate self-intersections. Because `MeshAutoRepair` documents that pre-existing self-intersections are not removed, introducing *new* non-degenerate self-intersections (`out_exact_si_pairs > in_exact_si_pairs`) is classified as `wrong_self_intersection`; absolute zero-SI clean-solid rates (`Clean 0-SI`: `right` and `out_exact_si_pairs == 0`) are reported next to `right` everywhere rates appear.
- **Shape fidelity (hole-local Hausdorff + area-weighted & per-component WN):**
  - Directed BVH point-to-triangle Hausdorff distance using all vertices plus `10` symmetric barycentric samples per triangle (centroid, 3 edge midpoints, 3 near-vertex, 3 near-edge):
    - `hd_in_to_out_rel <= 0.02` (catches erosion, lost parts, and filled cavities).
    - `hd_out_to_in_outside_holes_rel <= 0.02` for every output sample outside every input boundary component's padded 3D AABB (`pad_C = max(0.02 * in_diag, 0.10 * D_C)`) — catches invented extra bodies anywhere outside a hole and tall domed fills rising out of a hole's envelope.
    - Per-hole local limit `dist(p, In) <= max(0.02 * in_diag, 0.55 * D_C)` inside each boundary component envelope `C` (`hd_out_to_in_excess_rel == 0`) and global guard `hd_out_to_in_rel <= max(0.02, 0.55 * in_max_bdr_comp_diag / in_diag)`.
  - Exact solid-angle generalized winding number IoU (`wn_iou`, Van Oosterom & Strackee 1983 / Jacobson et al. 2013) over `1,024` deterministic SplitMix64 points (`512` uniform in union box + `256` area-weighted near-surface offsets on `In` + `256` on `Out` with component-thickness-capped offset steps, `|w_in| > 0.5` vs `w_out > 0.5`): `wn_iou >= 0.90` whenever the input has `<= 5%` inconsistent interior edges and `>= 20` interior samples.
  - Per-component solid correspondence (`12` area-weighted offset points per component across up to the `64` largest components per side, half at `(0.0005..0.002) * comp_diag` and half at `min(0.02 * comp_diag, (0.05..0.25) * min_dim_c)`): whenever `wn_iou_valid`, requires `lost_comp_area_frac <= 0.002` and `invented_comp_area_frac <= 0.001` (catches lost small/thin parts and invented extra bodies regardless of mesh tessellation density).
  - Independent `Bad Shape (all)` evaluation (`classify_shape_only`) runs over every judged row regardless of whether an earlier verdict (`wrong_topology`, `wrong_degenerate`, `wrong_self_intersection`) fired.
- **Verdict priority (all failures stay in denominator, `not_judged` is its own class):**
  `timeout` (`60 s` driver limit) > `crash` > `not_judged` (load/judge failure, `120 s` judge limit, missing or malformed judge key, empty input) > `refused` (`Apply() == false`) > `wrong_empty` > `open_unrepaired` (`out_boundary_edges > 0`) > `wrong_topology` > `wrong_degenerate` > `not_judged` (exact SI capped) > `wrong_self_intersection` > `not_judged` (non-finite shape metrics) > `wrong_shape` > `right`.

## Deviations from Initial `#3423` Registration & Registered Judge Changes

The initial `#3423` registration listed `hd_sym_rel <= 0.02`, `9` barycentric samples per triangle, and a broken 4×4 box canary containing a duplicate triangle. The prior (`b7548c83`) measurement deviated on three points that were not documented at the time:

1. It relaxed `hd_out_to_in_rel` globally to `max(0.02, 0.55 * in_max_bdr_comp_diag / in_diag)` instead of enforcing `0.02` outside genuine input holes.
2. It used `7` barycentric samples per triangle instead of `9`.
3. Its canary omitted the duplicate triangle.

Before the full rerun on current `origin/master` (`9ca7df4d`), all judge changes were registered on [#3423](https://github.com/HarmenGrosseDeters/geometry3Sharp/issues/3423#issuecomment-8045940114):

- Replaced the global `hd_out_to_in_rel` relaxation with the hole-local envelope (`hd_out_to_in_outside_holes_rel <= 0.02` + per-hole `hd_out_to_in_excess_rel == 0`). Across all `390` runs (`pilot`, `main`, `stress`), **only `2` `right` rows pass solely through the hole-local tolerance** (`hd_out_to_in_rel > 0.02` while `hd_out_to_in_outside_holes_rel <= 0.02`): `main` `idx=11` (`40010`, `cleanup_liepa`, `hd_out = 0.0912`, `hd_out_outside = 0.0000`) and `main` `idx=19` (`40011`, `cleanup_liepa`, `hd_out = 0.0934`, `hd_out_outside = 0.0000`) — both genuine large-hole C-prism fills (`0` in `pilot`, `0` in `stress`, `0` in `default` and `cleanup`).
- Switched near-surface WN points to area-weighted sampling with component-thickness-capped offsets and added per-component solid correspondence (`lost_comp_area_frac <= 0.002`, `invented_comp_area_frac <= 0.001`).
- Upgraded directed Hausdorff sampling from `7` to `10` symmetric barycentric points per triangle (exceeding the registered `9`).
- Restored the duplicate triangle in the 4×4 box canary (1 missing + 1 flipped + 1 duplicate triangle, `3/3` modes `right`).
- Restricted `exact_si_pairs` to non-degenerate triangle pairs (`area > 1e-12 * D^2` for both triangles) on both input and output.
- Added `Bad Shape (all)` reporting across all judged rows regardless of earlier verdict.

## Provenance

All pilot (`30` rows), unseen `main` (`300` rows), and `stress` (`60` rows) measurements ran locally from scratch on one clean commit based on current `origin/master` (`9ca7df4d07cb023f1b029580d0f7783fe79456bc`, post-`f30fc4b1` mesh-repair merge batch):

- `master_commit_measured`: `9ca7df4d07cb023f1b029580d0f7783fe79456bc`
- `library_commit`: `fa1e52afbac3ddb966b35a1892f9629c58eeaf48`
- `harness_sha256`: `f4ccea0ddce481d498b461a3fb30796f015bd423ddac4a480ced21b365666914`
- `driver_sha256`: `62a455983f04a0199e8bf0d087293d718b2712b5aae1cfa2d24853666acea706`
- `judge_cpp_sha256`: `333185cf95c09125ccf5066d9bf35c37f127c94fdd5e89157335c49fccf7c178`
- `library_dll_sha256`: `fe536638191e1e2ac93054ba86ae022bf528695a78147e73daa9368eac50aec9`
- **Published per-model result rows (zero geometry, zero local paths):** [`results/rows_pilot.jsonl`](results/rows_pilot.jsonl) (`30` rows), [`results/rows_main.jsonl`](results/rows_main.jsonl) (`300` rows), [`results/rows_stress.jsonl`](results/rows_stress.jsonl) (`60` rows) — every table below recounts directly via `run_autorepair.py report`.

## Selfcheck, Canary & Mutants

- `selfcheck` passes the C++ predicate / solid-angle / hollow-cavity / side-by-side-inverted / SI-cap selftest, `3/3` canary modes (4×4-subdivided broken unit cube with 1 missing + 1 flipped + 1 duplicate triangle repaired to exact `V = 1.0`, `hd_in_to_out_rel <= 1e-16`, `wn_iou >= 0.99`, `0` SI), and `21/21` planted checks (`P01`–`P21`) through the real `judge_autorepair` binary and `classify_autorepair_verdict` — including the 5 fine-mesh (`6,912`-triangle box) shape failures (`P16` invented `0.4` cube, `P17` invented `1 × 1 × 0.1` plate, `P18` `0.25`-high domed fill over `0.6 × 0.6` hole, `P19` `12` lost small bars close to box, `P20` lost `0.8 × 0.8` plate close to box) and `P21` (`12` zero-area input triangles must not hide a new piercing box SI).
- Bare-stdlib unit tests (`python3 -W default -m unittest benchmarks/MeshAutoRepairThingi/test_run_autorepair.py -v`): **`10/10` passed** (`0` warnings), including `classify_shape_only`, empty-folder Thingi10K `Link`-header pagination + `10,000`-entry count guard, and `test_cpp_judge_mutation_guards`.
- Hand-applied mutants on `judge_autorepair.cpp`: **`17/17` killed, `0` survived** (all `14/14` review mutants — `area_eps` `1e-9`/`1e-15`, no interior face samples / centroid only, inverted part always excused / hollow never excused, output WN without sign, input WN with sign, no near-surface points, hole size = whole model, SI neighbors-only, no SI cap, `5%` inconsistent-edge limit off, `400` inside points instead of `20` — plus `3/3` new-feature mutants: degenerate triangles in SI, hole-local outside check disabled, per-component check disabled).
- Hand-applied mutants on `run_autorepair.py`: **`18/18` killed, `0` survived** (`M01`–`M18`).

## Results (`origin/master` `9ca7df4d`, branch commit `fa1e52af`)

Zero models dropped (`0` timeouts, `0` crashes, `0` `not_judged`, `0` `open_unrepaired`, `0` runs `> 20 s`). **Every rate and Wilson interval below applies to this stratified `<= 30,000`-face sample (over-representing harder defects), not to an unweighted average broken Thingi10K model.**

### Pilot (`10` Stratified Models, `30` Runs — Excluded from Unseen Tables)

| Mode | Right (stratified) | 95% Wilson CI | Clean 0-SI (stratified) | 95% Wilson CI (0-SI) | Hole-Tol Right | W.Degen | W.SI | W.Shape | Bad Shape (all) | Med ms | Slowest ms |
|---|---:|---|---:|---|---:|---:|---:|---:|---:|---:|---:|
| `default` | 3/10 (30.0%) | [10.8%, 60.3%] | 3/10 (30.0%) | [10.8%, 60.3%] | 0 | 5 | 2 | 0 | 0/10 | 150.1 | 854.9 |
| `cleanup` | 7/10 (70.0%) | [39.7%, 89.2%] | 5/10 (50.0%) | [23.7%, 76.3%] | 0 | 2 | 1 | 0 | 0/10 | 232.9 | 1,216.8 |
| `cleanup_liepa` | 7/10 (70.0%) | [39.7%, 89.2%] | 5/10 (50.0%) | [23.7%, 76.3%] | 0 | 2 | 1 | 0 | 0/10 | 236.2 | 1,165.1 |

- No harness or judge changes were made after the pilot (`0/30` verdict diffs vs prior `b7548c83` run).

### Unseen Main (`100` Stratified Models, `300` Runs)

| Mode | Right (stratified) | 95% Wilson CI | Clean 0-SI (stratified) | 95% Wilson CI (0-SI) | Hole-Tol Right | Open | W.Topo | W.Degen | W.SI | W.Shape | Bad Shape (all) | W.Empty | Ref | TO | Crash | NJ | Med ms | Slowest ms | Med `hd_sym` | Med `wn_iou` |
|---|---:|---|---:|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| `default` | **25/100 (25.0%)** | [17.5%, 34.3%] | **20/100 (20.0%)** | [13.3%, 28.9%] | 0 | 0 | 4 | 57 | 14 | 0 | 5/100 | 0 | 0 | 0 | 0 | 0 | 406.7 | 1,782.7 | 0.0000 | 1.0000 |
| `cleanup` | **59/100 (59.0%)** | [49.2%, 68.1%] | **48/100 (48.0%)** | [38.5%, 57.7%] | 0 | 0 | 1 | 23 | 15 | 2 | 5/100 | 0 | 0 | 0 | 0 | 0 | 528.1 | 2,371.8 | 0.0000 | 1.0000 |
| `cleanup_liepa` | **61/100 (61.0%)** | [51.2%, 70.0%] | **50/100 (50.0%)** | [40.4%, 59.6%] | 2 | 0 | 1 | 23 | 13 | 2 | 5/100 | 0 | 0 | 0 | 0 | 0 | 562.1 | 2,494.7 | 0.0000 | 1.0000 |

**Loaded-with-defect subset** (`83/100` models in this stratified sample that still had topology or degeneracy defects after `StandardMeshReader.ReadMergedMesh` vertex welding — still stratified, not an unweighted average broken Thingi10K rate):
- `default`: right **`8/83` (`9.6%`, `[5.0%, 17.9%]`)**, Clean 0-SI **`5/83` (`6.0%`, `[2.6%, 13.3%]`)**, Bad Shape (all) `5/83`.
- `cleanup`: right **`42/83` (`50.6%`, `[40.1%, 61.1%]`)**, Clean 0-SI **`32/83` (`38.6%`, `[28.8%, 49.3%]`)**, Bad Shape (all) `5/83`.
- `cleanup_liepa`: right **`44/83` (`53.0%`, `[42.4%, 63.4%]`)**, Clean 0-SI **`34/83` (`41.0%`, `[31.0%, 51.7%]`)**, Bad Shape (all) `5/83`.

**Comparison vs prior `b7548c83` run:** Only `2/300` rows changed verdict (`idx=100`, `82057`, `cleanup` and `cleanup_liepa`: `right -> wrong_shape`, `wn_iou = 0.8926 < 0.90` under area-weighted WN sampling on a closed mesh with `58` inconsistent edges, see cause #6 below). **Zero** previously `right` repairs had an invented body, domed fill, or lost component (`lost_comp_count == 0`, `invented_comp_count == 0`, `hd_out_to_in_outside_holes_rel <= 0.02`, `hd_out_to_in_excess_rel == 0` across all `right` rows).

**Slowest unseen runs (`0/300` over `20 s`):**
- `idx=27` (`61320`, `5,081 -> 6,652` tris): `2,494.7 ms` (`cleanup_liepa`), `2,371.8 ms` (`cleanup`), `1,782.7 ms` (`default`).
- `idx=107` (`40357`, `28,206 -> 28,156` tris): `1,765.3 ms` (`cleanup_liepa`, `right`), `1,687.9 ms` (`cleanup`, `right`).
- `idx=34` (`130049`, `21,486 -> 21,178` tris): `1,680.1 ms` (`cleanup_liepa`), `1,649.6 ms` (`cleanup`).

### Coordinate & Scale Stress (`20` Stratified Unseen Models: `10` UTM + `10` Tiny, `60` Runs)

| Mode | Right (stratified) | 95% Wilson CI | Clean 0-SI (stratified) | 95% Wilson CI (0-SI) | Hole-Tol Right | UTM Right (0-SI) | Tiny Right (0-SI) | W.Degen | W.SI | Bad Shape (all) | Med ms | Slowest ms |
|---|---:|---|---:|---|---:|---:|---:|---:|---:|---:|---:|---:|
| `default` | **8/20 (40.0%)** | [21.9%, 61.3%] | **5/20 (25.0%)** | [11.2%, 46.9%] | 0 | 2/10 (2/10) | 6/10 (3/10) | 9 | 3 | 1/20 | 416.2 | 1,464.9 |
| `cleanup` | **14/20 (70.0%)** | [48.1%, 85.5%] | **8/20 (40.0%)** | [21.9%, 61.3%] | 0 | 6/10 (4/10) | 8/10 (4/10) | 3 | 3 | 1/20 | 547.4 | 1,975.1 |
| `cleanup_liepa` | **14/20 (70.0%)** | [48.1%, 85.5%] | **8/20 (40.0%)** | [21.9%, 61.3%] | 0 | 6/10 (4/10) | 8/10 (4/10) | 3 | 3 | 1/20 | 545.1 | 2,313.6 |

`ToleranceMode = Relative` handled both synthetic UTM coordinates (`+(500000, 5712043.5, 0)`) and `1e-4` scaling with `0` timeouts, `0` crashes, `0` `open_unrepaired`, and `0` `wrong_shape` (`1/20` bad shape across all verdicts on `idx=119`, `53120`, which already fails earlier as `wrong_degenerate`).

## Causes, Bad-Shape Breakdown & Filed Defect Issues

1. **Permanent zero-area triangles on staggered crease T-junctions & slits (`23/100` `wrong_degenerate` in `cleanup`/`cleanup_liepa`, of which `16/100` had `0` input degenerates) — filed as [#3809](https://github.com/HarmenGrosseDeters/geometry3Sharp/issues/3809):**
   - `MergeCoincidentEdges` cannot stitch staggered T-junction vertices along a shared edge, so hole filling creates exact zero-area triangles (`area == 0`) along the crease (`132427`, `71692`, `130049`, `131020`), and `MeshPostRepairCleanup` cannot flip them across a 90-degree crease or collapse them within `MaxCollapseDisplacement`. Reproduced on a 14-triangle procedural box (`CreaseTJunctionBox`) across all three modes.
2. **Default `Minimal` hole fill (`CheckFill = false`) creates self-intersections on clean `0`-SI open meshes — filed as [#3810](https://github.com/HarmenGrosseDeters/geometry3Sharp/issues/3810):**
   - On clean `0`-SI non-convex open models Thingi10K `40010` (`0 -> 46` `default`, `0 -> 15` `cleanup`, `0 -> 0` `cleanup_liepa`) and `40011` (`0 -> 123` `default`, `0 -> 16` `cleanup`, `0 -> 0` `cleanup_liepa`), `MinimalHoleFill` bridges across concavities; `HoleFillMode = Liepa` eliminates `2/2` cleanly. Reproduced on a 22-triangle procedural C-prism (`IndentedOpenBox`).
3. **Default `PostRepairCleanup = false` leaves duplicates and pre-existing degenerates (`default` `25%` right / `20%` Clean 0-SI vs `cleanup` `59%` right / `48%` Clean 0-SI on this stratified sample):**
   - Without `PostRepairCleanup = true`, `default` leaves `3` duplicate-triangle outputs (`388629`, `72213`, `388630`) and `57` degenerate-triangle outputs (`42` pre-existing, `15` newly created). Enabling `PostRepairCleanup = true` removes all duplicate triangles and resolves `34/57` degenerate outputs.
4. **In-place bowtie disconnection converts topological vertex contacts into coincident-vertex geometric self-intersections (`pilot` `40892` `0 -> 12`, `stress` `108313` `0 -> 63`):**
   - `DisconnectAllBowties()` duplicates bowtie vertices at identical coordinates, so two closed shells that previously shared a vertex ID now touch at a coincident point with distinct vertex IDs (flagged by both `judge_autorepair` and `MeshRepairMetrics.SelfIntersections`).
5. **Heavily self-intersecting / multi-defect inputs that also fail `Bad Shape (all)` (`main` `idx=27` `61320`, `idx=80` `92059`, `idx=104` `73429`; `stress` `idx=119` `53120`):**
   - `idx=27` (`61320`, `wrong_topology: outer_inverted=1`): `1,285 -> 46` components, `26,073 -> 69,243` SIs, and `hd_out_to_in_outside_holes_rel = 0.0293 > 0.02`.
   - `idx=80` (`92059`, `wrong_self_intersection: 161 -> 1,986`): `hd_out_to_in_outside_holes_rel = 0.0632 > 0.02`, `wn_iou = 0.3654` (`in_area = 3,171 -> out_area = 5,263`).
   - `idx=104` (`73429`, `wrong_self_intersection: 107 -> 209`): `wn_iou = 0.7773 < 0.90`, `lost_comp_count = 2` (`lost_comp_area_frac = 0.0048`).
   - `stress` `idx=119` (`53120`, `wrong_degenerate`): `1,560` input boundary edges, `10,364 -> 15,252` SIs, `wn_iou = 0.8471 < 0.90`.
6. **Partially-flipped multi-patch closed inputs (`main` `idx=50` `75959` and `idx=100` `82057`, both `wrong_shape` in `cleanup`/`cleanup_liepa`):**
   - `75959` has `208` inconsistent edges (`1.68% <= 5%`, `hd_in = 1.7e-7`, `hd_out_outside = 1.2e-7`, `in_vol = -1.72e4 -> out_vol = +6.41e4`, `wn_iou = 0.3183`); `82057` has `58` inconsistent edges (`1.56% <= 5%`, `hd_in = hd_out_outside = 2.0e-12`, `in_area = out_area = 4,604`, `in_vol = 7,831 -> out_vol = 3,045`, `wn_iou = 0.8926`). In both cases raw input solid angles partially cancel across flipped patches below the `5%` inconsistent-edge threshold; both stay in the denominator as a documented judge limitation on partially-inverted inputs.

## Weakest Point

- **Library weakest point (on this stratified `<= 30k`-face sample):** `MeshAutoRepair` achieves only `25.0%` right (`[17.5%, 34.3%]`) / `20.0%` Clean 0-SI (`[13.3%, 28.9%]`) with default settings (`9.6%` right / `6.0%` Clean 0-SI on the `83` models still broken after load) and `59.0%–61.0%` right (`[49.2%, 70.0%]`) / `48.0%–50.0%` Clean 0-SI (`[38.5%, 59.6%]`) even with `PostRepairCleanup = true` and `Liepa`, primarily because staggered crease T-junctions and slits produce permanent zero-area triangles (#3809, `16/100` newly created) and pre-existing self-intersecting meshes frequently gain additional non-degenerate self-intersections (`13–15/100`).
- **Measurement weakest point:** (1) The `100`-model sample is stratified across the 6 Thingi10K defect flags (`<= 30,000` faces) and over-represents harder defects vs the eligible pool while excluding `911/3,330` larger broken models; (2) `17/100` Thingi10K broken files were already topology- and degeneracy-clean after `StandardMeshReader.ReadMergedMesh` vertex welding (hence both `N=100` and loaded-with-defect `N=83` rates are reported); (3) `2/100` models (`75959`, `82057`) triggered conservative `wn_iou` `wrong_shape` flags despite `hd <= 4e-4` because `1.56%–1.68%` inconsistent edges partitioned their inputs into oppositely-oriented patches below the `5%` inconsistent-edge gate.

## Usage & Reproduction

```bash
dotnet build benchmarks/MeshAutoRepairThingi/MeshAutoRepairThingi.csproj -c Release -v minimal
mkdir -p benchmarks/MeshAutoRepairThingi/bin/Release
g++ -O3 -std=c++17 -pthread -Wall -Wextra -Werror \
  -o benchmarks/MeshAutoRepairThingi/bin/Release/judge_autorepair \
  benchmarks/MeshAutoRepairThingi/judge_autorepair.cpp
python3 -W default -m unittest benchmarks/MeshAutoRepairThingi/test_run_autorepair.py -v
python3 benchmarks/MeshAutoRepairThingi/run_autorepair.py selfcheck
python3 benchmarks/MeshAutoRepairThingi/run_autorepair.py plan --data-dir /tmp/g3ar_data
python3 benchmarks/MeshAutoRepairThingi/run_autorepair.py fetch --data-dir /tmp/g3ar_data
python3 benchmarks/MeshAutoRepairThingi/run_autorepair.py run --data-dir /tmp/g3ar_data --split main --out /tmp/g3ar_data/rows_main.jsonl
python3 benchmarks/MeshAutoRepairThingi/run_autorepair.py report --rows /tmp/g3ar_data/rows_main.jsonl
```

## Random slices of all files: `random_rates.py` (release check, #4098)

The runs above use broken models only, chosen by defect. `random_rates.py` takes a slice of the random lists of PrintPrep (every Thingi10K file equally likely, or web models
of Objaverse, CC BY and CC0), so its shares are rates. Every file goes through `MeshRobustRepair` with its defaults (mode `robust`) and through the three settings above.

- The verdict on `MeshAutoRepair` is the one above.
- `robust` is judged more strictly for crossings (none may be left, whatever the input had) and differently for the shape: walls inside a union of bodies go on purpose, so only
  surface that is seen from outside has to stay. The judge takes 4,000 random points of the input and 64 directions (`vis_*` fields); no winding number and no direction of a face
  is used. At most 0.1 % of the seen surface may be farther than 1 % of the diagonal from the result. Surface seen from both sides, such as an open sheet, is counted apart
  (`vis_two_sided`, verdict `lost_open_surface`).
- `marks` is `ResultLosses`. A wrong result with `None` there is a silent one.
- Files that could not be fetched, read or judged and time-outs count under "all files". A run with a missing file or shard gives no rate (`--planned`, `--shards`; exit code 3).
- Inside: where more than 5 % of the edges join faces of contradicting directions, the inside of the file is unknown and only its surface is compared. A room that was filled there
  still counts as right; the summary names these files, so that somebody looks at them.
- Three verdicts are not decided by the judge. They never count as right, the summary lists their ids, and somebody looks at each. `look_lid`: surface far from an open input, where its
  winding number is between 0.15 and 0.85 (`add_far`, `add_free`), so it can be a lid over a rim of loose pieces, or something else beside it. `look_sheets`: more than half
  of the seen surface is seen from both sides, so the file bounds no solid to compare with; no surface is lost and the result says `ThickenedSurface`.
- `look_hollow`: a hollow that nobody sees from outside was filled. For up to 500 samples that are seen from no side, the judge looks 1 % of the diagonal to both sides; at more than
  0.1 % of all samples the input is empty there and the result solid, 0.5 % deep or more (`hollow_filled`). A wall inside a union has solid on both sides. It needs consistent directions of the faces.
- Not seen: a filled space behind an opening (an attic), hollows thinner than 1 % of the diagonal, and small bodies closer than 1 % of the diagonal to something that stays.

```bash
S=benchmarks/MeshAutoRepairThingi/random_rates.py      # driver and judge built as above
python3 $S plan cases.jsonl --source web --first 1600 --count 300
python3 $S run cases.jsonl rows.jsonl --data /tmp/models       # each file is fetched, used and deleted
python3 $S summary rows.jsonl
python3 -m unittest benchmarks/MeshAutoRepairThingi/test_random_rates.py
```

On GitHub: `.github/workflows/release-rates.yml` (manual), `what` = `repair`.

`random_rates.py hard rows.jsonl --data DIR` repairs the known hard files of [hard_cases.csv](hard_cases.csv) and prints what changed ([hard-cases.md](../../docs/internal/qa/hard-cases.md)). It gives no rate.
