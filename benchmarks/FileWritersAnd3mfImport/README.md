# File Writers & 3MF Import Real-Data Benchmark (Group A)

Real-data success-rate harness and independent judge for tracking issue [#3423](https://github.com/HarmenGrosseDeters/geometry3Sharp/issues/3423) (Group A):

1. **File writers (`StandardMeshWriter`):** all 9 writer variants (`obj`, `stl_ascii`, `stl_bin`, `off`, `ply_ascii`, `ply_bin`, `3mf`, `gltf`, `glb`) on 10 pilot + 100 unseen random Thingi10K models, plus a separate 20-model × 4-regime far-from-origin and very-small stress group.
2. **3MF import (`ThreeMFReader`):** 10 pilot + 100 unseen real permissively licensed `.3mf` files compared on unit, part count, transforms, triangles, orientation, and signed volume.

No mesh files or downloaded data are committed to the repository.

---

## Independent Judge & Self-Check

Zero `geometry3Sharp` code is used in the judge. The C# driver (`Program.cs`) dumps bit-exact `float64` vertex coordinates and `int32` triangle indices (`G3RF` raw binary) directly from `DMesh3` without calling any library writer.

Independent permissive readers (installed in a local Python virtual environment):

- **`trimesh` 5.2.6 (MIT)** with `process=False` (`float64`) for all 9 written formats, and as fallback 3MF reader when `lib3mf` rejects non-core slicer OPC metadata.
- **`lib3mf` 2.5.0 (BSD-2-Clause)** for 3MF Core Specification reference import and written-`.3mf` conformance checks.
- Supporting packages: `numpy` (BSD-3-Clause), `scipy` (BSD-3-Clause), `lxml` (BSD-3-Clause), `networkx` (BSD-3-Clause).

Every run refuses a dirty git working tree by default (`--allow-dirty` required to override), records `commit`, `library_commit`, `harness_sha256`, `driver_sha256`, and `library_dll_sha256` in every JSONL row, and starts with `run_selfcheck()` verifying **2 known-answer canaries** (a local + UTM-shifted writer box checking exact round-trip and expected `stl_bin` format-limit collapse/opening, and a 2-part inch `.3mf` with translation + mirrored component) and **24 planted errors**:

1. Missing triangle (`obj`)
2. Flipped triangle winding (`obj`)
3. Vertex shifted beyond double tolerance (`obj`)
4. Extra triangle on an open mesh (`obj`, verified as `tri_count_mismatch`)
5. Truncated coordinate precision (`obj` rounded to `1e-5`)
6. Coarser-than-`float32` binary STL at UTM coordinates
7. 3MF wrong unit / unscaled coordinates (`lib3mf`)
8. 3MF missing build part (`lib3mf`)
9. 3MF unflipped mirrored component winding (`lib3mf`)
10. 3MF dropped part translation (`lib3mf`)
11. Writer fixed-decimal collapse of a `1e-16` sliver in `off`
12. Writer fixed-decimal non-manifold edge pinch merging two closed boxes `2e-16` apart (`off`, 0 collapses)
13. Corrupt/unreadable written `.glb` file (`reader_error`)
14. Written `.3mf` missing `_rels/.rels` (loads identically in `trimesh`, rejected by `lib3mf`: `lib3mf_conformance_failed`)
15. Closed box opened by a `1e-13` vertex split (`<` position tol, `0` collapses, `0` non-manifold: `writer_precision_opened`)
16. `1e-5` vertex shift in `.glb` (tight `float32` ULP glTF tolerance)
17. Non-finite glTF tolerance on `1e39` coordinates (`non_finite_tolerance`)
18. `trimesh_fallback` wrong unit (`unit_mismatch`)
19. `trimesh_fallback` wrong build-item part count (`parts_mismatch`)
20. `trimesh_fallback` wrong triangle count (`total_tris_mismatch`)
21. `trimesh_fallback` shifted geometry with identical unit, part count, triangle count, and volume
22. `trimesh_fallback` refused valid file (`refused`, never `right`)
23. `lib3mf` refused valid file (`refused`, never `right`)
24. `lib3mf` volume-only mismatch on a thin `100 × 100 × 0.05 mm` box shifted by `0.001 mm` (passes position tolerance `1.414e-3 mm`, fails signed-volume tolerance)

### Verdicts & Time Limits

- **Time limits:** `60 s` per writer format (write + independent read + compare, enforced via per-format `write-raw` subprocess timeout plus POSIX `SIGALRM` `_time_limit` around the Python judge), `600 s` per Thingi10K model, and `120 s` per `.3mf` file (`read-3mf` subprocess timeout plus `_time_limit` around the Python judge). (On POSIX, `SIGALRM` interrupts Python bytecode and signal-checking C calls; an uninterruptible native C call could overrun until returning to Python, though the slowest observed case across all runs is `30.96 s`, well below the limits.)
- **Writers:** `right` means identical triangle count, preserved orientation (modulo cyclic vertex shift), positions within format precision (`1e-12 * max(|v|, diag)` for double/text formats, exact `float32` for `stl_bin`, `2 * ULP_f32(max(|v - origin|, diag)) + 16 * eps64 * max(|v|, diag)` for `gltf`/`glb`, with `diag` and `origin` computed over triangle-referenced vertices), `lib3mf` conformance (triangle count and `millimeter` unit) for `3mf`, and no triangle collapse, surface opening, or non-manifold pinching beyond what best-achievable format quantization (`T_quant`) causes. Collapses, surface openings (including boundary edges caused when collinear zero-area triangles are filtered out), and non-manifold edges caused solely by format quantization (`stl_bin`, `gltf`/`glb`) are counted separately as `format_limit_*`. Regressions beyond `T_quant` are `wrong` (`writer_precision_collapse`, `writer_precision_opened`, `writer_precision_nonmanifold`).
- **3MF import:** `right` means `IOCode.Ok` matching the independent reader on unit, build-item part count, triangle sets (within `1e-5 * max(diag, |v|)` in mm), orientation, and signed volume (matching sign above `1e-6 * diag^3` and within `max(1e-4 * |V|, 1e-6 * diag^3)`), with at least 1 triangle compared.
  - Under `lib3mf` (`66/100` files), checks run per build item and on the merged mesh; non-mesh objects (e.g. volumetric level sets) are tracked explicitly via `has_non_mesh_object`.
  - Under `trimesh_fallback` (`31/100` files), checks validate unit, XML build-item count, and merged triangle soup + signed volume. Files using Production Extension `<item p:path="...">` (which `trimesh` 5.2.6 drops, unlike `<component p:path="...">` which `trimesh` loads) are classified as `ref_unsupported` regardless of whether inline items also exist, so partially loaded Production files are never compared.
  - Valid files where both sides read `0` triangles (e.g., 0 build items, beam-lattice-only, or volumetric level-set-only files) are reported separately as `no_mesh_geometry` outside the mesh-comparison success rate.
  - Files rejected by both `lib3mf` and `trimesh` and also refused by `ThreeMFReader` are reported separately as `refused_invalid`.

### Judge Changes After the First Run

The initial Group A run (before review of PR #3438) was followed by six judge and harness refinements, after which all three splits (`3mf main`, `writers main`, and `writers stress`) were cleanly re-run from scratch on the committed code (`208985d1`, `harness_sha256 = af4ffcc7477a`):

1. **Collinear zero-area filtering in `topology_closedness` and `writer_precision_nonmanifold` rule:** filtering collinear zero-area triangles consistently with `tri_areas_and_degen` changed closed-input counts (`93 -> 86` on `main`, `18 -> 16` on `far_utm`, `18 -> 15` on `far_1e7`/`small_*`), revealed format-limit surface openings when quantization collapses a triangle to 3 distinct collinear vertices (`1` on `main` `stl_bin`/`gltf`/`glb` for model `186554`; `12`/`13` on `far_utm`/`far_1e7` `stl_bin`; `1` on `far_utm` `gltf`/`glb`), and updated non-manifold counts (`5`/`7` on `far_utm`/`far_1e7` `stl_bin`; `2` on `small_1e-12` `stl_ascii`/`off`).
2. **`ref_unsupported` for `<item p:path>` in `trimesh_fallback`:** moved `2ProductionBoxes_OneSliceFile.3mf` from a false `wrong` alarm to `ref_unsupported` (and blocks partial `<item p:path>` comparisons).
3. **`no_mesh_geometry` verdict for 0-vs-0 triangle 3MF files:** moved 4 zero-triangle 3MF files (`Expected_Slice_Hierarchy.3mf`, `beam lattice/pyramid.3mf`, `Volumetric/template.3mf`, `Volumetric/RadialRadiator.3mf`) out of `right` into their own `no_mesh_geometry` bucket (`94/96 -> 90/92`), and stopped `collect_object` from silently dropping non-mesh objects.
4. **Enforced pre-registered time limits:** added `load-ref` + per-format `write-raw` subprocesses (`60 s` per format, `600 s` per model, `120 s` per `.3mf`) and POSIX `_time_limit` around the Python judge.
5. **Row provenance and dirty-tree guard:** every JSONL row now logs `commit`, `library_commit`, `harness_sha256`, `driver_sha256`, and `library_dll_sha256`, and runners refuse dirty working trees by default.
6. **Verdict-path tests and 24-plant selfcheck:** added tests directly through `judge_written_file` and `judge_3mf_import_case` killing all 17 hand-applied verdict mutants (including all 14 that survived in the PR #3438 review).

Changing `_CaseTimeout` from `Exception` to `BaseException` (PR #3438 review R1) changes `harness_sha256`, but only cases over a time limit are affected, and none was (slowest `30.96 s` for writers and `15.56 s` for 3MF), so no rerun is needed.

---

## Sample Selection & Provenance

- **Writers (Thingi10K, SplitMix64 seed `2026122201`):** drawn from the `9,466` Thingi10K models with `1 <= num_faces <= 200,000`, excluding 26 development IDs referenced in `tests/` or `PlaneCutThingi`. `idx 0..9` = pilot (excluded from main results after pilot judge refinements), `idx 10..109` = 100 unseen random models (`main`), `idx 110..129` = 20 separate unseen models (`stress`) evaluated under four regimes:
  - `far_utm`: translate by `+(500000, 5600000, 350)`
  - `far_1e7`: translate by `+(1e7, -1e7, 1e7)`
  - `small_1e-6`: center and scale bounding-box diagonal to `1e-6`
  - `small_1e-12`: center and scale bounding-box diagonal to `1e-12`
- **3MF import (SplitMix64 seed `2026122202`):** drawn from 12 pinned permissive GitHub repositories (BSD-2-Clause and MIT) plus 1 CC-BY-4.0 Hugging Face dataset (`180` unique files after content-SHA deduplication), excluding filenames matching `(negative|mustfail|invalid|malformed|corrupt|not_unique|fail|fuzz/corpus)`. `idx 0..9` = pilot (excluded from main), `idx 10..109` = 100 unseen files (`60` BSD-2-Clause, `40` MIT; `41` `real_slicer_cad`, `43` `lib3mf_tests`, `16` `consortium_examples`).
  - Repositories represented in the unseen 100: `3MFConsortium/lib3mf` (43), `DVOpenLabs/snapmaker-studio` (25), `3MFConsortium/3mf-samples` (15), `SamiSalah221/3mf-to-glb` (4), `sevagjb/PrintView3D` (4), `mikedh/trimesh` (3), `bdlucas1/diff3d` (2), `HPInc/go3mf` (1), `akshaymaloo/filament` (1), `mrdoob/three.js` (1), `sscargal/lib3mf-rs` (1).
  - Feature coverage among the `92` compared mesh files (excluding `4` `no_mesh_geometry`, `1` `ref_unsupported`, `3` `refused_invalid`): units `millimeter` (85), `meter` (5), `inch` (2); multi-part build items (19); non-identity transforms (55); nested components (17); mirrored transforms (0 — tested by canary and plant #9 only); triangle counts `1` to `896,187` (total `2,783,546` triangles). (Including the 4 `no_mesh_geometry` files: `89` `millimeter`, `5` `meter`, `2` `inch`, `19` multi-part.)

---

## Results (Library `43984415eb5964b03947f97af16e81b09ffe7313`, Harness `208985d1146d8d8f8d42015380ba4bfa9c38c860`, `harness_sha256 = af4ffcc7477a`)

All runs executed locally on Linux (`net10.0`, Release) on a clean git tree. Pilot runs (10 + 10) are excluded from all numbers below.

### 1. Writers — 100 Unseen Random Thingi10K Models (`main`, regime `none`)

100/100 loaded (`99` STL, `1` OBJ; `12` to `161,822` triangles, total `1,737,170` triangles; `86` closed). End-to-end case time (load + 9 per-format `write-raw` processes + 9 independent reads/judges): median `2.05 s`, slowest `30.96 s`.

| Format | Total | Right | Right % (95% Wilson) | Wrong | Refused | Timeout | Crash | Format-limit collapsed | Format-limit opened | Format-limit nonmanifold | Median write ms | Slowest write ms |
|---|---:|---:|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| `obj` | 100 | 100 | 100.0% (96.3–100.0%) | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 46.3 | 426.2 |
| `stl_ascii` | 100 | 99 | 99.0% (94.6–99.8%) | 1 | 0 | 0 | 0 | 0 | 0 | 0 | 67.8 | 1611.3 |
| `stl_bin` | 100 | 100 | 100.0% (96.3–100.0%) | 0 | 0 | 0 | 0 | 2 | 1 | 0 | 26.7 | 273.7 |
| `off` | 100 | 99 | 99.0% (94.6–99.8%) | 1 | 0 | 0 | 0 | 0 | 0 | 0 | 32.6 | 423.4 |
| `ply_ascii` | 100 | 100 | 100.0% (96.3–100.0%) | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 46.8 | 387.9 |
| `ply_bin` | 100 | 100 | 100.0% (96.3–100.0%) | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 17.8 | 116.5 |
| `3mf` | 100 | 100 | 100.0% (96.3–100.0%) | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 78.8 | 1002.4 |
| `gltf` | 100 | 100 | 100.0% (96.3–100.0%) | 0 | 0 | 0 | 0 | 6 | 1 | 0 | 44.5 | 192.7 |
| `glb` | 100 | 100 | 100.0% (96.3–100.0%) | 0 | 0 | 0 | 0 | 6 | 1 | 0 | 41.5 | 164.9 |

- `obj`, `ply_ascii`, `ply_bin`, `3mf`: `0.0` max relative coordinate error across all 100 models (bit-exact `float64` round-trip) and `0` collapsed triangles.
- Format-limit collapses and openings on `main`: `stl_bin` collapsed `3` triangles across `2` models (`1452670`: 2, `186554`: 1); `gltf`/`glb` collapsed `2,250` triangles across `6` models (`106833`: 2,240 due to centering around `z = 0.55`, plus `79518`: 3, `54431`: 3, `76255`: 2, `1452670`: 1, `186554`: 1). In all three `float32` formats (`stl_bin`, `gltf`, `glb`), the `1` collapsed triangle on model `186554` degenerates to 3 distinct collinear vertices, opening `1/86` closed surfaces (`0` became non-manifold).

### 2. Writers — Far-From-Origin & Very-Small Stress Group (20 Separate Models × 4 Regimes)

20/20 loaded (`133,276` total triangles; closed inputs after regime transform: `16` in `far_utm`, `15` in `far_1e7`, `small_1e-6`, and `small_1e-12`, because model `357802` loses a sliver to exact zero area under the `far_1e7`/`small_*` transforms). Zero timeouts, zero crashes, zero refusals across all 720 format writes.

#### `far_utm` (`+(500000, 5600000, 350)`, 16 closed) and `far_1e7` (`+(1e7, -1e7, 1e7)`, 15 closed)

| Regime | Format | Total | Right | Right % (95% Wilson) | Wrong | Format-limit collapsed (models / tris) | Format-limit opened | Format-limit nonmanifold | Median write ms | Slowest write ms |
|---|---|---:|---:|---|---:|---|---:|---:|---:|---:|
| `far_utm` | `obj`, `stl_ascii`, `off`, `ply_ascii`, `ply_bin`, `3mf` | 20 | 20 | 100.0% (83.9–100.0%) | 0 | 0 / 0 | 0 | 0 | 15.9–67.4 | 70.6–621.6 |
| `far_utm` | `stl_bin` | 20 | 20 | 100.0% (83.9–100.0%) | 0 | 17 / 4,601 | 12 | 5 | 22.4 | 98.6 |
| `far_utm` | `gltf` / `glb` | 20 | 20 | 100.0% (83.9–100.0%) | 0 | 2 / 3 | 1 | 0 | 39.8 / 37.6 | 122.8 / 104.3 |
| `far_1e7` | `obj`, `stl_ascii`, `off`, `ply_ascii`, `ply_bin`, `3mf` | 20 | 20 | 100.0% (83.9–100.0%) | 0 | 0 / 0 | 0 | 0 | 15.6–63.7 | 95.9–660.3 |
| `far_1e7` | `stl_bin` | 20 | 20 | 100.0% (83.9–100.0%) | 0 | 20 / 89,489 | 13 | 7 | 24.3 | 92.2 |
| `far_1e7` | `gltf` / `glb` | 20 | 20 | 100.0% (83.9–100.0%) | 0 | 2 / 2 | 0 | 0 | 39.5 / 37.6 | 115.1 / 113.1 |

- In `far_utm` and `far_1e7`, `gltf`/`glb` center positions into local `float32` plus a `float64` node translation, keeping `max_rel_err <= 3.41e-13` (with `2` models collapsing `3` triangles and `1` closed surface opening in `far_utm`, `0` non-manifold), while binary STL's global `float32` collapses `4,601` triangles (`far_utm`: `12` closed surfaces opened, `5` non-manifold) and `89,489 / 133,276` triangles (`far_1e7`: `13` closed surfaces opened, `7` non-manifold).

#### `small_1e-6` (`diag = 1e-6`, 15 closed) and `small_1e-12` (`diag = 1e-12`, 15 closed)

| Regime | Format | Total | Right | Right % (95% Wilson) | Wrong | Format-limit collapsed (models / tris) | Max relative error range | Median write ms | Slowest write ms |
|---|---|---:|---:|---|---:|---|---|---:|---:|
| `small_1e-6` | `obj`, `ply_ascii`, `ply_bin`, `3mf` | 20 | 20 | 100.0% (83.9–100.0%) | 0 | 0 / 0 | `0.0` | 17.6–72.6 | 74.0–393.4 |
| `small_1e-6` | `stl_bin`, `gltf`, `glb` | 20 | 20 | 100.0% (83.9–100.0%) | 0 | 1 / 1 | `1.27e-8–1.42e-8` | 23.5–41.6 | 91.7–112.0 |
| `small_1e-6` | `stl_ascii` / `off` | 20 | 0 | 0.0% (0.0–16.1%) | **20** | n/a (writer defect: 1 / 1) | `4.78e-10–5.00e-10` | 50.0 / 27.4 | 520.3 / 131.4 |
| `small_1e-12` | `obj`, `ply_ascii`, `ply_bin`, `3mf` | 20 | 20 | 100.0% (83.9–100.0%) | 0 | 0 / 0 | `0.0` | 16.3–66.3 | 67.3–373.1 |
| `small_1e-12` | `stl_bin`, `gltf`, `glb` | 20 | 20 | 100.0% (83.9–100.0%) | 0 | 1 / 4 | `1.31e-8–2.53e-8` | 23.6–39.4 | 101.6–120.3 |
| `small_1e-12` | `stl_ascii` / `off` | 20 | 0 | 0.0% (0.0–16.1%) | **20** | n/a (writer defect: 14 / 14,312; 9 closed opened, 2 non-manifold) | `4.84e-4–5.00e-4` | 42.6 / 27.4 | 510.4 / 139.0 |

End-to-end stress case times (median / slowest): `far_utm` `1.77 s / 9.24 s`, `far_1e7` `1.75 s / 9.19 s`, `small_1e-6` `1.84 s / 9.46 s`, `small_1e-12` `1.73 s / 9.41 s`.

### 3. 3MF Import — 100 Unseen Real Permissive `.3mf` Files (`main`)

Headline: **`90 / 92` compared mesh files right (`97.8%`, 95% Wilson `92.4–99.4%`)**, split by reference reader: **`lib3mf` `60 / 62` (`96.8%`, `89.0–99.1%`)** and **`trimesh_fallback` `30 / 30` (`100.0%`, `88.6–100.0%`)** (fallback compares unit, XML build-item count, and merged triangle soup + volume instead of per-part checks). Excluded from the mesh-comparison denominator and reported separately: `4` `no_mesh_geometry` (0 vs 0 triangles), `1` `ref_unsupported` (`<item p:path>` unsupported by `trimesh`), and `3` `refused_invalid`. End-to-end case time: median `0.19 s`, slowest `15.56 s`.

#### By source group

| Group | Files | Compared mesh files | Right | Right % (95% Wilson) | Wrong | Refused (valid) | No mesh geom | Refused (invalid) | Ref unsupported | Timeout | Crash | Median read ms | Slowest read ms |
|---|---:|---:|---:|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| `all` | 100 | 92 | 90 | 97.8% (92.4–99.4%) | 2 | 0 | 4 | 3 | 1 | 0 | 0 | 87.0 | 2498.4 |
| `consortium_examples` | 16 | 14 | 14 | 100.0% (78.5–100.0%) | 0 | 0 | 1 | 1 | 0 | 0 | 0 | 118.1 | 1206.7 |
| `lib3mf_tests` | 43 | 37 | 35 | 94.6% (82.3–98.5%) | 2 | 0 | 3 | 2 | 1 | 0 | 0 | 82.6 | 836.0 |
| `real_slicer_cad` | 41 | 41 | 41 | 100.0% (91.4–100.0%) | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 88.0 | 2498.4 |

#### By reference reader

| Reference reader | Files | Compared mesh files | Right | Right % (95% Wilson) | Wrong | Refused (valid) | No mesh geom | Refused (invalid) | Ref unsupported | Timeout | Crash | Median read ms | Slowest read ms |
|---|---:|---:|---:|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| `lib3mf` | 66 | 62 | 60 | 96.8% (89.0–99.1%) | 2 | 0 | 4 | 0 | 0 | 0 | 0 | 90.5 | 2498.4 |
| `trimesh_fallback` | 31 | 30 | 30 | 100.0% (88.6–100.0%) | 0 | 0 | 0 | 0 | 1 | 0 | 0 | 82.5 | 569.8 |
| `none` | 3 | 0 | 0 | n/a | 0 | 0 | 0 | 3 | 0 | 0 | 0 | 55.8 | 58.5 |

- **4 `no_mesh_geometry` files** (both `ThreeMFReader` and `lib3mf` return 0 triangles; not counted as `right`):
  - `3MFConsortium/lib3mf:Tests/TestFiles/Slice/Expected_Slice_Hierarchy.3mf` (0 build items)
  - `3MFConsortium/3mf-samples:examples/beam lattice/pyramid.3mf` (beam lattice only, 0 triangles)
  - `3MFConsortium/lib3mf:Tests/TestFiles/Volumetric/template.3mf` (volumetric level-set object, `has_non_mesh_object=true`)
  - `3MFConsortium/lib3mf:Tests/TestFiles/Volumetric/RadialRadiator.3mf` (volumetric level-set object, `has_non_mesh_object=true`)
- **1 `ref_unsupported` file:** `3MFConsortium/lib3mf:Tests/TestFiles/Production/2ProductionBoxes_OneSliceFile.3mf` — `lib3mf` rejects it on a Slice Extension `s:sliceref` rule, and `trimesh` 5.2.6 does not follow Production Extension `<item p:path="...">` references. Hand inspection of `3D/3dmodel.model`, `3D/box1.model`, and `3D/box2.model` confirmed `ThreeMFReader` read both parts (`12 + 13 = 25` triangles) accurately.
- **3 `refused_invalid` files** (genuinely invalid in both `lib3mf` and `trimesh`, cleanly refused with `FileParsingError` by `ThreeMFReader`): encrypted OPC stream (`keystore_compressed.3mf`), undefined XML prefix `ms` (`multiprop-metallic.3mf`), and duplicate `transform` attribute (`GEN-C-ADA-COMPONENT-TRANSFORM-0.3mf`).

---

## Wrong Cases (Hand-Traced) & Filed Issues

1. **`STLWriter` (ASCII) and `OFFWriter` fixed-15-decimal precision loss** — filed as [#3429](https://github.com/HarmenGrosseDeters/geometry3Sharp/issues/3429):
   - Unseen `main`: Thingi10K `106833` (`13,256` triangles) had `2,240` non-degenerate sliver triangles near `z = 1.11022e-16` collapsed to zero area by `MeshIOUtil.FormatFixed(x, 15)` (while `OBJ`, `PLY`, `3MF`, and binary `STL` preserved all of them).
   - Stress set: `20/20` wrong in `small_1e-6` (`max_rel_err = 5.0e-10`) and `20/20` wrong in `small_1e-12` (`max_rel_err = 5.0e-4`, `14,312` collapsed triangles across `14/20` models, `9/15` closed surfaces opened and `2/15` non-manifold).
2. **`ThreeMFReader` silently returns `IOCode.Ok` with `0` meshes on 3MF 0.93 files** — filed as [#3430](https://github.com/HarmenGrosseDeters/geometry3Sharp/issues/3430):
   - `3MFConsortium/lib3mf:Tests/TestFiles/CPP_UnitTests/Texture_093.3mf` (`unit="meter"`, `5,072` tris) and `Color_093.3mf` (`unit="meter"`, `4,300` tris) use the 3MF 0.93 namespace `http://schemas.microsoft.com/3dmanufacturing/2013/01`. `io/ThreeMFReader.cs` skips all elements outside `CoreNamespace` (`.../core/2015/02`) and returns `IOCode.Ok` with `FileUnit="millimeter"` and `0` meshes.

---

## Weakest Point of This Measurement

1. **3MF reference-reader split and lack of mirrored transforms in the random 100:** `30/92` compared 3MF files used `trimesh_fallback` (which checks unit, XML build-item count, and merged soup + volume rather than per-part geometry) because `lib3mf` rejects slicer OPC metadata (Bambu/Orca/Snapmaker), and `1` Production+Slice file (`2ProductionBoxes_OneSliceFile.3mf`) could not be judged automatically because `trimesh` drops `<item p:path>`. In addition, none of the 92 compared files happened to contain a negative-determinant (mirrored) transform, so mirroring in `ThreeMFReader` was exercised only by the synthetic canary and planted error #9.
2. **Writer tests cover default geometry options only:** vertex positions, triangles, and orientation were tested under `WriteOptions.Defaults` (plus `bWriteBinary` for STL/PLY); optional attributes (vertex normals, colors, UVs, OBJ groups/materials, multi-mesh output) were not part of Group A.

---

## Reproduction

```bash
# 1. Build C# driver (Release)
dotnet build benchmarks/FileWritersAnd3mfImport/FileWritersAnd3mfImport.csproj -c Release

# 2. Run unit tests (stdlib-only works; full 24-plant selfcheck runs when numpy/scipy/trimesh/lib3mf/lxml/networkx are installed)
python3 -m unittest benchmarks/FileWritersAnd3mfImport/test_run_group_a.py -v

# 3. Verify canaries & 24 planted errors (using a venv with numpy, scipy, trimesh, lib3mf, lxml, networkx)
python benchmarks/FileWritersAnd3mfImport/run_group_a.py selfcheck

# 4. Plan, fetch, run, and summarize locally (clean git tree required; choose any out-of-repo DATA directory)
python benchmarks/FileWritersAnd3mfImport/run_group_a.py plan-writers "$DATA" "$DATA/cases_writers.jsonl"
python benchmarks/FileWritersAnd3mfImport/run_group_a.py fetch-writers "$DATA" "$DATA/cases_writers.jsonl" --split main
python benchmarks/FileWritersAnd3mfImport/run_group_a.py run-writers "$DATA" "$DATA/cases_writers.jsonl" "$DATA/rows_writers_main.jsonl" --split main
python benchmarks/FileWritersAnd3mfImport/run_group_a.py summary-writers "$DATA/rows_writers_main.jsonl" --split main

python benchmarks/FileWritersAnd3mfImport/run_group_a.py plan-3mf "$DATA/cases_3mf.jsonl"
python benchmarks/FileWritersAnd3mfImport/run_group_a.py fetch-3mf "$DATA" "$DATA/cases_3mf.jsonl" --split main
python benchmarks/FileWritersAnd3mfImport/run_group_a.py run-3mf "$DATA" "$DATA/cases_3mf.jsonl" "$DATA/rows_3mf_main.jsonl" --split main
python benchmarks/FileWritersAnd3mfImport/run_group_a.py summary-3mf "$DATA/rows_3mf_main.jsonl" --split main
```

## Reading of all formats: `read_formats.py` (release check, #4098)

`StandardMeshReader` against `trimesh`, triangle by triangle: files that `trimesh` wrote in the 9 formats (`written`), and real files (`stl`, `obj` for all OBJ, OFF and PLY files of
Thingi10K, `glb` for web models). **Right**: every triangle of the file is there with the same direction, within 1e-6 of the diagonal, and none is added; triangles with two equal
corners, repeated ones and slivers (together below 1e-9 of the area) may go. A file with polygons, skins, morph targets or compressed meshes that differs gets `look`: there
`trimesh` can be the one that is wrong (it cuts a concave polygon as a fan). Files without a triangle (`both_empty`)
are not counted as right. Files that could not be fetched or judged stay in the column "of all files". A run with a missing file or shard gives no rate (exit code 3). Groups, materials, colours, normals and UVs are not compared.

```bash
S=benchmarks/FileWritersAnd3mfImport/read_formats.py
python $S plan cases.jsonl --kind written --first 8000 --count 100
python $S run cases.jsonl rows.jsonl --data /tmp/models         # each file is fetched, used and deleted
python $S summary rows.jsonl
python -m unittest benchmarks/FileWritersAnd3mfImport/test_read_formats.py
```

On GitHub: `.github/workflows/release-rates.yml` (manual), `what` = `read`, `write` (models that the runs above did not use: `first` 130) or `3mf` (`count` 180:
all files of the list; up to 70: files that the run above did not use). There, `clean` removes the texts of readers and programs from the rows, because they can quote a file.
