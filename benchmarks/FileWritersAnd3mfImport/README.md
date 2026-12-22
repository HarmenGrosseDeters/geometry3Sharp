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

Every run starts with `run_selfcheck()` verifying **2 known-answer canaries** (a local + UTM-shifted writer box checking exact round-trip and expected `stl_bin` format-limit collapse/opening, and a 2-part inch `.3mf` with translation + mirrored component) and **12 planted errors**:

1. Missing triangle (`obj`)
2. Flipped triangle winding (`obj`)
3. Vertex shifted beyond double tolerance (`obj`)
4. Extra duplicate triangle (`obj`)
5. Truncated coordinate precision (`obj` rounded to `1e-5`)
6. Coarser-than-`float32` binary STL at UTM coordinates
7. 3MF wrong unit / unscaled coordinates
8. 3MF missing build part
9. 3MF unflipped mirrored component winding
10. 3MF dropped part translation
11. Writer fixed-decimal collapse of a `1e-16` sliver in `off` (format allows scientific notation)
12. Writer fixed-decimal non-manifold edge pinch merging two closed boxes `2e-16` apart (`off`, 0 collapsed triangles)

### Verdicts

- **Writers:** `right` means identical triangle count, preserved orientation (modulo cyclic vertex shift), positions within format precision (`1e-12 * max(|v|, diag)` for double/text formats, exact `float32` for `stl_bin`, `2 * ULP_f32(max(|v - origin|, diag)) + 16 * eps64 * max(|v|, diag)` for `gltf`/`glb`, with `diag` and `origin` computed over triangle-referenced vertices), `lib3mf` conformance (triangle count and `millimeter` unit) for `3mf`, and no triangle collapse, surface opening, or non-manifold pinching beyond what best-achievable format quantization (`T_quant`) causes. Collapses/openings/non-manifold edges caused solely by format quantization (`stl_bin`, `gltf`/`glb`) are counted separately as `format_limit_*`. Regressions beyond `T_quant` are `wrong` (`writer_precision_collapse`, `writer_precision_opened`, `writer_precision_nonmanifold`).
- **3MF import:** `right` means `IOCode.Ok` matching the independent reader on unit, build-item part count, triangle sets (within `1e-5 * max(diag, |v|)` in mm), orientation, and signed volume (matching sign above `1e-6 * diag^3` and within `max(1e-4 * |V|, 1e-6 * diag^3)`). Under `lib3mf` (`66/97` valid files), checks run per build item and on the merged mesh; under `trimesh_fallback` (`31/97` valid files), checks validate unit, XML build-item count, and merged triangle soup + volume (post-review hardening also marks Production `p:path` files yielding 0 triangles in `trimesh` as `ref_unsupported` to prevent silent `0 == 0` false passes). Files rejected by both `lib3mf` and `trimesh` and also refused by `ThreeMFReader` are reported separately as `refused_invalid`.

---

## Sample Selection & Provenance

- **Writers (Thingi10K, SplitMix64 seed `2026122201`):** drawn from Thingi10K models with `1 <= num_faces <= 200,000`, excluding 26 development IDs referenced in `tests/` or `PlaneCutThingi`. `idx 0..9` = pilot (excluded from main results after pilot judge refinements), `idx 10..109` = 100 unseen random models (`main`), `idx 110..129` = 20 separate unseen models (`stress`) evaluated under four regimes:
  - `far_utm`: translate by `+(500000, 5600000, 350)`
  - `far_1e7`: translate by `+(1e7, -1e7, 1e7)`
  - `small_1e-6`: center and scale bounding-box diagonal to `1e-6`
  - `small_1e-12`: center and scale bounding-box diagonal to `1e-12`
- **3MF import (SplitMix64 seed `2026122202`):** drawn from 12 pinned permissive GitHub repositories (BSD-2-Clause and MIT) plus 1 CC-BY-4.0 Hugging Face dataset, deduplicated by content SHA, excluding filenames matching `(negative|mustfail|invalid|malformed|corrupt|not_unique|fail|fuzz/corpus)`. `idx 0..9` = pilot (excluded from main), `idx 10..109` = 100 unseen files (`60` BSD-2-Clause, `40` MIT; `41` `real_slicer_cad`, `43` `lib3mf_tests`, `16` `consortium_examples`).
  - Repositories represented in the unseen 100: `3MFConsortium/lib3mf` (43), `DVOpenLabs/snapmaker-studio` (25), `3MFConsortium/3mf-samples` (15), `SamiSalah221/3mf-to-glb` (4), `sevagjb/PrintView3D` (4), `mikedh/trimesh` (3), `bdlucas1/diff3d` (2), `HPInc/go3mf` (1), `akshaymaloo/filament` (1), `mrdoob/three.js` (1), `sscargal/lib3mf-rs` (1).
  - Feature coverage among the 97 valid unseen files: units `millimeter` (90), `meter` (5), `inch` (2); multi-part build items (20); non-identity transforms (55); nested components (17); mirrored transforms (0 — tested by canary only); triangle counts `0` to `896,187` (total `2,783,546` triangles).

---

## Results (`master` commit `43984415eb5964b03947f97af16e81b09ffe7313`)

All runs executed locally on Linux (`net10.0`, Release). Time limits: `600 s` per Thingi10K model (all 9 writers), `120 s` per `.3mf` file. Pilot runs (10 + 10) are excluded from the numbers below because the judge was refined after the pilot (adding `writer_precision_collapse` vs `T_quant` and the `trimesh` fallback for non-core slicer OPC metadata).

### 1. Writers — 100 Unseen Random Thingi10K Models (`main`, regime `none`)

100/100 loaded (`99` STL, `1` OBJ; `12` to `161,822` triangles, total `1,737,170` triangles; `93` closed). End-to-end case time (load + 9 writers + 9 independent reads/judges): median `0.79 s`, slowest `25.11 s`.

| Format | Total | Right | Right % (95% Wilson) | Wrong | Refused | Timeout | Crash | Format-limit collapsed | Format-limit opened | Format-limit nonmanifold | Median write ms | Slowest write ms |
|---|---:|---:|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| `obj` | 100 | 100 | 100.0% (96.3–100.0%) | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 37.6 | 402.8 |
| `stl_ascii` | 100 | 99 | 99.0% (94.6–99.8%) | 1 | 0 | 0 | 0 | 0 | 0 | 0 | 50.2 | 1380.8 |
| `stl_bin` | 100 | 100 | 100.0% (96.3–100.0%) | 0 | 0 | 0 | 0 | 2 | 0 | 0 | 15.6 | 119.8 |
| `off` | 100 | 99 | 99.0% (94.6–99.8%) | 1 | 0 | 0 | 0 | 0 | 0 | 0 | 13.8 | 201.7 |
| `ply_ascii` | 100 | 100 | 100.0% (96.3–100.0%) | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 22.1 | 178.9 |
| `ply_bin` | 100 | 100 | 100.0% (96.3–100.0%) | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 4.9 | 45.7 |
| `3mf` | 100 | 100 | 100.0% (96.3–100.0%) | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 43.8 | 780.1 |
| `gltf` | 100 | 100 | 100.0% (96.3–100.0%) | 0 | 0 | 0 | 0 | 6 | 0 | 0 | 14.1 | 109.2 |
| `glb` | 100 | 100 | 100.0% (96.3–100.0%) | 0 | 0 | 0 | 0 | 6 | 0 | 0 | 3.8 | 53.0 |

- `obj`, `ply_ascii`, `ply_bin`, `3mf`: `0.0` max relative coordinate error across all 100 models (bit-exact `float64` round-trip) and `0` collapsed triangles.
- Format-limit collapses on `main`: `stl_bin` collapsed `3` triangles across `2` models (`1452670`: 2, `186554`: 1); `gltf`/`glb` collapsed `2,250` triangles across `6` models (`106833`: 2,240 due to centering around `z = 0.55`, plus `79518`: 3, `54431`: 3, `76255`: 2, `1452670`: 1, `186554`: 1); `0` closed surfaces opened or became non-manifold.

### 2. Writers — Far-From-Origin & Very-Small Stress Group (20 Separate Models × 4 Regimes)

20/20 loaded (`133,276` total triangles; `18` closed). Zero timeouts, zero crashes, zero refusals across all 720 format writes.

#### `far_utm` (`+(500000, 5600000, 350)`) and `far_1e7` (`+(1e7, -1e7, 1e7)`)

| Regime | Format | Total | Right | Right % (95% Wilson) | Wrong | Format-limit collapsed (models / tris) | Format-limit opened | Format-limit nonmanifold | Median write ms | Slowest write ms |
|---|---|---:|---:|---|---:|---|---:|---:|---:|---:|
| `far_utm` | `obj`, `stl_ascii`, `off`, `ply_ascii`, `ply_bin`, `3mf` | 20 | 20 | 100.0% (83.9–100.0%) | 0 | 0 / 0 | 0 | 0 | 3.0–34.2 | 31.9–580.3 |
| `far_utm` | `stl_bin` | 20 | 20 | 100.0% (83.9–100.0%) | 0 | 17 / 4,601 | 0 | 6 | 7.5 | 89.8 |
| `far_utm` | `gltf` / `glb` | 20 | 20 | 100.0% (83.9–100.0%) | 0 | 2 / 3 | 0 | 0 | 12.5 / 2.7 | 75.6 / 45.7 |
| `far_1e7` | `obj`, `stl_ascii`, `off`, `ply_ascii`, `ply_bin`, `3mf` | 20 | 20 | 100.0% (83.9–100.0%) | 0 | 0 / 0 | 0 | 0 | 3.4–36.0 | 32.1–728.3 |
| `far_1e7` | `stl_bin` | 20 | 20 | 100.0% (83.9–100.0%) | 0 | 20 / 89,489 | 0 | 10 | 9.1 | 62.0 |
| `far_1e7` | `gltf` / `glb` | 20 | 20 | 100.0% (83.9–100.0%) | 0 | 2 / 2 | 0 | 0 | 12.7 / 3.3 | 70.7 / 57.0 |

- In `far_utm` and `far_1e7`, `gltf`/`glb` center positions into local `float32` plus a `float64` node translation, keeping `max_rel_err <= 3.41e-13` and `0` non-manifold surfaces, while binary STL's global `float32` collapses `4,601` triangles (`far_utm`) and `89,489 / 133,276` triangles (`far_1e7`, turning `10/18` closed surfaces non-manifold). Because vertex-consistent rounding preserves mod-2 boundary chains, closed surfaces pinch into non-manifold edges rather than gaining open boundary edges unless every triangle collapses.

#### `small_1e-6` (`diag = 1e-6`) and `small_1e-12` (`diag = 1e-12`)

| Regime | Format | Total | Right | Right % (95% Wilson) | Wrong | Format-limit collapsed (models / tris) | Max relative error range | Median write ms | Slowest write ms |
|---|---|---:|---:|---|---:|---|---|---:|---:|
| `small_1e-6` | `obj`, `ply_ascii`, `ply_bin`, `3mf` | 20 | 20 | 100.0% (83.9–100.0%) | 0 | 0 / 0 | `0.0` | 2.8–33.4 | 29.8–391.1 |
| `small_1e-6` | `stl_bin`, `gltf`, `glb` | 20 | 20 | 100.0% (83.9–100.0%) | 0 | 1 / 1 | `1.27e-8–1.42e-8` | 2.7–11.8 | 47.7–75.1 |
| `small_1e-6` | `stl_ascii` / `off` | 20 | 0 | 0.0% (0.0–16.1%) | **20** | n/a (writer defect: 1 / 1) | `4.78e-10–5.00e-10` | 23.4 / 5.5 | 485.6 / 61.8 |
| `small_1e-12` | `obj`, `ply_ascii`, `ply_bin`, `3mf` | 20 | 20 | 100.0% (83.9–100.0%) | 0 | 0 / 0 | `0.0` | 2.9–34.4 | 33.9–399.4 |
| `small_1e-12` | `stl_bin`, `gltf`, `glb` | 20 | 20 | 100.0% (83.9–100.0%) | 0 | 1 / 4 | `1.31e-8–2.53e-8` | 2.7–11.8 | 46.6–76.4 |
| `small_1e-12` | `stl_ascii` / `off` | 20 | 0 | 0.0% (0.0–16.1%) | **20** | n/a (writer defect: 14 / 14,312; 4 closed non-manifold) | `4.84e-4–5.00e-4` | 23.3 / 6.0 | 540.7 / 66.5 |

End-to-end stress case times (median / slowest): `far_utm` `0.50 s / 6.92 s`, `far_1e7` `0.54 s / 7.21 s`, `small_1e-6` `0.54 s / 12.07 s`, `small_1e-12` `0.56 s / 7.78 s`.

### 3. 3MF Import — 100 Unseen Real Permissive `.3mf` Files (`main`)

Reference readers used: `lib3mf` = `66`, `trimesh_fallback` = `31`, `none` (invalid in both) = `3`. End-to-end case time: median `0.18 s`, slowest `15.01 s`.

| Group | Files | Valid in ref | Right | Right % of valid (95% Wilson) | Wrong | Refused (valid) | Refused (invalid) | Timeout | Crash | Median read ms | Slowest read ms |
|---|---:|---:|---:|---|---:|---:|---:|---:|---:|---:|---:|
| `all` | 100 | 97 | 94 | 96.9% (91.3–98.9%) | 3 | 0 | 3 | 0 | 0 | 83.9 | 2511.7 |
| `consortium_examples` | 16 | 15 | 15 | 100.0% (79.6–100.0%) | 0 | 0 | 1 | 0 | 0 | 121.3 | 1061.2 |
| `lib3mf_tests` | 43 | 41 | 38 | 92.7% (80.6–97.5%) | 3 | 0 | 2 | 0 | 0 | 80.5 | 797.8 |
| `real_slicer_cad` | 41 | 41 | 41 | 100.0% (91.4–100.0%) | 0 | 0 | 0 | 0 | 0 | 86.2 | 2511.7 |

The 3 `refused_invalid` files were confirmed genuinely invalid in both `lib3mf` and `trimesh` (and cleanly refused with `FileParsingError` by `ThreeMFReader`): encrypted OPC stream (`keystore_compressed.3mf`), undefined XML prefix `ms` (`multiprop-metallic.3mf`), and duplicate `transform` attribute (`GEN-C-ADA-COMPONENT-TRANSFORM-0.3mf`).

---

## Wrong Cases (Hand-Traced) & Filed Issues

1. **`STLWriter` (ASCII) and `OFFWriter` fixed-15-decimal precision loss** — filed as [#3429](https://github.com/HarmenGrosseDeters/geometry3Sharp/issues/3429):
   - Unseen `main`: Thingi10K `106833` (`13,256` triangles) had `2,240` non-degenerate sliver triangles near `z = 1.11022e-16` collapsed to zero area by `MeshIOUtil.FormatFixed(x, 15)` (while `OBJ`, `PLY`, `3MF`, and binary `STL` preserved all of them).
   - Stress set: `20/20` wrong in `small_1e-6` (`max_rel_err = 5.0e-10`) and `20/20` wrong in `small_1e-12` (`max_rel_err = 5.0e-4`, `14,312` collapsed triangles across `14/20` models, `4/18` closed surfaces non-manifold).
2. **`ThreeMFReader` silently returns `IOCode.Ok` with `0` meshes on 3MF 0.93 files** — filed as [#3430](https://github.com/HarmenGrosseDeters/geometry3Sharp/issues/3430):
   - `3MFConsortium/lib3mf:Tests/TestFiles/CPP_UnitTests/Texture_093.3mf` (`unit="meter"`, `5,072` tris) and `Color_093.3mf` (`unit="meter"`, `4,300` tris) use the 3MF 0.93 namespace `http://schemas.microsoft.com/3dmanufacturing/2013/01`. `io/ThreeMFReader.cs` skips all elements outside `CoreNamespace` (`.../core/2015/02`) and returns `IOCode.Ok` with `FileUnit="millimeter"` and `0` meshes.
3. **Judge-fallback false alarm (not a `ThreeMFReader` defect):**
   - `3MFConsortium/lib3mf:Tests/TestFiles/Production/2ProductionBoxes_OneSliceFile.3mf` was scored `wrong` (`total_tris_mismatch: 25!=0`) by the frozen judge, but hand inspection of the package XML (`3D/3dmodel.model`, `3D/box1.model`, `3D/box2.model`) confirmed that `ThreeMFReader` read both Production Extension parts accurately (`2` parts, `12 + 13 = 25` triangles, exact translations and coordinates). `lib3mf` rejected the file on a Slice Extension `s:sliceref` rule, and the `trimesh` 5.2.6 fallback does not follow Production Extension `p:path` references, returning `0` triangles. The frozen pre-registered score (`94/97`) is kept unmodified; confirmed library defects on valid files are `2/97` (`97.9%` if excluding this judge-fallback false alarm).

---

## Weakest Point of This Measurement

1. **3MF reference reader gap on multi-part Production + Slice files and lack of mirrored transforms in the random 100:** `31/97` valid 3MF files required `trimesh` fallback because `lib3mf` rejects slicer OPC metadata (Bambu/Orca/Snapmaker); `trimesh` does not follow Production Extension `p:path` sub-models, which caused the single false alarm on `2ProductionBoxes_OneSliceFile.3mf`. In addition, none of the 97 valid randomly sampled 3MF files happened to contain a negative-determinant (mirrored) transform, so mirroring in `ThreeMFReader` was exercised only by the synthetic canary and planted error #9.
2. **Writer tests cover default geometry options only:** vertex positions, triangles, and orientation were tested under `WriteOptions.Defaults` (plus `bWriteBinary` for STL/PLY); optional attributes (vertex normals, colors, UVs, OBJ groups/materials, multi-mesh output) were not part of Group A.

---

## Reproduction

```bash
# 1. Build C# driver (Release)
dotnet build benchmarks/FileWritersAnd3mfImport/FileWritersAnd3mfImport.csproj -c Release

# 2. Run unit tests (stdlib-only works; full selfcheck runs when numpy/scipy/trimesh/lib3mf/lxml/networkx are installed)
python3 -m unittest benchmarks/FileWritersAnd3mfImport/test_run_group_a.py -v

# 3. Verify canaries & 12 planted errors (using a venv with numpy, scipy, trimesh, lib3mf, lxml, networkx)
python benchmarks/FileWritersAnd3mfImport/run_group_a.py selfcheck

# 4. Plan, fetch, run, and summarize locally (choose any out-of-repo DATA directory)
python benchmarks/FileWritersAnd3mfImport/run_group_a.py plan-writers "$DATA" "$DATA/cases_writers.jsonl"
python benchmarks/FileWritersAnd3mfImport/run_group_a.py fetch-writers "$DATA" "$DATA/cases_writers.jsonl" --split main
python benchmarks/FileWritersAnd3mfImport/run_group_a.py run-writers "$DATA" "$DATA/cases_writers.jsonl" "$DATA/rows_writers_main.jsonl" --split main
python benchmarks/FileWritersAnd3mfImport/run_group_a.py summary-writers "$DATA/rows_writers_main.jsonl" --split main

python benchmarks/FileWritersAnd3mfImport/run_group_a.py plan-3mf "$DATA/cases_3mf.jsonl"
python benchmarks/FileWritersAnd3mfImport/run_group_a.py fetch-3mf "$DATA" "$DATA/cases_3mf.jsonl" --split main
python benchmarks/FileWritersAnd3mfImport/run_group_a.py run-3mf "$DATA" "$DATA/cases_3mf.jsonl" "$DATA/rows_3mf_main.jsonl" --split main
python benchmarks/FileWritersAnd3mfImport/run_group_a.py summary-3mf "$DATA/rows_3mf_main.jsonl" --split main
```
