# MinkowskiConvolutionSpike

Bench/docs-only spike evaluating exact 3D **reduced convolution** (`FG-VC` boundary-edge decomposition + redundant-skipped `VG-FC` + strictly convex normal-cone `EG-EC` → exact 2D Cyrus-Beck planar union per `PlaneKey` with single-side dirty-polygon peeling → single `ExactMeshArrangement` → manifold patch grouping + iterative dangling-patch pruning → exact 3D `Orient3d` cell-graph classification) against PR #3080 Path 2b (`tree8`). Zero library or `.csproj` edits; `ExactMeshArrangement` is invoked via reflection (`SelfIntersections = true`, `RegionClipping = false`).

See [docs/design/MINKOWSKI_REDUCED_CONVOLUTION_SPIKE.md](../../docs/design/MINKOWSKI_REDUCED_CONVOLUTION_SPIKE.md) and [issue #3077](https://github.com/HarmenGrosseDeters/geometry3Sharp/issues/3077#issuecomment-7879551480).

**Verdict (Round 2): stopped, cause understood** — Round 2 resolved the coplanar `FG-VC` blowup (`PlanarUnion2D` with `fb=0` hit `14/14` Success in `0.85 s` median, `12.9×` faster than Path 2b) and lifted Suite 1 from `5/14` → `10/14` clean while completing `1601406.stl` (14,802 tris) cleanly in `78.9 s`, `129918.stl` in `0.65 s` (`30.8×`), `852088.stl` in `3.04 s` (`10.0×`), `tet` in `0.87 s` (`7.32×`), and `ico` in `0.96 s` (`8.27×`). It still misses the pre-registered `cube` 2 % bars (`10/14` clean, `2` timeouts, completed median `8.16 s` = `1.35×` vs Path 2b, `2/720` mem mismatches) due to `ExactMeshArrangement`'s `double`-only input boundary (forcing dirty-polygon peeling) and missing saddle-vertex `VG-FC` facets on `105338.stl` (`tet`/`ico`).

## Usage

```bash
dotnet run -c Release --project benchmarks/MinkowskiConvolutionSpike -- --canaries-only
dotnet run -c Release --project benchmarks/MinkowskiConvolutionSpike -- --dir <thingi10k-dir> --files "<csv>" --tool cube|tet|ico --scale 0.02 --max-tris 2500 --timeout-sec 60
```

## Round 2 Measured Results (2026-12-20, Release, `net10.0`)

No mesh files or local paths are committed; `<thingi10k-dir>` denotes the local STL directory.

### Procedural Canaries (`--canaries-only`)

| Canary | TrisG | ExpectedVol | Superset (FG/VG/EG;P/fb) | ArrOut | Dedup (bE) | Patches/Cells (kept/flip/tiny) | Status | ms (conv/arr/cls/tot) | OutTris | Clean | Vol | RelVolErr | SupErr | Mem |
|---|---:|---:|---|---:|---:|---|---|---:|---:|---|---:|---:|---:|---|
| `cube+cube` | 12 | `8` | 12 (60/0/96;6/0) | 12 | 12 (0) | 1/2 (1/0/0) | `Success` | 178 (88/19/69) | 12 | clean | `8` | `0.00E+00` | `0.00E+00` | 0/60 |
| `lshape+cube` | 24 | `5.078125` | 20 (104/0/152;8/0) | 36 | 36 (0) | 1/2 (1/0/0) | `Success` | 33 (5/15/11) | 30 | clean | `5.078125` | `0.00E+00` | `4.44E-16` | 0/60 |
| `hollowbox+smallcube` | 24 | `87.75` | 72 (120/48/96;18/0) | 168 | 168 (0) | 10/20 (2/0/0) | `Success` | 82 (6/19/56) | 24 | clean | `87.75` | `0.00E+00` | `8.88E-16` | 0/60 |
| `hollowbox+largecube` | 24 | `343` | 36 (120/48/96;18/0) | 228 | 228 (0) | 81/30 (1/0/0) | `Success` | 29 (7/3/18) | 12 | clean | `343` | `0.00E+00` | `1.78E-15` | 0/60 |
| `sphere300+cube` (5 %, `CubeMapping`) | 300 | n/a | 300 (540/0/288;246/0) | 300 | 300 (0) | 1/2 (1/0/0) | `Success` | 110 (100/3/5) | 300 | clean | `5.731999436` | `0.00E+00` | `2.22E-16` | 0/60 |
| `sphere300+ico12` (5 %, `CubeMapping`) | 300 | n/a | 524 (372/32/264;338/0) | 652 | 564 (0) | 1/2 (1/0/0) | `Success` | 235 (189/35/10) | 564 | clean | `5.036986351` | `0.00E+00` | `4.44E-16` | 0/60 |

### 14 Thingi10K Models `<= 2,500` Triangles (`--tool cube --scale 0.02 --timeout-sec 60`)

| Model | Tris | Superset (FG/VG/EG;P/fb) | ArrOut | Dedup (bE) | Patches/Cells (kept/flip/tiny) | Status | ms (conv/arr/cls/tot) | OutTris | Clean | Vol | SupErr | Mem |
|---|---:|---|---:|---:|---|---|---:|---:|---|---:|---:|---|
| `105338.stl` | 1044 | 1874 (2828/194/2978;636/2) | 79234 | 13623 (0) | 3/3 (2/0/0) | `Success` | 5017 (1533/2966/518) | 2656 | clean | `4213.049682` | `7.11E-15` | 0/60 |
| `89518.stl` | 1048 | 2752 (1312/56/1620;1635/3) | 28067 | 16096 (0) | 273/93 (3/0/0) | `Success` | 1017 (160/387/468) | 5896 | clean | `47922.33492` | `7.11E-15` | 0/60 |
| `106705.stl` | 1090 | 5384 (3358/184/3966;942/3) | 262712 | 46856 (0) | 31/15 (10/0/0) | `Success` | 8788 (485/4021/4280) | 42794 | clean | `24331.62048` | `1.42E-14` | 0/60 |
| `212133.stl` | 1152 | 4840 (2832/444/3336;942/9) | 77311 | 22106 (0) | 1/2 (1/0/0) | `Success` | 2803 (381/1116/1304) | 18008 | clean | `0.254230375` | `2.22E-16` | 0/60 |
| `107068.stl` | 1214 | 1368 (4416/234/5164;269/0) | 5237 | 4089 (0) | 15/16 (3/0/0) | `Success` | 621 (485/72/64) | 1884 | clean | `32209.87803` | `1.42E-14` | 0/60 |
| `196194.stl` | 1254 | 3778 (3564/428/3000;884/3) | 719922 | 68500 (1103) | 906/86 (264/55/0) | `Success` | 22468 (674/14246/7547) | 46915 | not closed | `16932.65464` | `6.39E-14` | 1/60 |
| `1120771.stl` | 1416 | 0 | 0 | 0 (0) | 0/0 | `Timeout` | 60000 | 0 | — | 0 | `0.00E+00` | 0/0 |
| `904481.stl` | 1520 | 6207 (4018/634/5320;1309/5) | 187266 | 43454 (1164) | 604/150 (293/18/0) | `Success` | 12525 (804/4121/7598) | 29104 | not closed | `42787.55005` | `4.26E-14` | 1/60 |
| `40614.stl` | 1544 | 7006 (4632/112/5494;1188/1) | 891891 | 108284 (0) | 12/5 (4/0/0) | `Success` | 47091 (1392/22888/22810) | 105364 | clean | `20398.98611` | `1.42E-14` | 0/60 |
| `44058.stl` | 1732 | 11896 (6880/256/8496;471/3) | 727713 | 127147 (0) | 1/2 (1/0/0) | `Success` | 59483 (1475/12483/45524) | 123286 | clean | `9615.918162` | `3.55E-15` | 0/60 |
| `129892.stl` | 1784 | 3060 (1790/36/1272;2386/0) | 7201 | 7201 (0) | 34/13 (1/0/0) | `Success` | 325 (152/39/133) | 4190 | clean | `0.07567439904` | `8.88E-16` | 0/60 |
| `78324.stl` | 2278 | 0 | 0 | 0 (0) | 0/0 | `Timeout` | 60000 | 0 | — | 0 | `0.00E+00` | 0/0 |
| `110370.stl` | 2346 | 6573 (3758/362/3440;2981/7) | 212317 | 49746 (0) | 226/82 (16/0/0) | `Success` | 7526 (484/3670/3371) | 21820 | clean | `1477.462175` | `7.11E-15` | 0/60 |
| `98019.stl` | 2484 | 6472 (5690/1488/3990;749/3) | 449750 | 72490 (0) | 352/120 (21/0/0) | `Success` | 20519 (928/9533/10057) | 32520 | clean | `2054.095188` | `1.78E-15` | 0/60 |

Summary: `12/14` Success, `10/14` clean, completed median `8157.0 ms`, max `59483 ms`, mem mismatches `2/720` (`196194.stl`: `dropped=853 bEdges=1053 nmEdges=0`; `904481.stl`: `dropped=1878 bEdges=2012 nmEdges=0`).

### Curved Scaling-Knee Models (`--tool cube --scale 0.02 --timeout-sec 90`)

| Model | Tris | Superset (FG/VG/EG;P/fb) | ArrOut | Dedup (bE) | Patches/Cells (kept/flip/tiny) | Status | ms (conv/arr/cls/tot) | OutTris | Clean | Vol | SupErr | Mem |
|---|---:|---|---:|---:|---|---|---:|---:|---|---:|---:|---|
| `112230.stl` | 2692 | 9953 (10668/1234/8872;641/92) | 512681 | 147192 (0) | 3116/954 (287/2/0) | `Success` | 50323 (1766/9367/39189) | 12629 | not closed | `44882.54359` | `1.42E-14` | 0/60 |
| `129918.stl` | 3536 | 4546 (3536/36/974;4033/0) | 7483 | 7483 (0) | 1/2 (1/0/0) | `Success` | 649 (369/87/193) | 5522 | clean | `0.04284133926` | `1.78E-15` | 0/60 |
| `852088.stl` | 5434 | 7095 (6460/20/2134;5428/1) | 72746 | 19315 (0) | 1/2 (1/0/0) | `Success` | 3038 (723/1177/1137) | 18574 | clean | `72406.64674` | `1.42E-14` | 0/60 |
| `1601406.stl` | 14802 | 33729 (17678/986/16826;21812/9) | 469864 | 178112 (0) | 584/226 (25/0/0) | `Success` | 78862 (1773/6816/70271) | 54302 | clean | `2363105.66` | `5.68E-14` | 0/58 |

Summary: `4/4` Success, `3/4` clean, median `26680.5 ms`, max `78862 ms`, mem mismatches `0/238` (`112230.stl`: `dropped=17 bEdges=21 nmEdges=0`).

### Alternate Tools (`tet` and `ico`, 4 models `<= 1,160` tris, `--scale 0.02 --timeout-sec 60`)

| Tool | Model | Tris | Superset (FG/VG/EG;P/fb) | ArrOut | Dedup (bE) | Patches/Cells (kept/flip/tiny) | Status | ms (conv/arr/cls/tot) | OutTris | Clean | Vol | SupErr | Mem |
|---|---|---:|---|---:|---:|---|---|---:|---:|---|---:|---:|---|
| `tet` | `105338.stl` | 1044 | 1409 (1938/14/840;671/2) | 4860 | 3043 (109) | 19/9 (5/0/0) | `Success` | 963 (436/212/315) | 1639 | not closed | `4178.562133` | `3.55E-15` | 0/60 |
| `tet` | `89518.stl` | 1048 | 1972 (1130/12/842;1402/2) | 12363 | 11658 (0) | 56/24 (3/0/0) | `Success` | 783 (131/156/494) | 3088 | clean | `47348.52657` | `7.11E-15` | 0/60 |
| `tet` | `106705.stl` | 1090 | 3010 (1694/36/1364;1044/2) | 17762 | 9462 (0) | 28/11 (1/0/0) | `Success` | 1174 (270/402/501) | 6412 | clean | `23517.34837` | `7.11E-15` | 0/60 |
| `tet` | `212133.stl` | 1152 | 2285 (1696/8/1090;1008/3) | 7068 | 5289 (0) | 1/2 (1/0/0) | `Success` | 371 (129/83/158) | 3524 | clean | `0.2491993873` | `2.22E-16` | 0/60 |
| `ico` | `105338.stl` | 1044 | 1759 (1920/74/1298;910/1) | 3565 | 3044 (200) | 26/16 (5/0/0) | `Success` | 905 (558/150/196) | 1998 | not closed | `3934.8712` | `3.55E-15` | 0/60 |
| `ico` | `89518.stl` | 1048 | 2672 (1154/58/1642;1833/0) | 10964 | 10938 (0) | 27/12 (2/0/0) | `Success` | 1127 (200/172/754) | 4850 | clean | `44686.02938` | `7.11E-15` | 0/59 |
| `ico` | `106705.stl` | 1090 | 4202 (1842/222/2446;1598/3) | 14770 | 10199 (0) | 4/3 (1/0/0) | `Success` | 1012 (346/328/337) | 6862 | clean | `20595.06981` | `7.11E-15` | 0/60 |
| `ico` | `212133.stl` | 1152 | 3031 (1872/46/1864;1363/3) | 7819 | 6436 (0) | 1/2 (1/0/0) | `Success` | 544 (267/137/139) | 4342 | clean | `0.2298341085` | `2.22E-16` | 0/60 |

Summary: `tet` `4/4` Success, `3/4` clean, median `873.0 ms`, `0/240` mem mismatches; `ico` `4/4` Success, `3/4` clean, median `958.5 ms`, `0/239` mem mismatches.

## Diagnostic Ablations & Round 1 Baseline

- **Pre-peel `PlanarUnion2D` (`fb = 0`, rounding `ep.W > 1` directly to `double`):** Suite 1 (`cube` 2 %) ran `14/14` Success in **`852 ms` median** (`12.9×` faster than Path 2b, max `2,093 ms`) and `1601406.stl` in **`17.80 s`**, but only `3/14` were clean (`189/840` mem mismatches) because `ep.W > 1` rounding cracks leaked exterior into interior cells (isolated on `89518.stl`: `4/1,635` planes, `5` non-integer vertices; skipping those 4 planes immediately restored `clean`, `Vol = 47,922.33492`, `0/60` mem).
- **Saddle-vertex `VG-FC` (`105338.stl` `tet`/`ico`):** both `MINK_ALL_VG=1` and a broad `gVertHasReflexEdge` + `hasPosFace` rule fixed `105338.stl` (`tet`: `clean`, `Vol = 4185.305541`, `2.63 s`; `ico`: `clean`, `Vol = 3934.651447`, `3.65 s`; `0/60` mem), confirming the `0.001`-rad concave-crease diagnosis, but the broad heuristic inflated `VG-FC` (`129892.stl`: `36` → `5,570`, `31.5 s`, `5` Suite 1 timeouts) and was reverted.
- **Round 1 baseline (`8316c69f`, no `PlanarUnion2D`, no cell graph):** Suite 1 `7/14` Success (`7` Timeout `> 60 s`), `5/14` clean, completed median `23,581 ms`, mem `1/420`; `129918.stl` `1,518 ms`; `852088.stl` `43,727 ms`; `112230.stl` / `1601406.stl` Timeout `> 45 s`; `tet` median `2,050.5 ms` (`3/4` clean); `ico` median `1,888.0 ms` (`3/4` clean).
