# MinkowskiConvolutionSpike

Bench/docs-only spike evaluating exact 3D **reduced convolution** (`FG-VC` + locally extremal `VG-FC` + strictly convex normal-cone `EG-EC` → single `ExactMeshArrangement` → manifold patch grouping → membership oracle classification) against PR #3080 Path 2b (`tree8`). Zero library or `.csproj` edits; `ExactMeshArrangement` is invoked via reflection (`SelfIntersections = true`, `RegionClipping = false`).

See [docs/design/MINKOWSKI_REDUCED_CONVOLUTION_SPIKE.md](../../docs/design/MINKOWSKI_REDUCED_CONVOLUTION_SPIKE.md) and [issue #3077](https://github.com/HarmenGrosseDeters/geometry3Sharp/issues/3077#issuecomment-7879551480).

**Verdict: stopped, cause understood** — `FG-VC` per-triangle coplanar expansion blows up `ExactMeshArrangement` on axis-aligned CAD models paired with a `cube` tool (`7/14` timed out `> 60 s`, `5/14` clean, `1/420` mem mismatch), while `tet` (`3.12×`), `ico` (`4.20×`), `sphere300` (`4.8×–10.4×`), and truly curved `129918.stl` (`13.1×`, `1.52 s` vs `19.97 s`) are much faster than Path 2b.

## Usage

```bash
dotnet run -c Release --project benchmarks/MinkowskiConvolutionSpike -- --canaries-only
dotnet run -c Release --project benchmarks/MinkowskiConvolutionSpike -- --dir <thingi10k-dir> --files "<csv>" --tool cube|tet|ico --scale 0.02 --max-tris 2500 --timeout-sec 60
```

## Measured Results (2026-12-20, Release, `net10.0`)

No mesh files or local paths are committed; `<thingi10k-dir>` denotes the local STL directory.

### Procedural Canaries (`--canaries-only`)

| Canary | TrisG | ExpectedVol | Superset (FG/VG/EG) | ArrOut | Dedup | Patches (kept/flip/amb) | Status | ms (conv/arr/cls) | OutTris | Clean | Vol | RelVolErr | SupErr | Mem |
|---|---:|---:|---|---:|---:|---|---|---:|---:|---|---:|---:|---:|---|
| `cube+cube` | 12 | `8` | 100 (36/48/16) | 544 | 172 | 1 (1/0/0) | `Success` | 208 (54/84/68) | 172 | clean | `8` | `0.00E+00` | `0.00E+00` | 0/60 |
| `lshape+cube` | 24 | `5.078125` | 297 (73/72/152) | 4558 | 1196 | 3 (1/0/0) | `Success` | 170 (2/145/21) | 1144 | clean | `5.078125` | `0.00E+00` | `4.44E-16` | 0/60 |
| `hollowbox+smallcube` | 24 | `87.75` | 264 (72/96/96) | 3002 | 1038 | 39 (7/0/0) | `Success` | 150 (2/54/93) | 722 | clean | `87.75` | `8.10E-16` | `8.88E-16` | 0/60 |
| `hollowbox+largecube` | 24 | `343` | 264 (72/96/96) | 3496 | 1068 | 81 (1/0/0) | `Success` | 116 (2/69/44) | 624 | clean | `343` | `0.00E+00` | `1.78E-15` | 0/60 |
| `sphere300+cube` (5 %, `CubeMapping`) | 300 | n/a | 734 (420/48/266) | 4488 | 1654 | 1 (1/0/0) | `Success` | 286 (59/173/53) | 1654 | clean | `5.731999436` | `0.00E+00` | `2.22E-16` | 0/60 |
| `sphere300+ico12` (5 %, `CubeMapping`) | 300 | n/a | 626 (336/32/258) | 1192 | 792 | 1 (1/0/0) | `Success` | 290 (243/33/12) | 792 | clean | `5.036986351` | `0.00E+00` | `4.44E-16` | 0/60 |

### 14 Thingi10K Models `<= 2,500` Triangles (`--tool cube --scale 0.02 --timeout-sec 60`)

| Model | Tris | Superset (FG/VG/EG) | ArrOut | Dedup | Patches (kept/flip/amb) | Status | ms (conv/arr/cls) | OutTris | Clean | Vol | SupErr | Mem |
|---|---:|---|---:|---:|---|---|---:|---:|---|---:|---:|---|
| `105338.stl` | 1044 | 6212 (2416/886/2910) | 1195307 | 106962 | 28 (7/0/0) | `Success` | 41323 (283/28266/12773) | 93632 | clean | `4213.049682` | `7.11E-15` | 0/60 |
| `89518.stl` | 1048 | 2918 (1204/112/1602) | 46121 | 18981 | 806 (13/0/0) | `Success` | 1326 (83/751/490) | 8650 | clean | `47922.33492` | `7.11E-15` | 0/60 |
| `106705.stl` | 1090 | 7225 (2667/757/3801) | 740642 | 90415 | 392 (14/0/0) | `Success` | 23581 (109/13857/9614) | 82749 | not closed | `24273.89824` | `1.42E-14` | 0/60 |
| `212133.stl` | 1152 | 6309 (2264/824/3221) | 181202 | 43647 | 157 (4/0/0) | `Success` | 5400 (190/2888/2320) | 37014 | clean | `0.254230375` | `2.22E-16` | 0/60 |
| `107068.stl` | 1214 | 0 | 0 | 0 | 0 | `Timeout` | 60000 | 0 | — | 0 | `0.00E+00` | 0/0 |
| `196194.stl` | 1254 | 0 | 0 | 0 | 0 | `Timeout` | 60000 | 0 | — | 0 | `0.00E+00` | 0/0 |
| `1120771.stl` | 1416 | 0 | 0 | 0 | 0 | `Timeout` | 60000 | 0 | — | 0 | `0.00E+00` | 0/0 |
| `904481.stl` | 1520 | 9114 (3104/1017/4993) | 498930 | 83165 | 604 (378/10/7) | `Success` | 47998 (376/22773/24848) | 62269 | not closed | `42222.95792` | `4.26E-14` | 1/60 |
| `40614.stl` | 1544 | 0 | 0 | 0 | 0 | `Timeout` | 60000 | 0 | — | 0 | `0.00E+00` | 0/0 |
| `44058.stl` | 1732 | 0 | 0 | 0 | 0 | `Timeout` | 60000 | 0 | — | 0 | `0.00E+00` | 0/0 |
| `129892.stl` | 1784 | 3092 (1786/36/1270) | 7439 | 7309 | 327 (7/0/0) | `Success` | 1132 (419/216/496) | 4278 | clean | `0.07567439904` | `8.88E-16` | 0/60 |
| `78324.stl` | 2278 | 0 | 0 | 0 | 0 | `Timeout` | 60000 | 0 | — | 0 | `0.00E+00` | 0/0 |
| `110370.stl` | 2346 | 7294 (3214/702/3378) | 466962 | 72474 | 1406 (41/0/0) | `Success` | 39487 (424/24700/14363) | 35860 | clean | `1477.462175` | `7.11E-15` | 0/60 |
| `98019.stl` | 2484 | 0 | 0 | 0 | 0 | `Timeout` | 60000 | 0 | — | 0 | `0.00E+00` | 0/0 |

Summary: `7/14` Success, `5/14` clean, completed median `23581.0 ms`, max `47998 ms`, mem mismatches `1/420`.

### Curved Scaling-Knee Models (`--tool cube --scale 0.02 --timeout-sec 45`)

| Model | Tris | Superset (FG/VG/EG) | ArrOut | Dedup | Patches (kept/flip/amb) | Status | ms (conv/arr/cls) | OutTris | Clean | Vol | SupErr | Mem |
|---|---:|---|---:|---:|---|---|---:|---:|---|---:|---:|---|
| `112230.stl` | 2692 | 0 | 0 | 0 | 0 | `Timeout` | 45000 | 0 | — | 0 | `0.00E+00` | 0/0 |
| `129918.stl` | 3536 | 4546 (3536/36/974) | 7483 | 7483 | 50 (1/0/0) | `Success` | 1518 (847/148/522) | 5522 | clean | `0.04284133926` | `1.78E-15` | 0/60 |
| `852088.stl` | 5434 | 8504 (6185/315/2004) | 526451 | 57306 | 11 (1/0/0) | `Success` | 43727 (1487/30681/11558) | 55940 | clean | `72406.64674` | `1.42E-14` | 0/60 |
| `1601406.stl` | 14802 | 0 | 0 | 0 | 0 | `Timeout` | 45000 | 0 | — | 0 | `0.00E+00` | 0/0 |

### Alternate Tools (`tet` and `ico`, 4 models `<= 1,160` tris, `--scale 0.02 --timeout-sec 45`)

| Tool | Model | Tris | Superset (FG/VG/EG) | ArrOut | Dedup | Patches (kept/flip/amb) | Status | ms (conv/arr/cls) | OutTris | Clean | SupErr | Mem |
|---|---|---:|---|---:|---:|---|---|---:|---:|---|---:|---|
| `tet` | `105338.stl` | 1044 | 2609 (1852/14/743) | 182655 | 26010 | 22 (7/0/0) | `Success` | 10052 (205/8131/1715) | 22358 | not closed | `3.55E-15` | 0/60 |
| `tet` | `89518.stl` | 1048 | 1957 (1110/12/835) | 14609 | 12244 | 407 (3/0/0) | `Success` | 1016 (209/330/476) | 3640 | clean | `7.11E-15` | 0/60 |
| `tet` | `106705.stl` | 1090 | 2997 (1683/36/1278) | 66172 | 17637 | 291 (1/0/0) | `Success` | 2914 (56/1972/885) | 14334 | clean | `7.11E-15` | 0/60 |
| `tet` | `212133.stl` | 1152 | 2621 (1586/8/1027) | 20776 | 9644 | 73 (1/0/0) | `Success` | 1187 (107/638/441) | 7462 | clean | `2.22E-16` | 0/60 |
| `ico` | `105338.stl` | 1044 | 3062 (1746/74/1242) | 43122 | 12302 | 44 (17/1/2) | `Success` | 4786 (621/3029/1135) | 9954 | not closed | `3.55E-15` | 0/60 |
| `ico` | `89518.stl` | 1048 | 2810 (1120/58/1632) | 12543 | 11573 | 444 (4/0/0) | `Success` | 1485 (398/353/733) | 5372 | clean | `7.11E-15` | 0/59 |
| `ico` | `106705.stl` | 1090 | 4302 (1722/222/2358) | 31314 | 15300 | 275 (1/0/0) | `Success` | 2291 (393/1027/870) | 11364 | clean | `7.11E-15` | 0/60 |
| `ico` | `212133.stl` | 1152 | 3453 (1608/46/1799) | 15938 | 10114 | 147 (4/0/0) | `Success` | 1403 (469/457/476) | 7432 | clean | `2.22E-16` | 0/60 |

Summary: `tet` `4/4` Success, `3/4` clean, median `2050.5 ms`, `0/240` mem mismatches; `ico` `4/4` Success, `3/4` clean, median `1888.0 ms`, `0/239` mem mismatches.
