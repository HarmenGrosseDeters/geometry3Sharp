# Stage5CoplanarBenchmark

Order-balanced A/B benchmark for Stage 5 (`4B-1`, [`docs/internal/design/COPLANAR_REGION_CLIPPING.md`](../../docs/internal/design/COPLANAR_REGION_CLIPPING.md) §10, #1630).

Compares `ExactMeshBoolean` with `ArrangementLinearCoplanarPairs = false` (legacy) vs. `ArrangementLinearCoplanarPairs = true` (Stage 5, both with `RegionClipping = true`) across:

- **Case S (2 ulp shift)** and **Case R (0.25 shift)**: unions of two procedural cylinders with coplanar circular caps (`ring = 61, 121, 241, 481, 961`, where each cap is a radial fan of `ring` triangles).
- **Crossing spheres (`n = 30, 60, 120`)**: non-coplanar fallback overhead check on curved meshes (`20,184` to `339,864` triangles) with no coplanar regions (`UsedLinearCoplanarPairs = false`, exercising the Step 2 flat-edge scan before falling back to legacy pair search).
- **Many meshes on one plane (`K × K` touching `FineBox(n = 3)` + 1 slab, `Union`, `K = 4, 16, 22`)**: stresses planes carrying up to `485` certified meshes (`z = 1` plus `2K − 2` touching side planes).
- **Disjoint sheets (`2,048` 4-triangle planar sheets on distinct planes, serial, `SelfIntersections = true`, 0 candidate pairs)**: stresses per-plane memory scaling (`GC.GetAllocatedBytesForCurrentThread`).
- **Sequential hole chain (`LongHoleGrid`, `15 × 15 = 225` sequential 20-gon cylinder holes in a plate, `Difference`)**: stresses repeated booleans where a perforated plate's top/bottom faces grow to thousands of triangles while each cylinder cap overlaps only a localized patch (`#2193`).

Every A/B row compares the full 256-bit (64-hex) SHA-256 hash of the resulting `DMesh3` across **all repetitions** of both legacy and Stage 5 (vertex IDs, coordinates, triangle IDs, and corner indices; 12-hex prefix printed in the table), validates `--reps >= 1` up front, records `UsedLinearCoplanarPairs` (`linear` column), and reports median timings after 2 warmups each (with `--reps` capped to 1 at `ring >= 961`, logged per row in the `reps` column).

## Usage

```bash
# Full run (Case S, Case R rings 61..961 with legacy 961 enabled, crossing spheres, K x K grid, 2,048 disjoint sheets, and 15x15 LongHoleGrid)
dotnet run --project benchmarks/Stage5CoplanarBenchmark -c Release -- --rings 61,121,241,481,961 --reps 3 --legacy-961

# Individual sections
dotnet run --project benchmarks/Stage5CoplanarBenchmark -c Release -- --spheres-only --reps 5
dotnet run --project benchmarks/Stage5CoplanarBenchmark -c Release -- --grid-only --grid 4,16,22 --reps 3
dotnet run --project benchmarks/Stage5CoplanarBenchmark -c Release -- --sheets-only --sheets 2048
dotnet run --project benchmarks/Stage5CoplanarBenchmark -c Release -- --holes-only --holes 15
dotnet run --project benchmarks/Stage5CoplanarBenchmark -c Release -- --simplify-gate --holes 15 --reps 5
```

## Measured Results — Stage 5 Commit 2

Scope in Commit 2: Region-Proxy 3D BVH, deduplicated exact 2D non-coplanar walks, same-mesh certified-plane skipping, and the parallel chunked Step 2 manifold flat-edge scan. Cross-mesh coplanar pairs remain on the legacy path until Commit 3 (Passes 2A–2C).

Environment: Linux x64, 2 cores, .NET 10.0 (`Release`), command:
```bash
dotnet run --project benchmarks/Stage5CoplanarBenchmark -c Release -- --rings 61,121,241,481,961 --reps 3 --legacy-961
```

### Case S (shift of 2 ulps)

| ring | reps | linear | legacy ms | stage5 ms | ratio | stage5 growth | arr+cls ms | pairs (leg -> s5) | rnd+asm ms | cand pairs (leg -> s5) | inter pairs (leg -> s5) | sha256 |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| 61 | 3 | yes | 211 | 250 | x1.19 | - | 207 | 10 -> 23 | 46 | 6128 -> 5776 | 2470 -> 2470 | OK (77BF5C99573E) |
| 121 | 3 | yes | 332 | 323 | x0.97 | x1.29 | 271 | 22 -> 31 | 52 | 23048 -> 22336 | 8530 -> 8530 | OK (B4653D3BB31D) |
| 241 | 3 | yes | 1220 | 1262 | x1.03 | x3.91 | 1126 | 95 -> 90 | 135 | 89288 -> 87856 | 31450 -> 31450 | OK (283352E8DD8F) |
| 481 | 3 | yes | 4046 | 3841 | x0.95 | x3.04 | 3521 | 331 -> 129 | 333 | 351368 -> 348496 | 120490 -> 120490 | OK (CC1C01BF3502) |
| 961 | 1 | yes | 15634 | 14615 | x0.93 | x3.81 | 13832 | 1318 -> 291 | 854 | 1393928 -> 1388176 | 471370 -> 471370 | OK (AEF95B55A3CA) |

### Case R (shift of 0.25)

| ring | reps | linear | legacy ms | stage5 ms | ratio | stage5 growth | arr+cls ms | pairs (leg -> s5) | rnd+asm ms | cand pairs (leg -> s5) | inter pairs (leg -> s5) | sha256 |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| 61 | 3 | yes | 58 | 56 | x0.97 | - | 48 | 4 -> 10 | 8 | 5464 -> 4192 | 2018 -> 2018 | OK (4BD0FD7327D3) |
| 121 | 3 | yes | 208 | 189 | x0.91 | x3.37 | 181 | 20 -> 22 | 10 | 20376 -> 15920 | 6626 -> 6626 | OK (8189F8992529) |
| 241 | 3 | yes | 564 | 489 | x0.87 | x2.59 | 471 | 69 -> 39 | 25 | 77856 -> 61168 | 23614 -> 23614 | OK (E459090016F3) |
| 481 | 3 | yes | 1980 | 1744 | x0.88 | x3.57 | 1683 | 285 -> 85 | 107 | 306336 -> 241488 | 88870 -> 88870 | OK (8BA3094ADC3C) |
| 961 | 1 | yes | 7872 | 6428 | x0.82 | x3.69 | 6284 | 1162 -> 251 | 245 | 1210632 -> 955904 | 344354 -> 344354 | OK (73BBCE6B5297) |

### Crossing spheres (non-coplanar fallback overhead)

| n | triangles | reps | linear | legacy ms | stage5 ms | ratio | arr+cls (leg -> s5) | pairs ms (leg -> s5) | sha256 |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| 30 | 20184 | 3 | no | 98 | 116 | x1.19 | 50 -> 59 | 15 -> 19 | OK (84BA1A620BBB) |
| 60 | 83544 | 3 | no | 324 | 334 | x1.03 | 166 -> 181 | 59 -> 66 | OK (71875AD8F93C) |
| 120 | 339864 | 3 | no | 1373 | 1415 | x1.03 | 693 -> 798 | 259 -> 321 | OK (5ABE71657CFC) |

Because curved spheres have no coplanar components (`linear = no`), Step 2 scans the mesh edges before falling back to the legacy pair search (`+4 ms` in `pairs` at `n = 30`, `+7 ms` at `n = 60`, `+62 ms` at `n = 120` on 2 cores; total overhead `x1.19` at `n = 30` (`98 -> 116 ms`) and `x1.03` at `n = 60` and `n = 120`). Compared with the initial unsized-`Dictionary<long, int>` Step 2 implementation (`arr+cls 91 -> 126 ms`, `151 -> 201 ms`, and `567 -> 674 ms` (`+107 ms`) for `n = 30, 60, 120`), the parallel chunked `GetEdge` scan cuts the `pairs` overhead substantially; further Step 2 optimization or early skip will be evaluated before flipping the default in Commit 4.

## Measured Results — Stage 5 Commit 3

Scope in Commit 3: adds Passes 2A–2C on active coplanar planes (eliminating cross-mesh `O(n²)` coplanar candidate/intersection pairs for certified embedded planes), active-plane `coplanar_stack` in `ExactMeshBoolean` with conservative grid-box / `TriangleBoxTree` culling, and sparse per-plane storage replacing all dense `[nM, nP]` arrays (still behind opt-in `LinearCoplanarPairs = false` default).

Environment: Linux x64, 2 cores, .NET 10.0 (`Release`), `DOTNET_TieredPGO=0`, command:
```bash
DOTNET_TieredPGO=0 dotnet run --project benchmarks/Stage5CoplanarBenchmark -c Release -- --rings 61,121,241,481,961 --reps 3 --legacy-961
```

### Case S (shift of 2 ulps)

| ring | reps | linear | legacy ms | stage5 ms | ratio | stage5 growth | arr+cls ms | pairs (leg -> s5) | rnd+asm ms | cand pairs (leg -> s5) | inter pairs (leg -> s5) | sha256 |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| 61 | 3 | yes | 195 | 126 | x0.65 | - | 75 | 14 -> 15 | 38 | 6128 -> 376 | 2470 -> 374 | OK (77BF5C99573E) |
| 121 | 3 | yes | 296 | 124 | x0.42 | x0.99 | 76 | 18 -> 12 | 49 | 23048 -> 736 | 8530 -> 734 | OK (B4653D3BB31D) |
| 241 | 3 | yes | 1007 | 294 | x0.29 | x2.36 | 177 | 64 -> 40 | 110 | 89288 -> 1456 | 31450 -> 1454 | OK (283352E8DD8F) |
| 481 | 3 | yes | 3675 | 640 | x0.17 | x2.17 | 330 | 299 -> 75 | 315 | 351368 -> 2896 | 120490 -> 2894 | OK (CC1C01BF3502) |
| 961 | 1 | yes | 14243 | 1527 | x0.11 | x2.39 | 775 | 1151 -> 187 | 807 | 1393928 -> 5776 | 471370 -> 5774 | OK (AEF95B55A3CA) |

### Case R (shift of 0.25)

| ring | reps | linear | legacy ms | stage5 ms | ratio | stage5 growth | arr+cls ms | pairs (leg -> s5) | rnd+asm ms | cand pairs (leg -> s5) | inter pairs (leg -> s5) | sha256 |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| 61 | 3 | yes | 44 | 29 | x0.65 | - | 24 | 4 -> 8 | 5 | 5464 -> 352 | 2018 -> 350 | OK (4BD0FD7327D3) |
| 121 | 3 | yes | 142 | 58 | x0.41 | x2.02 | 52 | 16 -> 12 | 18 | 20376 -> 688 | 6626 -> 686 | OK (8189F8992529) |
| 241 | 3 | yes | 488 | 156 | x0.32 | x2.68 | 142 | 64 -> 32 | 20 | 77856 -> 1352 | 23614 -> 1350 | OK (E459090016F3) |
| 481 | 3 | yes | 1720 | 296 | x0.17 | x1.90 | 253 | 247 -> 60 | 66 | 306336 -> 2680 | 88870 -> 2678 | OK (8BA3094ADC3C) |
| 961 | 1 | yes | 6687 | 782 | x0.12 | x2.64 | 656 | 1066 -> 155 | 224 | 1210632 -> 5344 | 344354 -> 5342 | OK (73BBCE6B5297) |

### Crossing spheres (non-coplanar fallback overhead)

| n | triangles | reps | linear | legacy ms | stage5 ms | ratio | arr+cls (leg -> s5) | pairs ms (leg -> s5) | sha256 |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| 30 | 20184 | 3 | no | 98 | 89 | x0.91 | 40 -> 48 | 12 -> 16 | OK (84BA1A620BBB) |
| 60 | 83544 | 3 | no | 305 | 326 | x1.07 | 159 -> 164 | 50 -> 58 | OK (71875AD8F93C) |
| 120 | 339864 | 3 | no | 1270 | 1237 | x0.97 | 609 -> 630 | 207 -> 238 | OK (5ABE71657CFC) |

### Many meshes on one plane (`K × K` touching `FineBox(n = 3)` + 1 slab, `Union`)

| K | meshes | reps | linear | legacy ms | stage5 ms | ratio | pairs (leg -> s5) | intersect (leg -> s5) | stacks ms (leg -> s5) | sha256 |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| 4 | 17 | 3 | yes | 31 | 81 | x2.60 | 6 -> 39 | 12 -> 25 | 2.4 -> 0.0 | OK (7D182BF26820) |
| 16 | 257 | 3 | yes | 642 | 1505 | x2.34 | 92 -> 736 | 315 -> 613 | 40.1 -> 48.1 | OK (6A2A7061F725) |
| 22 | 485 | 3 | yes | 1223 | 2904 | x2.37 | 197 -> 1394 | 615 -> 1199 | 98.8 -> 72.1 | OK (1633F925B85F) |

Before the `#2133` review fixes (`1c778ce4`, single-run `Stage5Diag`, same machine, `DOTNET_TieredPGO=0`), `classification.stacks` scanned all certified meshes on active planes without a box filter (`173 ms` at `K = 16`, `577 ms` at `K = 22`; total `1,776 ms` / `3,583 ms`). Adding `CertifiedGridBoxes` / `CertifiedGridTree` in `QueryActiveCoplanarPartners` and `certInputTree` in Passes 2A/2C drops `stacks` by **3.6× at `K = 16`** (`173 -> 48.1 ms`) and **8.0× at `K = 22`** (`577 -> 72.1 ms`, faster than legacy `98.8 ms`).

The remaining gap on the `K × K` grid splits into two parts:
1. **`intersections.pairs` (`736 ms` at `K = 16`, `1,394 ms` at `K = 22` vs. legacy `92 / 197 ms`):** predates Commit 3 — `master` (Commit 2 `de8e554c`) is already `1,005 ms` at `K = 16` and `1,467 ms` at `K = 22` due to serial Step 4 certification/`TryBuild` across all `6 × (K² + 1)` 18-triangle faces plus serial `walkPlanePlane` walks on touching box faces.
2. **`intersections.intersect` (`613 ms` at `K = 16`, `1,199 ms` at `K = 22` vs. legacy `315 / 615 ms`):** **new in Commit 3** — Passes 2A–2C run serially across all `2K + 1` active planes vs. legacy's parallel `intersect()`. Fine while the flag defaults to `false`, but both this serial active-plane pass cost and the small-face certification overhead must be addressed before the Commit 4 default flip.

### Disjoint sheets (serial, `SelfIntersections = true`, 0 candidate pairs)

| sheets | linear | legacy MiB | master (Commit 2) MiB | Commit 3 before fix MiB | Commit 3 sparse MiB | legacy ms | stage5 ms |
| --- | --- | --- | --- | --- | --- | --- | --- |
| 2048 | yes | 8.08 | 116.65 | 304.69 | **27.72** | 20.4 | 96.8 |

Replacing all four dense `[nM, nP]` arrays (`planeMeshTris`, `planeEmbedded`, `planeIndex`, `planeMeshBox`) with sparse per-plane `PlaneMeshEntry` lists, retaining `ActivePlaneState` only for active planes, and skipping `CoplanarRegionIndex.TryBuild` / proxy BVH construction for isolated single-plane certified meshes cuts 2,048-sheet allocations **11.0× vs. pre-fix `#2133`** (`304.69 -> 27.72 MiB`) and **4.2× vs. `master`** (`116.65 -> 27.72 MiB`).

At `ring = 961`, candidate pairs drop **241×** on Case S (`1,393,928 -> 5,776`) and **227×** on Case R (`1,210,632 -> 5,344`), cutting total boolean wall time **9.3×** on Case S (`14,243 -> 1,527 ms`) and **8.6×** on Case R (`6,687 -> 782 ms`) with 100 % bit-identical full 256-bit SHA-256 hashes across all repetitions on every row.

## Measured Results — Stage 5 Commit 4 (default ON, post-#2171 + #2175)

Scope in Commit 4: flips `ExactMeshArrangement.LinearCoplanarPairs`, `ExactMeshBoolean.ArrangementLinearCoplanarPairs`, and `ExactMeshPartition.ArrangementLinearCoplanarPairs` to default `true` (on top of parallel Stage 5 passes `#2171` and triangulation scratch pooling `#2175`), audits legacy pair-count/bucket tests, and verifies bit-identical output across the full test suite.

Environment: Linux x64, 2 cores, .NET 10.0 (`Release`), `DOTNET_TieredPGO=0`, command:
```bash
DOTNET_TieredPGO=0 dotnet run --project benchmarks/Stage5CoplanarBenchmark -c Release -- --rings 61,121,241,481,961 --reps 3 --legacy-961
```

### Case S (shift of 2 ulps)

| ring | reps | linear | legacy ms | stage5 ms | ratio | stage5 growth | arr+cls ms | pairs (leg -> s5) | rnd+asm ms | cand pairs (leg -> s5) | inter pairs (leg -> s5) | sha256 |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| 61 | 3 | yes | 143 | 92 | x0.65 | - | 60 | 6 -> 13 | 26 | 6128 -> 376 | 2470 -> 374 | OK (77BF5C99573E) |
| 121 | 3 | yes | 318 | 132 | x0.41 | x1.42 | 60 | 21 -> 12 | 58 | 23048 -> 736 | 8530 -> 734 | OK (B4653D3BB31D) |
| 241 | 3 | yes | 1090 | 276 | x0.25 | x2.10 | 148 | 79 -> 42 | 131 | 89288 -> 1456 | 31450 -> 1454 | OK (283352E8DD8F) |
| 481 | 3 | yes | 4199 | 611 | x0.15 | x2.21 | 284 | 353 -> 77 | 339 | 351368 -> 2896 | 120490 -> 2894 | OK (CC1C01BF3502) |
| 961 | 1 | yes | 15056 | 1464 | x0.10 | x2.40 | 653 | 1291 -> 152 | 865 | 1393928 -> 5776 | 471370 -> 5774 | OK (AEF95B55A3CA) |

### Case R (shift of 0.25)

| ring | reps | linear | legacy ms | stage5 ms | ratio | stage5 growth | arr+cls ms | pairs (leg -> s5) | rnd+asm ms | cand pairs (leg -> s5) | inter pairs (leg -> s5) | sha256 |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| 61 | 3 | yes | 51 | 24 | x0.48 | - | 18 | 4 -> 5 | 4 | 5464 -> 352 | 2018 -> 350 | OK (4BD0FD7327D3) |
| 121 | 3 | yes | 168 | 64 | x0.38 | x2.65 | 49 | 18 -> 12 | 11 | 20376 -> 688 | 6626 -> 686 | OK (8189F8992529) |
| 241 | 3 | yes | 546 | 124 | x0.23 | x1.93 | 99 | 71 -> 24 | 35 | 77856 -> 1352 | 23614 -> 1350 | OK (E459090016F3) |
| 481 | 3 | yes | 1936 | 312 | x0.16 | x2.52 | 264 | 299 -> 40 | 82 | 306336 -> 2680 | 88870 -> 2678 | OK (8BA3094ADC3C) |
| 961 | 1 | yes | 7516 | 813 | x0.11 | x2.61 | 665 | 1150 -> 144 | 269 | 1210632 -> 5344 | 344354 -> 5342 | OK (73BBCE6B5297) |

### Crossing spheres (non-coplanar fallback overhead)

| n | triangles | reps | linear | legacy ms | stage5 ms | ratio | arr+cls (leg -> s5) | pairs ms (leg -> s5) | sha256 |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| 30 | 20184 | 3 | no | 88 | 100 | x1.14 | 41 -> 44 | 10 -> 12 | OK (84BA1A620BBB) |
| 60 | 83544 | 3 | no | 478 | 445 | x0.93 | 241 -> 227 | 77 -> 87 | OK (71875AD8F93C) |
| 120 | 339864 | 3 | no | 1233 | 1249 | x1.01 | 595 -> 628 | 230 -> 261 | OK (5ABE71657CFC) |

### Many meshes on one plane (`K × K` touching `FineBox(n = 3)` + 1 slab, `Union`)

**Upper-bound check before the small-pair fallback (`K = 22`, serial):** Stage 5 spent `687 ms` in `pairs` vs. legacy `174 ms`, of which `423 ms` (62 % of `pairs`, ~20 % of total) came from `31,360` small non-coplanar Proxy×Proxy `WalkSegmentInto` tasks (`8 × 8` triangle faces) — clearing the ≥ 10 % gate. Expanding non-coplanar Proxy×Proxy pairs with `(long)cA.PlaneMeshTriCount * cB.PlaneMeshTriCount <= SmallProxyPairExpand` (`512`) directly through leaf `handle_pair` removes those walks while leaving `#1630` rings (`>= 61 × 61 = 3,721`) untouched.

Before small-pair fallback (2 cores, `bf0dac83`):

| K | meshes | reps | linear | legacy ms | stage5 ms | ratio | pairs (leg -> s5) | intersect (leg -> s5) | stacks ms (leg -> s5) | sha256 |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| 4 | 17 | 3 | yes | 32 | 49 | x1.54 | 6 -> 21 | 16 -> 18 | 0.0 -> 2.1 | OK (7D182BF26820) |
| 16 | 257 | 3 | yes | 652 | 948 | x1.45 | 107 -> 431 | 330 -> 353 | 76.0 -> 63.7 | OK (6A2A7061F725) |
| 22 | 485 | 3 | yes | 1304 | 1728 | x1.33 | 244 -> 759 | 677 -> 662 | 93.2 -> 108.1 | OK (1633F925B85F) |

With small-pair fallback (`SmallProxyPairExpand = 512`, idle machine, `DOTNET_TieredPGO=0 --grid-only --grid 4,16,22 --reps 3`, 2 cores and 1-core serial `taskset -c 0 DOTNET_PROCESSOR_COUNT=1`):

| cores | K | meshes | reps | linear | legacy ms | stage5 ms | ratio | pairs (leg -> s5) | intersect (leg -> s5) | stacks ms (leg -> s5) | sha256 |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| 2 | 4 | 17 | 3 | yes | 62 | 82 | x1.33 | 12 -> 21 | 19 -> 43 | 3.4 -> 4.6 | OK (7D182BF26820) |
| 2 | 16 | 257 | 3 | yes | 671 | 884 | x1.32 | 111 -> 260 | 335 -> 429 | 84.0 -> 59.6 | OK (6A2A7061F725) |
| 2 | 22 | 485 | 3 | yes | 1320 | 1640 | x1.24 | 214 -> 491 | 701 -> 803 | 131.2 -> 120.0 | OK (1633F925B85F) |
| 1 | 4 | 17 | 3 | yes | 68 | 103 | x1.52 | 14 -> 27 | 32 -> 55 | 5.7 -> 5.2 | OK (7D182BF26820) |
| 1 | 16 | 257 | 3 | yes | 1097 | 1252 | x1.14 | 223 -> 339 | 599 -> 704 | 84.5 -> 66.1 | OK (6A2A7061F725) |
| 1 | 22 | 485 | 3 | yes | 2114 | 2390 | x1.13 | 436 -> 645 | 1149 -> 1360 | 215.4 -> 162.7 | OK (1633F925B85F) |

### Disjoint sheets (serial, `SelfIntersections = true`, 0 candidate pairs)

| sheets | linear | legacy MiB | stage5 MiB | legacy ms | stage5 ms |
| --- | --- | --- | --- | --- | --- |
| 2048 | yes | 8.09 | 27.82 | 25.4 | 115.1 |

### `BooleanComparison profile` (`grid:5`, `grid:7`, `grid:9`, `spheres:16`, default OFF vs. default ON)

Command (`DOTNET_TieredPGO=0`, Linux x64, 2 cores, median of 3; `alloc` uses `GC.GetTotalAllocatedBytes(true)` across all threads via `NetCompat.AllocatedBytes()`):
```bash
DOTNET_TieredPGO=0 dotnet run --project benchmarks/BooleanComparison -c Release -- profile --median --repeat 3 grid:5 grid:7 grid:9 spheres:16
```

| case | master (`bda3646c`, default OFF) ms | Commit 4 (default ON) ms | delta | alloc (OFF -> ON) MB | hash |
| --- | --- | --- | --- | --- | --- |
| `grid:5` | 759 | 787 | +3.7% | 150.4 -> 150.9 | `C364C5261BE2C255` (match) |
| `grid:7` | 2059 | 2111 | +2.5% | 437.7 -> 439.3 | `7FE8A223614DD7D0` (match) |
| `grid:9` | 5298 | 5151 | -2.8% | 994.4 -> 996.5 | `C0ADA9D2515F8960` (match) |
| `spheres:16` | 370 | 410 *(noise; +3 MB real from Step 2 scan before fallback, i.e., default flip not small-pair fallback)* | +10.8% | 112.6 -> 115.6 | `3D8CE732FE2457F2` (match) |

On `grid:5/7/9` (2-triangle box faces `< K_min = 4`) and `spheres:16` (0 coplanar regions), Stage 5 falls back after the Step 2 flat-edge scan (`UsedLinearCoplanarPairs = false`), leaving hashes bit-identical and adding ~3 MB of allocation on `spheres:16` from that pre-fallback scan (independent of the small-pair fallback). On coplanar-fan inputs (`#1630` Case S / R ring 961), the default-ON path cuts end-to-end time **10.3×** (`15,056 -> 1,464 ms`) and **9.2×** (`7,516 -> 813 ms`), and with `#2171` plus the small-pair fallback (`SmallProxyPairExpand = 512`), `K = 22` drops from `2,904 ms` (`x2.37`) to `1,640 ms` (`x1.24`, 2 cores; `x1.13` serial; `pairs` `759 -> 491 ms` on 2 cores). Remaining fixed certification / `TryBuild` cost and expanded leaf-pair filtering on touching-box grids are tracked in follow-up issue `#2193`.

## Measured Results — `#2193` (Approach A + B1 + `LongHoleGrid` Plate Skip)

Scope in `#2193`:
- **Broad-phase per-mesh isolation pre-filter (Approach A):** builds `meshBoxes`/`meshTree` once (reused on legacy fallback), skips Step 2–4 per mesh in multi-mesh scenes when `meshHasNeighbor[m] == false && mCount <= 16`, avoids `gParallel.ForRange` when `nChunks <= 1`, and clears `posBits` sparsely via `touchedPosWords`.
- **Exact-plane B1 + large non-fan / localized plate skip:** after exact `NormalizedPlaneKey` grouping across all meshes, skips single-mesh (`entries.Count == 1`) small outer faces (`<= 24` tris, disjoint from all other meshes) and large non-fan plates (`>= 64` tris, `maxDeg * 4 < |tris|`), plus 2-mesh localized overlaps on large non-fan plates (`max(|A|, |B|) >= 64`, `< 25 %` overlap on one side, `kA * kB <= 2 * (|A| + |B|)`). Radial fans (`Case S/R`) and full-overlap shared planes remain certified.
- **Lazy Step 4b `CoplanarRegionIndex.TryBuild`:** Step 4a certifies embeddings only; Step 4b builds 2D region indices only for entries required by `walkTriPlane`, `walkPlanePlane`, or `planeActive[p]`, reusing `certify_plane_entries_parallel` with deterministic legacy fallback if `TryBuild` returns `null`.

Environment: Linux x64, 2 cores, .NET 10.0 (`Release`), `DOTNET_TieredPGO=0`, interleaved against `origin/master` (`4a4de779`).

### Disjoint sheets (`2,048 × 4` tris, serial, 3× interleaved)

Command: `DOTNET_TieredPGO=0 dotnet run --project benchmarks/Stage5CoplanarBenchmark -c Release --no-build -- --sheets-only --sheets 2048`

| build | linear | legacy MiB | stage5 MiB | legacy ms (3 reps) | stage5 ms (3 reps, median) |
| --- | --- | --- | --- | --- | --- |
| `origin/master` (`4a4de779`) | yes | 8.09 | 27.82 | 41.0 / 40.5 / 52.5 | 193.2 / 204.1 / 203.1 (**203.1**) |
| `#2193` | no | 7.99 | **8.00** | 40.8 / 39.3 / 40.5 | 85.8 / 78.8 / 73.6 (**78.8**, warmed in-process: **27.9** vs legacy **27.2**) |

Allocation drops **3.48×** (`27.82 -> 8.00 MiB`, within `+0.01 MiB` of legacy `7.99 MiB`) and cold CLI wall time drops **2.58×** (`-61.2 %`; warmed in-process `27.9 ms` vs legacy `27.2 ms`, `×1.03`).

### `LongHoleGrid` (`15 × 15 = 225` sequential 20-gon cylinder holes, `Difference`)

Command: `DOTNET_TieredPGO=0 dotnet run --project benchmarks/Stage5CoplanarBenchmark -c Release --no-build -- --holes-only --holes 15`

| build | steps | lin steps | legacy ms | stage5 ms | ratio | leg last/first | s5 last/first | sha256 |
| --- | --- | --- | --- | --- | --- | --- | --- | --- |
| before `#2193` (`9e5cd5bf`) | 225 | 225 | 42886 | 78914 | x1.84 | x3.58 (14651/4096) | x5.50 (24536/4459) | OK (787035FB577D) |
| `#2193` | 225 | 15 | 42188 | **43933** | **x1.04** | x3.37 (13630/4040) | **x3.63** (14640/4035) | OK (787035FB577D) |

`ScenarioS2BooleanChainTests.LongHoleGrid_StaysClean_AndStepTimeDoesNotGrow` passes at its unchanged ratio bound (`<= 4`) in `1 m 8 s` (down from `1 m 46 s` before `#2193`).

### Touching-box grid (`K × K` `FineBox(n = 3)` + 1 slab, `Union`, 2× interleaved)

Command: `DOTNET_TieredPGO=0 dotnet run --project benchmarks/Stage5CoplanarBenchmark -c Release --no-build -- --grid-only --grid 4,16,22 --reps 3`

| K | meshes | `origin/master` (`4a4de779`) ms (2 reps) | `#2193` ms (2 reps) | `pairs` ms (`master` -> `#2193`) | `intersect` ms (leg -> s5) | sha256 |
| --- | --- | --- | --- | --- | --- | --- |
| 4 | 17 | 65 / 66 | 74 / 57 | 17–18 -> 9–32 | 9 -> 28–32 | OK (7D182BF26820) |
| 16 | 257 | 844 / 866 | **808 / 807** (`-5.6 %`) | 276–277 -> 261–262 | 193–207 -> 386–430 | OK (6A2A7061F725) |
| 22 | 485 | 1579 / 1550 | 1560 / 1568 | 486–495 -> 459–484 | 399–409 -> 778–797 | OK (1633F925B85F) |

On `K = 16/22`, all `2K + 1` shared planes are active coplanar planes so `intersect` (`778–797 ms` vs legacy `399–409 ms`) remains ~24 % of total time (clearing the `>= 10 %` gate for deferred follow-up B2).

### Rings (`Case S/R`), Crossing Spheres, and `BooleanComparison` (zero-regression check)

Commands:
- `DOTNET_TieredPGO=0 dotnet run --project benchmarks/Stage5CoplanarBenchmark -c Release --no-build -- --rings 61,121,241,481 --reps 3 --grid 4 --sheets 2048 --holes 2`
- `DOTNET_TieredPGO=0 dotnet run --project benchmarks/Stage5CoplanarBenchmark -c Release --no-build -- --spheres-only --reps 3` (2× interleaved)
- `DOTNET_TieredPGO=0 dotnet run --project benchmarks/BooleanComparison -c Release --no-build -- profile --median --repeat 3 grid:5 grid:7 grid:9 spheres:16` (2× interleaved)

- **Case S / R (`ring = 481`):** Case S `2,579 -> 579 ms` (`x0.22`, `OK (CC1C01BF3502)`), Case R `1,180 -> 259 ms` (`x0.22`, `OK (8BA3094ADC3C)`).
- **Crossing spheres (`n = 120`, 2× interleaved):** `origin/master` `1,285 / 1,345 ms` (`x1.04–1.06`) vs `#2193` `1,287 / 1,300 ms` (`x1.01–1.03`, `OK (5ABE71657CFC)`).
- **`BooleanComparison` (`2× interleaved`, median of 3):** `grid:5` `688/698 -> 715/675 ms` (`77.3 -> 77.2 MB`), `grid:7` `1608/1615 -> 1653/1627 ms` (`224.9 -> 224.7 MB`), `grid:9` `4050/4020 -> 4079/4103 ms` (`508.6 -> 508.0 MB`), `spheres:16` `328/331 -> 343/352 ms` (`92.2 -> 92.2 MB`); all hashes identical (`C364C5261BE2C255`, `7FE8A223614DD7D0`, `C0ADA9D2515F8960`, `3D8CE732FE2457F2`).




## Measured Results — `#2293` (B2 lever 1: the pair path chosen per plane before Step 2)

Environment: Linux x64, 4 cores, .NET 10.0 (`Release`). Master `c6abb1b48` against the branch, in alternating processes, two
rounds each (both values shown). The `stage5 ms` column is the default path: on the branch, the path choice
(`S + 300 kmin >= 100 N`; [design](../../docs/internal/design/COPLANAR_REGION_CLIPPING.md), follow-up `#2293`). Every 256-bit hash is
equal on master and the branch, and to legacy.

```bash
dotnet run --project benchmarks/Stage5CoplanarBenchmark -c Release -- --rings 61,121,241,481 --grid 4,16 --reps 3
dotnet run --project benchmarks/Stage5CoplanarBenchmark -c Release -- --spheres-only --reps 5
dotnet run --project benchmarks/Stage5CoplanarBenchmark -c Release -- --grid-only --grid 4,16 --reps 5
```

| case | linear (master -> branch) | stage5 ms master | stage5 ms branch | sha256 |
| --- | --- | --- | --- | --- |
| Case S ring 61 | yes -> yes | 60, 56 | 59, 55 | 77BF5C99573E |
| Case S ring 241 | yes -> yes | 170, 138 | 135, 160 | 283352E8DD8F |
| Case S ring 481 | yes -> yes | 219, 217 | 215, 221 | CC1C01BF3502 |
| Case R ring 61 | yes -> yes | 17, 12 | 10, 8 | 4BD0FD7327D3 |
| Case R ring 481 | yes -> yes | 111, 101 | 84, 81 | 8BA3094ADC3C |
| crossing spheres n = 120 (339,864 tris) | no -> no | 533, 482 | 448, 464 | 5ABE71657CFC |
| K x K grid, K = 4 (17 meshes) | yes -> no | 39, 43 | 17, 17 | 7D182BF26820 |
| K x K grid, K = 16 (257 meshes) | yes -> no | 278, 290 | 155, 177 | 6A2A7061F725 |
| LongHoleGrid 15 x 15 (225 ops) | 15 of 225 -> 0 | 15,828, 15,853 | 15,503, 15,307 | 787035FB577D |

- The fan caps of Case S / R stay certified: rings below about 90 by the overlap term of the two shifted cylinders, larger
  rings by their hubs. The touching boxes of the grid overlap only along faces (kmin small) and now take the legacy path, which
  was 1.7-2x faster there.
- Crossing spheres: the Stage 5 pairs phase is 63-70 ms vs master's 71-73 ms (no plane passes, the path is left before Step 2).

Crossovers at 4 threads (`ExactMeshArrangement` alone, median of 3 after a warmup, ms; scratch probe on the test cases
`PathChoiceCases.FanCylinderAndBall` and `PathChoiceCases.PlateWithHub`; hashes equal on every row):

| case | master | branch | path (master -> branch) |
| --- | ---: | ---: | --- |
| fan cylinder, hub 64 | 5 | 3 | certified -> legacy |
| fan cylinder, hub 96 | 6 | 7 | certified -> certified |
| fan cylinder, hub 256 | 25 | 18 | certified -> certified |
| fan cylinder, hub 1024 | 117 | 107 | certified -> certified |
| plate 51k + fan hub 1000 | 250 | 209 | legacy -> legacy (left before Step 2) |
| plate 51k + fan hub 2000 | 393 | 346 | legacy -> legacy |
| plate 51k + fan hub 4000 | 1,038 | 793 | legacy (#2282 skip) -> certified |
| plate 51k + fan hub 8000 | 2,057 | 745 | legacy (#2282 skip) -> certified |

## Measured Results — `#2232` (`ExactPlanarSimplify.try_run_parallel` gate)

Environment: Windows x64, 12 logical cores, .NET 10.0 (`Release`). Compares ungated `try_run_parallel` (`ParallelGate = false`, master `ac893ca94` behaviour) against the gated path (`ParallelGate = true`, default) and serial (`Parallel = false`), alternating order in one process after warmup (`--reps 5`). Every result is bit-identical to master `ac893ca94`.

```bash
dotnet run --project benchmarks/Stage5CoplanarBenchmark -c Release -- --simplify-gate --holes 15 --reps 5
dotnet run --project benchmarks/Stage5CoplanarBenchmark -c Release -- --grid-only --grid 4,16 --reps 3
dotnet run --project benchmarks/Stage5CoplanarBenchmark -c Release -- --sheets-only --sheets 2048
dotnet run --project benchmarks/Stage5CoplanarBenchmark -c Release -- --holes-only --holes 15
```

- **`LongHoleGrid` (`15 x 15 = 225` sequential holes, `Difference`):**
  - Master `ac893ca94` (`--holes-only --holes 15`): total `43,152 ms` (`stage5`), `33,055 ms` (`legacy`), SHA-256 `BEAEF4EE4F21` (`assembly.simplify_us` on ungated whole-mesh BFS: `first50 = 459 ms`, `last50 = 3,033 ms`, `x6.61`, step 224 `58.8 ms` with `18,784` triangles flooded and `4,282` planes normalized).
  - Branch (`perf/2232-simplify-parallel-gate`, gated): `--holes-only --holes 15` total `11,296 ms` (`stage5`, **3.8x faster**), `12,238 ms` (`legacy`), SHA-256 `BEAEF4EE4F21`; `--simplify-gate --holes 15`: total `simplify = 562.7 ms`, `first50 = 99.0 ms`, `last50 = 150.3 ms` (**`x1.52`**, **20.2x faster** in `last50`).
- **Multi-component regression check (master `ac893ca94` → branch, bit-identical SHA-256):**
  - `--grid-only --grid 4,16 --reps 3`: `K = 16` (`257` meshes) `262 → 238 ms` (`6A2A7061F725`), `K = 4` (`17` meshes) `7D182BF26820` — no regression.
  - `--sheets-only --sheets 2048`: `268.4 → 217.2 ms` (`8.45 → 8.45 MiB`) — no regression.

| case | tris | ungated ms | gated ms | serial ms | speedup (ungated/gated) | bfsVisited (ungated -> gated) | gateSkipped | comps | bitIdentical |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | --- | ---: | --- |
| `localized_2plates_20x20` | 1,600 | 1.53 | 0.55 | 0.37 | x2.79 | 1,600 -> 241 | yes | 0 | OK |
| `localized_2plates_40x40` | 6,400 | 2.59 | 0.41 | 0.34 | x6.32 | 6,400 -> 241 | yes | 0 | OK |
| `localized_2plates_60x60` | 14,400 | 5.50 | 0.90 | 0.72 | x6.14 | 14,400 -> 241 | yes | 0 | OK |
| `multi_comp_6faces` | 1,200 | 2.38 | 1.93 | 3.65 | x1.23 | 1,200 -> 1,200 | no | 6 | OK |

## Measured Results — `#2230` / `#2257` Step A (`ExactPlanarSimplify` incidence: shorter-list `delaunay` + `O(1)` swap-remove)

Environment: Windows x64, 12 logical cores, .NET 10.0 (`Release`), median of 3 after warmup, back-to-back `origin/master (2ba74c72d)` vs `perf/2230-incidence`:

```bash
dotnet run --project benchmarks/Stage5CoplanarBenchmark -c Release -- --fancap-2230 --fan-slices 2000,4000,8000,16000 --reps 3
```

Per-phase `remove` / `delaunay` timings and `DelaunayScans` (back-to-back instrumented probe on `2ba74c72d` vs `perf/2230-incidence`, same command and machine):

| n | cyl tris | total ms (master -> branch) | simplify ms (master -> branch) | remove ms (master -> branch) | delaunay ms (master -> branch) | `DelaunayScans` (master -> branch) | sha256 (32-hex) |
| ---: | ---: | ---: | ---: | ---: | ---: | ---: | --- |
| 2000 | 8,000 | 762.6 -> 745.4 | 188.6 -> 230.9 | 146.8 -> 166.6 | 7.1 -> 6.4 (×1.11) | 196,187 -> 79,520 (×2.47) | `91B8377CB9DDA8D57326592969EA1419` (bit-identical) |
| 4000 | 16,000 | 823.6 -> 662.7 | 384.6 -> 290.7 | 345.7 -> 243.9 | 11.0 -> 5.8 (×1.90) | 698,859 -> 235,022 (×2.97) | `BD405CD486CD65EA48A8DC4CE47C0E84` (bit-identical) |
| 8000 | 32,000 | 2,001.0 -> 1,545.0 | 1,044.5 -> 793.7 | 936.4 -> 712.1 | 29.9 -> 14.2 (×2.11) | 2,618,131 -> 773,588 (×3.38) | `B7E83AB07C1C460A8E81A821AA227A54` (bit-identical) |
| 16000 | 64,000 | 5,948.6 -> 5,006.4 | 3,495.2 -> 2,881.5 | 3,254.4 -> 2,715.1 | 96.2 -> 47.3 (×2.03) | 10,149,514 -> 2,772,057 (×3.66) | `9D9D243AF2933719E81DA68DC561E5DA` (bit-identical) |

- Every output across `8k / 16k / 32k / 64k` (plus `n = 1600` and double-cap parallel `n = 400`) is 100% bit-identical to `origin/master`.
- Shorter-list scanning cuts `DelaunayScans` by **2.47×–3.66×** (`10.15M -> 2.77M` at `64k`) and `delaunay ms` by **~2×** (`96.2 -> 47.3 ms` at `64k`); `O(1)` indexed swap-remove removes all `O(deg)` `List.Remove` work, cutting `remove ms` by **~17–29%** at `16k–64k`.
- At `n = 2000` (`simplify` `188.6 -> 230.9 ms`, `remove` `146.8 -> 166.6 ms`), the one-time `triPos` allocation/setup and run-to-run variance on the ~200 ms sample outweigh the smaller linear-scan savings; the crossover is well below `n = 4000` where `simplify` drops by 24% (`384.6 -> 290.7 ms`).
- The residual quadratic in `remove` (`~2.7 s` at `64k`) and `delaunay` (`2.77M` scans between high-degree chord endpoints) comes from `ComparePoints` monotonic removal order creating temporary $\Theta(n)$-degree vertices, which Step B (independent-set removal order) addresses.

## Measured Results — `#2230` / `#2257` Step B (`ExactPlanarSimplify` dynamic min-degree removal order)

Environment: Windows x64, 12 logical cores, .NET 10.0 (`Release`), order-balanced A/B (`SimplifyMinDegreeOrder = false` Step A vs `SimplifyMinDegreeOrder = true` Step B) in one process, median of 3 after warmup:

```bash
dotnet run --project benchmarks/Stage5CoplanarBenchmark -c Release -- --fancap-2230 --fan-slices 2000,4000,8000,16000 --reps 3
```

Per-phase `remove` / `delaunay` timings and `RemoveDegreeSum` / `DelaunayScans` (same command and machine, instrumented `PhaseClock` probe around `remove` and `delaunay`):

| n | cyl tris | total ms (A -> B) | simplify ms (A -> B) | remove ms (A -> B) | delaunay ms (A -> B) | `RemoveDegreeSum` (A -> B) | `DelaunayScans` (A -> B) | removed | tris | sha256 B (32-hex) |
| ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | --- |
| 2000 | 8,000 | 251.6 -> 407.8 (noise*) | 109.4 -> 45.0 (×2.4) | 72.4 -> 30.2 (×2.4) | 2.0 -> 1.4 (×1.4) | 63,355 -> 12,896 (×4.9) | 79,520 -> 79,510 | 2,004 | 8,094 | `9C8137C019A8D08B1E09D269C2626D42` |
| 4000 | 16,000 | 428.0 -> 311.8 | 189.3 -> 83.7 (×2.3) | 162.5 -> 51.7 (×3.1) | 3.6 -> 3.5 (×1.0) | 234,099 -> 26,769 (×8.7) | 235,022 -> 234,984 | 4,004 | 16,094 | `3B4B284F8BE1A3C7ED3A6D24F23B2A30` |
| 8000 | 32,000 | 1,194.2 -> 704.9 | 553.5 -> 156.7 (×3.5) | 490.2 -> 102.4 (×4.8) | 9.8 -> 6.9 (×1.4) | 898,451 -> 55,521 (×16.2) | 773,588 -> 773,502 | 8,004 | 32,094 | `E751C970C45CC205DE9CF1C4900180A1` |
| 16000 | 64,000 | 3,051.6 -> 1,658.7 | 1,730.2 -> 312.8 (×5.5) | 1,598.9 -> 205.9 (×7.8) | 30.3 -> 17.2 (×1.8) | 3,518,496 -> 115,025 (×30.6) | 2,772,057 -> 2,771,869 | 16,004 | 64,094 | `776E0E51844D9D4C91A5F5EFFAE31317` |

- Dynamic min-degree removal order (indexed integer `MinDegreeHeap` ordered by `(currentDegree, ComparePointsRank)`) replaces `ComparePoints`'s monotonic sweep along each collinear boundary chain with a balanced merge tree: `RemoveDegreeSum` drops from $\Theta(n^2)$ (`3.52M` at `64k`) to $O(n \log n)$ (`115k`, **30.6× less work**), cutting `remove ms` by **7.8×** (`1,598.9 -> 205.9 ms`, scaling linearly `2.0×` per doubling from `4k` to `16k`) and total `simplify ms` by **5.5×** (`1,730.2 -> 312.8 ms`).
- On `n = 2000`, `simplify` drops `109.4 -> 45.0 ms` (**×2.4**); the `total` median (`251.6 -> 407.8 ms`) reflects GC/arrangement variance on one of the 3 short runs (uninstrumented run on the same machine measured `total 254.1 -> 263.8 ms`, `simplify 82.9 -> 63.8 ms`).
- Every row preserves exact `RemovedVertices` and `TriangleCount`; differences from Step A occur only at exact cocircular ties (verified by `ExactPlanarSimplifyMinDegreeTests`).
