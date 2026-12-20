# 3D Reduced-Convolution Minkowski Sum Spike

Status: **Tier-L `ExactMeshArrangement` rational-input hook + bench/docs spike (Round 3)** — branch `g3/minkowski-reduced-convolution-spike` from `3daa32c2`, pre-registered on [issue #3077](https://github.com/HarmenGrosseDeters/geometry3Sharp/issues/3077#issuecomment-7879551480).  
Verdict (Round 3): **`stopped, cause understood`** — the pre-registered kill rule (`#3077`) fired on two bars:
1. `1601406.stl` (14,802 tris) took **`34.56 s`** (`> 30 s` kill rule, `> 20 s` hypothesis bar), dominated by `cellInSum` classification (`31.16 s`, `90.2 %` of wall time; arrangement `1.83 s`).
2. Real-data cleanliness missed the `100 %` bar: **`12/14` clean** on Suite 1 (`<= 2,500` tris, `cube` 2 %) and **`23/26` clean** across all real-data runs; `3/26` runs (`196194.stl`, `904481.stl`, `112230.stl`) ended `not closed` (`DMesh3.AppendTriangle` dropped `6`, `187`, `17` triangles; `bEdges = 10 / 243 / 17`, `nmEdges = 0`).

What the Round 3 measurement (collected on `3a3eee81`, before `bc05166c` moved rational pairs to the serial `intersect_rational` pass) supports: adding the `internal` pre-`Compute()` `RationalMesh` hook removed dirty-polygon peeling from `PlanarUnion2D.cs`, eliminated timeouts (`32/32` finished vs `2` timeouts in Round 2), gave `0` arrangement-stage deduplicated boundary edges (`bE = 0`, measured before patch extraction and `DMesh3` assembly) and `fb = 0` on `32/32`, `0/1,917` membership mismatches, `6/6` clean canaries (`RelVolErr = 0`), `4/4` clean on `tet` (`0.77 s`) and `ico` (`0.94 s`), and Suite 1 median `1.89 s` (`4.32×` faster than Round 2 `8.16 s`). Reduced convolution itself remains bench-only in `benchmarks/MinkowskiConvolutionSpike/`.

No GPL/LGPL/CGAL code was opened or read; implemented from published papers only.

---

## 1. Papers Cited (Approach Only)

- Guibas & Seidel (1987), *Computing convolutions by reciprocal search*, DCG 2(1).
- Lien (2008), *A Simple Method for Computing Minkowski Sum Boundary in 3D Using Collision Detection*, WAFR 2008, STAR 57.
- Campen & Kobbelt (2010), *Polygonal Boundary Evaluation of Minkowski Sums and Swept Volumes*, CGF 29(5) (SGP 2010).
- Barki, Denis & Dupont (2011), *Contributing Vertices-Based Minkowski Sum of a Non-Convex–Convex Pair of Polyhedra*, ACM TOG 30(1).
- Behar & Lien (2011), *Fast and robust 2D Minkowski sum using reduced convolution*, IEEE/RSJ IROS 2011.

---

## 2. Algorithm Evaluated (`benchmarks/MinkowskiConvolutionSpike/` + `ExactMeshArrangement.RationalMesh`)

Given a closed outward-oriented general solid $G$ and a strictly convex tool $C$ (verified and decomposed via `ConvexHull3.IsClosedMeshConvex`):

1. **Shared exact $2^{e_{\min}}$ integer grid** (`BigInteger` coordinates via `ExactPoint3.Decompose`).
2. **Exact reduced-convolution boundary superset $\mathcal{S}$ grouped by exact `PlaneKey`:**
   - **`FG-VC` (boundary-edge decomposition):** group triangles of $G$ by exact outward `PlaneKey` into coplanar regions $R$. When $|S_t| = 1$, emit $R + v^*$; when $|S_t| \ge 2$, pick $s_0 \in S_t$, emit $R + s_0$, extract boundary directed edges $\partial R$ (1-for-1 opposite cancellation), and emit the exact 2D convex hull of $e + S_t$ for each $e \in \partial R$.
   - **`VG-FC` (redundant skip):** for each merged convex facet $q \in F_C$ (normal $n_q$) and vertex $v \in V_G$, skip $v$ if an incident triangle of $G$ already has primitive outward normal $\text{PrimDir}(n_q)$; otherwise emit $v + q$ iff $\forall u \in N_G(v),\ (u - v) \cdot n_q \le 0$.
   - **`EG-EC`:** for each strictly convex edge $e_G = (v_1, v_2)$ of $G$ and edge $e_C = (c_1, c_2)$ of $C$, emit the parallelogram $(v_1+c_1, v_2+c_1, v_2+c_2, v_1+c_2)$ when $\pm((v_2-v_1) \times (c_2-c_1))$ lies in both closed positive normal cones.
3. **Single-pass exact 2D Cyrus-Beck planar union per `PlaneKey` (`PlanarUnion2D.cs`, Round 3):**
   - 1-for-1 opposite-edge cancellation, `MinU` sweep-and-prune overlap search, exact rational Cyrus-Beck edge clipping, loop stitching (sharpest left turn at pinched vertices), collinear simplification, hole bridging, and exact 2D ear triangulation.
   - **No dirty-polygon peeling and no `double` rounding:** non-overlapping planes emit `ExactPoint3.FromInteger` directly; overlapping planes emit exact `Reconstruct3D` `ExactPoint3` vertices directly into a shared rational triangle soup on the `eMin` grid.
4. **Single `ExactMeshArrangement` with exact `RationalMesh` inputs (`mesh_ops/ExactMeshArrangement.cs`, Tier L):**
   - Additive `internal readonly struct RationalMesh(ExactPoint3[] vertices, Index3i[] triangles, int scaleExp)` and `internal ExactMeshArrangement(List<DMesh3> meshes, List<RationalMesh> rationalMeshes)` (invoked from the spike via reflection with `SelfIntersections = true`, `RegionClipping = false`; zero `.csproj` or public API changes).
   - When `RationalMeshes` is null/empty, every existing `DMesh3` path is untouched bit-for-bit.
   - When rational inputs are present: validates `W > 0`, non-null arrays, and in-range indices; unifies `ScaleExp` across `DMesh3` and `RationalMesh` inputs; welds coincident exact `ExactPoint3` vertices across meshes; checks degeneracy via exact homogeneous cross product; computes exact homogeneous `compute_planes()` and `edge_plane()` with GCD reduction and overflow-safe `PlaneApprox` scaling; supports `W > 1` origins in `LocalPoints.Get()` via exact `BigInteger` subtraction rounded once; pads rational BVH boxes by 2 IEEE-754 ULPs outward; uses filtered+exact `point_side_of_triangle()` (guarded against `Infinity` overflow in `plane_value`) in `separated()`, `one_side_except_shared()`, `touch_only()`, and `intersect_rational()`. Z3-anchored `cull()` and `intersect()` remain verbatim to `origin/master`; rational triangle pairs run serially via `intersect_rational()`, and `CullOutsideOf`/`CullTest`, `RegionClipping`, and `BuildRegions` throw `InvalidOperationException` on rational inputs. Double-only accelerators (`LinearCoplanarPairs`, `OutlierBoxPartition`, hub-star join, `apart_on_the_line`) are disabled when rational inputs are present.
5. **Manifold patch grouping + iterative dangling-patch pruning + exact 3D cell-graph classification:** Union-Find over $2P$ patch-sides ordered cyclically around every seam edge using exact `ExactPoint3` `Orient3d` and half-plane dot predicates; classify each cell once at its maximum-clearance interior sample point (ray-bounded, unbounded exterior short-circuit when `arrBoundaryEdges == 0`).

---

## 3. Measured Comparison: Round 1 vs Round 2 (peeled) vs Round 3 (exact-rational) vs PR #3080 Path 2b

All spike runs: `Release`, `net10.0`. Round 3 timings were measured at `3a3eee81` (before `bc05166c` moved rational pairs to the serial `intersect_rational` pass). PR #3080 Path 2b baseline values come from a **separate, non-interleaved run** (`benchmarks/MinkowskiSumBenchmark/README.md` on PR #3080; same Thingi10K models, `cube`/`tet`/`ico` at 2 % diagonal, same `SupErr` and 60-sample `Mem` oracles), not an interleaved same-run A/B.

### 3.1 Procedural Canaries (`--canaries-only`, `Release`, `net10.0`)

| Canary | TrisG | ExpectedVol | Round 1 Sup / `ms` | Round 2 Sup / `ms` | Round 3 Sup / `ms` | Path 2b `ms` (ref) | Round 3 Clean / `bE` / `fb` | RelVolErr | SupErr | Mem |
|---|---:|---:|---:|---:|---:|---:|---|---:|---:|---|
| `cube+cube` | 12 | `8` | `100` / `208` | `12` / `178` | **`12`** / `258` | `173` | clean / `0` / `0` | `0.00E+00` | `0.00E+00` | `0/60` |
| `lshape+cube` | 24 | `5.078125` | `297` / `170` | `20` / `33` | **`20`** / **`24`** | `374` | clean / `0` / `0` | `0.00E+00` | `4.44E-16` | `0/60` |
| `hollowbox+smallcube` | 24 | `87.75` | `264` / `150` | `72` / `82` | **`72`** / `137` | n/a | clean / `0` / `0` | `0.00E+00` | `8.88E-16` | `0/60` |
| `hollowbox+largecube` | 24 | `343` | `264` / `116` | `36` / `29` | **`36`** / `55` | n/a | clean / `0` / `0` | `0.00E+00` | `1.78E-15` | `0/60` |
| `sphere300+cube` (5 %, `CubeMapping`) | 300 | n/a | `734` / `286` | `300` / `110` | **`300`** / `147` | `1,362` | clean / `0` / `0` | — | `2.22E-16` | `0/60` |
| `sphere300+ico12` (5 %, `CubeMapping`) | 300 | n/a | `626` / `290` | `524` / `235` | **`476`** / `367` | `2,533` | clean / `0` / `0` | — | `4.44E-16` | `0/60` |

### 3.2 Real-Data Suites (Thingi10K, local `<thingi10k-dir>`, `Release`, `net10.0`)

| Suite | Round 2 (peeled) OK / Clean / Med | Round 3 (exact-rational) OK / Clean / Med | Path 2b (non-interleaved ref) OK / Clean / Med | Non-interleaved ratio vs Path 2b | Round 3 Mem |
|---|---|---|---|---:|---|
| `cube` 2 %, 14 models `<= 2,500` tris (`60 s`) | `12/14` / `10/14` / `8.16 s` | `14/14` / `12/14` / `1.89 s` (max `3.43 s`) | `14/14` / `14/14` / `10.99 s` | `5.82×` (`4.32×` vs R2) | `0/840` |
| `tet` 2 %, 4 models `<= 1,160` tris (`60 s`) | `4/4` / `3/4` / `0.87 s` | `4/4` / `4/4` / `0.77 s` (max `1.10 s`) | `4/4` / `4/4` / `6.39 s` | `8.30×` | `0/240` |
| `ico` 2 %, 4 models `<= 1,160` tris (`60 s`) | `4/4` / `3/4` / `0.96 s` | `4/4` / `4/4` / `0.94 s` (max `1.12 s`) | `4/4` / `4/4` / `7.93 s` | `8.45×` | `0/239` |
| `112230.stl` (`2,692` tris, `cube` 2 %) | `1/1` / `0/1` / `50.32 s` | `1/1` / `0/1` / `5.98 s` (`not closed`, `dropped=17`) | `1/1` / `1/1` / `18.88 s` | `3.16×` (`8.41×` vs R2) | `0/60` |
| `129918.stl` (`3,536` tris, curved, `cube` 2 %) | `1/1` / `1/1` / `0.65 s` | `1/1` / `1/1` / `0.69 s` | `1/1` / `1/1` / `19.97 s` | `28.9×` | `0/60` |
| `852088.stl` (`5,434` tris, `cube` 2 %) | `1/1` / `1/1` / `3.04 s` | `1/1` / `1/1` / `1.13 s` | `1/1` / `1/1` / `30.45 s` | `27.1×` | `0/60` |
| `1601406.stl` (`14,802` tris, `cube` 2 %, `90 s`) | `1/1` / `1/1` / `78.86 s` | `1/1` / `1/1` / `34.56 s` (`arr=1.83 s`, `cls=31.16 s`) | `0/1` / — / Timeout `> 90 s` | completes clean (`2.28×` vs R2) | `0/58` |

Full per-model tables (including Round 1 and Round 2 baselines) are in [benchmarks/MinkowskiConvolutionSpike/README.md](../../benchmarks/MinkowskiConvolutionSpike/README.md).

---

## 4. Verdict Against Pre-Registration (`#3077`)

| Criterion | Bar | Round 2 (peeled) | Round 3 (exact-rational, `3a3eee81`) | Result |
| --- | --- | --- | --- | --- |
| 6 procedural canaries | all clean, exact vol, `0` mem | `6/6` clean, `0/360` mem | `6/6` clean, `RelVolErr = 0`, `0/360` mem | **PASS** |
| Arrangement triangle reduction | `>= 5×` fewer tris entering | peeled CAD spiked (`40614`: `892k`, `44058`: `728k`) | `40614`: `4,665`, `44058`: `5,352`, `1601406`: `130,399` arr-out (`30,439` superset vs `14,507` Path 2b hulls) | **NOT INTERLEAVED / PARTIALLY MEASURED** (Path 2b per-model arrangement-input counts not logged in same run) |
| `<= 2,500` tris (`cube` 2 %) median speedup | `>= 3×` (kill `< 2.0×`) | `12/14` OK, `8.16 s` (`1.35×` ref) | `14/14` OK, `1.89 s` (`5.82×` non-interleaved ref vs Path 2b `10.99 s`; `4.32×` vs R2) | **PASS (non-interleaved ref)** |
| `129918` / `852088` / `1601406` | `< 5 s` / `< 8 s` / `< 20 s` (kill `1601406 > 30 s`) | `0.65 s` / `3.04 s` / `78.86 s` | `0.69 s` / `1.13 s` / **`34.56 s`** (`cls=31.16 s`, `> 30 s` kill rule) | **KILL** |
| Cleanliness & membership (`<= 2,500`, `cube`) | `100 %` clean, `0` mem | `10/14` clean, `2/720` mem | **`12/14` clean** (`196194`, `904481` `not closed`; `23/26` clean across all real runs), `0/840` mem | **FAIL** |
| Alternate tools (`tet`, `ico` 2 %) | clean, fast | `3/4` clean each | `4/4` clean each (`0.77 s` / `0.94 s`, `0` mem) | **PASS** |

**Overall verdict: `stopped, cause understood`** — the pre-registered kill rule fired on `1601406.stl` (`34.56 s > 30 s`, dominated by `cellInSum` classification at `31.16 s`), and real-data cleanliness missed the `100 %` bar (`12/14` clean on Suite 1, `23/26` clean overall, `3/26` ending `not closed`).

---

## 5. Tier-L Verification & Weakest Points

1. **Unit tests & regression:** `ExactArrangementRationalInputTests` **17/17 PASS** (including proving `DMesh3` cracks on double-rounded `(1/5, 3/5, 0)` while `RationalMesh` stays closed/manifold with `bE=0`, `CullOutsideOf`/`CullTest` throwing `InvalidOperationException`, serial-vs-parallel `build_triangles()` bit identity, and `Similarity.All()` invariance); `G3D0001` determinism proof analyzer clean on both `netstandard2.0` and `net10.0`.
2. **Hand-applied mutants (8/8 killed):** `M1` (drop `a.W` in rational `compute_planes`), `M2` (drop `p.W` in rational `edge_plane`), `M3` (omit 2-ULP outward `triangle_box` padding), `M4a` (flip float-filter sign in `point_side_of_triangle`), `M4b` (negate `p.D` in `ExactLimbSigns.PlaneSide`), `M5` (use `double` `Orient2d` degeneracy check in `input_triangle_rational`), `M6` (drop `ScaleExp` unification shift in `build_points`), `M7` (drop `o.W` scaling in `LocalPoints.Get` for `W > 1` origin).
3. **Weakest points:**
   - `3/26` real runs (`196194.stl`: `dropped=6, bEdges=10`; `904481.stl`: `dropped=187, bEdges=243`; `112230.stl`: `dropped=17, bEdges=17`; all `nmEdges=0`) end `not closed` with `DMesh3.AppendTriangle` dropping triangles during output assembly. **Whether the pre-assembly exact kept triangle set is itself closed and manifold was not verified with an exact-output check**, so output assembly is not proven to be the sole cause.
   - `cellInSum` classification takes `31.16 s` of `34.56 s` on `1601406.stl`, firing the `> 30 s` pre-registered kill rule.
   - Round 3 benchmark timings were measured at `3a3eee81` (prior to moving rational pairs to the serial `intersect_rational` pass in `bc05166c`), and Path 2b ratios compare separate non-interleaved runs.
