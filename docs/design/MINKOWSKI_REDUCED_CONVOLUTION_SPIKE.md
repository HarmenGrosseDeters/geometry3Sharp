# 3D Reduced-Convolution Minkowski Sum Spike

Status: **spike (bench/docs-only, zero library edits)** — branch `g3/minkowski-reduced-convolution-spike` from `3daa32c2`, pre-registered on [issue #3077](https://github.com/HarmenGrosseDeters/geometry3Sharp/issues/3077#issuecomment-7879551480).  
Verdict (Round 2): **stopped, cause understood** — Round 2 resolved the coplanar `FG-VC` blowup conceptually (`PlanarUnion2D` with `fb=0` hit `14/14` Success in **`0.85 s` median, `12.9×` faster than Path 2b**) and lifted Suite 1 from `5/14` → **`10/14` clean** (with `1601406.stl`, 14,802 tris, **clean in `78.9 s`** vs Path 2b timeout `> 90 s`), `tet` **`7.32×`**, `ico` **`8.27×`**, `129918.stl` **`30.8×`**, and `852088.stl` **`10.0×`**. It still misses the pre-registered library-merge bars on `cube` 2 % (`10/14` clean, `2` timeouts, `8.16 s` completed median = `1.35×` vs Path 2b, `2/720` mem mismatches) because `ExactMeshArrangement` only accepts `double` `DMesh3` inputs (forcing dirty-polygon peeling of non-integer rational Cyrus-Beck vertices) and because strict `localMax` `VG-FC` skips saddle facets on `0.001`-rad concave creases (`105338.stl` `tet`/`ico`).

No GPL/LGPL/CGAL code was opened or read; implemented from published papers only.

---

## 1. Papers Cited (Approach Only)

- Guibas & Seidel (1987), *Computing convolutions by reciprocal search*, DCG 2(1).
- Lien (2008), *A Simple Method for Computing Minkowski Sum Boundary in 3D Using Collision Detection*, WAFR 2008, STAR 57.
- Campen & Kobbelt (2010), *Polygonal Boundary Evaluation of Minkowski Sums and Swept Volumes*, CGF 29(5) (SGP 2010).
- Barki, Denis & Dupont (2011), *Contributing Vertices-Based Minkowski Sum of a Non-Convex–Convex Pair of Polyhedra*, ACM TOG 30(1).
- Behar & Lien (2011), *Fast and robust 2D Minkowski sum using reduced convolution*, IEEE/RSJ IROS 2011.

---

## 2. Algorithm Evaluated (`benchmarks/MinkowskiConvolutionSpike/`)

Given a closed outward-oriented general solid $G$ and a strictly convex tool $C$ (verified and decomposed via `ConvexHull3.IsClosedMeshConvex`):

1. **Shared exact $2^{e_{\min}}$ integer grid** (`BigInteger` coordinates via `ExactPoint3.Decompose`).
2. **Exact reduced-convolution boundary superset $\mathcal{S}$ grouped by exact `PlaneKey`:**
   - **`FG-VC` (Round 2 boundary-edge decomposition):** group triangles of $G$ by exact outward `PlaneKey` into coplanar regions $R$. When $|S_t| = 1$, emit $R + v^*$; when $|S_t| \ge 2$, pick $s_0 \in S_t$, emit $R + s_0$, extract boundary directed edges $\partial R$ (1-for-1 opposite cancellation), and emit the exact 2D convex hull of $e + S_t$ for each $e \in \partial R$.
   - **`VG-FC` (Round 2 redundant skip):** for each merged convex facet $q \in F_C$ (normal $n_q$) and vertex $v \in V_G$, skip $v$ if an incident triangle of $G$ already has primitive outward normal $\text{PrimDir}(n_q)$; otherwise emit $v + q$ iff $\forall u \in N_G(v),\ (u - v) \cdot n_q \le 0$.
   - **`EG-EC`:** for each strictly convex edge $e_G = (v_1, v_2)$ of $G$ and edge $e_C = (c_1, c_2)$ of $C$, emit the parallelogram $(v_1+c_1, v_2+c_1, v_2+c_2, v_1+c_2)$ when $\pm((v_2-v_1) \times (c_2-c_1))$ lies in both closed positive normal cones.
3. **Exact 2D Cyrus-Beck planar union per `PlaneKey` (`PlanarUnion2D.cs`, Round 2):**
   - 1-for-1 opposite-edge cancellation, `MinU` sweep-and-prune overlap search, exact rational Cyrus-Beck edge clipping, loop stitching (sharpest left turn at pinched vertices), collinear simplification, hole bridging, and exact 2D ear triangulation.
   - **Single-side dirty-polygon peeling (max 3 rounds):** because `ExactMeshArrangement` only accepts `double` `DMesh3` vertices, rounding a non-integer rational Cyrus-Beck intersection (`ep.W > 1`) can shift it ~0.5 ulp off adjacent 3D edges and leak cells (`89518.stl`: `Vol` `47,922` → `0.183`, restored immediately when the `5` non-integer vertices across `4/1,635` planes were skipped). Dirty peeling emits only `e.Owner` polygons with non-exact-in-double clipped endpoints as original outward fans so cancelled interior $R + s_0$ triangles are never disturbed.
4. **Single `ExactMeshArrangement`** (`SelfIntersections = true`, `RegionClipping = false`, invoked via reflection so zero library or `.csproj` edits are made) with exact `coplanar_stack` representative filtering and `UndirectedTriKey` dedup.
5. **Manifold patch grouping + iterative dangling-patch pruning (Round 2):** iteratively remove patches touching degree-1 active edges (aborted if $> 75\,\%$ of triangles would be removed) so interior concave flaps cannot merge interior and exterior cells.
6. **Exact 3D cell-graph classification (Round 2):** Union-Find over $2P$ patch-sides ordered cyclically around every seam edge using exact `ExactPoint3` `Orient3d` and half-plane dot predicates; classify each cell once at its maximum-clearance interior sample point (ray-bounded, unbounded exterior short-circuit when `arrBoundaryEdges == 0`). Self-merged patches (`posRoot == negRoot`) fall back to direct two-sided ray-bounded membership sampling.

---

## 3. Measured Comparison: Round 1 vs Round 2 vs PR #3080 Path 2b (`tree8`)

All spike runs: `Release`, `net10.0`. PR #3080 Path 2b baseline values come from `benchmarks/MinkowskiSumBenchmark/README.md` on PR #3080 (same Thingi10K models, `cube`/`tet`/`ico` at 2 % diagonal, same `SupErr` and 60-sample `Mem` oracles).

### 3.1 Procedural Canaries (`--canaries-only`, `Release`, `net10.0`)

| Canary | TrisG | ExpectedVol | Round 1 Superset / `ms` | Round 2 Superset / `ms` | Path 2b `ms` | Round 2 Clean / `bE` | RelVolErr | SupErr | Mem |
|---|---:|---:|---:|---:|---:|---|---:|---:|---|
| `cube+cube` | 12 | `8` | `100` / `208` | **`12`** / `178` | `173` | clean / `0` | `0.00E+00` | `0.00E+00` | `0/60` |
| `lshape+cube` | 24 | `5.078125` | `297` / `170` | **`20`** / **`33`** | `374` | clean / `0` | `0.00E+00` | `4.44E-16` | `0/60` |
| `hollowbox+smallcube` | 24 | `87.75` | `264` / `150` | **`72`** / **`82`** | n/a | clean / `0` | `0.00E+00` | `8.88E-16` | `0/60` |
| `hollowbox+largecube` | 24 | `343` | `264` / `116` | **`36`** / **`29`** | n/a | clean / `0` | `0.00E+00` | `1.78E-15` | `0/60` |
| `sphere300+cube` (5 %, `CubeMapping`) | 300 | n/a | `734` / `286` | **`300`** / **`110`** | `1,362` | clean / `0` | — | `2.22E-16` | `0/60` |
| `sphere300+ico12` (5 %, `CubeMapping`) | 300 | n/a | `626` / `290` | **`524`** / **`235`** | `2,533` | clean / `0` | — | `4.44E-16` | `0/60` |

Note: across the 5 canary preambles in the Round 2 suite run, `sphere300+cube` ranged `105–215 ms` and `sphere300+ico12` ranged `234–515 ms`; all `6/6` canaries had `fb = 0`, `bE = 0`, exact volume, and `0/360` mem mismatches.

### 3.2 Real-Data Suites (Thingi10K, local `<thingi10k-dir>`, `Release`, `net10.0`)

| Suite | Round 1 OK / Clean / Med | Round 2 OK / Clean / Med | Path 2b OK / Clean / Med | Round 2 vs Path 2b | Round 2 Mem |
|---|---|---|---|---:|---|
| `cube` 2 %, 14 models `<= 2,500` tris (`60 s`) | `7/14` / `5/14` / `23.58 s` | `12/14` / `10/14` / **`8.16 s`** | `14/14` / `14/14` / `10.99 s` | `1.35×` (completed 12) | `2/720` |
| `tet` 2 %, 4 models `<= 1,160` tris (`60 s`) | `4/4` / `3/4` / `2.05 s` | `4/4` / `3/4` / **`0.87 s`** | `4/4` / `4/4` / `6.39 s` | **`7.32×`** | `0/240` |
| `ico` 2 %, 4 models `<= 1,160` tris (`60 s`) | `4/4` / `3/4` / `1.89 s` | `4/4` / `3/4` / **`0.96 s`** | `4/4` / `4/4` / `7.93 s` | **`8.27×`** | `0/239` |
| `112230.stl` (`2,692` tris, `cube` 2 %) | Timeout `> 45 s` | `1/1` / `0/1` / `50.32 s` (`bE=0`, `Vol=44,883`) | `1/1` / `1/1` / `18.88 s` | `0.38×` | `0/60` |
| `129918.stl` (`3,536` tris, curved, `cube` 2 %) | `1/1` / `1/1` / `1.52 s` | `1/1` / `1/1` / **`0.65 s`** | `1/1` / `1/1` / `19.97 s` | **`30.8×`** | `0/60` |
| `852088.stl` (`5,434` tris, `cube` 2 %) | `1/1` / `1/1` / `43.73 s` | `1/1` / `1/1` / **`3.04 s`** | `1/1` / `1/1` / `30.45 s` | **`10.0×`** | `0/60` |
| `1601406.stl` (`14,802` tris, `cube` 2 %, `90 s`) | Timeout `> 45 s` | `1/1` / **`1/1`** / **`78.86 s`** (`bE=0`) | `0/1` / — / Timeout `> 90 s` | **completes clean** | `0/58` |

For diagnostic comparison (before dirty-polygon peeling, where `PlanarUnion2D` rounded `ep.W > 1` vertices directly to `double` with `fb = 0`), Suite 1 ran **`14/14` Success in `0.85 s` median (`12.9×` faster than Path 2b, max `2.09 s`)** and `1601406.stl` ran in **`17.80 s`** — proving the remaining runtime gap is caused by the `double`-only `ExactMeshArrangement` input boundary, not by the reduced-convolution algorithm itself.

Full per-model tables and diagnostic ablations are in [benchmarks/MinkowskiConvolutionSpike/README.md](../../benchmarks/MinkowskiConvolutionSpike/README.md).

---

## 4. Verdict Against Pre-Registration (`#3077`)

| Criterion | Bar | Round 1 | Round 2 (final) | Result |
| --- | --- | --- | --- | --- |
| 6 procedural canaries | all clean, exact vol, `0` mem | `6/6` clean, `0/360` mem | `6/6` clean, `bE=0`, `0/360` mem | **PASS** |
| Arrangement triangle reduction | `>= 5×` fewer tris entering | `ArrOut` exploded to `1.20M` | `105338` `79k`, `107068` `5.2k`, `852088` `72.7k`; peeled CAD faces still spike (`892k` on `40614`) | **MIXED** |
| `<= 2,500` tris (`cube` 2 %) median speedup | `>= 3×` (kill `< 2.0×`) | `7/14` Timeout; `23.58 s` | `12/14` Success, `2` Timeout; completed median `8.16 s` (`1.35×` vs Path 2b `10.99 s`) | **KILL** |
| `129918` / `852088` / `1601406` | `< 5 s` / `< 8 s` / `< 20 s` | `1.52 s` / `43.73 s` / Timeout | **`0.65 s`** (pass) / **`3.04 s`** (pass) / `78.86 s` (fail, clean) | **PARTIAL** |
| Cleanliness & membership (`<= 2,500`, `cube`) | `100 %` clean, `0` mem | `5/14` clean, `1/420` mem | `10/14` clean, `2/720` mem (`196194`, `904481`) | **FAIL** |

**Verdict: stopped, cause understood.** Do **not** merge reduced convolution into library code in its current bench-only form.

---

## 5. Root Causes & Re-Openable Leads

1. **Exact-rational input boundary (biggest lever: `8.16 s` → `0.85 s` = `9.6×`):** `ExactMeshArrangement` only accepts `double` `DMesh3` meshes before `Compute()`. Round 2 proved on `89518.stl` that just `5` rounded Cyrus-Beck vertices (`ep.W > 1`) across `4/1,635` planes caused shell cracks (`Vol` `47,922` → `0.183`, restored to `clean` when skipped). Adding an `AddRationalInput` / pre-`Compute` exact-vertex path in `ExactMeshArrangement` removes dirty-polygon peeling completely and unlocks the measured `0.85 s` median (`12.9×` vs Path 2b) and `17.8 s` on `1601406.stl` (14,802 tris).
2. **Saddle-vertex `VG-FC` facets (`105338.stl` `tet`/`ico`):** strict `localMax` rejected `(±1.25, -11.655, 4.002)` because a `0.001`-rad concave crease gave exact `dG2 · nq = +1.48E-4 > 0`. Both `MINK_ALL_VG=1` and a broad `gVertHasReflexEdge` + `hasPosFace` heuristic fixed `105338.stl` (`tet` `clean`, `Vol = 4185.305541`; `ico` `clean`, `Vol = 3934.651447`; `0/60` mem), confirming the diagnosis, but the broad heuristic blew up `VG-FC` on CAD (`129892.stl`: `36` → `5,570`, `0.34 s` → `31.5 s`, `5` Suite 1 timeouts) and was reverted. A follow-up needs the exact vertex-normal-cone / positive-span test.
3. **Non-manifold pinch edges & leaked shells (`112230`, `196194`, `904481`):** `112230.stl` had `bE = 0` and exact `0/60` mem after dangling-patch pruning yet `dropped = 17` (`NonManifoldID`), showing two filled cells kissing along a degree-4 edge that `DMesh3` cannot store without vertex duplication. `196194.stl` and `904481.stl` still retained `bE = 1,103 / 1,164` after pruning, leaking their outer shell (`selfMerged`), so mixing `UnionFind` cells with per-patch two-sided fallback created `dropped = 853 / 1,878` non-manifold edges.
4. **Weakest point of this spike:** `PlanarUnion2D` runs on `double`-rounded grid inputs without an exact `ExactMeshArrangement` rational-vertex constructor, and `cellInSum` classification on `44058.stl` (`45.5 s`) / `1601406.stl` (`70.3 s`) dominates runtime once `ArrOut` grows into hundreds of thousands of triangles.
