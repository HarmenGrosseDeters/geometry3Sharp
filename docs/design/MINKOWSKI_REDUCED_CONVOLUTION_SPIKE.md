# 3D Reduced-Convolution Minkowski Sum Spike

Status: **Bench/docs spike record (Round 3)** — branch `g3/minkowski-reduced-convolution-spike` from `3daa32c2`, pre-registered on [issue #3077](https://github.com/HarmenGrosseDeters/geometry3Sharp/issues/3077#issuecomment-7879551480). The `internal` `ExactMeshArrangement.RationalMesh` hook and its 17 unit tests (`ExactArrangementRationalInputTests.cs`) were **removed from this PR** and archived on branch [`g3/exact-arrangement-rational-hook-archive`](https://github.com/HarmenGrosseDeters/geometry3Sharp/tree/g3/exact-arrangement-rational-hook-archive) (`fb813447132f0bb7bb69f505cbfb2b4217e16cb3`) so this stopped spike stays docs/benchmark-only with zero unused Tier-L exact code merged to `master`.

Verdict (Round 3): **`stopped; kill-rule causes diagnosed (not confirmed by a fix); side-swap root cause not isolated`** — the pre-registered kill rule (`#3077`) fired on two bars, with local diagnostics posted on [issue #3077](https://github.com/HarmenGrosseDeters/geometry3Sharp/issues/3077#issuecomment-7884021508):
1. `1601406.stl` (14,802 tris) took **`34.56 s`** at `3a3eee81` (`37.28 s` at `fb813447`; `> 30 s` kill rule, `> 20 s` hypothesis bar), dominated by `patchGrp` (`30,651.6 ms`, `92.7 %` of `cls`). Sub-phase timers and key construction point to .NET `Int64.GetHashCode()` (`a ^ b`) hash collisions on `Dictionary<long, ...>` keyed by `UndirectedKey(a, b)` in the spike harness (**not yet confirmed by a fix-and-rerun**).
2. Real-data cleanliness missed the `100 %` bar: **`12/14` clean** on Suite 1 (`<= 2,500` tris, `cube` 2 %) and **`23/26` clean** across all real-data runs; `3/26` runs (`196194.stl`, `904481.stl`, `112230.stl`) ended `not closed` (`DMesh3.AppendTriangle` dropped `6`, `187`, `17` triangles; `bEdges = 10 / 243 / 17`, `nmEdges = 0`). Pre-assembly `keptTris` has `0` boundary/odd edges and `0` same-direction edges; every drop is `NonManifoldID (-2)` on `(2,2)` degree-4 pinch edges between `dec = +1` and `dec = -1` patches, indicating a global `z_min` exterior-plane side-swap (`flip > 0`, root cause not isolated) plus lack of seam vertex splitting during assembly.

What the Round 3 measurement (collected on `3a3eee81`, before `bc05166c` moved rational pairs to the serial `intersect_rational` pass) supports: adding the `internal` pre-`Compute()` `RationalMesh` hook (archived on `g3/exact-arrangement-rational-hook-archive`) removed dirty-polygon peeling from `PlanarUnion2D.cs`, eliminated timeouts (`32/32` finished vs `2` timeouts in Round 2), gave `0` arrangement-stage deduplicated boundary edges (`bE = 0`, measured before patch extraction and `DMesh3` assembly) and `fb = 0` on `32/32`, `0/1,917` membership mismatches, `6/6` clean canaries (`RelVolErr = 0`), `4/4` clean on `tet` (`0.77 s`) and `ico` (`0.94 s`), and Suite 1 median `1.89 s` (`4.32×` faster than Round 2 `8.16 s` at `9c0b7cdc`; `5.82×` non-interleaved ref vs PR #3080 Path 2b `10.99 s`). Reduced convolution itself remains bench-only in `benchmarks/MinkowskiConvolutionSpike/`.

No GPL/LGPL/CGAL code was opened or read; implemented from published papers only.

---

## 1. Papers Cited (Approach Only)

- Guibas & Seidel (1987), *Computing convolutions by reciprocal search*, DCG 2(1).
- Lien (2008), *A Simple Method for Computing Minkowski Sum Boundary in 3D Using Collision Detection*, WAFR 2008, STAR 57.
- Campen & Kobbelt (2010), *Polygonal Boundary Evaluation of Minkowski Sums and Swept Volumes*, CGF 29(5) (SGP 2010).
- Barki, Denis & Dupont (2011), *Contributing Vertices-Based Minkowski Sum of a Non-Convex–Convex Pair of Polyhedra*, ACM TOG 30(1).
- Behar & Lien (2011), *Fast and robust 2D Minkowski sum using reduced convolution*, IEEE/RSJ IROS 2011.

---

## 2. Algorithm Evaluated (`benchmarks/MinkowskiConvolutionSpike/` + archived `RationalMesh` hook)

Given a closed outward-oriented general solid $G$ and a strictly convex tool $C$ (verified and decomposed via `ConvexHull3.IsClosedMeshConvex`):

1. **Shared exact $2^{e_{\min}}$ integer grid** (`BigInteger` coordinates via `ExactPoint3.Decompose`).
2. **Exact reduced-convolution boundary superset $\mathcal{S}$ grouped by exact `PlaneKey`:**
   - **`FG-VC` (boundary-edge decomposition):** group triangles of $G$ by exact outward `PlaneKey` into coplanar regions $R$. When $|S_t| = 1$, emit $R + v^*$; when $|S_t| \ge 2$, pick $s_0 \in S_t$, emit $R + s_0$, extract boundary directed edges $\partial R$ (1-for-1 opposite cancellation), and emit the exact 2D convex hull of $e + S_t$ for each $e \in \partial R$.
   - **`VG-FC` (redundant skip):** for each merged convex facet $q \in F_C$ (normal $n_q$) and vertex $v \in V_G$, skip $v$ if an incident triangle of $G$ already has primitive outward normal $\text{PrimDir}(n_q)$; otherwise emit $v + q$ iff $\forall u \in N_G(v),\ (u - v) \cdot n_q \le 0$.
   - **`EG-EC`:** for each strictly convex edge $e_G = (v_1, v_2)$ of $G$ and edge $e_C = (c_1, c_2)$ of $C$, emit the parallelogram $(v_1+c_1, v_2+c_1, v_2+c_2, v_1+c_2)$ when $\pm((v_2-v_1) \times (c_2-c_1))$ lies in both closed positive normal cones.
3. **Single-pass exact 2D Cyrus-Beck planar union per `PlaneKey` (`PlanarUnion2D.cs`, Round 3):**
   - 1-for-1 opposite-edge cancellation, `MinU` sweep-and-prune overlap search, exact rational Cyrus-Beck edge clipping, loop stitching (sharpest left turn at pinched vertices), collinear simplification, hole bridging, and exact 2D ear triangulation.
   - **No dirty-polygon peeling and no `double` rounding:** non-overlapping planes emit `ExactPoint3.FromInteger` directly; overlapping planes emit exact `Reconstruct3D` `ExactPoint3` vertices directly into a shared rational triangle soup on the `eMin` grid.
4. **Single `ExactMeshArrangement` with exact `RationalMesh` inputs (archived on [`g3/exact-arrangement-rational-hook-archive`](https://github.com/HarmenGrosseDeters/geometry3Sharp/tree/g3/exact-arrangement-rational-hook-archive) at `fb813447132f0bb7bb69f505cbfb2b4217e16cb3`, removed from this PR):**
   - Evaluated via an additive `internal readonly struct RationalMesh(ExactPoint3[] vertices, Index3i[] triangles, int scaleExp)` and `internal ExactMeshArrangement(List<DMesh3> meshes, List<RationalMesh> rationalMeshes)` (invoked from the spike via reflection with `SelfIntersections = true`, `RegionClipping = false`; zero `.csproj` or public API changes).
   - Validated `W > 0`, non-null arrays, and in-range indices; unified `ScaleExp` across `DMesh3` and `RationalMesh` inputs; welded coincident exact `ExactPoint3` vertices across meshes; checked degeneracy via exact homogeneous cross product; computed exact homogeneous `compute_planes()` and `edge_plane()` with GCD reduction and overflow-safe `PlaneApprox` scaling; supported `W > 1` origins in `LocalPoints.Get()` via exact `BigInteger` subtraction rounded once; padded rational BVH boxes by 2 IEEE-754 ULPs outward; used filtered+exact `point_side_of_triangle()` (guarded against `Infinity` overflow in `plane_value`) in `separated()`, `one_side_except_shared()`, `touch_only()`, and `intersect_rational()`.
   - Z3-anchored `cull()` and `intersect()` remained verbatim to `origin/master`; **all triangle pairs containing a rational triangle ran serially via `intersect_rational()`** (making the arrangement pass single-threaded whenever most input triangles are rational; on `1601406.stl`, `arr` rose from `1,830 ms` at `3a3eee81` to `2,383 ms` at `fb813447`).
   - `CullOutsideOf`/`CullTest`, `RegionClipping`, and `BuildRegions` threw `InvalidOperationException` on rational inputs; double-only accelerators (`LinearCoplanarPairs`, `OutlierBoxPartition`, hub-star join, `apart_on_the_line`) were disabled when rational inputs were present.
   - **Neutrality caveat discovered in review:** on archive commit `fb813447`, `OnPlaneByConstruction` treated `PointKind.Rational` like `PointKind.Input`. Because `AddPoint(ExactPoint3)` (called by existing `DMesh3` paths such as `ExactMeshBoolean.Classification.cs` and `ExactMeshCoplanarPlane.cs`) also produces `PointKind.Rational`, that branch could change on `DMesh3`-only inputs. When the hook returns in the follow-up PR, it must be gated on `has_rational_inputs()`.
5. **Manifold patch grouping + iterative dangling-patch pruning + exact 3D cell-graph classification:** Union-Find over $2P$ patch-sides ordered cyclically around every seam edge using exact `ExactPoint3` `Orient3d` and half-plane dot predicates; classify each cell once at its maximum-clearance interior sample point (ray-bounded, unbounded exterior short-circuit when `arrBoundaryEdges == 0`).

---

## 3. Measured Comparison: Round 1 vs Round 2 (peeled) vs Round 3 (exact-rational) vs PR #3080 Path 2b

All spike runs: `Release`, `net10.0`.
- Round 3 timings below were measured at **`3a3eee81`** (before `bc05166c` moved rational pairs to the serial `intersect_rational` pass).
- Round 2 timings were measured at **`9c0b7cdc`** (dirty-polygon peeling into `double` `DMesh3`).
- Round 1 timings were measured at **`8316c69f`** (no `PlanarUnion2D`, no cell graph).
- PR #3080 Path 2b baseline values come from a **separate, non-interleaved run** (`benchmarks/MinkowskiSumBenchmark/README.md` on PR #3080; same Thingi10K models, `cube`/`tet`/`ico` at 2 % diagonal, same `SupErr` and 60-sample `Mem` oracles), not an interleaved same-run A/B. Every Path 2b ratio below is marked **`non-interleaved ref`**.

### 3.1 Procedural Canaries (Round 3 commit `3a3eee81`; Round 2 `9c0b7cdc`; Round 1 `8316c69f`; `--canaries-only`, `Release`, `net10.0`)

| Canary | TrisG | ExpectedVol | Round 1 Sup / `ms` (`8316c69f`) | Round 2 Sup / `ms` (`9c0b7cdc`) | Round 3 Sup / `ms` (`3a3eee81`) | Path 2b `ms` (non-interleaved ref) | Round 3 Clean / `bE` / `fb` (`3a3eee81`) | RelVolErr | SupErr | Mem |
|---|---:|---:|---:|---:|---:|---:|---|---:|---:|---|
| `cube+cube` | 12 | `8` | `100` / `208` | `12` / `178` | **`12`** / `258` | `173` | clean / `0` / `0` | `0.00E+00` | `0.00E+00` | `0/60` |
| `lshape+cube` | 24 | `5.078125` | `297` / `170` | `20` / `33` | **`20`** / **`24`** | `374` | clean / `0` / `0` | `0.00E+00` | `4.44E-16` | `0/60` |
| `hollowbox+smallcube` | 24 | `87.75` | `264` / `150` | `72` / `82` | **`72`** / `137` | n/a | clean / `0` / `0` | `0.00E+00` | `8.88E-16` | `0/60` |
| `hollowbox+largecube` | 24 | `343` | `264` / `116` | `36` / `29` | **`36`** / `55` | n/a | clean / `0` / `0` | `0.00E+00` | `1.78E-15` | `0/60` |
| `sphere300+cube` (5 %, `CubeMapping`) | 300 | n/a | `734` / `286` | `300` / `110` | **`300`** / `147` | `1,362` | clean / `0` / `0` | — | `2.22E-16` | `0/60` |
| `sphere300+ico12` (5 %, `CubeMapping`) | 300 | n/a | `626` / `290` | `524` / `235` | **`476`** / `367` | `2,533` | clean / `0` / `0` | — | `4.44E-16` | `0/60` |

### 3.2 Real-Data Suites (Round 3 commit `3a3eee81`; Round 2 commit `9c0b7cdc`; Path 2b non-interleaved ref; Thingi10K, local `<thingi10k-dir>`, `Release`, `net10.0`)

| Suite | Round 2 (`9c0b7cdc`, peeled) OK / Clean / Med | Round 3 (`3a3eee81`, exact-rational) OK / Clean / Med | Path 2b (non-interleaved ref) OK / Clean / Med | Ratio vs Path 2b (non-interleaved ref) | Round 3 Mem (`3a3eee81`) |
|---|---|---|---|---:|---|
| `cube` 2 %, 14 models `<= 2,500` tris (`60 s`) | `12/14` / `10/14` / `8.16 s` | `14/14` / `12/14` / `1.89 s` (max `3.43 s`) | `14/14` / `14/14` / `10.99 s` | `5.82×` non-interleaved ref (`4.32×` vs R2) | `0/840` |
| `tet` 2 %, 4 models `<= 1,160` tris (`60 s`) | `4/4` / `3/4` / `0.87 s` | `4/4` / `4/4` / `0.77 s` (max `1.10 s`) | `4/4` / `4/4` / `6.39 s` | `8.30×` non-interleaved ref | `0/240` |
| `ico` 2 %, 4 models `<= 1,160` tris (`60 s`) | `4/4` / `3/4` / `0.96 s` | `4/4` / `4/4` / `0.94 s` (max `1.12 s`) | `4/4` / `4/4` / `7.93 s` | `8.45×` non-interleaved ref | `0/239` |
| `112230.stl` (`2,692` tris, `cube` 2 %) | `1/1` / `0/1` / `50.32 s` | `1/1` / `0/1` / `5.98 s` (`not closed`, `dropped=17`) | `1/1` / `1/1` / `18.88 s` | `3.16×` non-interleaved ref (`8.41×` vs R2) | `0/60` |
| `129918.stl` (`3,536` tris, curved, `cube` 2 %) | `1/1` / `1/1` / `0.65 s` | `1/1` / `1/1` / `0.69 s` | `1/1` / `1/1` / `19.97 s` | `28.9×` non-interleaved ref | `0/60` |
| `852088.stl` (`5,434` tris, `cube` 2 %) | `1/1` / `1/1` / `3.04 s` | `1/1` / `1/1` / `1.13 s` | `1/1` / `1/1` / `30.45 s` | `27.1×` non-interleaved ref | `0/60` |
| `1601406.stl` (`14,802` tris, `cube` 2 %, `90 s`) | `1/1` / `1/1` / `78.86 s` | `1/1` / `1/1` / `34.56 s` (`arr=1.83 s`, `cls=31.16 s`) | `0/1` / — / Timeout `> 90 s` | completes clean (non-interleaved ref; `2.28×` vs R2) | `0/58` |

Full per-model tables (including Round 1 `8316c69f` and Round 2 `9c0b7cdc` baselines) are in [benchmarks/MinkowskiConvolutionSpike/README.md](../../benchmarks/MinkowskiConvolutionSpike/README.md).

---

## 4. Verdict Against Pre-Registration (`#3077`)

| Criterion | Bar | Round 2 (peeled, `9c0b7cdc`) | Round 3 (exact-rational, `3a3eee81`) | Result |
| --- | --- | --- | --- | --- |
| 6 procedural canaries | all clean, exact vol, `0` mem | `6/6` clean, `0/360` mem | `6/6` clean, `RelVolErr = 0`, `0/360` mem | **PASS** |
| Arrangement triangle reduction | `>= 5×` fewer tris entering | peeled CAD spiked (`40614`: `892k`, `44058`: `728k`) | `40614`: `4,665`, `44058`: `5,352`, `1601406`: `130,399` arr-out (`30,439` superset vs `14,507` Path 2b hulls) | **NOT INTERLEAVED / PARTIALLY MEASURED** (Path 2b per-model arrangement-input counts not logged in same run) |
| `<= 2,500` tris (`cube` 2 %) median speedup | `>= 3×` (kill `< 2.0×`) | `12/14` OK, `8.16 s` (`1.35×` non-interleaved ref) | `14/14` OK, `1.89 s` (`5.82×` non-interleaved ref vs Path 2b `10.99 s`; `4.32×` vs R2) | **PASS (non-interleaved ref)** |
| `129918` / `852088` / `1601406` | `< 5 s` / `< 8 s` / `< 20 s` (kill `1601406 > 30 s`) | `0.65 s` / `3.04 s` / `78.86 s` | `0.69 s` / `1.13 s` / **`34.56 s`** (`cls=31.16 s`, `> 30 s` kill rule) | **KILL** |
| Cleanliness & membership (`<= 2,500`, `cube`) | `100 %` clean, `0` mem | `10/14` clean, `2/720` mem | **`12/14` clean** (`196194`, `904481` `not closed`; `23/26` clean across all real runs), `0/840` mem | **FAIL** |
| Alternate tools (`tet`, `ico` 2 %) | clean, fast | `3/4` clean each | `4/4` clean each (`0.77 s` / `0.94 s`, `0` mem) | **PASS** |

**Overall verdict: `stopped; kill-rule causes diagnosed (not confirmed by a fix); side-swap root cause not isolated`** — the pre-registered kill rule fired on `1601406.stl` (`34.56 s > 30 s` at `3a3eee81`, `37.28 s` at `fb813447`, diagnosed from timers/key construction as `patchGrp` hash collisions in `cls`, not confirmed by a fix-and-rerun), and real-data cleanliness missed the `100 %` bar (`12/14` clean on Suite 1, `23/26` clean overall, `3/26` ending `not closed` from `(2,2)` pinch seams indicating a `z_min` side-swap whose root cause is not isolated, plus unsplit `DMesh3.AppendTriangle`).

---

## 5. Local Diagnosis (`#3077`, commit `fb813447`, `Release`, `net10.0`, `cube` 2 %)

Full output posted on [issue #3077](https://github.com/HarmenGrosseDeters/geometry3Sharp/issues/3077#issuecomment-7884021508). Measured locally on `fb813447` (before removing the hook to create this docs/bench record).

### 5.1 Sub-phase timers inside `cls` (commit `fb813447`)

| Model | TrisG | DedupTris | `conv` (ms) | `arr` (ms) | `cls` (ms) | `tot` (ms) | `patchGrp` | `fanSort` | `rayBuild` | `candsSort` | `rayCasts` | `isInSum` | `patchSel` (`fbRay`/`fbIn`) | `assemble` |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| `1601406.stl` | 14,802 | 130,399 | 1,844 | 2,383 | 33,054 | 37,282 | **30,651.6** (92.7 %) | 106.0 | 188.1 | 90.5 | 45.6 | 20.7 | 2.4 (0.0/0.0) | 1,146.7 |
| `112230.stl` | 2,692 | 55,523 | 1,264 | 1,249 | 3,534 | 6,047 | **2,445.1** (69.2 %) | 125.1 | 117.5 | 57.3 | 350.4 | 49.8 | 1.6 (0.0/0.0) | 352.2 |
| `904481.stl` | 1,520 | 12,220 | 517 | 707 | 908 | 2,133 | 203.8 (22.4 %) | 7.9 | 9.6 | 35.4 | 1.2 | 0.2 | 0.3 (0.0/0.0) | **586.9** (64.6 %) |
| `196194.stl` | 1,254 | 11,550 | 693 | 637 | 806 | 2,136 | 311.8 (38.7 %) | 32.0 | 66.2 | 32.2 | 31.1 | 6.6 | 1.7 (0.2/0.3) | 308.6 |
| `105338.stl` (clean) | 1,044 | 2,135 | 798 | 344 | 129 | 1,271 | 36.5 | 0.7 | 24.5 | 6.6 | 0.5 | 0.1 | 0.1 (0.0/0.0) | 55.2 |

Counters (`fb813447`):
- `1601406.stl`: `seamGe3=1479`, `fanO=5401`, `fanD=2683`, `rays=2485`, `extSC=1`, `inSum=225`, `posEqNeg=0`.
- `112230.stl`: `seamGe3=7607`, `fanO=25133`, `fanD=11430`, `rays=10996`, `extSC=2`, `inSum=952`, `posEqNeg=0`.
- `904481.stl`: `seamGe3=175`, `fanO=660`, `fanD=342`, `rays=69`, `extSC=29`, `inSum=3`, `posEqNeg=0`.
- `196194.stl`: `seamGe3=1101`, `fanO=3583`, `fanD=1970`, `rays=791`, `extSC=3`, `inSum=74`, `posEqNeg=1`.
- `105338.stl`: `seamGe3=16`, `fanO=48`, `fanD=32`, `rays=25`, `extSC=1`, `inSum=2`, `posEqNeg=0`.

**Diagnosed cause of `cls = 33.05 s` on `1601406.stl` (not confirmed by a fix):** `fanSort + rayBuild + rayCasts + isInSum` totals **`360.4 ms`**, while **`patchGrp` takes `30,651.6 ms` (`92.7 %` of `cls`)**. `benchmarks/MinkowskiConvolutionSpike/Program.cs` uses `Dictionary<long, ...>` keyed by `UndirectedKey(a, b) = ((long)min << 32) | (uint)max` (`edgeRefs`, `edgeActive`, `ec` in `assemble`, `gEdgeAdj`, `cEdgeAdj`, `boundaryEdges`), which triggers .NET `Int64.GetHashCode() == a ^ b` bucket-chain collisions on adjacent vertex indices. No fix-and-rerun is recorded here, so whether `1601406.stl` drops under `30 s` once the harness key comparer is fixed remains unverified. Meanwhile `arr` rose `+0.55 s` (`1,830 ms` at `3a3eee81` → `2,383 ms` at `fb813447`) from moving rational pairs to serial `intersect_rational`.

### 5.2 Pre-assembly `keptTris` closedness & pinch-edge audit (commit `fb813447`)

| Model | `kept` | `degen` | `dupUndir` | `deg1` | `deg2` (`d2_good` / `d2_sameDir`) | `deg3` | `deg4` (`d4_pinch` / `d4_other`) | `degGt4` | `drop` | `errInv` | `errNM` (`-2`) | `dropFlip` | `dropPos` | `crossGe3` |
|---|---:|---:|---:|---:|---|---:|---|---:|---:|---:|---:|---:|---:|---:|
| `196194.stl` | 2,228 | 0 | 0 | 0 | 3,336 (`3,336` / `0`) | 0 | 3 (`3` / `0`) | 0 | 6 | 0 | **6** | 6 | 0 | 3 |
| `904481.stl` | 6,078 | 0 | 0 | 0 | 8,913 (`8,913` / `0`) | 0 | 102 (`102` / `0`) | 0 | 187 | 0 | **187** | 184 | 3 | 102 |
| `112230.stl` | 4,766 | 0 | 0 | 0 | 7,129 (`7,129` / `0`) | 0 | 10 (`10` / `0`) | 0 | 17 | 0 | **17** | 17 | 0 | 10 |
| `1601406.stl` | 45,408 | 0 | 0 | 0 | 68,112 (`68,112` / `0`) | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 0 |
| `105338.stl` | 1,290 | 0 | 0 | 0 | 1,935 (`1,935` / `0`) | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 0 |

**Diagnosed symptom of `3/26` `not closed` runs (side-swap root cause not isolated):** Pre-assembly `keptTris` has `0` boundary/odd edges (`deg1=0`, `deg3=0`), `0` same-direction edges (`d2_sameDir=0`), `0` degenerate or duplicate edges, and `0` inverted inputs (`polyNegDot=0`, `supNegDot=0`, `copFilt=0`, `dedupSame=0`, `dedupOpp=0`, `flipPosEqNeg=0`). All dropped triangles (`6/6`, `187/187`, `17/17`) fail with `DMesh3.NonManifoldID` (`-2`) strictly on `deg4` `(2,2)` pinch edges (`3`, `102`, `10` edges) between `dec = +1` and `dec = -1` patches (`crossGe3 == d4_pinch`: `3/3`, `102/102`, `10/10`). Sampled flipped patches lie on global `z_min` exterior planes (`-0.9686`, `-1.370`, `-1.1426`) with `inP=True` (`hitP = 0.04–0.33 * diag`) and `inN=False` (`hitN = 2.00 * diag`), indicating a **cell-graph/orientation side-swap on coplanar/sliver seam edges** (evidence, not a proof; model-level root cause not yet isolated), compounded by raw `DMesh3.AppendTriangle` rejecting `(2,2)` edges without seam vertex splitting.

---

## 6. Follow-Up Requirements (`#3077#issuecomment-7884021508`) & Weakest Points

1. **Weakest points of this spike record:**
   - **The `34.56 s` kill rests on an unconfirmed harness hash-collision diagnosis, while the `3/26` `not closed` failure is real and unfixed (the model-level root cause of the `z_min` side-swap is not isolated).**
   - The `RationalMesh` hook is no longer in this branch, so reproducing the Round 3 benchmark requires checking out archive branch `g3/exact-arrangement-rational-hook-archive` (`fb813447`).
   - All Round 3 main table timings were measured at `3a3eee81` (prior to serial `intersect_rational` in `bc05166c`); the `fb813447` diagnosis measured only 5 models.
   - All Path 2b speedup ratios compare separate non-interleaved runs, and arrangement triangle reduction remains only partially measured.
   - On archive commit `fb813447`, `ExactArrangementRationalInputTests` passed `17/17` with 8 hand-applied mutants killed (`M1`–`M7`), but Mutant `C2` survived and edge-plane `intersect_coplanar` overflow was untested (both required before the hook returns).
2. **Hook return policy:** The `RationalMesh` hook (archived on [`g3/exact-arrangement-rational-hook-archive`](https://github.com/HarmenGrosseDeters/geometry3Sharp/tree/g3/exact-arrangement-rational-hook-archive) at `fb813447132f0bb7bb69f505cbfb2b4217e16cb3`) returns **only** in the pre-registered follow-up PR (`#3077#issuecomment-7884021508`) once reduced convolution has a real library caller. When restored, it must:
   - Gate `PointKind.Rational` in `OnPlaneByConstruction` on `has_rational_inputs()` so existing `DMesh3`-only paths (`AddPoint(ExactPoint3)`) stay bit-for-bit unchanged;
   - Add the Opus **C2** sub-ULP killer test (rational triangle with one vertex a sub-ULP off a `DMesh3` triangle's plane that still crosses it, so rounded and exact `Orient3d` signs differ; assert no spurious segment/point and parity with `DisableFilters = true`);
   - Add an edge-plane `PlaneApprox` overflow test exercising `intersect_coplanar` (`plane_points_min_max`) when edge-plane coefficients overflow `2^900`;
   - Keep the serial `intersect_rational` note (and consider parallelizing or keeping deterministic order) and rename `SerialEqualsParallel_BuildTriangles_BitIdentical` to reflect that it guards the intersect-loop schedule.
