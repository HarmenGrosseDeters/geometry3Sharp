# 3D Reduced-Convolution Minkowski Sum Spike

Status: **spike (bench/docs-only, zero library edits)** — branch `g3/minkowski-reduced-convolution-spike` from `3daa32c2`, pre-registered on [issue #3077](https://github.com/HarmenGrosseDeters/geometry3Sharp/issues/3077#issuecomment-7879551480).  
Verdict: **stopped, cause understood** — `FG-VC` per-triangle coplanar expansion explodes inside `ExactMeshArrangement` on axis-aligned CAD models paired with a `cube` tool (`7/14` timed out at `60 s`, `5/14` clean, `1/420` mem mismatch), while generic convex tools (`tet`/`ico`) and truly curved meshes with low coplanar overlap beat PR #3080 Path 2b (`tree8`) by **3.1×–13.1×**.

No GPL/LGPL/CGAL code was opened or read; implemented from published papers only.

---

## 1. Papers Cited (Approach Only)

- Guibas & Seidel (1987), *Computing convolutions by reciprocal search*, DCG 2(1).
- Lien (2008), *A Simple Method for Computing Minkowski Sum Boundary in 3D Using Collision Detection*, WAFR 2008, STAR 57.
- Campen & Kobbelt (2010), *Polygonal Boundary Evaluation of Minkowski Sums and Swept Volumes*, CGF 29(5) (SGP 2010).
- Barki, Denis & Dupont (2011), *Contributing Vertices-Based Minkowski Sum of a Non-Convex–Convex Pair of Polyhedra*, ACM TOG 30(1).
- Behar & Lien (2011), *Fast and robust 2D Minkowski sum using reduced convolution*, IEEE/RSJ IROS 2011.

---

## 2. Algorithm Evaluated (`benchmarks/MinkowskiConvolutionSpike/Program.cs`)

Given a closed outward-oriented general solid $G$ and a strictly convex tool $C$ (verified and decomposed via `ConvexHull3.IsClosedMeshConvex`):

1. **Shared exact $2^{e_{\min}}$ integer grid** (`BigInteger` coordinates via `ExactPoint3.Decompose`).
2. **Exact reduced-convolution boundary superset $\mathcal{S}$:**
   - **`FG-VC`:** for each non-degenerate triangle $t$ of $G$ with outward normal $n_t$, find $S_t = \arg\max_{v \in V_C} (n_t \cdot v)$. If $|S_t| = 1$, emit $t + v^*$; if $|S_t| \ge 2$, emit the exact 2D convex hull of $t + S_t$ projected onto the dominant axis of $n_t$.
   - **`VG-FC`:** for each merged convex facet $q \in F_C$ (outward normal $n_q$) and vertex $v \in V_G$, emit $v + q$ iff $\forall u \in N_G(v),\ (u - v) \cdot n_q \le 0$.
   - **`EG-EC`:** for each strictly convex edge $e_G = (v_1, v_2)$ of $G$ ($\det_3(v_1, v_2, \text{opp}_1, \text{opp}_2) < 0$) and edge $e_C = (c_1, c_2)$ of $C$, let $n = (v_2 - v_1) \times (c_2 - c_1)$. If $+n$ or $-n$ lies in both closed positive normal cones $K(e_G)$ and $K(e_C)$, emit the parallelogram $(v_1+c_1, v_2+c_1, v_2+c_2, v_1+c_2)$ oriented with $\pm n$.
   - Built as a **triangle-soup `DMesh3`** so shared edges across `FG-VC`/`VG-FC`/`EG-EC` are never dropped by `DMesh3.AppendTriangle`.
3. **Single `ExactMeshArrangement`** (`SelfIntersections = true`, `RegionClipping = false`, invoked via reflection so zero library or `.csproj` edits are made) with exact `coplanar_stack` representative filtering (matching `ExactMeshBoolean.Classification.cs`) and `UndirectedTriKey` dedup.
4. **Manifold patch grouping** across degree-2 edges with compatible orientation, followed by **ray-bounded membership classification** using a triangle-soup `DMeshAABBTree3` and the exact oracle $x \in G \oplus C \iff (x - C) \cap G \neq \emptyset$ (`TestIntersection` + interior winding checks).

---

## 3. Measured Comparison vs PR #3080 Path 2b (`tree8`)

All spike runs: `Release`, `net10.0`. PR #3080 Path 2b baseline values come from `benchmarks/MinkowskiSumBenchmark/README.md` on PR #3080 (same 14 Thingi10K models, `cube`/`tet`/`ico` at 2 % diagonal, same `SupErr` and 60-sample `Mem` oracles).

### 3.1 Procedural Canaries (`--canaries-only`)

| Canary | TrisG | ExpectedVol | Spike `ms` (`conv/arr/cls`) | Path 2b `ms` | Speedup | Spike Clean | Vol RelErr | SupErr | Mem |
|---|---:|---:|---:|---:|---:|---|---:|---:|---|
| `cube+cube` | 12 | `8` | `208` (`54/84/68`) | `173` | `0.83×` | clean | `0.00E+00` | `0.00E+00` | `0/60` |
| `lshape+cube` | 24 | `5.078125` | `170` (`2/145/21`) | `374` | `2.20×` | clean | `0.00E+00` | `4.44E-16` | `0/60` |
| `hollowbox+smallcube` | 24 | `87.75` | `150` (`2/54/93`) | n/a | n/a | clean | `8.10E-16` | `8.88E-16` | `0/60` |
| `hollowbox+largecube` | 24 | `343` | `116` (`2/69/44`) | n/a | n/a | clean | `0.00E+00` | `1.78E-15` | `0/60` |
| `sphere300+cube` (5 %, `CubeMapping`) | 300 | n/a | `286` (`59/173/53`) | `1,362` | **`4.76×`** | clean | — | `2.22E-16` | `0/60` |
| `sphere300+ico12` (5 %, `CubeMapping`) | 300 | n/a | `290` (`243/33/12`) | `2,533` | **`8.73×`** | clean | — | `4.44E-16` | `0/60` |

Note: on the `task-9548` Suite 1 preamble run, `sphere300+cube` ran in `244 ms` (`5.58×`) and `sphere300+ico12` in `244 ms` (`10.38×`). All `6/6` canaries passed cleanliness, exact volume (including both cavity-preserved and cavity-filled cases), and `0/360` membership mismatches.

### 3.2 Real-Data Suites (Thingi10K, local `<thingi10k-dir>`, `Release`, `net10.0`)

| Suite | Spike OK | Spike Clean | Spike Median | Path 2b `tree8` OK | Path 2b Median | Speedup | Spike Mem |
|---|---:|---:|---:|---:|---:|---:|---|
| `cube` 2 %, 14 models `<= 2,500` tris (`60 s` cap) | `7/14` | `5/14` | `23.58 s` (completed 7; `> 60 s` overall) | `14/14` | `10.99 s` | `< 0.5×` (**failed**) | `1/420` |
| `tet` 2 %, 4 models `<= 1,160` tris (`45 s` cap) | `4/4` | `3/4` | **`2.05 s`** | `4/4` | `6.39 s` | **`3.12×`** | `0/240` |
| `ico` 2 %, 4 models `<= 1,160` tris (`45 s` cap) | `4/4` | `3/4` | **`1.89 s`** | `4/4` | `7.93 s` | **`4.20×`** | `0/239` |
| `129918.stl` (`3,536` tris, curved, `cube` 2 %) | `1/1` | `1/1` | **`1.52 s`** | `1/1` | `19.97 s` | **`13.1×`** | `0/60` |
| `852088.stl` (`5,434` tris, `cube` 2 %) | `1/1` | `1/1` | `43.73 s` | `1/1` | `30.45 s` | `0.70×` | `0/60` |
| `112230.stl` (`2,692` tris, `cube` 2 %, `45 s` cap) | `0/1` | — | Timeout (`> 45 s`) | `1/1` | `18.88 s` | — | — |
| `1601406.stl` (`14,802` tris, `cube` 2 %, `45 s` cap) | `0/1` | — | Timeout (`> 45 s`) | `0/1` | Timeout (`> 90 s`) | — | — |

Full per-model tables are in [benchmarks/MinkowskiConvolutionSpike/README.md](../../benchmarks/MinkowskiConvolutionSpike/README.md).

---

## 4. Verdict Against Pre-Registration (`#3077`)

| Criterion | Bar | Measured | Result |
| --- | --- | --- | --- |
| 6 procedural canaries | all clean, exact vol, `0` mem | `6/6` clean, exact vol (`<= 8.10E-16`), `0/360` mem | **PASS** |
| Arrangement triangle reduction | `>= 5×` fewer tris entering | `Superset` = `2.9k–9.1k` (small), but `ArrOut` exploded to `1.20M` (`192×`) on `105338.stl` (`cube`) | **MIXED / FAIL (post-arr)** |
| `<= 2,500` tris (`cube` 2 %) median speedup | `>= 3×` (kill `< 2.0×`) | `7/14` timed out `> 60 s`; completed median `23.58 s` vs `10.99 s` | **KILL** |
| `129918.stl` / `852088.stl` / `1601406.stl` | `< 5 s` / `< 8 s` / `< 20 s` | `1.52 s` (**pass**) / `43.73 s` (fail) / Timeout `> 45 s` (fail) | **FAIL** |
| Cleanliness & membership (`<= 2,500`, `cube`) | `100 %` clean, `0` mem | `5/14` clean, `1/420` mem mismatch (`904481.stl`) | **FAIL** |

**Verdict: stopped, cause understood.** Do **not** merge reduced convolution into library code in its current form.

---

## 5. Root Cause & Weakest Points

1. **Coplanar `FG-VC` blowup on CAD + `cube`:** When a flat face of $G$ is axis-aligned and $C$ is a `cube`, every triangle on that face produces an overlapping 2D convex hull polygon `t + S_t` in the same plane. With `RegionClipping = false`, `ExactMeshArrangement` splits every overlapping pair quadratically (`105338.stl`: `6,212` superset → `1,195,307` arranged triangles → `93,632` output triangles vs Path 2b's `2,300`).
2. **Non-exact patch classification / sliver pockets:** Ray-offset sampling on floating-point arranged coordinates left `2/7` `cube` outputs (`106705.stl`, `904481.stl`) and `105338.stl` (`tet`/`ico`) `not closed`, with `7` ambiguous patches and `1/60` mem mismatch on `904481.stl`.
3. **Re-openable lead (conditional):** On non-axis-aligned tools (`tet` `3.12×`, `ico` `4.20×`) and truly curved meshes (`129918.stl` `13.1×`, `89518.stl` `6.7×`, `129892.stl` `8.9×`, `sphere300` `4.8×–10.4×`), reduced convolution is dramatically faster than Path 2b. A second spike should:
   - pre-merge coplanar faces of $G$ (reusing `PartitionCoplanarConvexPatches`) and clip/deduplicate coplanar `FG-VC` polygons before calling `ExactMeshArrangement`;
   - enable `RegionClipping` (or an exact arrangement-based winding/cell-graph classifier) plus output planar simplification;
   - only then re-test against Path 2b on the exact same 14 + 4 Thingi10K models.
4. **Weakest point of this spike:** `RegionClipping = false` was chosen solely to apply a simple reflection-based `coplanar_stack` filter; it also disabled `ExactMeshArrangement`'s linear coplanar pair optimization. Measuring with pre-merged coplanar `FG-VC` patches and `RegionClipping = true` is the natural next experiment.
