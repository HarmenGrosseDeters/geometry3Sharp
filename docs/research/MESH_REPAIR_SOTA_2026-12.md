# Mesh repair: state of the art check (2026-12)

Status line 2026-12-05: assessment and literature survey; one item built (`LiepaHoleFill`, opt-in), the rest open or
blocked as listed below. Base: master 55e76449.

## 1. Assessment of the repair classes

| Layer | Class | Against the literature |
|---|---|---|
| Exact intersection resolve | `MeshRobustRepair` (exact stage, `ExactMeshBoolean` arrangement) | At the state of the art for closed input (exact arrangement with implicit points; Guo and Fu 2024 is a faster variant of the same idea, no new capability) |
| Rounding repair | Milenkovic-Sacks style snap rounding in the robust repair | At the state of the art (Valque and Lazard SGP 2025, already in SOURCES) |
| Wrap fallback | `MeshAlphaWrap` | At the state of the art (Portaneri et al. 2022; Alpha Wrap 2.0 / 3.0 done) |
| Front stage | `MeshAutoRepair` (weld, duplicates, bowties, holes) | Classic, not state of the art: hole filling by fan + flips (`MinimalHoleFill`) or fan + remesh + smoothing (`SmoothedHoleFill`); no Liepa / Barequet-Sharir weight before this branch |
| Open input, exact path | none | Spiked and stopped (see section 3) |

`MeshRobustRepair` is not a successor of `MeshAutoRepair`: it calls it as its stage 2 (`mesh_ops/MeshRobustRepair.cs`,
the repair stage). Both stay (1.0.324 API).

Baseline from the docs (2026-10-28, not re-run, see section 4): 274 of 400 Thingi10K meshes repaired, 13 of 30 of the
large set; 173 by the repair stage alone (`benchmarks/MeshRepairBenchmark/README.md`).

## 2. Built: `LiepaHoleFill`

The O(n^3) dynamic programme of Barequet and Sharir 1995 with the dihedral-then-area weight of Liepa 2003 (section 3;
exact for planar/minimum-area loops, per-chord heuristic for 3D minimax dihedral). No new vertices; the fill is checked
exactly (O(M) scan per hole) and removed if it intersects the mesh or folds over the loop. Opt-in in `MeshAutoRepair` as
`HoleFillModes.Liepa`. Numbers: [benchmarks/HoleFillBenchmark](../../benchmarks/HoleFillBenchmark/README.md) (worst seam
dihedral 173 to 90 degrees against `MinimalHoleFill` on 35 procedural holes, 1.3 against 3.3 ms median, 2 refusals that
fall back). The default stays `Minimal` until a Thingi10K A/B.

## 3. Exact path for open inputs: already stopped, needs an owner decision

[design/INSIDE_OUTSIDE_OPEN_INPUTS.md](../design/INSIDE_OUTSIDE_OPEN_INPUTS.md): the generalized winding number labels
for open input were spiked (section 6, 2026-11-02): 3 of 111 fallbacks became exact, 62 stayed "not closed" (cracks the
labels cannot close), 32 hit the volume reference; owner: stop. The signed heat prototype (section 7, 2026-11-19) leans
no-go. Plain winding number labelling is not proposed again. A new attempt would have to close cracks, ie reconstruct
surface, not only label cells (eg Solid-Shell Labeling, Wang et al. 2025, already read in
[SOLID_SHELL_AND_TRUEFORM_READING_2026-11.md](SOLID_SHELL_AND_TRUEFORM_READING_2026-11.md)). Tier L, owner first.

## 4. Measured Thingi10K benchmarks (2026-12-05)

All runs below use the reproducible `benchmarks/MeshRepairBenchmark` dataset (`fetch_data.py --no-large`, 400 meshes)
scored with identical `MeshRepairBenchmark` exact self-intersection, certified Hausdorff, and Volume IoU metrics
(`BENCH_FIDELITY=0`, `BENCH_P=2`, 2 vCPUs).

### 4.1 Stratified 35-mesh cross-tool comparison (`strat35`)

Deterministic subset of 35 meshes (5 per each of the 6 Thingi10K defect categories + 5 clean controls, `random.seed(42)`
from `data/selection.csv`), scored by `analyze_fidelity.py` (repaired = closed, topologically clean, 0 exact
self-intersections, Hausdorff `< 1%` diag, Volume IoU `> 0.99`):

| Method | Closed | Clean | Clean + 0 SI | Repaired | HD med (rel) | IoU med | Time med / max | Notes |
|---|---|---|---|---|---|---|---|---|
| `MeshAutoRepair` (`master` 55e76449, `cleanup`) | 35/35 | 21/35 | 12/35 | **12/35** | 0.0010 | 1.0000 | 1.31 s / 5.9 s | 14 deg, 23 folds |
| `MeshAutoRepair` (PR #2184 hardened, `cleanup`) | 35/35 | 24/35 | 14/35 | **14/35** | 0.0010 | 1.0000 | 2.19 s / 11.0 s | 11 deg, 21 folds; +2 repaired, 0 regressed |
| `MeshAutoRepair` (`HoleFillModes.Liepa`, `liepafill`) | 35/35 | 21/35 | 12/35 | **12/35** | 0.0010 | 1.0000 | 1.33 s / 5.9 s | on `master` base; `131376.stl` SI 2175→1872 |
| `MeshRobustRepair` (PR #2184 base, `robust`) | 35/35 | **35/35** | **35/35** | **25/35** | 0.0011 | 1.0000 | 9.19 s / 114.4 s | 0 SI, 0 deg, 0 timeouts |
| `MeshFix` (`pymeshfix` 0.18.1, black-box) | 26/35 | 22/35 | 21/35 | **8/35** | 0.0975 | 0.9772 | 1.31 s / 95.6 s | 3 emptied, 5 timeout/crash; drops secondary shells |
| `fTetWild` (`pytetwild` 0.4.2, default `optimize=True`) | 9/35 | 9/35 | 9/35 | **6/35** | 0.0020 | 0.9981 | 45.8 s / 95.7 s | 25/35 timed out at 120 s (1 thread) |

Key takeaways:
- `MeshRobustRepair` achieves **35/35** clean intersection-free outputs and **25/35 (71.4%)** faithful repairs, well ahead
  of both black-box baselines (`MeshFix` 8/35 due to its single-component assumption dropping shells; `fTetWild` 6/35 due
  to 25/35 timeouts under default tet-quality optimization at 120 s).
- Front-stage hardening (PR #2184) increases standalone `MeshAutoRepair` faithful repairs from **12/35 to 14/35**
  (`105335.stl` and `1572508.stl` reach 0 self-intersections and 0 degenerate triangles) with zero regressions.

### 4.2 Open-mesh A/B: `Minimal` vs `Liepa` on all 60 `broken:Closed` Thingi10K meshes (`open60`)

Commands: `BENCH_FIDELITY=hd BENCH_REPAIR=cleanup|liepafill TIMEOUT=120` on all 60 `broken:Closed` meshes from
`data/selection.csv` (branch `agents/liepa-hole-fill`):

| Mode | Closed | Clean | Clean + 0 SI | Folds > 175° (meshes) | Median time | Max time |
|---|---|---|---|---|---|---|
| `Minimal` (`cleanup`) | 60/60 | 45/60 | 30/60 | 3507 (29) | 893 ms | 5,170 ms |
| `Liepa` (`liepafill`) | 60/60 | 45/60 | **31/60** | **3491 (28)** | **854 ms** | 14,966 ms |

- On `48354.stl` (583 boundary edges), `Liepa` drops exact self-intersections from **26 to 0** and folds from **4 to 0**.
- Across all 60 open meshes, `Liepa` improves folds on **4 meshes and regresses 0**; self-intersections improve on 5 and
  worsen on 4 (`131376.stl`: 2175→1872, `81214.stl`: 4020→4694).
- Max runtime increases on large-boundary meshes (`48954.stl`: 5.17 s → 14.97 s; `55928.stl`: 2.92 s → 5.43 s) due to
  O(n^3) DP on loops with 100–256 vertices. Default therefore stays `Minimal` until large-loop pruning (section 6).

## 5. Newer papers (checked 2026-12-05)

Checked by web search (titles, venues, abstracts); none read in full. Licences of code are noted where it matters.

| Paper | What | Relevance here |
|---|---|---|
| Guo, Fu, *Exact and Efficient Intersection Resolution for Mesh Arrangements*, ACM TOG 43(6), SIGGRAPH Asia 2024 | Faster exact arrangement | Speed only; our exact stage has the capability. Candidate if the exact resolve becomes a hotspot |
| Jang et al., *Instant Self-Intersection Repair for 3D Meshes*, SIGGRAPH 2025 | Fast local self-intersection removal by moving vertices | Possible front-stage step before the exact resolve; code licence unknown, paper only |
| Hwang, Sung, *Occupancy-Based Dual Contouring*, SIGGRAPH Asia 2024 | Dual contouring from occupancy without gradients | Candidate for the solidify grid; code is CC BY-NC-SA, paper only |
| Lin et al., *WNNC*, ACM TOG 2024 | Global normal orientation by winding number consistency | Orientation of soups; related to the Z2 study (2026-11-25) |
| Zheng, Gao et al., *Visual-Preserving Mesh Repair*, IEEE TVCG 30(9), 2024 | Repair that keeps the visible surface | Comparison point for the fidelity metric |
| Wen et al., *Feature-Preserving Mesh Repair via Restricted Power Diagram*, 2025 | Remeshing repair with features | Alternative to the wrap fallback for feature meshes |
| Chen et al., *Robust Low-Poly Meshing*, ACM TOG 2023 | Low-poly wrap-like output | Not our contract (fidelity first) |
| Heiss-Synak, Etemadi et al., ISTA 2024 | Filling holes of non-manifold, self-intersecting meshes | Hole filling where `MeshBoundaryLoops` fails; worth reading if such inputs show up in the A/B |
| *Fast, Accurate, and Robust 3D Generalized Winding Numbers*, arXiv 2605.01536, 2026; Spainhour, Weiss 2026 | Faster / more accurate GWN | Speed of the inside tests; does not change the open-input finding of section 3 |
| Feng, Gillespie, Crane, *Winding Numbers on Discrete Surfaces*, SIGGRAPH 2023 | Winding numbers of curves on surfaces | Not about open solids in 3D; not applicable to section 3 |

No deterministic hole filling method clearly better than Liepa plus fairing was found; the learned methods need
training data and are out of scope.

## 6. Follow-ups

1. **Large-loop pruning & fairing for `LiepaHoleFill`:** prune candidate triangles for large loops (n > 100) via 3D
   Delaunay (`Delaunay3`, Zou, Ju & Carr SGP 2013) to eliminate the O(n^3) tail seen on `48954.stl`, and add optional
   isotropic remeshing (`RegionRemesher`) + C^1 biharmonic cotangent fairing (`SparseCholesky` / `BiharmonicMeshDeformer`).
2. **Front-stage hardening:** implemented in PR #2184 (deterministic distance+dihedral `MergeCoincidentEdges`, erosion
   rollback, flip-guarded collapses, removal of swallowed catches and dead `remove_duplicate_faces`).
3. **Volumetric & orientation improvements:** occupancy-based dual contouring for the solidify grid; WNNC-style global
   orientation.
