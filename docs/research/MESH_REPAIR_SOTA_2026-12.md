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

## 4. Blocked here

- Fresh Thingi10K baseline (`benchmarks/MeshRepairBenchmark`, `fetch_data.py`): huggingface.co does not resolve in the
  agent VM. Needs the host allowed, or a runner job on the owner's machine.
- Black-box comparison with MeshFix and fTetWild (`pymeshfix`, `pytetwild`): pypi.org does not resolve. MeshFix is GPL
  and parts of TetWild are GPL: black-box only, as with CGAL, no code read.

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

## 6. Follow-ups (not started)

1. Thingi10K A/B of `HoleFillModes.Minimal` against `Liepa` (needs section 4 unblocked).
2. Liepa's refinement and fairing (Crane et al. 2013 fairing is already cited).
3. Remove the dead `remove_duplicate_faces` in `MeshAutoRepair` (never called).
4. Occupancy-based dual contouring for the solidify grid; WNNC-style global orientation.
