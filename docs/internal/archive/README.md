# Historical Documentation Archive

> **Historical Record:** Documents in `docs/internal/archive/` capture point-in-time audits, inventories, handovers, and completed plans. They are preserved for traceability and are no longer maintained as live specifications. For current documentation, start at [docs/OPERATIONS.md](../../OPERATIONS.md) or [docs/internal/design/README.md](../design/README.md).

## Audits & Inventories (`audits/`)

| Document | Date | Original source | Current successor |
|---|---|---|---|
| [UPSTREAM_AUDIT_2026_10.md](audits/UPSTREAM_AUDIT_2026_10.md) | 2026-10 | English translation of `docs/internal/Analyse-2026-10.md` (upstream `ece3364` bug audit & fix rounds 1–15) | [docs/UPSTREAM_CHANGES.md](../../UPSTREAM_CHANGES.md), [docs/ROBUSTNESS_SWEEP.md](../../ROBUSTNESS_SWEEP.md) |
| [EXACT_PREDICATES_INVENTORY_2026_10.md](audits/EXACT_PREDICATES_INVENTORY_2026_10.md) | 2026-10 | English translation of `docs/PREDICATES.md` (exact predicate comparison across g3, Triangle.NET fork, Old-Custom) | [docs/internal/design/EXACT_FALLBACK_MONOMIALS.md](../design/EXACT_FALLBACK_MONOMIALS.md), [docs/internal/design/INDIRECT_PREDICATES.md](../design/INDIRECT_PREDICATES.md) |

## Removed documents

Completed plans, superseded week plans and finished study notes are not kept in the tree; git history has them.
The state before the removal of 2026-12-24 is [`docs/` at `0771d22c`](https://github.com/HarmenGrosseDeters/geometry3Sharp/tree/0771d22c91c80a82c1bb369d8b9a28dbaf85cfb5/docs).

Removed documents that nothing else links:

| Document | Topic |
|---|---|
| [BOOLEAN_UNTOUCHED_PASS_THROUGH.md](https://github.com/HarmenGrosseDeters/geometry3Sharp/blob/f30fc4b172493fbbe0a9ee4e6cbbd556a96aa0eb/docs/internal/design/BOOLEAN_UNTOUCHED_PASS_THROUGH.md) | Pass-through of untouched triangles in the exact boolean: design note |
| [GRADE_LIMITED_GEODESICS.md](https://github.com/HarmenGrosseDeters/geometry3Sharp/blob/f30fc4b172493fbbe0a9ee4e6cbbd556a96aa0eb/docs/internal/design/GRADE_LIMITED_GEODESICS.md) | Grade-Limited Geodesics on Terrain Meshes (Design Study, #2971) (issue #2971, open) |
| [LIGNITE_EGO_AND_MODELS_NOTES.md](https://github.com/HarmenGrosseDeters/geometry3Sharp/blob/f30fc4b172493fbbe0a9ee4e6cbbd556a96aa0eb/docs/internal/design/LIGNITE_EGO_AND_MODELS_NOTES.md) | LigniteDesktop — Ego Mode, GLB Machine Loader, and Procedural Spreader |
| [MESH_OFFSET_ACUTE_EDGES.md](https://github.com/HarmenGrosseDeters/geometry3Sharp/blob/f30fc4b172493fbbe0a9ee4e6cbbd556a96aa0eb/docs/internal/design/MESH_OFFSET_ACUTE_EDGES.md) | MeshOffset at acute convex edges: design note (2026-12-12) |
| [MESH_OFFSET_SERIAL_STAGES.md](https://github.com/HarmenGrosseDeters/geometry3Sharp/blob/f30fc4b172493fbbe0a9ee4e6cbbd556a96aa0eb/docs/internal/design/MESH_OFFSET_SERIAL_STAGES.md) | MeshOffset: serial stages of the contour phase (#2724 option B, #2623) |
| [BOOLEAN_COPLANAR_PREDECISION.md](https://github.com/HarmenGrosseDeters/geometry3Sharp/blob/f30fc4b172493fbbe0a9ee4e6cbbd556a96aa0eb/docs/internal/perf/BOOLEAN_COPLANAR_PREDECISION.md) | Coplanar pair pre-decision (`ExactMeshArrangement.intersect_coplanar`, 2026-11-19) |
| [EXACT_BOOLEAN_NEXT_PHASE_2026-11.md](https://github.com/HarmenGrosseDeters/geometry3Sharp/blob/f30fc4b172493fbbe0a9ee4e6cbbd556a96aa0eb/docs/internal/research/EXACT_BOOLEAN_NEXT_PHASE_2026-11.md) | Exact 3D Boolean Next-Phase Strategy & Conceptual Reality Check (2026-11-28) |
| [EXACT_TET_QUALITY_2026-12.md](https://github.com/HarmenGrosseDeters/geometry3Sharp/blob/f30fc4b172493fbbe0a9ee4e6cbbd556a96aa0eb/docs/internal/research/EXACT_TET_QUALITY_2026-12.md) | Exact tet meshing with quality guarantees: a quality pass that leaves the surface exact (literature study, 2026-12-12) |
| [INTERSECTION_FREE_DEFORMATION_2026-12.md](https://github.com/HarmenGrosseDeters/geometry3Sharp/blob/f30fc4b172493fbbe0a9ee4e6cbbd556a96aa0eb/docs/internal/research/INTERSECTION_FREE_DEFORMATION_2026-12.md) | Fast intersection-free deformation and remeshing: literature and cross-discipline ideas (research track 4, 2026-12-13) |
| [MESH_TO_CAD_2026-12.md](https://github.com/HarmenGrosseDeters/geometry3Sharp/blob/f30fc4b172493fbbe0a9ee4e6cbbd556a96aa0eb/docs/internal/research/MESH_TO_CAD_2026-12.md) | Mesh to CAD (B-rep) reconstruction: design note |
| [QUAD_CONE_RELAXATION_SOURCES_2026-12.md](https://github.com/HarmenGrosseDeters/geometry3Sharp/blob/f30fc4b172493fbbe0a9ee4e6cbbd556a96aa0eb/docs/internal/research/QUAD_CONE_RELAXATION_SOURCES_2026-12.md) | Cone relaxation: the sources, read (2026-12-15) |
| [REMESH_RIM_SELF_INTERSECTIONS.md](https://github.com/HarmenGrosseDeters/geometry3Sharp/blob/f30fc4b172493fbbe0a9ee4e6cbbd556a96aa0eb/docs/internal/research/REMESH_RIM_SELF_INTERSECTIONS.md) | Literature: no new self-intersections at the rim of cones and tapers (issue #621) |
| [ROBUST_MEDIAL_AXIS_PRUNING_2026-12.md](https://github.com/HarmenGrosseDeters/geometry3Sharp/blob/f30fc4b172493fbbe0a9ee4e6cbbd556a96aa0eb/docs/internal/research/ROBUST_MEDIAL_AXIS_PRUNING_2026-12.md) | Robust medial axis pruning on noisy meshes (literature study) |
| [SIBLING_BUG_SEARCH_2026-11.md](https://github.com/HarmenGrosseDeters/geometry3Sharp/blob/f30fc4b172493fbbe0a9ee4e6cbbd556a96aa0eb/docs/internal/research/SIBLING_BUG_SEARCH_2026-11.md) | Sibling bug search S1 (2026-11-25) |
| [SIBLING_BUG_SEARCH_2026-11_ROUND2.md](https://github.com/HarmenGrosseDeters/geometry3Sharp/blob/f30fc4b172493fbbe0a9ee4e6cbbd556a96aa0eb/docs/internal/research/SIBLING_BUG_SEARCH_2026-11_ROUND2.md) | Sibling bug search S1, round 2 (2026-11-25) |
| [SMALL_BUILDING_BLOCKS_AUDIT_2026-12.md](https://github.com/HarmenGrosseDeters/geometry3Sharp/blob/f30fc4b172493fbbe0a9ee4e6cbbd556a96aa0eb/docs/internal/research/SMALL_BUILDING_BLOCKS_AUDIT_2026-12.md) | Small speed-up building blocks: audit of 2026-12-10 |
| [UNTAPPED_SCIENCE_GEOMETRY_2026-11.md](https://github.com/HarmenGrosseDeters/geometry3Sharp/blob/f30fc4b172493fbbe0a9ee4e6cbbd556a96aa0eb/docs/internal/research/UNTAPPED_SCIENCE_GEOMETRY_2026-11.md) | Untapped Research Across Mathematics, Physics, Biology, and Chemistry for Computational Geometry |
| [WILLMORE_FLOW_STUDY.md](https://github.com/HarmenGrosseDeters/geometry3Sharp/blob/f30fc4b172493fbbe0a9ee4e6cbbd556a96aa0eb/docs/internal/research/WILLMORE_FLOW_STUDY.md) | Willmore energy and remeshing a moving ring torus |
