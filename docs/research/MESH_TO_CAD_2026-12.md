# Mesh to CAD (B-rep) reconstruction: design note

Literature-only note (research track 2 of the open-work plan 2026-12-12). No library code, no runs. Papers only; no GPL source (CGAL shape detection) was read. Sources were taken from titles, abstracts and the papers' known method sections; only Point2CAD and ComplexGen were re-opened for this note, so every claim about the others is a lead to verify before a spike.

## 1. Goal and kill rule

Input: a closed triangle mesh of a CAD-like part (tessellation of a B-rep, possibly noisy or remeshed). Output: a B-rep (faces on planes, cylinders, spheres, cones, later tori; edges as exact surface-surface intersection curves; vertices as triple intersections) that is closed and manifold, within a stated tolerance of the mesh.

Kill rule for a later spike: fewer than 80 % of ABC parts give a closed, valid B-rep within tolerance, then stop. Ground truth is the ABC STEP files (runners only, licence note in `docs/qa/fuzzing-and-corpora.md`).

## 2. Prior art

| Work | Idea | Use for us |
|---|---|---|
| Schnabel, Wahl, Klein 2007, "Efficient RANSAC for point-cloud shape detection" | Local-sample RANSAC for plane, sphere, cylinder, cone, torus; octree sampling; score by inliers with normal agreement | Candidate generator. `PrimitiveFit3` already fits one primitive by RANSAC; the multi-primitive loop with removal is missing |
| Cohen-Steiner, Alliez, Desbrun 2004, "Variational shape approximation" | Lloyd-style clustering of triangles into regions with proxies (planes, later other proxies), L2,1 metric | Region growing and refinement on the mesh itself; gives connected regions, which RANSAC on points does not |
| Nan and Wonka 2017 PolyFit; Bauchet and Lafarge 2020 KSR | Plane candidates, arrangement of planes, binary labelling of cells (MIP / graph cut) | Closest to our strength: an exact plane arrangement. Planar parts only, but exact and watertight by construction |
| Sharma et al. 2020 ParSeNet | Learned segmentation into primitives and spline patches (ABC based) | Baseline numbers on ABC; not a dependency |
| Guo et al. 2022 ComplexGen | Generates the B-rep chain complex (corners, curves, patches and their incidence) with a transformer, then a geometric optimisation fixes validity | Defines the target data structure (chain complex with incidences). Their weak point is the validity of the result, the part our exact predicates address |
| Liu et al. 2024 Point2CAD (CVPR) | Segments (ParSeNet-like), fits surfaces incl. freeform patches, then computes intersection curves and corners to get a B-rep topology; reports that intersections of surface inliers are the weak step | Confirms the pipeline shape and that the edge/corner step decides validity |
| Point2Cyl (Uy 2022), DeepCAD / Fusion 360 gallery sequences | Recover sketch plus extrude programs | Different target (editable history). Park |
| Koch et al. 2019 ABC | 1M CAD models with STEP, surfaces typed per face | Ground truth for face type, count and adjacency |

The common finding: segmentation is the solved-enough part, closed and valid topology is the weak part. Learned methods produce faces that do not close; none of the papers certifies the intersection step.

## 3. Pipeline

1. Preprocess: feature edges by dihedral angle and normal jump; optional remesh-free (the library must not move vertices before fitting).
2. Segment: seed regions with `MeshChartSegmentation` or a VSA loop on triangle normals; per region fit a primitive with `PrimitiveFit3` (plane, sphere, cylinder, cone); choose the type by the lowest model that meets the residual bound (planes first). Merge neighbouring regions with the same fitted surface (same plane, same cylinder axis and radius within tolerance).
3. Snap: planes to rational coefficients, cylinder axes to the nearest plane normals if within tolerance (parallel and perpendicular snapping, as in GlobFit-style regularisation).
4. Edges and corners: for each pair of adjacent regions compute the intersection curve; for each vertex the triple intersection. Plane-plane gives a rational line, so edges and corners of planar parts are exact. Plane-cylinder and plane-sphere give a conic or circle (exact as a pair of surfaces, not as double coordinates).
5. Faces: trim each fitted surface by its boundary loops; check that each edge is used by exactly two face loops with opposite orientation (the chain complex closes), Euler characteristic equals the mesh's.
6. Validate: closed, manifold, Hausdorff to the input below tolerance, volume close to the input volume.

## 4. What the library reuses

- `PrimitiveFit3` (RANSAC fit of plane, sphere, cylinder, cone, with RMS and max error); `MeshChartSegmentation` (charts); `MeshCurvature`.
- Exact predicates (`math/Exact*`, `AdaptivePredicates`) for the combinatorics: orientation of corner points against planes, order of corners along an edge, point-in-region tests. Since planes are rational, `ExactPoint3` represents plane-plane-plane corners exactly.
- `ExactMeshArrangement` and `ExactMeshArrangementRegions` for the planar part: cut the bounding body by all snapped planes (or intersect half-spaces) and classify cells against the input winding number, as in PolyFit but with exact cells; `PolyhedralCutCellMesher` already builds cut cells for axis planes. `ExactPlanarSimplify` merges coplanar triangles to faces.
- `Plane3`, `MeshHausdorffDistance`, winding number queries for validation; the tolerance harness of repair fidelity (volume and Hausdorff) can be reused.

## 5. Gaps

1. No multi-primitive loop (detect, remove inliers, repeat) and no region growing driven by a fit. `PrimitiveFit3` is a single-primitive fit.
2. No torus and no freeform (NURBS) fit. ABC has a share of these faces (fillets, blends); the share is the first number to measure.
3. Exact arithmetic for curved edges. The exact kernel has rational points and planes only. A cylinder or sphere intersection is algebraic of degree 2 to 4; double coordinates would break the exactness argument. Options: keep conics symbolic (surface pair plus two bounding corners) and certify with interval arithmetic; or approximate curved faces by an exact polyhedral envelope with a stated Hausdorff bound (fits the existing `PolyhedralEnvelope` direction). The second keeps everything exact and is the cheap first step.
4. Regularisation (parallel, perpendicular, equal radius, concentric). Without it nearby planes do not meet in clean corners; with a tolerance too large the wrong corners merge.
5. Trimming and loops in the face parameter space, and a B-rep data structure with an export (STEP is out of scope; an in-memory chain complex plus OBJ per face is enough for the spike).
6. Small features below noise (tiny fillets, chamfers): decide whether they become faces or are absorbed; measure by ABC face count mismatch.

## 6. First cheap measurement (no new library code)

On ABC (runners): per part, tessellate nothing new; use the supplied meshes. For each part run `MeshChartSegmentation` plus `PrimitiveFit3` per chart with a fixed tolerance (1e-3 of the bounding box diagonal) and report: share of area explained by plane, cylinder, sphere, cone, other; and the ground-truth face type histogram from the STEP files. Decision: if planes plus the four quadrics explain at least 90 % of area on at least 80 % of parts, the 80 % kill rule is reachable and the plane-only exact arrangement spike (gap 3, option 2) goes first. If not, stop at the segmentation result and report which surface types are missing (likely torus and freeform).

Second measurement, planes only: for the planar parts (all ground-truth faces planar), snap, build the exact plane arrangement, label cells by winding number, and check closed manifold output equal to the input within tolerance. This tests the exact-topology claim on the easiest class and gives the baseline for the kill rule.

## 7. Risks

- ABC meshes are not guaranteed to be tessellations of exact B-reps without defects; part of the failures will be input defects. Report the denominator after repair.
- Tolerance choice dominates results; report a curve (success versus tolerance), not one point.
- Licence: ABC models belong to their creators (see corpora doc); runners only, no meshes in the repository.
- Quadric exactness may turn out unnecessary if the envelope route (gap 3) meets the tolerance; do not build algebraic exact arithmetic before the measurement says it is needed.
