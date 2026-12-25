# Delaunay3 (comp_geom/Delaunay3.cs, 1539 lines, read completely)

Method: reading, exact hand calculation with rationals, and a python port of the constructor, `Locate`, the serial `Insert` and `IncidentCells`
(same cell order and random steps; exact predicates). No dotnet run.

## Public members checked
- [x] constructor (six cells, adjacency, unequal extents), `Box`, `FacetIndices`, `InsertResult`
- [x] `Clone` (free-id order, walk state, stamps, labels, fresh marks, no undo record)
- [x] `VertexCount`, `GetVertex`, `CellCount`, `MaxCellID`, `IsCell`, `CellStamp`, `CellVertex`, `GetCell`, `Neighbour`, `CellIndices`, `VertexIndexIn`, `FacetVertices`
- [x] `FacetTo` (O3)
- [x] `CellVolume` (S1), `Circumcenter` instance and static (S2)
- [x] `RefinementSupport` (on late, off, on again), `CellLabel`, `SetCellLabel`
- [x] `IncidentCells` (O1), `IsEdge` (S3, O1), `IsFacet` (S3)
- [x] `UndoLastInsert` (id order, outer neighbours, labels, walk state, after a failed insertion)
- [x] `Locate`, `LastWalkSteps`, `InCircumsphere`
- [x] `Insert` (hint, separation (O2), removed / added, failures)
- [x] `Validate`
- [x] internal: `WithinSeparation`, `SymbolicPerturbation`, perturbed `InCircumsphere`, `LocatePreview`, `TryPreviewRefinementInsertReadOnly`, `CommitPreviewFromCavity`,
  `PlanInsert`, `AssignInsertIds`, `ApplyInsert`, `CellSet`, `LastStarGrows` and the other counters

## Kept

### S1 `CellVolume`: the plain path anchors at the first vertex, not at the shortest edge
- Callers: `MeshAlphaWrap.Manifold` (261, 351, 446: which cell is flipped, the volume of a component); public for users.
- Input: box (-730.1, -820.3, -910.7) to (950.9, 880.7, 770.3); insert (0,0,0), (1e-6,0,0), (0,1e-6,0).
- Exact: cell (0, 8, 9, 10) has the volume 1.5178e-10. Code: -6.28e-10 (negative). Cell (4, 9, 8, 10): exact 1.2838e-10, code -4.51e-9.
- Why: for L = distance to the first vertex and s = size of the far facet, the rounding of the products is about eps (L/s)^2 of the volume.
  A move of one coordinate by 1 ulp changes the volume by about 2e-16 of it. The same cell with a near vertex first is right to 1e-16.
- Broken: line 22 "every cell has positive volume (exactly)"; lines 272-273 "Anchor at a vertex of the shortest edge ..., preventing catastrophic
  cancellation when two vertices are much closer to each other than to a": only the rescaled path does it, line 268 returns before.
- Siblings: S2; `TetMeshQuality.Volume` (mesh_ops/TetMeshQuality.cs, private, also from the first vertex; a wrong sign makes `Measure` report a flat tet).
- Test: `CellVolume_OfACellWithAFarFirstVertex_IsPositiveAndRight`

### S2 `Circumcenter`: same mistake, separate code (plain path and rescaled path)
- Callers: `MeshAlphaWrap.Setup` 190/198 (gates), `MeshTetrahedralization` 1621, 1648, 1807, 2156, `TetMeshQuality.Measure` 166.
- Input: (0,0,0), (s,0,0), (0,s,0), F = (300.1, 200.7, 1000.3), s = 1e-6.
- Exact: (s/2, s/2, (|F|^2 - s Fx - s Fy) / (2 Fz)) = (5e-7, 5e-7, 565.3007). Code with F first: (272.9, 182.5, 639.9), (363.3, 243.0, 1839.7) or
  (199.0, 133.1, -341.5), depending on the order of the others; with F last or second: right to 1e-13. 1 ulp in the input moves the centre by 1.2e-13.
- Milder sizes: s = 1e-5: off by up to 27 of 565; s = 1e-3: by 6e-3; F = (30.1, 20.7, 100.3) with s = 1e-6: by 3 of 57.
- Broken: line 306 "circumcenter of cell c (floating point)". The remark allows rounding; the value depends on the vertex order by more than its size.
  `SolidFracture.circumcentre` (437-438) says "Floating point is arbitrarily wrong for the flat tetrahedra ... or far apart" and computes it exactly there.
- Test: `Circumcenter_DoesNotDependOnTheOrderOfTheVertices`

### S3 `IsFacet` / `IsEdge` are true for repeated vertices
- Callers: `TetFeatureSurface` (its ids are distinct, so it is not hit today); public for users.
- Input: a new box triangulation with RefinementSupport: `IsFacet(0,7,7)`, `IsFacet(0,0,7)`, `IsEdge(7,7)`.
- Exact: false (all cells have positive volume, so no facet repeats a vertex). Code: true; the index found by `VertexIndexIn` is not compared.
  `facet = 6 - ia - ib - ic` then names an unrelated facet and can leave 0..3 (ia = 2, ib = ic = 3 gives -2).
- Broken: line 457 "true if (a, b, c) is a facet of the triangulation", line 446 "true if (a, b) is an edge of the triangulation".
- Low harm. Test: `IsFacetAndIsEdge_AreFalseForRepeatedVertices`

## Dropped
- `LastStarGrows` is reset in `Insert` but never counted: the growth never adds a cell in an exact Delaunay triangulation (ALPHA_WRAP_ROUNDS.md section 6), so 0 is right.
- `LastInSphereCalls` = cavity + inner boundary facets looks like an estimate: it is the exact number of tests of the search.
- Clone starts with `markValue` 0 and marks 0: the first use increments it to 1. Fine.
- `UndoLastInsert` leaves the stamps of new cells raised: documented; the ids and the walk come back (checked for ids from the free list and for new ids).
- `UndoLastInsert` false after a failed insertion or a preview commit: documented ("only directly after it").
- `CommitPreviewFromCavity` rebuilds the cavity by a search from c0: same order as `Insert`, as the growth step adds nothing.
- Preview gives `DihedralBelowAbort` where a cell outside would give `SurfaceEncroached`: the caller's second pass decides it when no point is accepted.
- Preview minimum angle is partial at an early stop: it is used as an upper bound only.
- `AssignInsertIds` can give an id freed by an earlier plan of the round to a later plan: `ApplyInsert` reads only the plan, so no conflict.
- `locate_readonly` starts at the first live cell, not at `lastCell`: the cavity as a set does not depend on it (documented).
- Perturbed test: signs of the five coefficients and the initial six cells checked against the pulling triangulation from corner 0. Right.
- `CellVolume` rescaled path: both vertex permutations are even, exponents add up. Right.
- `Circumcenter` formula and the exponents of the rescaled path. Right (apart from S2).
- `WithinSeparation` under- / overflow. Right.
- `Locate` for points on the box or on shared facets, skip of the previous cell. Right.

## OpenContract
- O1 `IncidentCells(v)` for an id that no vertex has: `vcell` grows with zeros (line 395), not -1, so after two insertions `IncidentCells(12)` gives all 18 cells and
  `IsEdge(12, 0)` is true; before the first insertion it is empty. Test `IncidentCells_OfAnUnusedVertexId_IsEmpty`.
- O2 a point at exactly `minSeparation`: lines 47 and 629 refuse only "closer than", the code (237) refuses `<=`, and docs/design/CERTIFIED_REMESHING.md:666 says "at most".
  The two documents contradict each other. Same in `PlanInsert` and the preview. Test `Insert_AtExactlyTheMinimumSeparation_IsNotTooClose`.
- O3 `FacetTo(c, -1)` gives a facet on the box, the comment (158) says "-1 if none". No test.

## Extreme numbers
- `Circumcenter` with a coordinate column of about 2^-540 gives Inf / NaN: said in the comment at lines 185-190.
