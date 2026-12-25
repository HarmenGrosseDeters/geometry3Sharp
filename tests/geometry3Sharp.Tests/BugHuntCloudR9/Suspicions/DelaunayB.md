# DelaunayB: comp_geom/Delaunay3.cs (1539 lines, read completely)

Also read: TetMeshQuality.cs, ExactBisectorSoS.cs, the Refiner of MeshTetrahedralization.cs, TetFeatureSurface.cs, the round loop of
MeshAlphaWrap.Carving.cs, Delaunay3RefinementSupportTests.cs, ALPHA_WRAP_ROUNDS.md section 4, the parts of CERTIFIED_REMESHING.md on Insert.
The code values below were computed with a python copy of the formulas and of the insertion (exact predicates), not by running the library.

## Members checked
- [x] constructor, Box, FacetIndices, InsertResult, Clone, VertexCount, GetVertex, CellCount, MaxCellID, IsCell, CellStamp
- [x] CellVertex, GetCell, Neighbour, FacetTo, VertexIndexIn, FacetVertices, CellIndices, LastWalkSteps
- [x] CellVolume (2), Circumcenter (2), WithinSeparation: S1, S2
- [x] RefinementSupport, CellLabel, SetCellLabel, UndoLastInsert
- [x] IncidentCells, IsEdge, IsFacet: S3, S4
- [x] Locate, InCircumsphere (2), SymbolicPerturbation, Insert (removed / added, hint, minSeparation)
- [x] TryPreviewRefinementInsertReadOnly, LocatePreview, CommitPreviewFromCavity
- [x] PlanInsert, AssignInsertIds, ApplyInsert, InsertPlan, CellSet
- [x] Validate

## Kept

### S1 Circumcenter loses everything if the first vertex is far from the other three
- Method: Circumcenter(a, b, c, d), fast path (Delaunay3.cs:312-324); Circumcenter(c) with it.
- Callers: MeshAlphaWrap.Setup (dual edges, ball radii), MeshTetrahedralization.Refiner (split point, size and shape tests), TetMeshQuality.Measure (radius-edge).
- Cause: all edges are taken from `a`. If b, c, d are close together and a is far, the cross products of the long edges cancel.
- Input: a = (1e4, 7e3, 9e3), b = 0, c = s(1,2,1), d = s(-1,1,2), s = 2^-19 (1.9e-6), call (a, c, b, d).
- Expected: (9583.333, -9583.333, 9583.333) (hand: |a|^2/2 = 1.15e8 divided by a.(1,-1,1) = 1.2e4). Got: (19166.66, -19166.66, 19166.66).
- The other vertex orders (1,2,0,3), (2,0,1,3), (3,0,2,1) of the same four points give the right centre to 1e-11.
- Not rounding of the input: 1 ulp of any coordinate moves the centre by at most 4e-12 (computed exactly); the error is 16599.
- In the S2 triangulation Circumcenter(c) gives NaN for two cells and is off by more than the radius for two others. Milder: far point at 1e3, triangle of 1e-3: 0.03 off.
- Promise: :306 "circumcenter of cell c (floating point)", so the point at equal distance from the four vertices. The limits at :184-190 name only underflow / overflow.
- Sibling: the rescaled path of the same function has no anchor choice either.
- Test: Circumcenter_FarVertexFirst_IsTheCircumcenter

### S2 CellVolume: same input class, wrong and negative volumes
- Method: CellVolume(a, b, d, e), fast path (:256-269); CellVolume(c) with it. Same kind of mistake as S1, in another function with its own fix.
- Callers: MeshAlphaWrap.Manifold (volume of components, of a candidate cell).
- Input: box (-1e4,-7e3,-9e3)..(8e3,1e4,6e3), points 0, s(1,2,1), s(-1,1,2), s(2,-1,1), s = 2^-19.
- Expected for the cell (5,10,9,11): 3.577e-8. Got: -2.43e-9. With a box of about 1e7: -3906 instead of 3.58e-5.
- Promise: :16 "Cells are positively oriented"; the comment :272-273 in the rescaled path: "Anchor at a vertex of the shortest edge ...,
  preventing catastrophic cancellation when two vertices are much closer to each other than to a". The fast path, which all ordinary
  sizes take, does not do it.
- Sibling: TetMeshQuality.Volume (and so Measure, TotalVolume).
- Test: CellVolume_FarVertexFirst_IsTheVolume

### S3 IncidentCells / IsEdge / IsFacet for an id that is not a vertex: all cells, true
- Cause: set_vcells grows vcell by doubling (:395) and the new slots are 0, not -1, so they name cell 0. UndoLastInsert sets -1 (:515).
- Callers: Refiner.try_peel, ExactRestrictedVoronoi, TetFeatureSurface; none passes such an id today.
- Input: unit box, RefinementSupport, insert (0.3,0.4,0.5) and (0.6,0.35,0.55): VertexCount 10. IncidentCells(10), IsEdge(10, 0).
- Expected: no cells, false. Got: all 18 cells, true. (After the first insertion only, cell 0 is dead and the answer is right.)
- Promise: :424 "the cells incident to vertex v"; :446 "true if (a, b) is an edge of the triangulation". The guard at :428 shows that an unknown id is meant to give nothing.
- Test: IncidentCellsAndIsEdge_OfAnIdThatIsNoVertex_AreEmpty

### S4 IsEdge(a, a) and IsFacet(a, a, b) are true
- Cause: no check that the vertices differ. IsFacet then gives facet = 6 - 2 i_a - i_b, which need not be the facet, or even in 0..3.
- Callers: TetFeatureSurface (its ids are distinct, so it is not reached there).
- Input: the initial box, RefinementSupport: IsEdge(0, 0), IsFacet(0, 0, 7). Expected false, false. Got true, true.
- Promise: :446 and :457-458 "true if (a, b, c) is a facet of the triangulation ...; cell and facet then name it in one of its two cells".
- Test: IsEdgeAndIsFacet_WithARepeatedVertex_AreFalse

## Dropped
- D1 Undo pops the free list in the wrong order: refuted, new ids are popped before the cavity is pushed; pushing back in reverse restores the stack.
- D2 Undo leaves outer neighbours that border several cavity cells wrong: refuted, the slot is found by the vertex not on the facet.
- D3 Undo leaves vcell at dead cells: refuted, every vertex of a new cell except the new one is on a cavity cell.
- D4 Insert: FacetTo(n, c) finds a reused id: refuted, the cavity is freed after all new cells are made; ApplyInsert uses the stored facet index.
- D5 AssignInsertIds hands a leftover cavity id to a later plan of the round: harmless, the first plan never reads or writes it.
- D6 "The nearest vertex is on the conflict region": true, the ball with diameter (p, nearest) is empty, so they share an edge.
- D7 Star growth makes the order of CommitPreviewFromCavity differ from Insert: growth never happens (a point in a facet's plane is inside both spheres or neither).
- D8 Pruned previews lose "surface encroached" in the Refiner: without an accepted candidate nothing is pruned, so the counts agree.
- D9 Preview state after an abort is reused: refuted, both mark counters only grow.
- D10 PlanInsert walks from another start than Insert: the cavity as a set does not depend on it.
- D11 Clone reverses the free ids: refuted, ToArray is top first, Reverse pushes bottom first.
- D12 CellVolume's anchor change flips the sign: refuted, both changes are even permutations.
- D13 CellSet.grow loses entries: refuted, the items are read before the table is replaced.
- D14 Stamps of fresh ids after an undo stay raised (the comment names only ids from the free list): stamps only mark staleness, no wrong result.
- D15 "ids can be in both" lists of Insert: never happens with Insert; harmless.
- D16 F = 2T + 2 - 2E in ALPHA_WRAP_ROUNDS.md 4.3: correct by the Euler formula.

## OpenContract
- Insert: a point at exactly minSeparation from a vertex is TooClose. :47 and :629 say "closer than"; CERTIFIED_REMESHING.md 14.5 says "at most h_min^2". One text is imprecise. No test.
- IncidentCells / IsEdge / IsFacet without RefinementSupport answer "no cells" / false without an error; only "(RefinementSupport)" in the comment. No test.
- FacetTo(c, -1) gives the box facet, though "-1 if none"; Validate and the callers do not use it. No test.

## Extreme numbers
- edge link `(nc << 2) | j` and `4 * c` overflow above 2^29 cells.
- Circumcenter of coplanar points gives Inf / NaN (not documented).
