# Reader Graph2d

Read completely: comp_geom/GraphSplitter2d.cs (262), comp_geom/GraphCells2d.cs (166), approximation/GaussPointsFit3.cs (126); also DGraph.cs, DGraph2.cs,
SymmetricEigenSolver.cs, IntrLine2Segment2.cs, ContBox3.cs, Classify of IntrLine2Line2, the used parts of Polygon2d / GeneralPolygon2d / Segment2d /
Line2d / Box3d. No guide or design note names the classes beyond UPSTREAM_CHANGES and ROBUSTNESS_SWEEP.
"python" = the C# arithmetic redone in python doubles; nothing was run in dotnet.

## Public members
- [x] GraphSplitter2d.Graph, ctor, InsertedEdgesID, InsertLine(line, id): S1, S2
- [x] OnVertexTol: default, 1e-12: ok; 0 and 1e-16: S2
- [x] RelativeOnVertexTol: ok (tolerance, floor, degenerate rule, crossing formula agree with the XML doc)
- [x] InsideTestF: ok (edges are split, the segment is left out, as documented)
- [x] GraphCells2d.Graph, ctor, FindCells, CellLoops (gaps in ids, isolated vertices, second call): ok; slow, see Remarks
- [x] CellsToPolygons (filter): ok
- [x] ContainedCells: O1; small cells at 1e7: ok
- [x] GaussPointsFit3 both ctors, Box, ResultValid: ok

## Kept
### S1 A line that crosses the graph once splits nothing
- Method: GraphSplitter2d.InsertLine. No caller in the library (public API only).
- Cause: SplitEdge is called only inside the loop over pairs of successive hits (lines 206-254), so a crossing is split only as an end of a pair.
- Input: path (0,-1),(0,3),(5,3), line through (-2,0) along x. Hits: one, N-1 = 0 pairs.
- Expected: 4 vertices, 3 edges, a vertex at (0,0). Code: 3 vertices, 2 edges, unchanged.
- Inconsistent: with a second crossing anywhere on the line the same edge is split.
- Promise: GraphSplitter2d.cs:61 "split all graph edges that intersect line, and insert segments connecting these points".
- Second symptom, same cause: two edges crossed at exactly the same line_t (line 209 `continue`). X of (-1,-1)-(1,1) and (-1,1)-(1,-1), line y=0:
  t is 0 for both, neither is split. No own test. A fix for N == 1 alone leaves it.
- Test: InsertLine_SingleCrossing_SplitsTheEdge

### S2 With OnVertexTol = 0 InsertLine throws when a vertex lies on the line up to rounding
- Method: GraphSplitter2d.InsertLine, default path (RelativeOnVertexTol off). No caller in the library.
- Cause: line 188 passes IntervalThreshold = double.Epsilon, which in C# is 4.9e-324, not a rounding unit. `Extent + 4.9e-324 == Extent`, so it selects the
  tolerant route but enlarges nothing.
- Input: triangle (5.1,3.6),(3.2,0.9),(1,4), line through (1.9,0.4) along (-1,-1)/sqrt2, OnVertexTol 0. WhichSide determinants: +4.4e-16, -0.57, +3.18.
  Edge 0-1: |s1| - Extent = 8.9e-16 > 0, Find() is false.
- Expected: one chord from (5.1,3.6) to (3.2-2.2*8/53, 0.9+3.1*8/53). Code: Exception "signs are different but ray did not it?".
- How often: python, random one-decimal input with one edge end on the line up to rounding: about 20 % of the edges whose ends get different signs
  (11224 of 55441; at offset 1e6 15083 of 70844; also with OnVertexTol 1e-16). 0 misses with 1e-12, with the default, and with the default at 1e7.
- Promise: GraphSplitter2d.cs:186-187 "a vertex within rounding of the line must not make Find() miss; an IntervalThreshold above 0 selects it".
- Limit: needs a non-default OnVertexTol. RelativeOnVertexTol = true does not use this route.
- Test: InsertLine_ZeroTolerance_VertexWithinRoundingOfTheLine_DoesNotThrow

## Dropped
- S3 On-line edge plus its third hit (fall-through at line 169) gives duplicate edges: no, FindEdge and the vi == vj test catch it.
- S4 Second SplitEdge on a stale edge id: no, each crossed edge has one hit and the id stays with one half.
- S5 InsideTestF false still splits the edges: as documented (only the segment is tested).
- S6 Edges crossing the inside of an on-line edge give overlapping edges: documented limit (lines 152-156).
- S7 Coincident edges of two separate polygons: the chord may join the vertex of the other polygon, by edge id. Overlapping input, nothing promised.
- S8 Relative tolerance formula against its XML doc: agrees.
- S9 insert_edges_id = -1 cannot be asked for: documented default.
- S10 SortedVtxEdges at angle 0 / 2 pi: Atan2Positive is consistent, no wrong order.
- S11 ContainedCells loses small cells at large coordinates: python, 40,000 random triangles per case, sizes 1e-3 to 1 at 5e5 to 1e7: none lost.
- S12 Orientation test at large coordinates: SignedArea is taken relative to the first vertex.
- S13 FindCells on graphs with id gaps or isolated vertices: ok.
- S14 Eigenvectors of rank 1 / rank 2 covariance: python port, 60,000 point sets (1 to 6 points, scales 1e-6 to 1e7): all converge, residual <= 3e-15 relative.
- S15 Left-handed axes after the sort: line 119 corrects it.
- S16 Empty points or weight sum 0: NaN matrix never converges, ResultValid stays false.
- S17 ContOrientedBox3 uses eigenvalues as half sizes: no, Box3d.Contain recomputes the extents.

## OpenContract
- O1 ContainedCells returns the unbounded outer cell when the container is larger than the graph (unit square in a 3 x 4 rectangle: 2 polygons, not 1).
  GraphCells2d.cs:16 calls that cell "infinitely large", line 134 promises cells "inside" the container; line 135 describes the one-point test.
  The existing GraphCells2dContainedCellsTests pins the present answer ("2 inner CW cells + 1 outer CCW cell").
  Test: ContainedCells_LargerContainer_DoesNotReturnTheUnboundedCell.
- O2 InsertLine with a direction that is not unit length throws the misleading "ray did not it?" on the default path, but works with
  RelativeOnVertexTol = true. Nothing says that the direction must be unit length.
- O3 GaussPointsFit3 with fewer weights than points: the result of MoveNext is ignored, no error.

## Extreme numbers
- An edge within 1e-8 rad of the line whose ends are more than 1.2e-7 off on both sides (longer than about 24 units) counts as parallel (DotThreshold 1e-8):
  InsertLine throws on the default path.

## Remarks (no wrong result)
- GraphCells2d.FindCells is quadratic: `remaining.First()` (line 60) walks over all removed entries of the HashSet for every cell. By count, not measured:
  about 2 n^4 entry visits for an n x n grid, 2e10 for 100,000 cells.
