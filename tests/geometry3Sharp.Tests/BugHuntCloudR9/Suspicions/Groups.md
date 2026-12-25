# Groups: FaceGroupOptimizer.cs (294 lines), MeshDecomposition.cs (268 lines)

No library file calls either class; users and tests only.

## Public members (all ticked)
FaceGroupOptimizer: ctor, `Mesh`, `GetEnumeratorF` (sub-region), `BackgroundGroupID` (0, -1), `DontClipEnclosedFins`, `NoEarGroupSwaps`,
`ClipFins` (loners on / off), `FillEars` (tiny holes on / off), `LocalOptimize`, `DilateAllGroups` (0, 1, n rings), `ContractAllGroups` (both modes, n rings).
MeshDecomposition: ctor, `MaxComponentSize` (3, 4, 5, 62000), `TrackVertexMapping`, `Manager`, `BuildLinear` (gaps in ids, second call),
`Component.id / triangles / tri_count / source_vertices`, `IMeshComponentManager.AddComponent / ClearAllComponents`.

## All suspicions
1. KEPT `BuildLinear`: the flush test `subvcount > MaxComponentSize-2` lets a component reach MaxComponentSize+1 vertices.
2. KEPT `FillEars`: the branch for two boundary edges can never run.
3. KEPT `FillEars`: -1 means both "no neighbour" and group -1.
4. KEPT as OpenContract `ContractAllGroups`: the count includes triangles that already are background.
5. OpenContract: `BuildLinear` never calls `ClearAllComponents`.
6. OpenContract: fins and loners at the mesh boundary are not clipped.
7. OpenContract: `FillEars` changes groups while it iterates, so the result depends on the triangle order.
8. Dropped: `LocalOptimize` clip / fill cycle. A fill lowers the number of edges between different groups; a clip lowers the number of non-background triangles, and a clip that raises the edge count (enclosed fin with neighbours 1,2,2) is followed by a fill that lowers it below the start.
9. Dropped: `bClip & nbr_bg == 0` precedence. `==` binds tighter than `&`, so it reads as meant.
10. Dropped: `DilateAllGroups` crosses group borders. Only background triangles are changed.
11. Dropped: `BuildLinear` misses entries when clearing `mapToCur`. The range covers the smallest and largest id used.
12. Dropped: id gaps. `tri_order` holds valid triangles only; arrays are sized by MaxVertexID / MaxTriangleID.
13. Dropped: `mapTo` / `mapToMulti` list. The links are right, and no public member returns them.
14. Dropped: order of equal centroids in `Array.Sort`. Any order is a valid decomposition.
15. Dropped: mesh without triangle groups. Every group reads -1, nothing is changed, counts are 0.

## Kept
### 1. A component gets one vertex too many: IndexOutOfRangeException
- Method: `MeshDecomposition.BuildLinear`. Callers in the library: none.
- Input: triangle soup (no shared vertices) of 20,667 triangles, default `MaxComponentSize` 62000. Smallest: 2 separate triangles, `MaxComponentSize = 5`.
- Expected: all triangles delivered, at most `MaxComponentSize` vertices per component (2 components are enough).
- Code: after 20,666 triangles `subvcount` = 61,998, which is not > 61,998, so no flush. The next triangle gives 62,001 vertices;
  `subv[subvi]` (line 189, length 62,000) is written at index 62,000 and throws. Soup fails when `MaxComponentSize % 3 == 2`;
  a mesh with shared vertices fails when it meets exactly MaxComponentSize-2 and then a triangle with 3 new vertices.
- Promise: MeshDecomposition.cs:88 "also need to make sure we don't get too many verts"; :79-82 names triangle soup as a case to handle.
- Siblings: none in these files. Test: `MeshDecomposition_TriangleSoup_StaysWithinTheVertexLimit`

### 2. An ear with two boundary edges is not filled
- Method: `FaceGroupOptimizer.FillEars` (and `LocalOptimize`). Callers in the library: none.
- Input: strip of 4 triangles, groups 0 1 1 1.
- Expected: triangle 0 becomes group 1, returns 1. Code: stays 0, returns 0.
- Cause: `find_max_nbr` (line 210) sets `max_idx` only if two neighbours have the same group, so it returns -1 for a single neighbour
  and `bdry_e == 2 && nbr_same == 1` (line 238) is never true.
- Promise: FaceGroupOptimizer.cs:239 "2 boundary edges, swap to only group nbr".
- Siblings: none. Test: `FillEars_TwoBoundaryEdges_SwapsToTheOnlyNeighbourGroup`

### 3. BackgroundGroupID = -1: ears and tiny holes are not swapped to the background
- Method: `FaceGroupOptimizer.FillEars` (and `LocalOptimize`). Callers in the library: none.
- Input: triangle in group 1 with neighbours -1, -1, 1; `BackgroundGroupID = -1`.
- Expected: it becomes -1, returns 1 (the same mesh with background 0 gives that swap). Code: stays 1, returns 0.
- Cause: line 206 stores -1 for "no neighbour", line 210 skips groups equal to -1, and line 70 accepts only `swap_to_g >= 0`
  (this also blocks swaps to any other negative group).
- Promise: FaceGroupOptimizer.cs:22 "this is "no-group" background ID" (settable; `AppendTriangle` gives -1 by default, DMesh3.cs:1218);
  :30 "an 'ear' is a tri w/ 2 same-group nbrs, that is either in a different group, or in the background".
- Siblings: none; `ClipFins`, `DilateAllGroups` and `ContractAllGroups` test the neighbour id, not the group. Test: `FillEars_BackgroundIdMinusOne_SwapsAnEarToTheBackground`

## OpenContract
- `ContractAllGroups` return value: groups 0 0 1 1, one ring, `bBackgroundOnly` true: returns 3, but only 1 triangle changes. `DilateAllGroups` counts changes only.
  The early exit ("do not have to do further rings in this case", line 183) is also not reached while background triangles touch each other. The return value is not documented. Test: `ContractAllGroups_CountsOnlyChangedTriangles`
- `BuildLinear` never calls `Manager.ClearAllComponents()`: a second call adds all components again, with ids from 1. Existing tests clear by hand. No test.
- `ClipFins`: a fin or loner with a mesh boundary edge (1 same + 1 different, or 0 same + 2 different) is not clipped; "fin" and "loner" are not defined there. No test.
- `FillEars` works in place, so the result depends on the triangle order (line 71 asks this itself). No test.

## Extreme numbers
- `MaxComponentSize = int.MaxValue` ("no limit") allocates two arrays of that length, whatever the mesh size: OutOfMemoryException.
- NaN vertices: the centroid comparison in the sort is not consistent.
