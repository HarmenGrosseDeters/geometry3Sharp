# Suspicions (written while reading)

## S1 WindingContouring.cs:1796 FillSmallHolesChecked never counts a pair of two changed triangles
Comment: "a pair of two changed triangles is counted once"; code: `if (tb == ta || changed.Contains(tb)) return;` - the pair (ta, tb) of two
triangles in `changed` is skipped from both sides, so it is counted 0 times. The sibling count_intersections_involving (1664, 1687) has
`tb < ta && subsetSet.Contains(tb)`.
Simplest input: two holes whose fills cross each other. Expected: the pairs of fill triangles that cross are counted.
Callers: FinishHoles <- finish() (Solidify Adaptive, Boolean), MeshWindingNumberSolidify.compute_grid. Severity: SelfIntersectionFree true for a contour that intersects.

## S2 WindingContouring.cs:834 HiddenSamples holds the middle of the grid edge, not the gap centre
Doc (55): "(gap center, width)"; MeshWindingNumberBoolean.cs:122 "some hidden gaps / walls of the final result (center, width)". Code: key 0.5 * (he.A + he.B).
hidden_layer (1463) computes the real centre m of the gap but keeps only the width. Input: union of the boxes x in [0, 1] and [1.03, 2], cell 0.1, no refinement.
Gap centre x = 1.015 (hand). Grid nodes at -0.21371 + 0.1 k: the edge 0.98629 .. 1.08629 spans the gap, its middle is 1.03629, inside box B. Severity: small (diagnostics).

## Second check by hand (all suspicions)
S1 holds: traced with two inputs (Tests.cs), input geometry checked with check.py: 10 crossing pairs, 2 of them fill against fill (code: 8); and 4 crossing pairs, all fill against fill (code: 0, verdict "free").
S2 holds as a trace; whether the documented "center" is a promise or loose wording is open.

## Dropped
- 1300 ancestor_key: level << 60 has 4 bits, levels 16+ of a deep octree collide with levels 0+. The colliding chains are the same cells one by one, so the set stays closed upwards: only extra cells are visited, none lost.
- 1793 AxisAlignedBox3d.Intersects is strict (touching boxes do not intersect): the tree pads its boxes (box_eps), contacts are found.
- 1488 the point on both planes: n0.x = h0 and n1.x = h1 check out.
- 1113 grow round above MaxLocalFraction: documented (KeepLocalAfterGrow).
- 1102 no smaller step is tried when need levels exceed MaxSupportedDepth: only at depth 18 to 20, missed gaps stay reported.
- 1379 / 1498 FindNearestTriangle takes a distance, not its square: right.
- 667 a grown block with a cell no test saw: checked for equal node signs, right.
- MeshWindingNumberSolidify inner copy: every option is forwarded and every output copied back.
- 653 / 640 clusters taken in by dead blocks: a grown block replaces them whole, right.
