# Suspicions, written while reading mesh_ops/WindingContouring.cs (nothing built or run; all values are hand traces)

## A. FillSmallHolesChecked never counts a pair of two fill triangles - WindingContouring.cs, FillSmallHolesChecked, the line `if (tb == ta || changed.Contains(tb)) return;`
- The comment says "a pair of two changed triangles is counted once", the summary "the number of intersecting pairs that involve one of them (0: the fill added none)".
  The code skips the pair from both sides, so it is counted never. The sibling count_intersections_involving has the right form: `tb < ta && subsetSet.Contains(tb)`.
- Simplest input: two disjoint open tetrahedra, one dipping into the hole of the other. The two fills and two old faces give 3 pairs; the code returns 2.
- Harmful input: two open bodies whose saddle-shaped holes face each other, the two fills cross in a closed curve inside both: 4 pairs, all fill x fill; the code returns 0 and FinishHoles returns true ("free").
- Called by: FinishHoles <- finish() (SelfIntersectionFree, HoleFillIntersections) <- Solidify / Boolean / MeshRobustRepair; and Solidify's grid path.
- Severity: a certificate that says yes. Solidify with CleanupResult = false then skips its own check (knownFree).

## B. Non-manifold round given up: the outputs claim a refinement that did not happen - contour_local, `if (!KeepLocalAboveMaxFraction && !keptAfterGrow && inRegion > MaxLocalFraction * ...) break;`
- log2F = 1, used++ and the grown region are set before the break, SetRefinement is never called. After the loop RefineFactor = 1 << log2F = 2, cellSize = coarse / 2, RefinedCells = region.Count.
- Expected: factor 1, cellSize as given, 0 cells ("finest cell size used (CellSize unless refined)").
- Called by: Solidify.UsedCellSize / RefineFactor / RefinedCells, the same of the boolean; PostProcess gets the halved cell, so the reduction tolerance is halved too.

## C. A correct closed solid is turned inside out by an open part - OrientedCopy / InsideOutAsAWhole
- Closed unit cube (outward) beside an inside-out nearly closed 3-box: capped volume 1 - 27 < 0, so everything is reversed, the cube too. Its winding number is then -1, Solidify returns true without the cube.
- Close to the known item (1), and the reversal of the whole is documented; the promise "so that the winding number is +1 inside" is not kept for the cube.

## D. CertificateStatus / UncertifiedCells keep the verdict of an earlier contour - finish(), `if (ComputeTopologyCertificate)`
- Switch the option off and contour again on the same instance: the status stays that of the earlier contour, documented as "of the last contour".

## E. ancestor_key: level << 60 wraps for level >= 16 (depth above 16 with refinement)
## F. add_to_region: the 4 cells around an edge, the 2 cells at a face diagonal
## G. PostProcess: contourFree when the cleanup changed triangles that are gone afterwards
## H. HermiteLazy: two surfaces at one place on the edge (touching inputs of a boolean)
## I. surfaces_meet: formula of the line of the two planes
## J. FillSmallHolesChecked uses the open box test AxisAlignedBox3d.Intersects: coplanar fills with flat boxes
## K. certify runs before the hole fill
## L. certify_blocks: a grown block over an older certified block
## M. InsideOutAsAWhole: two loops through one shared vertex are walked as one chain
(E to M were checked and dropped, see report.md.)
