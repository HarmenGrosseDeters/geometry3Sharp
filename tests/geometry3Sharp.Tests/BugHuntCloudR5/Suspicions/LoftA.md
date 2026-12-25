# LoftA: ContourLoftStack / ContourLoftStackRun

Files: R = mesh_generators/ContourLoftStackRun.cs, S = mesh_generators/ContourLoftStack.cs, D = docs/design/CONTOUR_LOFT.md. Nothing was built or run; all values are by hand.

## Public members (ticked = checked)

- [x] Compute (null, too few / empty slices, clockwise input, stacks running down, second call, cancellation: OperationCanceledException passes through)
- [x] Cost, CustomCost, IsAdmissible, NormalizeForCost, MaxCells (forwarded to every band; see K4 for the roof, O1, O2)
- [x] CheckSelfIntersections, CapEnds
- [x] BranchFraction -> K1
- [x] LoweredSaddle -> K4, O1; SaddleMesher -> K3 (same cause)
- [x] CapMesher -> K3
- [x] Result.Status, Reason, Mesh (vertex order), Groups (Slab, Kind, Lower, Upper; Kind Band -> K4)
- [x] Status values: BandFailed -> K2; the others match their text

## Kept

### K1 BranchFraction is measured from the upper slice
- Method: Prepare, R:588, `sliceHeight[s + 1] + BranchFraction * (sliceHeight[s] - sliceHeight[s + 1])`. Called by GeneralGroups <- Slab <- Compute.
- Input: bar [-3,3]x[-1,1] at z = 0, discs r = 1.5 at x = -3, 3 at z = 1, BranchFraction = 0.25.
- Expected: intermediate vertices at z = 0 + 0.25 * 1 = 0.25. Code: 1 + 0.25 * (0 - 1) = 0.75. The default 0.5 hides it.
- Promise: S:112 "Position of the intermediate plane of a branching or merging group between its slices, in (0, 1)"; S:92 "at BranchFraction of the slab"; D:261-262 "Intermediate plane at fraction t = BranchFraction ... Lower half-slab". The direction is fixed by the existing test ContourLoftStackTests.BranchFraction_MovesTheIntermediatePlane (z = 0.25 for 0.25), which must also fail on this copy.
- Siblings: none (the roof height in TryRoof runs from the lower slice, correct).
- Test: IntermediatePlane_LiesAtBranchFractionFromTheLowerSlice

### K2 An island in a hole that ends under a continuing contour gets a second cap
- Method: Caps (R, "a hole that ends is part of its parent's cap (an island ... is a solid of its own)") with AddCap. When the hole's parent continues, the hole gets a cap of its own with the island as a hole of that cap, and the island gets a cap too. Each island edge then has three triangles: wall, hole cap, island cap. AppendTriangle refuses the third. The solid is filled on both sides of the island at that plane, so there should be no island cap.
- Input: slices 0 and 1 {[0,20]x[0,10], hole [2,8]^2, island [4,6]^2}, slice 2 {[11,19]x[1,9]}, CapEnds. The upper contour overlaps neither hole nor island, so the outer pair is a Band and hole and island are Vanishing.
- Expected: Success, Euler characteristic 2, volume (200 - 36 + 4) + (200 + 4*126 + 64)/6 = 168 + 128 = 296 (the minimum-area band was enumerated over all bands: volume 128). Code: BandFailed "the pieces do not form a manifold".
- Promise: S:97-98 lists the unsupported cases (island in a hole of a *branching or merging* solid group; a contour that ends with a child that continues); this input is neither, and those would be Unsupported, not BandFailed. S:47 "it ends in a cap".
- Also downwards (hole and island appear above a smaller contour), and with CapEnds = false. No wrong mesh is returned: a valid input is refused.
- Siblings: none.
- Test: HoleWithIsland_ThatEndsUnderAContinuingContour_IsAClosedSolid

### K3 CapMesher and SaddleMesher options with a length or area are applied in the internal frame
- Method: AddCap (R:1051) and TryRoof (R:749) hand P2 to the user's mesher. P2 is the input times 2^-e (e from the largest coordinate), rotated and centred. MaxArea is off by 4^e; SnapTolerance, WedgeTolerance, OutputDecimalPlaces and the SizeFunction value by 2^e; SizeFunction's x, y are positions in the internal frame.
- Input: squares of side 100 at z = 0 and 50, CapMesher { MinAngle = 0, MaxArea = 100 }.
- Expected: no cap triangle above 100, so at least 100 per cap. Code: e = 6, the working cap has the area (100/64)^2 = 2.44 < 100, so two triangles of 5000. The size of the error depends on the distance from the origin. With coordinates below 1 the error goes the other way (far too many triangles).
- Promise: S:125 "Options of the cap meshes"; QualityMesh2.MaxArea "Maximum triangle area", SnapTolerance "in coordinate units"; D 10.4 "exactly as today (so a stack of single contours equals chained stage 1 calls)".
- Siblings: ContourLoft.AddCap passes input coordinates and is correct.
- Test: CapMesher_MaxArea_IsInInputUnits

### K4 LoweredSaddle turns a 1:1 hole of a cut group into a roof
- Method: GeneralGroups puts a deferred 1:1 hole group through Prepare / Assemble; Assemble calls TryRoof without asking whether the group branches or merges. If one hole contour contains the other, the band is replaced by a roof.
- Input: bar and two discs as in K1, hole [-2.8,-2]x[-0.4,0.4] below, hole [-2.6,-2.2]x[-0.2,0.2] above, LoweredSaddle, SaddleMesher { MinAngle = 0, MaxArea = 0.001 }.
- Expected: the same vertex and triangle counts as without the option (hole wall: 8 triangles, no own vertices). Code: the annulus (0.48, in the internal frame 0.03) is meshed with at least 30 triangles and mesher vertices, while Groups still says Band.
- Promise: S:39 Band: "One contour below, one above: a stage 1 band"; S:117 LoweredSaddle: "a branching or merging group whose contours are contained in one contour of the other slice (no intermediate plane)"; D 10.11 "Cut groups ... keep".
- Consequence: Cost, CustomCost and IsAdmissible are not used for that wall. The mesh itself is closed and clean.
- Siblings: none.
- Test: LoweredSaddle_LeavesAOneToOneHoleOfACutGroupABand

## Dropped

- Bridge that crosses a notch of the container although its midpoint is inside: documented (D 10.9, left to the exact check).
- Roof run falls back only on four statuses: the other statuses (NoAdmissibleBand, TooLarge, InvalidCost, InvalidInput, Unsupported) cannot be caused by a roof.
- Triangle split in TryRoof (one, two, three midpoints): orientation and shared diagonals checked, correct.
- Roof height t = d_lower / (d_lower + d_upper) for branch and merge, faceUp for odd depth: correct.
- Cap orientation for holes and islands, up and down: correct.
- fu x fv = fn (right-handed), counter-clockwise reorder also reverses the ids: correct.
- Stack given from top to bottom: the normal is flipped by the mean heights; correct.
- Emit / Compose with several bridges: each bridge end is visited twice, order correct.
- SegmentClear with a shared end point: the four cases checked, correct.
- SameLoop with vertices of other contours on its edges: correct within the overlay's tolerance.
- Two pieces of one pair that touch in one point give SelfIntersecting, not Unsupported: pinned by an existing test.
- A hole only in the first slice of a capped stack is Unsupported: pinned by an existing test (zero thickness).
- Tilted stack far from the origin, walls exactly above each other: the projections differ by rounding and give slivers; same size as 1 ulp of the input, so rounding.
- Hole in an island (depth 3) whose island passes the intermediate plane keeps a direct band: at worst SelfIntersecting, no hand-checked input.

## OpenContract

- O1: LoweredSaddle ignores IsAdmissible (and Cost): with IsAdmissible = false for all, 1 to 2 gives NoAdmissibleBand without and Success with the option. S:103 says "Forwarded to every band"; a roof is not called a band. Test LoweredSaddle_DoesNotBypassIsAdmissible.
- O2: for a contour that runs clockwise about the stacking direction, I and J of the cost delegates index the reversed copy, not the contour as given (ContourLoft.cs, ContourLoftTriangle: "Indices refer to the contours as given"; S:103: "index the band's own contours"). Test CostDelegate_IndicesOfAClockwiseContour_ReferToTheGivenContour.
- O3: {disc}, {} with CapEnds = false gives Success with one flat disc, while the same disc between two empty slices is Unsupported (zero thickness). No test.

## Extreme numbers

- Vertices closer than 2^-41 of the slice's extent (1e-6 details in a slice of 1e7) are reported as CrossingContours or InvalidInput.
- Coordinates near the double limits: not checked beyond the 2^-e scaling.
