# LoftB: ContourLoftStackRun.cs (through ContourLoftStack)

Read completely: ContourLoftStackRun.cs (1118, end to start), ContourLoftStack.cs (156), ContourLoft.cs (777), CONTOUR_LOFT.md section 10, the guide
section, the existing stack tests in the copy (not run). Callers in the library: none (public entry; demos, OpenScadComparison, tutorial 6, docs example).

## Public members
- [x] Cost, NormalizeForCost, MaxCells: forwarded; [x] CustomCost, IsAdmissible: see O2, O3
- [x] CheckSelfIntersections (both CapEnds values), [x] CapEnds, [x] CapMesher (heights, map, orientation, holes)
- [x] BranchFraction: K1
- [x] LoweredSaddle, SaddleMesher (height formula, midpoint splits 1/2/3, orientation branch/merge/hole, re-run statuses)
- [x] Compute: argument checks, reuse (no state on the instance), input not changed, clockwise / turned / shifted input, empty slices, one slice
- [x] Result: Status, Reason, Mesh (input vertices first, input order), Groups (Slab, Kind, Lower, Upper; order)

## Kept
### K1 BranchFraction is measured from the UPPER slice
- Prepare, line 588: `hs = h[s+1] + f * (h[s] - h[s+1])`, ie f = 0 is the upper slice.
- Promise: ContourLoftStack.cs:112 "Position of the intermediate plane ... between its slices, in (0, 1)"; :92 "at BranchFraction of the slab"; design 10.4
  (line 261) "Intermediate plane at fraction t = BranchFraction between the slices. Lower half-slab: ... upper half-slab"; the measured crotch heights of 10.11 also count from below.
  ContourLoftStackTests.BranchFraction_MovesTheIntermediatePlane (line 197) asserts z = 0.25 for f = 0.25 in a slab 0..1: it must be red on this code too.
- Input: bar at z = 10, two discs that stick out at z = 11, f = 0.25. Expected z = 10.25, code 11 - 0.25 = 10.75. Invisible at the default 0.5.
- Siblings: none. Test: BranchFraction_IsMeasuredFromTheLowerSlice.

### K2 a contained hole of a cut branch does not pass the intermediate plane
- Prepare / GeneralGroups / Assemble: a 1:1 hole group whose parent group uses the plane gets its own Plan, but when one hole contains the other, SameLoop makes that Plan
  BottomOnly / TopOnly, UsesInter is false and Assemble lofts the direct band (lines 584-586, 606-621). The same for a hole group that branches by itself.
- Promise: line 524 "a hole group whose parent group has an intermediate plane passes it too (its wall must not run through the pieces)"; design 10.10 "is not
  lofted by a direct band any more: its pieces ... are placed in the same plane and tiled in two half-slabs like any group".
- Input: Rect(-3..3, -1.2..1.2) with an elliptic hole (centre -1, 1.2 x 0.6) to discs r 1.5 at x = -3, 3, the left with a hole r 0.2 at x = -1.75 (inside the ellipse).
- Expected Success, closed, Euler 0. Code: SelfIntersecting (status only; no wrong mesh). At mid height the direct hole's right end is (0.2 - 1.55) / 2 = -0.675, the leg piece ends at x = -1.5.
- Checked with an independent python model (sim.py: area-minimal bands, bridge, exact strict piercing): direct band 43 crossing triangle pairs, through the plane 0; the merge the same (43 / 0).
- Test: AContainedHoleOfACutBranch_PassesTheIntermediatePlane (branch and merge).

### K3 a hole with an island that ends under a continuing contour: two caps in one plane
- Caps (1013) and AddCap (1026): the hole's cap is the annulus around the island, and the island gets its own cap. Each island edge then has wall + annulus + island cap = 3
  triangles, AppendTriangle returns NonManifoldID: BandFailed, for every such input. Above the hole's end is solid material, so the island is joined to it and needs no cap.
- Promise: ContourLoftStack.cs:83 "a contour without a counterpart ends in a planar cap"; the limits (:97) name only islands in branching / merging groups and children that continue
  (neither holds here); design 10.9 "an island (even depth) in an ending hole is a solid of its own and gets its own cap" holds only when the outer contour ends too.
- Input: squares [0,10], [2,8], [4,6] at z = 0 and 1; rectangle [0.2,1.8] x [1,9] at z = 2 (overlaps the ring only). Expected Success, Euler 2. Code: BandFailed (reported, no wrong mesh).
- Sibling: the mirror (a hole with an island that starts). Test: AHoleWithAnIsland_ThatEndsUnderAContinuingContour_IsBuilt.

## Dropped
1. fv = fn x fu left-handed: no, fu x fv = fn. 2. Hole caps face the wrong way: up/odd faces down, correct. 3. Roof orientation of merges and holes: correct.
4. Roof height reversed: h -> lower height at d_lower = 0, correct. 5. Split of a triangle with two split edges: r is chosen so that edge r + 2 is whole, correct.
6. Flat roof triangle over two different inner contours missed: side is 2 for all inner ones, found. 7. Composite order at a bridge: a, bridge, whole loop, back: correct.
8. SegmentClear with a shared end: all four cases right. 9. Inside winding with a point on a vertex height: half-open rule, right. 10. Hull edge owned by both slices: both labels set.
11. Coincident edges of both slices: Markers toggles both. 12. BottomOnly with one lower contour in two uppers: impossible (piece = whole contour). 13. Empty slice has height 0: never read.
14. CapEnds = false leaves a contour that vanishes after slice 0 as a flat sheet: follows from "always capped", open end documented. 15. Hole without thickness: documented Unsupported.
16. LoweredSaddle turns NoAdmissibleBand etc. into a new failure: roofs only remove bands. 17. Obstacles of a merge in the wrong slice: BottomOnly uses slice s, TopOnly s + 1, right.
18. Bridge through a notch of the container: documented (exact check). 19. Clockwise input permutes the vertex ids: Ids is reversed together with P3.

## OpenContract
- O1 one bridge per vertex (line 892; design 10.9 "one bridge per vertex"): a triangle with four neighbours that see only it gives BridgeNotFound, documented as "No vertex pair ... sees each
  other" (ContourLoftStack.cs:20), although 10 to 15 pairs per disc are visible. Test ATriangleWithFourNeighbours_IsNotABridgeThatIsNotVisible.
- O2 I, J of CustomCost / IsAdmissible for a clockwise contour index the internal reversed copy; ContourLoft.cs:45 says "the contours as given", ContourLoftStack.cs:103 "the band's own contours".
  Test CustomCost_IndicesReferToTheContoursAsGiven.
- O3 LoweredSaddle: roof triangles are not tested with IsAdmissible (nor MaxCells / Cost); a loft that rejects every triangle succeeds. Test LoweredSaddle_RespectsIsAdmissible.

## Extreme numbers
- None beyond the documented 1e70 / 1e5 cap limits.
