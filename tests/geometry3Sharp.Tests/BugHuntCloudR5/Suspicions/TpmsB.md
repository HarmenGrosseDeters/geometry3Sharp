# TpmsB: TpmsLattice.cs (647 lines) + TpmsLatticeField.cs (556 lines), read completely

Also read: TPMS_LATTICE.md, TPMS_GRADED_CELL.md, guide contouring-and-offsets.md 203-216, TwoLevelMarchingTetrahedra.cs 1-300, the relevant parts of
MarchingCubes.cs and MeshRobustRepair.cs, tools/g3cli/TpmsCommand.cs. Nothing was built or run; numbers are from calc1-3.py.
Path short form: TL = mesh_generators/TpmsLattice.cs, TF = mesh_generators/TpmsLatticeField.cs.

## Public members, checked
- [x] Status: every Fail and the Ok at the end -> S1, S2, S4, S5
- [x] Message: S1, S4, S5 (false reasons)
- [x] Mesh: null unless Ok; the certificate runs after ToWorld, nothing changes the mesh later
- [x] Level, SecondLevel -> S3; reset on a second call
- [x] RealizedVolumeFraction -> S6; measured before ToWorld on purpose
- [x] MeanWallThickness 2V/A, a report
- [x] SelfIntersectionsFound: the string matches "self-intersections"
- [x] CellsEvaluated -> O1
- [x] GridShiftsUsed, IsoValueUsed (also contains 2 Snap; TL 132 does not name it), NotCleanReason
- [x] MinLocalCellSize -> S7; LipschitzBoundUsed -> O2
- [x] Type, Style: six formulas against the literature forms, gradient bounds and term sums by hand; quantile tables against 6e6 random points
- [x] CellSize, Divisions, Box (unequal, off grid), Origin, Rotation, VolumeFraction, WallThickness, VolumeFractionAt, PhaseMap, Grade
- [x] SecondType, Blend, SigmoidBlend, TpmsBlendWeight; DomainMesh; Enclosure; TwoLevelSheet; VerifySelfIntersections
- [x] ParallelCompute, MaxCells, CancelF; second Compute() (all public outputs are reset)
- [x] EnclosureFractionEstimate, MinDivisionsForEnclosure, the three constants; LinearGrade, TpmsPhaseGrade; Evaluate

## Kept, clear promise

### S1 A sheet that loses ALL of its wall is ContouringFailed "the lattice is empty in this domain", not NotResolved
- Compute, TL 477 (TriangleCount == 0) returns before the wall check of TL 519. Caller: g3cli tpms (passes the false message on).
- Input: SchwarzP Sheet 0.3, CellSize 1, Divisions 4, Box [0,2]^3. Nodes at phases 45 + 90 i degrees: |f| is 0.707 or 2.12, the level is 0.522, no node inside.
- Expected NotResolved (realized 0 < 0.5 * 0.3). Got ContouringFailed; the domain is 30 % wall.
- Broken: TL 93 "realizes less than this part of the requested volume fraction lost its wall: Status NotResolved"; TL 14; guide line 210.
- Sibling: a hybrid sheet or a skeletal solid gives the same false message (no NotResolved promise there).
- Test: SheetThatLostAllOfItsWall_IsNotResolved_NotAnEmptyDomain

### S2 TwoLevelSheet: NaN from VolumeFractionAt is taken for a bad grid and retried
- SheetHalfWidth (TF 404) does not set LevelNaN as Raw does (TF 438). TwoLevelMarchingTetrahedra throws InvalidOperationException; TL 469 catches it and shifts the grid.
- Input: Gyroid, 8 divisions, box [0,1]^3, fraction 0/0 at the point (0.5625, 0.5625, 0.5625), a node of the first grid only.
- Expected ContouringFailed. Got: the second grid misses the point, so no NaN is seen; Ok with GridShiftsUsed = 1 (or NotClean, not run).
- Broken: TL 55 "a NaN gives ContouringFailed". Marching cubes was fixed for exactly this (TF 350).
- Sibling: PhaseMap NaN at one node, and an InvalidOperationException of any user delegate, are retried the same way.
- Test: TwoLevelSheet_VolumeFractionNaNAtANode_IsContouringFailed

### S3 WallThickness below 0.001 / A periods is silently thickened
- LevelForFraction clamps the fraction to 0.001 (TF 322). WallThickness above the range is refused (TL 287), below it nothing is said.
- Input: SchwarzP, CellSize 1, WallThickness 1e-4, TwoLevelSheet. Fraction asked 2.35e-4; level 0.001468, share within it 8.5e-4: 3.6 times. All thinner walls get the same level.
- Broken: TL 51 "a wall of this thickness"; guide 210 "walls down to a small fraction of a cube". Against it: TL 52 "Approximate; MeanWallThickness reports the result", and TL 48 documents the clamp, but for VolumeFraction.
- Test: ThinWallThickness_IsNotSilentlyThickened (checks Level, so the sliver guard plays no part)

## Kept as OpenContract, with a test

### S4 A fully resolved sheet in a box smaller than a period is refused as "lost its wall"
- TL 519 compares the realized fraction of the box with the fraction of the INFINITE lattice.
- Input: SchwarzP Sheet 0.3, Divisions 96, Box +-0.31. Exact fraction in the box 0.116, on the grid 0.115 (nothing lost, wall 12 cubes), limit 0.15. Got NotResolved at every Divisions.
- Open because TL 93 states the rule literally. Its reason (TL 14 "the grid is too coarse") and the advice "raise Divisions" are false here.
- Test: ResolvedSheetInASmallBox_IsNotRefusedAsLost

### S5 Enclosure of a box without voids is refused as unresolved
- TL 512. Input: SchwarzP SkeletalLow 0.5, Divisions 64, Box [0.375,0.625]^3: f <= -2.12 everywhere, the exact lattice is the whole box. Filled about 0.997 by hand (only rounded box edges missing). Got NotResolved.
- Open because TL 91 states the rule literally. The message blames the margin and asks for more Divisions.
- Test: EnclosureOfABoxWithoutVoids_IsNotRefusedAsUnresolved

### S6 DomainMesh with overlapping parts: the overlap counts twice in the domain volume
- TL 269-271 uses the signed mesh volume, the field uses winding number > 0.5 (the union). The input check does not look for overlaps.
- Input: boxes [0,2]^3 and [0.5,2.5]x[0.1,1.9]^2 in one mesh, SkeletalLow 0.5. Expected 0.511 (union 9.62), got about 0.34 (14.48). For a sheet this can also trigger NotResolved.
- Open: TL 122 "domain volume (box volume or domain mesh volume)" can be read both ways. MeshOffset refuses such input, MeshMiteredOffset resolves it (guide 101, 142).
- Test: DomainOfTwoOverlappingParts_CountsTheirOverlapOnce

### S7 LinearGrade with a ramp shorter than the sample distance: smallest period missed, coarse grid accepted
- SamplePhase, TL 604: 9 points per axis. Input: period 1 to 2 between z = 0.3 and 0.45, Box +-1 x +-1 x [0,2], Divisions 16. True smallest period 0.106 (a cube of 1/16 is too large), reported 1, no refusal.
- Open: TL 141 says "seen on the sample points", but TPMS_GRADED_CELL.md section 2 says "for a `Grade` the extremes sit at the sampled box corners", which is false for a ramp inside the box.
- Test: GradeWithAShortRamp_SeesItsSmallestLocalPeriod

## OpenContract, no test
- O1 CellsEvaluated is 0 when the result is empty or every attempt throws. TL 128 says "successful (or last) attempt"; guide line 212 documents 0, with the wrong reason that no cube was evaluated.
- O2 LipschitzBoundUsed with a PhaseMap is 1.5 times the largest column norm, but the operator norm can be sqrt(3) times it. Phase (s,s,s), s = x+y+z, SchwarzP: true gradient 32.6, reported 28.3.
- O3 WallThickness together with VolumeFractionAt: WallThickness is ignored without a word (but still refused if too large). Both are documented as replacing VolumeFraction.
- O4 PhaseMap NaN between the samples: ContouringFailed or unseen; TPMS_GRADED_CELL.md section 2 says InvalidOptions.

## Dropped
- Quantile table at fractions up to about 0.01: off by up to a factor 2 (Gyroid sheet 0.001: 1.9; Schwarz D sheet 0.01: 1.27). TPMS_LATTICE.md section 3 documents an absolute tolerance far above this.
- LinearGrade Jacobian bound: the Frobenius norm is right. Phase integral continuous at z0 and z1.
- Grade extent check uses a pad of 3.5 cubes although the grid can reach about 4.8: only nodes far outside the box, no effect on the solid.
- Quarter-period check at Divisions 4 can flip by rounding: rounding only.
- AreaRatio, first-order wall map: A w / L is right. Sigmoid zone 2 ln 9 / 4 = 1.0986 widths: right.
- Grid count against MarchingCubes and TwoLevel: both get exactly cells cubes. MaxCells compares the same number as CellsEvaluated.
- `reason` left from an earlier attempt: result == null is checked first.
- NonManifoldTriangles of the helper is ignored: such a mesh is open and the certificate refuses it.
- LevelNaN / WeightNaN lost on a marching cubes retry: the field object is shared by the attempts, the flags stay.
- TwoLevelSheet, hybrid, graded and skeletal results that lose material are Ok: documented.
- Thin box or domain between grid planes is ContouringFailed without trying the other shifts: documented for DomainMesh (guide 212).
- Degenerate-triangle limit (1e-12 diagonal^2) against the sliver guard on very long lattices: could not be shown by hand.

## Extreme numbers
- MaxCells above 2^31 with TwoLevelSheet and a grid that large: ArgumentException of the helper, so ContouringFailed instead of TooLarge.
- VolumeFraction above 0.999 with Enclosure: the level is clamped down, so the solid is built for 0.999.
