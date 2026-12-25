# TpmsA: TpmsLattice.cs, TpmsLatticeField.cs (1,203 lines, read completely)

Also read: TwoLevelMarchingTetrahedra.cs, MarchingCubes.cs (up to find_iso), MeshMeasurements.VolumeArea, both design notes, the TPMS section of
contouring-and-offsets.md, TpmsCommand.cs (in part), the neighbouring tests (in part). Numbers below come from a Python copy of the field, the level tables, the guard and
the marching cubes tables (volumes of the real triangles). The C# code was not run.

## Ticked public members

| Member | Checked | Result |
|---|---|---|
| Evaluate, 6 types | formulas against the note, period, symmetry; Lidinoid f < 0 in 38.4 % (doc 38.4 %), 50 % at constant 0.0058 (doc 0.006) | ok |
| Type x Style | fraction 0.3 at 12 / 16 / 32 / 64 divisions, boxes of 1 and 2 periods: converges to 0.293..0.300 in all 18 pairs | ok |
| VolumeFraction, Level | true fraction of the level for 0.001..0.9 on a 217^3 grid: within 0.0045 absolute (doc 0.007) | ok |
| WallThickness, MeanWallThickness | area ratios 3.09, 2.35, 3.85, 3.53, 3.56, 6.26 at 48 cubes, 0.3 % off at 96; wall 0.1: 0.094..0.110, Lidinoid 0.142 (fraction 0.62, the walls merge; documented as first order) | ok |
| VolumeFractionAt | world position, clamp, NaN, with TwoLevelSheet | ok, 2 open contracts |
| PhaseMap, MinLocalCellSize | sampling, column norm, refusal at a quarter | ok, 1 open contract |
| Grade, LinearGrade, TpmsPhaseGrade | phase integral, period outside z0..z1, Jacobian bound by hand, extent check | bound right; the guard that uses it is S1 |
| SecondType, Blend, SecondLevel, SigmoidBlend, TpmsBlendWeight | sign, slope 1 / width, 10-90 % zone 1.099 width, bound, guard scale for steep widths | ok |
| Origin, Rotation, Box, DomainMesh | order of the transforms, far boxes (volume is taken from edge vectors), clip | ok |
| TwoLevelSheet | both levels, guard independent of Lw, node count, cancel | ok |
| Enclosure, IsoValueUsed | level sqrt(3) h / 2 against 6000 random 1-Lipschitz fields: the point was always inside; pad, dyadic shifts, grid reach | ok |
| EnclosureFractionEstimate, MinDivisionsForEnclosure | gyroid 1.00 / 0.695 / 0.491 (doc 1.00 / 0.70 / 0.49); contoured part at the suggested divisions at most 0.94 for the pairs up to 64 divisions | ok |
| EnclosureRefusalFraction, SheetRefusalRatio, NotResolved | small boxes | S2 |
| Divisions, CellSize, MaxCells, CellsEvaluated, GridShiftsUsed, LipschitzBoundUsed | counts, limits, reset at a second call | ok, 1 open contract |
| CancelF, Status, Message, Mesh, NotCleanReason, SelfIntersectionsFound | all exits | S3 |
| ParallelCompute, VerifySelfIntersections, RealizedVolumeFraction | by reading | ok |

## Kept

### S1. Sliver guard with a LinearGrade: the solid box is returned as Ok
- Method: Compute, `snap = h * SliverGuardCubeFraction * Math.Max(ratio * mapGradientRatio, 1.0 / 16) * guardScale` (TpmsLattice.cs:363). Callers: users, `g3cli tpms` with `grade`.
- The field is (g - c) / Lw with Lw from the Jacobian bound. When the bound is far above the real phase gradient, mapGradientRatio is tiny, but the floor 1/16 keeps Snap at
  h / 4096. In units of f the guard is then h Lw / 4096, which can be more than the whole range of f: every node inside the box counts as solid.
- Input A: gyroid SkeletalLow, fraction 0.3, CellSize 1, 16 divisions, `LinearGrade(2, 0, 1, 4, 2, 1e5)`, box [-1,1]^2 x [0,4]. J = 35355, guard 11.7 in units of f (range +-1.5).
  Expected 0.302 (midpoint rule in the box), code 0.924 = (2 - 1/16)^2 (4 - 1/16) / 16, the box less half a cube per face. Extent 1e4: 0.63. Extent 3: 0.288 (right).
- Input B, tight extent: `LinearGrade(2, 0, 0.01, 20, 2, 5)`, CellSize 1.4, box [-2,2]^2 x [14,18]. The bound uses the smallest period of the whole grade, the box lies at the coarse end.
  J = 7038, guard 3.27. Expected 0.301, code 0.954.
- Without the guard the same grids give 0.278 and 0.284, so the floor is the cause, not the looser clip.
- Broken promises: TpmsLatticeField.cs:369-373 "Values within Snap of the level count as inside, with Snap = ratio * 2^-8 cube"; TpmsLattice.cs:356 "The guard band is then the same
  fraction of the f change per edge for every type"; TpmsLattice.cs:49 "Target solid fraction". The extents are allowed: TpmsLattice.cs:67 only asks that the box lies within the extent.
- Sibling: the hybrid had the same defect and was fixed by guardScale (TPMS_LATTICE.md 9.7, correction a). A hybrid with such a Grade still has it. TwoLevelSheet does not.
- Test: `LinearGrade_LooseJacobianBound_StillGivesTheLattice` (2 cases). By hand it fails on this code.

### S2. A well resolved Sheet in a box smaller than a period is refused as NotResolved
- Method: Compute, `RealizedVolumeFraction < SheetRefusalRatio * fraction` (TpmsLattice.cs:519-520). Callers: users, `g3cli tpms`.
- `fraction` is the mean over a whole period, the realized one is that of the box. In a box below a period the exact lattice itself can hold less than half of the mean.
- Input: Schwarz P Sheet, fraction 0.3, CellSize 1, 64 divisions, box [0, 0.3]^3. Exact fraction in the box 0.089; the contoured mesh has 0.081; the wall is at least 0.096 = 6 cubes thick.
  Expected Ok, code NotResolved without a mesh, and the message says "the wall is thinner than about two cubes". More Divisions cannot help: the exact value is below 0.15.
  The same for the gyroid (exact 0.074) and Neovius (0.033) in this box. A box of half a period from the origin is not affected (about 0.30 in the four types tried).
- Broken promise: TpmsLattice.cs:12-14 "NotResolved: the grid is too coarse for the lattice asked for". Against it: TpmsLattice.cs:93 states the bare rule "realizes less than this part of the
  requested volume fraction lost its wall", so the lead may call this a documented refusal. The rule's reason is false here.
- Sibling: EnclosureRefusalFraction (open contract below). A small DomainMesh takes the same path.
- Test: `Sheet_InABoxSmallerThanAPeriod_WellResolved_IsNotRefused`.

### S3. CancelF that returns true once inside the contouring: not Cancelled
- Method: Compute, `if (CancelF() || result == null)` after `mc.Generate()` (TpmsLattice.cs:474). MarchingCubes returns a partial mesh when its own poll gets true; Compute asks again.
- Input: CancelF true only at call 244 (a request that is consumed when read), serial, gyroid SkeletalLow, box [0,1]^3, 16 divisions. Expected Cancelled. Code: the half mesh is judged,
  NotClean ("not closed"). No wrong mesh gets out, only the status and message are wrong.
- Broken promise: TpmsLattice.cs:109 "If it returns true, Compute stops with Status Cancelled".
- Sibling: MarchingCubes has no cancelled flag for its callers. TwoLevelMarchingTetrahedra returns a null mesh and is right.
- Test: `CancelF_TrueOnceInsideTheContouring_GivesCancelled`. The least harmful of the three.

## Dropped

1. Fraction table wrong at small fractions: up to 17 % relative at 0.02, but 0.0033 absolute; the note states 0.007.
2. Box faces cut inside the box where Lw is loose (Schwarz D 0.254 for 0.3 at 16 divisions, one period): "a fraction of a cube", converges.
3. VolumeArea loses digits for a box at 1e6: no, it uses edge vectors.
4. GradientBound or TermSum too small: hand derivation gives the same numbers for all six types.
5. Enclosure level too small: no counterexample in 6000 random fields.
6. Grid pad comment (TpmsLattice.cs:305) says 3.5 cubes, the grid reaches up to 4.8 beyond the box: true, but there the box distance decides, no effect on the result.
7. Constant phase error 4 u: three axes together could reach 4.07 u; the pad 2^-26 is far larger.
8. LinearGrade phase above z1 or below z0: right.
9. Transverse extent per axis instead of radial: the bound has the factor 2, right.
10. Hybrid with a steep weight fills the pure sides: guarded by guardScale.
11. Node value cache kept over a grid shift: a new GridTrig per attempt.
12. TwoLevelSheet with Grade allocates the node values and never reads them: memory only.
13. EnclosureFractionEstimate far from one box (Schwarz P Low 0.05 at 4 divisions: 0.59 against 0.31): the doc limits the claim to tested cases.
14. MeanWallThickness counts the cut faces: documented as 2 V / A.
15. The degenerate area grows with the diagonal, so very large grids could end NotClean: reported, not silent.
16. Thin plates over many periods refused like S2: no, the smallest plane section holds 0.20 of 0.30.

## OpenContract (no tests)

1. WallThickness below about 0.001 / (A / L^2) periods (gyroid 3e-4 L) is raised without a message to the level of the fraction 0.001; only VolumeFraction documents the clamp.
2. VolumeFractionAt together with WallThickness: both "replace VolumeFraction"; VolumeFractionAt wins without a message, but a WallThickness that is too large still gives InvalidOptions.
3. VolumeFractionAt (and a Blend delegate) is also called up to 4.8 cubes outside the domain; a function that is NaN there fails the run. Only PhaseMap documents this.
4. An Enclosure in a box that lies completely in the material is refused as "not a lattice" although the box is the right answer.
5. LipschitzBoundUsed with a PhaseMap is 1.5 times the largest sampled column norm; the operator norm can be sqrt(3) times it, so it is not always a bound (the graded note names the sqrt 3).
6. CellsEvaluated stays 0 when every attempt throws or the result is empty; its comment says "successful (or last) attempt", the guide says 0 for an empty domain.

## Extreme numbers

- TwoLevelSheet with MaxCells above 2^31 and a grid that large gives ContouringFailed instead of TooLarge.
- EnclosureFractionEstimate with WallThickness NaN uses VolumeFraction instead of NaN.
