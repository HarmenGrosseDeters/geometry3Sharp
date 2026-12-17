# Exact boolean: algorithm dossier

Status: pilot of the algorithm-dossier format (owner decision 2026-12-16), revised after the review of PR #2982. Derived from
`mesh_ops/ExactMeshBoolean.cs`, `ExactMeshArrangement.cs`, `MeshRoundingRepair.cs`, the guide
([booleans-and-imprint.md](../guides/booleans-and-imprint.md)), the design notes it links, and the tests named in section 6. It
describes the design level (what each stage takes, gives, guarantees and assumes), not every line. Every claim carries its
evidence: **[code]** read in the code (file and member named), **[doc]** taken from the guide or a design note and not
re-read in code, **[run]** a measured number with its source (a run id, or the issue or document that holds it). A reader who
finds a claim that the code contradicts fixes this file in the same PR as the code (the daily docs-freshness check reads it).

Scope: `ExactMeshBoolean` (Union, Intersection, Difference, n-ary and winding-predicate forms) with its `SafeRounding` step.
Not covered here: `ExactMeshPartition`, `ExactMeshImprint`, `SolidBooleanPipeline`, `ToleranceBandBoolean` (they reuse the
arrangement, see their own notes).

## 1. Pipeline

```
 input meshes (doubles)
      |  input          prepare_input, nest_input: orient each component, decide nesting      [exact, no new points]
      v
 setup           build_points, build_triangles: input points, planes, edge planes            [exact data on the doubles]
      v
 intersections   trees, cull, pairs (broad phase + self-join), planes, intersect              [exact predicates]
      v
 merge           merge_points (equal exact points get one id), cull_open (R1), crossings,    [exact: implicit points,
                 endpoint budget, predict pieces                                              exact equality by ids]
      v
 triangulation   per touched input triangle: constrained triangulation of its points         [exact, per triangle]
      v                                                      arrangement = exact pieces (OutputTriangle list)
 classification  keep / flip per piece: winding numbers (ray, antipodal, cell graph)         [exact for closed inputs]
      v
 assembly        assemble Result DMesh3 from the kept pieces; contains simplify              [exact points]
                 (coplanar merge, ExactPlanarSimplify)
      v
 rounding        ExactPoint3 -> nearest double; MeshRoundingRepair edits; exact clean check  [rounded, then repaired + verified]
      v
 Result (doubles) + Status, RoundingClean, Contacts, Counts, PhaseMilliseconds
```

Stage names are keys of `PhaseMilliseconds` ([code]: `Lap` calls in `ExactMeshBoolean.Compute` and
`ExactMeshArrangement.Compute`). Top-level keys: `input`, `setup`, `intersections`, `merge`, `triangulation`,
`classification`, `assembly`, `rounding`. Sub-keys: `setup.points|triangles`, `intersections.trees|cull|pairs|planes|intersect`,
`merge.points|cull_open|endpoint_budget|crossings|points2|predict`, and `assembly.<step>_us` (microseconds). `simplify` is
timed inside `assemble()` ([code] `clock.Lap("simplify")` at the end of the simplification inside `assemble`), so it is a
sub-stage of `assembly`, not a sibling. The order in `ExactMeshArrangement.Compute` is setup, intersections, merge,
triangulation; `ExactMeshBoolean.Compute` adds input before and classification, assembly and rounding after.

## 2. Stages: input, output, guarantee, assumption, defaults

| Stage | Takes | Gives | Guarantee | Defaults and switches; refusals |
|---|---|---|---|---|
| input | `DMesh3` list, roles, options | prepared copies, nesting, reorient counts | default `Orientation = Refuse`: a component closed only after flips is refused; `AreaMajority` and `ByNesting` orient it (nesting by one exact ray per component) [code] | `AllowOpenMeshes = false` (`OpenInput`); `InvalidInput` for non-finite coordinates; `InconsistentOrientation`, `SelfIntersectingInconsistent` |
| setup | prepared meshes | point table, per-triangle planes and edge planes | exact plane coefficients over the input grid | doubles are the exact input points (no tolerance) |
| intersections | triangle trees | candidate pairs, exact intersection segments per pair | exact `Orient3d` signs decide whether a pair is apart; the proper case (no vertex in the other plane) is decided by the signs alone (TRITRI_PREFILTER.md), the rest by exact points on the line; coplanar pairs go to `intersect_coplanar` [code] | internal: `RegionClipping = true`; `Cancellation` honoured |
| merge | segments | one id per exact point, crossings of segments inside a triangle | two points are equal iff exactly equal (`ExactEquals`, `ComparePoints`) | `MaxPieces = 0` (no limit); with a limit, `BudgetExceeded` before triangulation; R1 cull of unpartnered open regions (#2409) |
| triangulation | per triangle: points and constraint edges | pieces, constraint edges | the pieces tile the input triangle exactly | coplanar clusters use regions (the switch above) |
| classification | pieces, prepared meshes | `keep[]`, `flip[]` per piece | **closed inputs:** the winding vector of each piece is exact and the operation's predicate is applied to it. **Open inputs:** the generalized winding number is a float with an error bound; see below | internal `UnresolvedByFastWinding = true` (ExactMeshBoolean.cs:7577, owner decision #1587): a piece that nothing decides uses the uncertified fast winding number; with `false` the status is `OpenInput` |
| assembly | kept pieces | `Result`, exact vertex points, provenance | the exact solid up to the planar simplification, which keeps the covered set | a vertex with more than 32,766 triangles is split (a `DMesh3` limit; the seam stays open along the copy) |
| rounding | `Result` with exact points | doubles; repaired mesh; `Rounding` report | untouched triangles are the exact rounded output; every edit is checked with exact predicates on the doubles; edits stay within the displacement bound (section 3) | `SafeRounding = true`; `StrictRounding = false` (true: `RoundingNotClean` and no `Result`) |

Open inputs (`AllowOpenMeshes`): the region with generalized winding number above 0.5 is generally not closed, and the result
is open by design [doc: guide, "By-Design Behavior"]. A piece that neither the exact test nor the bound decides is read with the
uncertified fast winding number unless the internal switch is turned off; the counters `antipodal_undecided`, `antipodal_wide`,
`antipodal_unresolved` and `antipodal_fast_winding` in `Counts` say how often ([code] `Compute`, the `Counts["antipodal_*"]` lines).

## 3. Where exactness ends

- **Exact:** the arrangement, and the classification for closed inputs. Points are input doubles or implicit points
  (edge-plane, three-plane, segment-segment) with exact filters and adaptive predicates ([code]: `PlanesPoint`, `EdgePlanePoint`,
  `ExactEquals`). For open inputs the classification is exact only where the winding number is decided (section 2).
- **The one rounding:** an exact vertex becomes the nearest double (`ExactPoint3.ToDouble`, correct rounding since #1410 [doc]).
  Rounding can make two different exact points one position, make a thin exact sliver degenerate, or move a vertex across a
  nearby plane. For closed inputs this is where the defects of the result are born, with two exceptions that are not
  rounding: the vertex-limit seam of the assembly (section 2) and the open result of an open input.
- **Repair:** `MeshRoundingRepair` applies local edits (collapse, flip, zip, move, vertex removal, removal of tiny or thin
  closed components). It accepts an edit only if exact predicates on the new doubles show no defect more and fewer in all
  (with the orientation rule); in the final stage of a locked repair it also accepts a contraction that keeps the counts
  ([code] MeshRoundingRepair.cs, `improves`, `AcceptNeutralContractionsInStage`). The result is checked exactly
  (`RoundingClean`, `NotCleanReason`).
- **The displacement bound** is the largest of three terms, not their sum ([code] MeshRoundingRepair.cs, `UlpFactor` doc): the
  relative term `RoundingMaxDisplacement` (default 1e-5) times the diagonal of the largest connected component, `UlpFactor`
  (default 256) times the ulp of the largest absolute coordinate of the vertex's own component, and `AbsoluteTolerance`
  (default 0). `StrictRounding` sets the ulp and absolute terms to 0 (ExactMeshBoolean.cs, where `Compute` constructs the
  `MeshRoundingRepair`). Removed closed components (`RemovedResolvable`) are not subject to this bound: a removed solid can be
  larger than the bound, which is why `RoundingClean` reports it.
- **A defect that survives** is one of: the repair ran out of bound or effort (`RemainingIntersections`, `RemainingDegenerate`,
  `RemainingFalseContacts`), a component was removed that was not tiny, or the exact solid itself touches (`Contacts`, which
  `RoundingClean` exempts and `NotCleanReason` reports as "self-intersections").

## 4. Decisions, defaults and why

| Decision | Default | Why | Source |
|---|---|---|---|
| Repair after rounding | `SafeRounding = true` | the rounded exact result is often unusable (slivers, crossings) for slicers, FEM, remeshers | owner D', Nov 2026 [doc] SAFE_ROUNDING.md section 1 |
| Fail or return defects | `StrictRounding = false` | callers choose; `true` gives `RoundingNotClean` and no `Result` | [code] `RoundingNotClean` |
| Displacement bound | `RoundingMaxDisplacement = 1e-5` | bounds the volume and shape change of a repair; a larger bound is the caller's choice (#2757, #1047) | guide [doc] |
| Effort bound | `RoundingMaxPairTests = 5M`, scaled by defects | time stays bounded on dense defects; charge model in ROUNDING_EFFORT_CHARGE.md | [code] ExactMeshBoolean.cs `RoundingMaxPairTests`; [doc] |
| Coplanar clusters | `RegionClipping = true` (internal, per instance) | fewer cuts, same exact surface; the triangulation differs from older versions | #1630 release note [doc] |
| Open input | refused (`AllowOpenMeshes = false`) | an open mesh has no exact interior; with the option the result is open by design | guide [doc] |
| Uncertified winding for open inputs | `UnresolvedByFastWinding = true` (internal) | a piece that no exact test decides is still classified; the counters report it | owner decision #1587 [code] ExactMeshBoolean.cs:7577 |
| Thin accepted removals | `AcceptThinRemovedThickness = 0` (off) | `RoundingClean` stays strict; the owner opts in | [code] |
| Early cull of unpartnered open regions | on (#2409 R1), with an exactness fallback | speed on open inputs; a rerun without it keeps `OpenInputsWithoutEffect` identical to master | [code] `Compute`, the "(#2409 R1)" comment |

## 5. Known limits and open issues (real-data numbers)

| Limit | Numbers | Source |
|---|---|---|
| Rounding repair stops at the bound with a few degenerate triangles left | 1 of 1800 results on 600 ABC pairs (a model against its mirror); ten times the bound made it clean | #2757 (run 49166674027 [run]) |
| Stuck rounding clusters on large Thingi10K models | 42327: closure local within 4 ulps (median ~100 ulps), one component of 4,200-4,400 of ~15-17k triangles from 8 ulps; 107554: union local at all tolerances; a larger bound did not help | #1047 census comments (part 2: run 49568630908; canary run 49523648835) [run] |
| Near-coplanar floor and plan on real relief | 6 of 209 chunk differences not clean (4 self-intersections, 1 degenerate, 1 volume identity off by 6e-4 m3 of about 800); flat procedural ground: 0 of 2986 | issue #2978 (survey replay of the lignite demo on real terrain) [run] |
| Speed above the 20 s rule | 55928 about 412 s, 1087141 about 26 s; 42327 with its rotated copy 18-26 s with the time in classification | #2409, #1047 (issue text and comments) [run] |
| Growth with a 2-ulp shifted copy | about 5x per doubling of the input | #1630 (issue text) [run] |
| Constant factor against Manifold | phase mix 1k-100k triangles: rounding 40 %, intersections 29 %, assembly 11 %; 100k-1M: 30 %, 34 %, 14 %; exact arithmetic about 10 % of CPU | [BOOLEAN_GAP_PROFILE_2026-12.md](../perf/BOOLEAN_GAP_PROFILE_2026-12.md), run 48833085340 [run] |
| Exact intermediates do not help contact chains | 21 of 108 procedural contact-chain results become unclean with exact intermediates, none fixed | EXACT_BOOLEAN_40_DESIGN.md [doc] |

Numbers marked with an issue and no run id are the issue's own text; a run id appears where the source states one.

**Cross-module pattern (read before designing a fix).** The failures above share one input shape: two surfaces that are almost
in one plane (a floor against a plan, a shifted copy, a model against its mirror). The exact arrangement is fine; the rounding
of the new points leaves slivers and near-coincident points that the repair's narrow edits cannot always undo. For the
current analysis and the class census, see issues #1047 and #2978 (this file does not repeat it, so it does not go stale).
Prior art: snap rounding with guarantees (Fortune 1999; Milenkovic and Sacks 2019), 3D worst-case subdivision limits
(Devillers, Lazard and Lenhart 2020; Valque and Lazard 2025), exact-then-round with provenance (EXACT_BOOLEAN_40_DESIGN.md).

## 6. Tests and oracles: which check guards which guarantee

Type: **asserts** = the test asserts the guarantee against an independent value or oracle; **differential** = it compares two
paths or two runs of the library; **path** = it exercises the path and asserts only validity. The types come from the
review of the tests' asserts for PR #2982 (and my own read of `ExactBooleanInputOrderTests`); a row that says "not verified"
was not read.

| Guarantee | Test or oracle | Type | Gap |
|---|---|---|---|
| Orientation and nesting of inputs | `ExactBooleanOrientationTests`, `...OrientationNestingTests`, `...OrientationRefuseTests`, `...InputPreparationTests` | not verified | read the asserts before relying on this row |
| Pair search (self-join, hubs, path choice) | `ExactBooleanPairSearchTests`, `...HubStarPairSearchTests`, `ExactMeshArrangementPathChoiceTests` | differential (paths against each other) | no independent oracle for the set of intersecting pairs |
| The proper case decided by signs alone | `TriTriPrefilterTests` | named by the review as the guard; asserts not read | |
| Coplanar regions | `ExactMeshArrangementRegionTests` and variants, `ExactBooleanCoplanarGroupTieTests`, `ExactBooleanFlushTouchTests` | not verified | near-coplanar on real relief: no procedural repro yet (#2978) |
| Classification (winding, cell graph) | `ExactBooleanCellGraph*Tests`, `ExactBooleanRadialOrderTests`, `ExactBooleanLimbSignsTests`, `ExactBooleanOpenInput*Tests` | differential (cell graph against the per-piece path) | the independent oracle is `Harness/BooleanOracle.cs`; open real models are checked by runner runs only |
| The result is the exact solid | test-only `Harness/BooleanCertificate*.cs` (recomputes the claim from the inputs; several times the boolean's cost) | asserts | fuzz and corpus subsets only; `ConvexPolytopeOracle` serves the offset tests, not the boolean |
| Input-order independence | `ExactBooleanInputOrderTests` | asserts (the result is bit-identical under renumbering since #1464) | only a direct `MeshRoundingRepair` depends on the numbering |
| Rounding repair bound | `MeshRoundingRepairTestsDriftReference`, `ExactBooleanContactCountTests` | asserts | the real-data local minima (#1047, #2978) |
| Volume change and scale disparity | `ExactBooleanRoundingVolumeChangeTests`, `ExactBooleanScaleDisparityTests` | not verified | the review found that these do not assert the bound |
| Contacts and false contacts | `ExactBooleanContactCountTests`, `ExactBooleanInputContactsTests`, `ExactBooleanRoundingContactsTests` | not verified | |
| Vertex split at 32,766 triangles | `ExactBooleanVertexCopyTests`, `ExactBooleanVertexLimitTests` | asserts | guards the assembly, which has no other row |
| 2^k frame invariance | `Harness/Invariance.cs` over `Similarity.All()` in new-operation tests | differential (frames against each other) | non-2^k frames differ by design |
| Determinism and reuse | `ExactBooleanDeterminismTests`, `ExactBooleanReuseTests` | differential | |
| Properties and fuzz | `ExactBooleanPropertyTests.CsCheck.cs`, `...FamiliesPropertyTests.CsCheck.cs`, `ExactBooleanFuzzTests`, `ExactBooleanMetamorphicTests` | not verified (the fuzz compares against the certificate) | contact chains of 5 or more steps only procedurally |
| Real data | runner workflows on Thingi10K and ABC (`thingi-pairs`, `abc-chained`, `boolean-trace`), the survey replay (#2978) | asserts (clean check, volume identities) | every real-data failure above was found there, none by a unit test |

The names come from the file list of `tests/geometry3Sharp.Tests` and its `Harness` folder. "Not verified" means the asserts of
that file were not read; an empty gap column means none was found, not that none exists.

## 7. What this view makes analysable

- **A new failure** is placed by the stage that first shows it: `PhaseMilliseconds` and `Counts` per stage, `RoundingClean`,
  `Contacts` and the `Rounding` report separate "exact stage wrong" (not seen on the real data listed here) from "rounding
  repair at its bound" (the failures listed here).
- **A proposed fix** is placed on the boundary of section 3: a change before the rounding must keep the exact result
  (identical output, exact review with hand mutants); a change in the rounding or repair changes outputs and follows the
  owner's rules for output changes.
- **Plane-aware snapping** and other changes to the rounding step itself are tracked on #1047; this dossier only fixes where
  they would sit (the rounding stage, section 3).

## 8. Maintenance

When a stage, a default or a status changes, change the matching row here in the same PR. A number in section 5 names its
source; a number without a source is a defect of this file. A [doc] tag means the claim was not re-read in the code; the
pilot's review found one [doc] claim that the code contradicts (the open-input winding, now corrected), so treat [doc] tags as
unverified until a reviewer confirms them.
