# Exact boolean: algorithm dossier

Status: pilot of the algorithm-dossier format (owner decision 2026-12-16). Derived from `mesh_ops/ExactMeshBoolean.cs`,
`ExactMeshArrangement.cs`, `MeshRoundingRepair.cs`, the guide ([booleans-and-imprint.md](../guides/booleans-and-imprint.md)),
the design notes it links, and the test files named in section 6. It describes the design level (what each stage takes, gives,
guarantees and assumes), not every line. Every claim carries its evidence: **[code]** read in the code, **[doc]** taken from a
design note or the guide and not re-verified here, **[run]** a measured number with its source. A reader who finds a claim that
the code contradicts fixes this file in the same PR as the code (the daily docs-freshness check reads it).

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
 classification  keep / flip per piece: exact winding numbers (ray, antipodal, cell graph)   [exact]
      v
 assembly        simplify (coplanar merge, ExactPlanarSimplify), assemble Result DMesh3      [exact points, then converted]
      v
 rounding        ExactPoint3 -> nearest double; MeshRoundingRepair edits; exact clean check  [rounded, then repaired + verified]
      v
 Result (doubles) + Status, RoundingClean, Contacts, Counts, PhaseMilliseconds
```

Stage names are the keys of `PhaseMilliseconds` ([code]: `Lap("input")`, `"setup.points"`, `"setup.triangles"`,
`"intersections.trees|cull|pairs|planes|intersect"`, `"merge.points|cull_open|endpoint_budget|crossings|points2|predict"`,
`"triangulation"`, `"classification"`, `"simplify"`, `"assembly"`, `"rounding"`). The order in `ExactMeshArrangement.Compute`
is setup, intersections, merge, triangulation; `ExactMeshBoolean.Compute` wraps it with input before and
classification, assembly and rounding after.

## 2. Stages: input, output, guarantee, assumption

| Stage | Takes | Gives | Guarantee | Assumes / refuses |
|---|---|---|---|---|
| input | `DMesh3` list, roles, options | prepared copies, nesting, reorient counts | default `Orientation = Refuse`: a component closed only after flips is refused; `AreaMajority` and `ByNesting` orient it (nesting by one exact ray per component) [code] | finite coordinates (`InvalidInput`); closed in the winding sense unless `AllowOpenMeshes` (`OpenInput`); `InconsistentOrientation`, `SelfIntersectingInconsistent` |
| setup | prepared meshes | point table, per-triangle planes and edge planes | exact plane coefficients over the input grid | doubles are the exact input points (no tolerance) |
| intersections | triangle trees | candidate pairs, exact intersection segments per pair | exact `Orient3d` signs decide whether a pair is apart; the proper case (no vertex in the other plane) is decided by the signs alone (TRITRI_PREFILTER.md), the rest by exact points on the line; coplanar pairs go to `intersect_coplanar` [code] | the pair-test budget lives in the rounding, here only `MaxPieces` and `Cancellation` |
| merge | segments | one id per exact point, crossings of segments inside a triangle | two points are equal iff exactly equal (`ExactEquals`, `ComparePoints`) | `MaxPieces` budget (`BudgetExceeded`) is checked before triangulation |
| triangulation | per triangle: points and constraint edges | pieces, constraint edges | the pieces tile the input triangle exactly | coplanar clusters use regions (`RegionClipping`, default on) |
| classification | pieces, prepared meshes | `keep[]`, `flip[]` per piece | the winding vector of each piece is exact; the operation's predicate is applied to it | open inputs use the generalized winding number with threshold 0.5 (a piece nothing decides gives `OpenInput` when `UnresolvedByFastWinding` is off) |
| assembly | kept pieces | `Result`, exact vertex points, provenance | the exact solid up to the planar simplification, which keeps the covered set | a vertex with more than 32,766 triangles is split (a `DMesh3` limit) |
| rounding | `Result` with exact points | doubles; repaired mesh; `Rounding` report | untouched triangles are the exact rounded output; every edit is checked with exact predicates on the doubles; edits stay within the displacement bound | `StrictRounding` turns an unclean result into `RoundingNotClean` with no `Result` |

All rows are [code] for names and statuses ([code]: `BooleanStatus`, `Lap` keys, `Compute` order) and [doc] for the
guarantees ([guide](../guides/booleans-and-imprint.md) sections "SafeRounding & StrictRounding", "By-Design Behavior").

## 3. Where exactness ends

- **Exact:** everything up to and including the arrangement and the classification. Points are input doubles or implicit
  points (edge-plane, three-plane, segment-segment) with exact filters and adaptive predicates ([code]: `PlanesPoint`,
  `EdgePlanePoint`, `ExactEquals`).
- **The one rounding:** an exact vertex becomes the nearest double (`ExactPoint3.ToDouble`, correct rounding since #1410 [doc]).
  Rounding can make two different exact points one position, make a thin exact sliver degenerate, or move a vertex across a
  nearby plane. Every defect of the result is born here.
- **Repair:** `MeshRoundingRepair` applies local edits (collapse, flip, zip, move, vertex removal, removal of tiny or thin closed
  components) and accepts one only if exact predicates on the new doubles say the local defect count does not get worse. The
  result is checked exactly (`RoundingClean`, `NotCleanReason`). The distance an edit may move the surface is bounded
  (`RoundingMaxDisplacement`, default 1e-5 of the diagonal, plus ulp slack).
- **Consequence for analysis:** a defect that survives is always one of three kinds: the repair ran out of bound or effort
  (`RemainingIntersections`, `RemainingDegenerate`, `RemainingFalseContacts`; #2757), a component was removed that was not tiny
  (`RemovedResolvable`), or the exact solid itself touches (`Contacts`, which `RoundingClean` exempts and `NotCleanReason`
  reports as "self-intersections").

## 4. Decisions, defaults and why

| Decision | Default | Why | Source |
|---|---|---|---|
| Repair after rounding | `SafeRounding = true` | the rounded exact result is often unusable (slivers, crossings) for slicers, FEM, remeshers | owner D', Nov 2026 [doc] SAFE_ROUNDING.md section 1 |
| Fail or return defects | `StrictRounding = false` | callers choose; `true` gives `RoundingNotClean` and no `Result` | [code] `RoundingNotClean` |
| Displacement bound | `RoundingMaxDisplacement = 1e-5` of the diagonal | bounds the volume and shape change of a repair; a larger bound is the caller's choice (#2757, #1047) | guide [doc] |
| Effort bound | `RoundingMaxPairTests = 5M`, scaled by defects | time stays bounded on dense defects; charge model in ROUNDING_EFFORT_CHARGE.md | [doc] |
| Coplanar clusters | `RegionClipping = true` (internal switch, per instance) | fewer cuts, same exact surface; the triangulation differs from older versions | #1630 release note [doc] |
| Open input | refused (`AllowOpenMeshes = false`) | an open mesh has no exact interior; with the option the result is open by design | guide [doc] |
| Thin accepted removals | `AcceptThinRemovedThickness = 0` (off) | `RoundingClean` stays strict; the owner opts in | [doc] |
| Early cull of unpartnered open regions | on (#2409 R1), with an exactness fallback | speed on open inputs; a rerun without it keeps `OpenInputsWithoutEffect` identical to master | [code] Compute, comment "(#2409 R1)" |
| Standing OK for output changes | project rule 2026-12-11 | an output change needs no owner OK when the exact review passes, only failures become clean successes, 2^k frames are bit-identical and nothing regresses | project instructions |

## 5. Known limits and open issues (real-data numbers)

| Limit | Numbers | Issue | Reading |
|---|---|---|---|
| Rounding repair stops at the bound with a few degenerate triangles left | 1 of 1800 results on 600 ABC pairs (a model against its mirror); ten times the bound made it clean | #2757 | a mirror pair puts many exact points on shared planes |
| Stuck rounding clusters on large Thingi10K models | 42327 closure local within 4 ulps (median ~100 ulps), one component of 4,200-4,400 of ~15-17k triangles from 8 ulps; 107554 union local at all tolerances; a larger bound did not help | #1047 | the narrow local proposals are local minima [run: contact run 49638093096; data /mnt/project-files/reviews/1047/] |
| Near-coplanar floor and plan on real relief | 6 of 209 chunk differences not clean (4 self-intersections, 1 degenerate, 1 volume identity off by 6e-4 m3 of ~800); flat procedural ground: 0 of 2986 | #2978 | local run on the survey dump: 2 of 6 reproduce on the whole pair with `RoundingClean == false`, the other 4 fail in the later slab step [run: /mnt/project-files/spikes/boolean-2978/] |
| Speed above the 20 s rule | 55928 about 412 s, 1087141 about 26 s; 42327 with its rotated copy 18-26 s, time in classification | #2409, #1047 | levers ranked in [BOOLEAN_PHASE_BOUNDS.md](../perf/BOOLEAN_PHASE_BOUNDS.md) |
| Growth with a 2-ulp shifted copy | about 5x per doubling of the input | #1630 | near-coplanar pieces multiply |
| Constant factor against Manifold | phase mix 1k-100k triangles: rounding 40 %, intersections 29 %, assembly 11 %; 100k-1M: 30 %, 34 %, 14 %; exact arithmetic about 10 % of CPU | profile | [run: 48833085340, /mnt/project-files/reports/boolean-gap-profile-2026-12-11.md]; bounded levers sum to about -36 % |
| Exact intermediates do not help contact chains | 21 of 108 procedural contact-chain results become unclean with exact intermediates, none fixed | EXACT_BOOLEAN_40_DESIGN.md | [doc] |

**Cross-module pattern (read before designing a fix).** The three real-data failures above share one input shape: two
surfaces that are almost in one plane (a floor against a plan, a shifted copy, a model against its mirror). The exact
arrangement is fine; the nearest-double rounding of the new points puts them on different sides of a nearby plane, and the
repair's narrow edits cannot always undo it. That is a hypothesis with two reproducing local cases (#2978) and a census
pre-registered on #1047; it is not yet shown for the other cases. Prior art: snap rounding with guarantees (Fortune 1999;
Milenkovic and Sacks 2019), 3D worst-case subdivision limits (Devillers, Lazard and Lenhart 2020; Valque and Lazard 2025),
exact-then-round with provenance (EXACT_BOOLEAN_40_DESIGN.md).

## 6. Tests and oracles: which check guards which guarantee

| Guarantee | Checked by | Gap |
|---|---|---|
| Orientation and nesting of inputs | `ExactBooleanOrientationTests`, `...OrientationNestingTests`, `...OrientationRefuseTests`, `...InputPreparationTests` | none found by name; real-data coverage only through the Thingi pair runs |
| Exact intersections and pair search | `ExactBooleanPairSearchTests`, `...HubStarPairSearchTests`, `ExactMeshArrangementPathChoiceTests`, `ExactBooleanFilterTests`, `ExactBooleanWidePointTests` | not mutation-checked since Stryker was retired (hand mutants per exact PR) |
| Coplanar regions | `ExactMeshArrangementRegionTests` and its variants, `ExactBooleanCoplanarGroupTieTests`, `ExactBooleanFlushTouchTests` | near-coplanar on real relief: no procedural repro yet (#2978) |
| Classification (winding, cell graph) | `ExactBooleanCellGraph*Tests`, `ExactBooleanRadialOrderTests`, `ExactBooleanLimbSignsTests`, `ExactBooleanOpenInput*Tests`, oracle `Harness/BooleanOracle.cs`, `ConvexPolytopeOracle.cs` | generalized winding on open real models is checked by runner runs, not by unit tests |
| Result is the exact solid | test-only `Harness/BooleanCertificate*.cs` (recomputes the claim from the inputs, costs several times the boolean) | not part of the library; run on fuzz and corpus subsets only |
| 2^k frame invariance | `Harness/Invariance.cs` over `Similarity.All()` in new-operation tests | non-2^k frames differ by design (rounding is to the grid) |
| Rounding repair and its bound | `MeshRoundingRepair*Tests`, `ExactBooleanRoundingContactsTests`, `ExactBooleanRoundingVolumeChangeTests`, `ExactBooleanScaleDisparityTests` | the repair's local minima on real relief (#1047, #2978) |
| Contacts vs false contacts | `ExactBooleanContactCountTests`, `ExactBooleanInputContactsTests`, `ExactBooleanVertexCopyTests`, `ExactBooleanVertexLimitTests` | none found |
| Determinism and reuse | `ExactBooleanDeterminismTests`, `ExactBooleanReuseTests`, `ExactBooleanInputOrderTests` | results depend on input order by design (guide "Input Order") |
| Properties and fuzz | `ExactBooleanPropertyTests.CsCheck.cs`, `...FamiliesPropertyTests.CsCheck.cs`, `ExactBooleanFuzzTests`, `ExactBooleanMetamorphicTests`, `ExactBooleanPropertyFindings` | contact chains of 5 or more steps are only covered procedurally |
| Real data | runner workflows on Thingi10K and ABC (`thingi-pairs`, `abc-chained`, `boolean-trace`), the lignite survey replay (#2978) | every real-data failure above was found there, none by a unit test |

The test names come from the file list of `tests/geometry3Sharp.Tests` and the harness folder; I did not re-read every test
body, so "none found" means no test by that name addresses the gap, not that none exists.

## 7. What this view makes analysable

- **A new failure** is placed by the stage that first shows it: `PhaseMilliseconds` and `Counts` per stage, `RoundingClean`,
  `Contacts`, and the `Rounding` report separate "exact stage wrong" (never seen on real data) from "rounding repair at its
  bound" (all real-data failures listed here).
- **A proposed fix** is placed on the boundary of section 3: a change before the rounding must keep the exact result (identical
  output, exact review with hand mutants); a change in the rounding or repair changes outputs and needs the standing
  output-change rule or an owner decision.
- **Plane-aware snapping** (the next design, #1047) would change the rounding step itself, from nearest-double per point to a
  choice that respects nearby input planes. It needs a plan first (shared rounding code), a census of how many stuck clusters
  it could fix, and an Opus cross-check before code.

## 8. Maintenance

When a stage, a default or a status changes, change the matching row here in the same PR. Section 5 numbers keep their run id;
a number without a run id is a defect of this file.
