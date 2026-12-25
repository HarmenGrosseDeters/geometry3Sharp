# Findings of the first mesh-ops campaigns (2026-11-09, QA 2.0 T2)

Reproducers are the input bytes (hex) of the decoder in `Program.cs`; write them to a file with
`python3 -c "open('x.bin','wb').write(bytes.fromhex('<hex>'))"` and replay with
`MESH_FUZZ_OPS=<operations> dotnet MeshFuzzPilot.dll replay x.bin` (the operations column; the filter changes the
meaning of the first byte). `dump x.bin` prints the decoded case. Class as of QA.md 2.5a: **in** the supported range,
or **out** (magnitude, scale disparity, size) with the consequence (hang, false success, wrong result without a false
success). Campaigns: 3 workers, libFuzzer fork mode, instrumented build; the library state is master (2026-11-09) plus
PR #493 and #495 where noted.

## Fixed (bugfix PRs)

| Target | Finding | PR |
|---|---|---|
| tree-ray | no limit was float.MaxValue: rays and IsInside lost every hit beyond 3.4e38 (sphere of radius 1e100) | #493 |
| tree-ray | `IntrRay3Triangle3` ray parameter from cubes: 0 / lost below 1e-103 and above 1e102, the tree contradicted its boxes | #493 |
| tree-ray | centroid of a triangle above 6e307 overflowed: the triangle was left out of the tree | #493 |
| tree-winding | `TriSolidAngle`: 0 below 1e-103, NaN above 1e102 | #495 |

## Open

| # | Operations | Class | Symptom | Hex |
|---|---|---|---|---|
| 1 (fixed, #516) | partitioned-reducer | **in** | closed skewed tetrahedron, 3x subdivided (256 triangles), error (0.01 diagonal)^2, no area weights, MinTriangles 0: result 3 triangles, open; the serial Reducer gives 4, closed. Normalized corners (0,0,0), (1,.25,.1875), (0,1.25,.1875), (0,.25,1.1875) | `000000000000000403fe0cfe0000fe0000000000000000000000000000000000000000050300` |
| 2 (resolved, #516: subnormal coordinate) | partitioned-reducer | out: subnormal | the result for the 2^40 scaled copy is not the scaled result (documented contract) | `000403fe03fe000004040483fe000000000403fe03fe0000fe0000010000` |
| 2b (resolved, #794: the upper end of 2) | partitioned-reducer | out: magnitude | a tiny shape far from the origin (collapsed tetrahedron of 4e-307 at about 6e-4): normalized, the coordinates are 2^985 .. 2^1019 and the 2^40 copy overflows to infinity, so "not the scaled result" (48 of 48 crashes of the #624 group (d) campaign). Harness domain gap: the scale claim is judged only up to a coordinate of 2^150, as for the Reducer (`HasHugeCoordinates`); the other claims stay judged | `crash-c6704a71…` (A: 3.66e-4, -6.10e-4, z in [-4.45e-308, 3.56e-307]) |
| 3 | robust-repair (with the six Boolean/repair operations) | out: magnitude 1e176; **hang** | `MeshRobustRepair` runs over 120 s on collinear points at y, z about 1.9e176 (20 of 32 artifacts of one run) | `030303fefe08000303` |
| 4 | alpha-wrap | out: size disparity 1e293; **false success** | Success, an input vertex is outside the wrap (tetrahedron 1e-276 .. 3e17) | `3b5454204854542054545474a35454545454545454542c54cc54cc000000cc0000005454` |
| 5a | union (+ six ops) | out: scale below 1e-285, pair more than 2^60 apart; **false success** | `RoundingClean` with degenerate triangles at the rounding's scale (cube 2.6e-290, tetrahedron 3.6e-307) | `fcfefff8fbff00` |
| 5b | difference (+ six ops) | out: as 5a | the same claim | `020200fe0101` |
| 5c | robust-repair (+ six ops) | out: subnormal coordinate (2.5e-316); **false success** | `Apply()` true, ResultReason "", but inside-out components | `ffffffffffff02050107ffffffffffff0203` |
| 5d | robust-repair (+ six ops) | out: subnormal coordinate (1.5e-323); **false success** | clean, but self-intersections | `030203fe03fe000000000000000000000000000000000000000000000000003d03fe030000000000000000000000000000000000000000000000003d03fe03000000000000000000000203fe03fe04030200000000000000000000000000000000000000000000000000000000000000000001020000000104030501070207040a020e030a050f0315040d0614041c0510071905230613081e062a071609230731` |
| 6 | rounding-repair (+ six ops) | out: magnitude 4e176, all corners equal; wrong result | the mesh is not valid after the repair | `05050201fe049401fe` |
| 7 | alpha-wrap | out: magnitude | usable only between about 2^-250 and 2^250 (octahedron, relative alpha 5, relative offset 100): InvalidParameters at 2^-700 and below and 2^700 and above, Failed ("box corners on the result") at 2^+-300 to 2^+-500, a wrap of 520 instead of 48 triangles at 2^+-200 | none (a scaled octahedron) |
| 8 | alpha-wrap | out: extent about 2e-15 of the position magnitude; honest failure | Failed ("box corners on the result") for a point cluster of extent 5e-14 around -26.5 | `000903cbcbcbcbcbcbcb0000000000000071cb0000000000000000000001020000000104d8cbcbcbcbcbcb4bcbcbcbcbcbcbcbcbcbcbcbcbcbd8d8d8d8000000d8d8d8cbcbcbcb00` |

"six ops" = `MESH_FUZZ_OPS=union,intersection,difference,robust-repair,robust-repair-soup,rounding-repair`; items 1 and 2 use
`partitioned-reducer`, items 4, 7 and 8 `alpha-wrap`. The harness keeps the out-of-range classes out of its fuzz domain
(README, "domains"); once the per-module ranges exist, the domains follow them.

## Classes under the supported ranges (2026-11-10, QA.md 2.5a table)

| # | Range of the module | Class now | Action |
|---|---|---|---|
| 3 | robust repair: magnitude 2^-200 .. 2^400, extent >= 2^-40 of it | out (1e176) **hang** | range check, `Apply()` false with a reason (bugfix PR) |
| 4 | alpha wrap: magnitude 2^-128 .. 2^128 | out (1e-276, 3e17) **false success** | range check, `InvalidInput` (bugfix PR) |
| 5a, 5b | `RoundingClean` of the Boolean: the SafeRounding stage (`MeshRoundingRepair`) 2^-200 .. 2^200, disparity 2^60; the exact arrangement has no range | out **false success** | range check in `MeshRoundingRepair` (#593): the Boolean keeps its exact result, `RoundingClean` false |
| 5c, 5d | robust repair: no subnormal coordinates | out **false success** | range check (bugfix PR) |
| 6 | rounding repair: magnitude 2^200 | out, wrong result, honest | range check of the rounding repair (#593): `OutsideRange`, not clean, mesh not touched |
| 7 | alpha wrap: usable 2^-160 .. 2^160 | out, honest `Failed` / hang at 2^+-180..200 | range check (hang), rest documented |
| 8 | alpha wrap: extent >= 2^-40 of the magnitude | out, honest `Failed` | range check (#527): `InvalidInput` |

Since 2026-11-10 the decoder samples the scale exponents inside the supported ranges (QA.md 2.5a) three times in four and
judges out-of-range cases only for no crash, no hang, no false success (README, "Range domains"). The hex strings above decode to other
cases now; with the range checks of the per-module PRs, the original cases (decoded by the earlier decoder, see `git log` of Program.cs)
return the documented statuses: 3, 5c, 5d `OutsideRange`, 4, 7, 8 `InvalidInput`; 5a, 5b and 6 are covered by the range check of the rounding repair
(#593, merged 2026-11-11: 6 `OutsideRange`; 5a, 5b `RoundingClean` false, `StrictRounding` fails; not replayed here).

## Second wave (QA 2.0 T13, 2026-11-10): smoke runs of the new targets

`MeshFuzzPilot random <n> <seed>` (no coverage guidance, not libFuzzer; the libFuzzer campaigns of the new targets are still to run) on the
uninstrumented build, one operation selected with `MESH_FUZZ_OPS`. The first smoke runs (about 1 800 inputs per target) took their options from the
queries' directions, which are constants for most inputs: their "no finding" meant little (the independent review found it); the options are four raw
bytes now and the numbers below are from the second round.

| Target | Inputs | Result |
|---|---|---|
| remesher | 2 000 + 1 250 | no finding |
| reducer | 2 000 + 1 250 | no finding |
| clipper2 | 2 000 + 4 000 | no finding; coordinates more than 2^16 extents from the origin (1e14 against an extent of 1) gave rings of zero area (the grid, 2^-40 of the extent, is finer than a double there): a limit of the representation, judged there only for no crash, Success and finite vertices |
| quality-mesh2 | 2 000 + 2 500 | the open classes below |

Open (quality-mesh2, to be triaged before any fix; the mesher and its oracle are another session's area; the open classes 2 and 3 are gated in the target,
`MESH_FUZZ_STRICT=1` judges them):

1. (fixed in the oracle, #637) `AngleBelowBound` ("triangle ... is below 20 (25) degrees with no forced small angle"), about 1 in 700 inputs, in every
   quality mode, on a projected polyhedron with crossing segments. Triage: the oracle was too strict. A corner of the projection lies a rounding (1.6e-40 in the
   shortest input) beside another projected edge, where in exact arithmetic it would end on it: a T-junction at a small input angle (16.7 degrees there)
   whose closed segments miss each other. The mesher's O11 rule makes that end a vertex of both chains, so the constraints meet there at that angle and the
   triangles at it are forced (Shewchuk 2002, small input angles), but the oracle excused a small input angle only where the closed segments meet exactly.
   #664 added the near-meeting apex (`NearMeetAngleExcused`); the mesher's part of #664 does not change the verdict on this input.
   `QualityMesh2ProjectedPolyhedronTests` pins the shortest input (it fails on 1f227db, before #664). The target no longer gates the class; on master
   `MESH_FUZZ_STRICT=1 MESH_FUZZ_OPS=quality-mesh2 random 4000 22` and `random 4000 23`, `random 3000 24` and `random 3000 25` give 0 findings.
2. `VertexUnused` / `SegmentMissing` with status Success for coordinates more than 2^16 extents from the origin (about 2^35 seen: automatic snap grid): a false
   success inside the documented range (up to 1e70).
3. `VertexUnused` / `SegmentMissing` with status Success for a coordinate of a tiny magnitude beside an extent of about 1 (1e-119 seen): the same gate.
4. (clipper2, fixed) `BooleanPaths` of a self-intersecting raw ring (NonZero) returned an outer ring of negative area (clockwise: a 3-vertex lobe of area 3e-5),
   against the documented orientation of results ("outer rings counterclockwise, holes clockwise"). Clipper2 reports a lobe of negative winding as a clockwise path
   even where it is an outer boundary; `ClipperFrame.ToGeneralPolygons` now orients every outer ring and hole by its grid area (`Clipper2ResultOrientationTests`).
   Input: `MESH_FUZZ_OPS=clipper2 MeshFuzzPilot random 4000 24` (0 findings after the fix; the target no longer gates it).
5. (clipper2, libFuzzer 10 min, 2 fork jobs, 1.3M execs: 70 crashes; by the replay messages: 27 a filled region missing from the union, 26 a region in the union that neither input fills, 18 orientation; the groups sum to 71, one artifact is probably counted twice)
   - Fixed in the adapter (`ToGeneralPolygons`): Clipper2's `PolyTree64` nests by containment, which a self-touching outer ring fools, in both directions.
     A filled region of the same orientation as the outer ring that the tree nests as its hole had its area subtracted (27 crashes: a filled region
     missing from the union); a clockwise path inside a counterclockwise one that the tree reports at the top level was reoriented into an outer ring and
     its area added (10 of the 26 'region in the union' crashes; the other 16 are Clipper2 itself, below). The tree stays the default; a same-sign hole is a region of its own, and a negative top-level path is a hole of the smallest positive path that holds it, else a filled lobe (`Clipper2ResultOrientationTests`).
   - Pilot judgement: rings of a few grid cells of area, whose area in doubles is 0 or of either sign (the vertices are converted from the grid, where the ring
     is oriented), are not judged for orientation below `OrientationSlack` (16 squared grid units plus the rounding of a double area): the representation limit
     already documented for far-from-origin coordinates (16 of the 18 orientation crashes).
   - Open, minor (the other 2 orientation crashes, Offset of the union of a ring of 1e-12 extent with a ring 1.7 away, frame resolution 1e-23): an Offset result has an outer
     ring with a negative area of -1.7e-16 (5 vertices, one spike vertex at 1.2e-4 beside vertices at 1e-12) and another of -2.6e-25; the grid orientation
     is positive. Not analysed further. The pilot's `OrientationSlack` no longer flags the second one (area below the slack) and still flags the first
     (artifacts: `crash-bf45adc8`, `crash-d4e84c7e` of the 2026-11-11 campaign; the check is relaxed, not the cause understood).
   - Checked, not a bug (2026-11-11; the third review of #583 had reported it as one): a single tree ring that touches itself at a repeated vertex, with a
     clockwise lobe, is converted as one polygon whose net area is the signed sum (A - |B|). Splitting such rings at their repeated vertices into simple
     cycles (the stack method, each cycle classified by its own sign and containment) was implemented and measured against an independent sampled
     winding truth on 64 000 results (random rings on a 0..4 lattice, Union/Intersection/Difference/Xor, NonZero and EvenOdd): it changed 13 results and
     all 13 got worse (e.g. Xor NonZero 4.848 -> 5.348 against a truth of 4.83), none better; the review's hand-built example
     (`Grid(2,1, 1,3, 1,1, 0,3, 1,3, 0,4, 0,0)`) has the clockwise lobe inside the other, so it is a hole and 3.5 is right for that tree (the 5.5 expected
     there came from the inputs, where Clipper2's own output is wrong). The signed sum stays; the split was not merged. On the same data #583 changes
     none of the 64 000 results (it acts on the rarer degenerate rings the fuzzer found); 1.7% of the results of both versions differ from the sampled
     truth by more than 0.25 (Clipper2 itself or the sampling; not analysed).
   - **Fixed 2026-11-12 in the vendored sources (PR 2 of the owner decision 2026-11-12, option (b); `Clipper2DegenerateUnionTests`).**
     Cause (`Clipper.Engine.cs`, `DoSplitOp`, called by `FixSelfIntersects` in the output cleanup): an output path with a hole that
     touches it at a vertex (a vertex of one input exactly on an edge of the other) becomes self-crossing once a nearby intersection
     point is rounded to the grid; `FixSelfIntersects` splits at the crossing and `DoSplitOp` dropped the split-off triangle because its
     area has the other sign than the path's (its rule for a figure-eight twist), which filled the hole. Smallest case (16-gons
     shrunk): A = (2,-2) (-2,0) (3,-4) (1,3) (-4,-4), B = (-1,2) (-4,0) (-3,-3) (-1,3), union 24.4246 instead of 23.6474 (the hole
     (-3.09,-2.73) (-2,0) (-1.45,-0.44)). Fix: such a triangle is kept as a path of its own if it lies inside the rest of the path,
     owned by that path (so that a PolyTree nests it as its hole; the review of the fix found that with its path's owner it came out
     beside the path, and the adapter made it an extra filled polygon: `KeptHole_IsNestedUnderItsPath`).
     Oracle: the exact area of the region by its definition (`ExactRegionArea`: winding numbers on rational vertical slabs, no code
     shared with Clipper2), against the result area within the grid rounding. Measured with the raw engine, 1000 pairs each, every
     clip type and fill rule (16 combinations): 16-gons on -4..4: 29 wrong results of the package, 1 of the fix (an Intersection
     NonZero wrong in both, below); 8-gons on -3..3: 5 / 0; 8-gons on -64..64: 0 / 0. Every result the fix changes was wrong
     before (no result within the rounding changed); the independent review's run (6 seeds, 8- to 16-gons on -3..3 and -4..4): 100 / 1.
     Through the adapter (`BooleanPaths`, default grid; 1000 pairs of 16-gons on -4..4, seed 77, every combination, area and overlap
     by 64 samples): 43 wrong before (29 unions, 7 differences, 7 xors), 0 after, no overlaps.
   - **Fixed in part 2026-11-13 (#756, owner decision 2026-11-13: option "c-guard"; `Clipper2MicroSelfIntersectionTests`),
     the same cleanup:** the "adjacent intersections (micro self-intersection)" branch of `FixSelfIntersects` (`DuplicateOp`)
     inserts a copy of the vertex two ahead. Shrunk case: A = (0,4) (-2,-1) (4,2) (-4,2) (-1,-1) (-4,-2) (1,-1), B = (-2,-3)
     (-2,0) (0,-2), Intersection NonZero: the insertion moves the path by 1.3 units and flips the ring (area +0.295 -> -0.038 in
     the engine's units), the result was -0.076 for an exact 0.590. Fix: the insertion is undone when it flips the ring's
     orientation, and the crossing goes to `DoSplitOp`. Exact oracle, 1000 pairs x 16 combinations (24-gons 500): no result that
     was right changes; fixed are this case and a Xor NonZero of 24-gons on -2..2 (6.4559 -> exact 6.7892).
     Measured first (#756): the branch is never taken with a move of at most one grid unit on these inputs (16-gons at 2^20: 173
     hits, smallest move 114 389 units), so the option first decided, "only moves <= 1 unit", would have acted as upstream's
     removal of the branch (`4da1564`, issue #1067, 2026-02-22, after 2.0.0): every failure fixed, but 2-3 % of the results
     changed within the rounding, most of them less accurate (16-gons: 250 farther from the exact area, 88 closer). 4da1564 is
     **not adopted** (owner 2026-11-13).
   - **Fixed 2026-11-15 (the rest of the #756 class; `Clipper2MicroSelfIntersectionTests.FarCopy_*`): the insertions that cost
     area without flipping the ring.** Before, the guard caught only an insertion that flips its ring; the review of #756 had
     measured the rest at about 3 per 100 000 results on degenerate lattices (repros in issue #756). Cause, traced on those
     repros: the branch's edge (prev, op2) crosses the next two edges far from the copied vertex, so the insertion (prev, copy,
     op2) is no twist removal but cuts the triangle (prev, copy, op2) off the region; every wrong result was off by exactly that
     triangle's area (eg the unshrunk 16-gons of #756, Intersection NonZero: 13.838 for an exact 14.267, triangle 0.43). Fix: the
     branch is taken only if the copied vertex lies within one grid unit of the line of that edge (Clipper2's own
     `PerpendicDistFromLineSqrd` <= 1), so that the insertion moves the path by at most the rounding that makes a micro
     self-intersection; otherwise the crossing goes to `DoSplitOp`. The orientation guard stays (it now acts only where vertices
     are a few grid units apart: `OrientationGuard_OnAGridOfFewUnits`). Note: the "move" measured for #756 (smallest 114 389
     units) is the distance between the vertex and its copy, not from the edge's line; most hits are within one unit of the line,
     so this test keeps most insertions, unlike upstream's removal of the branch. (The bounded step of #756 had reported 2 new
     wrong results for a distance test; this one, measured as below, gave none.)
     Exact oracle on the raw engine, random 3- to 24-gons on -2..2 and -4..4 (one seed per pair, 16 combinations each), before ->
     after: 2^20, 100 000 pairs: 36 wrong -> 0, 92 right results changed within the rounding (21 closer to the exact area, 71
     farther; in a run of 30 000 pairs the largest error of such a result went from 0.11 to 0.15 of the rounding slack); 2^50,
     20 000 pairs: 4 -> 0 (6 changed right); fixed sizes, 20 000 pairs each: 16-gons on -4..4 8 -> 0, 24-gons on -2..2 27 -> 0,
     12-gons on -1..1 7 -> 0, 8-gons on -3..3 0 -> 0 (8 changed right); 8-gons on -64..64, random 3- to 16-gons on -64..64
     (20 000 pairs) and 3- to 12-gons on -1000..1000 (100 000 pairs): nothing changed. On lattices of step 1 and 3 grid
     units (every vertex a few units from the next, where the grid tolerance of the oracle is loose) 56 and 112 of 320 000 results
     changed, 1 each from within to beyond the oracle's slack (a region of under 7 grid units squared that comes out empty).
   - **Fixed 2026-11-15 in the adapter (`ClipperFrame.ToGeneralPolygons`; `Clipper2HoleNestingTests`), found while measuring the
     above:** through the adapter (random 16-gons on -4..4 and 24-gons on -2..2, 10 000 pairs, every combination, the exact area of
     the snapped input) 41 of 160 000 results were wrong, 7 of them from the engine (fixed above) and 34 where the engine's tree is
     right in area (its signed areas sum to the exact area) but the conversion filled a hole: (1) a negative top-level path that
     touches its holder's edge with a vertex rounded to the grid point just outside (`Contains` had no tolerance; the case the
     review of #756 reported); (2) a negative path that the tree nests as an island in a hole although it lies beside the hole,
     touching it. Fix: `Contains` (and its bounds prefilter) takes a vertex within one grid unit of the holder's boundary as on it; a
     negative island that is not inside its hole (`Contains`) is another hole of that hole's outer boundary if that contains it,
     and otherwise is treated as a top-level path (inside the hole it stays a filled island of winding -1,
     `Tree_NegativeIslandInsideAHole_IsAFilledIsland`); and a path of zero grid area whose vertices are collinear (a sliver,
     which came out as an outer ring that is not counterclockwise) is dropped, its children moving up (the review of the fix
     found that a dropped top-level path's hole child crashed the conversion; a zero-area figure eight is kept as before).
     Each rule has a hand-built tree test in `Clipper2ResultOrientationTests`. After: 0 wrong of 160 000. The Union the review of #756 found
     (A = (-2,-2) (1,1) (-4,3) (-2,4) (1,-3) (-2,-1) (-3,0) (4,1) (-3,-3) (4,4) (-2,1) (-2,-2) (-1,-2) (2,-4), B = (0,4) (3,4)
     (1,-2) (4,1) (0,-3) (3,4) (0,-1) (2,3) (-3,-4) (-4,-2) (3,2) (-1,3) (-4,2) (-1,1), NonZero 27.971 for an exact 29.718 on the
     adapter's grid) is exact now (`UnionOfTheReviewOf756_IsExact`).
   - **Ports of the C++ Clipper2 fixes (2026-11-15, owner 2026-11-15; `Clipper2UpstreamFixesTests`; closes #756):** three
     fixes of PolyClipping/Clipper2 (the C++ continuation after the archive, BSL-1.0) ported to the vendored sources:
     intersection points rounded instead of truncated, evaluated from the segments' bottom ends, and sorted stably
     (`f774daf`); edges leaving a shared vertex ordered by direction (`ec5f2d4`); the recursion guard of `CheckSplitOwner`
     (`f97d65d`). Three of the five translated upstream tests fail on the vendored code before the port. Exact oracle, raw engine, 30 000
     pairs of random 3- to 24-gons on -2..2 and -4..4 at 2^20 (480 000 results, against master with the fixes above): 0 wrong
     before and after; 426 000 results change within the rounding, 300 509 closer to the exact area and 125 202 farther;
     results with a negative path 85 262 -> 84 343. Through the adapter (the campaign above): 0 wrong and now also 0
     structural failures of 160 000 (the two needle rings below no longer occur). Since the rounding changes which inputs reach
     the earlier fixes (item 5, #756), their tests were re-derived by a search for inputs where each fix changes the
     result; every ported and every earlier fix now has a test that fails without it (mutation check), except the recursion
     guard, whose cycle the C# code does not reach. `4a3bf64` is not ported (its clamp is not reached in C#;
     Clipper2Lib/README.md). Upstream's removal of the micro branch (`4da1564`) stays not adopted (owner 2026-11-13).
   - **Open (2026-11-15, area within the rounding; before the ports above):** 2 of those 160 000 results failed the structural
     check of the tests: needle rings narrower than a grid unit that the tree nests under a path they lie beside (a hole
     vertex outside its outer ring; Xor Positive of pair 5351 and Xor Negative of pair 869 of that campaign,
     `new Random(pair)`, 16-gons on -4..4 for even pairs and 24-gons on -2..2 for odd ones); with the ports they do not occur.
     At UTM coordinates with scale 1e-3 the rounding of the grid points back to doubles (an ulp of 5.7e6 was 2.6e5 grid
     units there) turned slivers into rings of zero or negative area in doubles (rotated lattice pairs: 2824 of 8000
     results). **Fixed 2026-11-15:** `ClipperFrame.ForBounds` keeps the grid no finer than the doubles of the coordinates
     (resolution max(2^(e - bits), 2^(E - 53)), origin on the grid), so the results map back exactly: 0 of 8000
     (`Clipper2FrameClampTests`). The near-degenerate check of the rounding of `f774daf` (rounding against the truncation
     before it, 96 000 results each on lattices scaled by 2^48·1e-3, 1.1·2^20 and 2^20) found it wrong in 10 and 13 cases
     where truncation was right, and right in 23 and 19 where truncation was wrong (0 and 0 on the 2^20 control): no
     regression, so no revert (coordinator 2026-11-15); about 0.15 % of those results are off for both, a limit of the integer
     engine on non-lattice inputs.
   - *Before the fix* (kept for the record) **Clipper2 2.0.0 itself (16 crashes; not reported upstream, owner decision 2026-11-11: the C# upstream is archived, see below):** `Clipper.Union` of two self-intersecting rings (NonZero) returns a region that
     neither input fills (inclusion-exclusion off by 10 percent, the winding of the union's flat paths is 1 where each input's is 0). No adapter code is
     involved (the flat paths of a raw `Clipper64.Execute` show it). Input (doubles, A then B):
     A = (0,0) (0.125,0) (0.125,0.125) (0,0.125) (0.5703125,0.5703125) (0.6953125,0.5703125) (0.125,0.125) (0,0.125);
     B = (0.33984375,0.08984375) (-0.58984375,-0.58984375) (0.22265625,0.21484375) (0.48828125,-0.02734375) (0.21484375,0.08984375) (0.78515625,0.66015625);
     `Clipper2Polygons.BooleanPaths(ClipType.Union, {A}, {B})`, probe point (0.25463542, 0.20286458).
     **Measured (2026-11-11), the class does not depend on `PrecisionBits` and needs exact coincidences, not grid size:**
     - The repro alone: consistent at `PrecisionBits` 24, 32, 36 and 44, inconsistent at 38 and 40 (the default): a coincidence of this one case.
     - Random pairs of self-intersecting rings (seeded, `A|B` against `A + B - A&B` on the flat Clipper2 paths; failures per 3000 pairs):

       | PrecisionBits | 24 | 32 | 36 | 38 | 40 | 44 | 48 |
       |---|---|---|---|---|---|---|---|
       | 8-gons, coordinates k/64 in [-1,1] | 2 | 1 | 1 | 1 | 1 | 2 | 1 |
       | 16-gons, coordinates k/64 in [-1,1] | 1 | 2 | 2 | 1 | 1 | 2 | 1 |

       The failing pairs are mostly the same at every precision (e.g. cases 459, 1700, 2038, 2354, 2877 of one 16-gon seed fail at all of 24 to 50).
       Lowering the default `PrecisionBits` does not avoid the class.
     - By coordinate step (16-gons, 6000 pairs, `PrecisionBits` 24 / 40): step 1/64: 3 / 4 failures; 1/1024, 1e-6 and 1e-9: 0 / 0. With generic
       coordinates (no vertex on another edge, no collinear overlap) no failure was seen.
     - The repro translated (dyadic or random) or scaled by 2^k still fails (200/200 translated, 154/200 scaled, `PrecisionBits` 40), perturbed by 1e-9 or
       1e-3 it never fails (0/200 each): it needs the exact degeneracy (vertices on edges, collinear overlaps), not a grid position.
     - Clipper2's documentation (angusj.com) could not be read from this environment (the host is not reachable). The C# source (`Clipper.Core.cs`) computes
       `CrossProduct` and `GetLineIntersectPt` in double ("typecast to double to avoid potential int overflow") and has exact 128-bit paths only for
       `ProductsAreEqual` / `CrossProductSign`; the source states no precision limit for self-touching input. Not verified against the 2.0.0 tag.
`ArgumentException` for coordinates above 1e70 is the documented contract: the target judges it (the normalized copy keeps the case's offset, so it is reached; accepted
input beyond 1e70 would be a finding).
The reducer's 2^40 scale check is judged only inside the Reducer's range (nonzero coordinates 2^-200 .. 2^150, QA.md 2.5a); two inputs with a vertex of magnitude 1e-235
beside others of 1 (the case's offset against its extent) gave a mesh that is not the scaled one: outside the range, no finding.

### Independent review of the second wave (2026-11-10) and what was done

Done in #577: options from raw bytes; the 2^16 cut-offs removed for the mesher (judged at any distance; classes gated) and replaced for Clipper2 by a
judgment for no crash / Success / finite; Offset and Simplify results checked for finite vertices (holes too) and orientation; the self-test contradictions reach
every branch of `CheckRemesh` and `CheckReduce` that can be reached (the validity branches cannot: DMesh3 cannot hold an invalid mesh) and
`ExpectFinding` checks the branch by its message; `random` writes the running input's hex first (`MESH_FUZZ_LAST`), stops at a hang and uses the 8 MB stack
of libFuzzer's main thread; `run.sh` also instruments `geometry3Sharp.Clipper2.dll` (and, before its 2.0, `Clipper2Lib.dll`); `MeshCommand.cs` and `TrianglePolyFormat.cs` are
no longer compiled. Not done: the oracle and the adapter of the mesher are not instrumented (the oracle judges, the mesher is `geometry3Sharp.dll`).

## T13 libFuzzer campaign (2026-11-11): 17 targets, 10 minutes each, 2 fork jobs

`run.sh <new-dir> libfuzzer-dotnet sharpfuzz dotnet 100000000 600 2` with `MESH_FUZZ_OPS=<target>`, one target per run, on the tree of master at #583
(the quality-mesh2 and clipper2 runs on the trees just before). Replay: `MESH_FUZZ_OPS=<target> dotnet MeshFuzzPilot.dll replay <file>`; the hex below is the
smallest artifact of each message class (write it with `python3 -c "open('x.bin','wb').write(bytes.fromhex('...'))"`). The campaign fixed nothing except the
Clipper2 result classification (#583, item 5 above).

| target | crashes | executions | classes (rank in the list below) |
|---|---|---|---|
| quality-mesh2 | 1 | 89 000 | rank 7 |
| clipper2 | 70 | 1 321 000 | item 5 above |
| alpha-wrap | 0 | 299 000 | none |
| remesher | 0 | 314 000 | none |
| reducer | 0 | 18 600 (slow: 7 exec/s) | none, weak evidence |
| partitioned-reducer | 17 | 13 600 | rank 6 |
| union, intersection, difference | 24, 12, 20 | 17 700, 17 400, 25 400 | rank 2 |
| robust-repair | 0 crashes, 6 slow inputs | 4 300 | rank 8 |
| robust-repair-soup | 1 crash, 1 timeout (the same throw after 146 s), 1 slow input | 2 300 | rank 3 |
| rounding-repair | 41 | 6 600 | rank 1 |
| tree-nearest | 997 | 1 626 000 | rank 5 |
| tree-ray | 0 | 950 000 | none |
| tree-inside | 1 | 325 000 | rank 5 |
| batch-queries | 0 | 2 300 (slow: 3 exec/s) | none, weak evidence |
| tree-winding | 0 | 3 685 000 | none |

Ranked (a wrong result that claims to be right first):

1. **MeshRoundingRepair: results that claim to be clean are not** (41 crashes; #513 (D1, head b26f016d) replayed: all 41 behave exactly as on master).
   **Update 2026-11-12:** the range check of #593 (merged 2026-11-11) covers this rank and rank 2; on master 0861e828 the seven hex inputs of
   ranks 1 and 2 below replay without a finding (same `MESH_FUZZ_OPS`, uninstrumented build). The other saved artifacts were not replayed here.
   - "the mesh is not valid after the rounding repair" (21), 8 bytes: `000000101e000105`.
   - "IsClean but N degenerate triangles (at the rounding's scale)" (20, N from 1 to 8), 4 bytes: `3f1e6040` (an open cube of edge 5e-293 and a tetrahedron of 3.6e-307).
2. **ExactMeshBoolean with `RoundingClean`: results that claim to be clean are not** (union 24, intersection 12, difference 20).
   - "RoundingClean but N degenerate triangles (at the rounding's scale)": union 32 bytes `0000000000000000000203000203fe03defc0000010000000000008500000302`; intersection 16 bytes `00000000000000000000000103fe0300`; difference 28 bytes `0001000000000107fefe0503030300feffffffffbfbf050000002d01`.
   - "RoundingClean but inside-out components" (intersection, 5 artifacts), 83 bytes: `000203fe030104030501070207040a020e030a0203fe030104030501050f0315040d0614041c0510071905230613081e062a0716092307ab4a123a00000000000102000000010403050107022e2e2e07040a02`.
   - "RoundingClean but self-intersections" (difference, 1), 139 bytes: `00fffffffffe0000000000000000000000000000000000000000000103fe030002030000000103fe03000203fe03fe04030200000000002c0505fe0000004b0000fe0000ffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffff00000000050000002c0505fe0000004b050505050505050505050505050505050505`.
3. **DualContouring.find_crossings throws on finite input** (robust-repair-soup, 2 artifacts): `DMeshAABBTree3.FindNearestHitTriangle: ray direction is not normalized`,
   an `AggregateException` from the parallel loop at `DualContouring.cs:1122`. The crash input (79 bytes): `000103fe03fe0004034848484848484848484848484848484848484848484848480000ffffffff000000000000abffff00000000000002fe03fe000000000000000000000000000002fe03fe000300`; the timeout input (51 bytes, 146 s before the same throw): `000103fe15001103fe03fe0000000000000000000000000000000100000000040d061403fe0614030000000000010000000004`.
   **Update 2026-11-12:** both inputs no longer reproduce on master 1f227db (replay in [QA20_STATUS.md](https://github.com/HarmenGrosseDeters/geometry3Sharp/blob/f30fc4b172493fbbe0a9ee4e6cbbd556a96aa0eb/docs/internal/design/QA20_STATUS.md) section 5), so no issue is opened.
4. **Clipper2 2.0.0 itself** (item 5, **fixed 2026-11-12** in the vendored sources of `geometry3Sharp.Clipper2`, see item 5): a Union of degenerate self-intersecting rings returned an area that neither input fills; independent of `PrecisionBits`;
   not reported upstream (owner 2026-11-11): AngusJohnson/Clipper2 was archived on 2026-10-28 and its C# port is no longer
   developed; Clipper2 continues as a C++ only library at PolyClipping/Clipper2 (maintainer Seth Hillibrand). The owner decided on
   2026-11-12 to vendor the C# sources and fix it ourselves ([platform.md](../../docs/internal/roadmap/platform.md#open)).
5. **AABB tree queries at tiny coordinates** (tree-nearest 997 crashes: the nearest triangle is not the nearest, e.g. at squared distance 4.5e-277 where the minimum is 0, or the brute force minimum is NaN;
   tree-inside 1: "2 crossings, brute force 0" at raw scale). Smallest tree-nearest, 20 bytes: `000503fe0700fe0000000000000000ffffffff05` (a cube of edge 2.4e-35 with a vertex at 7.6e-321 and one at -3.2e-173).
   Cause found and fixed in #586: not the tree but the point-triangle distance arithmetic (`a00`, `a11` and `det` leave the accurate range for tiny or sliver triangles). The "(raw scale)" messages with squared distance 4.5e-277 against minimum 0 are a false positive of the pilot (exact equality on the normalised copy); the raw tree answer is right. The tree-inside artifact (133 bytes): `000403fe030100080000ffffffff3f03fe03fe00010000000000000002000000000000000000000000010000800000000000ffffff3f03fe03fe0001000000000000000203fe03fe0203040000005400000000000000000300000000fe03fe0203040000000000000000000000020300000a0403ff240f0000000104030500000015000000`.
6. **PartitionedReducer: the result for the copy scaled by 2^k is not the scaled result** (17), 8 bytes: `0001f74800010348`.
   **Resolved in part, the rest is a limit of the arithmetic** (replay of the 17 saved artifacts on master with #595, #614: 12 pass, including the 8-byte one; 5 differ: `04782003` 99 bytes, `06c064ac` 149, `21a71a03` 162, `29bdf55d` 81, `cf702744` 100).
   - Not an oracle exactness problem: `MakeSetup` already drops an inexact copy, and the reducer runs on the power-of-two normalized mesh (box diagonal in [1, 2)), whose 2^40 copy is exact.
   - Common property of all 17 (passing and failing): a nonzero coordinate of 1e-170 to 1e-307 times the extent; the 5 that still differ have one at 1e-280 to 1e-290. Example `29bdf55d`: a tetrahedron of edge 2.4e-35 and a vertex at (1e-173, 5e-217, 1.3e-308) next to the origin; `04782003`: vertices on z = 7.6e-270 of a mesh of extent 2.4e-35 and one at (1.9e-260, 3.9e-312, 0).
   - Not the partition (`PartitionedReduction.round` is scale free: quantile cuts, a gap compare). The serial `Reducer` on the same subdivided mesh gives the scaled result at 2^40 in 3 of 4 probed cases while the partitioned result differs in size (8 against 24 triangles, 18 against 36); in `04782003` the serial `Reducer` differs too (25 against 5 triangles), so that case is a serial facet.
   - Measured range of the scale claim of the `Reducer` (a wobbly 10 x 10 grid, `ReduceToTriangleCount(40)`, unit size against the 2^k copy): bit for bit for k = -500 .. 900; for k <= -600 the same vertex positions but another triangle list (another collapse order, ties in the queue); for k = 1000 another topology (30 against 29 vertices).
   - Cause (hypothesis that fits the data): products and squares of components of 1e-170 and smaller leave the normal doubles in one copy and are subnormal or zero in the other (a component of 1e-172 squared is 1e-344, zero; in the 2^40 copy 1e-160 squared is 1e-320, subnormal and not zero), so the quadrics and the flip decisions differ. The frame of the quadrics (`quadricScale` from the median edge) cannot help: the tiny components are far below the median.
   - Pilot: the scale claim now has a domain (`HasTinyComponents`): a normal-size mesh with a nonzero coordinate or edge difference below 2^-200 is out (the quadric terms are products of up to four components, a squared area; 2^-200 to the 4th is 2^-800, inside the normal doubles in both copies; all 17 artifacts are below it, the failures start at 1e-280 = 2^-930). The other claims (valid, closed, compact, threads and runs bit for bit) are judged for those meshes as before. Regression: the self-test runs all 17 saved artifacts (as hex, 1.6 kB; the whole self-test takes 5 s) and two of them as meshes (`29bdf55d`, `04782003`) through the whole target.
   - **Open (b)**: per-triangle scale-safe arithmetic in `Reducer.tri_info` / `plane_quadric` (as `flip_edge_scale` does for the flip test, #614) would extend the range to meshes with such components. A library change; owner 2026-11-11: documented, on demand only (when a real input shows the case, or when scale-free results become a documented guarantee); listed in [alpha-wrap-and-repair.md](../../docs/internal/roadmap/alpha-wrap-and-repair.md).
7. **QualityMesh2: `Failed (RefinementLimit)` on a valid input** (1): the defect cap of the refinement loop (`steps > 64 * (limit + slots) + 100000`, "refinement did not settle within 296225 steps"),
   a livelock on a point 1e-286 of the extent away from the others (a cube projected to xy, MinAngle 25, SteinerLimit 1500), 144 bytes: `00020303fe03fe00dcf9ecf70000000000000000000000000000000000000000000010000000000000000000000000f8fffc00000000003100000000000000000000000000000102000000010403050107001007e7fadcf9ecf7e1f50000000000c2dcf90200000000000000000000000000000000000007040a020e030a050f031504e1f52aff13092307324a123a16`.
8. **MeshRobustRepair slow inputs** (robust-repair, 6; 2.7 to 10.8 s on this machine, over the 5 s target, no wrong result; **fixed** for #636: a small input's alpha wrap no longer goes finer than its own edge length, `MeshRobustRepair.SmallInputWrapTriangles`). The slowest, 62 bytes (10.8 s): `000103fe03fe00000000000000000000000000000011002000002c0000000000100000000000000000000000000002030203fe03000000000300002c0000`.
9. **`DMesh3.CheckValidity` reports a valid mesh as invalid from a vertex magnitude of about 1e154** (found while pinning the Reducer range, #595): `mesh/DMesh3_debug.cs:259-260` requires `v.LengthSquared` to be finite per vertex, which overflows for a vertex with all three components above about 7.7e153, or a single component above 1.34e154 (`sqrt(double.MaxValue)`). Repro: `new Sphere3Generator_NormalizedCube() { Radius = 1, EdgeVertices = 10 }.Generate().MakeDMesh()` with every vertex multiplied by 1e160: `CheckValidity(false, FailMode.ReturnOnly)` is false for the unreduced input (true at 1e150). Not a mesh-operation bug: the operations that work at these sizes (Reducer, since #595, up to 1e300) return meshes that this check then rejects, so tests of the range cannot use it above 1e150. **Fixed** by comparing the components (`CheckValidityRangeTests`; the lines were 259-260). The same `IsNaN/IsInfinity(v.LengthSquared)` pattern in `mesh/NTMesh3.cs`, `curve/DGraph3.cs` and `curve/DGraph2.cs` is **fixed** the same way (`NTMesh3ValidityRangeTests`, `DGraph3ValidityRangeTests`, `DGraph2ValidityRangeTests`); the two commented-out lines in `curve/DGraph.cs:586-587` are dead code and stay.
10. **The flip test of the edge collapse accepts a collapse when its normals overflow to NaN** (`MeshRefinerBase.edge_flip_metric`, found in the second review of #595): above an edge length of about 1e154 the cross products of the face normals overflow; a component that is infinite refuses the collapse, but inf - inf is NaN, `NaN <= tol` is false and the flip is accepted blindly. Refusing a NaN metric is safer, but two existing tests pin the reduction at those sizes: `RobustnessSweepRemainingTests.Reducer_ExtremeMidpointsRemainFinite` (1e308, 1.7e308) and `ReducerFoldOverOptionsTests.HugeCoordinates_NoReference_SameReductionAsWithoutTheCheck` (2^540); a change has to rescale the normals (the edges are the better input: the cross product of unit-sized edges) rather than refuse. **Fixed**: the edges of a triangle are scaled by one factor (the reciprocal of the longest component) outside [1e-70, 1e70] before the cross products, for the old and the new normal (`FlipTestHugeScaleTests`); the two pinning tests needed no change (the sphere still reduces at 1e308 and 2^540); the same scaling also removes the lower limit of #595 (a tiny sphere reduces down to 1e-300).

Not found in 10 minutes: alpha-wrap, remesher, tree-ray, tree-winding. reducer and batch-queries ran only 18 600 and 2 300 executions (7 and 3 per second): a longer run is needed before they count as clean.

## Third wave (QA 2.0 gap list, 2026-11-12): MarchingCubes, TerrainGreedyTIN, MeshMeshCut, MeshInsertPolygon, MeshTrimLoop

Smoke runs of `MeshFuzzPilot random` (no coverage guidance, uninstrumented), 2 500 to 4 000 inputs per target and seed, domains as in the README.
`marching-cubes` and `terrain-tin`: no finding in 15 000 inputs each (all four root modes; the 2^40 copy bit for bit). The first runs found
classes that were limits of the representation or of the target's input, now domains: a mesh farther than 2^16 extents from the origin (the TIN
nodes and the sphere of the trim collapse: `terrain-tin` covered 1.0054 of its rectangle, `trim-loop` ran 2 minutes and grew the area 800 times at a
sphere of radius 0.5 at 2.6e14), a hull polygon with a repeated vertex (`ConvexHull2` of nearly equal points), slivers along the inserted polygon's edge
(their centroid is on it), a cutting mesh of 1e-300 of the target's size, a target of area 1e-11.

Open, gated or outside the domain (none has a procedural reproduction inside the supported range yet). Status of 2026-11-15: items 1 and 4 have no gate any more (the
`mesh-cut` target skips components below 2^-200 and runs with `RefuseContact`; `trim-loop` is judged strictly: 5 000 strict inputs each, no exception); item 3 stays gated: it is the
documented TODO of the upstream polygon inserter (`MeshPolygonsInserter`, "could not find seed triangle!"), about 1 in 5 000 inputs, not a defect of this repository to fix here.
The `trim-loop` removed-side bound ("no vertex beyond 3 mean edges") is loose for coarse spheres at a cut far from the centre; the area-shrink and one-loop checks carry that target.
1. **`mesh-cut`: `DMeshAABBTree3.find_intersections: found quantity 0`** (an exception of `MeshMeshCut.Compute()`, `IntrTriangle3Triangle3.Test()` true and
   `Find()` true with `Quantity` 0). 177 of 3 000 random inputs when B may be smaller than 2^-16 of A (B of 1e-307 beside A), 4 of 4 000 with B in [2^-16, 2^20]
   (A with a corner at 1e-61 beside others at 1e18: a size disparity inside one mesh), none otherwise. `MESH_FUZZ_STRICT=1` reports it; the smallest of the
   four (replay with `MESH_FUZZ_STRICT=1 MESH_FUZZ_OPS=mesh-cut`, dump for the numbers) is `73a219d11972a490c422af60b2184bbcbbe61be3e17774276233fe16a6930083322144f0dee20269b9092bfb0ec223a65dfb5274e84a7cfc2df26ee6738de9`. A cheap fix would be to treat `Quantity` 0 as no intersection.
2. **`insert-polygon`: a hole close to the outer ring or with short edges.** With holes of arbitrary position 3 of 4 000 inputs gave `find_cut_paths: how did this
   possibly happen?!?`, an `ArgumentOutOfRangeException` at `MeshInsertPolygon.Insert()` (`insertion.Loops[0]` when the hole's insertion produced no loop), or
   `InteriorTriangles` that cover 0.1499 instead of 0.1426 (5 %) on a 3 by 3 grid. With the hole kept 1e-2 of the width from the ring and its edges at least 1e-3 of
   it, none in 4 000. The exceptions are the unchecked result of `insert.Apply()` for a hole; the class belongs to the hole's tolerance (`SpatialEpsilon`, absolute).
3. **`insert-polygon`: "could not find seed triangle!"** (documented in the code as a TODO, gated).
4. **`trim-loop`: `ArgumentOutOfRangeException` from `MeshTrimLoop.Trim()` (`loops[0]` of a mesh with no boundary loop left)**, only seen at 2.6e14 from the origin (out of
   the domain); the code returns false for more than one loop but not for none.
5. **`mesh-cut`: the snap tolerance is absolute (1e-5).** A target of area 4e-11 (a flat mesh of the size 1) lost 2 % of its area to the snap.

### libFuzzer campaigns of the third wave (2026-11-13, 3 workers, `-max_total_time` per target)

- **`marching-cubes`**: 55 minutes (about 3.4 million executions), no finding. The first minutes found a missing domain (a mesh beyond 2^16 extents
  from the origin: the bounds of the 2^40 copy overflow), now excluded in `RunMarchingCubes`.
- **`terrain-tin`**: 55 minutes, 1 045 artifacts, two library classes:
  - **#854** (145 of 150 sampled `crash-*`): the ear choice of `RemoveVertices` compared errors with an absolute 1e-12 (`TerrainGreedyTIN.cs:365` before #890), so
    the 2^40 copy differs from the scaled TIN; procedural reproduction in the issue (4 by 4 grid, plateau heights with 1e-14 noise), the mutation "no tolerance"
    removes it for 8 000 swept cases.
  - **#855** (the 27 `timeout-*`; one replayed): `Compute()` with `MaxError = 0` and a height of -2.87e-223 never ends and dies with out of memory
    (the default `MaxVertices` is `int.MaxValue`).
- **`terrain-tin`, second run on the fixed library** (#889 and #890 merged, 30 minutes): the class of #854 and #855 is gone; the artifacts left (19 at the time of writing) were all one class,
  `RemoveVertices` with a nonzero height or origin below 2^-200 (1e-171, 1e-241, 1e-286) beside heights of order 1: the squared error of an ear underflows in one of the two copies, so the
  2^40 copy chooses another ear. That is outside the range of QA.md 2.5a, so it is a domain of the scale claim now (nonzero values of the grid, origin, cell and MaxError between 2^-200 and
  2^150; every other claim is judged always). All 19 pass after the change.
- **`mesh-cut`**: stopped by the session limit after about 50 minutes, 105 artifacts: 47 "the area changed", 12 `update_from_split: unsortable vertex?`, most
  with a dynamic range of 1e-130 and below inside the case (outside the range). The in-range class is a cut mesh that touches the target (vertices exactly on a
  face plane): **#856** (the same case at 2^108 .. 2^120 gives 14, 14, ... , an exception at 2^113, then 20 triangles; no contact gives 12 at every scale).
  Decided by the owner (#856, merged as #867): contact is refused on request. The target now runs `MeshMeshCut` with `RefuseContact = true` and accepts
  `ContactDetected` (checked: the same status in both runs, the target unchanged), judging only the transversal cuts. Replay of the 105 artifacts against it:
  83 pass; the 22 left have a dynamic range of 1e-138 and below inside the case, or subnormal coordinates (below the range of QA.md 2.5a). 9 000 random inputs: no finding.
- **`insert-polygon`** (30 minutes): 1 947 artifacts, **untriaged** (triage is a separate step). 120 sampled: 71 "the interior triangles cover X, the polygon Y",
  25 `find_cut_paths: how did this possibly happen?!?`, 9 `ArgumentOutOfRangeException` (index), 9 "triangles are selected or not against the centroid
  test", 2 `ConvexHull2: vertex is not finite`, 1 area change. Of 400 classified by the ratio of the smallest to the largest nonzero coordinate, most are far outside the
  range (below 1e-130); the in-range ones (ratio above 1e-6) that were looked at have a thin outer polygon (a hull of width about 0.06 against a length of 0.65) with grid
  triangles whose centroid is within 1e-4 of the polygon's edge; they are likely the absolute tolerance of the insertion (`SpatialEpsilon`), not a new class.
- **`trim-loop`** (30 minutes, about 45 000 executions with coverage guidance): no finding.

## Exact Boolean 3.0 (#1038, 2026-11-17): five targets, two 8-hour campaigns

Targets `nary`, `determinism`, `reuse`, `open-antipodal`, `rounding-equivalence` (README, "Exact Boolean 3.0 targets"). Two libFuzzer campaigns, 8 hours each, 2 fork
jobs: `nary,determinism` (4 crashes, 44 slow units) and `reuse,open-antipodal,rounding-equivalence` (2 timeouts, 31 slow units). **No library defect.**
All 81 artifacts of the final campaigns replay clean with the corrected build and take under 10 s.

Every finding of the campaigns was a fault of the harness, each fixed with a regression test in `test_pilot.py` and checked by a mutation of the judgement:

- **Open operands judged by volume.** The volume is a contract of closed operands only (an open operand is a generalized winding number): `nary` and
  `rounding-equivalence` skip open operands.
- **SafeRounding drift.** The repair may move the surface by up to `RoundingMaxDisplacement` (1e-5 of the diagonal) and removes closed components thinner
  than that, so a chain (repairing each intermediate result) and the n-ary union (one repair) differ within that bound: `nary` runs without SafeRounding,
  `rounding-equivalence` allows 1e-4 of the cube of the diagonal and judges only a clean repair (`RoundingClean`).
- **Overflow of the shifted copy.** With a coordinate near `double.MaxValue` the diagonal overflows and the shifted third operand is not finite, which the
  boolean rightly refuses: `nary` skips it.
- **Cost of the open-input classification (class, not a defect).** Operands with 600 orders of magnitude between the coordinates make every filter fail; the
  classification of open inputs then runs on exact numbers, 6 to 7 s per operation on 24 and 10 triangles (50 200 exact plane tests). Below the 20 s
  threshold of CLAUDE.md, so no issue; `open-antipodal` skips the remaining operations of an input after 5 s (`B30OverBudget`).

Also checked by hand: 16 failed examples of the owner (`OpenInput` with `AllowOpenMeshes = false`) are inputs with a hole (4 and 196 unmatched edges); with the
default `AllowOpenMeshes = true` all succeed with a valid mesh. Differential runs against Manifold (local only, nothing committed) and thread-count
determinism on 100 Thingi10K pairs are in the issue comments of #1038. Mutation: the families join the filter of shard `boolean-1` (a local run on the pre-merge code scored 57.71 % against the break threshold 51 with 151 survivors; that result file is not committed, it would not match the merged config: the shard runs nightly on master, and its survivors are tasks of the next PR of that area).

## Judgement notes

- **The tree and the brute force use different distance code.** `DMeshAABBTree3.FindNearestTriangle` computes the distance of a triangle with
  `DistPoint3Triangle3`, the pilot's brute force with the inline copy in `MeshQueries.TriDistanceSqr`. Both are legitimate and differ by rounding
  (about one ulp, or 1e-17 where the minimum is 0 on a mesh of scale 1). Unifying them would change the bits of `TriDistanceSqr` results for no gain in
  correctness, so the pilot compares up to `4 * eps * (meshDiagonal^2 + distance)` (`NearestTolerance`): an absolute 1e-17 against 0 passes only
  relative to the mesh scale. Measured on the 997 `tree-nearest` artifacts of the T13 campaign: 99 reports before, 0 after; a mutant that returns
  the wrong triangle is still caught (43 of the first 60 artifacts at k = 4; the rest have one triangle or equally near ones).
