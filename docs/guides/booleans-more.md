# Booleans: provenance, materials, pieces, sums and gradients

What else builds on the exact arrangement.

[Back to the boolean tasks](booleans-and-imprint.md).

---

## Face Provenance, Triangle Groups & Attribute Transfer

Both `ExactMeshBoolean` and `SolidBooleanPipeline` keep triangle groups and face provenance off by default (bit-identical output and zero overhead). Enable them opt-in when CAD face IDs, material tags, or rendering attributes must survive booleans:

- **`PreserveTriangleGroups = true`** (and optional per-input `GroupOffsets`): enables `DMesh3.TriangleGroups` on `Result`, preserving each supporting face's input group ID (plus `GroupOffsets[meshIndex]` when set; `0` for ungrouped inputs). Both coplanar region clipping (`ExactMeshArrangement`) and `ExactPlanarSimplify` keep boundaries between different output groups intact.

  On `SolidBooleanPipeline`, group boundary edges are pinned via `MeshConstraints` during optional reduction (note: `Reducer` does not combine `PairCoincidentVertices` with `MeshConstraints`, so `PairCoincidentVertices` is disabled whenever group boundary edges exist).
- **Coplanar overlap of same-orientation faces:** where two inputs cover the same plane with the same orientation, the output has one face there and it takes the group (and provenance) of the lowest input index, with `SafeRounding` on or off, in any translated or scaled frame; `ExactMeshPartition` follows the same rule for its sheet provenance. A triangle that `SafeRounding` edited takes the lowest input among the source triangles within the rounding drift of the nearest one. After a rotation the planes are no longer exactly coplanar and no tie exists.
- **`TrackFaceProvenance = true`**: populates `ResultProvenance` (`TriangleProvenance[]`, indexed by output triangle ID, with `MeshIndex`, `SourceTriangle`, and `Reversed`).

  `ExactPlanarSimplify` keeps each input triangle in its own simplification group so every output triangle's vertices lie on its cited source triangle (up to rounding drift), and triangles locally edited by `SafeRounding` are re-derived to their nearest consistently oriented pre-rounding source triangle.

  On `SolidBooleanPipeline`, `MeshIndex` maps back to the caller's `Inputs` order; `ResultProvenance` is `null` if reduction runs.
- **`TriangleProvenance.None` on `SolidBooleanPipeline`:** triangles of an input that required repair (which remeshes its copy), and of the strip that `SheetExtension` adds. `Reversed` is about the triangle as the caller passed it.
- **`TrackSources = true`** (experimental: `ExactMeshBoolean`, `SolidBooleanPipeline`, `SolidPlaneCut`): fills `Sources`, a `SourceMap` with the input triangles of each result triangle. The result is the same mesh as without it, unlike with `TrackFaceProvenance`, which gives more triangles where flat regions would merge across input triangles. A merged triangle lists every input triangle it shares area with, however little.
- **What a `SourceKind` says:** `On` lies on the union of the listed triangles within `Sources.Tolerance`. Where `SafeRounding` replaced triangles, one that no single input triangle holds within the rounding bound is `Carried` (the nearest is listed, no distance claimed) or `Unknown`. Example: [SourceMapExample.cs](../examples/SourceMapExample.cs).
- **Other operations** (hole fills, repairs, `MeshPlaneCut`, removed or appended parts, compact copies): make a `SourceTracker(mesh, ...)` before, then `Trace(result, newTriangles)`. It matches by position: `On` where one input triangle holds the triangle or part, else `Unknown`; pass the fill's ids to have them `New`. After `MeshAutoRepair` or `MeshRobustRepair`, trace the repair's `Mesh`: a rebuilt surface is mostly `Unknown`. So are triangles that `Reducer` or `Remesher` move off the input.
- **Chains:** `later.Compose(map1, map2)` speaks of the first inputs, where `map1` is the map of the mesh that was input 0 of the later step (`SourceMap.Identity(mesh, i)` for a first input). `SolidPlaneCut` fills `KeptSources` and `RemovedSources`; its cut face is `New`.
- **Sources on `SolidBooleanPipeline`:** they name the triangles of `Inputs` as passed, also after snapping or repair. A triangle that reduction or contact separation changed is `On` only if one input triangle holds it, else `Carried`. A repair's fill or moved triangles are `Unknown`, as is every triangle of a batched union.
- **`MeshAttributeTransfer`**: evaluates or transfers vertex UVs, normals (flipped when `Reversed` is true), and colors using local-frame barycentric coordinates shifted to each source triangle's first corner and scaled by exact powers of two (avoiding catastrophic cancellation at UTM coordinates and extreme scales).

  Set `AttributeTransferOptions.SplitAttributeSeams = true` to split shared vertices along UV, normal, color, or triangle-group seams at identical 3D positions so attributes do not bleed across sharp creases or material interfaces; because splitting duplicates vertices along seams, it opens seam edges (and can create bowtie vertices at multi-seam corners) and should be run as a rendering/export post-pass rather than before further solid booleans.

- **Example:** [BooleanAttributeTransferExample.cs](../examples/BooleanAttributeTransferExample.cs): a difference with group offsets and provenance, then `MeshAttributeTransfer.Transfer` with seam splitting. The overloads with `out int refusedCorners` (`Transfer`, `ApplyCornerAttributes`) report the corners that `DMesh3.SetTriangle` refused to move to their split vertex (such a corner keeps the original vertex and so the attributes of the first cluster); it is 0 on a valid manifold mesh.

## Exact Multi-Material Partition (`ExactMeshPartition`)

**Known limit:** where faces of two solids lie in one plane, a material can touch itself along an edge that the rounding made, and the result still says `RoundingClean`. About 50 of 28,000 generated scenes had one, none of 335 real scenes. Where this matters, move one solid slightly so that no faces share a plane ([#4397](https://github.com/HarmenGrosseDeters/geometry3Sharp/issues/4397)).

- **Namespace & class:** `g3.ExactMeshPartition` (with `g3.PartitionMaterialRule`, `g3.PartitionStatus`, `g3.MaterialVolumeInterval`, `g3.MaterialInterface`, `g3.SharedThreeWitness`)
- **Input / mutability:** Read-only `IReadOnlyList<DMesh3>` of closed solid meshes; outputs a conformal shared-vertex non-manifold complex (`Complex` as `NTMesh3`), per-triangle `InterfaceMaterials` (`(BackMaterial, FrontMaterial)` with `BackMaterial > FrontMaterial >= 0`), certified outward-rounded exact unrounded per-material volume intervals (`ExactMaterialVolumes`), and closed 2-manifold per-material `DMesh3` extractions via `ExtractMaterial(int materialId)`.
- **Example:** [ExactMeshPartitionExample.cs](../examples/ExactMeshPartitionExample.cs)
- **Design & proof note:** [EXACT_MESH_PARTITION.md](../internal/design/EXACT_MESH_PARTITION.md), [EXACT_PARTITION_COUPLED_ROUNDING.md](../internal/design/EXACT_PARTITION_COUPLED_ROUNDING.md)

`ExactMeshPartition` evaluates all $N$ closed inputs in a **single** `ExactMeshArrangement` and classifies every 3D cell once using patch-level cell-graph DFS, avoiding the non-conformal gaps and intermediate rounding drift of chained pairwise booleans.

- **Material rules (`Rule`):**
  - `LowestIndexWins` *(default)*: smallest 1-based input index with `w[i] > 0` (`0` = void when all `w[i] <= 0`).
  - `HighestIndexWins`: largest 1-based input index with `w[i] > 0`.
  - `ExactOccupancyMask`: assigns deterministic lexicographic IDs `1..K` to every distinct non-empty boolean occupancy tuple `(w[0] > 0, ..., w[N-1] > 0)`, recorded in `OccupancyMaskOfMaterial`.
  - `Custom`: evaluates caller-supplied `Func<int[], int> MaterialOf` (validated upfront to return `0` on the all-zero winding vector and `>= 0` on every cell).
- **Sheet-Decomposed Coupled Rounding (Policy R2), exact orientation audit & thin-cell absorption:**
  - Each distinct `(BackMaterial, FrontMaterial)` interface sheet is simplified independently (`ExactPlanarSimplify`, preserving all junction curves and optional `TrackFaceProvenance`).

    It is then rounded per `(sheet, component)` with junction/seam vertices pinned (`MeshRoundingRepair` with `FixedHard = true`, `SharedPositionsTouch = true`, relative drift aligned to that connected component's `compDiag`).

    The result is audited globally with `TriangleBoxTree` + `ExactTriangleIntersection` **plus an exact post-rounding orientation audit** (`ExactPredicates.VolumeSign` + `ExactRayTriangle` nesting parity per material shell so inverted or zero-volume rounded cells are never reported clean).

    Multi-sheet junctions are repaired via coupled 26-direction power-of-two seam-vertex moves and coupled short-edge collapses (enforcing the per-component hard cap `max(RoundingMaxDisplacement * compDiag, 256 * ulp(compMaxAbs))` via exact intervals so unrelated disjoint components never alter each other's rounded vertices).
  - **Supported coordinate range (`SafeRounding = true`):** Stage 1 (`MeshRoundingRepair`) supports coordinates in `[2^-200, 2^200]`. Outside this range Stage 1 does not run, `RoundingClean` is set to `false`, and `StrictRounding = true` refuses with `PartitionStatus.RoundingNotClean`. When `SafeRounding = false`, Stage 1 and its range gate are skipped while the exact global and orientation audits still run on the raw rounded vertices.
  - **Diagnostics & counted Policy R2 work cap:** `PhaseMilliseconds` reports rounding phase wall times (`stage1`, `audit`, `policy_r2`, `absorption`, and `coupled_escalation` and `tiny_spots` when they run) alongside the arrangement and classification phases; `Counts` reports `partition_r2_candidates` and `partition_r2_work_cap_hits`. Set `MaxRoundingCandidatesPerVertex > 0` for an optional deterministic counted cap on Policy R2 candidate evaluations per defect vertex per pass (`0` = unlimited, default).
  - When rounding collapses a sub-resolution cell so two distinct sheets share the exact same 3 vertices (`shared = 3`), inverts a thin rounded shell, or (with `SafeRounding = true`) leaves degenerate/crossing triangles on a bounding sheet, `AbsorbThinCells = true` *(default)* absorbs that bounded positive-volume cell into a deterministic adjacent material **only** when its certified exact unrounded thickness (`2 * |V_exact| / A_exact`, with `V_exact` summed in exact `BigInteger` rationals) is `<= 4 * ulp(cellMaxAbs)`.
  - Absorption records each absorbed cell ID in `AbsorbedCells`, recomputes `ExactMaterialVolumes`, and re-runs rounding. Because every `<= 4 * ulp(cellMaxAbs)` cell follows the sub-resolution rule, absorption can remove an entire thin input material (even leaving an empty partition if all materials are absorbed into void) or fill a thin enclosed cavity.

    Real layers thicker than `4 * ulp(cellMaxAbs)` are never silently absorbed; `SafeRounding = false` skips degenerate/crossing defect-sheet absorption; unresolvable `shared = 3` faces are reported with 3D coordinates and sheet keys in `SharedThreeWitnesses`.
  - **Cavities that `ExtractMaterial` cannot give cleanly (#2203):** the orientation audit also treats a correctly nested cavity shell as a defect when `NotCleanReason`'s own nesting test cannot see it nested (a void thinner than the ulp of its coordinates, reported as "inside-out components"). The material filling it is a candidate for thin-cell absorption; otherwise `RoundingClean` is false (`RoundingNotClean` under `StrictRounding`).
    - A cavity that touches its encloser at a vertex is valid exact output, like a pinch (#2205): with `AbsorbThinCells` a thin one is absorbed when the result is otherwise clean (if the rounding after that is not clean, the clean result from before is returned); otherwise it stays and `RoundingClean` is unchanged.
    - Known gap: the nesting test runs in floating point, so a cavity whose samples all lie within the rounding of its encloser's surface may not be seen nested, and is not caught.
    - A material that touches itself along an edge is tested on a copy separated there, as `ExtractMaterial` gives it.
  - **Pinches that the rounding makes (#2205):** a pinch is a vertex where a material's triangles form more than one fan (two of its cells, or one cell with itself, meeting at a vertex or along an edge).

    The pinch is exact when one vertex of the exact complex (the vertex itself, or one the rounding merged into it) gives each rounded fan its own exact fan: the rounded fan has a vertex id that only that exact fan has there (ids mapped to the survivors of merges), and none that only another one has, or it has the same vertices as an exact fan (cells that meet along several edges there).

    In the last step below, a fan with a vertex that lies on one cell alone also comes from that cell's only fan there. Otherwise the rounding or its repair made the contact, a defect like the voids of #2203.
    - The materials at that vertex are candidates for thin-cell absorption, and the coupled escalation can remove the pinch; otherwise `RoundingClean` is false (`RoundingNotClean` under `StrictRounding`), and `Counts["partition_rounding_pinches"]` gives the number of such vertices.
    - The exact complex is paired at non-manifold edges by the radial order of its exact points. With `SafeRounding = false` the complex is the exact one, so there is nothing to compare. Fans from two exact vertices that the rounding merged count as a contact the rounding made.
  - **Complex-aware coupled escalation (`EnableCoupledEscalation = true`, default):** Runs only when the baseline Policy R2 pass (plus optional thin-cell absorption) is not `RoundingClean` and `SafeRounding = true`, using complex-aware edge collapses, 1-vertex/2-vertex discrete moves, swept-tetrahedron anti-tunneling, and exact shell-volume/nesting certification. Baseline outputs are replaced only with a certified clean result; set `EnableCoupledEscalation = false` to disable escalation (and the last step below) and recover the baseline-only output bit-for-bit.
  - **Last step for flat layers and tiny places:** runs if the escalation did not give a clean result either. Faces of different inputs in one plane (two rotated boxes that touch) leave layers thinner than the last digit, which the rounding makes flat or cuts off, and places where many walls meet within the displacement bound.
    - A flat part that the rounding parted from its material goes to a neighbour, if it is at most 4 ulp thick on average at the exact places of its vertices. No vertex moves for it.
    - A tiny place is drawn together into one of its vertices. Both stay within the displacement bound of every vertex.
    - If that does not make the result clean, more steps are tried from the start: edges of walls that cross are flipped, a side is led through a corner that lies on it, a contact that the rounding made is taken apart, and a cell that was turned over goes back. A wall moves by the displacement bound at most.
    - These steps also run for a clean result in which a material touches itself along a side that the exact partition does not have: a slit thinner than the last digit that the rounding closed. If they do not open it, the result stays clean with this contact. That happens where faces of two solids lie in one plane. A result of the coupled escalation is not checked for such a side.
    - A cell that only stays in the way because it is thinner than 4 ulp goes to `AbsorbThinCells` and its list (`AbsorbedCells`), and the rounding runs once more.
    - A result is taken only if every cell and every hollow of the exact partition is still there, as a cell of its own with at least half of its wall area (a cell that goes as a whole is for `AbsorbThinCells` and its list). Less than a quarter of a cell's walls may go to another cell. A layer thinner than the displacement bound can still lose a part or change its volume, as in the rounding before; `ExactMaterialVolumes` has the exact volumes.
    - The search for tiny places is limited by the number of triangle pairs it compares, so a place with hundreds of defects and no cure stays marked. The audits between the rounds are not limited; they take about as long as those of the rounding before. Cancellation is read between them; the status is then `Cancelled`, also where the rounding before was clean.
    - Only a result that passes all audits is taken; every other result stays as it is, bit for bit. `Counts["partition_spot_steps"]` and `Counts["partition_filled_pieces"]` say how often it acted, `PhaseMilliseconds["tiny_spots"]` how long it took.
- **Status contract & `StrictRounding` warning:**
  - **Warning:** `StrictRounding` defaults to `false` (matching `ExactMeshBoolean`). In non-strict mode, `Compute()` can return `true` (`PartitionStatus.Success`) with `RoundingClean == false` when degeneracies, crossings, inverted shells, out-of-range coordinates, or unabsorbed `shared = 3` faces remain. Callers requiring certified clean output should either set `StrictRounding = true` or check `RoundingClean`.
  - Status values:
    - `NotComputed` (initial), `Success`
    - `InvalidInput` (null/empty `Inputs`, null mesh, non-finite vertex, invalid `Rule` / `MaxPieces` / `RoundingMaxDisplacement`, missing or invalid `MaterialOf` / `MaterialOf(zeros) != 0` / negative return)
    - `OpenInput` (any input mesh is not closed)
    - `InconsistentOrientation` (`OrientationModes.Refuse` flipped triangles or `ByNesting` negative-volume non-embedded component)
    - `SelfIntersectingInconsistent` (`ByNesting` self-intersecting inconsistent shells)
    - `BudgetExceeded` (`MaxPieces > 0` exceeded)
    - `RoundingNotClean` (`StrictRounding = true` with remaining rounding defects, inverted shells, or out-of-range coordinates; `Complex = null`, `SharedThreeWitnesses` populated)
    - `Cancelled` (`Cancellation` requested)
- **How often it works on real models:** in random scenes of 2 to 24 closed solids (files of up to 100,000 triangles) that no rule was tuned on (2026-12-28), the result is clean and right in 97 % of 438 scenes from Thingi10K, 92 % of 272 from web models (Objaverse, CC BY and CC0) and 94 % of 81 from parts of the FreeCAD library (CC BY 3.0). The others were reported as not clean, ran out of time, or hit a fault of the test program; none was wrong and reported as clean. The class stays experimental until more of the hard inputs come out clean.
  - The hardest inputs are files of many parts that nearly coincide: with 24 such parts from web models, about half of the results are clean. Inputs that do not cross themselves do better than ones that do.
  - In a quarter of the scenes, inputs that were meant to meet do not. Without those scenes the rate for web models is about 89 %.
  - Half of the results took less than 0.7 s, and one in ten more than 2 to 5 s, depending on the source. Where the rounding has much to repair it can take minutes, so set `Cancellation` for models that you do not know.
  - The scenes and the judge are in [benchmarks/PartitionRealData](../../benchmarks/PartitionRealData/README.md).
- **Inputs that are partly inside out (`InsideOutVolumes`):** a region that an input goes round the wrong way (winding number below 0) counts as outside of that input, so a part that is inside out is not in the result, nor is a hollow where it sticks out of its solid (with `Rule = Custom`, `MaterialOf` gets the negative number and can give it a material). `Status` is `Success` all the same.

  `InsideOutVolumes` names these inputs (index in `Inputs`) with the exact volume of such regions, summed where the winding number is below 0, once each. It is empty if there are none; a hollow inside its solid is none.
  - Compare the volume with that of the input: files that cross themselves often have small folds of this kind, a part stored inside out has its whole volume there. Where such a part overlaps one of the same input that is the right way round, the two cancel out: the overlap is missing in the result and does not count here, for it cannot be told from a hollow.
  - To turn such parts, set `Orientation = ByNesting` (for inputs whose parts neither cross nor touch at a face; a part inside another one then counts as a hollow, whichever way it faced, and nothing is named), or repair the input before (`MeshRobustRepair`, [Repair and Wrapping](repair-and-wrapping.md)).
- **Conformal extraction (`ExtractMaterial(int materialId)`):** Copies bit-identical coordinates from `Complex`, reversing triangles where `FrontMaterial == materialId`, and deterministically splits any same-material non-manifold self-contact edges (via exact `Orient3d` radial pairing and midpoint splitting when both ends reconnect) and pinch vertices so every extracted material is closed and 2-manifold.
  - Two cells of one material that touch at a vertex or an edge (a pinch), and a cavity that touches its encloser at a vertex or along an edge, stay touching: the extracted mesh has vertices of equal position there, which `NotCleanReason` reports as "self-intersections" although every component alone is clean.

    Both are valid output when the exact partition has them (#2205); a caller that needs a manifold mesh separates the contact, for example with the self-contact separation of `SolidBooleanPipeline`. A pinch at a vertex that the rounding made is never returned with `RoundingClean` (above); one along a side only can be (#4397).
- **Walls between materials:** `Interfaces()` lists every pair of materials with a common wall once, with its area and number of triangles; `Other == 0` is the outside. The areas are those of the rounded `Complex`. `NeighborsOf(id)` gives the materials next to one (contact only along an edge or at a corner does not count), and for 0 those next to the outside.
  - `ExtractInterface(a, b)` gives the wall as a mesh with normals from `a` to `b`, with the triangles of `Complex`. It is open where the wall ends at a third material. Where the wall touches itself along an edge it is separated, if necessary by splitting its triangles at the middle of that edge.
- **Saving all materials in one file:** `new MaterialComplex(p.Complex, p.InterfaceMaterials)` holds the walls with the materials on both sides, and `MaterialComplexIO` writes it to a PLY file and reads it back ([File Formats](file-formats.md#several-materials-in-one-file-materialcomplexio)). `MaterialComplex` answers `ExtractMaterial`, `ExtractInterface`, `Interfaces` and `NeighborsOf` as the partition does.

## Breaking a solid into pieces (`SolidFracture`)

- **What it does:** breaks a closed solid into one piece per seed: the part of the solid nearer to that seed than to any other (its Voronoi cell). A cell that cuts the solid in several parts gives several pieces.
- **Fit:** pieces do not overlap and leave no gap. Two neighbouring pieces have the same triangles, reversed, on their common surface, bit for bit. Coordinates are rounded to `double` by `ExactMeshPartition`, which moves a vertex by at most its `RoundingMaxDisplacement` (`1e-5` of the diagonal).
- **Seeds:** any points you give, up to `1e6` diagonals from the centre of the solid. `SolidFracture.RandomSeeds` spreads them evenly, `SolidFracture.ImpactSeeds` puts many near a point, so the pieces are small where the solid was hit. Both give the same seeds on every platform.
- **Small pieces:** a piece below `MinPieceFraction` (default `0.01`) of the mean piece volume is joined with its largest neighbour. `0` keeps every piece.
- **Rough break faces:** `Roughness` (default `0`, flat) makes the new surfaces uneven, like broken stone. `RoughnessSize` sets the size of the bumps and `RoughnessSeed` picks them. Both pieces at a face still have the same triangles, and the surface of the solid and the borders of its triangle groups stay where they were. The outline of a break gets jagged where the surface is flat. Thin parts stay flatter, and so do places where rough faces would cross. Half the bump size gives about four times the triangles and takes about as much longer, so keep `RoughnessSize` near `0.2`.
- **Materials:** the new surfaces get the triangle group `InteriorGroupID`; the solid's surface keeps its groups. `Contacts` lists the pieces that share a surface, with its area.
- **Refusals:** an open solid gives `OpenInput`; a repeated or non-finite seed gives `InvalidInput`; a solid with an inside-out part gives `InvalidInput`.
- **Retry:** if the pieces would not be clean, eg where a cut only touches a cavity, `Compute()` tries again with every seed moved by up to `1e-7` of the diagonal per axis and sets `SeedsMoved`. Seeds close to each other for their distance from the solid move less, and all cells are shifted together instead, so no cut lands in another place. If that does not help either, the status is `PartitionFailed` and there are no pieces.
- **Seeds on a circle:** the cells then meet on one line. Where cell corners lie on cell edges they are joined before the split, so such seeds are used as given. Seeds only close to a circle can be moved as above, and some give `PartitionFailed`.
- **Example:** [SolidFractureExample.cs](../examples/SolidFractureExample.cs); design: [SOLID_FRACTURE.md](../internal/design/SOLID_FRACTURE.md).

## Tolerance-Band / Interval-Solid Booleans (`ToleranceBandBoolean`)

- **Namespace & classes:** `g3.ToleranceBandBoolean`, `g3.ToleranceSolid`, `g3.ToleranceBooleanExpr`, `g3.ToleranceEvaluationMode`, `g3.ToleranceBandStatus`
- **Example:** [ToleranceBandBooleanExample.cs](../examples/ToleranceBandBooleanExample.cs)
- **Design & benchmarks:** [TOLERANCE_BAND_BOOLEAN.md](../internal/design/TOLERANCE_BAND_BOOLEAN.md)
- **What it does:** Evaluates an arbitrary boolean expression over $N$ interval solids $[S_i^-, S_i^+]$ ($S_i^- \subseteq S_i^+$, caller-supplied envelopes, exact datums, or padded `MeshMiteredOffset` surface-profile envelopes via `ToleranceSolid.FromNominal` / `TryBuildMiteredEnvelopes`, padded by the exact dyadic factor $9/8 = 1.125$ so two $0.05\,d_{\text{pad}}$ safe-rounding passes consume at most $0.1125\,\tau$, leaving $0.0125\,\tau$ empirical headroom for plane-intersection error) in a single `ExactMeshPartition`.

  Exact set containment ($C \subseteq F(S) \subseteq P$) and outward-rounded volume enclosures (`CertainVolume`, `UncertainVolume`, `PossibleVolume`, `VolumeInterval`) hold for the **exact unrounded arrangement cells**.

  The extracted meshes (`CertainMesh`, `UncertainBandMesh`, `PossibleMesh`) are rounded to `double` within `MaxRoundingBound` (bounded by `RoundingMaxDisplacement`, default `1e-5 * diag`) and are guaranteed closed and 2-manifold when `RoundingClean == true` (with default `StrictRounding = false`, `Status` can be `Success` even when `RoundingClean == false`).
- **Evaluation modes & work bounds:** AST traversal (`EvalConcrete`, `EvalKleene`, reference collection, and walk-size validation) is strictly iterative (stack-overflow free on deep chains up to the `1,000,000`-node walk-size limit, beyond which `Compute` returns `InvalidInput`).

  Default `Supervaluation` memoizes by the 3-valued cell state vector, short-circuits whenever Kleene $K_3$ is already definite, probes extreme assignments first, and enforces per-cell (`MaxSupervaluationUncertainInputs`, default `10`, range `[0, 20]`), supervaluation evaluation-count (`MaxSupervaluationEvaluations`, default `1,000,000`; `0` removes only the evaluation-count cap), and finite total AST node-visit (`MaxTotalExpressionNodeVisits`, default `50,000,000`, must be `>= 1`; half is reserved for supervaluation before Kleene fallback) budgets.

  Plain unions of $N$ disjoint toleranced solids cost roughly $8N^2$ visits, so the default `50,000,000` refuses unions above roughly `2,500` toleranced inputs; raise `MaxTotalExpressionNodeVisits` when larger unions are needed.

  Reaching the supervaluation cap falls back soundly to `Kleene3`—which can widen the uncertainty band (for example, an always-false expression such as `x XOR x` widens to its Kleene envelope instead of zero volume) while keeping $C \subseteq F(S) \subseteq P$—and reaching `MaxTotalExpressionNodeVisits` during definite or Kleene evaluation aborts cleanly with `BudgetExceeded`.

  Each `Custom` predicate call receives a defensive copy of all input states, so both the copy cost and the predicate's own runtime scale with the input count and are the caller's responsibility.
- **Scope & limits:** Exact for independent surface-profile tolerances ($\pm\tau$ normal to the boundary; `SafeRounding = true` required for verified `FromNominal` ±τ distance bounds).

  For rigid-body $L_\infty$ per-axis shifts $|\delta_x|, |\delta_y|, |\delta_z| \le \tau$ on oblique/curved surfaces, inflate envelopes by $\sqrt{3}\,\tau$ in 3D ($\sqrt{2}\,\tau$ in 2D); volume uncertainty is conservatively overestimated for pure rigid shifts. `AbsorbThinCells` defaults to `false` so sub-4-ulp absorption never relaxes containment or volume bounds.

  Inside-out closed inputs are refused with `InconsistentOrientation` under default `Orientation = Refuse`, and envelope violations ($S_i^- \not\subseteq S_i^+$) fail with `EnvelopeViolation` when `VerifyEnvelopeContainment = true` (or classify violating cells conservatively as `Uncertain` when `false`).

## Exact 3D Minkowski Sum (`ExactMeshMinkowskiSum`)

- **Namespace & class:** `g3.ExactMeshMinkowskiSum` (`ExactMeshMinkowskiSum.MinkowskiStatus`, `ExactMeshMinkowskiSum.ExecutionPaths`, `ExactMeshMinkowskiSum.UnionModes`)
- **Purpose:** Computes exact 3D Minkowski sums $A \oplus B$ for closed, outward-oriented polyhedra on a shared power-of-two exact integer grid, using `ConvexHull3.ComputeExactGrid` for convex operands and one convex hull per convex piece of the boundary plus `ExactMeshBoolean` for general-closed ⊕ convex pairs (swapped automatically by commutativity).
- **Volumes & guarantees:** Exposes pre-rounding exact rational volume (`ExactVolume`, `ExactVolumeNumerator`/`ExactVolumeDenominator`) separately from post-rounding mesh volume (`RoundedVolume`, `RoundedVolumeNumerator`/`RoundedVolumeDenominator`), plus `HasSingleExactVolume`, `MaxRoundingDrift`, and `SafeRounding`/`StrictRounding`. Refuses neither-convex inputs with `NonConvexOperands` and exceeded budgets with `BudgetExceeded`.
- **Cost of the exact fraction:** the fraction is reduced when it is first read, and for a large sum of turned operands that takes longer than the sum (half a minute for 74,000 triangles). `ExactVolume` is ready at once, correctly rounded as before.
- **Parts that are inside out:** a closed part that faces inward beside others is turned on a copy (`TurnInsideOutParts`, default `true`; `TurnedInputA` and `TurnedInputB` count the parts). The walls of hollow spaces stay. An operand that is inside out as a whole is refused with `InconsistentOrientation`. So is a sum with a hollow in such a part that could not be turned, because it is not clear what it is; where the part is smaller than the tool the sum fills it, and is returned. Walls of hollow spaces that overlap or lie in each other are swept too, so the sum has thin walls there.
- **Work & time limits:** Path 2b runtime is driven by cumulative union arrangement work, not patch count (`MaxPatchHulls`). Default `MaxArrangementPieces = 4000000` is a deterministic **work budget** across all union calls except a repeated last one (`0` = unlimited), **not** a 20 s wall-clock time bound (a sum just below the limits takes up to about 30 s on 4 cores and over 2 GB of memory). Pass `Cancellation` (`CancellationToken`) for strict wall-clock limits.
- **Clean means that the sum does not touch itself:** Rounding can bring two corners of the surface to one position. The union alone would accept that (`ExactMeshBoolean.RoundingClean`); the sum moves the corners apart within `RoundingMaxDisplacement` (`Counts["contacts_separated"] == 1`), or `RoundingClean` is false. A place where the exact sum touches itself is treated the same way.
- **Strict rounding:** `StrictRounding` judges the sum, not the unions on the way to it. If one of those lost a part that is not a sliver, the sum is not clean.
- **Rounding defects:** If the rounded result is not clean, the sum is computed once more from smaller pieces with its own work budget, and that result is returned if it is clean (`Counts["single_patch_retry"] == 1`). Such a case takes at least twice as long; `SafeRounding = false` turns it off.
- **Example:** [MinkowskiSumExample.cs](../examples/MinkowskiSumExample.cs)
- **Further reading:** [EXACT_MINKOWSKI_SUM.md](../internal/design/EXACT_MINKOWSKI_SUM.md)

## Volume Gradient (`BooleanVolumeGradient`)

`BooleanVolumeGradient` gives the derivative of the volume of the exact result (before the rounding) with respect to
every input vertex position, for shape and topology optimization.

First run the boolean with `RetainClassification = true`. The option is off by default. It keeps, for each piece of the arrangement, whether the piece was kept or flipped, its coplanar stack, and the winding numbers in front of the pieces that are stacked. The memory is linear in the number of pieces, and the result does not change.

In an optimization loop that does not need a rounded output mesh on every iteration, also set `SkipMeshOutput = true` (default `false`; requires `RetainClassification = true`, otherwise `Compute()` fails with `InvalidInput`): `Compute()` stops after exact classification with `Status == Success` and `Result == null`, skipping planar simplification, mesh assembly, and `SafeRounding` while keeping bit-identical classification and `BooleanVolumeGradient` outputs.

Then:

```csharp
var boolean = new ExactMeshBoolean(a, b, ExactMeshBoolean.Operations.Union) {
    RetainClassification = true,
    SkipMeshOutput = true,                       // optional: skip mesh assembly & rounding in optimization loops
};
boolean.Compute();
var g = new BooleanVolumeGradient(boolean);
if (g.Compute()) {
    Vector3d dVdx = g.Gradient[1][vid];          // input 1 (MeshB), vertex vid
    Vector3d err = g.GradientBound[1][vid];      // |exact - dVdx| <= err per component
}
```

Example: [BooleanVolumeGradientExample](../examples/BooleanVolumeGradientExample.cs). An optimizer that moves the vertices of input 1 along the gradient until the result's volume hits a target (projected step `x += (Vtarget - V) g / |g|^2`, capped, the realized branch at a flush contact, each iteration's contacts reported): [BooleanVolumeOptimizerExample](../examples/BooleanVolumeOptimizerExample.cs).

From the command line: `g3cli boolean ... --volume-gradient out.json` ([mesh commands](../../tools/g3cli/docs/mesh-commands.md#volume-gradient---volume-gradient)). Method and measurements: [EXACT_BOOLEAN_GRADIENTS_2026-11.md][o4].

**Contract.**
- `Compute()` returns false and sets `Error` in four cases:
  - the boolean did not succeed;
  - it was not run with `RetainClassification`;
  - one of its inputs is not closed, so the result has no volume;
  - a value or its bound is beyond the double range. The volume (size cubed) overflows from coordinates of about
    2^341, the gradient (size squared) from about 2^512. The arrays are still filled in this case. At the small end
    nothing fails: below coordinates of about 2^-341 for the volume (2^-511 for the gradient), the values are subnormal
    and their bounds absolute, of about 2^-1074.
- `Gradient[m]` has `MaxVertexID` entries for input `m`. The input index is 0 for `MeshA` and 1 for `MeshB`, or the index
  in the list of an n-ary boolean. A vertex that belongs to no kept piece has the entry 0.
- `Volume` is the volume of the exact result, and `VolumeBound` is its error bound.
- The output is bit-identical on every run: the computation is serial and uses no FMA.
- If the inputs are scaled by 2^k, the gradient and its bound scale by exactly 2^2k and the volume by exactly 2^3k, as
  long as no result underflows or overflows. The evaluation itself uses local frames (proof, step 1), so it is the same
  at every scale.
- The bounds are relative to each entry's own magnitude, also when the inputs span many orders of magnitude (tested
  with boxes of size 1 and 2^-400 in one boolean).
- The cost is linear in the number of kept pieces (16–30 % of the boolean's own time on spheres and flush boxes;
  2.7–7.8× faster than the all-`BigInteger` local-frame baseline, see
  [benchmarks/BooleanVolumeGradient](../../benchmarks/BooleanVolumeGradient/README.md)).

**Formula.**
A kept piece P of an input triangle T moves with T. So, by the Hadamard formula, the volume changes by the integral of
the normal velocity over the surface:

  dV/dx_i = Σ over the kept pieces P of a triangle T with corner i of s_P λ_i^T(centroid P) N_P

Here N_P is the area vector of P, oriented like T. s_P is -1 for a piece that the result reverses, and +1 otherwise.
λ^T are the barycentric coordinates in T.

The intersection curves have no area, so they do not contribute. This means no intersection point has to be
differentiated.

The error bounds are proved in [the design note](../internal/design/BOOLEAN_GRADIENT_PROOF.md).

**Kinks (contacts of positive area).**
- V is not differentiable only where faces of different inputs lie in one plane and overlap with positive area.
- An edge or a vertex on a face, or two edges crossing, change the overlap by o(t). V is differentiable there.
- At a contact, `Gradient` is the one-sided derivative of the branch that the exact result realizes:
  - a union merges touching solids, so it gives the overlapping side;
  - an intersection and a difference separate them, so they give the separated side;
  - for flush faces (same orientation), the result keeps the face of the first input, by input order. So A ∪ B and B ∪ A
    give the two different one-sided derivatives.
- `Contacts` lists each contact region, in a fixed order. For each region it gives the inputs involved, the number of
  stacked faces, the area, and `Alternatives`.
- Each alternative is a sparse change to `Gradient`. It belongs to another order of the faces along the plane's normal,
  and gives another one-sided derivative.
- For two faces there is exactly one alternative. The realized gradient and the gradient plus the alternative are then
  the two extremes of the Clarke generalized gradient.
- `Alternatives` stays empty in two cases: more than 4 stacked faces, or two faces of one input with the same
  orientation.
- With a `WindingPredicate`, the predicate is also called with the winding vectors of the other face orders. These are
  vectors that the classification itself does not produce, so the predicate must be defined for any vector of integers.

The area of the result is not covered:
- its gradient is not rational;
- it grows like 1/sin θ at nearly tangential seams;
- it also has kinks at edge-on-face contacts.

**Volumetric moments and pullbacks (opt-in).**
By the Reynolds transport theorem, any smooth volumetric integral $\int_\Omega f(x)\,dx$ also has no intersection-curve
term in exact arithmetic: only kept faces contribute. `BooleanVolumeGradient` exposes additive opt-in switches (all
`false` by default; with all off, the volume-only path is unchanged and bit-identical):

- `ComputeFirstMoment = true`: computes `FirstMoment` ($M_1 = \int_\Omega x\,dx$), `ShiftedFirstMoment` (relative to
  `MomentOrigin`, UTM-cancellation-free), `CenterOfMass` ($M_1 / V$), their certified `*Bound` fields, per-vertex
  gradients `FirstMomentGradient[0..2]` and `ShiftedFirstMomentGradient[0..2]`, and the UTM-safe helper
  `CenterOfMassGradient(axis, out bound)`.
- `ComputeSecondMoment = true`: also enables first-moment outputs and computes `SecondMoment`
  ($M_2 = \int_\Omega x x^T\,dx$, `Symmetric3`), `ShiftedSecondMoment`, `CentralSecondMoment` (about `CenterOfMass`),
  `InertiaTensor` (unit density about `CenterOfMass`, $I = \mathrm{tr}(M_{2,\mathrm{cm}}) I_3 - M_{2,\mathrm{cm}}$),
  their certified `*Bound` fields, per-vertex gradients `SecondMomentGradient[0..5]` / `ShiftedSecondMomentGradient[0..5]`,
  and UTM-safe helpers `CentralSecondMomentGradient(component, out bound)` and `InertiaTensorGradient(component, out bound)`.
- `ComputeWeightedIntegral = true` with `WeightConstant` ($c_0$) and `WeightLinear` ($c_1$): evaluates
  `WeightedIntegral` $= \int_\Omega (c_0 + c_1 \cdot x)\,dx$ and `WeightedGradient` (e.g., hydrostatic buoyancy or
  cut-fill volume weighted by depth). Non-finite weights fail `Compute()` with `Error`.
- `BooleanVolumeGradient.PullbackSE3(vertexGradients, inputMesh, pivot, vertexBounds = null)`: certified $SE(3)$ rigid-body
  pullback (`RigidBodyGradient`: `Translation` $= \sum_v g_v$, `Rotation` $= \sum_v (x_v - \mathrm{pivot}) \times g_v$,
  plus certified `TranslationBound` / `RotationBound` via Knuth's `TwoDiff` + `ExactInterval`).
- `BooleanVolumeGradient.PullbackParameters(vertexGradients, dVertex_dParams, paramCount)`: chain-rule pullback
  (plain `double` accumulation, no interval bounds) to arbitrary parameter vectors $\theta$.
- **Zero-straddling volume (slivers):** if the certified volume interval straddles $0$ without being exact $[0, 0]$
  (for example a $\sim 10^{-16}$ sliver), `Compute()` still returns `true` with `Volume` and `VolumeBound` unchanged,
  while `CenterOfMass`, `CentralSecondMoment`, `InertiaTensor` (and active-vertex outputs of their gradient helpers)
  report `0` with `+∞` bounds rather than failing the run.
- **Memory footprint:** volume-only uses about `100 B` per input vertex; enabling `ComputeSecondMoment = true` allocates normalized `IV3` accumulators plus shifted/world gradient arrays totaling about `1.3 KB` per input vertex (e.g., `~1.3 GB` for a 1M-vertex input).

  The normalized accumulators (about `480 B` per vertex, the cached ones behind `CenterOfMassGradient`, `CentralSecondMomentGradient` and `InertiaTensorGradient`) stay alive after `Compute()` for as long as the `BooleanVolumeGradient` instance does; drop the instance to free them. The helpers are 2^k bit-identical down to about `2^-511`, where the volume accumulator turns subnormal (as the volume gradient does).
- **Unrounded optimization loops (`ExactMeshBoolean.SkipMeshOutput = true`):** stops `Compute()` after exact classification, skipping planar simplification, mesh assembly, and `SafeRounding`. `Result` (and `Rounding` / provenance) stay `null` with `Status == Success`, while the retained arrangement feeds `BooleanVolumeGradient` directly. Requires `RetainClassification = true` (otherwise `Status == InvalidInput`).
- Command line & MCP: `g3cli boolean ... --moments-gradient out.json [--se3-pivot "x,y,z"]`
  ([mesh commands](../../tools/g3cli/docs/mesh-commands.md#volumetric-moments--se3-gradients---moments-gradient---se3-pivot)).

<!-- Removed documents, at an earlier commit -->
[o4]: https://github.com/HarmenGrosseDeters/geometry3Sharp/blob/f30fc4b172493fbbe0a9ee4e6cbbd556a96aa0eb/docs/research/EXACT_BOOLEAN_GRADIENTS_2026-11.md
