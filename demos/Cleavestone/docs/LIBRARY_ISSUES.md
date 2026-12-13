# geometry3Sharp — Real-User Test & Issue List

This report logs timing measurements, mesh cleanliness checks, and API findings encountered while building and expanding **Cleavestone** directly on `geometry3Sharp` (`ExactMeshBoolean`, `ExactMesh`, `ExactMeshImprint`, `MeshConnectedComponents`, `DMeshAABBTree3`, `MeshMeasurements`, `MeshWallThickness`, `MeshGeodesicDistance`, `MeshRobustRepair`). All geometry is procedural; zero mesh files or local paths are included.

---

## Phase 2 Telemetry Summary (Measured via `MultiTurnPlaytestTests` & `LibraryStressTests`)

Measured on `.NET 10` (`Release` configuration) over arena initialization plus a 3-turn combat playtest exercising `Dig`, `RaiseWall`, `Blast`, `Cut`, `Freeze`, `Ignite`, `Shock`, `WaterFlood`, `ExactMeshImprint`, and `EnemyAI`:

- **Total boolean / imprint calls:** `27` (`5` initialization + `22` gameplay)
- **Gameplay mean time:** `14.48 ms` (target: `< 100 ms`)
- **Gameplay max time:** `82.07 ms` (`WaterFlood:MinusEarth`)
- **Cleanliness:** `27 / 27` returned `Status = Success`, `RoundingClean = True`, `UsedRobustRepair = False`, and `MeshRobustRepair.NotCleanReason(mesh, true) == ""`.
- **Issues > 500 ms or unclean/repair:** `0` in `MultiTurnPlaytestTests` (`ArenaInit:Bedrock` cold-start was `423.97 ms` in the latest run, down from `504.44 ms` when it ran first in process before `LibraryStressTests` warmed the JIT).

### Full Phase 2 Operation Log (`MultiTurnPlaytestTests`)

| Phase / Operation | Material | Input A Tris | Input B Tris | Output Tris | Time (ms) | Status | Clean |
|---|---|---:|---:|---:|---:|---|---|
| `ArenaInit:Bedrock` | Bedrock | 96 | 0 (n-ary) | 112 | 423.97 | Success | True |
| `ArenaInit:EarthLazyChain` | Earth | 64 | 0 (n-ary) | 80 | 22.80 | Success | True |
| `ArenaInit:Stone` | Stone | 60 | 0 (n-ary) | 60 | 18.98 | Success | True |
| `ArenaInit:Wood` | Wood | 72 | 0 (n-ary) | 72 | 3.24 | Success | True |
| `ArenaInit:WaterFill` | Water | 12 | 80 | 12 | 16.73 | Success | True |
| `Dig` | Earth | 80 | 12 | 96 | 21.65 | Success | True |
| `WaterFlood:Envelope` | Water | 108 | 0 (n-ary) | 88 | 49.05 | Success | True |
| `WaterFlood:MinusBedrock` | Water | 88 | 112 | 88 | 6.15 | Success | True |
| `WaterFlood:MinusEarth` | Water | 88 | 96 | 68 | 82.07 | Success | True |
| `Raise:ClipBedrock` | Earth | 12 | 112 | 12 | 4.21 | Success | True |
| `RaiseWall` | Earth | 96 | 12 | 112 | 25.98 | Success | True |
| `Freeze:IntersectWater` | Ice | 68 | 12 | 12 | 17.47 | Success | True |
| `Freeze:RemoveWater` | Water | 68 | 12 | 84 | 20.45 | Success | True |
| `Freeze:ImprintFrost` | Earth | 112 | 12 | 112 | 7.04 | Success | True |
| `Dig` | Earth | 112 | 12 | 112 | 27.19 | Success | True |
| `WaterFlood:Envelope` | Water | 96 | 0 (n-ary) | 72 | 2.07 | Success | True |
| `WaterFlood:MinusBedrock` | Water | 72 | 112 | 72 | 0.97 | Success | True |
| `WaterFlood:MinusEarth` | Water | 72 | 112 | 64 | 12.00 | Success | True |
| `WaterFlood:MinusIce` | Water | 64 | 12 | 76 | 1.23 | Success | True |
| `Cut` | Wood | 12 | 12 | 24 | 6.80 | Success | True |
| `Cut` | Earth | 112 | 12 | 112 | 4.05 | Success | True |
| `Raise:ClipBedrock` | Earth | 12 | 112 | 12 | 0.77 | Success | True |
| `RaiseWall` | Earth | 112 | 12 | 120 | 9.85 | Success | True |
| `Blast` | Stone | 12 | 192 | 166 | 10.50 | Success | True |
| `Blast:ImprintScorch` | Stone | 166 | 108 | 342 | 7.64 | Success | True |
| `Ignite:ImprintScorch` | Wood | 12 | 12 | 28 | 0.67 | Success | True |
| `FireBurn:Subtract` | Wood | 12 | 12 | 12 | 0.78 | Success | True |

---

## Flagged Issues & Library Findings

### 1. First Cold-Start Boolean Latency (`~424–504 ms` on < 100 Tris)
- **Observation:** Whichever exact boolean executes first in the process pays ~`420–505 ms` (`504.44 ms` on `ArenaInit:Bedrock` in Prototype 1; `427.77 ms` on `EagerAdd` in `LibraryStressTests` when that test ran first). Subsequent identical operations take `3–25 ms`.
- **Impact:** Exceeded the `500 ms` threshold once on cold startup; warm gameplay edits never exceeded `82.1 ms`. An explicit warm-up API or precompiled predicate init would help interactive apps.

### 2. Lazy `ExactMesh` Chain Outperforms Eager Chaining & Simplifies Multi-Step Arena Construction
- **Measured (`LibraryStressTests` & `ArenaInit`):** Replacing 3 eager `ExactMeshBoolean` calls (`EarthAdd` + `EarthCutUnion` + `EarthExcavate`, totaling `32.56 ms` warm) with a single `ExactMesh` expression (`ArenaInit:EarthLazyChain`) ran in `22.80 ms` (`45.78 ms` in standalone stress test) with volume matching eager booleans within `1e-4`.

### 3. `ExactMeshImprint` Works Fast (`0.67–7.64 ms`) for Surface-Conforming Overlays
- **Observation:** Imprinting a scorch sphere onto a blasted stone wall (`166` tris) and extracting the triangles inside the cutter yielded crisp crater-conforming scorch overlays in `7.64 ms` with `ImprintStatus.Success`.

### 4. `MeshWallThickness` (`Ray`) + `MeshGeodesicDistance` Work Out of the Box
- **Observation:** `MeshWallThickness` accurately identified the 1 m Earth dike faces (`<= 1.25 m`) between the pond and dry trench, and `MeshGeodesicDistance` computed finite surface paths across the merged pond+trench water mesh (`0.53 s` including mesh setup & test).

### 5. Remaining Ergonomics Notes
- **No per-triangle material/group propagation on `ExactMeshBoolean`:** Requiring separate meshes per `MaterialKind` and component AABB pre-filtering (`MeshConnectedComponents.Separate`) to keep edits under `100 ms`.
- **Concave perimeter `CachedBounds`:** `Bedrock` spans the entire arena AABB, so grounding/cantilever checks must use `DMeshAABBTree3.IsInside` / `FindNearestTriangle` rather than `CachedBounds`.
- **`Cut` gap vs. support proximity tolerances:** When separating a span with a `0.12 m` cut slab, support-contact checks in downstream game logic must stay strictly below the cut width (`0.06 m`), otherwise a cantilever check can mistakenly bridge across the cut slot.

---

## Phase 4 Geometry Findings (`Phase4ExpansionTests`, `Release` `.NET 10`)

- **All 12 Phase 4 geometry & gameplay integration tests passed (`6.00 s` total):**
  - `ShatterIntoRubble` (`MeshPlaneCut.Cut()` + `FillHoles()` + `MeshRobustRepair` check): `15 ms` for multi-plane splitting of a cube into closed manifold rubble shards (`NotCleanReason == ""`).
  - `MeshIsoCurves` + `MeshGeodesicPath` (`96 ms` including full Timber Gorge init): extracts closed iso-elevation contours and waterline edges (`ComputeStatus.Ok`), and computes surface-hugging paths across connected manifold regions.
  - `MeshSweepCollision` (`161 ms` including match init + sweeps): accurately computes continuous time-of-impact (`EarliestTimeOfImpact = 0.40` for a 2 m drop over 5 m sweep, and wall-slam fractions). **Finding:** A cantilevered span resting against its remaining support bank at `t = 0` reports `EarliestTimeOfImpact = 0.0` against that bank, so drop solvers must exclude `t = 0` grazing contacts for cantilevers.
  - `TerrainVolumeDifference` + `SlopeSpec`: reliably computes exact excavated volume (`> 0.5 m³` harvested into `EarthReserve` per `Dig`) when resampled onto clean Z-up heightfields (`(x, z, elevation)`). **Note:** Because engine world space is Y-up while `TerrainVolumeDifference` expects Z-up heightfields (`RequireHeightField = true`), callers must swizzle axes and avoid vertical cliffs (overlapping triangles in XY).
  - `MeshOffset` + `MeshAlphaWrap` (`~2.0 s` for full Ice span thicken + dome wrap + union): reliably produces closed manifold shells when `MaxGridNodes` is bounded (`250,000`), though volumetric contouring + AlphaWrap is ~`10x–20x` heavier than `ExactMeshBoolean` and benefits from localized patch extraction on large ground layers.

---

## Phase 5 Scaling Telemetry (`60×60 m` Chunked Citadel, `Release` `.NET 10`)

- **All 74 unit & integration tests passed (`20.39 s` total; `0` failures).**
- **Chunked `60×60 m` Warm Gameplay Booleans (`Phase5MegastructureTests.Chunked60x60Terrain_WarmGameplayBooleansStayFast_AndSaveLoadRoundTrips`):**
  - `Dig [Earth]`: **`1.61 ms`** (`44` output tris)
  - `TerrainVolumeDifference [Earth]`: **`1.84 ms`** (`1` output tri)
  - `Raise:ClipBedrock [Earth]`: **`0.66 ms`** (`12` output tris)
  - `RaiseWall [Earth]`: **`2.25 ms`** (`60` output tris)
  - `Cut [Earth]`: **`2.01 ms`** (`76` output tris)
  - `SpireBridge:ClipBedrock [Stone]`: **`0.80 ms`** (`12` output tris)
  - All steady-state `60×60` terrain edits remained cleanly below the `< 100 ms` target (`< 500 ms` issue threshold) with `NotCleanReason(..., checkSelfIntersections: true) == ""` across every material (`Earth`, `Stone`, `Wood`, `Bedrock`, `Ice`, `Water`).
- **Standard `30×30 m` Multi-Turn Baseline (`MultiTurnPlaytestTests`):** `29` logged ops (`24` gameplay), gameplay mean **`41.11 ms`**, max **`313.55 ms`** (`WaterFlood:MinusEarth`). Only process-first JIT warmup (`ArenaInit:Bedrock`, `1438.45 ms` in isolated Release process) exceeded `500 ms`; all warm booleans stayed fast and repair-free (`UsedRobustRepair = False`).
- **Additional Ergonomic Finding (Large Procedural Assemblies):** Combining adjacent architectural boxes with `TerrainMeshOps.CombineComponents` fails `NotCleanReason(..., checkSelfIntersections: true)` if two parts meet along an exact coplanar boundary (e.g., bridge stilts flush with deck underside, viaduct parapets flush with deck top, or orthogonal aqueduct end caps). Overlapping flush joints by `0.02–0.05 m` and evaluating via `ExactMesh` lazy `Union` eliminates degenerate triangles and self-intersections cleanly while keeping chunked runtime booleans sub-3 ms.

---

## Phase 6 Telemetry: UV Atlas & ARAP / Biharmonic Deformation (`Release` `.NET 10`)

- **All 80 unit & integration tests passed (`8.69 s` total; `0` failures).**
- **Measured `UVAtlasGenerator`, `ArapMeshDeformer`, and `BiharmonicMeshDeformer` (`Phase6UvAtlasAndDeformationTests` & `MultiTurnPlaytestTests`):**
  - `UVAtlasGenerator` on `Blast`-carved **Flooded Quarry** `Stone` (`UvAtlasGenerator_OnBooleanCarvedTerrainAndBeacon_ProducesOverlapFreePackedCharts`): `Status = Success`, **`24` charts**, **`72.1%` coverage**, `MaxConformal = 1.053`, **`0` overlapping pairs** (`IsInjective = True`).
  - `UVAtlasGenerator` on ARAP-bent Colossus torso (`UvAtlasOnArapDeformedMesh_TransfersAndPacksCleanlyWithoutOverlaps`): **`170.62 ms`**, `Status = Success`, **`4` charts**, **`68.7%` coverage**, **`0` overlaps**; transferring deformed vertex positions via `AtlasToInputVertex` preserved exact manifold structure and seam boundaries (`0` recomputation needed during stagger swap).
  - `ArapMeshDeformer` Bridge Sag (`edgeVertices = 8`, `588` tris): **`186.46 ms`**, `Status = Success`, `NotCleanReason == ""`, ends pinned (`< 1e-5`), midspan sag `-0.270 m` (in live `MultiTurnPlaytestTests`: `300` tris sagged in **`59.30 ms`** with `Issues = 0`).
  - `ArapMeshDeformer` Colossus Recoil (`432` tris, `0.24 rad` twist + `-0.18 m Y / +0.34 m Z`): **`122.18 ms`**, `Status = Success`, closed manifold (`NotCleanReason == ""`).
  - `BiharmonicMeshDeformer` Tectonic Mound (`432` tris, `1.65 m` peak): **`8.52 ms`**, `Status = Success`, pinned perimeter (`< 1e-5`), closed manifold (`NotCleanReason == ""`).
- **Practical Usage Notes Found During Integration:**
  - Coarse 12-triangle boxes cannot bend under ARAP/Biharmonic because only corner vertices exist (`edgeVertices = 2`); subdividing bridges/pillars/patches via `GridBox3Generator` (`EdgeVertices = 6..8`, `NoSharedVertices = false`) provides smooth interior degrees of freedom while keeping solves `< 200 ms`.
  - When computing `ArapBridgeSag` with even `EdgeVertices`, `|t - 0.5|` lands around `1 / (2 * (N - 1))` rather than `0.0`, so handle selection bands need at least half a grid step width (`|t - 0.5| <= 0.12`) for grid-resolution independence.
