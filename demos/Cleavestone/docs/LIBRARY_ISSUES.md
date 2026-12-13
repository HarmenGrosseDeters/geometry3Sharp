# geometry3Sharp — Real-User Test & Issue List

This report records mesh cleanliness checks, failure-handling behavior, and API ergonomics findings observed while building **Cleavestone** directly on `geometry3Sharp` (`ExactMeshBoolean`, `ExactMesh`, `ExactMeshImprint`, `MeshConnectedComponents`, `DMeshAABBTree3`, `MeshMeasurements`, `MeshWallThickness`, `MeshGeodesicDistance`, `MeshRobustRepair`, `UVAtlasGenerator`, `ArapMeshDeformer`, `BiharmonicMeshDeformer`).

Hard-coded wall-clock run tables have been removed because timing varies by host CPU and JIT warmup; run the test or telemetry command locally to measure live timings on your machine.

---

## Live Verification Command

Run the Cleavestone test suite (includes cleanliness, robustness, determinism, boolean-failure injection, and playtest diagnostics):

```powershell
dotnet test tests/Cleavestone.Tests/Cleavestone.Tests.csproj -c Release
```

For per-operation timing and triangle diagnostics in test stdout, filter to `MultiTurnPlaytestTests` or press `F3` inside Godot to open the live profiler.

---

## Explicit Boolean Failure & Rollback Contract

- **No silent fallback to `meshA`:** `TerrainMeshOps.ExecuteExactBoolean` returns a typed `BooleanResult` (`Success`, `RepairedSuccess`, `BooleanFailed`, `RepairFailed`, `UncleanResult`). Failed booleans return `Mesh = null` rather than substituting an unmodified copy of `meshA`.
- **Unclean repair counts as failure:** When `SafeRounding` or `MeshRobustRepair.NotCleanReason(..., checkSelfIntersections: true)` reports an unclean mesh, Cleavestone runs `MeshRobustRepair` and re-validates cleanliness on the repaired mesh; if repair fails or leaves any defect, `ExecuteExactBoolean` fails explicitly.
- **Transactional Undo rollback:** Primary terrain and elemental verbs capture a `TurnSnapshot` via `BeginRollbackableAction()`. On any primary boolean, union, or post-edit flood failure, `RollbackFailedAction` restores meshes, volumes, unit state, AP, Blast charges, and Earth reserve cleanly and surfaces `"Action failed: ..."` in the combat log and HUD error banner.
- **Secondary Post-Action Cascades (Best-Effort Fallbacks):** Secondary physics and round-tick cascades after an already-committed edit or move intentionally degrade gracefully instead of rolling back the triggering action or turn transition:
  - `StructuralAnalysis.ResolveUnsupported`: if `Structural:ClipBedrock` or `Structural:DetachCantilever` fails, that cantilever step is skipped; if `Structural:LandUnion` fails, landed chunks fall back to `CombineComponents` concatenation rather than failing the completed Dig/Blast/Cut.
  - `StructuralAnalysis.TryToppleTallPillar`: if `Topple:ClipBedrock` or `Topple:DetachBase` fails, the pillar remains upright; if `Topple:LandUnion` fails, the felled column falls back to `CombineComponents`.
  - `NaturalTrapSimulation`: secondary rockfall/sinkhole booleans (`Sinkhole:ClipBedrock`, `Sinkhole:CaveIn`, `Boulder:SmashWoodEnv`, `Boulder:SmashWood`, `Boulder:ClipBedrock`, `Boulder:SettleUnion`, and post-trap `TryUpdateWaterFill`) skip failed steps best-effort so unit movement or trap activation does not throw mid-turn.
  - `ElementalSimulation.TickRoundElements` (`FireBurn:Union`, `FireBurn:RemoveWood`) and `TerrainActions.ExecuteFreeTrapCut` (`TrapCut:ClipBedrock`, `TrapCut`): round-tick burnouts and free spring-trap cuts skip failed booleans rather than aborting turn advance or mid-path movement.

---

## API & Geometry Findings

### 1. First-Call JIT Overhead vs. Steady-State Booleans
- The first exact boolean in a fresh process pays one-time JIT and static predicate initialization cost before subsequent edits settle down. Component-bounding pre-filtering (`MeshConnectedComponents.Separate`) keeps disconnected arches, bridges, islands, and shards independent during booleans.

### 2. Lazy `ExactMesh` Chains, `ExactMesh.Union` Flush Joints & `PreserveTriangleGroups`
- Evaluating multi-step arena unions, subtractions, and ramps as a single lazy `ExactMesh` expression simplifies procedural arena construction, merges flush coplanar joints cleanly without self-intersections (replacing `CombineComponents` appends), and matches eager boolean volumes while rounding once.
- Setting `ExactMeshBoolean.PreserveTriangleGroups = true` with `GroupOffsets` keeps all solid materials (`Bedrock=0, Earth=1, Wood=2, Stone=3, Ice=4`) in a single closed manifold `SolidTerrain` mesh across unions and differences instead of splitting into separate per-material meshes.
- When `SafeRounding = true` runs `MeshRoundingRepair` on coplanar adjacent flush solids with different `GroupOffsets` (such as a wooden sluice gate flush with coplanar stone aqueduct coping at decimal coordinates `24.4..25.6, 4.95, 19.4..20.0`), `rederive_groups` / `rederive_provenance` can reassign one of the split quad triangles at a shared corner vertex to the neighboring material group (`Stone` instead of `Wood`); with `SafeRounding = false`, both triangles preserve `Wood`. Recessing the wooden gate face slightly (`4.90 m`, `19.42..19.98`) avoids coplanar coping splits while preserving the flush abutment joint at `X=24.4` and `X=25.6`.
- 1D corner-edge pinches between flush boxes yield split-vertex non-manifold contacts (`RoundingClean = true`, `NotCleanReason = "self-intersections"`), whereas flush 2D face joins or offset corners union cleanly with `NonManifoldEdges = 0`.

### 3. Surface Overlays (`ExactMeshImprint`), Rubble (`MeshPlaneCut`) & Sweeps (`MeshSweepCollision`)
- `ExactMeshImprint` cleanly projects crater scorch marks and frost rims onto arbitrary boolean-carved Stone, Earth, and Wood geometry.
- `MeshPlaneCut.Cut()` + `FillHoles()` cleanly splits fallen Stone blocks into closed manifold rubble cover pieces.
- `MeshSweepCollision` reports `EarliestTimeOfImpact = 0.0` if a cantilevered span grazes its intact support bank at `t = 0`, requiring callers to ignore initial `t = 0` grazing contacts for overhanging drops.

### 4. Heightfield Swizzle & Shell Bounds (`TerrainVolumeDifference`, `MeshOffset`, `MeshAlphaWrap`)
- `TerrainVolumeDifference` with `RequireHeightField = true` operates in Z-up space, so Y-up game worlds must crop around the edited cell and swizzle `(x, z, y)`.
- Bounding `MeshOffset.MaxGridNodes` and `MeshAlphaWrap.MaxEstimatedTriangles` keeps localized reinforce shells predictable and manifold.

### 5. UV Atlas & Mesh Deformation (`UVAtlasGenerator`, `ArapMeshDeformer`, `BiharmonicMeshDeformer`)
- Unwrapping sculpted terrain and Stone Colossus geometry via `UVAtlasGenerator` produces zero-overlap `[0, 1]²` charts (`IsInjective = true`, `OverlappingPairs = 0`), and `AtlasToInputVertex` transfers baked textures cleanly across `ArapMeshDeformer` poses without re-unwrapping.
- Coarse 12-triangle boxes lack interior vertices needed for smooth bending; subdividing deformable bridges, pillars, and tectonic patches via `GridBox3Generator` (`EdgeVertices = 6..8`, `NoSharedVertices = false`) allows smooth `ArapMeshDeformer` bowing and `BiharmonicMeshDeformer` uplifts with pinned borders.

### 6. Downstream Precision Notes
- **`Cut` slot width vs. support contact tolerance:** Support-graph BFS tolerances (`0.06 m`) must remain strictly smaller than the `0.12 m` cut slab thickness so separated cantilevers do not bridge across cuts.
- **Concave perimeter bounds:** Because perimeter `Bedrock` spans the entire arena bounding box, grounding checks must use `DMeshAABBTree3` queries rather than `CachedBounds`.
- **Multi-layer tunnel excavation vs. single-hit surface probes:** Checking whether a target cell contains solid rock at a unit's underground elevation requires multi-hit odd-even vertical ray parity (`GetWalkableSurfaces` / vertical ray stepping) rather than a single-hit `startY = boreTop` cast, because starting a downward ray inside a thicker cliff fails to intersect the overhead plateau ceiling.
- **Chock trigger thresholds on elevated rock:** Destroying a destructible wooden chock stacked atop a Stone/Earth cliff lowers the top surface back to the underlying cliff height rather than to void, so trap release checks must compare against `boulder.Position.y - smallOffset` instead of `boulder.Position.y - radius`.
