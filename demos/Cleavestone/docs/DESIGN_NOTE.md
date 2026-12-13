# Cleavestone — Design Note: Emergent Combos & Balance

## Combos That Emerged from Real Geometry

1. **Dike Breach -> Volume-Conserving Flood -> Water-Chained Shock (or Basin Drain)**
   - Breaching the 1 m Earth dike (`X=7..8`) floods the dry trench while conserving `ConservedWaterVolume`: equilibrium `WaterLevel` drops across the combined basin as volume spreads.
   - Digging the perimeter drain cell `(3, 16)` twice below `-1.45 m` drains the basin (`< 12 m³`), exposing the sunken bed.
   - Using `MeshWallThickness`, the **Enemy Sapper** archetype autonomously detects 1 m dikes and telegraphs `DigDike` intents to flood players standing in lower basins.

2. **Water + Fire -> Steam Smoke Cover**
   - Flash-boiling submerged water with `Ignite` (or flooding a burning crate/wood tile) spawns 2-turn `SteamClouds` tested directly by `LineOfSight` rays, letting units create emergency smoke cover in open pools.

3. **Single-Cut Cantilever Collapse + Push**
   - Adding a center-of-mass vs. support-polygon check (`StructuralAnalysis.IsCantileverUnstable`) means a single `Cut` at one end of the 10 m wooden bridge—or blasting one pillar of the stone archway—causes the unbalanced span to topple immediately onto units beneath.
   - Combining **Push** (`2 AP`) with ledges, bridges, or deep water rewards positioning enemies near drop-offs (`fall + plunge + Wet + Stunned`).

4. **Enemy Intent Telegraphing & Terrain Counterplay**
   - Planning `PendingEnemyIntents` at the start of every Player Turn turns `Raise Wall`, `Push`, `CutBridge`, `Ignite`, and `Shock` into tactical puzzles: enemies actively push exposed units off cliffs/water, slice wooden bridges and ice spans beneath heroes, burn wooden walkways, or raise cover when blocked.

---

## Tuning & Rule Pass

- **Explicit Boolean Failure Handling:** `TerrainMeshOps.ExecuteExactBoolean` and `ApplyBooleanWithComponentFilter` return an explicit `BooleanResult` status (`Success`, `RepairedSuccess`, `BooleanFailed`, `RepairFailed`, `UncleanResult`) rather than silently substituting a copy of `meshA`. If `MeshRobustRepair` fails or leaves an unclean mesh, it counts as a failure, gameplay actions roll back atomically via the Undo snapshot, and the UI displays `"Action failed: ..."`.
- **High-Ground Combat Modifier:** Elevation difference (`fromY - toY`) in `LineOfSight` and `GameState` now grants **`+1` damage and `+2.0 m` range** from `>= 1.5 m` high ground, while firing uphill from `<= -1.5 m` low ground inflicts **`-1` damage and `-1.5 m` range**.
- **Focused 5-Verb Hero Loadouts:** Each hero brings a distinct 5-slot combat bar (`HeroLoadouts`) so tactical terrain tools require squad coordination instead of every unit sharing 15 buttons, while utility/turn controls (`Rotate`, `Undo`, `Dash`, `View`, `End Turn`) live in a separate utility bar.
- **Environmental-Kill AP Refund:** Eliminating an enemy via ledge push/water plunge, bridge collapse, flood cascade, Spring-Cut swap trap, or water-conducted `Shock` refunds **`+2 AP`** (`EnvironmentalKillApRefund`) to reward terrain ingenuity over plain gunfire.
- **Shock Chain Cap (`MaxShockChainHops = 7`):** Prevents a single `3 AP` cast from stunning an entire 30 m river while preserving trench-to-pond combos.

---

## Verticality, Deformation & UV Baking

5. **Dry-Run Previews, Rubble Scatter & Tactical Lenses**
   - `ActionPreviewSimulator` clones the active world before confirming an edit to highlight collapsing chunks, flood expansion, and cancelled enemy intents, while `MeshPlaneCut` shatters fallen Stone blocks into physical rubble half-cover and `MeshIsoCurves` / `MeshWallThickness` lenses expose thin dikes and waterlines.

6. **Unified Multi-Material `SolidTerrain` & `60×60 m` Aqueduct Citadel**
   - Flush-joint structures and plateaus merge directly through `ExactMesh.Union` instead of `CombineComponents` appends or artificial expansion gaps, and solid materials (`Bedrock`, `Earth`, `Wood`, `Stone`, `Ice`) share one unified closed manifold mesh (`TerrainWorld.SolidTerrain`) tracked via `ExactMeshBoolean.PreserveTriangleGroups` and `GroupOffsets`, while separate upper/lower hydraulic tiers let shattering the wooden Sluice Gate cascade upper reservoir water into the lower canyon.

7. **UV Atlas Baking, ARAP Bowing & Biharmonic Surge (`UVAtlasGenerator`, `ArapMeshDeformer`, `BiharmonicMeshDeformer`)**
   - Subdivided Stone Colossus armor, surviving bridges, and pillars unwrap with zero-overlap UV atlases (`UVAtlasGenerator`) and deform cleanly under `ArapMeshDeformer` while preserving baked `[0, 1]²` rune textures (`ProceduralAtlasBaker`), paired with **`Tectonic Surge`** (`BiharmonicMeshDeformer` organic uplift hills).
