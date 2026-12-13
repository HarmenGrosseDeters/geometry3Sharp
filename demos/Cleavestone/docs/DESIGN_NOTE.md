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
   - Subdivided Stone Colossus armor, hero chestplates, surviving bridges, and pillars unwrap with zero-overlap UV atlases (`UVAtlasGenerator`) and deform cleanly under `ArapMeshDeformer` while preserving baked `[0, 1]²` rune/heraldic textures (`ProceduralAtlasBaker`), paired with **`Tectonic Surge`** (`BiharmonicMeshDeformer` organic uplift hills).

---

## Multi-Floor Verticality, Symmetric Natural Traps & Rigid-Body Geometry

8. **Multi-Layer 3D Navigation & Tunneling (`GridNode`, `DigTunnel`)**
   - `TerrainWorld.GetWalkableSurfaces` samples upward-facing layers filtered by headroom (`>= 1.8 m`), letting heroes and enemies walk directly underneath the Stone Viaduct or inside the `+4 m` Rock Cliff Tunnel (`+9 m` plateau intact overhead) and even share identical `(X, Z)` coordinates on distinct `FloorLayer` elevations. `DigTunnel` cuts a `2.1 m` cliff passage via vertical odd-even ray parity without collapsing overhead bridges.

9. **100% Symmetric Natural Traps (`NaturalBoulder`, `SinkholeTrap`, `ThermalGeyser`, Connected `OilCells`)**
   - **Perched Boulders:** Destroying a downhill wooden chock (by hero OR enemy AI) launches a deterministic downhill rockfall rolling along mesh normals, smashing wood barricades, crushing any unit in path, and unioning as permanent faceted Stone cover via `ExactMesh.Union`.
   - **Weight-Sensitive Sinkholes:** Light archetypes (`Ranger`, `Sapper`) cross intact crust safely while heavy units (`Vanguard`, `Shieldbearer`, `Colossus`) or adjacent explosions trigger collapse.
   - **Telegraphed Thermal Geysers & Connected Oil Slicks:** Geysers prime with a cyan glow 1 turn before erupting and launching occupants upward/outward; igniting any cell in a connected oil pool cascades fire & LOS-blocking smoke across every contiguous cell.

10. **Hinged Pillar Toppling, Shared Blast Pool & Forward+ Visuals**
    - Under-supported tall slender pillars detach at the base and rotate incrementally around their base hinge until colliding with terrain, crushing units beneath and fusing as walkable bridges (`ExactMesh.Union`) with chained domino impacts.
    - **Arena 6 (`SpireCavern`, `40×40 m`, `-6 m` to `+18 m`, `24 m` relief)** introduces a shared `SquadBlastPool` (`6` charges) so heavy demolition is a squad-level trade-off, visualized in Godot 4.8 **Vulkan `forward_plus`** with depth/screen-space water refraction, SSAO/SSIL/SDFGI lighting, `PgUp`/`PgDn` architectural cutaway slicing, and GPU `MultiMeshInstance3D` scree/flora scatter.
