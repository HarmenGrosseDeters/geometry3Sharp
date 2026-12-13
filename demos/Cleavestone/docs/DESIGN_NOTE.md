# Cleavestone — Design Note: Emergent Combos & Balance

## Combos That Emerged from Real Geometry

1. **Dike Breach → Volume-Conserving Flood → Water-Chained Shock (or Basin Drain)**
   - Breaching the 1 m Earth dike (`X=7..8`) floods the dry trench while conserving `ConservedWaterVolume` (`67.20 m³`): equilibrium `WaterLevel` drops from `-0.15 m` to `-0.244 m` across the `72 m²` combined basin.
   - Digging the perimeter drain cell `(3, 16)` twice below `-1.45 m` drains the basin (`< 12 m³`), exposing the sunken bed.
   - Using `MeshWallThickness`, the **Enemy Sapper** archetype autonomously detects 1 m dikes and telegraphs `DigDike` intents to flood players standing in lower basins.

2. **Water + Fire → Steam Smoke Cover**
   - Flash-boiling submerged water with `Ignite` (or flooding a burning crate/wood tile) spawns 2-turn `SteamClouds` tested directly by `LineOfSight` rays, letting units create emergency smoke cover in open pools.

3. **Single-Cut Cantilever Collapse + Push**
   - Adding a center-of-mass vs. support-polygon check (`StructuralAnalysis.IsCantileverUnstable`) means a single `Cut` at one end of the 10 m wooden bridge—or blasting one pillar of the stone archway—causes the unbalanced span to topple immediately onto units beneath.
   - Combining **Push** (`2 AP`) with ledges, bridges, or deep water rewards positioning enemies near drop-offs (`fall + plunge + Wet + Stunned`).

4. **Enemy Intent Telegraphing & Counterplay**
   - Planning `PendingEnemyIntents` at the start of every Player Turn turns `Raise Wall`, `Push`, `Shock`, and `Steam` into active defensive puzzles: raising a 2 m Earth wall blocks a telegraphed `Shoot`, and pushing a `Pyromancer` breaks their `Ignite` range.

---

## Tuning Applied After Prototype 1

- **Shock Chain Cap (`MaxShockChainHops = 7`):** Prevents a single `3 AP` cast from stunning an entire 30 m river while preserving trench-to-pond combos.
- **Raise Ramp Cost (`3 AP` vs. `2 AP` Wall):** Keeps single-cell ramps tactical rather than trivializing stone choke points.
- **Cut Span (`3.2 m`):** Slightly narrower than `4.0 m`, while cleanly spanning a 2 m wide bridge from either lane (`1.6 m` half-span).
- **Shieldbearer Armor (`-1` vs. normal shots) & Colossus Plating (blocks normal shots until Staggered):** Encourages using terrain (`Blast`, `Push`, `Tremor`, falling debris) or water-conducted `Shock` rather than trading plain gunfire.

---

## Phase 4 Emergent Additions

5. **Dry-Run Consequence Previews & Tactical Lenses**
   - Running `ActionPreviewSimulator` on a cloned world before clicking shows exact predicted collapses, flood cell expansion, cancelled enemy intents, and lethal damage—turning multi-step terrain combos into readable puzzles.
   - `MeshIsoCurves` contours + `MeshWallThickness` stress lenses let players visually read dike thickness and flooding waterlines at a glance.

6. **Rubble Cover, Ice/Slope Sliding & Trap Chains**
   - Large fallen `Stone` blocks shatter via `MeshPlaneCut` into 2–4 closed irregular fragments that remain in the arena as physical half-cover, while `Push` checks `SlopeSpec(20°)` gradients and Ice surfaces to add bonus knockback slides into `Spring-Cut` traps or water.

---

## Playtest & Fine-Tuning Pass (`PlaytestAuditTests`)

1. **Dry Bridges & Elevated Surface Water Check:** Fixed `TerrainWorld.GetWaterDepthAboveSurface(x, z, surfaceY)` so bridges spanning deep basins report `WaterDepth = 0.0` (walkable, dry, and no false `SPLASH` on horizontal pushes across bridges).
2. **Enemy AI Action Cap & Combat Pacing:** Fixed `EnemyAI.RunSingleEnemy` so enemies cannot fire both before moving and after moving on the same turn (`<= 1` attack per enemy per turn), calibrated normal enemy ranged base damage (`3` vs player `4`), and gave the Stone Colossus `9.5 m` boulder range.
3. **Arena Navigation Fixes:** Moved Flooded Quarry interior ramps into the quarry pit (`X=11..19`), added an East access bridge + widened perimeter island + clickable wooden support buttresses (`(12,12)`, `(17,12)`, `(12,17)`, `(17,17)`) in **The Sunken Spire**, nudged Frozen Causeway's `Crag-3` off an isolated roof, and ensured Skirmish crates never collide with bridges.
4. **UI & Replay Framing:** Hidden gameplay HUD panels while the Title Screen is open, enforced `InvariantCulture` decimal formatting across all HUD readouts, raised the Stone Colossus nameplate height, and fixed `--demo-state p4_replay_scrubber` to open directly on the final collapsed frame (`3/3`).

---

## Phase 5: Megastructure Scaling & Vertical Tactics (`60×60 m`)

7. **Spatially Chunked `60×60 m` Terrain Sectors:**
   - Naive monolithic ground meshes in a `60×60 m` arena force `ExactMeshBoolean` to walk thousands of unrelated triangles per `Dig` or `Raise`. Partitioning the Earth plateaus (`West Courtyard`, `Flood Canyon`, `Switchback Terraces`, `Upper Citadel`) into clean disjoint sectors with `0.02 m` gaps keeps `MeshConnectedComponents.Separate` local (`~12–76` triangles touched per operation), dropping warm `60×60` gameplay booleans (`Dig`, `RaiseWall`, `Cut`, `SpireBridge`, `TerrainVolumeDifference`) to **`0.66–2.25 ms`**.
   - **Coplanar Hygiene Lesson:** Combining disjoint boxes with `CombineComponents` only passes strict `MeshRobustRepair.NotCleanReason(..., checkSelfIntersections: true)` when zero faces touch or overlap (bridge stilts or viaduct parapets touching decks at exact coplanar coordinates must be merged via `ExactMesh.Union` first).

8. **Elevated Aqueduct Cascades & 4-Hero Verticality:**
   - Preserving high-altitude aqueduct water (`Bounds.Min.y > 2.0`) during normal lower-canyon flood updates lets **two hydraulic tiers** coexist on one mesh until a player destroys the Sluice Gate `(25, 19)` or Aqueduct piers—spilling `~48.7 m³` of upper reservoir water over the `-0.10 m` spillway weir (`Z=30`) to surge across the dry southern trench (`> 0.55 m` deep), soak/stun canyon defenders, and open an arena-wide `Shock` conduit.
   - Adding **Vex** (Ranger: `11 m` rifle range + `9 m` **Grapple** to scale `+4.95 m` aqueduct parapets and cliffs) and **Orin** (Geomancer: `6 m` **Spire Bridge** extruding closed-manifold `3×1 m` stone slabs across chasms), paired with **Dash (`[G]`, `+3 AP`, 2-turn cooldown)** and the clickable **Tactical Minimap** + **Bird's-Eye Overview (`[C]`)**, keeps `60×60 m` traversal snappy and tactical without bloating standard turn limits.

---

## Phase 6: UV Atlas Baking & ARAP / Biharmonic Deformation

9. **Procedural UV Atlas Texture Baking & Chart Diagnostics (`UVAtlasGenerator`):**
   - Unwrapping subdivided bosses and live `Blast`-carved stone walls/bridges with `UVAtlasGenerator` (`Method = Charts`, exact `UVOverlap` checks) gives every face unique `[0, 1]²` coordinates without overlapping triangles (`0` overlaps, `72.1%` coverage on carved `FloodedQuarry` Stone).
   - Rasterizing arcane stone masonry, bronze trim, and glowing stagger fissures directly into in-memory `512×512` RGBA textures (`ProceduralAtlasBaker`) lets emissive cracks follow deformed mesh geometry while a dedicated **UV Atlas Lens (`[L]`)** visualizes live chart partitions and boundary seams across destructible terrain.

10. **ARAP Structural Bowing & Biharmonic Organic Hills (`ArapMeshDeformer` & `BiharmonicMeshDeformer`):**
   - **Tectonic Surge (`[U]`, `2 AP`):** Raises a `3×3 m` subdivided `GridBox3Generator` patch using `BiharmonicMeshDeformer` (`8.52 ms`, `432` tris) into a smooth `1.65 m` hill with flat pinned borders for clean boolean union into `Earth`, giving both walkable cover and an adjacent stagger slam against the **Colossus**.
   - **ARAP Physical Feedback:** `Tremor` and combat staggers deform subdivided wooden bridges (`Arap:BridgeSag`, `-0.27 m` center drop, `59.30–186.46 ms`), narrow stone pillars, perimeter pine trunks, and the **Stone Colossus** torso (`Arap:PillarLean`, `122.18 ms`, hunching forward and twisting `0.24 rad` when staggered) while transferring baked `[0, 1]²` UVs seamlessly via `AtlasToInputVertex`.
