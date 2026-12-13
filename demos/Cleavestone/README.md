# Cleavestone

**Cleavestone** is an original turn-based tactics prototype built in C# on **.NET 10**, **Godot 4.8 .NET**, and **geometry3Sharp**, where the terrain itself is a mutable, exact-geometry combat resource.

Players command a four-hero asymmetric tactical squad (**Kael**, Vanguard; **Mira**, Sapper; **Vex**, Ranger; and **Orin**, Geomancer) against specialized enemies (**Shieldbearer**, **Sentinel**, **Enemy Sapper**, **Pyromancer**, and the **Stone Colossus / Citadel Colossus** boss) across **five campaign arenas** (scaling up to the **60×60 m Iron Aqueduct Citadel** megastructure) plus a seeded **Custom Skirmish** generator (with `30×30`, `48×48`, and `60×60` arena sizes, Complexity `1–3`, optional Aqueduct/Colossus toggles, and Daily Seed). Movement and targeting snap to a 1 m tactical grid, while terrain, cover, line of sight, volume-conserving water flooding, steam smoke, cantilever collapses, rubble shattering, continuous collision sweeps, and surface overlays are computed directly from closed manifold triangle meshes (`g3.DMesh3`).

---

## Architecture

- **`src/Cleavestone.Core`** — Plain C# tactical & geometry library with **zero engine dependency**:
  - `Geometry/`: `MaterialKind`, `GeometryLog` (with Markdown report export), `TerrainMeshOps` (`ExactMeshBoolean`, `ExactMesh` lazy chains, `ExactMeshImprint`, `MeshPlaneCut` rubble shattering, `MeshOffset`/`MeshAlphaWrap` reinforce shells), `MeshDeformationOps` (`UVAtlasGenerator` chart unwrapping/packing + `ArapMeshDeformer` bridge/pillar/Colossus bending + `BiharmonicMeshDeformer` smooth tectonic mound uplift), `TerrainWorld` (dynamic `Width × Depth` grid & upper aqueduct state), `ProceduralArenaBuilder` (5 campaign presets including 60×60 `IronAqueductCitadel` + scalable `30/48/60 m` `SkirmishConfig` generator), `StructuralAnalysis` (connected components + cantilever collapse + stone rubble scatter), `ElementalSimulation` (volume-conserving flood/drain, Aqueduct Sluice Gate breach cascade, Ice, Fire, Steam, capped Shock), `TerrainAnalysis` (`MeshWallThickness`, `MeshGeodesicDistance`, `MeshGeodesicPath`, `MeshIsoCurves`, `MeshSweepCollision`, `TerrainVolumeDifference`, `SlopeSpec`).
  - `Rules/`: `GridCoord`, `Unit` (4 hero archetypes including `Ranger` & `Geomancer`, armor, Overwatch, `DashCooldown`, Colossus stagger), `LineOfSight`, `GameState` (`Dash`, turn hazards, `EarthReserve`, `SpringTraps`, `SiegeCitadel` objective, battle replay history), `TerrainActions` (`Dig`, `Raise`, `Blast`, `Cut`, `Push`, `Reinforce`, `SetSpringCut`, `TectonicSurge`, `Tremor`, `PhaseSwap`, `Grapple`, `SpireBridge`), `ActionPreviewSimulator` (live dry-run cascade & Aqueduct breach preview), `EnemyAI` (with large-map distance guard), `TurnSnapshot`, `CombatEvents`, `CampaignState` (5-mission run + squad upgrades), `SaveLoadSystem` (v3 exact JSON + Slots 1–3).
- **`src/Cleavestone.Godot`** — Godot 4.8 .NET presentation layer (`export_presets.cfg` included for Windows Desktop):
  - `MeshConverter` (vertex AO/edge-wear + atlas UV & boundary seam builders), `ProceduralAtlasBaker` (in-memory `512×512` PBR arcane-rune atlas rasterizer with chart border dilation), `ProceduralMaterials`, `EnvironmentDresser` (diorama + ARAP wind-bent pine trunks), `ProceduralAudio`, `AnimationManager`, `GridOverlayRenderer`, `UnitVisualizer` (ARAP-deformed + UV-atlas-textured Colossus armor/stagger states, sculpted hero silhouettes, 3D health bars), `HudController` (including `U Surge` & `Lens [L]: UV Atlas`), and `MainController`.
- **`tests/Cleavestone.Tests`** — xUnit suite (80 tests) covering all core geometry, elemental combos, rubble shattering, continuous sweeps, `TerrainVolumeDifference`/`SlopeSpec`, `MeshOffset`/`MeshAlphaWrap`, `MeshIsoCurves`/`MeshGeodesicPath`, `UVAtlasGenerator` non-overlapping chart packing, `ArapMeshDeformer` & `BiharmonicMeshDeformer` deformation & `TectonicSurge` combat integration, dry-run preview simulation, Overwatch, Spring-Cut traps, all 4 hero specials & `Dash`, Stone/Citadel Colossus & hazards, 60×60 **Iron Aqueduct Citadel**, Skirmish/Daily Seed determinism, v3 Save/Load, report sanitization, and playtest invariants.

---

## Arena Presets & Skirmish

1. **Timber Gorge** (`EliminateOrExtract`): Two-tier arena with a pond, 1 m Earth dike & dry trench, drain cells, wooden bridge & crates, stone walls/archway, and Exit Zone.
2. **Flooded Quarry** (`DestroyStoneBeacons`): Sunken central quarry flanked by twin water reservoirs with 1 m dikes and 2 target Stone Beacons.
3. **Frozen Causeway** (`EliminateOrExtract`): Flooded river gorge crossed by pre-frozen Ice spans, stilted watchtowers, and a **Rising Tide** turn hazard.
4. **The Sunken Spire** (`DefeatColossus`): Flooded moat and central stone platform raised on 4 wooden stilts, guarded by the **Stone Colossus** boss (deflects normal gunfire until staggered by Blast, collapse, Tremor, or electrified water) and an **Aftershock** hazard.
5. **Iron Aqueduct Citadel** (`SiegeCitadel`, `60×60 m`): 4-vertical-tier megastructure (`-1.5 m` Flood Canyon, `0.0 m` West Courtyard, `+2.0 m` Switchback Cliff Terraces, `+4.0 m` Upper Citadel Sanctum) spanned by 3 crossings (Timber Bridge, Central Stone Viaduct, Frozen Ice Causeway) and an **Elevated Stone Aqueduct (`Y = +4.82 m`)** whose wooden Sluice Gate & piers can be shattered to dump `~48.7 m³` of upper water over the spillway into the dry southern trench. Destroy **3 Citadel Power Beacons** to strip HP and stagger the **Citadel Colossus** (aftershock hazard, 4 heroes vs 8 enemies).
6. **Custom Skirmish**: Procedural arena with configurable Seed (or **Daily Seed**), Arena Size (`30×30`, `48×48`, `60×60 m`), Complexity (`1–3`), Water Ratio, Elevation Tiers (`1–3`), Crossings/Bridges (`1–4`), Enemy Count (`2–10`), Objective (`EliminateOrExtract`, `DestroyStoneBeacons`, `SiegeCitadel`), and optional Aqueduct & Colossus Boss toggles.

---

## How to Run

### Prerequisites
- **.NET 10 SDK** (`dotnet --version`)
- **Godot 4.8 .NET** (`Godot_v4.8-stable_mono_win64`)
- Located inside `geometry3Sharp` at `demos/Cleavestone` (`Cleavestone.Core` references `../../../../geometry3Sharp_netstandard.csproj`). To restore and build `Cleavestone.Godot` locally, pass Godot's `GodotSharp/Tools/nupkgs` folder as an additional NuGet restore source (or configure it in your local NuGet config).

### Run Unit Tests
```powershell
dotnet test demos\Cleavestone\tests\Cleavestone.Tests\Cleavestone.Tests.csproj -c Release
```

### Build & Launch the Game
```powershell
dotnet build demos\Cleavestone\src\Cleavestone.Godot\Cleavestone.Godot.csproj -c Debug -p:RestoreAdditionalProjectSources=<path-to-godot>\GodotSharp\Tools\nupkgs
<path-to-godot-console.exe> --path demos\Cleavestone\src\Cleavestone.Godot --rendering-method gl_compatibility
```

---

## Controls

| Input | Action |
|---|---|
| `Left Click` | Move / Attack / Apply selected terrain or elemental verb |
| `1` | Move (shows Dijkstra path on hover; click enemy in range to Shoot) |
| `2` | Shoot (`2 AP`, 8 m range, 4 base dmg minus cover & Shieldbearer armor) |
| `3` | Dig (`2 AP`, 5 m range — 1 m pit in Earth, Wood, or Ice) |
| `4` | Raise (`2 AP` for 1×1×2 m Earth Wall; `3 AP` for Ramp) |
| `5` | Blast (`4 AP`, 6 m range, limited charges — 2 m sphere cuts Stone, imprints scorch, triggers collapse) |
| `6` | Cut (`3 AP`, 5 m range — 3.2 m slicing slab; triggers cantilever collapse & Ice floes) |
| `7` | Freeze (`2 AP`, 6 m range — freezes 3×3 water surface into walkable Ice + frost rim) |
| `8` | Ignite (`2 AP`, 6 m range — burns Wood over turns, melts Ice, flash-boils Water into Steam cover) |
| `9` | Shock (`3 AP`, 7 m range — 3 dmg, chains up to 7 hops & stuns units in connected Water) |
| `0` | Push (`2 AP`, adjacent — knocks unit 2 cells into swept obstacles, ledges, deep water, or slides on Ice/>20° slopes) |
| `V` | Reinforce (`2 AP`, 5 m range — thickens component shell using `MeshOffset` / `MeshAlphaWrap`) |
| `O` | Overwatch (`2 AP` — reaction shot when an enemy moves into LOS) |
| `T` | Spring-Cut Trap (`2 AP`, Wood/Ice — triggers a free `Cut` when an enemy steps onto the tile) |
| `U` | Tectonic Surge (`2 AP`, 6 m range — raises a smooth `BiharmonicMeshDeformer` organic mound, deals `2` dmg & staggers Colossus) |
| `F` | Hero Special (`Kael`: `Tremor` 3 AP snaps supports & ARAP-bends bridges/pillars; `Mira`: `Phase Swap`; `Vex`: `Grapple`; `Orin`: `Spire Bridge`) |
| `G` | Tactical Dash (`0 AP`, 2-turn cooldown — grants `+3 AP` for crossing `60×60` megastructures) |
| `C` | Toggle Bird's-Eye Overview Camera (plus interactive bottom-right **Minimap** click-to-pan) |
| `L` | Cycle Tactical Lenses (`Off` -> `Contours` -> `Stress` -> `Danger/LOS` -> `UV Atlas Charts & Seams`) |
| `F3` | Toggle `geometry3Sharp` Live Profiler & Export Markdown Telemetry |
| `Esc` | Pause Menu & Save/Load Slots 1–3 |
| `R` | Rotate Raise shape (Wall ↔ 4 Ramp facings) or Cut plane (N–S ↔ E–W) |
| `Z` | Undo last action within the current Player Turn |
| `F5` / `F9` | Save / Load full campaign & exact terrain meshes (`user://cleavestone_save.json`) |
| `M` | Mute / unmute procedural audio SFX |
| `Tab` | Cycle active player unit |
| `Space` | End Player Turn (runs Enemy AI + elemental ticks + plans next turn's intents) |
| `H` | Toggle Tutorial overlay |
| `WASD / Arrows` | Pan camera |
| `Right-Drag` or `Q / E` | Orbit camera |
| `Mouse Wheel` | Zoom camera |

---

## Dependencies & Licenses

| Dependency | Version | License | Purpose |
|---|---|---|---|
| **geometry3Sharp** (`HarmenGrosseDeters/geometry3Sharp`) | Local project (`1.1.0` fork of `1.0.324`) | **Boost Software License 1.0 (BSL-1.0)** | Exact booleans, lazy `ExactMesh` chains, `ExactMeshImprint`, `UVAtlasGenerator`, `ArapMeshDeformer`, `BiharmonicMeshDeformer`, connected components, AABB trees, `MeshWallThickness`, `MeshGeodesicDistance`, `MeshMeasurements`, `MeshRobustRepair` |
| **Godot Engine (.NET)** | `4.8.0-stable` | **MIT** | 3D rendering, GL Compatibility shaders, viewport, input, HUD |
| **.NET SDK** | `10.0` | **MIT** | C# runtime and build toolchain |
| **xUnit** | `2.9.3` | **Apache-2.0** | Headless unit and integration tests |
| **xunit.runner.visualstudio** | `2.5.4` | **Apache-2.0** | Visual Studio / `dotnet test` adapter |
| **Microsoft.NET.Test.Sdk** | `17.14.1` | **MIT** | Test host SDK |

All arena meshes, unit models, and procedural surface shaders are generated in code; zero external mesh or texture assets are committed.
