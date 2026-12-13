# Cleavestone

**Cleavestone** is an original turn-based tactics prototype built in C# on **.NET 10**, **Godot 4.8 .NET**, and **geometry3Sharp**, where the terrain itself is a mutable, exact-geometry combat resource.

Players command a four-hero asymmetric tactical squad (**Kael**, Vanguard; **Mira**, Sapper; **Vex**, Ranger; and **Orin**, Geomancer) against terrain-aware enemies (**Shieldbearer**, **Sentinel**, **Enemy Sapper**, **Pyromancer**, and the **Stone / Citadel / Bell-Tower Colossus** boss) across **six campaign arenas** (scaling up to the **60×60 m Iron Aqueduct Citadel** megastructure and **40×40 m Vertical Spire Cavern** with 24 m relief) plus a seeded **Custom Skirmish** generator (`30×30`, `48×48`, and `60×60 m`). Movement and targeting snap to a multi-layer 1 m tactical grid (`GridNode(X, Z, Layer)` supporting under-bridge navigation and tunnels), while terrain, high-ground modifiers, cover, line of sight, volume-conserving water flooding, steam smoke, cantilever collapses, hinged pillar toppling, natural boulder rockfalls, sinkholes, geysers, rubble shattering, continuous collision sweeps, and UV-atlas overlays are computed directly from closed manifold triangle meshes (`g3.DMesh3`).

---

## Architecture

- **`src/Cleavestone.Core`** — Plain C# tactical & geometry library with **zero engine dependency**:
  - `Geometry/`: `MaterialKind`, `GeometryLog`, `TerrainMeshOps` (`ExactMeshBoolean` with `PreserveTriangleGroups`/`GroupOffsets`, explicit `BooleanResult`, lazy `ExactMesh` chains, `ExactMeshImprint`, `MeshPlaneCut` rubble shattering, `MeshOffset`/`MeshAlphaWrap` shells, `CreateFacetedRock`), `MeshDeformationOps` (`UVAtlasGenerator` unwrapping/packing, `ArapMeshDeformer`, `BiharmonicMeshDeformer`), `TerrainWorld` (unified multi-material `SolidTerrain` + `WaterMesh`, multi-layer `GetWalkableSurfaces`, traps & `OilCells`), `ProceduralArenaBuilder` (`ExactMesh.Union` flush joints, `SpireCavern` 24 m vertical arena), `NaturalTraps` (`NaturalBoulder`, `SinkholeTrap`, `ThermalGeyser`, connected oil slicks), `StructuralAnalysis` (plus hinged `TryToppleTallPillar`), `ElementalSimulation`, `TerrainAnalysis`.
  - `Rules/`: `GridCoord` & `GridNode`, `Unit` (`FloorLayer`, `IsHeavyUnit`), `HeroLoadouts` (focused 5-verb combat loadouts per hero archetype), `LineOfSight` (3-ray cover plus high-ground `+1 dmg / +2 m range` and low-ground `-1 dmg / -1.5 m range`), `GameState` (multi-layer pathfinding, shared `SquadBlastPool`, atomic Undo rollback on primary action boolean failures—while secondary post-action cascades like `StructuralAnalysis` / `NaturalTrapSimulation` use documented best-effort fallbacks in [`docs/LIBRARY_ISSUES.md`](docs/LIBRARY_ISSUES.md)—`+2 AP` environmental-kill refund, Dash, hazards, Spring-Cut traps, replay capture), `TerrainActions` (plus `DigTunnel`), `ActionPreviewSimulator`, `EnemyAI` (enemies actively `Push`, `CutBridge`, `Burn` bridges/oil, `TriggerTrap` boulder chocks, avoid primed hazards, and take cover), `TurnSnapshot`, `CombatEvents`, `CampaignState`, `SaveLoadSystem`.
- **`src/Cleavestone.Godot`** — Godot 4.8 .NET **Vulkan Forward+** presentation layer:
  - `MeshConverter`, `ProceduralAtlasBaker` (UV-atlas-baked rune & character armor textures), `ProceduralMaterials` (depth/screen-space refracted Beer-Lambert water shader, shoreline foam, normal-perturbed wet triplanar terrain PBR, `PgUp`/`PgDn` floor cutaway shader), `EnvironmentDresser` (sculpted `geometry3Sharp` canyon ridges and GPU `MultiMeshInstance3D` scree/reed scatter), `ProceduralAudio`, `AnimationManager` (cosmetic `RigidBody3D` debris bursts), `GridOverlayRenderer`, `UnitVisualizer` (multi-layer highlights), `HudController` (5-verb hero combat bar, separate utility/turn panel, `SquadBlastPool` display, explicit red `"Action failed: ..."` banner, minimap, live profiler), and `MainController` (ACES Filmic, SSAO, SSIL, SDFGI, Volumetric Fog, live trap visuals).
- **`tests/Cleavestone.Tests`** — xUnit suite (`98` tests) covering exact booleans, injected boolean failure & unclean-repair rollback, high-ground modifiers, per-hero verb loadouts, enemy AI trap/push/cut/burn behaviors, environmental-kill AP refunds, multi-layer verticality (`GetWalkableSurfaces`, `DigTunnel`), natural symmetric traps (boulders, sinkholes, geysers, connected oil), hinged pillar toppling, rubble shattering, `60×60 m` Citadel & `40×40 m` SpireCavern cleanliness/determinism, Save/Load, and bit-identical replay serialization.

---

## Screenshots

- [`docs/screenshots/p5_citadel_overview.png`](docs/screenshots/p5_citadel_overview.png) — 60×60 m Iron Aqueduct Citadel overview with elevation contours
- [`docs/screenshots/p5_aqueduct_breach.png`](docs/screenshots/p5_aqueduct_breach.png) — Sluice Gate breach flooding lower canyon and shocking wading defenders under Forward+ water refraction
- [`docs/screenshots/p6_colossus_arap_uv.png`](docs/screenshots/p6_colossus_arap_uv.png) — Stone Colossus ARAP stagger recoil with baked `[0, 1]²` rune atlas & UV-atlas hero armor
- [`docs/screenshots/p7_spire_cavern.png`](docs/screenshots/p7_spire_cavern.png) — 40×40 m Vertical Spire Cavern (`24 m` relief) with multi-floor Stone Viaduct, Rock Tunnel, perched Rockfall Boulders, and shared Squad Blast Pool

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
<path-to-godot-console.exe> --path demos\Cleavestone\src\Cleavestone.Godot --rendering-method forward_plus
```

---

## Controls & Hero Combat Loadouts

Each hero displays a dedicated **5-verb combat bar (`1`–`5`)**; utility and turn actions sit in a separate panel:

| Hero | Slot `1` | Slot `2` | Slot `3` | Slot `4` | Slot `5` / `F` |
|---|---|---|---|---|---|
| **Kael** (Vanguard) | `Move` | `Dig` (2 AP, harvest Earth) | `Blast` (4 AP, 2 m sphere) | `Push` (2 AP, slam/drop) | `Tremor` (3 AP, collapse & stagger) |
| **Mira** (Sapper) | `Move` | `Cut` (3 AP, slice span, `R` rot) | `Ignite` (2 AP, burn/steam) | `Shock` (3 AP, chain water) | `Phase Swap` (2 AP, LOS swap) |
| **Vex** (Ranger) | `Move` | `Shoot` (2 AP, 11 m rifle) | `Overwatch` (2 AP reaction) | `Spring-Cut Trap` (2 AP) | `Grapple` (2 AP, scale 9 m cliff) |
| **Orin** (Geomancer) | `Move` | `Raise` (2/3 AP wall/ramp) | `Freeze` (2 AP, 3×3 Ice) | `Tectonic Surge` (2 AP hill) | `Spire Bridge` (2 AP, 3 m stone) |

- **High Ground & Environmental Refunds:** Attacking from `>= 1.5 m` elevation advantage grants `+1` dmg and `+2.0 m` range; attacking `>= 1.5 m` uphill suffers `-1` dmg and `-1.5 m` range. Environmental kills refund `+2 AP`.
- **Utility & Camera Keys:** `R` Rotate shape/cut | `Z` Undo turn action | `G` Dash (`+3 AP`, 2-turn cooldown) | `C` Overview | `Space` End Turn | `Tab` Next hero | `L` Cycle tactical lenses | `PgUp`/`PgDn` Floor Cutaway (`2.6 m` / `7.2 m` / `12.0 m` / `All`) | `F3` Live profiler | `F5`/`F9` Save/Load | `Esc` Pause | `H` Guide | `M` Mute | `WASD`/Arrows/Right-Drag/Wheel Camera.

---

## Dependencies & Licenses

| Dependency | Version | License | Purpose |
|---|---|---|---|
| **geometry3Sharp** (`HarmenGrosseDeters/geometry3Sharp`) | In-repo project (`geometry3Sharp_netstandard`) | **Boost Software License 1.0 (BSL-1.0)** | Exact booleans, lazy `ExactMesh` chains, `ExactMeshImprint`, `UVAtlasGenerator`, `ArapMeshDeformer`, `BiharmonicMeshDeformer`, connected components, AABB trees, `MeshWallThickness`, `MeshGeodesicDistance`, `MeshMeasurements`, `MeshRobustRepair` |
| **Godot Engine (.NET)** | `4.8.0-stable` | **MIT** | 3D Vulkan `forward_plus` rendering (ACES, SSAO, SSIL, SDFGI, volumetric fog, refraction shaders), viewport, input, HUD |
| **.NET SDK** | `10.0` | **MIT** | C# runtime and build toolchain |
| **xUnit** | `2.9.3` | **Apache-2.0** | Headless unit and integration tests |
| **xunit.runner.visualstudio** | `2.5.4` | **Apache-2.0** | Visual Studio / `dotnet test` adapter |
| **Microsoft.NET.Test.Sdk** | `17.14.1` | **MIT** | Test host SDK |

All arena meshes, unit models, and procedural surface shaders are generated in code; zero external mesh or audio files are committed.
