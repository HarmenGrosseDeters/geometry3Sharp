# Cleavestone

**Cleavestone** is an original turn-based tactics prototype built in C# on **.NET 10**, **Godot 4.8 .NET**, and **geometry3Sharp**, where the terrain itself is a mutable, exact-geometry combat resource.

Players command a four-hero asymmetric tactical squad (**Kael**, Vanguard; **Mira**, Sapper; **Vex**, Ranger; and **Orin**, Geomancer) against terrain-aware enemies (**Shieldbearer**, **Sentinel**, **Enemy Sapper**, **Pyromancer**, and the **Stone / Citadel Colossus** boss) across **five campaign arenas** (scaling up to the **60×60 m Iron Aqueduct Citadel** megastructure) plus a seeded **Custom Skirmish** generator (`30×30`, `48×48`, and `60×60 m`). Movement and targeting snap to a 1 m tactical grid, while terrain, high-ground modifiers, cover, line of sight, volume-conserving water flooding, steam smoke, cantilever collapses, rubble shattering, continuous collision sweeps, and UV-atlas overlays are computed directly from closed manifold triangle meshes (`g3.DMesh3`).

---

## Architecture

- **`src/Cleavestone.Core`** — Plain C# tactical & geometry library with **zero engine dependency**:
  - `Geometry/`: `MaterialKind`, `GeometryLog`, `TerrainMeshOps` (`ExactMeshBoolean` with `PreserveTriangleGroups`/`GroupOffsets`, explicit `BooleanResult`, lazy `ExactMesh` chains, `ExactMeshImprint`, `MeshPlaneCut` rubble shattering, `MeshOffset`/`MeshAlphaWrap` shells), `MeshDeformationOps` (`UVAtlasGenerator` unwrapping/packing, `ArapMeshDeformer`, `BiharmonicMeshDeformer`), `TerrainWorld` (unified multi-material `SolidTerrain` + `WaterMesh`), `ProceduralArenaBuilder` (`ExactMesh.Union` flush joints), `StructuralAnalysis`, `ElementalSimulation`, `TerrainAnalysis`.
  - `Rules/`: `GridCoord`, `Unit`, `HeroLoadouts` (focused 5-verb combat loadouts per hero archetype), `LineOfSight` (3-ray cover plus high-ground `+1 dmg / +2 m range` and low-ground `-1 dmg / -1.5 m range`), `GameState` (atomic Undo rollback on boolean failures, `+2 AP` environmental-kill refund, Dash, hazards, Spring-Cut traps, replay capture), `TerrainActions`, `ActionPreviewSimulator`, `EnemyAI` (enemies actively `Push` off ledges/water, `CutBridge` wooden/ice spans, `Burn` bridges, breach dikes, and take cover), `TurnSnapshot`, `CombatEvents`, `CampaignState`, `SaveLoadSystem`.
- **`src/Cleavestone.Godot`** — Godot 4.8 .NET presentation layer:
  - `MeshConverter`, `ProceduralAtlasBaker` (`512×512` in-memory PBR rune atlas), `ProceduralMaterials`, `EnvironmentDresser`, `ProceduralAudio`, `AnimationManager`, `GridOverlayRenderer`, `UnitVisualizer`, `HudController` (5-verb hero combat bar, separate utility/turn panel, explicit red `"Action failed: ..."` feedback banner, minimap, live profiler), and `MainController`.
- **`tests/Cleavestone.Tests`** — xUnit suite covering exact booleans, injected boolean failure & unclean-repair rollback, high-ground damage/range modifiers, per-hero verb loadouts, enemy push/cut/burn bridge behaviors, environmental-kill AP refunds, elemental combos, rubble shattering, continuous sweeps, `60×60 m` chunked citadel & skirmish determinism, v3 Save/Load, and bit-identical replay serialization.

---

## Screenshots

- [`docs/screenshots/p5_citadel_overview.png`](docs/screenshots/p5_citadel_overview.png) — 60×60 m Iron Aqueduct Citadel overview with elevation contours
- [`docs/screenshots/p5_aqueduct_breach.png`](docs/screenshots/p5_aqueduct_breach.png) — Sluice Gate breach flooding lower canyon and shocking wading defenders
- [`docs/screenshots/p6_uv_atlas_lens.png`](docs/screenshots/p6_uv_atlas_lens.png) — Live UV Atlas tactical lens (`[L]`) over boolean-carved Stone and Wood
- [`docs/screenshots/p6_colossus_arap_uv.png`](docs/screenshots/p6_colossus_arap_uv.png) — Stone Colossus ARAP stagger recoil with baked `[0, 1]²` rune atlas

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

## Controls & Hero Combat Loadouts

Each hero displays a dedicated **5-verb combat bar (`1`–`5`)**; utility and turn actions sit in a separate panel:

| Hero | Slot `1` | Slot `2` | Slot `3` | Slot `4` | Slot `5` / `F` |
|---|---|---|---|---|---|
| **Kael** (Vanguard) | `Move` | `Dig` (2 AP, harvest Earth) | `Blast` (4 AP, 2 m sphere) | `Push` (2 AP, slam/drop) | `Tremor` (3 AP, collapse & stagger) |
| **Mira** (Sapper) | `Move` | `Cut` (3 AP, slice span, `R` rot) | `Ignite` (2 AP, burn/steam) | `Shock` (3 AP, chain water) | `Phase Swap` (2 AP, LOS swap) |
| **Vex** (Ranger) | `Move` | `Shoot` (2 AP, 11 m rifle) | `Overwatch` (2 AP reaction) | `Spring-Cut Trap` (2 AP) | `Grapple` (2 AP, scale 9 m cliff) |
| **Orin** (Geomancer) | `Move` | `Raise` (2/3 AP wall/ramp) | `Freeze` (2 AP, 3×3 Ice) | `Tectonic Surge` (2 AP hill) | `Spire Bridge` (2 AP, 3 m stone) |

- **High Ground & Environmental Refunds:** Attacking from `>= 1.5 m` elevation advantage grants `+1` dmg and `+2.0 m` range; attacking `>= 1.5 m` uphill suffers `-1` dmg and `-1.5 m` range. Environmental kills refund `+2 AP`.
- **Utility & Camera Keys:** `R` Rotate shape/cut | `Z` Undo turn action | `G` Dash (`+3 AP`, 2-turn cooldown) | `C` Overview | `Space` End Turn | `Tab` Next hero | `L` Cycle tactical lenses | `F3` Live profiler | `F5`/`F9` Save/Load | `Esc` Pause | `H` Guide | `M` Mute | `WASD`/Arrows/Right-Drag/Wheel Camera.

---

## Dependencies & Licenses

| Dependency | Version | License | Purpose |
|---|---|---|---|
| **geometry3Sharp** (`HarmenGrosseDeters/geometry3Sharp`) | In-repo project (`geometry3Sharp_netstandard`) | **Boost Software License 1.0 (BSL-1.0)** | Exact booleans, lazy `ExactMesh` chains, `ExactMeshImprint`, `UVAtlasGenerator`, `ArapMeshDeformer`, `BiharmonicMeshDeformer`, connected components, AABB trees, `MeshWallThickness`, `MeshGeodesicDistance`, `MeshMeasurements`, `MeshRobustRepair` |
| **Godot Engine (.NET)** | `4.8.0-stable` | **MIT** | 3D rendering, GL Compatibility shaders, viewport, input, HUD |
| **.NET SDK** | `10.0` | **MIT** | C# runtime and build toolchain |
| **xUnit** | `2.9.3` | **Apache-2.0** | Headless unit and integration tests |
| **xunit.runner.visualstudio** | `2.5.4` | **Apache-2.0** | Visual Studio / `dotnet test` adapter |
| **Microsoft.NET.Test.Sdk** | `17.14.1` | **MIT** | Test host SDK |

All arena meshes, unit models, and procedural surface shaders are generated in code; zero external mesh or audio files are committed.
