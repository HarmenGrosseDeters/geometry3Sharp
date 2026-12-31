# Terrain in the siege: integrating the existing terrain stack and the extensions a game needs

Status: **proposal, design only, for owner review** (2026-12-31). No code. Part A is game-side integration; all new
public library items in part B are tier M (sections 4, 5 and 8).

> [!IMPORTANT]
> The terrain roadmap is closed and parked by owner decision (2026-11). This note does not reopen it on its own. Part A
> only uses what exists or is in open PRs; part B lists new library work that needs an explicit owner decision per item.

Consumer: the siege of lantern-lane (PR #177 of `HarmenGrosseDeters/lantern-lane`). Related open library PRs: #4725
(`TerrainTilePyramid.UpdateRegion`), #4753 (Godot terrain interop and 3D Tiles), #4757 (`TerrainBuildingPad`,
G3EXP008).

## 1. Problem

The siege terrain (`SiegeTerrain` on PR #177) is a 129² grid of 4 m cells with two height layers (`Ground` and `Rubble`,
both `double[,]`). Today:

- **Dig and raise** use a smoothstep brush and return a nodal volume estimate, which the game ignores. Every brush stroke
  costs a flat 2 m³, and digging credits no earth back. There is no earth economy.
- **Rubble mounds** (`AddRubbleMound`) cap at 2.2 m / 4.0 m and silently drop the volume above the cap.
- **Basins** (`AnalyzeBasins`: `TerrainGridTin` with eps 0.75, then `TerrainBasins`) run once at start, so a flooded
  moat, a dam breach or a dug trench never updates the forecast.
- **Water** is one-way coupled (terrain → water) and is not checked against the basin volumes.
- **Rendering:** the terrain mesh is rebuilt whole every 0.08 s when dirty (see `GAME_GODOT_BRIDGE.md`, proposal).
- **Navigation** reads slope per cell (see `GAME_NAVMESH_INCREMENTAL.md`, proposal).
- 4 m cells are coarse for trenches and ramparts.

## 2. Library search (AGENT_WORKFLOW 3.1)

| Need | Building block | State |
|---|---|---|
| Grid → TIN | `TerrainGridTin` from a `HeightGrid`, with `TerrainBreakline` input (513² in 0.84-1.64 s; no 129² timing) | public |
| Basins, spill, fill level | `TerrainBasins` (`SpillLevel`, `SpillVertex`, `VolumeBelow`, `Capacity`, `TryLevelForVolume`) | public |
| Tiles and local updates | `TerrainTilePyramid` (`G3EXP006`); `UpdateRegion` (2049² on a Ryzen 3500U: 97 ms for an interior region vs 11-13 s full, from the PR) | public experimental; `UpdateRegion` is PR #4725 |
| Building pads | `TerrainBuildingPad` (grid cone envelope, exact cut/fill volumes) | PR #4757, G3EXP008 |
| Godot tiles, seam-exact normals | `GodotTerrainTileInterop`, `TerrainTileNormals` (`G3EXP006`) | PR #4753 |
| Contours, profiles | `TerrainContours`, `TerrainProfile` | public |
| Slope checks | `Slope.IsNotSteeper` (public, exact per-triangle check); `SlopeMap` (internal) | public / internal |
| Mass-conserving dump, talus relaxation | none in the library; the lignite demo has `DumpHeap` / `DumpTerrace` repose code | missing |
| Viewshed | none | missing |
| Flow direction / accumulation | none | missing |
| Ballistic reach | none (see `GAME_COLLISION_PROJECTILES.md`, proposal) | missing |

## 3. How others solve it (prior art)

- **Cut/fill:** civil-engineering tools compute earthwork volumes as the integral of the height difference over the
  edited triangles (prismoidal or exact triangular prisms).
- **Thermal erosion / talus:** Musgrave, Kolb and Mace 1989, "The Synthesis and Rendering of Eroded Fractal Terrains"
  (SIGGRAPH): move material from a cell to lower neighbours while the slope exceeds the talus angle; mass conserving.
- **Viewshed:** Franklin and Ray 1994 ("Higher isn't necessarily better", R2 / R3 on the gridline linear-interpolation
  model); Van Kreveld 1996 (radial sweep, O(n log n), on the **flat-cell** model—differs from R3); Fishman, Haverkort
  and Toma 2009 ("Improved visibility computation on massive grid terrains", ACM SIGSPATIAL; see also Haverkort and Toma
  2018, `arXiv:1810.01946`) for front-to-back horizon merging matching R3's linear-interpolation model; De Floriani and
  Magillo 2003 ("Algorithms for Visibility Computation on Terrains: A Survey", Environment and Planning B); Laura Toma
  2026 ("Visibility on Terrains", `arXiv:2610.00796`, invited chapter to the Encyclopedia of GIS).
- **Flow:** O'Callaghan and Mark 1984 (D8); Tarboton 1997 (D∞); Barnes, Lehman and Mulla 2014 ("Priority-flood", depression
  filling in O(n log n)). SAGA GIS implements all three (**GPL-2.0+ modules / LGPL core; concepts only — never read or
  port code**).

## 4. Proposal, part A: integrate what exists (game side, with small library helpers)

### T1. Exact earth economy (game; optional helper is tier M)

Every dig, raise and dump computes its exact cut and fill volume (the integral of the height change over the grid's
triangles, with the same `(i, j)-(i+1, j+1)` diagonal as `HeightGrid.BuildMesh`, not the adaptive TIN diagonals).
Digging credits earth to the player; raising costs it; the brush returns the volume it really moved. In PR #4757,
`TerrainBuildingPad`'s per-triangle volume helper is `private` (only pad `CutVolume`/`FillVolume` are public), so
brush edits either use the already-public `TerrainVolumeDifference` or add a small public grid-delta volume helper on
`HeightGrid` (tier M if added to the library).

### T2. Live basins off-thread (game)

After a terrain edit, recompute `TerrainGridTin` + `TerrainBasins` off the main thread (on the dirty region's tiles once
T3 is in), then swap. Forecasts for the player: "this moat fills to level h at volume V" (`TryLevelForVolume`), "it will
spill here" (`SpillVertex`). The water simulation is checked against the basin volumes in a test (the water in a closed
basin equals `VolumeBelow` at the simulated level, within the sim's tolerance).

### T3. Finer grid with tiles (game; needs #4725)

Move to a 1 m grid (513²) split into 4×4 tiles in a `TerrainTilePyramid`; edits call `UpdateRegion`. Timing at 513² and
129² must be measured first; the only numbers today are at 2049² (above).

### T4. Building pads for block placement (game; needs #4757)

Placing a tower or a block on uneven ground cuts and fills a pad with `TerrainBuildingPad`; the cost is the exact
volume (T1).

### T5. Minimap contours and aiming profiles (game)

`TerrainContours` for the minimap (rebuilt per dirty tile); `TerrainProfile` along the aiming line for the trajectory
preview, combined with the first hit from `GAME_COLLISION_PROJECTILES.md` (proposal).

### T6. Walls and the dam crest as breaklines (game)

Wall feet and the dam crest go into the TIN as `TerrainBreakline` input (supported by `TerrainGridTin` today), so
basins and slopes follow them exactly instead of a 4 m staircase.

## 5. Proposal, part B: new library extensions (each needs an owner decision)

### E1a. Mass-conserving dump (tier M)

`TerrainDump`: place a volume V at a point as a cone of a given repose angle on the existing ground (the envelope
max(ground, apex − d·tan α)), and find the apex height by bisection so that the added volume equals V within a
tolerance. Replaces `AddRubbleMound`, which loses volume at its caps. The same envelope idea as `TerrainBuildingPad`.

### E1b. Thermal relaxation (tier M)

Musgrave-style talus relaxation in a region: move material to lower neighbours while the slope exceeds the repose
angle; exactly mass conserving (integer-scaled heights or compensated sums); deterministic sweep order. Use: undercut
ramparts and trenches slump, rubble settles.

### E2. Walkability polygons per class (tier M)

From `Slope.IsNotSteeper` per triangle and a slope limit per unit class, return the unwalkable region as polygons
(merged triangles), the input to the navmesh layers of `GAME_NAVMESH_INCREMENTAL.md` (proposal).

### E3. Grid viewshed (tier M)

Visible cells from an eye point (height above ground) on the grid's linear-interpolation model: R3 as the exact
reference, and a front-to-back horizon-merging algorithm on the same linear-interpolation model (Fishman, Haverkort and
Toma 2009) as the fast path. Van Kreveld's flat-cell radial sweep is not used as the fast path because its visibility
model differs from R3. Use: fog of war, archer coverage, "which towers see the gate".

### E4. Ballistic reach region (tier M)

For a launcher with a speed and an elevation range: the polygon of ground points reachable without hitting the terrain
on the way (sampled azimuths, first hit from `GAME_COLLISION_PROJECTILES.md` C1). Use: the range ring shows the real
reach, including dead ground behind hills.

### E5. Flow and depressions (tier M)

D8 and D∞ flow directions and accumulation with priority-flood filling, consistent with `TerrainBasins` (the filled
levels equal its spill levels). Use: where rain and a dam breach flow, which trenches flood first.

## 6. Interface sketch (part B)

```csharp
// Unlike TerrainBuildingPad (which never mutates its input HeightGrid), TryDump mutates grid in place on Ok;
// callers needing rollback or snapshots pass a copy.
public static class TerrainDump
{
    public static TerrainDumpStatus TryDump(HeightGrid grid, Vector2d at, double volume, double reposeAngleDeg,
                                            double tolerance, out double apex, out AxisAlignedBox2i changed,
                                            CancellationToken ct = default);
}

public static class TerrainViewshed
{
    public static TerrainViewshedStatus Compute(HeightGrid grid, Vector2d eye, double eyeHeight, double maxRange,
                                                out bool[,] visible, CancellationToken ct = default);
}

public static class TerrainFlow
{
    public static TerrainFlowStatus Compute(HeightGrid grid, FlowMethod method, out TerrainFlowResult result,
                                            CancellationToken ct = default);   // D8 / DInfinity
}
```

`HeightGrid` is the grid type `TerrainGridTin` already takes; the names are open.

## 7. Integration into the siege

| Today (PR #177) | With the proposal |
|---|---|
| Flat 2 m³ per stroke, digging credits nothing | Exact cut/fill per edit; digging earns earth (T1) |
| `AddRubbleMound` loses volume above its caps | Mass-conserving dump (E1a); undercut slopes slump (E1b) |
| Basins once at start | Live basins and fill/spill forecasts (T2) |
| Water not checked | Water tested against basin volumes (T2) |
| 129² grid of 4 m, whole rebuild | 513² of 1 m in tiles with `UpdateRegion` (T3) |
| Blocks placed on raw ground | Building pads with exact cost (T4) |
| No minimap contours, no aiming profile | Contours and profiles (T5) |
| Walls as 4 m staircases in the terrain | Breaklines (T6) |
| Slope per cell for navigation | Walkability polygons per class (E2) |
| No line of sight | Viewshed for fog of war and coverage (E3) |
| Range ring ignores terrain | Ballistic reach region (E4) |
| Water only from basins | Flow paths and flooding order (E5) |

## 8. Task brief

- **Goal:** the siege terrain conserves earth, keeps its basin forecasts live and updates locally; the library gains the
  extensions the owner chooses from part B.
- **Scope:** part A is game work on PR #177's successors, using existing classes and the open PRs once merged. Part B:
  one library class per chosen item (`mesh_ops/` next to `TerrainBasins`), tests, guide sections, docs examples.
- **Non-goals:** no change to the behaviour of existing terrain classes; no reopening of the parked roadmap without the
  owner; no hydraulic erosion; no change to exact code.
- **Interface:** section 6 (`TerrainDump`, `TerrainViewshed`, `TerrainFlow` with status enums and cancellation).
- **Acceptance (part B):**
  - E1a: the added volume equals V within the tolerance for 1 000 random dumps on random terrain; zero volume changes
    nothing; dumping into a pit fills it first.
  - E1b: total volume unchanged bit for bit (integer-scaled) or within 1e-12 relative; after relaxation no slope exceeds
    the repose angle; the same result for the same input and sweep order.
  - E2: the union of walkable and unwalkable polygons covers the grid exactly; each triangle is classified as
    `Slope.IsNotSteeper` says.
  - E3: the horizon-merging fast path equals R3 on 100 random terrains and eye points (R3 as the reference on the same
    linear-interpolation model); a flat plane is fully visible; a wall hides the cells behind it.
  - E4: every reported reachable point is hit by a shot whose first hit is that point (checked with C1); points behind a
    ridge are excluded.
  - E5: on a terrain with known depressions the filled levels equal `TerrainBasins` spill levels; accumulation on a
    tilted plane equals the analytic upslope area.
  - Invariance over the grid's symmetry (90° rotations and mirrors at 2^k scales), reuse, repeated runs equal.
  - Speed, to be measured first: each part B item on a 513² grid (median of 5, machine named).
- **Sources:** Musgrave et al. 1989, Franklin and Ray 1994, Van Kreveld 1996, Fishman, Haverkort and Toma 2009,
  Haverkort and Toma 2018 (`arXiv:1810.01946`), De Floriani and Magillo 2003, Laura Toma 2026 (`arXiv:2610.00796`),
  O'Callaghan and Mark 1984, Tarboton 1997, Barnes et al. 2014. SAGA GIS: GPL-2.0+/LGPL, concepts only — never read or
  port code. The lignite demo's repose code may be reused only if its own sources allow it. List in the matching
  `docs/sources/<domain>.md` catalog (indexed by `docs/SOURCES.md`).
- **Budget and stop rule:** one session and one PR per chosen part B item. Stop and report if a part B item cannot
  match its reference oracle without per-case tuning or exceeds 100 ms on a 513² grid.
- **Report:** one PR per item, independent review (non-exact classes, new public API).

## 9. Open questions for the owner

1. The terrain roadmap is parked. Which part B items, if any, may the library take on for the game (E1a, E1b, E2, E3,
   E4, E5)?
2. Should the game wait for #4725, #4753 and #4757 before part A, or start T1, T2, T5 and T6 now (they need no open PR)?
3. Should part B items live in the core next to `TerrainBasins`, or in a separate terrain-for-games area?
