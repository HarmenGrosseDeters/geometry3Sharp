# Incremental navigation: tiled CDT navmesh, clearance layers and flow fields for a changing world

Status: **proposal, design only, for owner review** (2026-12-31). No code. Tier M overall (non-exact code on top of the
public CDT and Clipper2); section 7 names the one part that would be tier L.
Consumer: the siege of lantern-lane (PR #177 of `HarmenGrosseDeters/lantern-lane`). Second and third users: the villa
`NavMesh2d` and the Vigil `LevelValidator` of the same repository, which already build CDT navmeshes by hand.

> [!IMPORTANT]
> Clean-room rule: this note touches 2D meshing. The implementation follows
> [MESHING2D_SPEC.md](MESHING2D_SPEC.md) and published papers only. Triangle / Triangle.NET code and the owner's quadtree
> are never read. An agent that has seen that code does not implement these items.

## 1. Problem

The siege changes its walkable world many times per wave: every impact, every terrain edit and every placed block. Today
(`SiegeNavGrid.cs` on PR #177):

- A grid of 128² cells of 4 m. Every block triangle is rasterized with two horizontal slices.
- Two Dijkstra passes per rebuild: an exact pass that treats walls as blocked, and an "approach" pass with a wall penalty
  of +450, so attackers walk to the wall that is cheapest to breach.
- Slope above 1.75 is impassable; the step cost is `step · (1 + waterPenalty + 0.65 · slope)`.
- A **global** rebuild runs on every impact, terrain edit and placed block, and the flow field reruns every 1.2 s. No
  timings exist for either.
- One shared field for all unit classes. Units are points with no radius, so a ram and an archer fit through the same
  1-cell gap.
- Grapplers and siege towers bypass navigation. `HasBreachOnFlank` samples the ideal ring polygon, not the real wall.
  Spawn and docking points are offsets from the ideal ring.
- 4 m cells give 4 m teeth along diagonal walls (the same effect `LIGNITE_EGO_GODOT_NOTES.md` reports for 2-4 m grids).

The villa `NavMesh2d` (lantern-lane) does Clipper2 difference → `Offset(-clearance)` → CDT, with its own Dijkstra and
funnel and a full rebuild on every change. The Vigil `LevelValidator` already uses Offset → Difference → CDT →
`NavMeshPath2d`. So the library path exists; what is missing is the incremental, cost-aware and multi-class part.

## 2. Library search (AGENT_WORKFLOW 3.1)

| Need | Building block | State |
|---|---|---|
| CDT of a polygon set | `ConstrainedDelaunayMesh2`, `ConstrainedMesh2` (immutable, `TryLocate`; `Neighbours` crosses interior subsegments) | public, clean-room |
| Path on a CDT | `NavMeshPath2d` (A* over triangles, exact funnel) | public; no costs, no clearance, no multi-source search |
| Union, difference, offset | `Clipper2Polygons` in the `geometry3Sharp.Clipper2` addon (`Union`, `Difference`, `Offset`; integer grid, exact on 2^k-scaled input) | public addon; the core library does not reference it |
| Footprints of 3D blocks | mesh slicing (`MeshPlaneCut` / slice loops) | public; no "footprint" helper |
| Incremental CDT (insert / remove constraints) | none; `ExactTriangulation2` is internal | missing, tier L |
| Geodesic distance | heat method, geodesics | `DMesh3` only; ignore interior constraints |
| Neighbour queries | `PointHashGrid2d<T>` (no all-in-radius query); `LooseQuadtree2d` (clean-room, merged #195; no move, no pair query) | public |
| Region labels | `Mesh2Region` | public |
| Multi-source cost field on a CDT, clearance per class, tiles | none | missing (grep over code and docs) |

## 3. How others solve it (prior art)

- **Recast/Detour TileCache** (Mononen, zlib licence): the world is cut into fixed tiles; a change rebuilds only the
  tiles it touches. Tile borders are fixed lines, so a rebuilt tile always matches its neighbours, and links across
  borders are recomputed for the touched tiles only. Obstacles are added as temporary cylinders or boxes.
- **Triangulation A\* / TRA\*** (Demyen and Buro 2006, "Efficient Triangulation-Based Pathfinding", AAAI): A* on the CDT
  triangles with a funnel; clearance per unit radius from triangle widths.
- **Local Clearance Triangulations** (Kallmann 2014, ACM TOG): refine the CDT so that each triangle's clearance can be
  read locally; one mesh serves all radii.
- **Flow-field tiles** (Emerson, "Crowd Pathfinding and Steering Using Flow Field Tiles", Game AI Pro 2013): one
  Dijkstra from the goal set gives every unit its direction; the field is split into tiles and only dirty tiles rerun.
- **Erosion per agent radius** (Recast, Unity NavMesh): one navmesh per agent type, built from the obstacles grown by the
  agent radius. This is the simple form of clearance, and the one proposed here first.

## 4. Proposal

### N1. Footprints from 3D blocks (tier M)

`MeshFootprint2`: slice a closed mesh at one or more heights (the siege uses two), union the loops with Clipper2 and
return a `GeneralPolygon2d` set. Deterministic: loops in a fixed order, Clipper2 on a 2^k grid.
This replaces the triangle rasterization of `SiegeNavGrid` and gives exact wall outlines instead of 4 m teeth.

### N2. Tiled CDT navmesh with local rebuild (tier M)

`TiledNavMesh2`: the world rectangle is split into fixed tiles (eg 32 m). Per tile:

1. Share a single fixed world `ClipperFrame` across all tiles (derived once from `world` bounds and passed via
   `Clipper2Options.Frame`) with `PreserveCollinear = true`. Pre-split obstacle edges on the shared tile border lines
   before per-tile Clipper2 clipping so independent calls do not round border intersections onto different grids or drop
   collinear border vertices.
2. Clip the obstacle polygons (N1 footprints, impassable slope polygons from `GAME_TERRAIN_INTEGRATION.md` E2, water) to
   the tile rectangle with Clipper2.
3. Walkable = tile rectangle minus obstacles; the tile rectangle edges are constraints.
4. CDT of the walkable polygons (`ConstrainedDelaunayMesh2`).

Border vertices are fixed by construction: every obstacle edge that crosses a tile border is cut once on the shared
grid/frame and fed identically to both neighbouring tiles, so their border segments match bit for bit. Links across
borders are matched by those shared points.

`Update(dirtyRegion)` rebuilds only the tiles that intersect the region and relinks their borders. No incremental CDT is
needed: a whole tile is cheap to rebuild, which is the Recast trade-off. Tiles are independent, so they can be built in
parallel and committed in tile order (deterministic).

### N3. Clearance layers per unit class (tier M on top of N2)

One tiled mesh per radius class: obstacles grown by `Offset(+r)` before the difference (as in the villa and in
`LevelValidator`). Slope limits per class (a ram is stricter than infantry) come in as different impassable-slope
polygons. The siege needs three or four classes, not one per unit.
Kallmann's single-mesh clearance is the later option if the number of classes grows.

### N4. Multi-source cost field on the triangle graph (tier M)

`NavMeshField2d`: a Dijkstra from a set of goal points over the triangle graph of N2, with a cost per triangle
(slope, water, a "breach" penalty for wall triangles in the approach pass) and per crossed edge. The result per
triangle: cost to goal and the exit edge. Units read their direction from their triangle and steer through the exit edge
(or run `NavMeshPath2d`'s funnel on the last stretch).

- Deterministic: a binary heap with ties broken by triangle id; the same field from the same input, bit for bit.
- Incremental: after a tile update, rerun the Dijkstra only if the changed tiles' cost bound could lower any cost (a
  standard decrease/increase key repair, Koenig and Likhachev's D* Lite idea, is the later option; a full rerun on the
  triangle graph is the first step, because the triangle graph is much smaller than the 128² grid).
- Reuses the existing public read members of `ConstrainedMesh2` (`Vertices`, `Triangles`, `Neighbours`,
  `TriangleLabels`, `Subsegments`). To keep the core library free of a Clipper2 addon dependency, core defines a
  read-only tile-graph interface (`INavMeshTileGraph`) consumed by `NavMeshField2d`, and `TiledNavMesh2` (in the
  Clipper2 addon) implements it.

### N5. Topology queries (tier M)

- Connected components that respect subsegments (two triangles across a wall edge are not connected).
- Region labels through `Mesh2Region` and a region adjacency graph. Game question: "which breach opens which district",
  "is the keep still sealed".

### N6. Off-mesh links (tier M)

Links between two navmesh points with a cost and a class mask: grappler ropes from the wall foot to the wall crown,
siege-tower docking from the tower stop to the crown. The crown points come from the wall footprint offsets (N1), not the
ideal ring. N4 treats a link as an extra edge.

## 5. Interface sketch

```csharp
public static class MeshFootprint2
{
    public static IReadOnlyList<GeneralPolygon2d> Slice(DMesh3 mesh, IReadOnlyList<double> heights, double gridScale);
}

// In core (next to NavMeshPath2d), avoiding any core -> Clipper2 addon dependency:
public interface INavMeshTileGraph
{
    bool TryLocate(Vector2d p, out NavTriangleRef t);
    // Triangle centroids, neighbours across unconstrained edges, and off-mesh links.
}

// In geometry3Sharp.Clipper2 addon:
public sealed class TiledNavMesh2 : INavMeshTileGraph
{
    public TiledNavMesh2(AxisAlignedBox2d world, double tileSize, double clearance);
    public void SetObstacles(int layer, IReadOnlyList<GeneralPolygon2d> polygons);   // footprints, slope, water
    public IReadOnlyList<Vector2i> Update(AxisAlignedBox2d dirty);                   // rebuilt tiles, sorted
    public bool TryLocate(Vector2d p, out NavTriangleRef t);
    public void AddLink(Vector2d a, Vector2d b, double cost, int classMask);
}

// In core (next to NavMeshPath2d):
public sealed class NavMeshField2d
{
    public NavMeshField2d(INavMeshTileGraph graph, Func<NavTriangleRef, double> triangleCost);
    public void Compute(IReadOnlyList<Vector2d> goals, CancellationToken ct = default);
    public bool TryDirection(Vector2d p, out Vector2d direction, out double costToGoal);
    public int Component(NavTriangleRef t);
}
```

The names are open.

## 6. Integration into the siege

| Today (PR #177) | With the proposal |
|---|---|
| 4 m raster of block triangles, 4 m teeth | Exact wall footprints (N1) as CDT constraints |
| Global rebuild on every impact, edit and block | `Update` of the 1-4 tiles the change touches (N2) |
| Flow field rerun every 1.2 s | Rerun after an `Update` only |
| One field for all classes, point units | One layer per radius class (N3) |
| Exact pass + approach pass with +450 wall penalty | The same two passes as two `NavMeshField2d` cost functions; the wall penalty is a triangle cost |
| `HasBreachOnFlank` samples the ideal ring | Component and region query on the real mesh (N5) |
| Grapplers and towers bypass navigation | Off-mesh links from the real crown (N6) |
| Spawn and docking points from the ideal ring | From footprint offsets |

Order in the game: build footprints off-thread after a destruction commit (see `GAME_DESTRUCTION_EDITS.md`, proposal),
update the dirty tiles, recompute the field, swap the field on the main thread. Terrain edits mark the brush rectangle
dirty.

## 7. Task brief

- **Goal:** the siege replaces `SiegeNavGrid` by a tiled CDT navmesh that updates locally and serves several unit classes.
- **Scope:** N1 to N6 as new public classes (all tier M). The parts that call Clipper2 (N1, N2, N3) go into the
  `geometry3Sharp.Clipper2` addon, because the core library does not reference it; `INavMeshTileGraph` and N4 to N6 live
  in the core next to `NavMeshPath2d` (reusing `ConstrainedMesh2`'s existing public `Vertices`, `Triangles`,
  `Neighbours`, `TriangleLabels` and `Subsegments`). Tests, a guide section and a docs example with a procedural ring
  wall and a breach.
- **Non-goals:** no change to upstream classes; no change to `ConstrainedDelaunayMesh2` output; no incremental CDT
  (constraint insert/remove inside one mesh would be tier L and needs `ExactTriangulation2`, which is internal); no
  steering or crowd simulation (stays in the game); no 3D navmesh (multi-level walls are out of scope; the crown is
  reached by links).
- **Interface:** section 5 (`MeshFootprint2`, `INavMeshTileGraph`, `TiledNavMesh2`, `NavMeshField2d`).
- **Acceptance:**
  - A tiled build equals a fresh build after any sequence of updates: same triangles per tile (bit-identical vertices,
    same order) for 200 random edits on a procedural ring wall.
  - Tile borders match: every border edge has exactly one partner, checked on every update (shared `ClipperFrame`,
    `PreserveCollinear = true`, pre-split border crossings).
  - Components equal a brute-force flood fill on a fine raster (0.25 m) of the same walkable polygons, away from
    features smaller than the raster.
  - `NavMeshField2d` costs and exit edges equal a brute-force reference Dijkstra on the same triangle dual graph bit for
    bit on 100 random queries; for unit cost, the exact Euclidean funnel length from `NavMeshPath2d` satisfies
    `funnelLength <= fieldCost + startTriRadius + goalTriRadius` on all 100 queries.
  - Invariance over `Similarity.All()` at 2^k scales, reuse (update twice), repeated runs equal.
  - Speed, to be measured first (no numbers exist today): a local update of 1-4 tiles at most 5 ms and a field rerun at
    most 5 ms on a 512 m world (median of 5, machine named). Before/after against `SiegeNavGrid` from the
    `tools/SiegeMeasure` tool of lantern-lane PR #179.
- **Sources:** Mononen (Recast, concepts), Demyen and Buro 2006, Kallmann 2014, Emerson 2013, Koenig and Likhachev 2002.
  List in the matching `docs/sources/<domain>.md` catalog (indexed by `docs/SOURCES.md`).
- **Clean room:** MESHING2D_SPEC and papers only; no Triangle / Triangle.NET code.
- **Budget and stop rule:** N1 + N2 in one session and one PR; N3 to N6 in a second. Stop and report if matched borders
  need a tolerance.
- **Report:** one PR per step, independent review (non-exact classes, new public API, clean-room check).

## 8. Open questions for the owner

1. Is a tiled rebuild (Recast-style) acceptable, or is a true incremental CDT (tier L, needs `ExactTriangulation2`
   public or a new internal API) wanted later?
2. How many unit classes should the library support per mesh: erosion per class (simple, N3) or Kallmann's local
   clearance (one mesh, more work)?
3. Should `NavMeshField2d` live next to `NavMeshPath2d`, or is the flow field game code that only needs the triangle
   graph accessor?
