# Collision and projectiles: ballistic sweeps, contacts, broadphase and colliders for the siege

Status: **proposal, design only, for owner review** (2026-12-31). No code. Tier M (non-exact code that calls exact
predicates; section 7 names the parts that would be tier L if chosen).
Consumer: the siege of lantern-lane (PR #177 of `HarmenGrosseDeters/lantern-lane`).

## 1. Problem

The siege has no in-flight collision. Today (PR #177, `src/LanternLane.Vigil.Core/Siege/` and
`src/LanternLane.Vigil.Godot/Siege/`):

- **Shots** follow a scripted lerp-plus-parabola arc from the engine to the planned target. Nothing on the way is tested:
  a shot passes through a tower that stands in front of the target, and the impact always lands at the planned point.
  `HitsWall` comes from the mouse raycast at aiming time.
- **Wall raycast:** `SiegeWall.Raycast` tests block AABBs only and returns no normal, so a hit on a rotated block is off
  by up to half the block diagonal, and craters cannot be oriented by the surface.
- **Flung units** use explicit Euler with a discrete ground test, so a fast unit can tunnel through a thin wall or a
  steep slope.
- **Proximity queries** (`SiegeUnits.cs`): Wave 5 spawns 97 non-boss enemies plus 1 `BossTitan` (98 enemies), with up
  to 24 defenders and 12 archers. `ApplySplash` is a single O(n) loop per boulder impact (not O(n²) and not per tick).
  Aura loops scan enemies only per aura-bearing enemy (4 `WarShaman` in Wave 5 → ~392 checks/tick; `BossWarlord` appears
  in Wave 3), `StepArchers` scans up to 12 × 98 ≤ 1 176 checks when off cooldown, and defender-vs-enemy scans up to
  24 × 98 ≈ 2 352 checks. True O(n²) growth mainly matters in endless waves or domino checks; no timings exist yet.
- **Rubble colliders:** each rubble piece gets one `ConvexHull3` as a Godot `ConvexPolygonShape3D`, capped at
  `MaxLiveBodies` = 140. A concave piece rests on its hull (floats over notches). There is no terrain collider; the
  ground is a manual height clamp.

## 2. Library search (AGENT_WORKFLOW 3.1)

| Need | Building block | State |
|---|---|---|
| Ray vs mesh | `DMeshAABBTree3.FindNearestHitTriangle` (exact hit triangle) | public, upstream |
| Linear CCD | Tight Inclusion CCD, exact CCD, `MeshSweepCollision` | public; **linear motion only**; no contact point or normal |
| Curved trajectories | none; explicitly a non-goal of the CCD design (`CCD.md`) | missing |
| Moving broadphase | `MovingBoxTree` | internal |
| 2D neighbours | `PointHashGrid2d<T>` (no all-in-radius query, no pair query); `LooseQuadtree2d` (clean-room, no move, no pair query) | public |
| Convex hull 3D | `ConvexHull3` | public |
| Convex decomposition | `MeshConvexDecomposition` | public; seconds per mesh, bake time only |
| Height-field ray | none in the library (the terrain PRs add sampling, not ray marching) | missing |
| Godot collider export | `GodotCollisionData` (`FromConvexHull`, `FromConvexDecomposition`, `FromConvexMeshes`, `ToConcaveTriangleSoup`) in `addons/geometry3Sharp.Godot` | public addon; the siege does not use the addon |

## 3. How others solve it (prior art)

- **Ericson 2005, "Real-Time Collision Detection"** (Morgan Kaufmann): swept spheres, conservative advancement, uniform
  grids for broadphase with sorted cells, and the "inflate by the chord error" trick for curved paths.
- **Ferguson et al. 2021, "Intersection-free Rigid Body Dynamics"** (SIGGRAPH): rigid motion is curved, so they bound the
  deviation of the curved trajectory from its chord and subdivide; the same conservative idea as C1 below.
- **Game engines** (Godot, Unity, Unreal): projectiles are usually stepped as short linear segments per physics tick
  (raycast per segment). This tunnels only if a segment skips a thin object between ticks; it never bounds the chord
  error.
- **Brian Mirtich 1996, conservative advancement**: advance by the distance divided by a bound on the speed; the
  standard way to get a time of impact for non-linear motion.
- **Uniform grid broadphase** (Teschner et al. 2003, "Optimized Spatial Hashing for Collision Detection of Deformable
  Objects"): hash cells, sorted output for determinism.

## 4. Proposal

### C1. `BallisticSweep`: a sphere along a parabola (tier M)

Input: start point, velocity, gravity, radius, time span, and targets (a `DMeshAABBTree3` per mesh, a height field).

Method: split the span into steps of length Δt. A parabola deviates from its chord by at most |g|·Δt²/8 (the maximum
of the quadratic term over the step). So a sphere of radius `r + |g|Δt²/8` swept linearly along the chord contains the
curved sweep. Test the inflated linear sweep per step (AABB tree query on the chord's box, then sphere-triangle). On a
candidate hit, run **ordered recursive interval subdivision with backtracking** (as in Ferguson et al. 2021): explore
the left half `[a, m]` first; return a hit only once the interval is narrowed to at most `timeTolerance`; if `[a, m]`
proves clear under its tighter chord bound, backtrack and explore `[m, b]` (naive single-branch bisection can chase a
false positive on the left and miss a real hit on the right).

Output: time-of-impact bracket `[t0, t1]` (no hit before `t0` is guaranteed), contact point, surface normal, triangle id
and target id. Conservative: it may report a hit slightly early (inside the bracket), never miss one.

The height field target uses the same chord test against the cells under the chord (a 2D DDA over the grid,
Amanatides and Woo 1987), with each cell split into two triangles in the same diagonal as the terrain mesh.

### C2. Contact point and normal for linear sweeps (tier M)

An additive helper next to `MeshSweepCollision` that, given a reported time of impact, returns the contact point and
normal (closest feature pair at `t0`). Does not change the existing result; floating point, documented as such.

### C3. Broadphase queries (tier M)

Additive queries on the 2D point grid: `FindAllInRadius(p, r)` and `FindAllPairs(r)`, output sorted by id so the game
loop is deterministic. Units move every tick, so the grid is rebuilt per tick (O(n)), which is cheaper than moving items
for 120 units. Measure the current `SiegeUnits.cs` loop cost first (Step 0 upper bound) before optimizing.

> [!NOTE]
> `LooseQuadtree2d` is clean-room code ([QUADTREE2D_SPEC.md](QUADTREE2D_SPEC.md)). Adding queries to it is clean-room
> work too; the owner decides whether C3 goes into `PointHashGrid2d<T>` (upstream class, additive only) or into a new
> grid class.

### C4. Colliders (game side; addon axis-frame helper is tier M in `GAME_GODOT_BRIDGE.md`)

- **Pre-fractured cells as exact colliders.** A `SolidFracture` piece (see `GAME_DESTRUCTION_EDITS.md`, proposal) is
  guaranteed convex **only when all three preconditions hold**: convex input block, `Roughness == 0`, and
  `MinPieceFraction == 0` (the default `MinPieceFraction = 0.01` merges small adjacent cells into potentially non-convex
  pieces). Verify with `ConvexHull3.IsClosedMeshConvex` and fall back to convex hull or `MeshConvexDecomposition` when
  false, since `GodotCollisionData.FromConvexMeshes` passes raw vertices straight to `ConvexPolygonShape3D`.
- **Terrain collider.** Export the terrain tiles as Godot `HeightMapShape3D` or as concave shapes
  (`GodotCollisionData.ToConcaveTriangleSoup`), from lantern-lane's terrain grid or from `TerrainTilePyramid` tiles
  after #4725, so rubble rests on the real ground instead of a manual clamp.
- **Shared axis frame.** Both `GodotCollisionData` helpers must accept `GodotAxisFrame` (see `GAME_GODOT_BRIDGE.md`,
  proposal, G1) so Z-up colliders align with Z-up render meshes.
- **Intact concave blocks** (gates, crenellated crowns from `GAME_PROCEDURAL_CONTENT.md`, proposal): decompose at bake
  time with `MeshConvexDecomposition` and store the parts in the bake (see `GAME_DETERMINISTIC_ASSETS.md`, proposal).

## 5. Interface sketch

```csharp
public sealed class BallisticSweep
{
    public BallisticSweep(Vector3d gravity, double radius, double timeTolerance);
    public void AddTarget(int id, DMeshAABBTree3 tree);
    public void AddHeightField(int id, IHeightField field);
    public bool TryFirstHit(Vector3d p0, Vector3d v0, double tMax, out BallisticHit hit);
}

public readonly struct BallisticHit
{
    public double T0 { get; }  public double T1 { get; }
    public Vector3d Point { get; }  public Vector3d Normal { get; }
    public int TargetId { get; }  public int TriangleId { get; }
}
```

The names are open.

## 6. Integration into the siege

| Today (PR #177) | With the proposal |
|---|---|
| Scripted arc; impact at the planned target | `TryFirstHit` per shot at launch (and again if the world changes in flight); the impact lands where the shot hits |
| `SiegeWall.Raycast` on AABBs, no normal | `FindNearestHitTriangle` on the block trees; normal from the triangle |
| Crater orientation from the planned direction | From the hit normal and the incoming velocity |
| Flung units: Euler, discrete ground test | Ballistic flight with `TryFirstHit` against walls and terrain |
| Linear scans per impact / caster / archer (splash O(n) per hit; O(n²) growth in endless waves) | Grid queries (C3), id-sorted |
| Rubble on hulls, ground clamp | Exact cell colliders and a terrain collider (C4) |

Gameplay effects: towers and rubble shield what is behind them; a shot aimed at the gatehouse can hit the barbican in
front; the aiming preview can show the real first hit (with `TerrainProfile` from `GAME_TERRAIN_INTEGRATION.md`,
proposal).

## 7. Task brief

- **Goal:** the siege can ask "where does this shot hit first" exactly enough to never miss a wall, and run its proximity
  queries in O(n).
- **Scope:** Step 0 measures current `SiegeUnits.cs` proximity-query time (upper-bound check per `AGENT_WORKFLOW.md`
  §3) before building C3. C1 to C3 are new public classes or additive methods (tier M), with tests, a guide section and
  a docs example with a procedural wall and a mortar arc. C4 is game work with addon helpers (axis frame tracked in
  `GAME_GODOT_BRIDGE.md`).
- **Non-goals:** no change to upstream classes' results; no change to exact CCD code (a curved exact CCD would be tier L
  and is out of scope); no rigid-body dynamics; no drag or wind (gravity only; a later extension).
- **Interface:** section 5 (`BallisticSweep`, `BallisticHit`).
- **Acceptance:**
  - Analytic cases: a parabola against a plane, a sphere and a box; the time of impact equals the analytic root within
    the tolerance, the normal within 1e-9.
  - Never a miss: 10 000 random shots against a procedural wall and terrain; every hit found by a fine-step reference
    (1e-4 s linear steps) is found by `TryFirstHit` with `T0` at or before the reference time.
  - Grazing shots: a sphere that passes a box edge at distance `r + ε` and `r − ε` (miss and hit), with
    `ε > |g| · timeTolerance² / 8` (plus rounding slack) or an exact-distance check inside the final bracket.
  - Broadphase: all-in-radius and pair sets equal brute force on 1 000 random sets, in the same sorted order.
  - Invariance over `Similarity.All()` (rotations of gravity included), reuse, repeated runs equal.
  - Speed, to be measured: about 0.2 ms per shot against a wall of 64 blocks plus a 129² height field (median of 5,
    machine named); before/after on the siege numbers from lantern-lane PR #179's `tools/SiegeMeasure`.
- **Sources:** Ericson 2005, Ferguson et al. 2021, Mirtich 1996, Amanatides and Woo 1987, Teschner et al. 2003. List in
  the matching `docs/sources/<domain>.md` catalog (indexed by `docs/SOURCES.md`).
- **Budget and stop rule:** C1 in one session and one PR, C2 and C3 in one more. Stop and report if the conservative bound
  needs more than 64 steps per typical shot.
- **Report:** one PR per step, independent review (non-exact classes, new public API, clean-room check if C3 touches the
  quadtree).

## 8. Open questions for the owner

1. Should C3's queries go into the upstream `PointHashGrid2d<T>` (additive) or into the clean-room `LooseQuadtree2d` (an
   agent that has not seen the owner's quadtree must implement them)?
2. Is a conservative (floating-point, bracketed) ballistic sweep enough, or is an exact curved CCD wanted later (tier L,
   a non-goal of `CCD.md` today)?
3. Should the height-field ray (C1) live in the terrain area, which is parked, or in the collision area?
