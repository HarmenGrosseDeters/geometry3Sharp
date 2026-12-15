# Exact Boolean digging in the lignite demo

Status: implemented in `demos/LigniteDesktop/ExactDigWorld.cs` (default dig mode; the height-grid cut stays as `DigMode.HeightGrid`). Pre-registration and results: issue #2838.

## 1. Model

- The ground is a uniform 2D grid of chunk columns of `ExactDigWorld.ChunkCells` x `ChunkCells` samples of the 1 m DGM grid (16 m by default). Each chunk is a closed solid: the triangulated top surface through the samples, four vertical walls on the seam planes `x, y = k * ChunkCells + 0.5`, and a flat bottom at `ZMin`. Neighbours share their border sample column, so their walls lie in one plane and have the same polygon before any cut.
- The chunk solids are the truth. The height grid is a derived view (highest surface above each sample), kept for the renderer, the planner, flow and slope tools.
- A cut is the exact difference chunk minus cutter (`ExactMeshBoolean`, `Operations.Difference`) for every chunk whose footprint columns can hold material above the cutter floor, in parallel. The cutter is the wheel's reach envelope: the sector of the ring `rIn..rOut` from the floor up to `floor + window`, with the face leaning back at the batter beyond `rOut` (the same envelope as the grid cut).
- The cut is atomic: if one chunk's Boolean fails, a result is not clean, or a seam disagrees, nothing is committed, the grid cut is made instead, and the record says so (`DigCutRecord.FellBack`, `DgmTileStore.FallbackCuts`, telemetry panel, MCP `get_simulation_state` and `get_dig_log`).
- A cut whose result would be physically impossible is refused whole, with no grid fall-back (section 5).

## 2. Seams identical by construction

A seam vertex of a cut chunk is a point on its seam plane that is a vertex of a seam face (a triangle with three vertices on the plane). Exactly, it is an intersection of features both chunks share: the seam polygon's edges (including its top edge, which is the common border column of the top surfaces), the cutter's edges and faces. Both chunks compute the same exact rational point, so rounding to the nearest double gives the same double.

Rounding and repair break that in five ways, all seen on the Hambach block; each is excluded:

1. **A per-chunk repair after the rounding.** `ExactMeshBoolean.SafeRounding` repairs each result on its own, so it can contract a short edge at the seam in one chunk only. Seen on the Hambach block: a cutter face passing 0.5 mm from the point where a seam meets a sample row gave one chunk two intersection points 0.5 mm apart, and the repair moved the seam vertex in that chunk only (51 of 525 cuts carried a mismatch). The dig therefore takes the nearest-double result (`SafeRounding = false`) and runs `MeshRoundingRepair` itself with `FixedVertexF` = the chunk's seam-plane vertices and `FixedHard`, so no edit moves or removes a seam vertex. Crossings the rounding makes are repaired away from the seams (the 250-cut replay: 192 crossing pairs, all repaired); touching at shared positions (`SharedPositionsTouch`) is an exact contact, not a defect; slivers the fixed vertices keep are counted (`ChunksWithTinyTriangles`) and are pieces of the exact solid, not defects.
2. **A repair edit next to the seam.** Fixed seam vertices are not enough: contracting an edge from a vertex a fraction of a millimetre off the seam into a seam vertex turns the sliver next to it into a new seam triangle in one chunk only (same vertices, seam area +9e-6 m2). Every edge at a seam vertex is locked too (`LockedEdgeF`).
3. **A sub-ulp point rounded onto the seam, and rounding twins.** An exact point a sub-ulp off the seam rounds onto it in one chunk only while its partner in the other chunk lands a few ulps away; two exact points a few ulps apart swap their order and fold the seam face (a coplanar overlap the repair cannot remove with the seam fixed). After the Booleans and before the repair, the seam vertices of both sides closer than `SeamTwinDistance` (1e-6 m, far below the 1 m grid and inside the repair's own millimetre drift) are snapped to the smallest of their cluster: the rule reads only the union of both sides, so both make the same snaps. Clusters seen: 1e-13 m (twins) to 3e-7 m (a cutter floor meeting an old floor at a seam).
4. **A one-sided imprint.** A cutter edge that crosses one chunk's surface but only touches its neighbour's (a cutter floor on an old pit floor with a micrometre bump on one side) imprints a seam vertex on one side only. It lies exactly on a seam edge of the other side (checked with the exact `Orient2d`); that edge is split there, which changes no geometry. A neighbour outside the cut that needs a split or a snap is copied, repaired and committed with the cut.
5. **A vertex just off the seam next to a seam vertex** (2e-7 m) makes a crossing the repair cannot remove with the seam locked. Such a vertex (within `NearSeamSnap` = 1e-6 m) is put on the seam vertex before the repair; the seam's vertex positions do not change.
6. **A chunk rebuilt from the grid.** Any edit that is not a Boolean (a grid cut, a fall-back, a dump) changes the grid under a chunk; the chunk is then rebuilt from the grid and loses its 3D detail, while a cut neighbour keeps its exact seam. `ExactDigWorld.Get` rebuilds every existing neighbour whose seam then disagrees, and so on (`ResyncedChunks`).

Every cut checks the seams of every changed chunk against all four neighbours, including neighbours the cut left alone (`SeamsAgree`: seam-face vertices bit for bit and the same area). A chunk is skipped only if no footprint column can hold material above the floor, with the grid's rounding (half a quantum) as margin; the neighbour check is what catches a skipped chunk that should have been cut.

## 3. Booking

The removed material is booked per 1 m2 column at a generic point of each footprint cell: the inside intervals of the vertical line through the solid before minus those after, each interval to the geology classes (`DgmTileStore.BookRemoved`). An undercut below an unchanged top is booked too; the grid view sees only the top. On the Hambach replay the booked volume is 0.03 % below the exact volume difference of the solids.

## 4. Cost (4-core container, net10.0 Release)

Hambach replay (`benchmarks/TerrainDigBenchmark`, 250 cuts of a 6 h auto-mode run): see the benchmark README for the table by chunk size and the phases. The library's `intersections` phase (the self-pair search over the whole chunk) and the rounding repair over the whole chunk dominate; both scale with the chunk's triangle count, which is why 16 m chunks are 3.3x faster than 64 m chunks with the same removed volume.

## 5. No overhangs (owner rule 2026-12-15)

The demo is a simulation, so a physically impossible state is never applied. A cut whose top runs below the ground would leave a roof of ground floating over the cut. The check is exact and complete: on the Boolean's own result (before the rounding repair) the only downward-facing faces are pieces of the cutter's top inside the ground, so `ExactDigWorld.OverhangArea` (plan-projected area of downward faces without the bottom) is the roof's area; rounding noise is ~1e-13 m2 and the threshold `OverhangToleranceM2` is 1e-4 m2. Such a cut is refused for every source (planner, UI click, MCP): nothing changes, there is no grid fall-back, and it is counted (`DgmTileStore.RefusedCuts`, `LastRefusalReason`, the dig summary, `get_simulation_state`). Refuse rather than clip: a clipped cut would remove a different volume than the one asked for, and the planner, not the cutter, decides what the wheel can reach. The repair can fold slivers within its drift afterwards (`RepairFoldAreaM2`, logged, not a roof). `WorldOverhangColumns` is the independent state check (a column with more than one solid interval anywhere in the built chunks); the benchmark fails when it is not 0.

The planner (`AutoMineCoordinator`) cuts every terrace from its floor up to the wheel's reach top (stand + high window, the bench height rule of the pit design), so the slices above, cut first, leave nothing a later cut runs under. A strip with ground above the reach inside it (`ExactDigWorld.CertainlyOverhangs`, a cheap test on the grid samples) is skipped and counted (`UnreachableStrips`): that face needs a machine on a higher bench, which the pit design package plans.

## 6. Limits

- Ground above a station's reach is not dug from that station (strips skipped); with the demo's default stations on the Hambach block most strips are skipped (section 4 of the benchmark README). The grid mode still shaves the top `window` metres of a column, which can be above the reach: the invariant is enforced in the exact mode only.
- A rebuild from the grid drops the 3D detail of the rebuilt chunks (counted).
- The booking samples one line per 1 m2 cell; per cut it differs from the exact volume by up to a few % on small cuts.
