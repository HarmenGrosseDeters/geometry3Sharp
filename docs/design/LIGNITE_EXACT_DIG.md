# Exact Boolean digging in the lignite demo

Status: implemented in `demos/LigniteDesktop/ExactDigWorld.cs` (default dig mode; the height-grid cut stays as `DigMode.HeightGrid`). Pre-registration and results: issue #2838.

## 1. Model

- The ground is a uniform 2D grid of chunk columns of `ExactDigWorld.ChunkCells` x `ChunkCells` samples of the 1 m DGM grid (16 m by default). Each chunk is a closed solid: the triangulated top surface through the samples, four vertical walls on the seam planes `x, y = k * ChunkCells + 0.5`, and a flat bottom at `ZMin`. Neighbours share their border sample column, so their walls lie in one plane and have the same polygon before any cut.
- The chunk solids are the truth. The height grid is a derived view (highest surface above each sample), kept for the renderer, the planner, flow and slope tools.
- A cut is the exact difference chunk minus cutter (`ExactMeshBoolean`, `Operations.Difference`) for every chunk whose footprint columns can hold material above the cutter floor, in parallel. The cutter is the wheel's reach envelope: the sector of the ring `rIn..rOut` from the floor up to `floor + window`, with the face leaning back at the batter beyond `rOut` (the same envelope as the grid cut).
- The cut is atomic: if one chunk is refused, not clean, or a seam disagrees, nothing is committed, the grid cut is made instead, and the record says so (`DigCutRecord.FellBack`, `DgmTileStore.FallbackCuts`, telemetry panel, MCP `get_simulation_state` and `get_dig_log`).

## 2. Seams identical by construction

A seam vertex of a cut chunk is a point on its seam plane that is a vertex of a seam face (a triangle with three vertices on the plane). Exactly, it is an intersection of features both chunks share: the seam polygon's edges (including its top edge, which is the common border column of the top surfaces), the cutter's edges and faces. Both chunks compute the same exact rational point, so rounding to the nearest double gives the same double.

Two things break that and are excluded:

1. **A per-chunk repair after the rounding.** `ExactMeshBoolean.SafeRounding` repairs each result on its own, so it can contract a short edge at the seam in one chunk only. Seen on the Hambach block: a cutter face passing 0.5 mm from the point where a seam meets a sample row gave one chunk two intersection points 0.5 mm apart, and the repair moved the seam vertex in that chunk only (51 of 525 cuts carried a mismatch). The dig therefore takes the nearest-double result (`SafeRounding = false`) and runs `MeshRoundingRepair` itself with `FixedVertexF` = the chunk's seam-plane vertices and `FixedHard`, so no edit moves or removes a seam vertex. Crossings the rounding makes are repaired away from the seams (the 250-cut replay: 192 crossing pairs, all repaired); touching at shared positions (`SharedPositionsTouch`) is an exact contact, not a defect; slivers the fixed vertices keep are counted (`ChunksWithTinyTriangles`) and are pieces of the exact solid, not defects.
2. **A chunk rebuilt from the grid.** Any edit that is not a Boolean (a grid cut, a fall-back, a dump) changes the grid under a chunk; the chunk is then rebuilt from the grid and loses its 3D detail, while a cut neighbour keeps its exact seam. `ExactDigWorld.Get` rebuilds every existing neighbour whose seam then disagrees, and so on (`ResyncedChunks`).

Every cut checks the seams of every changed chunk against all four neighbours, including neighbours the cut left alone (`SeamsAgree`: seam-face vertices bit for bit and the same area). A chunk is skipped only if no footprint column can hold material above the floor, with the grid's rounding (half a quantum) as margin; the neighbour check is what catches a skipped chunk that should have been cut.

## 3. Booking

The removed material is booked per 1 m2 column at a generic point of each footprint cell: the inside intervals of the vertical line through the solid before minus those after, each interval to the geology classes (`DgmTileStore.BookRemoved`). An undercut below an unchanged top is booked too; the grid view sees only the top. On the Hambach replay the booked volume is 0.03 % below the exact volume difference of the solids.

## 4. Cost (4-core container, net10.0 Release)

Hambach replay (`benchmarks/TerrainDigBenchmark`, 250 cuts of a 6 h auto-mode run): see the benchmark README for the table by chunk size and the phases. The library's `intersections` phase (the self-pair search over the whole chunk) and the rounding repair over the whole chunk dominate; both scale with the chunk's triangle count, which is why 16 m chunks are 3.3x faster than 64 m chunks with the same removed volume.

## 5. Limits

- The reach band undercuts ground that stands above `floor + window`; the roof stays (no collapse model). The grid mode shaves the top `window` metres instead, above the wheel's reach. Owner decision 2026-12-15: the exact cut keeps the reach band, and undercuts are flagged as a plan defect (`DgmTileStore.UndercutCuts`, telemetry, `get_simulation_state`). On the 250-cut replay this is why the exact mode removes 22 % less than the grid mode; on cuts without an undercut the two differ by a median of 0.5 % (at most 2.7 %).
- A rebuild from the grid drops the 3D detail of the rebuilt chunks (counted).
- The booking samples one line per 1 m2 cell; per cut it differs from the exact volume by up to a few % on small cuts.
