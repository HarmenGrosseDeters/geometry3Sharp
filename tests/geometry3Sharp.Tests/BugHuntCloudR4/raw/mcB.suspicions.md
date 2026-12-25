# Suspicions (written from reading, then traced)

Line numbers: mesh_generators/MarchingCubesPro.cs unless said otherwise.

## S1 GenerateContinuation keeps the corner values of the previous call (lines 143-153, read at 454-461)
- Reasoning: the `else` branch (same GridBounds, i.e. the same cell COUNTS) clears edge_vertices, corner_values and done_cells, but not
  corner_values_grid. corner_value_grid returns any entry != float.MaxValue, so all corners visited by the first call keep the old field value.
  The key of the cache is the cell counts only: neither Implicit nor Bounds.Min nor CubeSize is part of it.
- Simplest input: half-space x < c, Bounds [0,1]^3, CubeSize 0.25; call 1 with c = 0.3, call 2 on the same object with c = 0.45.
- Expected: plane x = 0.45 (hand). Code: cell 1 has the stale values -0.05 and 0.2, so 0.25 + 0.05/0.25 * 0.25 = 0.3, the old plane.
- Variant: same field, Bounds moved by 0.125: stale -0.3 and -0.05 in the seed cell, no crossing, empty mesh. Expected plane x = 0.3.
- Variant: call 1 spilled a corner (float NaN marker), call 2: corner_values was cleared, so KeyNotFoundException (line 450).
- Callers: public API only (no library caller). Severity: high, silent wrong mesh.

## S2 legacy root modes round the field to float before IsoValue is subtracted (lines 454-477, compared at 771)
- Input: field f = x, IsoValue = 5000000.1, Bounds [5000000,5000001]x[0,1]x[0,1], CubeSize 0.0625.
- Float spacing at 5e6 is 0.5. Corner 0.25 -> 0.0 (tie to even), corner 0.3125 -> 0.5. Crossing 0.25 + 0.2 * 0.0625 = 0.2625.
- Expected 0.1 (linear field, linear interpolation is exact). Error 0.16 = 2.6 cells. g3.MarchingCubes keeps doubles.
- Callers: public API. Severity: medium, needs a large IsoValue against the cell size.

## S3 legacy root modes alias corners 65536 apart (lines 262-286)
- Input: two spheres r = 0.6 at (1,1,1) and (65537,1,1), Bounds [0,65540]x[0,2]x[0,2], CubeSize 1 (1 M corners).
- The edges of the second sphere hash to those of the first; its 8 triangles are duplicates and are rejected.
- Expected 12 vertices, 16 triangles, max x 65537.6. Code: 6 vertices, 8 triangles, max x 1.6.
- Callers: public API. Severity: medium, only for more than 65535 cells along one axis; LinearEdges refuses it.

## S4 a seed on the surface and on a grid plane gives an empty mesh (lines 246-252, 651-676, 693-722)
- Input: unit sphere at 0, Bounds [-2,2]^3, CubeSize 0.25, seed (1,0,0).
- Seed cell is [1,1.25]x[0,0.25]x[0,0.25]; its corner (1,0,0) has f = 0, not < 0; no crossing; the cell on the other side is never tried.
- Expected: the closed sphere, as with the seed (-1,0,0). Code: 0 triangles.
- Callers: public API. Severity: medium.

## Other doubts, see "Dropped" in report.md
- wrong entry in triTable / edgeTable; non-manifold pairs of neighbour cells; collapse of nudged crossings at large coordinates;
  collapse in LerpSteps with a step field; SamplingGridSize one sample short; parallel against serial; cancelled runs.
