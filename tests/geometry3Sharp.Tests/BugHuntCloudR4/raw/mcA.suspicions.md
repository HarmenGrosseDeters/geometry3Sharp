# Suspicions, mcA (MarchingCubes, MarchingCubesPro, SamplingGridSize)

Line numbers: /home/user/hunt. Hand traces were repeated with throwaway python models of the code (tables.py, sim*.py, simpro.py here), not with the library.

## S1 MarchingCubesPro.GenerateContinuation keeps the field samples of the previous call (MarchingCubesPro.cs:149-153)
- Reasoning: with the same cell counts as the last continuation the `else` branch clears edge_vertices, corner_values and done_cells, but not corner_values_grid. corner_value_grid (:454) returns any value that is not the float.MaxValue sentinel, so the samples of the old Implicit / Bounds.Min / CubeSize are used. Entries that are NaN (spilled) then miss in the cleared corner_values: KeyNotFoundException (extreme values only).
- Input: box [-1.6,1.6]^3, CubeSize 0.25, sphere r=1 with seed (1,0,0); then on the same object sphere r=1.1 with seed (1.1,0,0).
- Expected: vertices at distance 1.09 to 1.10 (linear interpolation of a distance field, error at most h^2/(8 r) = 0.007). Code: the first sphere again, 0.9926 to 1.0000.
- Callers: public API only. Severity high (wrong geometry, closed mesh, no sign of it).

## S2 MarchingCubesPro legacy modes: grids above 65535 cells on an axis alias (MarchingCubesPro.cs:262-286)
- Reasoning: corner_hash keeps 16 bits per index. Only LinearEdges checks the limit (check_linear_edges_grid returns at once for the other modes), and SingleLerp is the default.
- Input: x bounds 0..65550, y,z -2.5..2.5, CubeSize 1, balls r 1.3 at x=10 and x=65546.
- Expected: two balls, max x near 65547. Code: the second ball takes the vertex ids of the first; 60 of its triangles are rejected; the mesh is one ball, closed, max x 11.08.
- Callers: public API. Severity medium.

## S3 MarchingCubesPro.Generate rounds the samples to float also when the level is large (MarchingCubesPro.cs:454-477)
- Reasoning: the sample is stored and used as (float)dval and compared with the double IsoValue; the spacing of floats at 5e6 is 0.5.
- Input: field f(p)=p.x, x 5000003..5000004, CubeSize 0.1, IsoValue 5000003.4.
- Expected: every vertex at x=5000003.4. Code: samples at .2/.3 become .0/.5, mu=0.8, x=5000003.28 (error 0.12, more than a cell).
- Callers: public API. Severity medium to low.

## S4 MarchingCubes loses triangles far from the origin (MarchingCubes.cs:361-383, nudge :402-416)
- Reasoning: vertices are identified by position. The nudge of 1e-6 CubeSize off a grid corner is below half a rounding step once |coordinate| / CubeSize is above about 1e10; then all crossings around a corner are one vertex, edges between two such corners get more than two triangles, AppendTriangle returns NonManifoldID, and emit_triangle checks tid only for LinearEdges.
- Input: plate 10 x 10 x 4 cells with a bore of radius 3 cells at (1,1), on the grid, CubeSize 2^-12, at 2^22 (4194304).
- Expected: closed, as at the origin. Code: 24 triangles rejected, 44 boundary edges.
- Callers: g3cli offset, PointCloudSurface (both in world coordinates), every user. MeshWindingNumberSolidify and TpmsLattice contour in a local frame. Severity medium.

## S5 SamplingGridSize.Dimensions does not cover max (SamplingGridSize.cs:21-33)
- origin 0, max 1, dx 0.3 gives 4 samples, the last at 0.9.

## S6 a CancelF that returns true only once cancels one slab of the parallel path
## S7 tables: a wrong or inconsistent row
## S8 (int)(w/h)+1 one cell short when w/h rounds down

Order of work: this file was written after the first models had run, not before. S5 to S8 were not kept as findings, see report.md ("Dropped", "Contract unclear").
