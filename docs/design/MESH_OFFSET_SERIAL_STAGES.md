# MeshOffset: serial stages of the contour phase (#2724 option B, #2623)

Status: design note, no code. The numbers are from the P1 probes on #2724 (runs 49678809570, 49693376282; 4-core runners, 0.5 % offsets, 4 to 5M result triangles).

## 1. Problem

On large results the contour phase (`DualContouring.Generate`, the same code on every sparse result, the retry path included; the probe runs used the sparse grid at 0.5 % offsets) uses only 1.7 to 1.8 of 4 cores, about 15 s of 27 to 33 s wall per case are serial code. The stages, by wall time (66108 Outward / 44921 Outward): crossings (sparse flood fill) 5.9 / 4.6 s, hermite 5.2 / 4.0 s (parallel), vertices 4.2 / 4.4 s (QEF parallel), "intersections" 7.3 / 7.2 s, mesh 0.07 s.

The "intersections" phase is not only the self-intersection resolve. The phase timer `vertices` closes right after the parallel QEF loop, so everything after it counts in "intersections": the serial vertex append (`Mesh.AppendVertex` and the side lists per cell group), the `cellEdgeVertex` / `cellFaceVertex` / `crossingIndex` dictionaries, the serial polygon assembly (loop over the crossings, one `Mesh.AppendTriangle` chain), the covered-triangle bookkeeping, the AABB tree build and the resolve rounds (`mesh_generators/DualContouring.cs`). Which of these dominates is not measured (the P1 reading was inferred from code and the 1.7-core figure).

The goal is exact and fast, in that order: any change must keep the output bit-identical, so no caller sees a change and no owner decision on output is needed.

## 2. Measure first (step 1, no output change)

A stopwatch split plus process CPU time inside the two serial stages, behind an internal diagnostic switch that is off by default (no change of results, no new public member):
- vertex append: the serial loop over the cell groups (`AppendVertex`, six side lists) and the dictionary builds, separately from the polygon assembly;
- flood fill: `node_value` lookups and `eval_corners` (parallel), the per-cell edge loop (sign tests), `seen.Add`, `visited.Add`, list appends; time per batch and the number of batches (the fill is a breadth first search, so the serial loop runs once per front);
- intersections: polygon assembly loop, `coveredTriangles` bookkeeping, `new DMeshAABBTree3` (round 0 and later rounds), the parallel traversal, the candidate and `moving` sets.

Pre-registration (to be posted on #2623 before the run): H1: at least half of the flood-fill time is hash and list work in the serial per-cell loop (not corner evaluation). H2: at least half of the "intersections" time is vertex append, assembly loop and AABB build together, not the traversal; the split tells which lever comes first.

Data: the 6 cases of run 49668517749 (44921, 66108, 118679, both modes, 0.5 %), plus 2 smaller real cases (about 1M result triangles) so the share at normal size is visible; canary: result triangle counts and `BandDeviation` bits equal the unprobed run. Kill rule: if the two stages together are below 10 % of the case wall time on the runner, option B is dropped as "cause understood" with the profile attached. Weak point: one runner type, 4 cores; the gain on the runner may differ from a local 16-core machine.

## 3. Candidate levers (each only if step 1 supports it)

Decision: option B (parallelize the serial stages), Harmen 2026-12-16 20:47 Berlin; the data in section 1 and this note are the design step he asked for before code.

Library check (CLAUDE.md asks for it): `spatial/SubStepBoxTree.cs` has a Morton ordered, deterministic box tree and `DMeshAABBTree.cs` builds its fast-winding cache in parallel with a result identical to the serial build (`FastWindingParallelDepth`, subtree tasks write only their own boxes), so the pattern "parallel by subtree, same bits" exists for L4; the AABB build itself is serial.

Prior art (from the papers, not checked line by line for this note): data-parallel octree and BVH builders (Zhou et al. 2011, Karras 2012) sort cells by Morton key and build levels in parallel, so the order is a function of the keys; the usual rule for reproducible results is a fixed merge order, not lock-free insertion.

- **L1, flood fill: classify in parallel, merge serially in the old order.** For each cell of the batch a parallel pass computes, as a pure function of the cell, its edge keys, the sign decisions and the quadrant cells with their keys. The serial pass only does `seen.Add`, `visited.Add` and the appends, in the same cell order as now, so `crossings`, `allCells` and the next front are identical by construction. It removes `cell_edges`, `edge_key`, `quadrant_cell` and the sign tests from the serial part, not the hash inserts. Gain depends on H1.
- **L2, flood fill: ownership instead of a shared set.** An edge is handled by the lowest cell key among the cells around it that are in the front, so no `seen` set is needed inside a front; across fronts a set is needed only for edges whose owner was already visited. Order stays deterministic if the per-cell output lists are concatenated in cell order. More invasive than L1: only if L1 leaves the hash cost.
- **L3, assembly: build per-crossing polygon records in parallel, append triangles serially in crossing order.** The vertex lookups (`cellEdgeVertex`, `cellFaceVertex`, `quadrant_cell`) become the parallel part, `Mesh.AppendTriangle` stays serial in the same order, so triangle ids are unchanged.
- **L5, vertex append: prefix sums.** The vertex ids are the running count of the cell groups in cell order, so the base id of every cell and the contents of the side lists (`vertexMass`, `vertexPlane`, `vertexCell`, `vertexLast`, `vertexPatches`, `VertexCrossings`) can be filled in parallel into arrays from a prefix sum of the group counts; `Mesh.AppendVertex` itself stays a serial, cheap write in the same order. The ids and the lists are identical by construction. Step 1 decides how large it is.
- **L4, resolve: parallel AABB build.** `DMeshAABBTree3` is an upstream class; changing it risks other users. An internal BVH for this stage (built in parallel by sorted Morton keys) changes the traversal order but not the set of intersecting pairs; the stage only uses the set of pairs, and each vertex move depends only on that vertex, its own counter and the fixed fallback, not on the iteration order of `moving`, so the output should stay identical. To be checked in the code (and by the serial = parallel and pin tests) before it is used.

Not proposed: a lock-free concurrent `seen` set (order of the next front would depend on timing), and any change to the band certificate (separate P1 result: the skip-top lever lost 5 to 36 %).

## 4. Acceptance (for every lever)

`DualContouring.cs` and `MeshOffset*.cs` are not exact code (not in `.editorconfig` or `ExactCodeAllowList`), so the exact-code ban on parallel loops does not apply, but the same reduction rule is kept (no floating-point reduction across threads).

Bit-identical output, tested: `Similarity.All()` (2^k frames), serial equals parallel (`ParallelCompute` false and true), repeated runs, reuse of one instance, and the existing pins stay unchanged (`DualContouringSparseScaleTests`, `DualContouringSparseFiniteNodesTests`, `DualContouringHiddenCacheKeyTests`, the MeshOffset triangle-count and vertex-id pins); a new pin per lever on a case with several fronts and several cell groups per cell.

Each new parallel loop in this module needs the review the exact-code rule asks for (no floating-point reduction across threads) and the allow-list entry if the file is listed. Hand mutants for the review: a parallel pass that writes shared state (killed by serial = parallel), a merge in another order (killed by the triangle-count and vertex-id pins on a case with several fronts), a dropped edge key.

Real-data check: the same runs as step 1 on the runner (real models, the usage parameters of 0.5 % offsets), canary as above, wall time of the stage and of the case before and after; per-lever kill rule: a lever is dropped if its stage time falls by less than 25 %, if any output bit differs, or if the case median moves by more than noise; it stays only if the stage time falls by at least 25 % without a slower case anywhere else in the 300-model set (the median must not move by more than noise).

## 5. Owner questions

None for step 1 (no output change, internal diagnostic). Levers L1 to L5 are bit-identical, so no output decision either; the cost is review effort (Opus exact review for the files in the exact list; `DualContouring.cs` is a 3300-line shared module, so the diff is kept per lever, one PR each).
