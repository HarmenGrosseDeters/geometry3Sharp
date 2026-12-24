# Tet meshes that keep the input surface (`MeshTetrahedralization.KeepInputSurface`)

Issue #3297. Owner decision 2026-12-22: build it into the library as an option, off by default. Evidence: run 51099472586 (57 of 76 Thingi10K
models with at most 400 vertices reach a 1st percentile of the smallest dihedral angle of 5° with at least 10x fewer tets than the wrap at
400:10000; [method study](TET_CDT_DESIGN.md), results and counter-review on the issue).

## 1. What the option does

Today's mesher fills an alpha wrap, a surface near the input. With `KeepInputSurface = true` the tets fill the input itself:

1. **Check the input** (exact): closed, consistently oriented, no degenerate triangle, no crossing or touching faces, at most `KeepSurfaceMaxVertices` vertices.
2. **Recut flat faces**: Delaunay flips of edges whose two triangles are flat within 1e-6 of the diagonal. The flips of one part may change its volume by at most 1e-5 of it: on a plate about as thin as the tolerance, edges between its two sides pass the test for flat too, and flips there took a share of the volume away. If faces cross afterwards, the recut is dropped.
3. **Constrained Delaunay tetrahedralization** (exact rational points): segments recovered by splitting, facets by cavities, then an exact check of the whole result (`Verify`).
4. **Inside cells**: a walk over the cells that counts input triangles crossed with their orientation (winding number), exact; hollow spaces stay empty.
5. **Round to doubles**; every tet must stay exactly positive.
6. **Improve** with `TetMeshImprover`: points on the boundary do not leave the surface; no more points once at most 1 % of the tets are below 5°.
7. **Retry once** with needle triangles of the surface split (edge ratio 4, at most 500 splits) if step 6 misses 5°. The retry counts only if it reaches 5°.
8. **Check the output**: `TetMeshQuality.NotValidReason` must be null.

## 2. API (additive)

| Member | Default | Meaning |
|---|---|---|
| `KeepInputSurface` | `false` | the route above instead of the alpha wrap; the wrap options (`RelativeAlpha`, `RelativeOffset`, size and crease options) are not used |
| `KeepSurfaceMaxVertices` | `400` | larger inputs are refused; only this size is tested on real models, and the cost grows steeply |
| `TetStatus.InputNotSupported` | | step 1 refuses; `Error` says why |
| `TetStatus.WorkLimitReached` | | the split cap (20,000 edge splits) was reached; counted work, not time, so the result does not depend on the machine |
| `TetStatus.SurfaceNotKept` | | a facet could not be recovered, or rounding or the final check failed; never a silent fallback to the wrap |

`Targets` and `Fidelity` report angles and distances as today: a mesh that misses 5° is a `Success` with `Targets` telling so. `CancelF` works in every stage.

**Work limits of the improvement** (not an error; the mesh so far is the result): at most `max(4000, 2 x tets)` added points and `max(100000, 50 x tets)`
visits, `tets` the count at the start (`MaxImproveVisitsPerVertex` replaces the second one). Models that reach 5° need about 35 visits per tet. Without the
limits model 375242 had no result after 900 s; with them it ends after 81 s, below the target.

## 3. Reuse and independence

- **From the library:** `ExactPoint3` (exact conversion and correctly rounded output), `ExactPredicates` (final checks), `TetMeshImprover`, `TetMeshQuality`, `TetMeshFidelity`.
- **`Delaunay3` is not reused:** it stores doubles, and the split points are rational (TET_CDT_DESIGN.md section 4). Extending it is the speed step, not this one.
- **New code** in `mesh_ops/ExactMeshTetCdt*.cs`: covered by the exact-code analyzers and the hand-mutant review through its name.
- **`benchmarks/TetCdtReference` stays as it is** and is the oracle: the library must give the same cells on the same input.

Changes against the reference, each because the library must give the same bits on every platform:

| Reference | Library |
|---|---|
| shell radius by `Math.Log2`, `Math.Pow` | exact comparison of the squared length with powers of two |
| flatness flips by `Math.Atan2` | sign of the cotangent sum, basic arithmetic only |
| inside test by solid angles in doubles | exact winding number by walking the cells |
| time limits | counted work and `CancelF` |

## 4. Tests and acceptance (registered on #3297 before the code)

- Procedural: box, L-shape, prism with sharp angles, hollow box, two separate solids, slab of 1/1000, shapes with needle triangles; each checked for validity, exact volume and boundary on the input planes.
- `Similarity.All()` (2^k scales bit for bit), reuse, repeated runs; refusals for every reason in step 1; cancel in every stage.
- Same cells as the reference on procedural shapes and on the 76 models.
- Hand mutants of every exact decision, each with the input that kills it.
- Real data: the 76 models through the public API. Open inputs are refused now, so 37825 and 100033, which passed the study, count as failures. **Accepted at 54 or more; expected 55.** Any other model that passed in run 51099472586 and does not now is a defect to explain.
- **Result (run 51145975233, 2026-12-22): accepted, 56 of 76.** 72 meshes, all exactly valid, none measured farther from the input than the measurement resolves (0.01 % of the diagonal; the distances are certified to that tolerance, so the 0.0101 % in the result is not a distance that was found). Lost against the study: 37825 and 100033 (open) and 85770 (its ASCII file read as doubles instead of floats, a pass by 0.2 degrees). Gained: 129992 and 104431.
- Simplified after that run, with the same tets on 8 models of it and on 268 small shapes: no rule for cells coplanar with a new point (they are in the cavity by the sphere test), no removal of faces with another diagonal (never seen on 2,018 shapes; Verify refuses it). The test of a new cell against the faces of the hole stays: 500088 has no filling without it, though none of 475 random shapes needs it, so it is tested on one cell directly.

## 5. Limits

- Small inputs only; no parallel path. Above 400 vertices the shape decides, not the size: with the limit lifted, 4 of 10 real models (chosen, not random) gave a mesh in 82 to 307 s, 5 needed more than 20,000 split points, and 1 was refused for crossing or touching faces (own machine, #3297 comment 7969551988).
- Self-crossing and open inputs are refused, not repaired. `MeshRobustRepair` first is the user's choice.
- Some tets below 5° remain on most models (40 of 57 in the study).
- Speed: BigInteger points with double filters. After the 76-model run three loops were cut (cell list rebuilt per insertion; no box test before the exact tests of facet recovery), with the same tets on the five profiled models: 105 s to 70 s on the slowest, about half on three others (own machine, #3297 comment 7966057331). Above 400 vertices the triangulation of a face with many split points took most of the time, in big integers: it now uses the filtered sphere test with a point off the plane, a second error bound per row for needles and far corners, and no determinant for points on one side of the face. The balls of the edge pieces are tested in doubles first. The same tets on the real models compared. The largest shares now: point insertions of the improver that fail, then facet recovery. An insertion order (BRIO) or parallel insertion gains at most 10 % at this input size, since most insertions are edge splits, each decided by the one before.
- The next step after acceptance is a kernel on `Delaunay3` with implicit points (TET_CDT_DESIGN.md section 4).

## 6. Prior art

TetGen (H. Si, 2015) and the CDT of Diazzi et al. (2023) keep the input surface; fTetWild (Hu et al., 2020) moves it within an envelope. Papers only; none of their code is read. Improvement: Klingner and Shewchuk (2007).
