# How `ExactMeshBoolean` works

A short paper on the exact boolean. Usage is in [the guide](../guides/booleans-and-imprint.md); traps, the symptom table and dead ends for maintainers are in [BOOLEAN_NOTES.md](../internal/design/BOOLEAN_NOTES.md). Speed levers already tried are in [the speed ledger](../internal/research/BOOLEAN_SPEED_LEDGER.md). The code is `mesh_ops/ExactMeshBoolean*.cs` and `ExactMeshArrangement*.cs`.

## 1. The problem

Union, intersection and difference of triangle meshes break in floating point: faces that touch, lie in the same plane or cross at a shallow angle give holes, slivers or wrong inside and outside. The answer must be right for every such case, and it must still be an ordinary mesh of doubles that is fast to get.

## 2. The idea

Compute exactly, round once, then repair what rounding broke.

- Cut every input triangle along all its intersections, keeping each new point as an exact construction. Every decision is the exact sign of a polynomial in the input coordinates.
- A cut piece is a wall between two regions of space. Each region has a *winding vector*, one winding number per input mesh. The result is exactly the set of pieces across which the operation's rule changes.
- Only at the end are points rounded to doubles. Rounding can create degenerate triangles, crossings or false contacts; local edits remove them, each checked exactly and limited in how far it may move the surface.

## 3. What the result is

Let `c` be a generic point of the input surface (on no input edge and on no intersection line of non-coplanar triangles).
All input triangles through `c` are coplanar: the stack `u_1..u_k` of `c` (duplicates count). Let `n` be the normal of the
representative (the stack member with the lowest triangle index) and `s(u) = +1` if `n_u . n > 0`, else `-1`.

| Quantity | Definition |
|---|---|
| Winding number `w_m(p)` | closed mesh `m`, `p` not on the mesh, any generic ray with direction `d`: the sum over crossed triangles `t` of `sgn(d . n_t)`. An outward oriented solid has +1 inside; an inside-out copy -1. |
| Operation `chi(w)` | predicate on the integer vector `w`. Union: some `w_m > 0`. Intersection: all `w_m > 0`. Difference: `w_0 > 0` and no other `w_m > 0`. AtLeast(k): at least k of the `w_m > 0`. Any other function of `w` is allowed. |
| Jump across a stack | `J(c) = sum over u of s(u) * e_mesh(u)`. Crossing the sheet from front to back: `w^B = w^F + J`. |
| Kept surface | `c` is kept iff `chi(w^F) != chi(w^B)`. The result normal points to the side where `chi` is false: the front if `chi(w^F)` is false, else the back (the piece is flipped). |
| Result | The kept, oriented patches as a 2-chain: each kept point is covered once, normals point out of the region where `chi` holds, edges and vertices have area zero and are never decided on their own. |

How touching and coplanar inputs come out (unit cube A = [0,1]^3, outward oriented, B another cube):

| Case | Union | Intersection | A - B |
|---|---|---|---|
| Identical, same orientation (stack J = (1,1), `w^F = (0,0)`) | A, one copy of the faces | A | empty |
| B = A with all triangles reversed (`J = (+1,-1)`, `w^F = (0,0)`) | A | empty | A |
| Shared full or partial face, opposite orientation (`w^F = (0,1)`, `J = (+1,-1)`) | contact patch gone, boxes merged | empty | A with all its faces |
| Flush face of B inside A, same orientation | A, face kept once | B | A with a dent (flush face kept, flipped) |
| Shared edge or shared vertex only | both surfaces; edge or point is non-manifold in the exact result | empty | A |
| B strictly inside A | A | B | A with a cavity (B's faces flipped) |
| Disjoint | both surfaces | empty | A |

Edge and vertex contacts do not change the surface. `DMesh3` cannot hold an edge with four triangles, so P6 duplicates
vertices there and counts the positions in `Contacts`. Not determined by the specification: the triangulation of every
face, vertex and triangle order, which collinear helper vertices exist, the duplicated contact vertices. Open inputs (only
with `AllowOpenMeshes`) use the generalized winding number thresholded at 1/2; they are outside this specification (P5).

## 4. The steps

```
meshes, roles, operation
P0 prepare inputs     check: finite, closed (or AllowOpenMeshes), consistently oriented
P1 set up             weld equal positions, exact planes per triangle
P2 intersect          which triangle pairs meet, and in which segments and points
P3 merge              equal exact points become one; segments that cross get the crossing point
P4 triangulate        each touched triangle, with those points and segments          = the arrangement
P5 classify           winding vector in front of each piece and behind it: keep it? flip it?
P6 assemble           one mesh; remove helper points on flat faces
P7 round and repair   nearest doubles, verified local edits
```

`PhaseMilliseconds` has its own keys: `input`, `setup`, `intersections`, `merge`, `triangulation`, `classification`, `assembly`, `rounding`.

## 5. Inputs (P0, P1)

Inputs may have self-intersections and edges with more than two triangles. They must be *closed in the winding sense*: between any two points, as many triangle edges run one way as the other. A mesh closed only after flipping some triangles is refused by default (`Orientation = Refuse`); `AreaMajority` and `ByNesting` turn them instead. Open meshes need `AllowOpenMeshes`; their inside is then where the generalized winding number (Jacobson et al. 2013) is above one half, which is an estimate, not exact. A difference may also use an open *sheet* as a cutting tool (role `Sheet`); it is handled exactly or refused.

The given meshes are never changed. Positions that are equal across meshes become one point. Triangles with three collinear corners are set aside.

## 6. Intersections and triangulation (P2 to P4)

A bounding-box tree finds candidate pairs; a filter drops pairs that cannot meet, and a self-join of each mesh finds its own crossings. For each meeting pair the segment or point of contact goes to both triangles. Triangles in the same plane are clipped against each other, with a separate path for very large coplanar regions. New points are stored as implicit constructions (an edge through a plane, three planes, or two edges crossing in one plane) and evaluated in floating point with a certified error bound, exactly only when that is not enough (after Attene 2020 and Cherchi et al. 2020).

Equal points are then merged by exact comparison, crossings between segments on one triangle are added, and each touched triangle gets an exact constrained Delaunay triangulation. If the number of pieces would exceed `MaxPieces`, the boolean stops with `BudgetExceeded` before triangulating. When no caller retains arrangement touch tables (closed inputs without `KeepArrangementTouch`), partner lists are skipped and per-triangle touch lists other than `Coplanar` are released as each triangle finishes triangulation; per-triangle piece buffers are dropped while copying into `Output`, and cached non-rational fixed-width exact points (once at least 16,384 entries are cached) are evicted after the arrangement finishes and recomputed deterministically on demand.

## 7. Classification (P5)

Following Zhou et al. 2016, the winding vector is found for a few pieces by counting signed ray crossings and carried to the others across edges: passing a sheet changes it by a known step. Coplanar pieces that cover each other are treated as one stack, and only one of them can be kept. A piece is kept if the rule differs between its two sides. For closed inputs this is exact, and the kept pieces form a closed, oriented surface.

Temporary classification tables (`ConstraintEdges`, coplanar walk scratch, `edgeKeys`/`edgeTri`, `cgPatch`, and deferred `keep`/`flip` arrays) are released as soon as their last consumer finishes unless a caller retains them (`RetainClassification`, `KeepArrangementTouch`, or `RecordCertificate`). On closed inputs without open meshes, sheets, or retained stacks, coplanar stacks and cell-graph wall deltas use flat primitive slabs (`CompactPieceStacks`, `CompactPieceDeltas`), while the cell graph compacts patch ids in-place, drops `beLen` via a sentinel `beStart`, clamps boundary vertex degrees in `byte[]`, and stores degree-4 chain flags in two `byte[]` arrays without per-edge patch-key arrays.

## 8. Assembly (P6)

The kept pieces become a `DMesh3`. Where the exact result touches itself in a point or an edge, vertices are duplicated, because the mesh cannot hold four triangles on one edge; `Contacts` counts the places. Extra points on flat faces, and new points on straight edges between two flat faces, are removed without changing the covered surface (`SimplifyFlatRegions`).

## 9. Rounding and repair (P7)

Each point is rounded to the nearest double. With `SafeRounding` (default) remaining defects are removed by edge collapses, flips, zips, vertex moves and the removal of tiny closed parts. An edit is accepted only if exact tests show fewer defects afterwards, and only if it moves the surface by at most a bound, except the removal of a tiny closed part. The bound is the largest of `RoundingMaxDisplacement` (1e-5) times the diagonal of the largest connected component, `RoundingUlpFactor` (256) ulps, and an absolute tolerance. The work is limited (`RoundingMaxPairTests` 5,000,000, more for many defects). `RoundingClean` and the `Rounding` report say what is left. If a few degenerate triangles remain, `RoundingRetryOrders` (default 0) retries the repair with other edit orders, up to three, for example with `RoundingRetryOrders` 3. The repair keeps the points at open edges; where the result is still not clean, `RoundingLeftoverCure` (on by default, off with `RoundingConflictSearch = false`) moves them too, within the bound, and takes out triangles with two corners at one exact point; it comes last. `StrictRounding` drops the ulp and absolute terms of the bound, searches for conflicts, and refuses an unclean result (`RoundingNotClean`).

## 10. What is guaranteed and what is not

**Guaranteed** for closed inputs and `Success`: the exact result is the point set of section 3 and is closed and consistently oriented. Untouched triangles of the rounded result are the exact ones rounded. Every repair edit keeps the displacement bound, except the removal of tiny closed parts.

**Not guaranteed.**

- That rounding always ends clean. A case can need an edit above the bound, have crossings on a thin sheet that no single move removes, hit the work limit, or keep hundreds of crossings (#1047, open). Check `RoundingClean`, or use `StrictRounding`.
- That `RoundingClean` implies every closed sliver is the right way round.
- Exactness for open inputs: the classification is then thresholded in floating point.
- A particular triangulation, vertex order or set of helper vertices.
- A running time. Very many crossings or large coplanar stacks can make it slow.

## 11. Limits and open questions

- `DMesh3` cannot express edge and point contacts; they appear as duplicated vertices.
- Input detail thinner than rounding can resolve (slabs of a few ulps) can leave `RoundingClean` false, or end as `RoundingNotClean` with `StrictRounding`.
- Open inputs with large holes give a guess near the holes (`OpenInputsWithoutEffect` names inputs that changed nothing).

## 12. Theoretical floor and current gap

Measured on Thingi10K pairs (#2751, measured 2026-12-20, corrected 2026-12-21). "Normal" pairs have 1k to 100k triangles, "size" pairs 100k to 1M. Against the Manifold library (not exact) the boolean takes about 2.6 to 4.1 times as long, depending on the runner's CPU: 3.36 times for union and 2.93 for difference as the median over two CPU-logged jobs of normal pairs. The target is 2 times.

The floor, an estimate of the unavoidable work of an exact boolean on inputs known to be free of self-intersections, is 19 % of the measured time T for normal pairs and 16 % for size pairs. The gap above it is not exact arithmetic but bookkeeping over all triangles:

| Gap, as a share of T | normal | size |
|---|---:|---:|
| self-join (needed because inputs may cross themselves) | 0.22 | 0.21 |
| rounding (search and scans; the pair tests themselves are 1 to 3 % of T) | 0.21 | 0.30 |
| output | 0.11 | 0.13 |
| input | 0.06 | 0.10 |
| pair search without the self-join | 0.07 | 0.07 |

How the terms are defined and measured again is in [the notes](../internal/design/BOOLEAN_NOTES.md). A change that affects the boolean's speed updates this section with a new run.

## Tests

Results are checked against `tests/geometry3Sharp.Tests/Harness/BooleanOracle.cs` and a certificate that recomputes the claim from the inputs (`Harness/BooleanCertificate*.cs`), plus clean-mesh and volume checks on real data on GitHub runners (Thingi10K, ABC). Scaling by 2^k and renumbering the input give the same result.

## Prior art

- Q. Zhou, E. Grinspun, D. Zorin, A. Jacobson, *Mesh Arrangements for Solid Geometry*, 2016: arrangement and winding vectors.
- M. Attene, *Indirect Predicates for Geometric Constructions*, 2020; G. Cherchi, M. Livesu, R. Scateni, M. Attene, *Fast and Robust Mesh Arrangements using Floating-point Arithmetic*, 2020: implicit points.
- A. Jacobson, L. Kavan, O. Sorkine-Hornung, *Robust Inside-Outside Segmentation using Generalized Winding Numbers*, 2013: open inputs.

Further sources are in [docs/SOURCES.md](../SOURCES.md).

**Names**: `ExactMeshBoolean.Compute`, `BooleanStatus`, `OrientationModes`, `AllowOpenMeshes`, `MaxPieces`, `SimplifyFlatRegions`, `SafeRounding`, `StrictRounding`, `RoundingClean`, `MeshRoundingRepair`, `ExactPoint3`.
