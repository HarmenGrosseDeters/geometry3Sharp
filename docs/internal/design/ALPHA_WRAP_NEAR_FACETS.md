# Alpha wrap: facets near the input are not refined

`MeshAlphaWrap.SkipNearFacets`, internal, on by default since the default became 1/100 (#4708); the wraps inside repair, tetrahedral meshing, `PassageWrap` and `PointCloudNormals` switch it off. Code: `MeshAlphaWrap.SkipNearFacets.cs`, `AlphaWrapOracle.NearFacets.cs`. The wrap is that of
Portaneri et al. 2022 ([paper notes](ALPHA_WRAP_PAPER_NOTES.md)); the rule is our own addition, no source.

## 1. Why

The wrap refines every facet between an inside and an outside cell whose empty ball is larger than alpha (Φ(f) > α). On a flat face this gives
triangles of size alpha although two would do. So a small alpha, which small openings need, costs triangles and time everywhere.

## 2. The rule

A gate f (Φ(f) > α) is processed only if some point of f is farther than D = 2 δ from the input (δ the offset). Otherwise it stays, whatever its size.
The rule applies only where D ≤ 0.9 α, that is α ≥ 2.2 δ; below that the wrap is that without the option.

## 3. No opening is lost

Claim: let a ball of radius α + δ move from outside the box to a point p without its open interior meeting the input (its center path is continuous). Then p is
outside the wrap, with the option as without, before the manifold step.

Proof. Every point x of the path is at least α + δ from the input. Suppose p lies in an inside cell when the carving ends. The path starts in an outside
cell, so at some x it goes through a facet f (or an edge or vertex of one) from an outside to an inside cell. f was left in the queue's end state, so
either Φ(f) ≤ α or f is near.

- *f near:* x is at most D = 2 δ < α from the input. Contradiction.
- *Φ(f) ≤ α:* the case of the wrap without the option. Every vertex of the triangulation but the corners of the box lies at most δ from the input, so it is at least α from
  x (else x would be closer than α + δ to the input). Let c be the center and r = Φ(f) the radius of the smallest empty ball through the vertices v_i of f, and l_i ≥ 0 the
  barycentric weights of x in f. Then Σ l_i |v_i − x|² = r² − |x − c|² ≤ α², while the left side is at least α². So r = α and x = c: only a path without any room to
  spare meets it. ∎

Limits of the argument, the same without the option: a facet at a corner of the box, for which the paper takes the box loose enough; and `PullPinchPoints` (opt-in), whose vertices lie up to
2 δ from the input, so the ball has to have radius α + 2 δ there. Nor does it cover a run that ends at the point limit, or a gate that stays because its Steiner point
was rejected (too close to a vertex).

What the claim does not say: a ball of radius between α and α + δ may be let in or not, with and without the option, and the two can differ there. Larger facets across
a long slot have larger empty balls, so long slots open with the option from about 1.4 α of width and without it from about 1.7 α (sweep at α = 30 δ). No slot or
hole of the sweep that is open without the option was closed with it.

Three steps after the carving:

- *Manifold step.* It moves outside cells inside where the surface pinches, so it can fill an opening, with and without the option. See section 5.
- *Narrow-passage guard, postponed gates.* Unchanged: a gate that is not near is evaluated as before.
- *Dropped gates are not tested again.* Whether a facet is near depends on its three vertices only. A facet keeps them as long as it exists, so its answer cannot
  change when a neighbouring cell does.

Termination: every gate that is processed is processed as without the option, so the paper's argument (each Steiner point keeps a separation) holds as it is. Dropping
gates only shortens the run.

## 4. The near test, and its rounding

`FacetReachesBeyond(a, b, c, D)` answers "near" only in two cases, else it splits the triangle in four:

- the three corners are within D of the same input primitive. The distance to a convex set is a convex function, so the whole triangle is;
- the largest corner distance plus e/√3 is at most D, e the longest edge. The distance to the input is 1-Lipschitz, and no point of a triangle is farther than e/√3 from
  its nearest corner.

A corner, midpoint or centroid beyond D ends it with "far", as does the limit of 500 splits. "Far" means refine, as without the option, so every doubt costs time only.

Rounding: a distance is off by a few ulp of the coordinates' size, relative to the extent about 1e-15 (the wrap centers its input). The proof needs D plus that
error below α + δ. D ≤ 0.9 α leaves 0.1 α + δ, so the error would have to exceed a tenth of alpha. An alpha that small, about 1e-14 of the extent, is far beyond what the
triangulation can be built for.

Threads: the primitive nearest to a vertex is found once per vertex and shared. Several threads can look for the same one at a time. Each searches in a variable of its own and writes the
final value once, and that value does not depend on the thread, so the result does not depend on `MaxThreads`. (The first version searched in the shared
entry. Another thread could then read a best-so-far, and the wrap differed from run to run.)

## 5. Large cells and the manifold step

Without refinement the outside cells near the input can be large. Where the surface pinches at such a cell and no pinch point can be placed, the manifold step moves
the cell inside, and a flat bridge spans a groove (6 of 9 web models in the first version). So the gates in the grid cells of size alpha that such a cell passes are
processed again as without the option ("full rule"), until no cell is marked any more or 40 rounds are over. Marks are only added. This is a cure, not a proof: the manifold step can still
fill cells. On random soups it does so less often than without the option.

## 6. The angle pass and the fit

- `RefineMinAngleDegrees` leaves near facets as they are. Refining them doubles the triangles and makes their angles worse. On the others it stays on: its points
  carve inner corners, and without it 2 of 29 web models lost more of their surface at 1/100.
- `FitToInput`: a flip could take a large triangle off the end of a thin sheet it covered, because the fit measures from the surface to the input only (one web model: 19.5 offsets;
  the comparison at the end then returned the plain wrap). With the option on, a flip is refused if the middle of the old edge or of an old triangle lies within an offset of the
  input and more than an offset from both new triangles.

## 7. What it costs

- Thinner triangles: 1st percentile of the angles 1 to 10° instead of 5 to 20°. The angle bound of the class doc (from facet size and separation) does not hold for near facets.
- Tetrahedral meshing does not use it: the worst dihedral angle fell from 10 to 3.4° on a web model.
- `MaxEstimatedTriangles` estimates the wrap without the option, so with it a budget coarsens more than it needs to. Left as it is and documented at the option; without a budget the estimate changes nothing.
- The report of `FitToInput` samples the input. As many samples as the wrap has triangles were too few on flat parts (a dent several alpha wide was missed), so it takes at least as many as the wrap without the option would have.

Numbers and misses: comments on #4708, and the table in the pull request.

## Remembered answers

The test is most of a wrap's time: offset 1/3000 and alpha 30 offsets make a facet that lies along the offset surface split into
pieces of about 2 offsets before it is near. Two caches keep results bit for bit:

- The answer for a facet that had to be split is kept under its three points in their order, until the next Compute(). The
  carving asks again after a deferred round and in each quality round, and `ResultDistanceBound` asks about the result facets.
  The answer is a function of the points, the distance (fixed in one Compute()) and the input, so nothing is ever invalid.
- Within one test the midpoints are remembered. Which primitive is returned among equally near ones decides later splits, so a
  remembered midpoint gives the caller's hint where the hint is as near, else the primitive the search took in place of its
  hint (the first of the nearest in the search order, whatever the hint), else it searches again. This equals a fresh search up
  to the rounding of the box distances; either way the answer of a test is a function of the facet.
