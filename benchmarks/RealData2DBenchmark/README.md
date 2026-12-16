# RealData2DBenchmark

End-to-end real-data 2D benchmark and independent exact-arithmetic oracle suite covering:

- `DelaunayMesh2` (projected XY mesh vertices including duplicate/coincident columns and `N >= 16,384` Option C divide-and-conquer, plus slice vertex sets)
- `ConstrainedDelaunayMesh2` (unsnapped exact CDT on raw planar slices, Clipper2-resolved hole polygons, offset polygons, and axis-aligned / tilted `3D` silhouette edge soups)
- `Clipper2Polygons` (slice loop `BooleanPaths(Union, EvenOdd)`, closed-mesh front-triangle silhouette `Union(NonZero)`, inward/outward `Offset` across `Round`/`Miter`/`Bevel` at `±0.2%`, `±1%`, `±5%` of diagonal, and binary slice-to-slice `Union`/`Intersection`/`Difference`/`Xor`)
- `SnapRounding2` via `ConstrainedDelaunayMesh2` (binary grid `SnapTolerance` at `1e-3*D` and `1e-6*D`, decimal grid `OutputDecimalPlaces = 2` native-normalized and UTM `(632117.25, 5712043.5)`, and `SnapTolerance + WedgeTolerance`)

## Checks and Independent Exact Oracles (`ExactOracles.cs`)

All geometry checks use independent local-exponent IEEE-754 `BigInteger` exact predicates (`ExactOrient`, `ExactInCircle`, `FilteredDelaunayViolation`, exact rational scanline interior witness and winding number, exact `DyadicVal` twice-area comparison, and an exact AABB BVH segment intersection checker):

- **Delaunay (`VerifyDelaunay`):** finite non-duplicate vertices, exact input mapping, CCW positive triangles, asymmetric-neighbour check, disjoint cyclic corner fans around every vertex, simple convex hull, Euler disk check (`V - E + F == 1`), empty-circumcircle check (`FilteredDelaunayViolation`), and `2^-10`/`2^10` bit-identity.
- **CDT (`VerifyCdt`):** finite unique vertices, positive CCW triangles, manifold edge/neighbour symmetry, disjoint cyclic corner fans, zero crossing/overlapping subsegments, unconstrained-boundary-edge check for ring domains, empty-circumcircle on all non-constrained interior edges, constraint chain completeness, exact dyadic area parity on clean ring domains, and `2^-10`/`2^10` bit-identity.
- **Clipper2 (`VerifyClipper2`):** finite coordinates, closed rings (`count >= 3`, no zero-length edges), CCW outers and CW holes, BVH exact crossing / 180-degree collinear foldback / vertex-on-edge-interior checks, shared-vertex cyclic chord interleaving check (allowing `SinglePointInnerJoin` single-point hole contacts), exact rational witness hole containment (`Outer == +1`, sibling holes `== 0`), `ResultCount == 1` overlap check, and `2^-10`/`2^10` bit-identity.
- **SnapRounding2 (`VerifySnapRoundingTopology`):** exact grid centre alignment on every mesh vertex (and exact `k / 10^d` decimal rounding when `OutputDecimalPlaces >= 0`), zero subsegment crossings/overlaps, zero SRR critical-pixel interior crossings, endpoint pixel preservation (skipped when `WedgeTolerance > 0`), and binary `2^-10`/`2^10` bit-identity.

## Running

```bash
dotnet build benchmarks/RealData2DBenchmark/RealData2DBenchmark.csproj -c Release -f net10.0

# Hand-checked procedural SteppedHollowTower canary
dotnet run --project benchmarks/RealData2DBenchmark/RealData2DBenchmark.csproj -c Release -f net10.0 --no-build -- canary

# Mutant kill and zero-false-positive self-test
dotnet run --project benchmarks/RealData2DBenchmark/RealData2DBenchmark.csproj -c Release -f net10.0 --no-build -- selftest

# Stratified Thingi10K run (mesh cache must stay outside the repository)
python3 benchmarks/RealData2DBenchmark/run_corpus.py plan --out /tmp/plan_350.json
python3 benchmarks/RealData2DBenchmark/run_corpus.py fetch --plan /tmp/plan_350.json --data-dir /tmp/thingi10k_2d --limit 20
python3 benchmarks/RealData2DBenchmark/run_corpus.py run --plan /tmp/plan_350.json --data-dir /tmp/thingi10k_2d --out /tmp/pilot_20.jsonl --limit 20
python3 benchmarks/RealData2DBenchmark/run_corpus.py summary --rows /tmp/pilot_20.jsonl
```
