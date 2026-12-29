# LigniteFeatureProbes

Newer library features on real terrain (issue #3204): swept volume, Minkowski sum, exact collision, convex proxies and
mitered offset on the Hambach DGM1 block, each against an oracle that shares no code with the feature. The probes use the
terrain loader and the block builder of `demos/LigniteDesktop`; they add nothing to the mine simulation.

```bash
dotnet run --project benchmarks/LigniteFeatureProbes -c Release -- canary              # procedural, a few seconds
dotnet run --project benchmarks/LigniteFeatureProbes -c Release -- sweep 0 1           # places 0 and 1; no number: all 8
```

Modes: `canary`, `walls` (procedural timing case), `sweep`, `chain`, `mink`, `collision`, `proxy`, `offset`. Second round:
`cut` (plane cut), `reduce`, `remesh`, `geodesic`, `hole`, `round` (`MeshOffset`), `deform`; with `-dry` (eg `cut-dry`) they
run on a procedural ground.
Third round: `tet` (`MeshTetrahedralization` on the block, default and `KeepInputSurface`), `missing` (offset surface that `MeshOffset` lacks), also with `-dry`.
`G3_TERRAIN_SOURCE` is printed as given: do not put a tile name in it, the places come from fixed seeds, so it gives their position.
With `G3_TERRAIN_RAW` (float32, 10,000 x 10,000, north row first) and `G3_TERRAIN_SOURCE`, the real modes run on 1 m heights from another
source (tried with a USGS 3DEP tile, public domain); results on issue #3204.

`tet` in the default mode also wants the boundary where the library says it is (limits written down on issue #3204 before the check ran):
the wrap's vertices at the offset o from the ground, the ground inside and crossed by neither surface, every tet boundary vertex within 0.5 o of the wrap and every
wrap vertex within 0.5 o of the boundary, and boundary and ground nowhere farther apart than o + alpha + 0.5 o. On a 64 m block o is
0.16 m. Mode `tet-limits` plants defects on procedural 64 m blocks and reports the smallest one caught: drops, lifts and sideways shifts
from 0.05 m, dents and bumps from 0.1 m (0.05 m if the wrap has them too). Not seen: a fault that only fills or keeps space within
alpha of the ground with all vertices still at the offset.

`missing` does not judge points where the offset part is thinner
than 0.02 cells; `beyond` counts those that lie beyond the stated bound. A row of a result that is not certified is "right" only in the
sense that no more is missing than the library states.
One JSON row per case on stdout, without geometry or local paths. The first row has the commit, whether tracked files differ
from it, and the library build. The real modes download the NRW DGM1 tiles (dl-de/zero-2-0) into the user's cache folder; they
are never committed. Every run starts with the canaries and ends with exit code 1 if one is wrong.

Each case has a `verdict`: `right`, `wrong`, `refused` (the library gave no result) or `not judged`. A row is right only if the
same judge, on the same input, rejects planted wrong results in both directions. The last rows are the totals; the exit code is
2 if a case is wrong or not judged.

## Input

8 places in the 10 km block, two per class of relief within 100 m (flat, gentle, bench, steep), drawn with a fixed seed before
the first run. 8 places show causes; they give no failure rate. The second round adds two corners of four map tiles and two walls
of at least 60 degrees, and uses three grounds per place (62 x 62 m): the plain block, a block with a hollow close under the surface,
and a block with an open seam.

## Judges

They share no code with the features.

- `ColumnOracle`: random lines along x, y and z. The expected solid is a union of convex point sets (the tool at both ends of a
  segment, a terrain triangle plus the clearance shape); the interval of a line in such a set comes from trying every triple of
  its points. The result mesh is crossed triangle by triangle. Plain doubles, no tree, predicate or boolean.
- `ClearanceOracle`: the clearance of two meshes along an axis in exact fractions (`BigInteger`), over all pairs of triangles.
  Doubles only sort the candidates. Checked against a version that uses fractions only (1,500 random soups).
- `OffsetJudge`: 20,000 points on both sides of the expected offset surface. A point nearer than 0.95 d to the input, or beyond
  the reach of every face (d), edge and corner (their miter length), has a forced answer; the points in between stay undecided. The share is
  in each row and in the totals.

- `DistanceOracle`: the distance of a point to every triangle near it, in a grid of cells; both directions, at points at most 0.4 m apart.
- `geodesic`: a sheet with a real height profile unrolls to a plane, so every distance is known. On the blocks a known path over the
  surface bounds the distance from above, and the traced path of every vertex, checked triangle by triangle, from below. A drawn path (`MeshGeodesicPath`) must start and end at the right vertices, lie on the surface, have the
  reported length and be locally shortest: straight across every edge when laid flat, at least 180 degrees on both sides of a vertex.
- `hole`: clean, the same shells, nothing changed outside the hole (the default `SmoothedHoleFill` remeshes around it: there nothing
  beyond 6 rings of triangles), and the fill no farther from the removed surface than the heights in the hole differ.
- `round`: 20,000 points, inside exactly where the signed distance to the ground is below the offset, within `BandDeviation`; and
  one vertex of every separate piece lies at the offset distance, on the right side.
- `deform`: finite, the same triangles, exact handles, and motions with a known answer. Biharmonic: an own dense solution of the same problem
  (within 1e-6 m). ARAP: no vertex moves more than 1.5 times as far as the push, and an own minimisation of the same energy gains at most
  0.1 %. Crossings are counted, not judged.

| Mode | Planted on every input |
|---|---|
| `sweep`, `chain` | path or tools 1 cm higher and lower; an empty or unchanged result |
| `mink` | clearance 1 % larger and smaller; an empty result |
| `collision` | asked 1 mm too high and too low; a move 0.1 % longer and shorter |
| `proxy` | without the largest hull; hulls 1 % larger |
| `offset` | results made for 1.2 d and 0.9 d; an empty result; the untouched input |
| `cut` | the plane 1 cm further out and in; an empty result; the uncut ground; the cut without its cap |
| `reduce`, `remesh` | the input itself; an empty result; a triangle missing; an extra box; a shell lost; a vertex moved |
| `geodesic` | distances 1e-9 (sheets) or 1e-6 off, or 2 % too long (blocks); heat 30 % off |
| `geodesic`, paths | the chord; a length 0.1 % off; a point 1 cm off the surface or not a number; the path to another vertex; one crossing moved by 5 % of its edge |
| `hole` | the open hole; a triangle missing; a peak; a vertex outside moved by 1e-6 m; a small closed box above the hole; a vertex that is not a number |
| `round` | offsets of 0.75 and 1.25 of the distance; an empty result; the untouched ground; a small extra box |
| `deform` | a handle 1e-6 m off; a free vertex 4 m (biharmonic also 1e-5 m) off; a vertex that is not a number, free or handle; the rest pose, with and without the handles placed; ARAP also a pose 10 % off |

## Results (2026-12-22, library of master `f6748a48`, 4 cores, 3 runs at a time, .NET 10)

| Mode | Cases | Right | Refused | Slowest | Notes |
|---|---:|---:|---:|---:|---|
| `sweep` | 96 | 96 | 0 | 1.8 s | sweep, and its cut from the 1 m terrain with and without a rounding in between |
| `chain` | 112 | 112 | 0 | 0.5 s | cuts on the rounded result of earlier cuts; a repeated cut removes less than 1.2e-10 m³ |
| `mink` | 32 | 32 | 0 | 3.3 s | 1,040 triangles plus a box or a 12-point ball |
| `collision` | 4,992 questions, 192 moves | all | 0 | 0.56 s per move | down to one step of the last bit, local and UTM coordinates |
| `proxy` | 11 | 11 | 0 | 5.4 s | no gap, no hull larger than its part of the solid; 5 have triangles without area (`hullsNotClean`) |
| `offset` | 30 | 28 | 2 | 14 s | `RoundingNotClean`, one degenerate triangle left, the class of #2979; PR #3260 at `c058c74f` solves both, right |

`offset` was repeated with the library of master `154fa1d0` after the second review moved the judge's own samples off the
undecided band: same outcome, 2 to 16 % of the points stay undecided (median 10 %; before 10 to 20 %).

The first run of the same cases (library `6ac632cc`) had the same outcomes, but its offset judge could not see an offset that is
too large and its clearance oracle could miss a contact; the review of PR #3368 found both.

Two sweep cases have lines that are up to 2.3e-6 m off. Without the rounding repair the difference is below 1e-13 m, so the exact
result is right and the repair moved the surface, within its documented bound.

`walls`: a wheel along a path turned by 36.87 degrees costs about 3 times as much as along x (816 against 271 ms), with twice
the triangles in the result. On terrain the median is 1,167 against 151 ms. Side walls that are off their plane by one bit
explain only part of it (345 ms); the rest is not explained.

## Results of the second round (2026-12-22, library of master `154fa1d0`, 12 places, up to 5 runs at a time)

| Mode | Cases | Right | Refused | Not right | Notes |
|---|---:|---:|---:|---:|---|
| `cut`, `MeshPlaneCut` and `FillHoles` | 630 halves | 472 | 0 | 158 | shape always right; not clean at planes on, or 1e-9 to 1e-5 m beside, a sample height, or on a face |
| `cut`, `SolidPlaneCut` (PR #3374 at `f94ff70a`) | 630 halves | 624 | 6 | 0 | one plane along a face at a tile corner, a piece 1e-6 m thick |
| `reduce`, guarded | 140 | 138 | 0 | 2 | the 2 keep 51 and 58 % of the triangles of a noisy tile corner at 5 cm; surface and distance are right |
| `reduce`, without the guard | 70 | 49 | 0 | 21 | self-intersections after reduction to 10 or 2 % |
| `remesh` | 105 | 96 | 1 | 8 | 7 with fewer than 80 % of the edges near the wanted length, 1 sample 2.19 m off with 4 m edges; refused: `RerunBudgetExceeded` |
| `geodesic`, exact, sheets and blocks | 131 | 131 | 0 | 0 | sheets within 7e-15 of the exact distance |
| `geodesic`, paths | 131 | 131 | 0 | 0 | locally shortest, up to 22 % longer than the shortest on blocks |
| `geodesic`, heat, 1 m sheets | 48 | 47 | 0 | 1 | 4.6 % plus one edge on a wall; stated: up to 3.5 % |
| `hole`, five methods | 515 | 509 | 6 | 0 | all 6 at one place, where the hollow lies just below |
| `round` (`MeshOffset`, 1 m) | 70 | 70 | 0 | 0 | |
| `deform`, ARAP and biharmonic | 350 | 348 | 0 | 2 | the 2 end with `MaxIterations`; crossings in 21 results, the ARAP check for them agrees with the exact one |

`geodesic`, `hole`, `round` and `deform` ran again after the third review of PR #3368 made their judges stricter: the counts are the same. A
`geodesic` path row holds 12 paths.

**Remesher, long thin triangles.** On a generated block with walls of 1 x 60 m triangles and 0.7 m edges, the default 10 passes stop at 253,418
triangles; 60,000 are needed, and 20 passes give 67,166. Alone, the slowest guarded case takes 80 s.

**Reducer, two-sided bound** (measured on 2026-12-22; since the certificate by cuts such a block takes about twice the one-sided time, [ReducerBenchmark](../ReducerBenchmark/README.md)). `MaxDeviationTwoSided` made a generated case of 8,432 triangles 14 to 19 times slower (13.5 to 15.2 s against 0.8 to 1.0 s) for
the same number of triangles. On terrain the slowest case takes 30 s alone.

**Hole fill, distance to the removed surface** (plain blocks, 36 holes): `RefineAndFair` is closer than the default fill inside the hole in 24
and farther in 9; `LiepaHoleFill` is closer than `RefineAndFair` in 24 and farther in 8.

## Limits

`geodesic` on blocks: a distance that is too long by less than the gap to the known path (up to 17 % close to the source on the steepest
place, reported per row) would pass; the sheets cover the same code exactly. `hole`: the limit is loose on steep ground.

`offset`: right means that the distance lies between 0.95 d (the documented lower limit) and the miter reach; whether the corners are
mitred or round is not checked, and a defect smaller than about one cell can pass. `reduce`, `remesh`: distances are taken at points at
most 0.4 m apart, so a bound that holds there is not proven. Random lines can miss a defect smaller than their spacing; `NotCleanReason` covers topology and self-intersections there. Place 1
is too close to the edge of the block for the 1.2 km offset case and is left out of it. Rotating sweeps are not in the library yet
(#3128).
