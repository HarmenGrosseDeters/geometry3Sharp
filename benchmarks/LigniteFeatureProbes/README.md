# LigniteFeatureProbes

Newer library features on real terrain (issue #3204): swept volume, Minkowski sum, exact collision, convex proxies and
mitered offset on the Hambach DGM1 block, each against an oracle that shares no code with the feature. The probes use the
terrain loader and the block builder of `demos/LigniteDesktop`; they add nothing to the mine simulation.

```bash
dotnet run --project benchmarks/LigniteFeatureProbes -c Release -- canary              # procedural, a few seconds
dotnet run --project benchmarks/LigniteFeatureProbes -c Release -- sweep 0 1           # places 0 and 1; no number: all 8
```

Modes: `canary`, `walls` (procedural timing case), `sweep`, `chain`, `mink`, `collision`, `proxy`, `offset`. One JSON row per
case on stdout, without geometry or local paths. Set `G3_REF_SHA` to log the commit. The real modes download the NRW DGM1
tiles (dl-de/zero-2-0) into the user's cache folder; they are never committed. Every run starts with the canaries and ends
with exit code 1 if one is wrong. A violation is a row to look at, not an exit code.

## Input

8 places in the 10 km block, two per class of relief within 100 m (flat, gentle, bench, steep), drawn with a fixed seed before
the first run. 8 places show causes; they give no failure rate.

## Oracles

- `ColumnOracle`: random lines along x, y and z. The expected solid is a union of convex point sets (the tool at both ends of a
  segment, a terrain triangle plus the clearance shape); the interval of a line in such a set comes from trying every triple of
  its points. The result mesh is crossed triangle by triangle. Plain doubles, no tree, predicate or boolean.
- `ClearanceOracle`: the clearance of two meshes along an axis in exact fractions (`BigInteger`), over all pairs of triangles.
- Canaries: known volumes, tools equal to their convex parts, a drop with a known time, and planted errors that must be seen
  (a vertex moved by 1 cm, a clearance 1 mm too large, a corner raised by one bit, a missing convex part, an offset 10 % short).

## Results (2026-12-22, library at `6ac632cc`, 4 cores, .NET 10)

| Mode | Cases | Right | Slowest | Notes |
|---|---:|---:|---:|---|
| `sweep` | 96 | 96 | 1.9 s | sweep, and its cut from the 1 m terrain with and without a rounding in between |
| `chain` | 112 | 112 | 0.7 s | cuts on the rounded result of earlier cuts; a repeated cut removes less than 1.2e-10 m³ |
| `mink` | 32 | 32 | 5.3 s | 1,040 triangles plus a box or a 12-point ball |
| `collision` | 4,992 questions, 192 moves | all | 0.43 s per move | down to one step of the last bit, local and UTM coordinates |
| `proxy` | 11 | 11 | 3.4 s | hulls cover the solid without a gap; 1 to 8 hulls |
| `offset` | 30 | 28 | 10.6 s | 2 refusals (`RoundingNotClean`, one degenerate triangle left), the class of #2979; PR #3260 at `c058c74f` solves both |

Two sweep cases have lines that are up to 2.3e-6 m off. Without the rounding repair the difference is below 1e-13 m, so the exact
result is right and the repair moved the surface, within its documented bound.

`walls`: a wheel along a path turned by 36.87 degrees costs about 3 times as much as along x (816 against 271 ms), with twice
the triangles in the result. On terrain the median is 1,167 against 151 ms. Side walls that are off their plane by one bit
explain only part of it (345 ms); the rest is not explained.

## Limits

Random lines can miss a defect smaller than their spacing; `NotCleanReason` covers topology and self-intersections there. Place 1
is too close to the edge of the block for the 1.2 km offset case and is left out of it. Rotating sweeps are not in the library yet
(#3128).
