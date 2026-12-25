# TetEnvelopeMesher

Prototype for [#2964](https://github.com/HarmenGrosseDeters/geometry3Sharp/issues/2964): tets directly on the input surface, without an alpha wrap. The surface may
move by at most 0.1 % of the diagonal (the *envelope*). Not part of the library.

```
dotnet run -c Release --project benchmarks/TetEnvelopeMesher -- insertion <stl files or cube, plate, hollow, antenna, inward, one-inward, open, fin> [-v] [-d]
dotnet run -c Release --project benchmarks/TetEnvelopeMesher -- mesh <...> [-v] [-nothin]
dotnet run -c Release --project benchmarks/TetEnvelopeMesher -- judge <envelope | default | tolerance | finished | tets.bin> <...>
dotnet run -c Release --project benchmarks/TetEnvelopeMesher -- judge-faults
```

`insertion` stops after the surface is in the mesh and the tets are labelled inside or outside. `mesh` runs the whole method and prints the independent check. `judge`
runs one method and applies the common judge:

- valid tets, border without crossings, 1st percentile of the dihedral angles at least 5 degrees, no tet below 1 degree;
- volume error at most 5 % (exact symmetric difference for closed inputs);
- the exact union of a closed input and the result have the same parts, hollow spaces and through holes. Shells thinner than 0.2 % or smaller than 1 % of the diagonal may be
  there or not. Bodies stored inside out are read as bodies;
- neither surface is farther than 2 % of the diagonal from the other. Not counted: places buried in the solid, and gaps narrower than 0.2 %. For an open input only the way from
  the input to the result counts, because the result has to close the opening; open inputs are listed separately.

`judge-faults` checks the judge itself on 15 right and 22 wrong results with known answers (added spikes, filled pockets, slits and through holes, lost or joined parts, also
where bodies cross or the input is open). The first version of the judge accepted seven such faults (review of PR 4016). Not seen: what sticks out by less than 2 % of the diagonal.

`tets.bin` is another program's result (two
int32 counts, points as doubles, tets as int32).

## Prior art

Y. Hu, T. Schneider, B. Wang, D. Zorin, D. Panozzo, "Fast Tetrahedral Meshing in the Wild", ACM TOG 39(4), 2020
([arXiv 1908.03581](https://arxiv.org/abs/1908.03581)): triangles are inserted one at a time into a background mesh in floating point, then the mesh is improved while its surface
stays in an envelope. Written from the paper; no code of the published program (MPL-2.0) was copied or ported. It runs here only as a black box (`pytetwild`) for comparison.

## Steps, and where they differ from the paper

1. **Prepare.** Scale by a power of 2, weld, simplify within 0.8 envelopes. Edges longer than the target length are halved: the planes of long thin triangles side by side cut each
   other's tets again and again (one model: 5,806 triangles gave 6.8 million tets, with halved edges 1.3 million).
2. **Background.** Delaunay tets of the surface points and a grid.
3. **Insertion by edge splits only.** The edges that a triangle's plane cuts, in the tets the triangle passes *through*, are split one after the other, the longest first.
   Every new edge ends on the plane, so no table of subdivisions is needed and the mesh cannot get gaps. Touching does not count as passing through: an earlier prototype
   counted it, had to refuse triangles for it, and leaked there. Where a tet that is flat up to rounding would turn over, the cuts through it move along their
   edges by less than 0.0005 envelopes off the plane.
4. **Labels.** Tets clearly off the surface take the side of the winding number (inside from 1/2 up, or from -1/2 down: bodies stored inside out). Slivers at the surface take the side of a neighbour, across the largest face that no
   triangle covers first, so that a pinhole does not let the inside leak out.
5. **Border repair.** Where the border is not a surface (crossing parts), a tube of 0.2 envelopes around the place becomes inside.
6. **Improvement.** Splits, collapses, swaps and Newton smoothing on the AMIPS energy until the worst tet is below 10, at most 80 rounds. Unlike the paper, every new border face
   is *certified* within the envelope (`TriangleDeviationBounds`), and the border keeps its topology. Gaps narrower than the envelope that keep tets bad are closed after 20 rounds.
   This step and the border repair can so change the number of holes or parts; all others keep it. The outside only has to exist: its energy counts a tenth and its own edges are not split.
   *Thin walls and slits* (below 0.4 % of the diagonal): there every point is close to the input, so their rims could move in without leaving the envelope (a fin 0.16 % thick lost 10 %).
   Points on their creases are attached to border faces, and a step that would take the border away from one is refused. *Openings:* the border faces across them count as input.
7. **Coarsen** where small edges are no longer needed.
8. **Check.** The result is refused with a reason if it is empty or not valid, has flat tets, lost a part of the input or the rim of a thin wall, is more than 5 % off in volume, or
   has other parts or holes. A wrong shape is tried once more with half the tolerance.

No limit depends on the clock; the only parallel loop (the winding numbers) decides every tet by itself. Two runs give the same bits.

## Results

Registrations and full results: #2964, comments 8071201479 (gates) and after. Tuned on ten Thingi10K models, then ten fresh ones drawn by seed with the state frozen
(2026-12-25). Tets / volume error (exact symmetric difference where the input is closed, else sampled) / smallest angle and its 1st percentile in degrees:

| model | this method | default | `SurfaceTolerance` 0.001 | fTetWild (`pytetwild` 0.4.2) |
|---|---|---|---|---|
| 83852 | 27,542 / 4.81 % / 7.4, 11.9 | 336,333 / 4.51 % / 10.0, 11.2 | as the default | border not a manifold |
| 1772294 | 10,196 / 0.20 % / 7.8, 16.5 | 31,444 / 1.45 % / 10.0, 11.4 | as the default | not finished after 25 min |
| 92417 | 11,028 / 0.28 % / 8.8, 12.7 | 240,150 / 4.44 % / 10.0, 11.7 | as the default | border not a manifold |
| 852089 | 4,334 / 0.15 % / 14.4, 21.6 | 10,326 / 3.20 % / 10.0, 11.7 | 1,050 / 0.31 % / 7.8, 9.1 | 7,763 / 0.06 % / 17.9, 24.3 |
| 195682 | 17,625 / 0.79 % / 9.4, 18.9 | 165,128 / 1.91 % / 10.0, 11.5 | as the default | border not a manifold |
| 94662 | 2,105 / 1.33 % / 11.8, 22.5 | 36,617 / 1.91 % / 10.0, 11.5 | 5,189 / 0.95 % / 7.3, 10.1 | 5,697 / 0.74 % / 11.5, 22.3 |
| 126286 | 474 / 0.00 % / 10.2, 15.5 | 24,489 / 3.54 % / 10.0, 11.2 | 522 / 0.56 % / 7.0, 7.7 | 586 / 0.00 % / 15.5, 21.6 |
| 65587 | 3,569 / 0.01 % / 9.1, 17.1 | 319,759 / 2.00 % / 10.0, 11.7 | 3,688 / 4.47 % / 4.3, 6.8 | 4,689 / 0.02 % / 13.2, 22.1 |
| 264707 | 11,558 / 0.16 % / 11.8, 22.1 | 10,113 / 1.44 % / 10.0, 11.5 | as the default | 22,102 / 0.09 % / 13.0, 20.6 |
| 39880 | 10,974 / 1.01 % / 7.8, 15.2 | 63,850 / 4.46 % / 10.0, 11.4 | 83,868 / 2.58 % / 1.2, 9.7 | 54,866 / 0.98 % / 10.8, 23.3 |

Solved by the common judge: 10, 10, 10 and 6 of 10. fTetWild does not promise a manifold border, so its 6 says little about it. "As the default": the option fell back to the wrap.
Ten models cannot tell the success rates of the first three apart. What they show is fewer tets than the default (median factor 11, from 0.9 to 90) and a smaller volume error on nine of ten.

Known shapes: cube, hollow box (volume 0.875, one hollow) and cube with an antenna are exact; plate 1 x 1 x 0.003: 27,487 tets, 0.6 % volume error. A result without the antenna is rejected.

The judge of that comparison does not compare the topology of inputs that cross themselves. The `strict:` part of its output does (parts and hollow spaces against the exact
union or the input's own count). By it the default is wrong on one of the ten (92417: two parts joined, a hollow space lost), this method on none of the closed ones.

## Limits

- No success rate yet: ten fresh models only. The default solves 86 to 89 of 100, so 100 fresh models are the next test.
- Slower than the default on eight of the ten. Most of the time goes into the envelope questions of the improvement, on large inputs into the simplification.
- Walls about as thin as the envelope lose volume (83852: 4.81 % at 0.1 % of the diagonal; with an envelope of 0.05 % it is 0.89 %, checked by volumes, with 56,300 tets).
- Smallest angles of 7 to 14 degrees; the default stops at 10.
- Parts that cross are united; gaps narrower than the envelope may close when the tets there cannot be made good otherwise.
- Vertices are doubles; there is no rational fallback. No triangle was left out on any of the 20 models.
