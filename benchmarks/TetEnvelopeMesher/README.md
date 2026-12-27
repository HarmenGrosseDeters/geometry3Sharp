# TetEnvelopeMesher

Prototype for [#2964](https://github.com/HarmenGrosseDeters/geometry3Sharp/issues/2964): tets directly on the input surface, without an alpha wrap. The surface may
move by at most 0.1 % of the diagonal (the *envelope*). Not part of the library.

```
dotnet run -c Release --project benchmarks/TetEnvelopeMesher -- insertion <stl files or cube, plate, hollow, antenna, inward, one-inward, turned, open, fin> [-v] [-d]
dotnet run -c Release --project benchmarks/TetEnvelopeMesher -- mesh <...> [-v] [-nothin]
dotnet run -c Release --project benchmarks/TetEnvelopeMesher -- judge <envelope | default | tolerance | finished | tets.bin> <...>
dotnet run -c Release --project benchmarks/TetEnvelopeMesher -- judge-faults
```

`insertion` stops after the surface is in the mesh and the tets are labelled inside or outside. `mesh` runs the whole method and prints the independent check. `judge`
runs one method and applies the common judge:

- valid tets, border without crossings, 1st percentile of the dihedral angles at least 5 degrees, no tet below 1 degree;
- volume error at most 5 % (exact symmetric difference for closed inputs);
- the exact union of a closed input and the result have the same number of parts (parts that touch may be joined), hollow spaces and through holes. Shells smaller than 1 % of the diagonal, and hollows thinner than
  0.2 %, may be there or not. Bodies stored inside out are read as bodies;
- neither surface is farther than 2 % of the diagonal from the other. Not counted: places buried in the solid, and gaps narrower than 0.2 %. The result of an open input has to
  close the opening: its border may be far from the input only where the winding number of the input is between 0.2 and 0.8.

Judged more weakly, and listed separately: *open* inputs (no count of parts and holes), a union that *touches itself* in an edge or a point (holes not compared, a hollow there may
count or not) and a union that did not finish in 60 s.

`judge-faults` checks the judge itself on right and wrong results with known answers (added spikes, filled pockets, slits and through holes, lost or joined parts, also where bodies
cross, with more than 64 parts, or with an open input). Two reviews of PR 4016 planted most of them: the first version of the judge accepted seven, the second seven more. Still
accepted, by intent: what changes by less than 2 % of the diagonal, and a hole or hollow moved by less than that within a thin plate, because only numbers are compared. Two bodies joined
across a gap narrower than 0.2 % are refused.

`tets.bin` is another program's result (two
int32 counts, points as doubles, tets as int32).

## Prior art

Y. Hu, T. Schneider, B. Wang, D. Zorin, D. Panozzo, "Fast Tetrahedral Meshing in the Wild", ACM TOG 39(4), 2020
([arXiv 1908.03581](https://arxiv.org/abs/1908.03581)): triangles are inserted one at a time into a background mesh in floating point, then the mesh is improved while its surface
stays in an envelope. Written from the paper; no code of the published program (MPL-2.0) was copied or ported. It runs here only as a black box (`pytetwild`) for comparison.

## Steps, and where they differ from the paper

1. **Prepare.** Scale by a power of 2, weld, simplify within 0.8 envelopes (above 20,000 triangles first by quadrics alone to 0.2 envelopes, which is cheap and not certified). Edges longer than the target length are halved: the planes of long thin triangles side by side cut each
   other's tets again and again (one model: 5,806 triangles gave 6.8 million tets, with halved edges 1.3 million).
2. **Background.** Delaunay tets of the surface points and a grid.
3. **Insertion by edge splits only.** The edges that a triangle's plane cuts, in the tets the triangle passes *through*, are split one after the other, the longest first.
   Every new edge ends on the plane, so no table of subdivisions is needed and the mesh cannot get gaps. Touching does not count as passing through: an earlier prototype
   counted it, had to refuse triangles for it, and leaked there. Where a tet that is flat up to rounding would turn over, the cuts through it move along their
   edges by less than 0.0005 envelopes off the plane.
4. **Labels.** Tets clearly off the surface take the side of the winding number (inside from 1/2 up, or from -1/2 down: bodies stored inside out). Slivers at the surface take the side of a neighbour, across the largest face that no
   triangle covers first, so that a pinhole does not let the inside leak out. The pieces of one background tet that hang together share one question.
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

`run_shard.sh` runs one part of the registered test on a runner, `evaluate.py <rows>` applies the registered decision to the rows.

## Results

Registrations and full results: #2964, comments 8071201479 (gates) and after. The 20 models below are known ones (ten of gate 3, ten of the review of PR 4016) and the canary 218730.
The method was changed after they were seen, so they show the state and give no rate. Run 51844309104 on GitHub runners, 2026-12-25, one process at a time. "Finished": `SurfaceTolerance`
= 0.001 with `FinishSurfaceTolerance`. Tets / volume error (exact for closed inputs, else sampled) / smallest angle and its 1st percentile in degrees / time without the judge:

| model | this method | `SurfaceTolerance`, finished | default |
|---|---|---|---|
| 83852 | 55,630 / 0.91 % / 7.1, 11.3 / 86 s | **wrong** 336,333 / 4.51 % / 10.0, 11.2 / 29 s | **wrong** 336,333 / 4.51 % / 10.0, 11.2 / 23 s |
| 1772294 (open) | 10,165 / 0.30 % / 9.1, 15.4 / 55 s | 31,444 / 1.45 % / 10.0, 11.4 / 15 s | 31,444 / 1.45 % / 10.0, 11.4 / 16 s |
| 92417 | 16,455 / 0.23 % / 7.8, 13.0 / 22 s | **wrong** 240,150 / 4.44 % / 10.0, 11.7 / 30 s | **wrong** 240,150 / 4.44 % / 10.0, 11.7 / 8 s |
| 852089 | 4,362 / 0.15 % / 14.3, 20.9 / 4 s | 1,181 / 0.31 % / 10.0, 10.1 / 3 s | 10,326 / 3.20 % / 10.0, 11.7 / 1 s |
| 195682 (open) | 16,921 / 0.80 % / 9.2, 16.8 / 21 s | 165,128 / 1.91 % / 10.0, 11.5 / 35 s | 165,128 / 1.91 % / 10.0, 11.5 / 11 s |
| 94662 | 2,105 / 1.32 % / 9.8, 22.2 / 7 s | 5,287 / 0.95 % / 10.0, 10.2 / 9 s | 36,617 / 1.91 % / 10.0, 11.5 / 3 s |
| 126286 | 470 / 0.00 % / 10.2, 15.5 / 2 s | 540 / 0.56 % / 10.0, 10.1 / 1 s | 24,489 / 3.54 % / 10.0, 11.2 / 2 s |
| 65587 | 3,566 / 0.01 % / 9.1, 17.1 / 4 s | 4,822 / 4.05 % / 7.0, 9.1 / 6 s | 319,759 / 2.00 % / 10.0, 11.7 / 9 s |
| 264707 | 11,558 / 0.16 % / 16.0, 21.4 / 11 s | 10,113 / 1.44 % / 10.0, 11.5 / 21 s | 10,113 / 1.44 % / 10.0, 11.5 / 1 s |
| 39880 | 12,866 / 1.03 % / 8.3, 15.5 / 13 s | 87,960 / 2.59 % / 6.2, 10.0 / 30 s | 63,850 / 4.46 % / 10.0, 11.4 / 3 s |
| 95418 | 11,606 / 0.12 % / 10.0, 18.6 / 11 s | **wrong** 14,816 / 3.49 % / 10.0, 11.3 / 2 s | **wrong** 14,816 / 3.49 % / 10.0, 11.3 / 2 s |
| 69932 | 2,762 / 0.24 % / 13.4, 23.7 / 3 s | 3,253 / 0.57 % / 10.0, 10.1 / 4 s | 154,789 / 0.44 % / 10.0, 11.9 / 6 s |
| 99911 | 2,567 / 0.44 % / 10.8, 15.6 / 5 s | 29,310 / 1.14 % / 1.6, 6.8 / 32 s | 34,652 / 1.69 % / 10.0, 11.7 / 3 s |
| 734962 | 10,925 / 1.58 % / 7.8, 16.2 / 11 s | 50,899 / 2.35 % / 3.8, 9.2 / 27 s | 139,567 / 2.05 % / 10.0, 11.5 / 5 s |
| 557384 | 3,104 / 0.39 % / 9.4, 23.8 / 13 s | 7,089 / 2.83 % / 6.4, 9.6 / 51 s | 71,702 / 3.53 % / 10.0, 11.7 / 4 s |
| 1036464 | 5,750 / 0.38 % / 11.3, 18.3 / 9 s | 6,179 / 0.60 % / 5.4, 9.9 / 10 s | **wrong** 7,240 / 4.37 % / 10.0, 11.7 / 1 s |
| 886948 | 18,728 / 0.43 % / 10.1, 16.3 / 44 s | 62,593 / 1.55 % / 10.0, 11.3 / 26 s | 62,593 / 1.55 % / 10.0, 11.3 / 6 s |
| 120756 | 1,875 / 0.00 % / 18.4, 23.7 / 2 s | 235 / 0.73 % / 10.0, 10.1 / 1 s | 53,979 / 1.59 % / 10.0, 11.6 / 2 s |
| 40986 | 4,946 / 1.42 % / 11.1, 18.7 / 12 s | 5,062 / 1.31 % / 6.0, 10.0 / 15 s | 23,871 / 1.79 % / 10.0, 11.3 / 3 s |
| 117682 (open) | refused | refused | refused |
| 218730 | 4,389 / 0.26 % / 18.1, 21.4 / 8 s | 3,402 / 0.35 % / 5.7, 9.9 / 11 s | **wrong** 7,730 / 2.92 % / 10.0, 11.6 / 2 s |

Right by the judge: this method 20 of 21, `SurfaceTolerance` 17 with and without the finish, the default 15. 117682 has loose sheets that enclose nothing; every method refuses it.
92417 has two bodies of which one is 0.12 % of the diagonal thick; the others join them, which the judge refuses since its second version. On the 17 models that both solve, the median
1st percentile of the angles is 18.3 degrees against 10.1 (higher on all 17), the median tet count 4,389 against 6,179. The very smallest angle is hardly better (median 10.2 and
10.0). The time is 0.80 of the other's in the median and 224 against 296 s in total; the largest input (1772294, 341,349 triangles) takes 55 against 15 s.

fTetWild (`pytetwild` 0.4.2, black box) gave a manifold border on 6 of the first ten; it does not promise one.

Known shapes: cube, hollow box, box inside out, two boxes of which one is inside out, and a cube with an antenna are exact; plate 1 x 1 x 0.003: 27,454 tets, 0.6 % volume error; a fin
0.16 % of the diagonal thick keeps its rim within 0.28 %.

The same model gives the same bits on every machine tried (Intel and AMD, Ubuntu 24.04 and 26.04) and at a scale by a power of 2. For that the cube root in the energy is our own:
the C library's differs between the two systems in the last bit, and 83852 once came out with other tets and a wrong through hole.

## Limits

- No success rate yet: 100 fresh models are the next test.
- Time on large inputs: the largest one takes 3.6 times as long as with `SurfaceTolerance`.
- Walls about as thin as the envelope lose volume; where it is more than 5 % the second try with half the envelope helps (83852: 0.9 %).
- A plate as thin as the envelope itself: 72 s and tets down to 2.5 degrees.
- Two crossing bodies of which one is inside out: the overlap is empty (winding number 0), as in the rest of the library.
- Parts that cross are united; gaps narrower than the envelope may close when the tets there cannot be made good otherwise.
- Vertices are doubles; there is no rational fallback. Triangles were left out on one of the models tried (3 of 35,556 on 117682).
