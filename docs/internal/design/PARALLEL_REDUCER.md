# Reducer in patches on all cores (`Reducer.PatchMode`)

Issue #2229. Code: `mesh/Reducer.Patches.cs`, tests: `ReducerPatchTests`. Own work, no paper behind it.

## Why not one queue on several threads

The common queue takes the cheapest collapse of the whole mesh, and each collapse changes the costs around it. Testing collapses ahead in parallel and
making them on one core keeps the result bit for bit, but was only 1.04 to 1.27 times as fast on 4 cores: the edits and the queue are too large a share.

## Method

1. Quadrics, reference normals and the boundary flags are computed for the whole mesh, as on one core.
2. The triangles are halved along the longest axis of their centers until a patch has at most 16,000. Only the mesh decides, so the cut is the same with any
   number of threads.
3. Each patch reduces a copy of its triangles. A border vertex stays where it is. A collapse between two of them, or one that would join two of them, is refused,
   because the whole mesh may have that edge in another patch. The patches around a border vertex all add to its error, and none sees the others. So each may use
   an equal part of what the vertex has left below the limit. The vertex does not move, so the parts add up and the sum keeps to the limit.
4. All patches share one limit on the quadric error, raised step by step until the count is reached. In each step a patch may take a part of what is left that
   goes by its number of edges below the limit. Equal parts made flat regions too dense and cost 4 % of mean distance on one model.
5. The collapses of the patches are applied to the caller's mesh one patch after the other. So ids, attributes, constraints and the sums of the quadrics are as
   on one core.
6. The next round cuts elsewhere. With less than a factor of 4 to go, a round does all of it inside the patches, and the last round works only on strips of 3
   steps along the borders. With more to go, a round takes a share (0.75 in the logarithm of the count, at most about a factor of 8), so that the borders
   stay below a third of a patch.
7. No round, and no patch of it, goes below 4 triangles for each held vertex, and a round ends when the limit rises 4,096 times for less than 2 % of the triangles. One queue does
   the rest.
8. A mesh that has become small, and the last few collapses, go to the common queue.
9. A patch takes no collapse with an error (to the planes) above 1/6400 of the diagonal: 1/64 of the error that a run which misses its count goes back to
   (`Reducer.StepBack.cs`). The common queue does those. It matters where few triangles are left for a large part or the count can't be reached: patches spend them inside while cheap
   collapses wait at their borders. The queue goes by the error times the area, the limit by the error alone. So the edges that a patch refuses count as done when the next limit is chosen.
   Else the limit rises until dear collapses of large area take their place (3.4 times as far off on a ground under small rough balls). In a run of three variants on 37 unused models at 50, 25,
   10 and 2 % (3 copies each) no model was then over 1.1 times as far off on average as on one core in all its copies; with 1/16 up to two were, with 1/64 and nothing counted up to five (#4714).

With `PreventSelfIntersections` each patch checks itself, and the whole result is checked at the end. If two patches crossed, the input is reduced again on one core.

The rules of one core hold in the patches too: rims of two-sided sheets count as borders of the whole mesh (#4622), the limit on far vertices goes by the box of the
whole mesh, flat areas and fixed vertices have the same order (#4644, #4663), and `LargestErrorEstimate` covers all rounds.

`Automatic` is the default (owner decision 2026-12-30, #4714) and starts at 500,000 triangles. The size was chosen with an earlier version of this code, on 98 web
models: from there on the gain on 4 cores was clear and the loss on one core small. The figures of the code as it is are below; smaller sizes were not measured again. It
stays on one core where a collapse asks a projection target: that is the caller's code and may keep a state between two calls.

## What went wrong on the way

- One round with fixed borders left them dense: mean distance 1.35 times that of one core at a tenth of the triangles.
- The last 2 % taken from the strips alone gave the largest distances there. Now the shared limit decides there too.
- A web model of thin rings and coarse parts had 3,766 held vertices in 4 patches. The count could not be reached there, the limit rose without end, and the
  coarse parts were ruined: 17 % of the diagonal in one of four copies. Hence the two stops of step 7.
- A constraint target is compared by reference. A wrapper that passed on the vertex id made two vertices on one target strangers; the patch now keeps the ids.
- Each patch checked only its own sum at a border vertex, so `ReduceToMaxQuadricError` went up to 1.29 times over its limit at the default patch size.
- A border vertex next to an open border counted as two boundary vertices, and the wrong one could go.
- A patch did a collapse that the whole mesh refuses, because the triangle or open border in the way was in another patch: a tetrahedron cut by a border, or a
  vertex where two parts meet. The reduction ended with an error (a web model of 1,840 parts). Now the patch refuses both.
- The same error once more: two closed fans in two patches met in one vertex, and each patch pulled an open border into it (a web model with a tiny folded part, in one of three
  moved copies). Whether the vertex is on an open border was asked before the round. Now a patch pulls no open border across an inner edge into a held vertex.
- The lowest count held for the whole mesh only. A patch inside a dense part of a mixed model has nothing else to give and was taken down to its border. At a tenth, two
  web models had 1.14 (4 moved copies) and 1.05 times (7 copies; 1.24 unmoved) the mean distance of one core. Now each patch has its own lowest count, and what it can't give is not asked of the others: 0.96 to
  1.06 times on average of 6 and 7 slightly moved copies.
- A relief on a flat bottom kept all 1,194 needles of the bottom at a tenth of its triangles (one core: none). They run across the whole model, so every cut parts them from
  one of the walls and their ends are held in every round. Now, where many edges at the last borders have less than 1/1024 of the limit reached, the surroundings of all
  borders become one patch without a cut between two rounds, and it takes what is below a quarter of the limit. (Taking only the 1/1024 left needles on a bottom that
  is uneven by a thousandth of an edge.)

## Limits

- A result differs from that of one core, so the default changed the output of `Reducer` from 500,000 triangles on. Reductions inside other operations keep one core
  (`Reducer.OnOneCore`): several of them run at once already, and their results were judged with it.
- A reduction that gets stuck on one core, because a large area limit refuses most collapses, can go further in patches, as each round tries again.
- The largest distance of one run is noisy. One place decides it, and random points miss it, so measure it with `MeshHausdorffDistance`. On one core, moving each
  vertex by up to a thousandth of an edge changed it by up to 1.17 times on two web models, and a count 1 % smaller by up to 1.6 times. Another order of the
  triangles changes nothing on one core and so hides this. Averaged over eight moved copies the patches were at 1.00 to 1.05 times that of one core.

## Measured on large models (2026-12-30)

40 real models of 500,000 to 1,500,000 triangles, three copies each, GitHub runners with 4 cores (#2229). Medians of 39 models; one, known before, is counted apart. Without `CheckSelfIntersections`; with all defaults 0.89x, 1.10x and 1.39x at 25 % on 1, 2 and 4 cores.

| Kept | 1 core | 2 cores | 4 cores | Mean distance against one core |
|---|---|---|---|---|
| 50 % | 0.78x | 1.02x | 1.31x | 0.99 |
| 25 % | 0.86x | 1.13x | 1.50x | 1.00 |
| 10 % | 0.94x | 1.20x | 1.63x | 0.99 |
| 2 % | | | | 1.00 |

The same bits on 1, 2 and 4 cores, no new crossings and no new defects. No model is over 1.1 times as far off on average over its copies at 50, 25 and 10 %. At 2 % two are, both where the
count is missed. With 12 more copies one was chance (0.99) and the other stays at 1.24: one core stopped 76 % above the count, the patches reached it in 11 of 12 copies.

At 50 % the gain is smallest, because setting up, cutting, copying the patches and writing them back take as long however little is removed. The limit of point 9 costs time too:
with 1/16 4 cores were faster at 25 and 10 % (about a tenth), but more models came out worse at 10 and 2 %. More than 4 cores are not measured.
