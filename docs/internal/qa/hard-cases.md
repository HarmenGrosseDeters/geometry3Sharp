# Known hard repair files

Real files on which `MeshRobustRepair` has been wrong, refused or slow, or on which a judge was wrong, one or a few per cause. They are for checking a change before it is merged.
They find errors and give **no rate**: they were chosen because they are hard. The random sample stays the proof ([#4098](https://github.com/HarmenGrosseDeters/geometry3Sharp/issues/4098)).

The list is [`benchmarks/MeshAutoRepairThingi/hard_cases.csv`](../../../benchmarks/MeshAutoRepairThingi/hard_cases.csv): ids and numbers only, no mesh is in the repository. The files are fetched, used and deleted.

## Run

Build the benchmark and the judge once ([README](../../../benchmarks/MeshAutoRepairThingi/README.md)), then:

```
python3 benchmarks/MeshAutoRepairThingi/random_rates.py hard rows.jsonl --data /tmp/hard            # all files
python3 benchmarks/MeshAutoRepairThingi/random_rates.py hard rows.jsonl --data /tmp/hard --ids a,b  # some of them
```

It prints each file beside its last seen result and marks what changed. A change is not a verdict: look at the file's row.
A cloud machine may run at most 10 real models at once (temporary folder, deleted afterwards).

Verdicts are those of the judge in `random_rates.py`; the column "`hard` printed" is one run of all 30 files on GitHub runners, library 600fd1b5 ([run](https://github.com/HarmenGrosseDeters/geometry3Sharp/actions/runs/52581344300)).
The beta checks use a finer judge, and some results were judged by eye. Where that differs, the column "how it is known" says so: `right` in the last column is then not the truth about the file.
Three rows depend on the machine's speed (limits of 120 s per repair and 300 s for the judge): b5ec2a7a, df0dcc9b (115 s) and Thingi10K 1527410 (judge 284 s).

## Adding a file

Add a row when a cause is found: the smallest file that shows it, what the right result is and how that is known, and the issue or PR. Leave `last_result` and `last_commit` empty until a run of this command has printed them.
A file leaves the list only when a smaller one shows the same cause.

## Wrong results that were or are silent

| file | triangles | kind of difficulty | right result, and how it is known | `hard` printed | where |
|---|---|---|---|---|---|
| e8ce3c16 | 1,481 | attic filled by a guessed surface | attic stays empty, or marked (blind judges) | other_solid [ThickenedSurface] | #3733 |
| 9ea93fce | 5,120 | thin piece lost | mark (cuts) | right [OuterSurface] | #4098 8166275871 |
| 41806fca | 6,348 | thin rods (inward winding) lost | mark (cuts at the places the mark names) | right [OuterSurface] | #4098 8166275871, PR 4506 |
| 9970ee2e | 6,642 | hollow touches a notch along one edge | hollow space kept, or refused (winding number of every part 0 in the filled place; made block models) | look_hollow | #4098 8186976896, PR 4665 |
| d9d324bc | 18,328 | thin rounded plate lost | mark (cuts) | right [OuterSurface] | #4098 8166275871 |
| 11e055b4 | 26,069 | outer half of a wall end lost | mark (cuts) | right [OuterSurface] | #4098 8166275871 |
| c72983be | 27,460 | flat sheets dropped | mark (61 sheets counted) | right [OpenSurface] | #4098 8175015716 |
| 4ed8c2cf | 37,704 | slots filled | slots stay open, or marked (blind judges (#3733: wrong, no mark, 2.5 % lost)) | right | #3733, #3248 8027724934 |
| 1200c694 | 122,798 | bands without thickness dropped | closed result cannot keep them: mark (exact step drops zero-volume shells; the finer judge of the beta checks says lost_fine) | right [OpenSurface] | #4098 8175015716, PR 4621 |
| 6e240367 | 481,360 | moved wall of a small hollow space | 34 hollow spaces kept, no mark (volume equals the file to 1e-10) | right | #4098 8177948975, PR 4628 |

## Right results that look wrong (tests of the judge)

| file | triangles | kind of difficulty | right result, and how it is known | `hard` printed | where |
|---|---|---|---|---|---|
| 34cad11e | 80 | every triangle twice, opposite ways | the body once (numbers of the second beta sample) | right | #4098 8186976896 |
| Thingi10K 96306 | 457 | closed file with faces pointing both ways | judge on turned-to-agree copy (#4098 8119378939) | other_solid | #4098 8119378939 |
| 6da25f30 | 680 | large part stored inside out | solid, not hollow (winding -1 also outside other parts) | look_hollow | #4098 8186976896 |
| d358cce4 | 1,760 | surface behind lids of open parts | inner surface may go (none of 100,000 surface points outside the result; the finer judge says lost_fine) | right | #4098 8175732267 |
| f9873fb6 | 6,620 | all 28 parts stored inside out | solids, not hollows (winding -1 outside all other parts) | right | #4098 8186976896 |
| 66a32e08 | 16,568 | stored twice facing the same way | judge without copies (#4098 8119378939) | other_solid | #4098 8119378939 |
| edbbe38f | 50,152 | mirrored copy of a part, inside out | solid where it sticks out (winding of every part alone) | look_hollow | #4098 8175006967 |
| 356f2eab | 146,520 | open tube read as a solid by the judge | do not count the room as solid (picture) | other_solid [EnclosedSpace] | memory note release-rates-4098 |
| Thingi10K 1527410 | 2,274,166 | end cap turned, winding number not whole | result of the repair (ray crossing counts, blind check) | right | #4098 8190423882 |

## Open: wrong, refused or too slow

| file | triangles | kind of difficulty | right result, and how it is known | `hard` printed | where |
|---|---|---|---|---|---|
| 68c128c3 | 68 | refused: hollow space filled (68 triangles) | hollow kept, or a justified refusal (not judged yet) | refused | #4098 |
| aae14c42 | 220 | sheets only, no solid (220 triangles) | refused or marked (judge) | lost_surface [ThickenedSurface] | #4098 |
| f88bdd91 | 678 | open surface lost by the grid step | surface kept or marked (judge) | refused [OpenSurface, Body, ThickenedSurface] | #4098 |
| 5b76a98e | 1,080 | other solid | same solid, or marked (judge) | other_solid [UnclearHollowSpace] | #4098 |
| Thingi10K 1004827 | 4,356 | refused: hollow space filled | hollow kept, or a justified refusal (not judged yet) | refused | #4098 8186976896 |
| Thingi10K 89802 | 5,696 | small flaw: a piece lost | every body kept, or marked (judge) | lost_body [OuterSurface] | #4098 |
| 65574d22 | 7,616 | body lost without a mark | every body kept, or marked (judge) | lost_body | #4098 |
| df0dcc9b | 7,664 | no answer in 120 s (7,664 triangles) | answer within 20 s (time) | other_solid [ThickenedSurface, UnclearHollowSpace] | #4098 |
| 1abbb454 | 12,886 | closing of a wide opening is a guess | no single right answer: mark (winding 0.1 to 0.35 near 744 open edges) | other_solid | #4098 8175006967 |
| Thingi10K 38318 | 13,150 | hollow of a skull filled, dome cut off | hollow and dome kept, or marked (looked at with cuts) | lost_surface [NarrowSpace] | #4098 |
| b5ec2a7a | 75,812 | refused after 188 s | answer within 20 s (time) | timeout | #4098 8186976896 (refused after 188 s there) |

Not in the list: the rotated 718,788-triangle input of [#2359](https://github.com/HarmenGrosseDeters/geometry3Sharp/issues/2359) (hours; the tool does not rotate), and faults that only made scenes show (#4576, #4386), which live in the tests.

## Choosing unknown files

Studied on 2026-12-29 on results that existed already (rule made on 800 older files, tested on 537 files of the two beta samples; [plan written before](https://github.com/HarmenGrosseDeters/geometry3Sharp/issues/4098#issuecomment-8193736808)).
Hit: not judged right, or marked. Lift: hit rate among the 20 % ranked highest, divided by that of all files.

| ranked by, web files (22 % hits) | lift |
|---|---|
| names, tags, categories | 1.0 (no better than random) |
| listed face count alone | 1.6 |
| facts read from the file | 2.3 |
| facts and metadata | 2.4 |

- **Names, tags and categories don't help** on web files. A second, blind analysis agrees (1.2 [0.8 to 1.7]; text adds 0.07 [-0.13 to 0.24] to the file facts). On Thingi10K the numbers are too small to tell (9 hits).
- **The collection does:** 22 % of the web files hit, 5 % of the Thingi10K files.
- **The meaning of an object does not tell whether it is hollow.** Right results with a hollow space inside: 26 % of 43 web files named cup, box, house, car and so on, 19 % of 384 others; Thingi10K 5 % and 5 %.
- **File facts that do help** (web test files of the beta samples, hit with and without): neighbours facing different ways 67 % and 15 %; more than 100 parts 57 % and 17 %; repeated triangles 47 % and 15 %; edges with more than two triangles 45 % and 11 %.
- A simple order for small web files (at most 20,000 triangles): 2 points for turned neighbours, 1 each for more than 10 parts, edges with more than two triangles, and crossing triangles. Hits: 0 of 57 with 0 points, 23 of 44 with 3 or more, 34 of 207 over all.
  These points were chosen after seeing the same files, so the next new files are their first test.
