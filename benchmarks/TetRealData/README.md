# TetRealData

How often the tet meshers give a right result on real models, and the tools that decide what is right ([#2964](https://github.com/HarmenGrosseDeters/geometry3Sharp/issues/2964)). The rates in
[the guide](../../docs/guides/tet-and-volume-meshing-reference.md#tets-inside-a-closed-surface-without-a-wrap-meshenvelopetetrahedralization) and in
[ENVELOPE_TET_MESHING.md](../../docs/algorithms/ENVELOPE_TET_MESHING.md#measured) come from here. Models are fetched when they are needed and deleted afterwards; the repository holds only their names.

```
dotnet build benchmarks/TetRealData -c Release
benchmarks/TetRealData/run.sh <sample> <shard> <shards> <rows file> [most models]
python3 benchmarks/TetRealData/evaluate.py [--class=<arm>] <rows files>
dotnet run -c Release --project benchmarks/TetRealData -- judge <library | finished | default | wrap> <files> [-sides]
dotnet run -c Release --project benchmarks/TetRealData -- judge-faults
python3 -m unittest discover -s benchmarks/TetRealData -p 'test_*.py'      # by hand: no CI job runs them
```

The methods: `library` is `MeshEnvelopeTetrahedralization`, `finished` is `MeshTetrahedralization` with `SurfaceTolerance` = 0.001 and `FinishSurfaceTolerance`, `default` is
`MeshTetrahedralization` with its defaults (since 29 December the first without a wrap, #4466), `wrap` the same with `Method` = `AlphaWrap`. Rows from before that date call the wrap `default`, and so does the table below.

Real-data runs follow [the benchmark rules](../../docs/internal/qa/benchmark-rules.md): first a few models (the last argument of `run.sh`), then the whole sample on runners. A whole sample takes
hours, most of them for the second check.

## What counts as right

The method says `Success` within 900 s, and two checks agree. A model with no result, with a crash or with a second check that was cut off is not right; `evaluate.py` names these, and the models of which it
is not known whether they are closed.

**The judge** (`Judge.cs`):
- valid tets, a border without crossings, no angle below 1 degree, 1st percentile of the smallest angles at least 5 degrees;
- volume error at most 5 % (exact for closed inputs);
- as many parts (parts that touch may be joined), hollow spaces and through holes as the exact union of the input. Shells smaller than 1 % of the diagonal and hollow spaces thinner than 0.2 % may be
  there or not. Bodies stored inside out are read as bodies;
- neither surface farther than 2 % of the diagonal from the other, except in places buried in the solid and gaps narrower than 0.2 %.

**The second check** (`SideCheck.cs`) shares no code with the judge. It asks on both sides of both surfaces whether the input and the tets agree on inside and outside, by plain sums over all triangles.
It passes if they agree everywhere except within 0.5 % of the diagonal from a surface. The wrap has the judge only: the second check would take minutes on its hundreds of thousands of tets.

`judge-faults` runs both checks on right and wrong results with known answers: added spikes, filled pockets, slits and holes, lost or joined parts, also where bodies cross. Reviews planted most of
them, after earlier versions of the judge had accepted them. The second check alone reads three of them otherwise: two right results
with a cell between places that touch in the input, and a filled hole in a thin flange, which is no deeper than 0.38 % of the diagonal. Accepted by intent: what changes the shape by less than 2 % of the diagonal without changing a count.

## The samples

| list in `samples/` | models | source |
|---|---|---|
| `thingi.txt` | 240 drawn at random, 212 of them closed | [Thingi10K](https://huggingface.co/datasets/Thingi10K/Thingi10K) |
| `parts.txt` | the 100 closed ones among 133 random files | [FreeCAD parts library](https://github.com/FreeCAD/FreeCAD-library) at a fixed commit, CC BY 3.0. Files whose folder or model names another licence were left out |
| `web-1.txt`, `web-2.txt` | the 102 closed ones among 425 and among 394 files | Objaverse, CC BY and CC0 only, from row 4001 and from row 5001 of [the random list](../RealDataModulesThingi/objaverse_all_shards.csv) |
| `thingi-known.txt` | 320, 275 of them closed | Thingi10K; the class was built and tuned on them, so they show changes and give no rate |

The class had not seen the first four when they were measured. They are known now: a new rate needs new models. The models of web files and parts are first joined along equal edges and written once
(`facts`, `InputFacts.cs`), so that every method reads the same input.

Every run has the canary 218730: 4,827 tets with the bits DA99F21DFF80. If a change of the class is meant to change its tets, the canary changes with it (`CANARY` in `evaluate.py`).

## Results

Runs on GitHub runners, 27 and 28 December 2026, one process at a time. Right of the closed models (95 % interval), successes that a check refuses in brackets, total time of the method:

| sample | `MeshEnvelopeTetrahedralization` | `SurfaceTolerance` | default |
|---|---|---|---|
| `thingi`, 212 | 206 = 97 % (94 to 99) [0], 5,122 s | 182 = 86 % [13], 4,671 s | 171 = 81 %, 1,615 s |
| `parts`, 100 | 94 = 94 % (88 to 97) [0], 976 s | 85 = 85 % [2], 1,400 s | 75 = 75 %, 462 s |
| `web-1`, 102 | 79 = 77 % (68 to 84) [2], 4,414 s | 70 = 69 % [5], 2,321 s | 57 = 56 %, 1,173 s |
| `web-2`, 102 | 80 = 78 % (69 to 85) [1], 4,436 s | 67 = 66 % [6], 2,338 s | not run |

On #2964: [`thingi`](https://github.com/HarmenGrosseDeters/geometry3Sharp/issues/2964#issuecomment-8126971673), [`parts`](https://github.com/HarmenGrosseDeters/geometry3Sharp/issues/2964#issuecomment-8139488852),
[`web-1`](https://github.com/HarmenGrosseDeters/geometry3Sharp/issues/2964#issuecomment-8131577492), [`web-2`](https://github.com/HarmenGrosseDeters/geometry3Sharp/issues/2964#issuecomment-8142443387).
`evaluate.py` gives these numbers from the logs of those runs, for `web-2` with `--class=library-own`: in that run `library` was the class with a change that was left out, and `library-own` the class as it is.
One of the 425 files of `web-1` (7a91219e53e840f0a641e597fa70cb0b) is in no rate: `facts` did not finish within 600 s, so it is not known whether it is closed. The successes that a check refuses in the default count the judge only.
Two closed files of `thingi`, 1080515 and 1482990, hold several solids, and that run read the first one only. Read whole (28 December), all three methods are right on both again, so the counts stay as they are.

## Limits

- The judge uses the library's own exact union and its measures of angles, volume and shape. Only the second check is independent of them.
- Both checks compare counts and distances. A through hole that moves by less than 2 % of the diagonal within a thin plate is not noticed.
- An open input is not judged: `MeshEnvelopeTetrahedralization` refuses it.
- The parts are hobby parts of one library, no sample of industrial CAD.

The checks come from the prototype of the class ([PR 4016](https://github.com/HarmenGrosseDeters/geometry3Sharp/pull/4016), branch `claude/project-thread-ddq7vz-envelope-run`), which stays there.
