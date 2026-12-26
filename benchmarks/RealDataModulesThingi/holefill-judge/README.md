# Judge for smooth hole fills (#3930)

Measures a rule for `SmoothedHoleFill` against the library's default on holes cut into real models, whose right surface is known. This branch is for measuring only and is not for master.

## Add a rule (about 10 minutes)

1. `../HoleFeatures.cs` describes what lies around a rim: shares of the rim by the angle of the triangle beside it, the walls further down, the sharpest corner. Write the rule there, like `PieceOfFace` (rule E).
2. In `Arm()` of `../HoleBulge.cs`, give the rule a letter: where it says yes, `EnableLaplacianSmooth = false`. Any other change of the fill can stand there too.
3. Put the letter into the arms (`"fLPE"`, three places). `f` prints the angles, `L` is the library, `P` never smooths where the rim is flat. The variable `ARMS` sets the arms for a local run.

## Run

- Local, up to 10 models: `dotnet RealDataModulesThingi.dll <mesh> holefill`. The four known cases (box, cylinder, sphere, frustum) come first and need no file; the sphere's cap must equal L, the box lid must be flat.
- On runners: workflow `real-data-modules-thingi.yml`, `modules=holefill`, `ref=<commit>`, `ids=` from `models.txt`, 10 shards, `timeout_s=420`. 120 models take about 30 minutes.
- Judge: `python3 -I extract.py rows-*.jsonl > rows.txt`, then `python3 judge.py rows.txt E`.

## The holes

| Kind | What is missing | What it tests |
|---|---|---|
| F | a piece of a flat face | must become flat |
| W | a whole flat face | must become flat |
| C | a random patch | must not get worse |
| T, U | a cap cut off by a plane (U: along an axis, up to 30 % deep) | flat rim, part not flat: against a flat fill |
| S | everything above the plane of a face (step, boss) | the face is still there, part not flat |
| B | a boss or pocket inside a face | the same |
| N | the open files' own holes | what happens in practice |

Distances are in hole diameters `d`: the larger of fill to original and original to fill. A flat hole bulges above 0.05 d, and a hole is worse above 0.02 d.

## Rules for a fair test

- Bars used last: F at most a tenth of the default's bulges, F and W together at most half; C at most 1 % worse; T and U at most 1 %, none by more than 0.2 d; S and B (where the rule acts) at most 5 % and not more worse than better.
- Tune on `tuning`, and take models that `models.txt` does not list for the final test.
- Use at least 100 models. With 58, a rule that spoils 7 % of the caps looked harmless.
- Look at N too. The best rule so far cured 93 of 150 cut holes and none of the 5 real bulges.
- A model that does not finish loses all its rows (3 to 5 % of the models before the cure of #4081).

## Tried so far

Numbers of all eight rules: #3930, comments 8078041364, 8078404216, 8079327810, 8080252696.
