# PrintPrep

Print preparation on `geometry3Sharp`: repair a model, hollow it, cut drain holes, reduce it and slice it, without modifying library code.

**Goal (owner, 2026-12-21, [#3248](https://github.com/HarmenGrosseDeters/geometry3Sharp/issues/3248)):** run all of Thingi10K and make more than 90 % of the models printable. That exercises a large part of the library and leaves a usable feature.

## What "printable" means

The numbers of a run, registered on #3248 before the first run (`Checks/PrintableCheck.cs`):

- **A, printable as a solid part, the 90 % goal** (`printable` in the row): the repaired model is clean, keeps the shape and is thick enough.
  - Shape: 99.9 % of the input's outer surface within 1 % of the diagonal and 99 % within one nozzle width (0.4 mm); 95 % of the result near the input.
  - Thickness: at most 5 % of the area has less than 0.4 mm of material behind it.
  - Size: file units are read as mm if the largest extent is between 5 and 300 mm, else the part is taken as 100 mm large.
- **C1, printable after scaling** (`printable_scaled`, `needed_size_mm`): a part whose only fault is thin walls is scaled up to the smallest size at which
  it prints, at most 200 mm, and judged anew with the same limits (`Checks/SizeCorrection.cs`). Never mixed with A.
  Scaling rounds the coordinates, so surfaces that nearly touch can cross; such a part is repaired once more (`SizeCorrection.Clean`, also in `prepare`).
- **C2 and C, printable after thickening** (`printable_thickened`, `printable_scaled_thickened`): only the faces with less than 0.4 mm behind them move outward, by
  half of what is missing; where they fold into each other, the whole part is offset by that way instead (`thickened_by`,
  `Checks/ThinWallCorrection.cs`). The result is judged against the input as it is. C2 is at the file's size; C counts scaling, thickening, or both.
- **C3, printable with a closed skin** (`printable_wrapped`, `printable_scaled_wrapped`): `MeshAlphaWrap` around the file as it was read, 0.21 mm outside it, so an
  open surface becomes a wall of 0.42 mm (`Checks/WrapCorrection.cs`). A part below 100 mm that this does not help is tried at 100 mm too. `wrapped_visible_kept`
  tells whether all that is visible of the file from 64 directions is still there and every other limit holds, `wrapped_visible_kept_strict` the same for 2,048 directions (true without looking where the verdict passes).
  **Surface hidden inside does not count as lost for a print** (decision on #3248, 2026-12-22): a model with a `_strict` field is in C, and `prepare` accepts its skin and says that what was inside is gone. The same holds for the repaired part itself (`printable_hidden_gone`), if it is as solid as the file and at most 0.1 % of it was empty there. A thin channel behind a bend is below that. The report also gives C by the rule before. This is a rule of PrintPrep alone; the library's repairs and booleans have to keep hidden surface.
  The finer skin also follows where only fine detail that is visible is missing. Rows of probes up to `d17d1881` judged only the last skin; do not mix them.
  **A skin that leaves the solid empty does not count** (#3248, 2026-12-23). It goes in through a missing side or wide gaps and lines the inside. `wrapped_volume` and `scaled_wrapped_volume` tell how much is lost
  (`Checks/LostVolume.cs`): `hollow` if more than 5 % of the solid is empty and that is more than 5 % of the part, `unclear` if that is so only with points of which one measure says inside and the other not. A closed hollow space of the file is none. `prepare` refuses both.
- **An open file as a thin-walled shell** (`wrapped_open_shell`, `scaled_wrapped_open_shell`, `Checks/OpenShell.cs`; on in `prepare` since 2026-12-24, `--no-shells` refuses such files; #3248): a scan without a bottom
  or a room without a wall encloses no solid, so its skin may leave the inside empty. A body that is closed but for a hole has to be solid. Each body of the file is judged for itself: it is open if at least 7 % of all directions lead outside from its inside. A plate thinner than about 1 mm in a large part can slip through and keep a gap of about 0.5 mm inside.
  Two more checks find a closed body inside an open one. A connected piece of the surface whose holes, closed by lids, are less than 7 % of it has to be solid (`Checks/HoledBodies.cs`).
  And a place counts as closed if less than 0.3 % of all directions lead outside, from it and from its surroundings; under a shelf in an open body the surroundings are bright.
  At most 0.1 % of the part may be empty in all of these. A neck parts two bodies, so the head of an open figure has to be solid (`Checks/OpenSpace.cs`).
  The report gives these files as a number of their own; they are not in C.
- **A repair may fill small hollow spaces inside** (PrintPrep alone, #3248, 2026-12-23): the library refuses such a result. PrintPrep takes it (`Checks/FilledHollows.cs`) if the space is closed all around, at most 0.1 % of the
  part was empty in the file, and every filled space is found; the check of the surface follows as always. `prepare` names each with its volume and its place in the file.
  Thickening can close a flat space between two walls that grow; the limit does not hold there, but the space is named too.
  Rows: `hollow_spaces_filled`, `hollow_volume_filled` (units of the file), `hollow_spaces_filled_thickened`.
- **A flat missing bottom may be closed** (`printable_flat_cap`, `Checks/FlatCap.cs`; decision on #3248, 2026-12-23): the verdict refuses the repaired part only as `large_cap`, and at least 99 % of the new surface
  is one plane that faces down (z is up), with no part beyond it. An opening at the top or at a side stays a failure: it may be a vase. The report gives C with and without it. `prepare` closes such a bottom and says so. A never counts it.
- **B, the whole chain:** `overall` is `Pass`. `Pass:ReducedWall` (a thinner wall than asked for) is counted beside it.

The report also gives three stricter readings of A: without models that have a thin feature (a wire, leg or wall patch below 0.4 mm that reaches more than
2 mm, or 3 sample distances on a large part, from thick material; the 5 % of area can hide one), without models that have a part off the bed, and with the
shape tolerance taken from the smaller of the input's and the result's diagonal. Narrow gaps that would fuse are not measured.

Web models are often no solids at all (open sheets). For them the report gives A also over the files where at least half of the visible surface has inside on
one side and outside on the other (`solid_share`, `Checks/VisibleSurface.cs`).

Files without a triangle and flat files are left out and counted. `Unusable` means valid geometry that is no use as a part: a cavity without a drain hole,
no place for a hole, or a loose piece that a step added. The thresholds are not loosened to raise the rate.

See [PREREGISTRATION.md](PREREGISTRATION.md) for the locked checks, tolerances, canaries, and Thingi10K sampling rules.

## Reports & Status

- **Stage 0:** Pre-registration manifest (`preregistration.json`), independent exact oracles (volume, slice area, 2D perimeter nesting/crossings, `2^k` bit identity), cube and hollow-sphere canaries, and oracle mutation tests — **pass**.
- **Stage 1:** [STAGE1_REPORT.md](STAGE1_REPORT.md) — 50 / 50 stratified Thingi10K models (`Load` → `MeshRobustRepair` → `MeshOffset` inward → `MeshPlaneCut`).
- **Stage 2:** [STAGE2_REPORT.md](STAGE2_REPORT.md) — same 50 models end-to-end (`Drain holes` → embossed text, dropped in `printprep-v2` → `Reducer` → `Clipper2` perimeters/infill → overhang & medial-axis thin walls).
- **Stage 3 (500 models):** Sharded manual GitHub Actions workflow [`.github/workflows/printprep-thingi.yml`](../../.github/workflows/printprep-thingi.yml) (`workflow_dispatch`, 8 shards, fetches Thingi10K into `$RUNNER_TEMP`, uploads JSONL + Markdown census only).

## Layout

- `PREREGISTRATION.md` and `preregistration.json` — locked tolerances and sampling plan.
- `SOURCES.md` — dependencies and clean-room references.
- `data/random_order.csv` — one random order of all 10,000 files; its first N are a random sample (for rates).
- `data/web_random_order.csv` — 2,000 web models in random order (IDs only): Objaverse 1.0 (Allen Institute for AI, ODC-By; Sketchfab files), CC BY and CC0 objects
  without animation and age restriction, at most 1,000,000 faces, all 160 parts of the collection. Each ID is the model's page: `https://sketchfab.com/3d-models/<ID>`.
- `data/sample_50.csv` and `data/sample_500.csv` — reproducible stratified Thingi10K ID/path/stratum lists (no mesh files).
- `tools/fetch_thingi10k.py` — local or sharded Thingi10K fetcher (writes meshes outside git).
- `tools/summarize_run.py`, `tools/summarize_stage2.py`, `tools/census_stage3.py` — checks tables, the two rates with their 95 % interval, and the failures by cause.
- `tools/compare_tools.py` — the same files through other tools, judged by the same judge (below) and by `tools/second_judge.py`, which does not use our library (Open3D and Manifold).
- `src/PrintPrep.Core` — pipeline wrappers, independent exact oracles, canaries, and reporting types.
- `src/PrintPrep.Cli` — headless CLI (`prepare`, `canary`, `smoke`, `run-stage1`, `run-stage2`).
- `tests/PrintPrep.Tests` — xUnit canary, oracle mutation, Stage 1, and Stage 2 tests.

## Run Locally

```bash
dotnet test demos/PrintPrep/tests/PrintPrep.Tests -c Release
dotnet run --project demos/PrintPrep/src/PrintPrep.Cli -c Release -- canary
```

## Prepare a Model

```bash
dotnet run --project demos/PrintPrep/src/PrintPrep.Cli -c Release -- prepare model.stl --out part.3mf --size 80
```

Reads STL, OBJ, 3MF, PLY, OFF and glTF, repairs the model and writes one part in mm that stands on the bed. `--size` is the largest extent of the written part in mm (5 to 300). Without it the
file's size counts, read as mm. Walls below 0.4 mm are thickened at that size, and open surfaces
get a closed skin 0.21 mm outside them. A flat missing bottom is closed; a part that would be hollow instead of solid is refused. A file whose surface is open may become a thin-walled shell, and the message says so; with `--no-shells` it is refused. Without `--size` a part is also scaled up, at most to 200 mm, if that is what it takes.
A model that does not pass the check is not written, and the message says why.

## Run a Sweep on GitHub Actions

Pilot first (5 models), then the sample. A rate comes only from the random list: the stratified one overweights difficult inputs.

```bash
gh workflow run printprep-thingi.yml -f ref=<full SHA> -f mode=solid -f sample=random_order.csv -f count=5 -f shards=1 -f question="#3248"
```

`mode=read` repairs nothing: it compares what the reader returns with the faces written in each file (`ReadCheck`).

### Compared with other tools

`mode=compare` runs the files named in `sets` through PrintPrep and through MeshFix, MeshLab, CGAL's alpha wrap, fTetWild, trimesh and PrusaSlicer, one at a time. Every tool reads the original file.
`PrintPrep.Cli compare judge` judges every result with the limits above, and `tools/second_judge.py` judges it again without our library. `tools/compare_tools.py report` prints the table.

Results of 2026-12-23, with the volume check of closed skins: 10 random and 10 difficult Thingi10K files, the collection PrintPrep was developed on, and 20 random web models that development never used. That is a picture and not a rate. Each cell is "printable (by the second judge)":

| tool | Thingi10K random, of 10 | difficult, of 10 | web, of 20 | median s: random / difficult / web | slowest s |
|---|---:|---:|---:|---:|---:|
| PrintPrep `prepare` (repair, closed skin, thicker walls, scale) | 10 (10) | 10 (10) | 12 (11) | 2.5 / 6.6 / 32.1 | over 300 |
| PrintPrep, repair or else closed skin | 10 (10) | 8 (9) | 7 (16) | 1.4 / 3.8 / 10.7 | 86 |
| CGAL alpha wrap (via MeshLab) | 8 (8) | 4 (8) | 4 (10) | 9.3 / 58.9 / 28.6 | over 300 |
| fTetWild, better of two runs | 6 (6) | 5 (6) | 3 (5) | 10.8 / 39.9 / 39.3 | over 300 |
| MeshFix, best of three ways | 5 (6) | 1 (2) | 2 (2) | 0.1 / 0.9 / 0.3 | over 300 |
| MeshLab filters | 3 (6) | 0 (4) | 1 (1) | 0.0 / 0.0 / 0.1 | 13 |
| trimesh | 3 (7) | 1 (5) | 1 (1) | 0.0 / 0.1 / 0.4 | 171 |
| the best other tool for each file | 9 (10) | 7 (9) | 6 (12) | | |

How to read it:

- The second row is the like-for-like one: no other tool thickens walls or scales a part, and `prepare` does both. Where the repair fails, its time and the time of the skin are added.
- Times are the first call in a process on 4 processors, with reading and writing; failed runs count. The processors differ: Xeon 8370C for the Thingi10K files, EPYC 9V74 for the web files.
- `prepare` had 15 of the web files before the volume check. For two of them it is not clear whether they are meant as solid, and the skin would be a thin shell, so it refuses them now. The third needed 288 s then, on a faster Xeon 6975P-C (330 s on a slower one), and over 300 s here.
- The volume check holds for every tool: two skins of CGAL's alpha wrap around difficult files are hollow. fTetWild has one difficult file less than before because it ran into the limit.
- The second judge does not check the volume. It looks at the part from 64 directions and does not test for self-crossing. It is milder where fine or recessed surface is lost, to files that cross themselves, and to thin walls: on one difficult file it accepts walls that our judge calls too thin.
- It rejects one web result of `prepare` through the rounding of its single-precision rays. The same 2,089 rays in double precision find no fault.
- Two of the difficult files were picked as too thin by our own measure.
- 17 of the 20 web files are open. `prepare` refuses 7 of them. It needs over 20 s for 12 of the 20, 11 of them open files.
- The slicer repairs nothing and says nothing about thin walls, so its resin layers are judged: right on 19 of the 20 Thingi10K files (it fills a closed hollow in the other) and 9 of the 20 web files.

```bash
gh workflow run printprep-thingi.yml -f ref=<full SHA> -f mode=compare -f ids=95002 -f sets="random=95002" -f sample=random_order.csv -f shards=1 -f question="#3248 ..."
```

## Rules

- Zero changes to library code outside `demos/PrintPrep/`.
- No mesh files committed; tests and bug repros are procedural C#.
- No GPL code read or ported; papers and docs only.
- A defect counts only when its minimal procedural repro fails on current `master`.
