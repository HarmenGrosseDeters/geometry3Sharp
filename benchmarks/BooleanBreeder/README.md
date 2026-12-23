# BooleanBreeder

Searches for scenes where `ExactMeshBoolean` with its rounding repair reports a wrong result as success (#3569).

A scene is a recipe of integers ([Recipe.cs](Recipe.cs)): 2 to 5 parts with scale, stretch, turn, shift, attachment to
another part and last-bit shifts, then the operation and a common frame. So it is small, it replays exactly and it can be
reduced by hand. Three arms share one judge ([Judge.cs](Judge.cs)):

- `breed`: a MAP-Elites archive (Mouret and Clune 2015), one recipe per kind of rounding behaviour, mutated and crossed
- `random`: fresh recipes from the same generator
- `today`: the generators of the tests, `BooleanManySolidsCases` and `ThinPartCases`

`random` and `today` draw the same scenes from the same seed. `breed` does not: its fitness includes the measured time.
Its finds still replay exactly from the log. All runs stop after a CPU time, so their length varies.

**Wrong** means: `RoundingClean` is true and the result is open, or its exact union with itself is not the same signed
surface, or its volume differs from that of the unrounded result by more than the repair's displacement bound times the
area. An exception or a time-out is a find too. The volume check is coarse: a lost part of less volume goes unnoticed.
A result that is wrong only by inside-out parts thinner than one unit in the last place is logged as `sliver`, not as a
find: `RoundingClean` documents that limit.

## Nightly run

The job `boolean-random` of `.github/workflows/nightly.yml` runs `nightly <seed> <cpu seconds> <log>`: the `random` arm with
the run number as the seed, 10 CPU minutes. It is a report: finds are a warning in the run, listed in its summary, and the
log (recipes, no geometry) is the artifact `boolean-random`. Replay them with `replay <log>` on the logged commit. The job
fails only if the canary does: the scene of #3609 must come out right, and the judge must still refuse an inside-out box and
a lost one.

```
dotnet build -c Release
export DOTNET_PROCESSOR_COUNT=1
dotnet bin/Release/net10.0/BooleanBreeder.dll run breed 1 900 breed-1.log    # arm, seed, CPU seconds, log
dotnet bin/Release/net10.0/BooleanBreeder.dll replay breed-1.log             # judge the finds again
dotnet bin/Release/net10.0/BooleanBreeder.dll explain <recipe>               # parts and removals, step by step
dotnet bin/Release/net10.0/BooleanBreeder.dll shrink "[]" <recipe>           # the smallest recipe whose verdict keeps the mark
dotnet bin/Release/net10.0/BooleanBreeder.dll valid <file of recipes>        # are the operands solids?
```

To run against an older library, copy this folder and the three linked harness files into a checkout of that commit.

## Result of 2026-12-23 (#3569)

8 seeds per arm, 15 CPU minutes per run, library `a6872af3`, finds with an operand that is no solid left out. Median CPU seconds to the first find (finds per CPU hour):

| defect | breed | random | today |
|---|---|---|---|
| #3379 | 310 (17) | 238 (6.5) | 92 (40) |
| #3463 | 235 (10.5) | 370 (7.5) | 80 (50) |

Breeding missed the registered bar (half the median time of the better of the other two) and is not worth its code as a
search method. The recipe generator is: `breed` and `random` found #3609 (a thin shell removed by the rounding repair
without judging what it enclosed) in large numbers, `today` not once.
