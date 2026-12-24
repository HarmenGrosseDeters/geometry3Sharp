# Walk on stars probe (issue 3768, 2026-12-24)

Can walk on stars (Sawhney, Miller, Gkioulekas, Crane, ACM TOG 42(4), 2023) give temperatures inside our models without a
tet mesh, and is that of use here? Experiment only: nothing in the library. `Walk.cs` is written from the paper;
`zombie-driver/` runs the authors' code [Zombie](https://github.com/rohan-sawhney/zombie) (MIT, with FCPW, MIT) on the same
problem. Bars and stop rule were fixed on the issue before the runs.

**Verdict.** With insulated walls: right, but not fast enough to use here (3.5 to 10 times over the 10 s bar with the authors'
code at the paper's settings; a tet mesh plus finite elements is 7 to 40 times faster and gives the whole field). With a
fixed value on the whole surface (walk on spheres): fast, under 1 s for 100 points, also on a model our tet mesher refuses.
The library has no caller for that today.

## Run

```
dotnet run -c Release -- known 2000           # known answers, determinism, silhouette off, 16x walks
dotnet run -c Release -- profile m.stl 100    # time per query; writes m.wost (tet surface, points, reference)
dotnet run -c Release -- model m.stl 2000     # FEM reference on three levels, then the walks
dotnet run -c Release -- wos m.wost 2000      # fixed value everywhere; writes m.wost.all
dotnet run -c Release -- raw-file m.stl m.raw # the file's own surface, manufactured solution
cmake -S zombie-driver -B build -DZOMBIE=<clone of zombie with its submodules> && cmake --build build
build/zdriver m.wost 2000 4 0                 # problem walks threads profile [sphere | linear min range] [flip]
```

`EPS=0.01` sets the driver's stopping shell and minimum radius (of the bounding radius, default 0.001). Real models are
Thingi10K files fetched into a temporary folder, deleted after the run and not committed.

## Results (4 cores, cloud machine, one run each, 100 points)

Differences in percent of the temperature range. Bars: rms at most 1 %, 95 of 100 within 2 %, none above 5 %, 10 s.

Known answers, 2,000 walks: box rms 0.89 %, max 2.68 %; flow around an insulated sphere rms 0.39 % (0.10 % at 32,000 walks;
0.53 % with the silhouette query off). Same bytes with 1 and 4 threads and on a second run.

Temperature 0 and 1 on the ends, insulated elsewhere, walks on the tet mesh's surface against its finite elements (the two
finest levels differ by 0.25 % rms on the first model):

| Thingi10K | tets | tet mesh + solve | Zombie 2,000 walks | time | Zombie, shell 0.01 | time | ours | time |
|---|---|---|---|---|---|---|---|---|
| 1004825 | 31,012 | about 5 s | rms 0.80 %, 98/100 | 101 s | rms 0.80 %, 97/100 | 80 s | rms 0.85 %, 96/100 | 432 s |
| 100643 | 22,581 | about 2 s | rms 0.87 %, 95/100 | 78 s | rms 0.72 %, 97/100 | 66 s | - | - |
| 1005281 | 75,266 | about 5 s | rms 0.95 %, 96/100 | 35 s | rms 0.73 %, 99/100 | 33 s | - | - |

- At 200 walks (3 to 8 s on two of them) the rms is about 2.5 to 2.7 %. Shell 0.03 gives rms 1.2 to 1.5 % and 22 to 48 s.
- Steps per walk 238 to 545 (Zombie) and 786 (ours, first model): 45 % of our steps have a radius under 10 times the minimum.
  The paper's mixed examples (its figure 21) show walks above 200 steps too.
- Ours against Zombie per step on the first model (one thread): closest point 1.0 / 0.4 us, silhouette 4.6 / 1.7 us, ray
  2.0 / 0.4 us (Zombie's BVH is vectorized). Ours was not tuned.

The same surfaces and points with a fixed value everywhere (u linear, exact):

| Thingi10K | steps/walk | Zombie time, rms | ours time, rms |
|---|---|---|---|
| 1004825 | 11 | 0.49 s, 0.05 % | 1.6 s, 0.05 % |
| 100643 | 9 | 0.32 s, 0.04 % | 1.3 s, 0.04 % |
| 1005281 | 14 | 0.51 s, 0.10 % | 1.7 s, 0.10 % |
| 100282 (refused by the tet mesher, input file) | 5 | 0.27 s, 0.01 % | - |

A linear function is an easy case for the noise. With six point sources of alternating sign 3 % of the box diagonal
outside the surface (`wos m.wost 2000 sources`, then `SOURCES=m.wost.src zdriver m.wost.srcall 2000 4 0`), same times:

| Thingi10K | rms, max (both solvers within 0.04 % of each other) | spread of the values at the 100 points |
|---|---|---|
| 1004825 | 0.08 %, 0.37 % | 9.4 % of the surface range (standard deviation) |
| 100643 | 0.09 %, 0.48 % | 10.1 % |
| 1005281 | 0.06 %, 0.28 % | 4.1 % |

The peaks next to the sources set the range, so measured against the variation inside, the rms is about 1 to 1.5 %.
Whatever the values, one point's standard deviation at 2,000 walks is at most 1.1 % of the surface range.

## When to open this again

A real need for single values in files without a tet mesh, with the value known on the whole surface; or for insulated
walls, a GPU solver ([WoSX](https://github.com/nv-tlabs/wosx), licence not checked) that changes the time by 10 times.
Otherwise do not repeat the trial.

## Insulated walls on a model with no tet mesh

100282, input file, manufactured solution (u linear, its flux given on the walls, which adds noise the heat problem does not
have): Zombie rms 11 % with 200 walks (85 s), 7.5 % with 800 walks (359 s), 6,200 steps per walk. The same check on a box
gives 0.39 % and on a tet surface 2.0 % (500 walks).

## Weak points

- One random seed per run and 100 points; the accuracy margins at 2,000 walks are small. The time verdict does not depend
  on them.
- The models are the small ones the tet mesher accepts; on the one larger refused model walks are much longer.
- The raw file of 1004825 (faces oriented inward) with insulated walls gives nonsense in Zombie, as given and flipped
  (manufactured check, 25 % and worse). Cause not investigated: the verdict already rejects insulated walls on time.

## Found on the way

A face seen edge-on has to count as seen in the silhouette test (equation 22 of the paper has `<= 0`); with a strict `<` a
walk on the sphere took steps that reach behind it (rms 0.38 % instead of 0.10 % at 32,000 walks). Zombie shows 0.37 % on
the same case with its default settings; why was not checked.

## Repair: opening or crack? (2026-12-24)

Run `dotnet run -c Release -- openings` (about 9 minutes, 4 cores). Question: do walks tell a room with a window from a solid
with a crack or a missing face better than the winding number? Registered on issue 3768. All walls reflect, a sphere of radius 3
absorbs, 20 inside points, 100 walks each. Cube of side 1, opening `a x a`: **room** = walls of thickness 0.05, closed;
**missing** = one-layer box without that square; **crack** = one-layer box with a slit of the same area (width 0.01 up to a = 0.1).

Median steps until a walk escapes:

| a | room | missing | crack | winding number: room / missing / crack |
|---|---|---|---|---|
| 0.4 | 206 | 254 | 289 | 0.00 / 0.98 / 0.98 |
| 0.2 | 356 | 311 | 360 | 0.00 / 0.99 / 0.99 |
| 0.1 | 750 | 364 | 420 | 0.00 / 1.00 / 1.00 |
| 0.05 | 1896 | 506 | 538 | 0.00 / 1.00 / 1.00 |

Verdict: **no**, stopped on the built pairs, no real models. A walk escapes through any opening sooner or later; the step count
follows the opening's size and the wall's thickness, and missing and crack stay within 15 % of each other. The room differs from
the other two in which side its faces show, which the winding number (and the side a plain walk on spheres hits first: front
100 % against back 96 to 100 %) already reads. Rays that hit nothing: 0 to 2.5 %, alike for all three.

Trap: the first run built each quad with its own vertices. Every edge then counted as a silhouette, and walks took 3 to 20 times
more steps. Join vertices and leave no T-junctions before reading step counts.

Weak points: one seed, one shape family; a statistic of where walks leave was not tried (it would locate the opening, which the
mesh's boundary loops already give).
