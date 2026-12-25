# ArapClearanceGuardProbe

Spike of research track 4 ([note](https://github.com/HarmenGrosseDeters/geometry3Sharp/blob/f30fc4b172493fbbe0a9ee4e6cbbd556a96aa0eb/docs/internal/research/ARAP_CLEARANCE_GUARD_SPIKE_2026-12.md), not library code). Compares, for an ARAP drag of K frames,
"solve, then `MeshSweepCollision` (serial) per frame" with a per-vertex clearance bound (the displacement lemma) that certifies a frame without a sweep,
falling back to the sweep when a vertex used up its bound. The ARAP path is the same for both, so the final positions are identical by construction.

```
dotnet run -c Release --project benchmarks/ArapClearanceGuardProbe -- sound
dotnet run -c Release --project benchmarks/ArapClearanceGuardProbe -- run case=far_bars frames=240 radius=1.0 [hops=0] [gamma=0.45]
```

Cases: `far_small` (known gain), `far_bars`, `far_bars_coarse`, `slide_gap` (negative control), `sphere_dent` (smooth sphere pushed by a handle, no contact reached), `torus_irregular` (irregular torus with a thin gap). `radius` is the stencil search radius in mean edge lengths.

The same measurement is available inside the ARAP module of `RealDataModulesThingi` with the environment variable `ARAP_GUARD_PROBE=1` (off by default; the run 49090382666 used commit d41f291f, where it was on). Stopped 2026-12-13, see the note.

`ARAP_SI=1` switches the ARAP module of `RealDataModulesThingi` to the introduced-self-intersection measurement (`ArapSi.cs`: five motions, exact check and sweep cost, canary); without it the module is unchanged and `ARAP_GUARD_PROBE=1` adds the guard probe to the bend case.
