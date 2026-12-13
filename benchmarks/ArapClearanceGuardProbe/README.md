# ArapClearanceGuardProbe

Spike of research track 4 ([note](../../docs/research/ARAP_CLEARANCE_GUARD_SPIKE_2026-12.md), not library code). Compares, for an ARAP drag of K frames,
"solve, then `MeshSweepCollision` (serial) per frame" with a per-vertex clearance bound (the displacement lemma) that certifies a frame without a sweep,
falling back to the sweep when a vertex used up its bound. The ARAP path is the same for both, so the final positions are identical by construction.

```
dotnet run -c Release --project benchmarks/ArapClearanceGuardProbe -- sound
dotnet run -c Release --project benchmarks/ArapClearanceGuardProbe -- run case=far_bars frames=240 radius=1.0 [hops=0] [gamma=0.45]
```

Cases: `far_small` (known gain), `far_bars`, `far_bars_coarse`, `slide_gap` (negative control). `radius` is the stencil search radius in mean edge lengths.
