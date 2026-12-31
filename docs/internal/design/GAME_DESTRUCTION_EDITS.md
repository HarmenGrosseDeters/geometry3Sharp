# Interactive destruction: edit sessions, split cuts and pre-fractured solids

Status: **proposal, design only, for owner review** (2026-12-31). No code. Tiers per step are in section 7.
Consumer: the siege of lantern-lane (PR #177 of `HarmenGrosseDeters/lantern-lane`, `src/LanternLane.Vigil.Core/Siege/`).
The game is the first user. The second user that justifies a library API (AGENT_WORKFLOW section 7) is the lignite
demo, which already has its own version of section 4 (`LIGNITE_THREADING_ARCHITECTURE.md`, `LIGNITE_EXACT_DIG.md`).

## 1. Problem

A trebuchet hit in the siege is an exact boolean on wall blocks. It is correct, but too slow and too fragile for a game
loop. The numbers below come from the PR #177 body and `docs/vigil/siege-sandbox.md` of that branch. The machine is not
named, and the doc does not say how cold and warm were separated. Step 0 (section 7) measures them again.

| Measure (PR #177) | Value |
|---|---|
| Smoke run, largest single impact (`maxBoolMs`) | 911 ms |
| `SolidFracture`, 5 cells, flat faces | 69 ms warm, 309 ms cold |
| `SolidFracture`, rough faces 0.025 | 930 ms warm, 1121-1178 ms cold |
| Two-hit tower topple | 492 ms total, 290 ms "internal" (the PR does not define the split) |

What one impact does today (`SiegeWall.ComputeImpact`):

1. Takes a deep copy of **every** block (`new DMesh3(b.Mesh)`, 64 blocks at start) under a lock, though AABB culling then
   keeps only the blocks the crater touches.
2. Runs **two** exact booleans per hit block: `Difference` and then `Intersection` against the same crater, both with
   `TrackFaceProvenance`. Each builds the same arrangement.
3. Reduces large results (`Reducer`, more than 700 triangles) and splits components.
4. Breaks the cut chunk with `SolidFracture` (up to 5 cells), computed at hit time.
5. Commits only if the **whole-wall** version is unchanged (`TryCommitImpact`). So any commit makes every other cut in
   flight stale. The Godot room (`SiegeRoom.PumpQueuedCuts`) then re-queues the stale cut at the tail, with no retry limit,
   and recomputes it from scratch. At most one cut is in flight.

There is no cancellation and no time budget. The off-thread compute also reads `SiegeTerrain.SampleHeight`, which has no
lock (a game defect, section 6).

## 2. Library search (AGENT_WORKFLOW 3.1)

| Need | Building block | State |
|---|---|---|
| Exact cut | `ExactMeshBoolean`: `MaxPieces`, `EnableEarlyPieceBudgetCheck`, `Cancellation` (token, checked inside the long phases, the instance can compute again), `TrackFaceProvenance`, `PhaseMilliseconds` | public |
| One body against many | `ExactMeshBoolean.IntersectEach` / `DifferenceEach` (A prepared once, parallel, serial equals parallel) | public. `DifferenceEach` is A minus each body, the wrong direction for "block minus crater" |
| Both parts of a cut at once | `ExactMeshPartition` (N solids, material per cell, `ExtractMaterial`, `Interfaces()`) | public, tier L |
| Fracture | `SolidFracture`: `Pieces` (closed, by seed index), `Contacts` (pair and area of the shared surface), `ImpactSeeds` / `RandomSeeds` (SplitMix, same on every platform), `Cancellation` | public; outside the determinism-proof scope; own repeat and 2^k tests |
| Cancellation plumbing | `ICancelSource`, `CancelTokenSource`, `ProgressCancel` (`core/ProgressCancel.cs`) | public |
| Snapshot and commit | lignite: copy-on-write height tiles, edit versions captured at launch, fixed-order commit, recompute when stale (`LIGNITE_THREADING_ARCHITECTURE.md` 2A, 2B.3); `PrepareCut` / `CommitPreparedCut` with a speculation check (`LIGNITE_EXACT_DIG.md` 4.1) | demo code, not library |
| Mesh version | `DMesh3.Timestamp` / `ShapeTimestamp` | per instance only; a copy gets a new counter, so they cannot be compared across a snapshot |
| Warm-up | `docs/examples/ExactMeshBooleanExample.cs` `WarmUp()`: the first boolean costs 0.4-0.6 s of JIT; after it, the first real 588-triangle edit takes 19 ms instead of 485-585 ms | example only; nothing for `SolidFracture` or `ExactMeshPartition` |
| Pooling | `ArrayPool<int>.Shared` and `ArrayPool<long>.Shared` in `DMesh3Buffers` only | no mesh or object pool |
| Chunked digging | `TUNNEL_DIGGER_GAME.md` 4a: chunks 7x faster native, 20x in the browser, than one mesh | measured |

Missing: a snapshot / commit type with per-body versions, a split cut that returns both parts from one arrangement, a
persistent fractured solid with a detach operation, a warm-up entry point.

## 3. How others solve it (prior art)

- **Pre-fracture is the industry default.** Unreal's Chaos Destruction builds Geometry Collections offline (Voronoi and
  clustered fracture). At run time, pieces are released by breaking connection strain thresholds, not by cutting
  ([Destruction Overview, UE 5.9](https://dev.epicgames.com/documentation/unreal-engine/destruction-overview)).
  NVIDIA Blast (BSD-3) does the same with a support graph of chunks.
- **Hierarchical clusters.** Chaos and Blast keep a cluster tree: a hit releases a coarse cluster first and breaks it
  further only where it is hit again. Müller et al. 2013, "Real Time Dynamic Fracture with Volumetric Approximate Convex
  Decompositions" (SIGGRAPH), fracture at run time locally against a pre-decomposed solid, and note that pre-fracture
  is the norm because of its cost.
- **Snapshot, compute, validate, commit** is optimistic concurrency (Kung and Robinson 1981). Our own lignite demo
  already uses it with versions per tile and a fixed commit order.
- **Cold start** in .NET is JIT. ReadyToRun or native AOT compile ahead of time. A warm-up call only helps where AOT is not
  used (the Godot .NET export is JIT by default).

## 4. Proposal

### 4.1 `SolidEditSession`: snapshot and commit with per-body versions (tier M)

A small, non-exact class that holds a set of closed bodies. Each body has an id, a `DMesh3` treated as immutable after
commit, its AABB and a version.

- `Snapshot(AxisAlignedBox3d region)` returns the bodies whose boxes meet the region and their versions. These are
  **references, not copies**: bodies are never edited in place, so no deep copy is needed.
- An edit runs on the snapshot off-thread and returns a change set: the bodies it read and their versions, the removed
  ids, and the new meshes.
- `TryCommit(changeSet)` succeeds only if every body it read still has its version. New ids are given at commit, in a
  fixed order, so the result does not depend on thread timing. A stale change set is reported, not retried in the
  library; the caller decides.
- Cuts on different flanks no longer invalidate each other. Only cuts that read the same body do.
- Cancellation: one `CancellationToken` per edit, passed on to the booleans. The time budget is the caller's
  (`CancellationTokenSource.CancelAfter`). A cancelled edit never commits anything. No library time option (CLAUDE.md:
  an option only if the caller can judge it; the deadline is the caller's to judge).
- Coalescing (`LIGNITE_THREADING_ARCHITECTURE.md` section 4): pending cutters on the same bodies are unioned into one
  cutter before the edit runs. One boolean instead of k.

The determinism rule of the lignite demo carries over: a parallel run with commits in a fixed order is bit-identical to a
serial run (kill rule; mutants "reversed commit order" and "skipped version check").

### 4.2 Split cut: both parts of a cut from one arrangement (tier L)

The game needs `block − crater` (what stays) and `block ∩ crater` (what flies away). Today that is two full booleans.
`ExactMeshPartition` already computes every cell of two solids in one arrangement, and `ExtractMaterial` returns each
part. A thin entry point, for example `ExactMeshBoolean.Split(A, cutter)` returning both closed parts and face provenance,
would roughly halve the cut. Before building: an upper bound (step 0) that measures how much of the 911 ms is the second
boolean. If `ExactMeshPartition` with two materials already gives both parts with provenance at the cost of one boolean,
the new API is only a documented recipe and a test.

### 4.3 `FracturedSolid`: pre-fractured bodies with a detach operation (tier M; uses `SolidFracture`)

- At level build, or lazily the first time a block is damaged, each block is broken with `SolidFracture` into cells. Seeds
  come from `RandomSeeds` with a seed derived from the block id, so every machine gets the same cells.
- The fractured solid stores the cells, `Contacts` as an adjacency graph with areas, and which cells are still attached.
- `Detach(sphere or box)` releases every attached cell whose centroid (or whose cell box) lies in the impact region. That
  costs a lookup, not a boolean. It returns the released cells and the remaining attached set.
- The remaining set renders as its cells. The outer faces of attached cells are the old surface, and the inner faces
  that a detach uncovers carry `InteriorGroupID`, so the "fresh break" look works without provenance tracking.
  Internal faces shared by two still-attached cells also carry `InteriorGroupID` and must be hidden or culled until
  one side detaches (avoiding hidden coplanar faces and z-fighting, as in `TUNNEL_DIGGER_GAME.md` §4b
  `VisibleTriangles`).
- Two levels: a coarse fracture per block (for example 8-16 cells) and, on a second hit on the same cell, a finer fracture
  of that cell only. This mirrors cluster trees in Chaos and Blast.
- The exact crater stays available for special hits (a precise breach shape, a sapper tunnel). The game decides per hit.

Cost moves from hit time to build time: 64 blocks × about 0.07-0.3 s per fracture, spread over the build or done lazily
off-thread. Step 0 measures it.

### 4.4 Warm-up (tier S if docs only; tier M as a separate helper class)

Step 0 first measures whether ReadyToRun in the Godot export removes the cold cost. If it does, the library needs nothing:
a line in the guide (tier S). If not, add a separate non-`ExactMesh*` helper class (for example `SolidWarmUp`, tier M)
that runs small representative cases of `ExactMeshBoolean`, `SolidFracture` and `ExactMeshPartition` on a background
thread at load time. Do not edit `mesh_ops/ExactMeshBoolean.cs` for warm-up (editing `mesh_ops/ExactMesh*` is
restricted-area tier L under `AGENTS.md`). Pooling is not proposed until a profile shows a measurable GC share
(AGENT_WORKFLOW 3: name the stratum and the cost boundary).

## 5. Interface sketch

```csharp
public sealed class SolidEditSession
{
    public int Add(DMesh3 closedBody);                       // returns the body id
    public SolidSnapshot Snapshot(AxisAlignedBox3d region);  // references + versions, no copies
    public SolidCommitStatus TryCommit(SolidChangeSet change); // Committed | Stale | Cancelled | Invalid
    public IReadOnlyList<int> LastCommittedIds { get; }      // ids given at commit, fixed order
}

public sealed class FracturedSolid
{
    public static FracturedSolid Build(DMesh3 closedBody, int cellCount, int seed, CancellationToken ct);
    public FracturedSolidStatus Status { get; }
    public IReadOnlyList<SolidFracture.Piece> Cells { get; }
    public IReadOnlyList<SolidFracture.Contact> Contacts { get; }
    public DetachResult Detach(Vector3d center, double radius);   // released cells, remaining attached set
    public DetachResult Detach(AxisAlignedBox3d region);
}
```

Names and shapes are open. The types reuse `SolidFracture.Piece` and `Contact`.

## 6. Integration into the siege

| Today (PR #177) | With the foundations |
|---|---|
| Deep copy of all blocks per hit | `Snapshot(crater box)`: references to the touched blocks only |
| Whole-wall version, any commit makes all cuts stale | Per-block versions; cuts on other blocks commit |
| Stale cut re-queued at the tail without limit | The game caps retries (for example 2) and then coalesces the cut with the next one |
| `Difference` + `Intersection` per block | One split cut (4.2) for exact hits |
| `SolidFracture` at hit time | `FracturedSolid.Detach` for ordinary hits; exact crater only for special hits |
| No cancellation | The room cancels the cut in flight on reset and new valley (today it only clears the queue) |
| `SiegeTerrain.SampleHeight` read off-thread without a lock | The game passes a height snapshot to the edit (game fix, independent of the library) |

Gameplay effects: hits show in the next frame instead of after up to about 1 s. Several flanks can break at the same time.
Rubble from cells keeps its volume exactly (the cells tile the block), so the stone salvage stays exact.

## 7. Task briefs

Shared sources for all steps: Unreal Chaos Destruction docs (concepts only), NVIDIA Blast (BSD-3, concepts only),
Müller et al. 2013 (SIGGRAPH), Kung and Robinson 1981 (optimistic concurrency). List new citations in the matching
`docs/sources/<domain>.md` catalog (indexed by `docs/SOURCES.md`).

**Step 0: measure (tier S, one session, no library code).**
- Goal: split the 911 ms into its phases and decide 4.2 and 4.4 by numbers.
- Scope: a benchmark under `benchmarks/` (or a test with a stopwatch in lantern-lane) that rebuilds the PR #177 wall
  procedurally and replays the smoke impacts.
- Non-goals: no library API or algorithm changes.
- Interface: none (measurement harness only).
- Acceptance: per phase (snapshot copy, `Difference`, `Intersection`, `Reducer`, components, `SolidFracture`, collapse
  BFS), report the median of 5 runs with cold and warm separated (first call in a fresh process, then repeated) and with
  ReadyToRun on and off; name the machine.
- Sources: shared list above.
- Budget and stop rule: one session. If the second boolean is below 10 % of an impact, 4.2 is dropped (AGENT_WORKFLOW 3,
  upper bound first). If ReadyToRun removes the cold cost, Step 4 becomes docs only.
- Report: benchmark README or PR comment with commands and raw output.

**Step 1: `SolidEditSession` (tier M).**
- Goal: concurrent solid edits commit atomically per touched body in a fixed, deterministic order.
- Scope: a new class in `mesh_ops/` (or `core/`), tests, a guide section. No change to `ExactMeshBoolean`.
- Non-goals: no time option, no retry policy, no change to upstream classes.
- Interface: section 5 (`SolidEditSession`).
- Acceptance: a parallel run of 200 random impacts with fixed-order commits is bit-identical to the serial run (hash of
  all bodies after every commit); mutants "reversed commit order" and "skipped version check" fail a test; a cancelled
  edit leaves the session unchanged; the reuse test (two sessions, same inputs, same result); invariance over
  `Similarity.All()` for the snapshot query.
- Sources: Kung and Robinson 1981; `LIGNITE_THREADING_ARCHITECTURE.md`.
- Budget and stop rule: one session. Stop and report if immutable snapshot references cannot avoid copying under
  concurrent readers without adding locks inside `DMesh3`.
- Report: one PR, independent review (non-exact classes of the checklist).

**Step 2: split cut (tier L, only if step 0 keeps it).**
- Goal: return both `A − B` and `A ∩ B` from one exact arrangement in substantially less time than two booleans.
- Scope: an entry point over `ExactMeshPartition`, or a recipe plus test if the partition already suffices.
- Non-goals: no change to existing two-operand `ExactMeshBoolean` outputs on ordinary inputs; no change to upstream
  classes.
- Interface: section 4.2 (exact signature settled after step 0 checks `ExactMeshPartition` provenance support).
- Acceptance: both parts closed and manifold; volume(A) = volume(A − B) + volume(A ∩ B) by the exact volume intervals;
  bit-identical to the two separate booleans on ordinary inputs, or a stated reason; time at most 0.6 × the two booleans
  on the step 0 cases (median of 5, interleaved against `origin/master`).
- Sources: shared list above; existing `ExactMeshPartition` design docs.
- Budget and stop rule: stops after two rounds without a measured gain.
- Report: one PR, bounds review and hand mutants (AGENTS.md, restricted areas).

**Step 3: `FracturedSolid` (tier M).**
- Goal: pre-fractured bodies detach cells in a lookup without running a boolean at hit time.
- Scope: a new `FracturedSolid` class in `mesh_ops/` reusing `SolidFracture.Piece` and `Contact`, hidden interior-face
  culling for still-attached neighbours, tests and a guide section.
- Non-goals: no physics, no support analysis (a separate note, `GAME_STRUCTURAL_STABILITY.md`), no change to
  `SolidFracture` output.
- Interface: section 5 (`FracturedSolid`).
- Acceptance: the cells tile the block (exact volume sum, as `SolidFracture` tests do); `Detach` of the same region on the
  same build gives the same cells on every run and at every 2^k scale; still-attached interior faces are excluded from
  the visible face set; a detach costs at most 1 ms for 16 cells (median of 5, machine named); the build is deterministic
  for a given `int` seed.
- Sources: shared list above (`SolidFracture` design note).
- Budget and stop rule: one session. Stop and report if pre-fracture build cost exceeds the budget measured in step 0
  across 64 blocks.
- Report: one PR, independent review (non-exact classes and new public API).

**Step 4: warm-up (tier S if docs only; tier M as `SolidWarmUp`),** only if step 0 shows that ReadyToRun does not remove
the cold cost.
- Goal: move JIT cold-start cost off the first gameplay hit.
- Scope: a new non-`ExactMesh*` helper class (e.g., `SolidWarmUp`) plus tests and guide line; no edits to
  `mesh_ops/ExactMeshBoolean.cs`.
- Non-goals: no change to exact arithmetic or boolean outputs; no mesh pooling.
- Interface: `SolidWarmUp.Run()` (idempotent, safe on a background thread).
- Acceptance: after `Run()`, the first edit in a fresh process matches warm median within 1.5× (median of 5, machine
  named); calling `Run()` twice produces identical outputs and no shared-state corruption.
- Sources: `docs/examples/ExactMeshBooleanExample.cs`.
- Budget and stop rule: one session. Drop if ReadyToRun already eliminates the cold spike in step 0.
- Report: one PR, independent review if code is added.

## 8. Open questions for the owner

1. Should `SolidEditSession` live in the library, or stay a documented pattern with the lignite demo and the siege as
   examples? (Two users exist, so the library qualifies by section 7 of the workflow.)
2. Pre-fracture is a change of look: the breach follows cell faces, not the crater sphere. Is that acceptable for ordinary
   hits, with the exact crater kept for special ones?
3. Order: step 0 and step 1 first, step 3 next, step 2 only by the numbers?
