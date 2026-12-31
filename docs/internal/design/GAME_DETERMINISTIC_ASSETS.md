# Stable bakes and world hashes for games

Status: **proposal, design only, for owner review** (2026-12-31). No code. Tiers per step in section 7.
Consumers: lantern-lane (`HarmenGrosseDeters/lantern-lane`): the Vigil character bakes and golden hashes (PR #177),
the siege measuring tool (PR #179), the Platformer and Poly replay hashes, and the LAN play of the hunt
(`LanternLane.Hunt`'s `ManorSimulation` / `ManorGameRoot.Net.cs`).

## 1. Problem

**Bakes change silently.** The Vigil characters are built from implicit parts with `MarchingCubes` and `Reducer` and
baked to `Characters/*/figure.bin` (`Room3D/HunterBody.cs`, `--bake-figure=` and siblings). The file is a raw
`BinaryWriter` stream: no magic, no format version, no library version, no input parameters. If the resource is missing,
the game silently builds the figure at run time instead.

On PR #177, commit `f56a488` had to re-bake all four figures (same sizes, different content) and refresh two golden SHAs
right after the submodule bump `7e2ca248 → 8e0535be` (2902 library commits). Which library change moved the output is not
known. `MarchingCubes` and `Reducer` are upstream classes, and AGENTS.md says ordinary inputs of upstream classes keep
their last bits; either the change was a recorded defect fix, or the rule was broken without notice.

**Golden hashes move for reasons that do not matter.** `VillaTests.OldRooms_MatchStoredSoulsliteBaselines_StepByStep`
hashes a text line per step that includes obstacle polygon areas. Two rows changed with the bump while every gameplay
metric stayed the same.

**Every game invents its own hash.** SHA-256 over text (villa tests), byte-wise FNV-1a with -0 normalized
(`PlatformerSimulation.ComputeCanonicalStateHash`), word-wise FNV over scalars and enemy positions (`tools/SiegeMeasure`,
which hashes keep HP, stone budget, alive enemy positions/HP and only the breached volume for wall geometry—not the wall
meshes themselves). None hashes mesh connectivity canonically. The LAN play of the hunt (`LanternLane.Hunt`'s
`ManorSimulation` / `ManorGameRoot.Net.cs`) is state sync without any checksum; the only gate is the module version ids
of both assemblies.

## 2. Library search (AGENT_WORKFLOW 3.1)

| Need | Building block | State |
|---|---|---|
| Canonical mesh order | `MeshCanonicalOrder.Copy` (sort vertices by position, ties by old id; rotate triangles; drops normals, colours, UVs, groups) | internal; ties make it id-dependent |
| Mesh hash | `HashBuilder` (32-bit, built on `double.GetHashCode`, not promised stable); `DeterminismHarness/Trace.cs` (FNV-1a in id order, id-dependent); about 120 private test helpers | no public canonical hash |
| Binary mesh file | `.g3mesh` (`BinaryG3Writer`, `gSerialization.Store`: raw internal buffers incl. free slots; "not intended for exchange"; version is a mutable static) | public but internal-format |
| Determinism evidence | `DETERMINISM.md` (L0 on all cases; bit identity across runtimes for booleans, repair, Reducer, MarchingCubes etc. on libm-free inputs; arm64 = x64 on 50/50), `DETERMINISM_PROOF.md` (exact kernel; WebAssembly outside L1, measured only) | docs; nothing about stability across library versions |
| Library version at run time | `<Version>` in the csproj | no runtime constant, no output or algorithm version |
| Output change record | `UPSTREAM_CHANGES.md` (by topic against 1.0.324, no versions or dates); REVIEW_CHECKLIST: a changed result of an existing method is recorded there | no channel for consumers |

## 3. How others solve it (prior art)

- **Lockstep desync detection:** every client hashes the game state each tick and the hashes are compared; on a mismatch,
  per-subsystem hashes narrow the cause, and a ring of recent hashes is dumped (Fiedler, "Deterministic Lockstep",
  gafferongames.com; "Detecting Synchronisation Problems in Networked Lockstep Games", diva-portal 2016; the RTS practice
  described in many post-mortems).
- **Asset pipelines:** Unity and Unreal key imported assets by a hash of (source, importer version, settings) and re-import
  when any of them changes. The importer version is bumped by hand when its output changes. A bake records what made it.
- **Content hashing:** Git and Nix address content by a hash of a canonical serialization. A canonical form is the
  prerequisite, not the hash function.
- **Hash functions:** xxHash64 (BSD-2, published spec) or SipHash for speed; SHA-256 where collisions must be ruled out.

## 4. Proposal

### 4.1 `MeshContentHash`: a public canonical hash (tier M)

Definition, independent of vertex and triangle ids, free slots and compaction:

1. Each triangle becomes the triple of its vertex coordinates, rotated so the lexicographically smallest corner comes first
   (orientation kept). Coordinates and optional floating-point channels are compared and hashed as bit patterns, with -0
   mapped to +0; NaN and `±Infinity` are refused with `MeshHashStatus.NonFiniteCoordinate`. An empty mesh returns a valid,
   documented hash of the empty stream.
2. Optional channels per triangle are aligned with the rotated corner order in a fixed order: group id, per-corner UVs,
   per-corner normals, colours. The caller picks the channels; the default is geometry plus groups.
3. Triangles are sorted lexicographically by their rotated coordinate triple **and then by all selected optional
   channels** (duplicates kept, so multiplicity counts and coincident-coordinate triangles with distinct attributes have
   an unambiguous order).
4. The sorted stream is hashed with a fixed, documented function. Two outputs: 64 bits for per-tick use, SHA-256 for
   assets and golden tests.

This is canonical even when two vertices share a position (where `MeshCanonicalOrder` falls back to ids). Cost O(T log T);
a per-tick variant that trusts the id order (`Ordered` mode, O(T)) is offered for meshes whose ids are already stable.

### 4.2 `WorldHash`: per-subsystem hashing for replays and network play (tier M)

A small builder: `Add(string subsystem, ulong hash)`, `TryAdd(subsystem, double)` (-0 to +0; refuses NaN and
`±Infinity`), and `TryAdd(subsystem, DMesh3)` (propagates `MeshHashStatus` so `Combined` never silently hashes invalid
input). Subsystems are combined and returned in **ordinal-sorted order of subsystem name** (independent of call order),
and repeated additions to the same subsystem name accumulate in call order rather than overwriting. Per-body mesh
hashes are cached by the caller and recomputed only when a body changes. A mismatch report names the first differing
subsystem.

### 4.3 A versioned bake container (tier M)

A documented binary container for baked meshes, separate from `.g3mesh`:

- Header: magic, container version, library version (informational), a **producer record** written by the caller
  (operation names, parameters, input seed), and the content hash of each mesh (4.1).
- Payload: compact vertices, triangles, groups and the channels the caller chose, in canonical order (so the file of a
  given mesh is unique).
- The reader verifies the hashes. A loader that finds a missing or mismatching bake reports it instead of rebuilding
  silently.

The game then gets a CI check: re-run the bake recipes and compare content hashes with the stored ones. On a bump that
changes a bake, the check fails with the names of the changed meshes, and the re-bake is a deliberate commit.

### 4.4 Output-change notice for consumers (policy, owner decision)

Today the last-bits rule binds only upstream classes. Proposal: a short, dated "output changes" list per merged PR that
changes the result of any public operation on ordinary inputs (upstream or fork), in `UPSTREAM_CHANGES.md` or a new file.
A consumer bumping the submodule then knows which bakes and golden hashes to expect to move.

## 5. Interface sketch

```csharp
public enum MeshHashStatus { Ok, NonFiniteCoordinate, InvalidInput }

public static class MeshContentHash
{
    public static MeshHashStatus TryHash64(DMesh3 mesh, out ulong hash,
                                           MeshHashChannels channels = MeshHashChannels.Groups);
    public static MeshHashStatus TrySha256(DMesh3 mesh, out byte[] digest,
                                           MeshHashChannels channels = MeshHashChannels.Groups);
    public static MeshHashStatus TryHash64Ordered(DMesh3 mesh, out ulong hash,
                                                  MeshHashChannels channels = MeshHashChannels.Groups);
}

public sealed class WorldHash
{
    public void Add(string subsystem, ulong value);
    public MeshHashStatus TryAdd(string subsystem, double value);
    public MeshHashStatus TryAdd(string subsystem, DMesh3 mesh,
                                 MeshHashChannels channels = MeshHashChannels.Groups);
    public MeshHashStatus Status { get; }
    public ulong Combined { get; }                                   // ordinal-sorted by subsystem name
    public IReadOnlyList<(string Subsystem, ulong Hash)> Subsystems { get; }
}
```

## 6. Integration into the game

| Today | With the foundations |
|---|---|
| `figure.bin` raw stream; silent rebuild if missing | Bake container with producer record and hashes; a missing or stale bake is an error in debug builds and a test failure |
| Re-bake and SHA refresh discovered after a bump | CI check names the changed bakes; the output-change list says why |
| Villa golden rows hash polygon areas as text | Hash the gameplay state plus `MeshContentHash` of the obstacles; a geometry change that does not move gameplay shows as a changed geometry hash only, separately from the gameplay hash |
| SiegeMeasure hashes scalars only | `WorldHash` with subsystems `walls` (per-block content hashes), `terrain`, `water`, `units`, `economy` |
| Hunt LAN (`LanternLane.Hunt`): state sync without a checksum | The host sends `WorldHash.Combined` every N steps; the guest compares after applying the snapshot and reports the first differing subsystem (cheap, catches snapshot bugs) |
| Platformer "same hash on x64, ARM64, WASM" claimed, not tested | A CI leg runs one replay on two runtimes and compares the hash |

Lockstep for the siege (two PCs running the same simulation from inputs only) becomes possible once the world hash shows
that simulations stay equal. That decision is the game's; the library provides the hash and the determinism evidence.

## 7. Task briefs

Shared sources: Fiedler ("Deterministic Lockstep"), xxHash64 published specification (BSD-2), FIPS 180-4 (SHA-256). List
new citations in the matching `docs/sources/<domain>.md` catalog (indexed by `docs/SOURCES.md`).

**Step 0: find what moved the bakes (tier S, one session, no library code).**
- Goal: identify the library commit in `7e2ca248..8e0535be` that changed `figure.bin` and check whether it matches the
  upstream last-bits rule.
- Scope: a small console host over `HunterBody.Build()` comparing a content hash while bisecting the library submodule.
- Non-goals: no library code edits, no re-bake commits.
- Interface: none (one-off bisect script).
- Acceptance: name the first differing commit, its PR, and whether the change is recorded as a defect fix in
  `UPSTREAM_CHANGES.md`; file an issue if it is not.
- Sources: `docs/UPSTREAM_CHANGES.md`.
- Budget and stop rule: one session, about 12 builds (log2 of 2902). Stop if build failures outside the bisect target
  block progress and report the narrowed range.
- Report: issue or summary comment with exact commits and commands.

**Step 1: `MeshContentHash` and `WorldHash` (tier M).**
- Goal: provide canonical, platform-stable mesh and multi-subsystem world hashes for bakes, golden tests and network
  checks.
- Scope: two public classes in `core/` or `mesh/`, tests (including the netstandard job's platform set), a guide section.
  No change to existing classes.
- Non-goals: no change to `MeshCanonicalOrder` (internal), no file format, no change to upstream classes.
- Interface: section 5 (`MeshContentHash`, `WorldHash`, `MeshHashStatus`).
- Acceptance: unchanged under vertex and triangle id permutations, compaction and removed-and-re-added triangles; changes
  when one coordinate changes by one ulp, when a triangle flips, and when a selected channel changes; coincident
  triangles with different attributes sort deterministically; -0 and +0 hash equal; NaN and `±Infinity` return
  `MeshHashStatus.NonFiniteCoordinate`; empty mesh returns `Ok` with the documented empty hash; `WorldHash` is
  independent of subsystem insertion order and accumulates repeated adds; bit-identical on net48 and net10.0 and on linux
  and windows; published hash test vectors pass; speed at most 30 ms for 10^5 triangles (median of 5, machine named).
- Sources: shared list above.
- Budget and stop rule: one session. Stop and report if the netstandard2.0 dependency choice (question 1) is unresolved.
- Report: one PR, independent review (non-exact classes and new public API).

**Step 2: bake container (tier M).**
- Goal: store baked meshes with a producer record and verified content hashes so stale or missing bakes fail loudly.
- Scope: reader and writer in `io/`, `ReaderFuzzTests` entry (CLAUDE.md: a new reader goes into the fuzz tests), tests
  and a guide section.
- Non-goals: no replacement of `.g3mesh`, no silent fallback rebuild inside the reader.
- Interface: section 4.3 (header magic, container version, informational library version, producer record, per-mesh
  content hash, canonical payload).
- Acceptance: round trip bit-identical (same bytes for the same mesh regardless of input id order); hash verification
  rejects truncated, altered or oversized-header inputs without allocating before checking size caps
  (`REVIEW_CHECKLIST.md` class 8); `ReaderFuzzTests` passes; invariance over `Similarity.All()` for stored coordinates
  (exact round-trip bits).
- Sources: shared list above.
- Budget and stop rule: one session after Step 1 merges. Stop if container scope grows beyond meshes and basic channels.
- Report: one PR, independent review (including `REVIEW_CHECKLIST.md` class 8).

**Step 3: output-change list (tier S, policy).**
- Goal: give downstream games a dated summary of output changes on ordinary inputs after submodule bumps.
- Scope: policy update in `UPSTREAM_CHANGES.md` (or a new file) and checklist note after owner approves section 4.4.
- Non-goals: no code changes; no retroactively auditing every historical commit beyond Step 0.
- Interface: none (docs policy).
- Acceptance: template approved by owner; `python3 tools/check_docs.py` passes.
- Sources: `docs/UPSTREAM_CHANGES.md`, `docs/internal/REVIEW_CHECKLIST.md`.
- Budget and stop rule: one small docs PR once owner decides question 2.
- Report: one docs PR.

## 8. Open questions for the owner

1. Hash function: xxHash64 implemented from its published spec (BSD-2), or a dependency such as `System.IO.Hashing`
   (MIT; adds a package to the netstandard2.0 build)?
2. Should the last-bits rule (or at least a dated notice) extend to fork classes that games bake with?
3. Is the bake container a library format, or should it live in the game with only `MeshContentHash` in the library?
