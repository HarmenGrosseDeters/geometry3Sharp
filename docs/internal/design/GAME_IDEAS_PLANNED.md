# Ideas from the siege game: planned, not started

Status (owner 2026-12-31): kept as plans. Nothing here is started, and nothing starts before its condition in the table is
met. This page is the shortened and checked form of eight design notes written for the siege mode of `lantern-lane`
(PRs #4765 to #4772). An idea is listed for its use outside that game; what only the siege needs stays in the game.

"In the library today" was checked on master `0f67354d`. The measured numbers come from a headless run of the siege core
(`lantern-lane` PR 180 at `065f3b4`, library `8e0535be`, 4-core cloud machine). They are single-machine numbers for a decision, not
speed claims.

## Order and conditions

| # | Idea | Use beyond the siege | In the library today | Small trial that decides | Starts when |
|---|---|---|---|---|---|
| 1 | [Mesh fingerprint](#1-mesh-fingerprint) | own tests and benchmarks (108 private copies), stored models, network play | no stable mesh hash (`HashBuilder` is 32-bit, built on `double.GetHashCode`) | done in part, see below; the rest is ten test files moved to it | a lane is free, after the two tasks now planned for the siege |
| 2 | [Standing check](#2-standing-check) | print orientation (`PrintSplit`), Cleavestone, siege | `MeshSlicer`, `MeshMeasurements.MassProperties`, `ConvexHull2` | the same rule on 10 `PrintSplit` parts, judged by pictures | the siege has its version of the rule and it holds |
| 3 | [Z-up option for Godot](#3-z-up-option-for-godot) | every Godot front end with Z-up data, terrain tiles | winding flip only | none needed | a lane is free, after the two tasks now planned for the siege |
| 4 | [Normals at sharp edges](#4-normals-at-sharp-edges) | CAD models in any viewer, glTF export | `MeshTangents.BuildRenderReadyLayout` splits at given corner normals; `MeshTopology` finds crease edges, but nothing builds normals from them | pictures of 5 CAD models with and without | the pictures show a gain a user would see |
| 5 | [Path costs and unit width](#5-path-costs-and-unit-width) | villa and village levels, lignite routes | `NavMeshPath2d` has neither | one villa level with doors of two widths; is growing the walls first enough? | growing the walls is not enough |
| 6 | [Contact point and direction](#6-contact-point-and-direction) | lignite excavator, any moving part | `MeshSweepCollision` gives time and feature pair | lignite excavator against terrain | the caller cannot get both in a few lines; else an example |
| 7 | [All neighbours within a radius](#7-all-neighbours-within-a-radius) | point clouds, crowds | `PointHashGrid2d` / `3d` return the nearest only | find two places in the library that get shorter | two places are found |
| 8 | [Edits in parallel with a conflict check](#8-edits-in-parallel-with-a-conflict-check) | lignite digging | own code in `ExactDigWorld` | write the lignite commit on top of the class on paper | the lignite code shrinks |
| 9 | [Both halves of a cut at once](#9-both-halves-of-a-cut-at-once) | any "keep and remove" cut | `ExactMeshPartition` does it, slower than two booleans here | profile the partition on real models | the profile shows a removable cost |
| 10 | [Pre-broken solids](#10-pre-broken-solids) | destruction in games | `SolidFracture` has pieces and contacts | none; a documented example | an example is wanted |
| 11 | Wall kit | example only | `RailSweepGenerator` and exact cuts | none; the game's battlements are the source | the game has built its battlements |

The terrain ideas (spoil heaps, visibility, water flow) are in the terrain plan:
[roadmap/terrain.md](../roadmap/terrain.md#open-for-the-future-2026-11-15), item 7.

Every idea keeps the usual rules: additive, no change to results of existing classes, few options, and a second user before
public API.

## 1. Mesh fingerprint

A public function that gives a mesh a short, documented hash that is the same on every platform.

- **One definition, in stored order.** The hash covers vertices in `VertexIndices()` order (position bits), then triangles in
  `TriangleIndices()` order with vertex ids renumbered to 0..n-1. Free slots do not count.
- **Correction to the note (#4767).** It proposed a hash that ignores the numbering. Two checks speak against starting with it:
  - The tests hold 85 private mesh hashes and the benchmarks 23 (without wrappers). All 108 hash in id order and none sorts: they guard that a
    run repeats exactly, numbering included. A hash that ignores the numbering would weaken them.
  - The one known case of stored models that changed with a library update (four game figures, 61 parts): 24 parts changed, and
    in all 24 the geometry changed. In none was it only the numbering, so ignoring the numbering would have hidden no false alarm.
- **Hash function.** Built-in SHA-256, with its first 8 bytes as the short form. No package, no own hash code.
- **Not part of it.** A container format for stored models and a hash of a whole game world stay in the game. No dated list of
  output changes: `docs/UPSTREAM_CHANGES.md` is the record.
- **Rest of the trial.** Move ten test files to it. Of the 85, 37 also mix in the raw vertex id; a file whose
  test needs the gaps in the numbering keeps its helper.
- **Later, only with a case.** A form that ignores the numbering, once a stored model changes in numbering alone. It must sort
  triangles by coordinates, not by vertices as the internal `MeshCanonicalOrder` does, which falls back to ids when two vertices
  share a position.

## 2. Standing check

Does a solid stand on its base, and if not, which way does it fall?

- **Rule.** Cut the solid with level planes. At each plane, the part above must have its centre of mass over the convex hull of
  the cross-section, and the cross-section must keep a set share of its original area.
- **Why every plane.** The siege checks only the lowest 0.7 m, which is buried. In the trial, 1 of 14 towers fell within 5 aimed
  shots with that check. With a check every 0.75 m and a limit of 35 % of the area, 14 of 14 fell after 2 hits, at 1 to 2 ms
  per check.
- **Weak point of the rule.** Two of those 14 fell sideways, not toward the notch. The share of 35 % is a game value, so a
  library form returns the areas and the margin and lets the caller judge.
- **Correction to the note (#4766).** It proposed a graph of which piece rests on which. That does not help here: a notched tower is
  one piece, so the graph has nothing to remove. The graph is worth another look for stacks of separate blocks. For those, one
  search from the ground over the contacts replaces testing all pairs.
- **Scope.** Statics of one body on a flat cut. No friction, no forces: an arch that stands by friction is reported as falling.

## 3. Z-up option for Godot

The library's terrain and the siege use z as up, Godot uses y. The map (x, y, z) to (x, z, -y) is a rotation, so the winding rule
stays as it is.

- **Scope.** One switch in the Godot export and import options and in the collider helpers, plus a point conversion with the same
  map. Off by default, so existing callers and the terrain tiles keep their output.
- **Why in the library.** The map stands by hand in two places of the game, and colliders, meshes and single points must agree.
- **Cheaper way that exists.** A parent node turned by -90° about x does the same for a whole scene, as the terrain viewer of #4753
  does. The option is for callers whose shaders, colliders or positions need world axes.
- **Trap.** `GodotMeshData.FromDPolyMesh` builds a second options object and passes named fields on. A new field must be added there, or
  polygon meshes ignore it.
- **Relation to #4753.** No conflict: that PR adds a new file, sets its options by name and leaves `GodotMeshData.cs` alone. Its tile export
  gets the option in a second step, after it is merged. Its viewer already turns the parent node, so the tile default must stay.

## 4. Normals at sharp edges

A cube drawn with one normal per vertex looks round. The fix is one normal per triangle corner, averaged only over neighbours that
meet at less than a given angle.

- **Rule.** Split the ring of triangles around a vertex at edges sharper than the limit, at open edges and, if asked, at group
  borders. Average the face normals inside each part, weighted by corner angle.
- **Output** goes straight into `MeshTangents.BuildRenderReadyLayout`, which already splits vertices on corner normals.
- **Known answers for tests.** A cube at 30° gives 24 corner normals along the axes; a cylinder is smooth on its side and sharp at its
  caps; a finely divided sphere has no split.
- **Dropped from the note (#4770).** Tangents, partial updates and levels of detail are separate topics. The addon already separates
  building the arrays (any thread) from filling the Godot object (main thread).

## 5. Path costs and unit width

- **Costs.** A search from the goal over the triangles of the 2D mesh, with a cost per triangle, gives every unit its direction from
  one run. Ties are broken by triangle id, so the result repeats.
- **Width.** Growing the walls by the unit's radius before meshing gives one mesh per width. The game's level check does this
  today, and a few classes are enough for a game.
- **Correction to the note (#4768).** It wanted to speed up a grid of 128 by 128 cells. Building that grid's mask takes under 1 ms and
  the search 12 to 15 ms, so speed is no reason for this. The reasons are paths that follow real walls and widths that count.
- **If the world changes often.** Cut it into fixed tiles and rebuild the touched ones. Changing one mesh in place is not planned.
- 2D meshing stays under the clean-room rule of [MESHING2D_SPEC.md](MESHING2D_SPEC.md).

## 6. Contact point and direction

`MeshSweepCollision` reports when two moving meshes touch and with which features. The place and the direction of the contact follow from
the closest points of that feature pair at that time. An added helper would return both in floating point and leave the exact time
alone. If a caller needs only a few lines for it, those lines become a guide example.

## 7. All neighbours within a radius

A query that returns every point within a radius, sorted by id, so that results repeat. For moving points the grid is rebuilt
each step, which is linear. The note's reason (#4769), slow loops over about 100 units, was not measured and is not claimed here.

## 8. Edits in parallel with a conflict check

Each solid carries a version. An edit reads some solids, computes elsewhere and is accepted only if none of them changed meanwhile.
Edits are accepted in a fixed order, so a parallel run equals a serial one.

- **Why it waits.** In the siege, cuts run one at a time, so a cut only goes stale when a block is placed. Lignite has the same idea
  in its own `PrepareCut` / `CommitPreparedCut`; it is the user that decides.
- **Correction to the note (#4765).** Its "911 ms per hit" is only the first hit after start (0.5 to 1.2 s in the check). Later hits
  took 78 ms and 115 ms (median, two levels), at most 242 ms. A warm-up call at load time should cure most of the first one (not measured).

## 9. Both halves of a cut at once

`ExactMeshPartition` returns "what stays" and "what is removed" from one computation, with equal volumes to about 1e-7. The note (#4765)
expected half the time. Measured, it was slower than two booleans: 36 against 23 ms and 170 against 20 ms (medians, two
levels). So this is a speed question about the partition, not a new function.

## 10. Pre-broken solids

Break a solid once, then remove pieces on a hit without a new cut. `SolidFracture` already returns the pieces and which ones share a
face. The example has to hide inner faces until a neighbour is gone.

**Correction to the note (#4769).** It wanted to test each piece with `ConvexHull3.IsClosedMeshConvex` before using it as a convex
collider. With a convex input, `Roughness = 0` and `MinPieceFraction = 0`, the pieces are convex up to rounding (hull volume at
most 1e-14 larger), but that test is strict and returns false for practically all of them. Compare the hull volume instead.

## Left out

- **Curved shot paths:** short straight steps with the existing ray search are enough.
- **Noise, rock generator, cloth cutting:** no second user, and noise is not geometry.
- **Walkable polygons per slope class (#4772), region queries and off-mesh links (#4768), group ids in a Godot custom channel
  (#4770):** no user named beyond one game. A game can drop steep triangles before meshing, search over `ConstrainedMesh2.Neighbours`,
  and export one surface per face group (`SplitByFaceGroups`).

## Reading list

Named by the notes and not yet read for this page. Read them before a start, and list what is used in
[docs/sources](../../sources/README.md): Thürmer and Wüthrich 1998 (corner normals), Demyen and Buro 2006 (paths on triangles), Kallmann 2014
(path width), Whiting, Ochsendorf and Durand 2009 (standing masonry), Kung and Robinson 1981 (edits with a conflict check).
