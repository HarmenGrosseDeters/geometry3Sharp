# End-to-End Showcases

These showcases combine multiple `geometry3Sharp` subsystems into complete procedural engineering workflows. Each showcase pairs a design note, a compiled example under [docs/examples/](../../examples/) verified by `DocExamplesTests`, deterministic renders under [assets/](assets/), and explicit invariant/determinism checks.

---

## Showcases

| Showcase | Focus | Pipeline Highlights | Compiled Example | Design Note |
|---|---|---|---|---|
| A: [Site Model](site-model.md) | Civil earthworks, massing & watertight plinth | `ConstrainedDelaunayMesh2`, `TerrainSlopeDesign` (`LocalFrame`), `TerrainVolumeDifference`, `ExactMeshBoolean`, `MeshMiteredOffset`, `TpmsLattice`, 3MF/GLB I/O, `MeshTetrahedralization` | [SiteModelShowcaseExample.cs](../../examples/SiteModelShowcaseExample.cs) | [SHOWCASE_SITE_MODEL.md](../../internal/design/SHOWCASE_SITE_MODEL.md) |
| B: [Lightweight Part](lightweight-part.md) | Mechanical bracket, cellular infill & certified LOD | `ExactMesh` CSG, `MeshMiteredOffset`, `TpmsLattice` (Gyroid), `MeshTetrahedralization` (`Msh41`), `QuadRemesher` + `PolyMeshIO`, `Reducer` + `MeshHausdorffDistance` + `MeshEnvelope` | [LightweightPartShowcaseExample.cs](../../examples/LightweightPartShowcaseExample.cs) | [SHOWCASE_LIGHTWEIGHT_PART.md](../../internal/design/SHOWCASE_LIGHTWEIGHT_PART.md) |

---

## Related Indexes

- [Operations Guide & Master Index](../../OPERATIONS.md) — full task-to-class table and compiled examples.
- ["Then and Now" Tutorials](../tutorials/README.md) — classic 1.0.324 call patterns vs. current fork routes.
