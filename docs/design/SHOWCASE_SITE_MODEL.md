# Showcase A: Civil Site Model Design Note

## Goal
Build an end-to-end procedural civil site pipeline exercising 2D constrained Delaunay terrain meshing, UTM slope grading (`TerrainSlopeDesign`), exact volumetric cut/fill cross-checking (`TerrainVolumeDifference` vs. `ExactMeshBoolean`), architectural massing (`MeshExtrudeMesh`), printable cellular plinth construction (`MeshMiteredOffset`, `TpmsLattice`), 3MF/GLB interchange (`StandardMeshWriter`/`Reader`), and subsurface tetrahedral meshing (`MeshTetrahedralization`, `TetMeshWriter`).

## Pipeline Architecture

```
UTM DEM Points + Breaklines ──► ConstrainedDelaunayMesh2 ──► 2.5D Terrain TIN
                                                                 │
Pad & Access Road Toe ──► TerrainSlopeDesign (LocalFrame) ◄──────┘
                                 │
          ┌──────────────────────┴──────────────────────┐
          ▼                                             ▼
  Certified SlopeSurface / Composite       Cut/Fill Tool Prisms (ExactMesh)
          │                                             │
          ▼                                             ▼
  TerrainVolumeDifference ◄═══ cross-check ═══► ExactMeshBoolean Cut & Fill Solids
                                                        │
                                                        ▼
             Extruded Buildings (MeshExtrudeMesh) + Plinth (MeshMiteredOffset + TpmsLattice)
                                 │                                  │
                                 ▼                                  ▼
                       3MF / GLB Round-Trip              MeshTetrahedralization + Msh41
```

## Coordinate Frames & Scale Regime
- **World terrain frame (UTM Zone 32N scale):** Site center `(632000, 5712000, 100)` m over an `80 x 60` m footprint (double ulp `~9.31e-10` m; `TerrainSlopeDesign` `CoordinateRatio ~ 3.84e10` at `1:1` scale, dropping to `~3.84e7 < 1e8` under `1e-3` mm scaling at UTM).
- **Local grading & solid frame:** `TerrainSlopeDesign` enables `LocalFrame = true`, translating vertices near `(0, 0)` with exact TwoSum checks (`LocalFrameFallback == false`, `UsedOrigin` recorded). Downstream exact booleans, building extrusions, volume cross-checks, and tetrahedralization operate in this exact shifted local frame so no ULP noise corrupts vertical seam planes.
- **Architectural print scale (`1:200`):** The graded solid and shell are scaled cleanly to tabletop units (`~0.40 x 0.30` m / `400 x 300` mm scale) before generating the hollow plinth (`MeshMiteredOffset`), cellular gyroid core (`TpmsLattice`), and writing binary 3MF / GLB files (`WriteOptions.Defaults`), avoiding decimetre-scale `float32` vertex quantization errors (`~0.13` m measured on a UTM sample box vs. `< 1e-6` m in the local frame).

## Acceptance Checks & Invariance
1. **Every stage produces a clean surface (`NotCleanReason`):**
   - Terrain TIN (`ConstrainedDelaunayMesh2`): valid orientation, positive footprint area, zero self-intersections beyond expected boundary openness.
   - `ExistingSolid`, `DesignSolid`, extruded building compound, TPMS core, and assembled printable model: closed, oriented 2-manifold (`IsClosed() == true`, `MeshRobustRepair.NotCleanReason(mesh) == ""`). Binary `.3mf` round-trip preserves full cleanliness (`NotCleanReason == ""`), while binary `.glb` stores `float32` vertices (`4.174E-006%` volume delta, `IsClosed() == true`, reporting `NotCleanReason == "self-intersections"` on dense lattice seams).
   - `MeshTetrahedralization`: `TetStatus.Success`, all tetrahedra positively oriented, non-empty `Msh41` output via `TetMeshWriter`.
2. **Volume Conservation & Cross-Verification:**
   - `TerrainVolumeDifference(LocalTerrain, GradedDesignComposite)` matches `TerrainSlopeDesign.CutVolume` / `FillVolume` with `BeforeOverlaps == 0` and `AfterOverlaps == 0` across all `Similarity.All2D()` frames, and summing `[BeforeTop, GradedDesignComposite]` plus `[BeforeTop, PadTin]` matches `ExactMeshBoolean(ExistingSolid, DesignSolid, Difference)` and `ExactMeshBoolean(DesignSolid, ExistingSolid, Difference)` volumes within `< 1e-4` relative (reflecting the certified millimeter snap offset within `Tolerance`).
3. **Invariance & Determinism:**
   - Terrain/grading/2.5D stages are invariant over `Similarity.All2D()` (preserving Z-up slope semantics across XY rotations, UTM translations, and `2^k` / decimal scales), with `Pow2` scaled precision.
   - Pure 3D extrusion (`MeshExtrudeMesh`), Boolean CSG (`ExactMeshBoolean` / `ExactMesh`), `MeshMiteredOffset`, `TpmsLattice` (`Origin` + `Rotation` lattice frame), and `MeshTetrahedralization` are verified across `Similarity.All()`, `Pow2Small` / `Pow2Large` bit/geometric identity, random permutation (`Invariance.Permuted`), and repeated-call determinism.
4. **External Validation & Dogfooding Policy:**
   - All data is generated procedurally; any library defect discovered during construction is documented as a minimal procedural GitHub issue before applying any showcase workaround.
