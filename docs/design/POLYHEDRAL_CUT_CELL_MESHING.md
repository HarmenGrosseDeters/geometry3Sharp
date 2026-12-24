# Exact Symbolic Polyhedral & Cut-Cell Volumetric Meshing from `ExactMeshPartition`

**Status:** Research Pilot 5 (`PolyhedralMesh3`, `PolyhedralCutCellMesher`, standalone consumer of `ExactMeshPartition` — zero edits to `ExactMeshPartition.cs`).  
**Date:** 2026-12-01 (Berlin) · **Files:** [`mesh_ops/PolyhedralMesh3.cs`](../../mesh_ops/PolyhedralMesh3.cs), [`mesh_ops/PolyhedralCutCellMesher.cs`](../../mesh_ops/PolyhedralCutCellMesher.cs), [`tests/geometry3Sharp.Tests/PolyhedralCutCellMesherTests.cs`](../../tests/geometry3Sharp.Tests/PolyhedralCutCellMesherTests.cs).

---

## 1. Purpose & Architectural Position

`ExactMeshPartition` produces a conformal multi-material 2D surface complex (`NTMesh3`) with certified unrounded per-material volume enclosures (`ExactMaterialVolumes`), but does not itself emit volumetric cells. Downstream FVM (OpenFOAM), Virtual Element Method (VEM), PolyFEM, and VTK `VTK_POLYHEDRON` solvers require closed 3D volumetric cells with:

1. **100% shared-face interface conformity:** every internal face has an exact owner cell (`OwnerCell >= 0`) and neighbor cell (`NeighborCell > OwnerCell`) sharing the exact same canonical vertex IDs and reversed polygonal face loop (zero cap-triangulation mismatch, zero topological T-junctions).
2. **Exact cavity preservation:** enclosed voids (such as `NestedHollowShell`) are never filled; hollow cells preserve multi-shell boundaries and exact volume.
3. **Exact per-material volume conservation:** summed cell volumes per material match `ExactMeshPartition.ExactMaterialVolumes` to machine precision.
4. **Honest solver-readiness reporting:** small cut-cell volume ratios (`MinCutCellVolumeRatio`, `MinGridCellVolumeRatio`), face planarity (`MaxFacePlanarityError`, `ExactNonPlanarFaceCount`), convexity and star-shapedness counts (`ConvexCellCount`, `StarShapedCellCount`), and hanging-node / collinear-transition counts are reported explicitly rather than hidden behind topology-only checks.

`PolyhedralCutCellMesher` is a **pure standalone consumer** of `ExactMeshPartition`'s public API (`Complex`, `InterfaceMaterials`, `ExactMaterialVolumes`). It requires zero changes to `ExactMeshPartition.cs` and supports four modes:

- `PolyhedralCutMode.DirectBRep`: one closed polyhedral cell per bounded connected region of `ExactMeshPartition`, merging coplanar triangles per `(OwnerCell, NeighborCell, ExactPlane)` into general planar polygons while attaching nested cavity shells to their enclosing outer shells.
- `PolyhedralCutMode.UniformGrid`: exact symbolic axis-aligned rational grid cut-cell subdivision (`Nx × Ny × Nz`, supporting both dyadic and non-dyadic divisions such as `3×3×3` and `6×6×6`).
- `PolyhedralCutMode.AdaptiveOctree`: exact dyadic octree refinement restricted to cells incident to exterior boundaries or material interfaces, with immediate conformal vertex insertion on untouched neighbor faces (zero T-junctions).
- `PolyhedralCutMode.CustomPlanes`: arbitrary caller-specified exact rational planes `RationalPlane(axis, num, den)` (or `RationalPlane.FromDouble`).

---

## 2. Exact Symbolic Algorithm & Fix for Non-Dyadic Float Cut Failures

In an earlier floating-point prototype (Round 1), slicing `ExactMeshPartition.Complex` along non-dyadic planes (`6×6×6`, cuts at `1/3` and `2/3`) failed conformity on `AcuteWedge1Deg` (`8 / 15,229` unmatched cap triangles) for two compounding reasons: (a) edge-plane intersections were interpolated in `double`, causing 1-ULP drift across non-dyadic cuts, and (b) 2D caps were triangulated between X, Y, and Z passes, introducing interior diagonals whose subsequent intersections drifted and proliferated faces.

`PolyhedralCutCellMesher` eliminates both failure modes by construction:

1. **Common Power-of-Two Exact Integer Grid:** Every finite IEEE-754 vertex of `ExactMeshPartition.Complex` is decomposed exactly into `m * 2^e` (`ExactPoint3.Decompose`). Taking `ScaleExponent = min(e)` turns every input vertex into an exact integer `ExactPoint3(X, Y, Z, W = 1)`. Under any `2^k` uniform scaling (`Similarity.Pow2Small`, `Similarity.Pow2Large`), `ScaleExponent` shifts by `+k` while all integer coordinates, cutting planes, predicates, and topology remain **bit-for-bit identical**.
2. **Exact Rational Edge-Plane Intersection:** For any axis-aligned rational plane `coord[a] = P / Q` (`Q > 0`) and straddling edge `(u, v)` canonicalized so `u_a / u_W < P / Q < v_a / v_W`:
   $$d_u = P W_u - Q u_a > 0, \qquad d_v = Q v_a - P W_v > 0,$$
   $$p_k = \frac{d_v u_k + d_u v_k}{d_u W_v + d_v W_u} \quad (k \in \{0, 1, 2\}),$$
   reduced via `ExactPoint3.Create` (GCD reduction, `W > 0`). Two adjacent cells or faces cutting the same geometric point always resolve to the exact same canonical `ExactPoint3` and vertex ID — even on non-dyadic `3×3×3`, `6×6×6`, or `1/3, 5/7` custom rational cuts on a `1°` acute wedge.
3. **Direct Planar Polygon-with-Holes Slicing (Zero Intermediate Cap Triangulation):** Every face stores its exact supporting plane `ExactPlaneKey(NX, NY, NZ, D)`, an `OuterLoop`, and zero or more `HoleLoops` (supporting annular cross-sections such as `NestedHollowShell`). Straddling faces are split along the exact cut line tangent `d = N × e_a` by sorting all on-plane vertices in exact `BigInteger` order and emitting exact opposite cut segments `(w_i -> w_{i+1})` and `(w_{i+1} -> w_i)` whenever the Neg-side edge balance is positive. Pinch vertices (degree `>= 2`) are resolved by an exact `BigInteger` smallest-clockwise-turn rule (zero `Atan2`, zero floating point).
4. **Exact Algebraic Cap Identity:** For every cell `C` strictly straddling `coord[a] = P / Q`, the directed boundary of the new interior cap `S_C = int(C) ∩ {x_a = P/Q}` oriented outward from the Neg half-cell satisfies:
   $$\partial S_C = E_{C,\text{Pos}} + \partial\big(\text{coplanar}_{C,\, N_a < 0}\big) \pmod{\text{cancel opposite edges}}.$$
   Each connected component of `S_C` (outer CCW loop plus enclosed CW hole loops, assigned via exact 2D half-open ray casting) is emitted once as a single shared polygonal face between `NegCell` and `PosCell`.
5. **Exact Shell Splitting, Radial Non-Manifold Edge Separation & Cavity Attachment (`FinalizeMesh`):** Connected boundary shells of each cell are separated by Union-Find. Manifold edges (cell-local degree 2) union their two incident faces directly; non-manifold cell edges (degree `> 2`, such as two edge-touching same-material boxes) are paired radially using exact `BigInteger` angular ordering around `+E` (`PairNonManifoldCellEdgeExact`) so every emitted cell is edge-manifold (`NonManifoldCellEdgeCount == 0`). Each shell is signed by exact rational volume (`ExactRational` via the planar polygon divergence theorem — no triangulation required), and negative-volume inner cavity shells are attached to their smallest-volume enclosing positive outer shell using an exact infinitesimally shifted `+X` ray-parity test (`IsShellInsideShellExact`, resolving on-plane ray hits from exact `(-NY, -NZ) / NX` signs).
6. **Incremental Face Indexing, Work Budget, Pairwise Rational Reduction, $O(E)$ Convexity & Verification Gate:** `SliceState` maintains incremental `CellToFaces` and multiplicative-hashed `EdgeKey` `EdgeToFaces` tables so local cuts touch only incident faces (`O(F_local)` instead of `O(F_total)`), and `MergeCoplanarWorkFaces` preserves non-manifold seam edges (`EdgeToFaces[ek].Count > 2`) so coplanar merging never introduces hanging nodes. `UniformGrid` uses level-order binary interval splitting, and `AdaptiveOctree` groups cells by 1D axis midpoint planes (at most `2^d` planes per axis). `MaxCells` (default `50,000`, `>= 1`) and `MaxFaces` (default `120,000`, `>= 1`) abort cleanly and incrementally with `PolyhedralMesherStatus.BudgetExceeded` naming the specific limit hit. Exact `6*V` sums across curved cut cells use balanced binary-tree `ExactRational.Sum` and single-pass shared-face `faceVol6` precomputation in `FinalizeMesh` to avoid $O(N^2)$ `BigInteger` denominator growth. Cell convexity (`CheckCellConvexExact`) is certified in exact $O(E)$ time via local-to-global dihedral convexity (van Heijenoort 1952; Mehlhorn et al. 1999): edge-manifoldness with opposite outward half-edge orientations, exact `BigInteger` triple product $n_A \cdot (d_A \times n_B) < 0$ across non-coplanar shared edges (and matching outward plane on coplanar subdivided edges), connected face-edge dual graph, and Euler characteristic $\chi = V - E + F = 2$. Before returning `Success`, `Compute()` verifies all rounded vertices are finite, `Metrics.IsFullyConformal` holds (rejecting non-simple proper 2D edge crossings, 0° U-turns, overlapping solid sectors at repeated vertices, wrong orientation, uncontained holes, hanging nodes, and non-manifold cell edges while accepting weakly-simple pinched loops with disjoint clockwise solid sectors), and per-material exact `6*V` sums on the common `2^e` grid equal the initial partition complex's exact per-material `6*V`; any violation returns `PolyhedralMesherStatus.TopologyError` with a specific diagnostic.

---

## 3. Verified Literature & Competitor Matrix

All external algorithms were studied from published papers only (canonical citations in [`docs/sources/meshing-and-repair.md`](../sources/meshing-and-repair.md)); **no GPL, LGPL, AGPL, or MPL code was read or ported**. Independent per-material `MeshTetrahedralization` is not used as a comparison baseline because its outward `diag/600` alpha wrap guarantees 0% interface conformity by construction and is not a conformal multi-material mesher (cavity refusal is tracked separately as `#2081`).

| System / Paper | Method | Multi-Material Conformal? | License | Notes for `geometry3Sharp` |
|---|---|---|---|---|
| **Mandoline** (Tao et al., ACM TOG 38(6), 2019) | Exact grid / adaptive-grid cut-cell polyhedral mesh from arbitrary triangle meshes | Single/multi-region cut cells | **MIT** | Closest direct cut-cell peer; C++ / libigl stack. |
| **TopoCut** (Fang et al., ACM TOG 41(4), 2022) | Topological inference with exact fallback for fast planar cutting of 3D domains into polyhedral cut-cells | Arbitrary planar cuts & domains | **BSD-3-Clause** | Relevant reference for speeding up planar cuts with topological filters when exact fallback is rare. |
| **VolumeMesher** (Diazzi & Attene, ACM TOG 40(6), 2021) | Splits 3D Delaunay tetrahedra by input constraint planes using indirect predicates to produce an exact **convex** polyhedral partition | Yes (exact input facets, multi-region) | Research C++ (**paper only**, code not read) | Guarantees 100% convex cells (at higher cell count than axis-aligned cut cells). |
| **3D CDT** (Diazzi et al., ACM TOG 42(6), 2023; Si, ACM TOMS 41(2), 2015) | Exact 3D Constrained Delaunay Tetrahedralization with Steiner facet recovery | Yes (exact PLC multi-region) | GPL/LGPL / AGPL-3.0 (**papers only**) | Zero-offset simplicial output, but faces Schönhardt polyhedra and acute-dihedral Steiner cascades. |
| **fTetWild** (Hu et al., ACM TOG 39(4), 2020) | Envelope-bounded incremental insertion + AMIPS tet quality optimization | Yes (multi-material CSG within $\epsilon$-envelope) | **MPL-2.0** (**paper only**) | Robust tet quality on dirty inputs; trades exact zero-offset surface conformity for an $\epsilon$-envelope. |
| **Lattice Cleaving** (Bronson et al., IEEE TVCG 20(2), 2014) | Combinatorial BCC-lattice stencil cleaving with octree grading | Yes (triple & quadruple junctions, approximate surface) | **BSD-3-Clause** (**paper only**) | Provable tet dihedral quality on smooth multi-material interfaces; approximates sharp geometry. |
| **Gmsh (`BooleanFragments`)** (Geuzaine & Remacle, IJNME 79(11), 2009) | B-rep CAD imprinting + conformal multi-material tet/hex/prism meshing | Yes | **GPL-2.0** (**paper only**) | Industrial open-source baseline for multi-material CAD meshing. |
| **PDE / Solver Context** (Schneider et al., PolyFEM, ACM TOG 38(4), 2019; Beirão da Veiga et al., M3AS 23(1), 2013) | Finite-element & virtual-element accuracy on polyhedral / hex / tet meshes | — | — | Motivates measuring convexity, star-shapedness, face planarity, and small cut-cell volume ratios directly. |

---

## 4. Objective Comparison Against Parked Tet P4(c) ([`docs/plans/tet-p4c-input-conforming-cdt.md`](https://github.com/HarmenGrosseDeters/geometry3Sharp/blob/f30fc4b172493fbbe0a9ee4e6cbbd556a96aa0eb/docs/plans/tet-p4c-input-conforming-cdt.md))

In [`[docs/plans/tet-p4c-input-conforming-cdt.md](https://github.com/HarmenGrosseDeters/geometry3Sharp/blob/f30fc4b172493fbbe0a9ee4e6cbbd556a96aa0eb/docs/plans/tet-p4c-input-conforming-cdt.md)`](https://github.com/HarmenGrosseDeters/geometry3Sharp/blob/f30fc4b172493fbbe0a9ee4e6cbbd556a96aa0eb/docs/plans/tet-p4c-input-conforming-cdt.md), exact input-conforming 3D CDT (P4(c)) was parked on 2026-11-22 with an estimated **3–4 months, Tier-L high risk** budget, to be revisited when multi-material assemblies require zero-offset conformal shared interfaces. `ExactMeshPartition` now supplies that multi-material trigger, making direct polyhedral cut-cell meshing an objective, lower-risk alternative worth co-evaluating alongside P4(c):

| Dimension | Parked Tet P4(c) (Exact 3D CDT) | `PolyhedralCutCellMesher` |
|---|---|---|
| **Engineering cost & risk** | **3–4 months, high risk** (exact 3D segment/facet recovery, Schönhardt polyhedron Steiner insertion, cavity retetrahedralization, acute-angle termination, multiple new exact predicate & Stryker shards). | **Standalone (~4,400 LOC across two files)** pure consumer of `ExactMeshPartition` + `ExactPoint3`; **zero** Schönhardt recovery, **zero** Steiner cascades, **zero** edits to `ExactMeshPartition.cs`. |
| **Zero-offset multi-material conformity** | Exact on clean PLC inputs (after Steiner face splitting). | **100.0% exact** shared polygonal faces across all multi-material sheets, triple curves, quadruple junctions, and `1°` acute wedges. |
| **Element type & solver compatibility** | Pure tetrahedra (universal across all legacy FEM solvers). | **General polyhedra + pure interior Hex8** (directly suited to OpenFOAM FVM, VEM, PolyFEM, SBFEM, VTK `VTK_POLYHEDRON`; not directly consumable by tet-only P1 FEM without post-tetrahedralization). |
| **Acute dihedrals (`1°` wedge)** | Every conforming tet incident to a `1°` ridge is forced to have dihedral `<= 1°`, and acute angles risk Steiner cascades. | No Steiner explosion; `AcuteWedge1Deg` `6×6×6` produces 306 closed cells (`241` convex, `306/306` star-shaped) in `256.0 ms`. |
| **Small cut-cell conditioning hazard (CRITICAL TRADEOFF)** | Tet quality is governed by dihedral angles / radius-edge ratio; no tiny clipped corner slivers unless input features force them. | **Axis-aligned cuts can produce arbitrarily small cut cells** when a grid plane grazes a boundary or sharp wedge (`MinVol/Grid = 6.98e-4` on `AcuteWedge1Deg 6×6×6`, `1.07e-2` on `NestedHollowShell 4×4×4`), and distinct exact rational vertices closer than 0.5 ULP can collide after double rounding (surfaced via `Metrics.CollidingDoubleVertexCount`). Explicit CFD (CFL step limit) and unstabilized FEM suffer conditioning degradation without small-cell merging, cell agglomeration, or VEM/FVM stabilization. |
| **Convexity guarantee** | Every tet is trivially convex. | `DirectBRep` cells on non-convex or hollow solids are non-convex; `UniformGrid` raises convexity strongly (`177/177` on `ThreeMatJunction 6×6×6`, `241/306` on `AcuteWedge1Deg 6×6×6`), while curved/non-convex interfaces still yield some non-convex (mostly star-shaped) cut cells. If 100% convexity is required, a Diazzi–Attene (2021) Delaunay-clipping stage or convex decomposition pass is needed. |

**Recommendation for owner decision:** `PolyhedralCutCellMesher` does **not** obsolete P4(c) for callers that strictly require pure tetrahedra, nor does it solve the small cut-cell agglomeration problem yet. However, for OpenFOAM / VEM / PolyFEM / volumetric integration workflows on `ExactMeshPartition` outputs, it delivers **100% conformal, cavity-preserving, machine-epsilon volume-conserving** volumetric complexes at a tiny fraction of P4(c)'s complexity and risk.

---

## 5. Measured Benchmark & Solver-Readiness Results

Standalone benchmark project: [`benchmarks/PolyhedralCutCellMesherBenchmark`](../../benchmarks/PolyhedralCutCellMesherBenchmark/README.md).

### Exact Reproducing Command

```bash
dotnet run --project benchmarks/PolyhedralCutCellMesherBenchmark -c Release -m:1 -p:BuildInParallel=false --disable-build-servers
```

*(`WallMs` below was recorded on the 2-vCPU Linux VM, `net10.0` Release, measuring end-to-end `PolyhedralCutCellMesher.Compute()` including independent exact audit on a precomputed `ExactMeshPartition`.)*

### Before / After Scaling (`d30cc003` -> `9c21a912` -> `0b5a5b31` -> current head)

| Case | Before | After | Speedup |
|---|---:|---:|---:|
| `UnitBox` `Octree5..5` (32,768 cells) | 78,000 ms (`d30cc003`) | 3,600.6 ms | 21.7× |
| `UnitBox` `32x32x32` (32,768 cells) | 7,900 ms (`d30cc003`) | 4,572.2 ms | 1.7× |
| `Icosphere1` `Octree0..4` (1,408 cells) | 1,800 ms (`d30cc003`) | 493.3 ms | 3.6× |
| `Icosphere1` `Octree0..5` (6,952 cells) | 13,500 ms (`d30cc003`) | 2,122.9 ms | 6.4× |
| `Icosphere3` `24x24x24` (8,504 cells, 32,828 faces) | 39,000 ms (`9c21a912`) | 3,432.5 ms | 11.4× |
| `Icosphere5` `DirectBRep` (1 cell, 20,480 faces) | 53,200 ms (`0b5a5b31`, 4 vCPU) | 1,069.0 ms (2 vCPU) | ~50× |
| `UnitBox` `1024x976x1` (default `MaxCells=50000`) | > 300,000 ms (`d30cc003`) | 1,632.0 ms (`BudgetExceeded`) | > 183× |

### Exact Measured Metrics Table

| Fixture | Mode | Cells (Hex/Cut) | Faces | Conf | TotalVolErr | MaxRelVolErr | MinVol/Med | MinVol/Grid | MaxPlanarErr | Convex/Star | Hang/Collin | DoubleCol | WallMs |
|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| `SingleBox` | `DirectBRep` | 1 (1/0) | 6 | 1.0000 | 7.11E-015 | 8.88E-016 | 1.00E+000 | 1.00E+000 | 0.00E+000 | 1/1 | 0/0 | 0 | 0.8 |
| `SingleBox` | `4x4x4` | 64 (64/0) | 240 | 1.0000 | 7.11E-015 | 8.88E-016 | 1.00E+000 | 1.00E+000 | 0.00E+000 | 64/64 | 0/0 | 0 | 18.7 |
| `MultiMatSandwich` | `DirectBRep` | 3 (3/0) | 16 | 1.0000 | 8.88E-015 | 8.88E-016 | 1.00E+000 | 1.00E+000 | 0.00E+000 | 3/3 | 0/0 | 0 | 2.8 |
| `MultiMatSandwich` | `4x4x4` | 96 (96/0) | 352 | 1.0000 | 8.88E-015 | 8.88E-016 | 5.00E-001 | 3.33E-001 | 0.00E+000 | 96/96 | 0/0 | 0 | 21.3 |
| `TwoBoxOverlap` | `DirectBRep` | 2 (0/2) | 15 | 1.0000 | 7.11E-015 | 8.88E-016 | 9.33E-001 | 9.33E-001 | 0.00E+000 | 1/1 | 0/0 | 0 | 3.2 |
| `TwoBoxOverlap` | `4x4x4` | 53 (43/10) | 219 | 1.0000 | 7.11E-015 | 8.88E-016 | 2.22E-001 | 1.48E-001 | 0.00E+000 | 49/49 | 0/6 | 0 | 24.4 |
| `AcuteWedge1Deg` | `DirectBRep` | 3 (0/3) | 30 | 1.0000 | 2.56E-015 | 2.09E-015 | 3.18E-002 | 3.18E-002 | 1.73E-018 | 0/2 | 0/23 | 0 | 4.0 |
| `AcuteWedge1Deg` | `3x3x3` | 48 (19/29) | 223 | 1.0000 | 2.56E-015 | 2.09E-015 | 8.81E-003 | 4.28E-003 | 2.06E-018 | 24/45 | 0/23 | 0 | 52.0 |
| `AcuteWedge1Deg` | `4x4x4` | 104 (38/66) | 425 | 1.0000 | 2.56E-015 | 2.09E-015 | 1.61E-003 | 1.57E-003 | 1.95E-018 | 64/104 | 0/19 | 2 | 152.0 |
| `AcuteWedge1Deg` | `6x6x6` | 306 (187/119) | 1123 | 1.0000 | 2.56E-015 | 2.09E-015 | 7.04E-004 | 6.98E-004 | 2.45E-018 | 241/306 | 0/19 | 2 | 256.0 |
| `AcuteWedge1Deg` | `Octree1..2` | 104 (38/66) | 425 | 1.0000 | 2.56E-015 | 2.09E-015 | 1.61E-003 | 1.57E-003 | 1.95E-018 | 64/104 | 0/19 | 2 | 84.0 |
| `NestedHollowShell` | `DirectBRep` | 2 (0/2) | 960 | 1.0000 | 1.07E-014 | 3.93E-016 | 5.96E-001 | 5.96E-001 | 8.33E-017 | 0/0 | 0/0 | 0 | 64.0 |
| `NestedHollowShell` | `4x4x4` | 96 (0/96) | 1740 | 1.0000 | 1.07E-014 | 3.93E-016 | 4.97E-002 | 1.07E-002 | 1.11E-016 | 56/56 | 0/0 | 0 | 404.0 |
| `ThreeMatJunction` | `DirectBRep` | 3 (0/3) | 25 | 1.0000 | 7.55E-015 | 8.88E-016 | 7.75E-001 | 7.75E-001 | 0.00E+000 | 1/1 | 0/46 | 0 | 4.0 |
| `ThreeMatJunction` | `4x4x4` | 106 (56/50) | 422 | 1.0000 | 7.55E-015 | 8.88E-016 | 6.67E-002 | 2.22E-002 | 0.00E+000 | 94/96 | 0/58 | 0 | 204.0 |
| `ThreeMatJunction` | `6x6x6` | 177 (147/30) | 641 | 1.0000 | 7.55E-015 | 8.88E-016 | 2.00E-001 | 2.00E-001 | 0.00E+000 | 177/177 | 0/38 | 0 | 32.0 |
| `ThreeMatJunction` | `Octree1..2` | 106 (56/50) | 422 | 1.0000 | 7.55E-015 | 8.88E-016 | 6.67E-002 | 2.22E-002 | 0.00E+000 | 94/96 | 0/58 | 0 | 20.0 |
| `UnitBox` | `32x32x32` | 32768 (32768/0) | 101376 | 1.0000 | 8.88E-016 | 8.88E-016 | 1.00E+000 | 1.00E+000 | 0.00E+000 | 32768/32768 | 0/0 | 0 | 4572.2 |
| `UnitBox` | `Octree5..5` | 32768 (32768/0) | 101376 | 1.0000 | 8.88E-016 | 8.88E-016 | 1.00E+000 | 1.00E+000 | 0.00E+000 | 32768/32768 | 0/0 | 0 | 3600.6 |
| `Icosphere1` | `Octree0..4` | 1408 (288/1120) | 5672 | 1.0000 | 4.44E-016 | 1.21E-016 | 2.60E-005 | 1.97E-005 | 9.71E-017 | 1408/1408 | 0/288 | 0 | 493.3 |
| `Icosphere1` | `Octree0..5` | 6952 (2712/4240) | 25940 | 1.0000 | 4.44E-016 | 1.21E-016 | 4.76E-006 | 4.26E-006 | 9.37E-017 | 6952/6952 | 0/1416 | 0 | 2122.9 |
| `Icosphere3` | `24x24x24` | 8504 (5880/2624) | 32828 | 1.0000 | 0.00E+000 | 0.00E+000 | 8.34E-005 | 8.34E-005 | 1.22E-016 | 8504/8504 | 0/0 | 0 | 3432.5 |
| `Icosphere4` | `24x24x24` | 8504 (5880/2624) | 41588 | 1.0000 | 1.15E-014 | 2.76E-015 | 3.79E-004 | 3.79E-004 | 1.17E-016 | 8504/8504 | 0/0 | 0 | 5157.4 |

`BudgetExceeded` guard: `UnitBox` `1024x976x1` (default `MaxCells=50000`) -> `BudgetExceeded` in `1632.0 ms`.

### Key Takeaways & Honest Limitations

1. **100% Conformity Fixed on Non-Dyadic Cuts:** `AcuteWedge1Deg` at `6×6×6` and `3×3×3` (plus custom `1/3, 2/3, 5/7, 1/300` rational planes) achieves `Conf = 1.0000`, `0` unmatched internal faces, `0` dangling edges, `0` non-manifold cell edges, `0` invalid face loops, `0` hanging nodes, and `0` exact non-planar faces — completely eliminating Round 1's float-drift bug.
2. **Enclosed Cavity Preserved:** `NestedHollowShell` preserves the inner `R = 0.8` void cavity in both `DirectBRep` (`2` cells, each with `ShellCount = 2`) and `4×4×4` (`96` cut cells), conserving both spherical shells' volumes to `3.93e-16` relative error.
3. **Small Cut-Cell Conditioning & Double-Rounding Sliver Collisions Quantified:** On `AcuteWedge1Deg 6×6×6`, the smallest cut cell has `MinVol/Grid = 6.98e-4` (`0.07%` of a background grid cell) and `CollidingDoubleVertexCount = 2` (two distinct exact rational vertices closer than 0.5 ULP that round to the same IEEE-754 double coordinate in `PolyhedralMesh3.Vertices`). While exact topology and exact volumes in `ExactVertices` remain strictly positive and conformal, downstream floating-point solvers that require non-degenerate double-precision edge lengths should check `Metrics.CollidingDoubleVertexCount == 0` and `Metrics.MinGridCellVolumeRatio`. Future production work targeting explicit FVM/FEM solvers should add an opt-in **same-material small-cell agglomeration** pass.
4. **Collinear Seam Vertices vs Topological Hanging Nodes:** `Hang = 0` everywhere (zero T-junctions). The `Collin` column reports `180°` collinear vertices on polygon boundaries where either a multi-material junction wall meets a coplanar outer face (e.g., `TwoBoxOverlap`, `ThreeMatJunction`) or a refined octree cell meets a coarse neighbor face (`Octree1..2`); these vertices are required for conformal edge-to-edge sharing in VEM/OpenFOAM polyhedra.
5. **Next Fair External Benchmark Step (Runner Session):** Before any broader roadmap commitment, run a black-box runner comparison of `PolyhedralCutCellMesher` against **Mandoline (MIT)**, **TopoCut (BSD-3)**, **fTetWild (MPL-2.0)**, and **Gmsh `BooleanFragments` (GPL-2.0)** on these same 6 procedural fixtures.
