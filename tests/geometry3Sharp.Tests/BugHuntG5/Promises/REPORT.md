# BugHuntG5 Task C ("Do the guides tell the truth?") — Progress Report

- **Branch:** `bughunt-g5-promises` (base `origin/master` `bf7e8d921612609bed321d755ea343c3122baf02`)
- **Scope:** `README.md` + all 23 markdown files in `docs/guides/` (including `tutorials/` and `showcases/`, 5,496 lines total).
- **Method:** Every guide is read independently by two workers (Reader A & Reader B) who extract every testable promise (`"never"`, `"always"`, `"at most"`, `"keeps"`, `"returns false when"`, defaults, numbers) and run every code example as written against Release `geometry3Sharp.dll`. Every candidate finding is then audited by a fresh blind Doubter. Unclear sentences are collected in a separate list with suggested wordings.

## Wave Plan
- **Wave 1 (4 workers, 2 independent pairs):**
  - Bundle 1: `README.md`, `getting-started.md`, `booleans-and-imprint.md`, `tutorials/04-booleans-and-offsets.md`
  - Bundle 2: `repair-and-wrapping.md`, `contouring-and-offsets.md`, `remeshing-and-deformation.md`, `tutorials/02-mesh-simplification.md`, `tutorials/03-remeshing-and-repair.md`, `tutorials/05-voxels-winding-and-solidify.md`
- **Wave 2 (4 workers, 2 independent pairs):**
  - Bundle 3: `analysis-and-queries.md`, `file-formats.md`, `geodesics-and-uv.md`, `meshing-2d-and-tet.md`, `tutorials/01-mesh-creation-and-queries.md`, `tutorials/06-implicit-modeling-and-lattices.md`, `tutorials/07-dmesh3-provenance-and-geodesics.md`
  - Bundle 4: `terrain-and-pointclouds.md`, `upstream-history-and-tutorials.md`, `tutorials/08-point-clouds-and-reconstruction.md`, `tutorials/README.md`, `showcases/README.md`, `showcases/lightweight-part.md`, `showcases/site-model.md`
