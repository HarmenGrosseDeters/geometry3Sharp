# BugHuntG5 Task C ("Do the guides tell the truth?") — Progress Report

- **Branch:** `bughunt-g5-promises` (base `origin/master` `bf7e8d921612609bed321d755ea343c3122baf02`)
- **Scope:** `README.md` + all 23 markdown files in `docs/guides/` (including `tutorials/` and `showcases/`, 5,496 lines total).
- **Method:** Every guide is read independently by two workers (Reader A & Reader B) who extract every testable promise (`"never"`, `"always"`, `"at most"`, `"keeps"`, `"returns false when"`, defaults, numbers) and run every code example as written against Release `geometry3Sharp.dll`. Every candidate finding is then audited by a fresh blind Doubter. Unclear sentences are collected in a separate list with suggested wordings.

## Wave Plan & Status (14:25 Berlin Checkpoint)
- **Bundle 1** (`README.md`, `getting-started.md`, `booleans-and-imprint.md`, `tutorials/04-booleans-and-offsets.md`):
  - **Reader A complete:** 168 promises tested, 20 examples run, 10 verified-RED candidate tests, 18 unclear sentences.
  - **Reader B complete:** 155 promises tested, 20 examples run, 69 runtime defaults verified, 10 verified-RED candidate tests, 21 unclear sentences.
- **Bundle 2** (`repair-and-wrapping.md`, `contouring-and-offsets.md`, `remeshing-and-deformation.md`, `tutorials/02,03,05`):
  - **Reader A complete:** 24 code blocks run, 89 defaults verified, 166 promise checks, 11 raw findings, 8 verified-RED candidates, 18 unclear sentences.
  - **Reader B complete:** 24 code blocks run, 35 classes / all documented defaults verified, 11 raw findings, 9 verified-RED candidates, 18 unclear sentences.
- **Bundle 3** (`analysis-and-queries.md`, `file-formats.md`, `geodesics-and-uv.md`, `meshing-2d-and-tet.md`, `tutorials/01,06,07`):
  - Reader A & Reader B running.
- **Bundle 4** (`terrain-and-pointclouds.md`, `upstream-history-and-tutorials.md`, `tutorials/08-point-clouds-and-reconstruction.md`, `tutorials/README.md`, `showcases/README.md`, `showcases/lightweight-part.md`, `showcases/site-model.md`):
  - **Reader A complete:** 21 snippets checked (19 compiled & run, 2 Unity source-verified), 29 defaults checked, 48 promises tested, 12 verified-RED candidates, 18 unclear sentences.
  - Reader B running.

Next: finish remaining 3 readers, compare Reader A vs Reader B across all 4 bundles, deduplicate top candidates, run fresh blind Doubters on every candidate, build verified RED tests on `net10.0` + `net48`, push final branch, and report on issue `#3930`.
