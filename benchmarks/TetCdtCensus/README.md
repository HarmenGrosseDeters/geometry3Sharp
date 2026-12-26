# TetCdtCensus

Step 0 of the P4(c) design study ([docs/internal/design/TET_CDT_DESIGN.md](../../docs/internal/design/TET_CDT_DESIGN.md) section 9, pre-registration
[#2736](https://github.com/HarmenGrosseDeters/geometry3Sharp/issues/2736)): per input mesh, what an exact constrained Delaunay tetrahedralization
would have to deal with. Measurement only, no library change.

```
dotnet run -c Release --project benchmarks/TetCdtCensus -- selftest        # the canaries, exit code 0 only if all hold
dotnet run -c Release --project benchmarks/TetCdtCensus -- header
dotnet run -c Release --project benchmarks/TetCdtCensus -- row <mesh> [id] # one CSV row
```

Columns: counts; exact PLC validity (no self-intersection, no exactly degenerate triangle, no duplicate vertex or triangle: the criterion of Diazzi
et al. 2023, not `NotCleanReason`); the library's `FindDefects`; smallest interior dihedral and number of edges below 5 and 10 degrees (closed,
consistently oriented meshes); smallest triangle angle, cap faces (an angle >= 170 degrees), needle faces (< 5 degrees); thin-feature ratio
(longest edge over the distance along the inward normal to the next triangle, one ray per triangle); input edges and triangles that the
Delaunay tetrahedralization of the distinct vertices lacks (the Steiner work of segment and face recovery).

`selftest` canaries (each expected value is independent of the code): cube, regular tetrahedron, cap triangle, slab in closed form; the cube's 64
diagonal patterns against a brute-force enumeration of its tetrahedralizations (the count must be the known 74); a twisted (Schönhardt) prism whose
nonconvex diagonal choice must leave at least one edge or facet missing.

The runner workflow is `.github/workflows/tet-cdt-census.yml` (Thingi10K meshes fetched at run time, never committed). `compare/summarize_census.py`
writes the summary; it declares the run invalid if the canary model 112544 is not measured or not PLC-valid.

## Columns added after the first review

`max_dihedral` (largest interior dihedral, 180 on coplanar edges), `edges_fold` (edges whose two triangles fold onto each other, turn >= 175 degrees),
`unreferenced_verts` (vertices no triangle uses; they are ignored by every measure and by the DT), `dt_not_inserted` and `dt_tris_skipped` (DT
vertices or input triangles the DT build could not take; such meshes are left out of the "nothing missing" share). The summarizer takes the expected
id list and the selftest output and exits 1 when the canary, an expected id or `SELFTEST OK` is missing.

The STL is read with the identical-vertex weld only (`Program.ReadExact`), so the exact PLC criterion sees the file's own vertices. The census runs no repair; the repaired arm belongs to step 1. Shard time budget: after `G3_CENSUS_BUDGET_S` (default 19800 s) the remaining ids get `NOT_REACHED` rows and the summary calls the run invalid.

## TetGen black-box comparison

`.github/workflows/tet-tetgen-blackbox.yml` (manual) runs the TetGen binary of the runner's package manager as a black box (no source read, nothing kept) on the 100 models of `compare/blackbox-ids.txt` (PLC-valid, closed, at most 60000 triangles in the step 0 census; seeded random choice) with `-p` and `-pY`: success, time and Steiner points per model, a unit cube canary (0 Steiner points) and model 112544 (TetGen is reported to fail there). The numbers are the reference for the step 1 reference CDT; owner approval 2026-12-13.
