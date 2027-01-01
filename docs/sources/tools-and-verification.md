# Sources: Tools, Analyzers, Benchmarks, Fuzzing & Verification

Back to [Sources Index](../SOURCES.md) · [sources/README.md](README.md)

---

## Solid topology study

[Solid Betti numbers as Boolean and repair test oracles](https://github.com/HarmenGrosseDeters/geometry3Sharp/blob/f30fc4b172493fbbe0a9ee4e6cbbd556a96aa0eb/docs/research/EXACT_TOPOLOGY_CERTIFICATES.md) uses these published texts. Its test helper (`tests/geometry3Sharp.Tests/Harness/SolidBetti.cs`) uses existing library operations.

| Source | Use |
|---|---|
| C. J. A. Delfinado and H. Edelsbrunner, [*An Incremental Algorithm for Betti Numbers of Simplicial Complexes on the 3-Sphere*](https://pub.ista.ac.at/~edels/Papers/1995-03-IncrementalBettiNumbers.pdf), Computer Aided Geometric Design 12(7), pp. 771–784, 1995 | Cycle births and deaths and complement connectivity for embedded complexes |
| A. Hatcher, [*Algebraic Topology*](https://pi.math.cornell.edu/~hatcher/AT/AT.pdf), 2002, Corollary 3.45 | Alexander duality relating bounded complement components to the second Betti number |
| Q. Zhou, E. Grinspun, D. Zorin and A. Jacobson, [*Mesh Arrangements for Solid Geometry*](https://www.cs.columbia.edu/cg/mesh-arrangements/), ACM TOG 35(4), 2016 | Prior art on winding labels of regions bounded by surface patches |

## Test harness (`tests/geometry3Sharp.Tests/Harness/`)

Implemented from the paper, no code taken over.

| Part | Source |
|---|---|
| Test-case minimization (`DeltaDebug.Minimize`, `MeshMinimizer`): ddmin over components, triangles, unused vertices and the bytes or lines of reader inputs | A. Zeller, R. Hildebrandt, *Simplifying and Isolating Failure-Inducing Input*, IEEE Transactions on Software Engineering 28(2), 2002 |
| Boolean oracles (`BooleanOracle`): solid angle of a triangle for the winding number probes | A. Van Oosterom, J. Strackee, *The Solid Angle of a Plane Triangle*, IEEE Transactions on Biomedical Engineering 30(2), 1983 |
| Winding number samples of the metamorphic bug hunt (`benchmarks/MetamorphicBugHunt/Checks.cs`): the same solid angle formula, written from the paper | A. Van Oosterom, J. Strackee, *The Solid Angle of a Plane Triangle*, IEEE Transactions on Biomedical Engineering 30(2), 1983 |
| Metamorphic relations as the test oracle of the bug hunt ([METAMORPHIC_BUG_HUNT_2026-11.md](https://github.com/HarmenGrosseDeters/geometry3Sharp/blob/f30fc4b172493fbbe0a9ee4e6cbbd556a96aa0eb/docs/research/METAMORPHIC_BUG_HUNT_2026-11.md), `benchmarks/MetamorphicBugHunt`) | the metamorphic testing rows of this file (Chen, Cheung, Yiu 1998 and the surveys), as in [METAMORPHIC_TESTING.md](https://github.com/HarmenGrosseDeters/geometry3Sharp/blob/f30fc4b172493fbbe0a9ee4e6cbbd556a96aa0eb/docs/research/METAMORPHIC_TESTING.md); no further source |
| Exact surface fingerprint of the Boolean fuzzer (`Harness/BooleanFuzzExact.cs`: per plane, signed area and first moment in rationals) and its relations (`Harness/BooleanFuzzCheck.cs`, docs/research/EXACT_BOOLEAN_FUZZ_2026-11.md) | own construction: linearity of the boundary operator on 2-chains (inclusion-exclusion of indicator functions), the divergence theorem for the volume; the relations are the metamorphic testing rows of this file; winding samples by `BooleanOracle` (Van Oosterom, Strackee 1983). No code taken over |
| Second metamorphic bug hunt ([METAMORPHIC_BUG_HUNT_2_2026-11.md](https://github.com/HarmenGrosseDeters/geometry3Sharp/blob/f30fc4b172493fbbe0a9ee4e6cbbd556a96aa0eb/docs/research/METAMORPHIC_BUG_HUNT_2_2026-11.md); `tests/geometry3Sharp.Tests/Harness/IndependentChecks.cs`, the stages `io` to `findings2` of `benchmarks/MetamorphicBugHunt`): the winding number by solid angles and the in-circle determinant of the Delaunay check, written from the paper and the textbook formula | A. Van Oosterom, J. Strackee, *The Solid Angle of a Plane Triangle*, IEEE Transactions on Biomedical Engineering 30(2), 1983; the metamorphic testing rows of this file; no further source, no code of another library |
| Analytic box reference, exact dyadic volumes and areas, representation changes (`BooleanOracle`) | own construction (docs/internal/design/BOOLEAN_PROPERTY_TESTS.md) |
| Certifying checker of the exact boolean (`BooleanCertificate`): output plus witness checked by a simpler program; local consistency plus one anchor per connected set; winding-number jumps across patches and the radial order around an edge; partition check by matching facets | R. M. McConnell, K. Mehlhorn, S. Näher, P. Schweitzer, *Certifying algorithms*, Computer Science Review 5(2), 2011; K. Mehlhorn et al., *Checking geometric programs or verification of geometric structures*, CGTA 12, 1999; Q. Zhou, E. Grinspun, D. Zorin, A. Jacobson, *Mesh arrangements for solid geometry*, ACM TOG 35(4), 2016; L. Palios, *Verification of partitions of 2d and 3d objects*; the design in [BOOLEAN_RESEARCH_PRIOR_ART_2026-11.md](https://github.com/HarmenGrosseDeters/geometry3Sharp/blob/f30fc4b172493fbbe0a9ee4e6cbbd556a96aa0eb/docs/research/BOOLEAN_RESEARCH_PRIOR_ART_2026-11.md) section 3 (from the papers, no code read) |
| Embedding check of the arrangement (`BooleanCertificate.CheckEmbedding`, C2: no two pieces meet beyond what they share; box tree of its own, pair test by orientation signs of exact points only, no filter) | O. Devillers, P. Guigue, *Faster Triangle-Triangle Intersection Tests*, INRIA RR-4488, 2002 (the principle: orientation signs only; the case analysis for "meets only where they share" is derived here and checked against `ExactTriangleIntersection.IntersectsBeyondShared`); the design in [BOOLEAN_CERTIFIED_MODE_2026-11.md](https://github.com/HarmenGrosseDeters/geometry3Sharp/blob/f30fc4b172493fbbe0a9ee4e6cbbd556a96aa0eb/docs/research/BOOLEAN_CERTIFIED_MODE_2026-11.md) section 3 (papers only, no code read) |
| Exact squared distance of a point to a triangle (`BooleanCertificate`, in rationals) | C. Ericson, *Real-Time Collision Detection*, 2005, section 5.1.5 (the Voronoi regions of the triangle) |

Test-only package: **CsCheck 4.9.1** (Apache-2.0, https://github.com/AnthonyLloyd/CsCheck, NuGet metadata checked),
referenced by `tests/geometry3Sharp.Tests` on net10.0 only with `PrivateAssets="all"`, for generation and shrinking
in `ExactBooleanPropertyTests.CsCheck.cs`. No code is copied from it and it is not a dependency of the library
package. 4.9.1 (2026-09-17, targets net8.0) rather than 5.0.0, which was a week old when it was added (2026-10-24).

## Browser demos (`demos/G3Demos`)

Not part of the library or its package; no code taken over.

| Component | Licence and use |
|---|---|
| three.js 0.170.0 (https://github.com/mrdoob/three.js) | MIT; loaded at runtime from a pinned jsDelivr URL (import map in `wwwroot/index.html`), not in the repository; `OrbitControls` from its `examples/jsm` |
| Blazor WebAssembly (`Microsoft.AspNetCore.Components.WebAssembly` 10.0.15, https://github.com/dotnet/aspnetcore) | MIT; NuGet package reference of the demo project |

## Build-time analyzers (`BannedSymbols.txt`, `tools/analyzers/G3ExactCodeAnalyzers`)

Build-time only, not shipped in the package. `Microsoft.CodeAnalysis.BannedApiAnalyzers` (MIT, NuGet) enforces the
banned APIs in the exact code; the analyzers G3E0001-3 (float, parallel loops, FMA) are own code on the Roslyn API (`Microsoft.CodeAnalysis.CSharp`,
MIT).

## Benchmarks

`benchmarks/Meshing2Benchmark` is the acceptance harness of the 2D mesher ([`MESHING2D_PLAN.md`](https://github.com/HarmenGrosseDeters/geometry3Sharp/blob/f30fc4b172493fbbe0a9ee4e6cbbd556a96aa0eb/docs/design/MESHING2D_PLAN.md)). NetTopologySuite 2.6.0
(BSD-3-Clause) is its black-box reference for the M1 differential, in that project only. Its oracle (`Oracle/`) is written from
definitions: empty circumcircles and the local Delaunay criterion (B. Delaunay 1934; C. L. Lawson 1977; D. T. Lee, A. K. Lin,
*Generalized Delaunay triangulation for planar graphs*, 1986; L. P. Chew, *Constrained Delaunay triangulations*, 1989), and
monotone chain hulls (A. M. Andrew 1979). Its random source is SplitMix64 (G. L. Steele, D. Lea, C. H. Flood, *Fast splittable
pseudorandom number generators*, OOPSLA 2014). Triangle and Triangle.NET were not looked at; `MESHING2D_GOLDEN_FORMAT.md` defines how a separate session may compare with them as black boxes.

`benchmarks/BooleanComparison` runs CGAL (GPL), Cherchi et al. (MIT) and Manifold (Apache-2.0) as separate
programs for comparison only. The driver `external/cgal_bool.cpp` links against CGAL; compiled, it falls under
the GPL and is not distributed. None of these tools is part of the library.

`benchmarks/MeshRepairBenchmark/external/cgal_wrap.cpp` runs CGAL's alpha wrap (`CGAL::alpha_wrap_3`, GPL) the
same way, for the comparison with `MeshAlphaWrap` (`BENCH_REPAIR=cgalwrap`). It is written against CGAL's
documented API; CGAL's implementation was not looked at. Compiled, it falls under the GPL and is not distributed.

Data classes of the comparison (only downloaded at run time by `benchmarks/BooleanComparison/data/fetch.py`
at fixed commits; no mesh files are in the repository):

| class | source | license |
|---|---|---|
| `cgal` | CGAL test and example meshes, `Data/data/meshes` of https://github.com/CGAL/cgal, tag v6.0.1 (commit 50cfbde) | the data has no license of its own; CGAL's code is GPL/LGPL. Used only by the external comparison, nothing of it is part of the repository or the library |
| `cherchi` | test meshes of https://github.com/gcherchi/InteractiveAndRobustMeshBooleans, commit 7bd6c26 | MIT (repository); the models themselves (Stanford bunny and armadillo, fertility, cow, cactus) originate from public model collections with their own terms, which the repository does not restate |
| `synthetic`, `sequence` | generated by `BooleanComparison synth` (boxes, spheres, cube grids) | part of this repository (Boost) |
| `thingi10k` | Thingi10K selection of `benchmarks/MeshRepairBenchmark` (and disjoint unseen broken selection of `benchmarks/MeshAutoRepairThingi`, whose independent C++17 Boost-1.0 judge implements exact dyadic `orient2d`/`orient3d` from J. R. Shewchuk 1997, Voronoi point–triangle distance from C. Ericson *Real-Time Collision Detection* 2005 §5.1.5, exact solid-angle generalized winding number from A. van Oosterom & J. Strackee, *IEEE Trans. Biomed. Eng.* 1983 and A. Jacobson et al., *SIGGRAPH* 2013, and SplitMix64 from G. L. Steele et al. 2014) | individual licenses per model |
| `thingi-pairs`, `thingi-pairs-size` | pairs of Thingi10K models (https://huggingface.co/datasets/Thingi10K/Thingi10K, metadata and raw meshes), fetched at run time by `data/thingi_pairs.py`; only the lists of ids, seeds and transforms are committed. Protocol after Trettner, Nehring-Wirxel, Kobbelt, *EMBER*, SIGGRAPH 2022 (from the paper only; no EMBER code) | individual licenses per model (mostly Creative Commons); the lists are part of this repository (Boost) |
| `objaverse`, `gso` | Objaverse (Deitke et al., CVPR 2023, huggingface allenai/objaverse; dataset ODC-By 1.0, per object CC-BY 4.0 or CC0 only, read from the object metadata) and Google Scanned Objects (Downs et al., ICRA 2022; Gazebo Fuel, CC-BY 4.0), fetched at run time on GitHub-hosted runners by `benchmarks/RealDataModulesThingi/scanned_sets.py` (issue #2729); no model is committed or uploaded, a row has no geometry. `objaverse_all_shards.csv` beside the script is committed: IDs, shard, licence and face count of 6,000 objects at revision `55663709` (no names, no geometry). Fusion 360 Gallery is not used (non-commercial research licence) | per object: CC-BY 4.0 and CC0 (Objaverse), CC-BY 4.0 (GSO); the attribution is the dataset citation above |
| `thingi-contact` | pairs of Thingi10K models (as `thingi-pairs`) or one model against a copy of itself, placed by exact translations and reflections (`ContactTransforms.cs`), fetched at run time by `data/thingi_contact.py`; only the pair list `thingi-pairs/contact_pairs.csv` is committed | individual licenses per model; the list is part of this repository (Boost) |
| `abc-chained` | models of the ABC dataset (M. Koch et al., *ABC: A Big CAD Model Dataset For Geometric Deep Learning*, CVPR 2019, https://deep-geometry.github.io/abc-dataset, [doi:10.1109/CVPR.2019.00983](https://doi.org/10.1109/CVPR.2019.00983)), obj chunk downloaded on a GitHub-hosted runner by `.github/workflows/abc-chained.yml` at run time (owner decision 2026-11-16: run-time fetching only; no model or derived mesh is committed, redistributed or uploaded as an artifact; Fusion 360 Gallery excluded, GrabCAD not pursued) | the dataset is released under the MIT licence; the copyright of the models is owned by their creators (Onshape Terms of Use 1.g.ii), no warranties |
| `abc-pairs` | the ABC models of `abc-chained` (same chunk, sample, snap, weld and filter), fetched at run time by `.github/workflows/abc-pairs.yml` on GitHub-hosted runners; pairs in a generic, an exact contact and a small-rotation self placement (owner decision 2026-12-08; the dataset terms of 2026-11-16 apply: no model or derived mesh committed, redistributed or uploaded) | as `abc-chained`: MIT licence of the dataset, models copyright of their creators |
| `nrw-dgm1-terrain` | Geobasis NRW DGM1 1 m GeoTIFF tiles (`https://www.opengeodata.nrw.de/produkte/geobasis/hm/dgm1_tiff/dgm1_tiff/index.json`, fetched at run time by `benchmarks/TerrainSlopesAndBasins/run_terrain.py`, issue #3423 Group C; no tiles committed). GeoTIFF reading uses Pillow (MIT-CMU / HPND); the independent C++17 Boost-1.0 judge implements sublevel-set merge trees (H. Carr, J. Snoeyink & U. Axen, *Computing Contour Trees in All Dimensions*, Comput. Geom. 2003; R. Barnes et al., *Priority-Flood*, Comput. Geosci. 2014 / *Fill-Spill-Merge*, ESD 2021), 2D Sutherland–Hodgman polygon clipping (I. E. Sutherland & G. W. Hodgman, *Reentrant Polygon Clipping*, CACM 1974), and SplitMix64 (G. L. Steele et al. 2014) | Datenlizenz Deutschland – Zero – Version 2.0 (`dl-de/zero-2-0`, `https://www.govdata.de/dl-de/zero-2-0`) |

Measurements of the geogram survey ([GEOGRAM_MEASUREMENTS_2026-11.md](https://github.com/HarmenGrosseDeters/geometry3Sharp/blob/f30fc4b172493fbbe0a9ee4e6cbbd556a96aa0eb/docs/research/GEOGRAM_MEASUREMENTS_2026-11.md); benchmark
code only, written from the papers, no geogram code): the spectral conformal spike (`ParameterizationBenchmark spectral`)
from P. Mullen, Y. Tong, P. Alliez, M. Desbrun, *Spectral Conformal Parameterization*, SGP 2008; the lfs yardstick
(`Meshing2Benchmark lfs`) from J. Ruppert, *A Delaunay Refinement Algorithm for Quality 2-Dimensional Mesh Generation*,
J. Algorithms 1995 (the local feature size of a PSLG and size optimality), and S. A. Mitchell, *Cardinality Bounds for
Triangulations with Bounded Minimum Angle*, CCCG 1994 (the lower bound, cited only); the restricted Voronoi cell check
(`RestrictedDelaunaySpike rvc`) from L. Yan, B. Lévy, Y. Liu, F. Sun, W. Wang, *Isotropic Remeshing with Fast and Exact
Computation of Restricted Voronoi Diagram*, SGP 2009 (facet clipping by bisectors, propagation, the security radius).

The Open Boolean Benchmark (https://github.com/Open-Boolean-Benchmark/boolean-benchmark-runners, MIT) defines
the request/result protocol that `BooleanComparison obb` implements; `obb-runner/` follows its runner layout.
Licence check (2026-12-10, commit be1a7c31c6d344790b3112a60828877c9394377a; only the licence files and the runner tables were read): the
repository is MIT (Solidean, 2026); no code was taken over, `obb-runner/` implements the documented layout and is Boost like the rest of this repository.
The runners wrap other libraries under their own terms (GPL, LGPL, non-commercial, proprietary; the README lists them); we neither build nor
redistribute them. Copying `obb-runner/` into that repository would be a contribution under its MIT licence; owner decision 2026-12-10: deferred until the benchmark has shown its use, and only if that project accepts heavily AI-generated code.
No code of the runners repository was taken over. Its benchmark cases (Nefertiti, dental scans, iterated cube
grid) are not published; `cube_grid_*` of the `sequence` class is a case of our own modelled after the
description of the iterated cube grid.

## End-to-end boolean benchmark (`benchmarks/EndToEndBoolean`, `.github/workflows/end-to-end-boolean.yml`, `#1786`)

Used by the benchmark only, never read for the library or shipped with it: libigl 2.6.3 from the package index as the judge (fast winding number, core module, MPL-2.0 by its package data; the wheel also carries GPL parts, which are not loaded), manifold3d 4.0.0
(Apache-2.0 by its package data) and MeshFix (GPL, pinned commit, built and run as a black box).

## Hole filling real-data benchmark (`benchmarks/HoleFillThingi`, `#3423`)

Pure Python 3 standard library harness (`run_holefill.py`) plus own C++17 exact geometry/shape judge (`judge_holefill.cpp`, Boost-1.0, implementing textbook Voronoi point-to-triangle distance after C. Ericson, *Real-Time Collision Detection*, §5.1.5, and exact dyadic `BigInt` `orient2d`/`orient3d` predicates). Thingi10K meshes are fetched at run time outside the repository (individual per-model licenses; no geometry committed). No external Python packages and no GPL code are read, linked, or invoked.

## Group B collision real-data benchmark (`benchmarks/CollisionThingi`, `#3423`)

Used by the local real-data benchmark judge only, never read for or shipped with the library: NumPy (BSD-3-Clause), SciPy (BSD-3-Clause), and SymPy (BSD-3-Clause) installed into a local Python virtual environment for exact rational/algebraic root isolation and linear-programming separation checks. The candidate broad-phase (`judge_ccd.cpp`) is own C++17 code (Boost-1.0); Thingi10K meshes are fetched at run time outside the repository (individual per-model licenses; no geometry committed). No GPL code is read, linked, or invoked.

## Print preparation against other tools (`demos/PrintPrep/tools/compare_tools.py`, `.github/workflows/printprep-thingi.yml` mode `compare`, `#3248`)

Black boxes only, installed as packages on a GitHub runner, never read, linked or redistributed: MeshFix (pymeshfix 0.18.1, GPL), MeshLab (pymeshlab 2025.7, GPL) with CGAL's alpha wrap (GPL), PrusaSlicer 2.7.2 (AGPL-3.0), fTetWild (pytetwild 0.4.2; fTetWild is MPL-2.0) and trimesh 5.2.6 (MIT). The second judge runs on Open3D (MIT, with Embree, Apache-2.0) and Manifold (Apache-2.0). ManifoldPlus is left out: its licence allows non-commercial use only.

## Black-box offset comparison (`.github/workflows/offset-blackbox-probe.yml`, `#3026`, `#3032`; comparison workflow `offset-blackbox-compare.yml`, `#3059`; `#2623`)

Manual workflow only: it checks which external offset tools (OpenVDB, libigl, scikit-image, trimesh, manifold3d) install on a GitHub-hosted runner from the package index or the distribution, prints their versions and runs a canary on a procedural unit cube. The tools are used as black boxes: no source is read or ported, nothing is built or redistributed, and no mesh file is committed. Their licences have not been checked in this file yet (recorded by the sources audit of 2026-12-18; to be checked before any comparison result is published).

## Sharp-feature probe (`benchmarks/SharpFeatureProbe`)

| Method | Source |
|---|---|
| QEF vertex from Hermite data (planes of the input around a vertex, singular values cut off) | T. Ju, F. Losasso, S. Schaefer, J. Warren, *Dual Contouring of Hermite Data*, SIGGRAPH 2002; S. Schaefer, T. Ju, J. Warren, *Manifold Dual Contouring*, IEEE TVCG 2007 |
| Feature sensitive extraction (read for the prior-art line only) | L. Kobbelt, M. Botsch, U. Schwanecke, H.-P. Seidel, *Feature Sensitive Surface Extraction from Volume Data*, SIGGRAPH 2001 |

## Changed-line coverage gate (test/tool only)

`coverlet.collector` 6.0.4 (MIT, private test dependency) collects Cobertura data in the three Linux test runs;
no package/runtime dependency is added. Integration follows the [coverlet VSTest documentation](https://github.com/coverlet-coverage/coverlet/blob/v6.0.4/Documentation/VSTestIntegration.md)
and [.NET coverage guide](https://learn.microsoft.com/en-us/dotnet/core/testing/unit-testing-code-coverage).
The original Python gate uses changed/executable-line intersection and union of suite hits, as documented by
[diff-cover](https://github.com/Bachmann1234/diff_cover) (Apache-2.0), with stricter missing-evidence checks.
Documentation only was consulted; no external implementation was ported. [Scope and acceptance](../../tools/coverage/README.md).

## SMT verification pilot (test/tool only)

`tools/Z3Pilot` uses `z3-solver` 4.15.4.0 (Z3 4.15.4, MIT), only as a pinned
Python verification-tool dependency. Its native library is not distributed with
geometry3Sharp and no library/NuGet dependency is added. Modeling uses the
[SMT-LIB FloatingPoint specification](https://smt-lib.org/theories-FloatingPoint.shtml)
and [Z3's public Python API](https://z3prover.github.io/api/html/namespacez3py.html).
The [pilot README](../../tools/Z3Pilot/README.md) states proof scope, mathematical
bridges, native replay and the UNKNOWN limitation of the monolithic attempt.
Pilot 2 (`tools/Z3Pilot/filter_rules.py`, the error-bound rules of `tools/PredicateCompiler`) uses the standard
model of floating-point arithmetic and its variant `fl(s) = s / (1 + d)` from N. J. Higham, *Accuracy and Stability
of Numerical Algorithms*, 2nd ed., SIAM 2002, section 2.2, and the form of the filter bounds (`|e~ - e| <= c m~`) of
J. R. Shewchuk 1997 (see above); results only, no code.

- Alec Jacobson, *A Sharp Conservative Offset for Marching Cubes*,
  [arXiv:2609.13430v1](https://arxiv.org/html/2609.13430v1), 2026, sections 1, 3,
  3.1. Paper-only mathematical source for the `LinearEdges` adapter and
  `tools/Z3Pilot/conservative_mc.py`; no external MC code ported.

## FPTaylor setup (test/tool only)

[tools/FPTaylorPilot](../../tools/FPTaylorPilot/README.md) installs FPTaylor b5a77cae (MIT) from its
[official repository](https://github.com/soarlab/FPTaylor) for local analysis. It uses OCaml 4.14.2 and
Num 1.5, each LGPL-2.1 with the OCaml linking exception, as local build/runtime dependencies; these are not
ported or distributed with geometry3Sharp. Background: Solovyev et al., [*Rigorous Estimation of
Floating-Point Round-off Errors with Symbolic Taylor Expansions*](https://soarlab.org/2015/04/fm2015-sjrg/),
FM 2015. The smoke example does not certify any geometry predicate.

`tools/PredicateCompiler/SymbolicTaylorVerify.cs` (`PredicateCompiler --verify-filters`, test/tool only, zero external
dependencies) implements reverse-mode Symbolic Taylor error estimation with branch-and-bound for global box-max
consistency checks plus sampled pointwise rational checks, from the papers only (no FPTaylor OCaml code read or
ported): A. Solovyev, M. S. Baranowski, I. Briggs, C. Jacobsen, Z. Rakamarić and G. Gopalakrishnan, *Rigorous Estimation
of Floating-Point Round-Off Errors with Symbolic Taylor Expansions*, ACM TOPLAS 40(4), art. 20, 2018; exact IEEE-754
directed-rounding helpers use Knuth's TwoSum and Dekker's TwoProd as summarized in J. R. Shewchuk, *Adaptive Precision
Floating-Point Arithmetic and Fast Robust Geometric Predicates*, DCG 18(3), 1997.

## Symbolic Taylor round-off bounds study (`benchmarks/SymbolicTaylorBoundsProbe`, research probe only)

Implemented from the papers only in pure C# (no FPTaylor, Gappa, or external code read or ported). The study:
[SYMBOLIC_TAYLOR_ERROR_BOUNDS_2026-11.md](https://github.com/HarmenGrosseDeters/geometry3Sharp/blob/f30fc4b172493fbbe0a9ee4e6cbbd556a96aa0eb/docs/research/SYMBOLIC_TAYLOR_ERROR_BOUNDS_2026-11.md).

| Part | Source |
|---|---|
| Symbolic Taylor round-off expansion (first-order sensitivities + rigorous second-order remainder + interval branch-and-bound) | A. Solovyev, M. S. Baranowski, I. Briggs, C. Jacobsen, Z. Rakamarić, G. Gopalakrishnan, [*Rigorous Estimation of Floating-Point Round-off Errors with Symbolic Taylor Expansions*](https://soarlab.org/publications/2018_toplas_sbbjrg/), ACM TOPLAS 41(1), art. 2, 2018 |
| Exact local rounding model `|fl(z) - z| <= u |fl(z)|` and sign-filter omission of root rounding | C.-P. Jeannerod, S. M. Rump, *On relative errors of floating-point operations: optimal bounds and applications*, Math. Comp. 87, 2018; J. R. Shewchuk, *Adaptive Precision Floating-Point Arithmetic and Fast Robust Geometric Predicates*, DCG 18, 1997, section 4.2 |
| Prior art on formal floating-point error certification (paper text only; no code read) | F. de Dinechin, C. Lauter, G. Melquiond, *Certifying the floating-point implementation of an elementary function using Gappa*, IEEE Trans. Computers 60(2), 2011 |

## PDD research probe (`benchmarks/PddProbe`, research probe only)

Implemented from the papers only: no reference code read. The `average-minimum-distance` package shows a CC BY-NC-SA 4.0
badge (LICENSE file not read), so it is not a source under the license policy. The study:
[PDD_PROBE_2026-11.md](https://github.com/HarmenGrosseDeters/geometry3Sharp/blob/f30fc4b172493fbbe0a9ee4e6cbbd556a96aa0eb/docs/research/PDD_PROBE_2026-11.md).

| Part | Source |
|---|---|
| Pointwise Distance Distributions, AMD, EMD between PDDs (definitions, continuity and completeness statements) | D. Widdowson, V. Kurlin, [*Pointwise Distance Distributions for Detecting Near-Duplicates in Finite and Periodic Point Sets*](https://arxiv.org/abs/2108.04798) (title as cited in UNTAPPED_SCIENCE_GEOMETRY_2026-11.md), arXiv:2108.04798 v4, 2025 (to appear in SIAM J. Appl. Math.; conference version NeurIPS 2022); paper text CC BY-NC-ND 4.0, read only |
| Local and global distance distributions as lower bounds of the Gromov-Wasserstein distance (prior art, cited by the PDD paper) | F. Mémoli, *Gromov-Wasserstein distances and the metric approach to object matching*, Found. Comput. Math. 11, 2011 |
| D2 baseline (histogram of distances of surface point pairs) | R. Osada, T. Funkhouser, B. Chazelle, D. Dobkin, *Shape distributions*, ACM TOG 21(4), 2002 |
| Exact EMD with uniform weights as an assignment problem; Hungarian algorithm with potentials | H. W. Kuhn, *The Hungarian method for the assignment problem*, Naval Res. Logist. Q. 2, 1955; J. Munkres, J. SIAM 5(1), 1957; R. Jonker, A. Volgenant, Computing 38, 1987 |
| Eigenvalues of a symmetric 3x3 matrix (trigonometric form) | O. K. Smith, *Eigenvalues of a symmetric 3 x 3 matrix*, Comm. ACM 4(4), 1961 |
| Moment invariants (the lead after the stop) | F. A. Sadjadi, E. L. Hall, *Three-dimensional moment invariants*, IEEE TPAMI 2(2), 1980; C.-H. Lo, H.-S. Don, *3-D moment forms*, IEEE TPAMI 11(10), 1989 |
| SplitMix64 | G. L. Steele, D. Lea, C. H. Flood, *Fast splittable pseudorandom number generators*, OOPSLA 2014 |

## Error bound audit (`tools/ErrorBoundAudit`, test/tool only)

Implemented from the papers and the book, no code taken over; Python standard library only. The audit:
[ERROR_BOUND_AUDIT_2026-11.md](https://github.com/HarmenGrosseDeters/geometry3Sharp/blob/f30fc4b172493fbbe0a9ee4e6cbbd556a96aa0eb/docs/research/ERROR_BOUND_AUDIT_2026-11.md).

| Part | Source |
|---|---|
| The standard model of rounding, gamma_n, recursive summation, the underflow term (`fpbound.py`) | N. J. Higham, *Accuracy and Stability of Numerical Algorithms*, 2nd ed., SIAM 2002, sections 2.2, 2.8, 3.1, 4.2 |
| The sharp relative error u / (1 + u) of one rounding | C.-P. Jeannerod, S. M. Rump, *On relative errors of floating-point operations: optimal bounds and applications*, Mathematics of Computation 87, 2018 |
| The error stated in the computed permanent, the last rounding of a sign filter, the constants of stages A to C | J. R. Shewchuk, *Adaptive Precision Floating-Point Arithmetic and Fast Robust Geometric Predicates*, Discrete & Computational Geometry 18, 1997 |
| Rewriting an error into terms that a rule bounds (the approach only; no code of Gappa read or run) | F. de Dinechin, C. Lauter, G. Melquiond, *Certifying the floating-point implementation of an elementary function using Gappa*, IEEE Transactions on Computers 60(2), 2011; M. Daumas, G. Melquiond, *Certification of bounds on expressions involving rounded operators*, ACM TOMS 37(1), 2010 |
| The rescaled-path angle bound A1 of `ExactWindingCache` and the audit models BT-8 and BT-9 (`bounds.py`, #2387): the same model and sources as above; the proof is the PR's own, in [EXACT_BOOLEAN_ANTIPODAL_HIERARCHICAL.md](../internal/design/EXACT_BOOLEAN_ANTIPODAL_HIERARCHICAL.md) | Higham (above) for gamma_n and the standard model; no external code |

## Coverage-guided fuzzing of the readers and the mesh operations (test/tool only)

[ReaderFuzzPilot](../../tools/ReaderFuzzPilot/README.md) and [MeshFuzzPilot](../../tools/MeshFuzzPilot/README.md) (the
mesh operations) use [SharpFuzz 2.2.0](https://github.com/Metalnem/sharpfuzz)
(MIT) and [libfuzzer-dotnet](https://github.com/Metalnem/libfuzzer-dotnet) (MIT; libFuzzer Apache-2.0 with
LLVM exceptions) as optional test tools. Integration follows their public documentation; no external code is
ported into geometry3Sharp and no dependency is added to the library package.

## Metamorphic testing and fuzzing research note ([METAMORPHIC_TESTING.md](https://github.com/HarmenGrosseDeters/geometry3Sharp/blob/f30fc4b172493fbbe0a9ee4e6cbbd556a96aa0eb/docs/research/METAMORPHIC_TESTING.md), `benchmarks/MetamorphicFalsification`)

Method and prior-art references only; no code is taken from any of them (the harness is written from the relations of the note).
Titles, authors, venues and DOIs verified by a search on 2026-11-16.

| Topic | Source |
|---|---|
| Metamorphic testing, surveys | T. Y. Chen, F.-C. Kuo, H. Liu, P.-L. Poon, D. Towey, T. H. Tse, Z. Q. Zhou, *Metamorphic Testing: A Review of Challenges and Opportunities*, ACM Computing Surveys 51(1), art. 4, 2018, [doi:10.1145/3143561](https://doi.org/10.1145/3143561); S. Segura, G. Fraser, A. B. Sanchez, A. Ruiz-Cortes, *A Survey on Metamorphic Testing*, IEEE TSE 42(9), 805-824, 2016, [doi:10.1109/TSE.2016.2532875](https://doi.org/10.1109/TSE.2016.2532875) |
| Random program generation, differential testing of compilers | X. Yang, Y. Chen, E. Eide, J. Regehr, *Finding and understanding bugs in C compilers*, PLDI 2011, [doi:10.1145/1993316.1993532](https://doi.org/10.1145/1993316.1993532) |
| Equivalence modulo inputs | V. Le, M. Afshari, Z. Su, *Compiler validation via equivalence modulo inputs*, PLDI 2014, [doi:10.1145/2594291.2594334](https://doi.org/10.1145/2594291.2594334) |
| Semantics-preserving transformations of shaders | A. F. Donaldson, H. Evrard, A. Lascu, P. Thomson, *Automated testing of graphics shader compilers*, OOPSLA 2017, [doi:10.1145/3133917](https://doi.org/10.1145/3133917) |
| Evaluation of exact mesh Booleans (context only; the protocol itself was not read) | P. Trettner, J. Nehring-Wirxel, L. Kobbelt, *EMBER: Exact Mesh Booleans via Efficient and Robust Local Arrangements*, ACM TOG 41(4), 2022; G. Cherchi, M. Livesu, R. Scateni, M. Attene, *Fast and Robust Mesh Arrangements using Floating-point Arithmetic*, ACM TOG 39(6), 2020, [doi:10.1145/3414685.3417818](https://doi.org/10.1145/3414685.3417818) |

## Cross-field research

The [research report](https://github.com/HarmenGrosseDeters/geometry3Sharp/blob/f30fc4b172493fbbe0a9ee4e6cbbd556a96aa0eb/docs/research/CROSS_FIELD_GEOMETRY.md) records opened sources, reading depth and license checks
(papers and documentation only; no external implementation code was read). New sources it adds to the open items:

| Topic | Source | Status |
|---|---|---|
| Separation and rounding with a displacement budget | V. Milenkovic, E. Sacks, *Geometric Rounding and Feature Separation in Meshes*, Computer-Aided Design 108, 2019, [preprint](https://arxiv.org/abs/1805.03252); LAMMPS developers, [Neighbor lists](https://docs.lammps.org/Developer_par_neigh.html) (Verlet skins) | paper / documentation only |
| Rounding cost, parts b to d ([ROUNDING_COST_2026-11.md](https://github.com/HarmenGrosseDeters/geometry3Sharp/blob/f30fc4b172493fbbe0a9ee4e6cbbd556a96aa0eb/docs/research/ROUNDING_COST_2026-11.md), a research note; prototypes in `benchmarks/SnapRoundingExperiment`: `SplitBoxes.cs`, `CandidateCulling.cs`, `trace/instrument_phases.py`; no library code) | M. Ernst, G. Greiner, *Early split clipping for bounding volume hierarchies*, IEEE Symposium on Interactive Ray Tracing 2007; M. Stich, H. Friedrich, A. Dietrich, *Spatial splits in bounding volume hierarchies*, HPG 2009; H. Dammertz, A. Keller, *The edge volume heuristic*, IEEE Symposium on Interactive Ray Tracing 2008; J. Klosowski, M. Held, J. Mitchell, H. Sowizral, K. Zikan, *Efficient collision detection using bounding volume hierarchies of k-DOPs*, IEEE TVCG 4(1), 1998; C. Lauterbach, M. Garland, S. Sengupta, D. Luebke, D. Manocha, *Fast BVH construction on GPUs*, CGF 28(2), 2009; S. Gottschalk, M. Lin, D. Manocha, *OBBTree*, SIGGRAPH 1996; S. Woop et al., *Exploiting local orientation similarity for efficient ray traversal of hair and fur*, HPG 2014; J. Bentley, J. Saxe, *Decomposable searching problems I: static-to-dynamic transformation*, J. Algorithms 1, 1980 | papers only (abstract or from memory as marked in the note); no code read; the prototypes are own |
| Rounding cost and the leads of 3D snap rounding (docs/design/SNAP_ROUNDING_3D.md, a research note; prototypes in `benchmarks/SnapRoundingExperiment`, the lemma in `tools/Z3Pilot/separating_axis.py`; no library code) | S. Fortune, *Vertex-rounding a three-dimensional polyhedral subdivision*, DCG 22, 1999; L. Diazzi, D. Panozzo, A. Vaxman, M. Attene, *Constrained Delaunay Tetrahedrization: A Robust and Practical Approach*, TOG 2023, [arXiv 2309.09805](https://arxiv.org/abs/2309.09805); Y. Hu et al., *Fast Tetrahedral Meshing in the Wild*, TOG 2020, [arXiv 1908.03581](https://arxiv.org/abs/1908.03581); L. Diazzi, M. Attene, *Convex polyhedral meshing for robust solid modeling*, TOG 2021; Liu, Ye, Meng, Liu, Chen, *Robust and fast local repair for intersecting triangle meshes*, CAD 2025; X. Zhang, M. Lee, Y. J. Kim, *Interactive continuous collision detection for non-convex polyhedra*, The Visual Computer 22, 2006; S. Oh et al., *PaMO*, CGF 2025, [arXiv 2509.05595](https://arxiv.org/abs/2509.05595); V. Milenkovic, L. Nackman, *Finding compact coordinate representations for polygons and polyhedra*, SoCG 1990; the separating-axis theorem as in S. Gottschalk, M. Lin, D. Manocha, *OBBTree*, SIGGRAPH 1996, and T. Akenine-Möller, *Fast 3D triangle-box overlap testing*, JGT 2001 | papers only (full text or abstract as marked in the note); no code read; the prototypes are own |
| The plateau variant of the position search (docs/design/SNAP_ROUNDING_3D.md section 10, a design that is not built; the lemma in `tools/Z3Pilot/plateau_search.py`, the acceptance rule prototyped in `benchmarks/SnapRoundingExperiment/LatticeProbe.cs`; no library code) | Own design. Background, the scheme only (steps that keep the count, ended by a cap): B. Selman, H. Levesque, D. Mitchell, *A New Method for Solving Hard Satisfiability Problems*, AAAI 1992; J. Frank, P. Cheeseman, J. Stutz, *When Gravity Fails: Local Search Topology*, JAIR 7, 1997, [arXiv cs/9712101](https://arxiv.org/abs/cs/9712101). Read and not used: L. Freitag, P. Plassmann, *Local optimization-based simplicial mesh untangling and improvement*, IJNME 49, 2000; D. Halperin, C. Shelton, *A perturbation scheme for spherical arrangements with application to molecular modeling*, CGTA 10, 1998; S. Funke, C. Klein, K. Mehlhorn, S. Schmitt, *Controlled Perturbation for Delaunay Triangulations*, SODA 2005. The integer sequence a build would use is SplitMix64, as `TerrainSlopeDesign` already has it | abstracts and snippets only; no code read; the prototype is own |
| Incidences and pinches missed by snap rounding in practice | J. Hershberger, *Snap Rounding: A Cautionary Tale*, SoCG 2025, [paper](https://drops.dagstuhl.de/entities/document/10.4230/LIPIcs.SoCG.2025.57) | paper only; background for the Q17 pinch fix |
| Certified convex free regions | R. Deits, R. Tedrake, *Computing Large Convex Regions of Obstacle-Free Space Through Semidefinite Programming*, WAFR 2014, [paper](https://groups.csail.mit.edu/robotics-center/public_papers/Deits14.pdf) | paper only |

## Magnitude robustness study

The [study](https://github.com/HarmenGrosseDeters/geometry3Sharp/blob/f30fc4b172493fbbe0a9ee4e6cbbd556a96aa0eb/docs/research/MAGNITUDE_ROBUSTNESS_2026-11.md) (probes in `benchmarks/MagnitudeRobustness`; no library code) read
papers and documentation only; no external implementation code was read or run.

| Topic | Source | Status |
|---|---|---|
| A stated exponent range for the predicates, overflow and underflow set aside | J. R. Shewchuk, *Adaptive Precision Floating-Point Arithmetic and Fast Robust Geometric Predicates*, Discrete & Computational Geometry 18(3), 1997; read as report CMU-CS-96-140, [paper](https://people.eecs.berkeley.edu/~jrs/papers/robustr.pdf) (section 2.1: exponents in [-142, 201]; conclusions) | paper, read |
| The area of a triangle from its sides; over- and underflow evaded by scaling the data | W. Kahan, *Miscalculating Area and Angles of a Needle-like Triangle*, lecture notes, version of 2014-09-04, [notes](https://people.eecs.berkeley.edu/~wkahan/Triangle.pdf) (sections 2 and 4) | notes, read |
| Sums of squares with accumulators scaled by powers of the radix | Reference BLAS `DNRM2`, [LAPACK 3.12.1 documentation](https://netlib.org/lapack/explore-html/d1/d2a/group__nrm2_gab5393665c8f0e7d5de9bd1dd2ff0d9d0.html); it cites J. L. Blue, *A Portable Fortran Program to Find the Euclidean Norm of a Vector*, ACM TOMS 4(1), 1978, [doi:10.1145/355769.355771](https://doi.org/10.1145/355769.355771), and E. Anderson, *Algorithm 978: Safe Scaling in the Level 1 BLAS*, ACM TOMS 44(1), 2017, [doi:10.1145/3061665](https://doi.org/10.1145/3061665) | routine documentation read; the two papers not opened |
| Scale factors restricted to powers of the radix, so that scaling adds no rounding error | LAPACK `DGEEQUB`, [routine documentation](https://netlib.org/lapack/explore-html/df/d0a/group__geequb_gaef3a3015d58122ab3d4d018422b93b90.html) | documentation, read |
| Filters that are wrong under underflow; range checks and an underflow guard | T. Bartels, V. Fisikopoulos, M. Weiser, *Fast Floating-Point Filters for Robust Predicates*, [arXiv:2208.00497](https://arxiv.org/abs/2208.00497), 2022 (BIT Numerical Mathematics 63, 2023, [doi:10.1007/s10543-023-00975-x](https://doi.org/10.1007/s10543-023-00975-x)) | arXiv v1 read; the journal version not opened |
| A time step relative to the mean edge length, for invariance under scale | K. Crane, C. Weischedel, M. Wardetzky, *Geodesics in Heat*, ACM TOG 32(5), 2013, [arXiv:1204.6216](https://arxiv.org/abs/1204.6216) (section 3.2.4) | paper, read |
| Static filters need a bound on the input | M. Attene, *Indirect Predicates for Geometric Constructions*, Computer-Aided Design 126, 2020, [arXiv:2105.09772](https://arxiv.org/abs/2105.09772) (section 2.1) | paper, read |
| Coordinates on an integer lattice of fixed size (snap rounding, exact computation) | O. Devillers, P. Guigue, *Inner and Outer Rounding of Boolean Operations on Lattice Polygonal Regions*, Computational Geometry 33, 2005, [arXiv:cs/0604059](https://arxiv.org/abs/cs/0604059) (section 1) | paper, read |
| Not opened (named in the brief or looked for): J. D. Hobby, *Practical segment intersection with finite precision output*, Computational Geometry 13(4), 1999; N. J. Higham, *Accuracy and Stability of Numerical Algorithms*, 2nd ed., SIAM 2002; IEEE 754 (`scaleB`, `logB`); the manuals of CGAL, Boost.Geometry and Clipper2 (hosts not reachable from the session) | -- | not used as evidence |

## Forks of geometry3Sharp

| Fork | Taken over |
|---|---|
| [Digital-Production-Aachen/DAPComputationalGeometry](https://github.com/Digital-Production-Aachen/DAPComputationalGeometry) (Boost-1.0), delta `8f185f1`..`158507b` | Nothing: audited 2026-11-01, no bug fix applies to this code ([audit result](https://github.com/HarmenGrosseDeters/geometry3Sharp/blob/f30fc4b172493fbbe0a9ee4e6cbbd556a96aa0eb/docs/design/DAP_BUGFIX_AUDIT.md#audit-result-2026-11-01)). A later port of one of its features is listed here with the DAP commit and file |

## Targeted Mesh Regression Benchmark

[`benchmarks/TargetedMeshRegression`](../../benchmarks/TargetedMeshRegression/README.md) constructs procedural meshes and runs runtime-only ABC inputs (GitHub-hosted runners only) through the production CLI. It uses the published solid-angle formula for occupancy probes and independently computes axis-aligned Boolean references.

| Source | Use and attribution |
|---|---|
| [Van Oosterom and Strackee, 1983](https://doi.org/10.1109/TBME.1983.325207) | Solid angle of a plane triangle for occupancy samples. |
| [ABC, Koch et al., CVPR 2019](https://doi.org/10.1109/CVPR.2019.00983), [per-file STEP mirror](https://concept-collection.github.io/abc-step-1000/) | Six STEP solids fetched on GitHub-hosted runners. The model copyright remains with the original creators. Only scalar/result rows leave the job. CadQuery and Open Cascade are external numerical references. |

## File writers & 3MF import benchmark (`benchmarks/FileWritersAnd3mfImport`, `#3423`)

Independent local verification tools and runtime-fetched datasets only; no library dependency is added, no external code is read or ported, and no mesh or `.3mf` files are committed.

| Source | License and use |
|---|---|
| `trimesh` 5.2.6 (https://github.com/mikedh/trimesh) | MIT; independent Python mesh reader for all 9 written formats (`process=False`, `float64`) and fallback 3MF reader |
| `lib3mf` 2.5.0 (https://github.com/3MFConsortium/lib3mf) | BSD-2-Clause; independent 3MF Core Specification reference reader and written-`.3mf` conformance check |
| `numpy` 2.5.5, `scipy` 1.18.1, `lxml` 6.2.1, `networkx` 3.7 | BSD-3-Clause; local Python judge runtime dependencies |
| Thingi10K (`Thingi10K/Thingi10K` on Hugging Face) | Individual per-model licenses; fetched locally at runtime via `benchmarks/BooleanComparison/data/thingi_pairs.py`, only dataset IDs recorded |
| Pinned public `.3mf` repositories listed in `run_group_a.py` (`THREEMF_GITHUB_SOURCES`, `THREEMF_HF_SOURCES`) | BSD-2-Clause (`3MFConsortium/3mf-samples`, `3MFConsortium/lib3mf`, `HPInc/go3mf`, `sscargal/lib3mf-rs`), MIT (`SamiSalah221/3mf-to-glb`, `sevagjb/PrintView3D`, `DVOpenLabs/snapmaker-studio`, `mrdoob/three.js`, `mikedh/trimesh`, `bdlucas1/diff3d`, `cavoco/Preview3MF`, `akshaymaloo/filament`), and CC-BY-4.0 (`luotao969/ai3dmesh-3d-printable-stl-3mf-samples`); fetched locally at runtime from pinned commit SHAs, nothing committed |

## 3MF manufacturing extensions (`io/ThreeMFExtensions.cs`, `io/BeamLattice3.cs`)

Implemented directly from the public 3MF Consortium specifications; no third-party code is copied or ported.

| Specification | URL and use |
|---|---|
| 3MF Core Specification (including `basematerials`) | https://github.com/3MFConsortium/spec_core — core package layout, `<basematerials>`, `pid`/`pindex`/`p1`/`p2`/`p3` rules |
| 3MF Materials and Properties Extension | https://github.com/3MFConsortium/spec_materials — `<m:colorgroup>` and `<m:color>` `#RRGGBB[AA]` hex color semantics |
| 3MF Triangle Sets Extension | https://github.com/3MFConsortium/spec_triangle_sets — `<t:trianglesets>`, `<t:triangleset>`, `<t:ref>`, and inclusive `<t:refrange>` |
| 3MF Beam Lattice Extension | https://github.com/3MFConsortium/spec_beam_lattice — `<b:beamlattice>`, `<b:beams>`, `<b:beam>`, and `hemisphere`/`sphere`/`butt` cap modes |

## .NET 11 compatibility

- Microsoft, [.NET 11 Decimal and BigInteger floating-point conversion changes](https://learn.microsoft.com/en-us/dotnet/core/compatibility/core-libraries/11/decimal-biginteger-floating-point-conversions) and [.NET 11 Math.Round with digits changes](https://learn.microsoft.com/en-us/dotnet/core/compatibility/core-libraries/11/math-round-digits): runtime behavior investigated in [DOTNET11_COMPATIBILITY_2026-12.md](https://github.com/HarmenGrosseDeters/geometry3Sharp/blob/f30fc4b172493fbbe0a9ee4e6cbbd556a96aa0eb/docs/research/DOTNET11_COMPATIBILITY_2026-12.md).
