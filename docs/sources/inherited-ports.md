# Ported Code Named in Source Comments

Ports that came with upstream geometry3Sharp 1.0.324, found on 2026-12-22 by a search of the library sources for "ported",
"adapted", "based on", URLs, copyright and licence texts and names of known libraries, over all compiled files. New ports are recorded in the domain catalogs.

## Notice in the package and in the source file

The notices are in [THIRD-PARTY-NOTICES.txt](../../THIRD-PARTY-NOTICES.txt), which the package ships.

| Code | Source | Licence |
|---|---|---|
| `solvers/FastQuaternionSVD.cs` | quatSVD, https://github.com/benjones/quatSVD | MIT, Copyright 2017 Ben Jones (header of `quatSVD.hpp`) |
| `core/IndexPriorityQueue.cs`, `core/DynamicPriorityQueue.cs` (design) | https://github.com/BlueRaja/High-Speed-Priority-Queue-for-C-Sharp | MIT, Copyright (c) 2013 Daniel Pflughoeft |
| `MathUtil.IsLeft`, `Polygon2d.Contains`, `simplifyDP` in `PolySimplification2` (used by `Polygon2d` and `PolyLine2d`) | softSurfer / geomalgorithms.com | free use if the copyright notice stays with the code |
| `approximation/BiArcFit2.cs` | https://www.ryanjuckett.com/biarc-interpolation/ | zlib text, Copyright (c) 2014 Ryan Juckett; altered versions must be marked |

## Under the Boost licence like the library

| Code | Source | Note |
|---|---|---|
| `distance/`, `intersection/`, `containment/`, `math/Query2*.cs`, `math/PrimalQuery2d.cs`, `comp_geom/ConvexHull2.cs`, parts of `curve/`, `solvers/` and `queries/` | WildMagic 5 and GTEngine, David Eberly, https://www.geometrictools.com | Boost 1.0; each file names its origin |
| `implicit/CachingMeshSDF.cs`, `spatial/MeshSignedDistanceGrid.cs` | SDFGen, https://github.com/christopherbatty/SDFGen | port under Boost with the author's permission (stated in the files); the repository itself is MIT, Copyright (c) 2015 Christopher Batty |

## Formulas, no licence notice needed

| Code | Source |
|---|---|
| `comp_geom/SphericalFibonacciPointSet.cs` | B. Keinert et al., *Spherical Fibonacci Mapping*, ACM TOG 2015 (the listing in the paper) |
| `Vector3d.MakePerpVectors` | T. Duff et al., *Building an Orthonormal Basis, Revisited*, JCGT 2017 |
| `EllipseArc2d.SampleT` | the polar form of an ellipse, as used in netDxf (MIT today, https://github.com/haplokuon/netDxf) |
| `edgeTable` and `triTable` of `MarchingCubes` (also used by `MarchingCubesPro`) | P. Bourke, [Polygonising a scalar field](https://paulbourke.net/geometry/polygonise/), tables by C. G. Bloyd (`marchingsource.cpp`: "This code is public domain") |

## Replaced on 2026-12-22

The terms of these pieces were unclear or not compatible, so they were written again or removed (owner's decision).

| Code | Was | Now |
|---|---|---|
| `MeshICP.update_transformation` | ported from `ICP.h` of Sparse ICP (MPL-2.0) | `mesh_ops/RigidAlignment.cs`, written from B. K. P. Horn, *Closed-form solution of absolute orientation using unit quaternions*, JOSA A 4(4), 1987, by an author who had seen neither the old method nor Sparse ICP |
| `MeshRepairMetrics.erfc` | the fit of *Numerical Recipes*, 6.2 | the series 7.1.6 and the continued fraction 7.1.14 of M. Abramowitz and I. A. Stegun, *Handbook of Mathematical Functions* |
| `gParallel.for_each` | Microsoft download 19222, *Patterns for Parallel Programming*, no terms found | removed; Unity builds for .NET 2.0, its only callers, run serially |
