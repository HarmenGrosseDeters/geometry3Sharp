# PrintPrep Sources and Licenses

PrintPrep is developed clean-room from published papers, standards, and existing `geometry3Sharp` documentation. No GPL code (such as PrusaSlicer, Cura, CGAL, or GPL parts of TetWild) is read or used.

## Dependencies

- `geometry3Sharp` (Boost Software License 1.0): in-repo project `geometry3Sharp_netstandard.csproj`.
- `geometry3Sharp.Clipper2` (BSL-1.0 / MIT / BSD-2-Clause): in-repo project `addons/geometry3Sharp.Clipper2/geometry3Sharp.Clipper2.csproj`.
- `.NET 10 SDK` (MIT), `xUnit` (Apache-2.0), `Microsoft.NET.Test.Sdk` (MIT).

## Algorithms and Mathematical References (Oracles & Harness)

- **Exact dyadic signed volume of a closed triangle mesh:** standard divergence-theorem sum of signed tetrahedron volumes (`det(a, b, c) / 6`) evaluated in exact `System.Numerics.BigInteger` over IEEE-754 binary64 mantissas and exponents.
- **Exact rational arithmetic:** exact reduced integer numerator/denominator over `BigInteger` for independent plane-triangle intersection points and polygon shoelace areas.
- **Shrinking-ball medial axis wall thickness (invoked via `MeshWallThickness`):** Ma, Bai, Hu, and Kim, "3D medial axis point approximation using nearest neighbors and the normal field" (The Visual Computer, 2012); Dey and Zhao, "Approximate medial axis as a Voronoi subcomplex" (CAD, 2004).
- **Delta-debugging fixture minimization pattern:** Zeller and Hildebrandt, "Simplifying and isolating failure-inducing input" (IEEE TSE, 2002).
- **Thickening of thin walls (`ThinWallCorrection`):** displacement by local thickness after Cabiddu and Attene, "Epsilon-shapes: characterizing, detecting and thickening thin features in geometric models"
  (Computers & Graphics, 2017; arXiv 1704.08049, section 6). Own variant: the thickness is taken by rays per face, and a vertex takes the least-squares point of its faces.
  US 10061870 (thickening with medial axes of the slices of a simulated print) describes another method; no medial axis and no print simulation is used here.
- **Web models (never committed):** Objaverse 1.0 (Deitke et al., 2023; ODC-By), only objects under CC BY or CC0; the license stays with each object.
- **External corpus (local only, never committed):** Thingi10K (Zhou and Jacobson, 2016); individual model licenses stay with Thingi10K and no mesh files enter this repository.
