# Putting broken pieces back together (experiment, #3598)

Outside the supported set; no library API. `SolidFracture` breaks a solid, each piece is remeshed on its own, worn,
noised and put into a random pose (`Degrade.cs`), and a matcher that gets only the triangle meshes (`Faces.cs`,
`Matcher.cs`) tries to put them together. `Program.cs` scores the result against the truth.

```
dotnet run -c Release -- pillar blob --levels L0,L1,L2     # also: cube8, a+b (mixed bag), a mesh file
```

Method: nearly flat patches of a lightly smoothed piece are candidate break faces. Their outline is taken where the
surface behind them, extended, meets the face plane, so that worn edges move it less. Pairs are fitted by outline, scored
also by how the outer surface continues across the rim, and joined greedily without overlap. A single face fit counts
only if it is very close or continues the surface; a fit that another one nearly equals is reported ambiguous.

Settings were tuned on `pillar` and `blob` (seeds 1 to 3) and frozen before any real model was loaded.
