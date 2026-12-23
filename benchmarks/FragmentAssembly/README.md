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

## Result: stopped (2026-12-23)

The kill rule of #3598 fired. 10 random closed Thingi10K models, L1: 8 of 104 pieces placed rightly, 6 of 14 claims
wrong (registered: at least 50 % placed, at most 10 % wrong). The made-up `pillar` places 10 of 10 there.

Cause: most contacts between pieces of these models are thin strips; 101 of 137 contacts above 2 % of a piece are
narrower than 4 edges of the degraded mesh, and both faces were found for 8 of them (28 of 36 wider ones). Remeshing 3 times
finer (`--set EdgeLength=0.005`, tried after the freeze) finds both faces for 88 of 137 and places 46 to 50 % at L1
with 10 to 17 % of claims wrong (two breaks, `--set CongruentRule=false`): still over the limit for wrong claims.
The rows are on #3598.
