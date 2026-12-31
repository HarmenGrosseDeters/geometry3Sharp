# geometry3Sharp.Clipper2

Robust 2D polygon booleans, offsets, Minkowski sums, and simplification for the polygon types of [geometry3Sharp](https://github.com/HarmenGrosseDeters/geometry3Sharp) (`Polygon2d`, `GeneralPolygon2d` with holes, `PolyLine2d`), built on vendored [Clipper2](https://github.com/AngusJohnson/Clipper2) (Boost Software License 1.0). Typical uses: terrain and GIS footprints, offsetting break lines and slope boundaries, and slicing contours.

```csharp
using g3;
using g3.Clipper2;

Clipper2Result merged = Clipper2Polygons.Union(footprints);          // also Intersection, Difference, Xor
Clipper2Result zone = Clipper2Polygons.Offset(merged.Polygons, 3.0,
    new Clipper2Options { JoinType = JoinType.Miter });
Clipper2Result free = Clipper2Polygons.Difference(new[] { parcel }, zone.Polygons);
if (!free.Ok)
    Console.WriteLine(free.Status + ": " + free.Error);
```

## Results & Error Handling

- Every operation returns a `Clipper2Result` with `Status` (`Success`, `InvalidInput`, `InvalidParameter`, `Failed`), `Error`, `Polygons` (counterclockwise outer rings, clockwise holes, islands in holes as separate polygons), `PolyLines` (clipped or simplified polylines), and the `Frame` used.
- Bad inputs never throw; check `result.Ok` or `result.Status`.
- All operations are single-threaded and deterministic.

## Parallax Layer Blending (`ParallaxLayerBlender2d`)

- `ComputeVisibleRegions(layersFrontToBack, skirtOverlapMargin, options)` subtracts accumulated foreground layer unions from subsequent layers on one shared `ClipperFrame` to eliminate hidden overdraw, optionally insetting occluders by `skirtOverlapMargin` to leave a seam-free overlap skirt.
- `ComputeTransitionMask(frontLayer, backLayer, transitionWidth, meshEdgeLength, options)` computes the overlap region (optionally expanding `frontLayer` by `transitionWidth / 2`) and returns an XY `DMesh3` whose grayscale `VertexColors` ramp from `0` (back-exposed boundary) to `1` (front-exposed boundary) as `d_back / (d_front + d_back)`.

## Precision, Frames & UTM Coordinates

- **Automatic frame (`ClipperFrame`):** each call maps inputs to an integer grid centered at their bounds center with a power-of-two scale (`PrecisionBits = 40` by default, giving ~`1e-12 * extent` spacing).
- **UTM / large-coordinate clamp:** the grid is never finer than world-coordinate `double` spacing: `max(2^(e - PrecisionBits), 2^(E - 53))` (for half-extent + margin `<= 2^e` and largest coordinate `< 2^E`). Beyond ~`8192 * extent` from the origin (e.g., a 2 m design at UTM coordinates, ~1 nm grid), result vertices map back to exact grid points without sub-ULP slivers.
- **Scale invariance & fixed grids:** power-of-two input scaling produces bit-identical scaled results. Pass `Clipper2Options.Frame` to use a fixed grid (e.g., `Scale = 1000` for mm on meter coordinates).
- **Rounding & precision limits:** features narrower than ~1–2 integer grid units can vanish under fixed-grid rounding (adjustable via `Clipper2Options.PrecisionBits`, e.g., `30`). Exact 192-bit area, slope, and intersection arithmetic with planar post-repair avoids the earlier `#955` double-cancellation zero-area rings (see [CLIPPER2_PRECISION_ANALYSIS_2026-11.md](https://github.com/HarmenGrosseDeters/geometry3Sharp/blob/f30fc4b172493fbbe0a9ee4e6cbbd556a96aa0eb/docs/research/CLIPPER2_PRECISION_ANALYSIS_2026-11.md) for the historical diagnosis).

## Vendored Engine & Dependencies

`AngusJohnson/Clipper2` was archived on 2026-10-28 (C++ development continues at [PolyClipping/Clipper2](https://github.com/PolyClipping/Clipper2)). To stay independent of the frozen C# NuGet package and carry targeted robustness fixes (hole-touching-outer-ring cleanup, nested-hole recovery, C++ intersection-rounding ports, and order-independent `EndType.Joined` polyline offsets), `geometry3Sharp.Clipper2` vendors the Clipper2 2.0.0 C# sources internally (`Clipper2Lib/`) and depends only on `geometry3Sharp.Robust`, the package of this fork.

## Breaking Changes in 2.0

- `ClipType`, `FillRule`, `JoinType`, and `EndType` now live in `g3.Clipper2` (matching Clipper2's names and values) instead of `Clipper2Lib`. Remove `using Clipper2Lib;` and recompile (or replace `Clipper2Lib.JoinType.Miter` with `JoinType.Miter` / `g3.Clipper2.JoinType.Miter`).
- This package no longer pulls in the `Clipper2` NuGet package. Add an explicit `PackageReference` to `Clipper2` if you call `Clipper2Lib` directly, and alias or qualify shared enum names (`using FillRule = g3.Clipper2.FillRule;`) to avoid `CS0104`.
- `ClipperFrame` no longer exposes Clipper2 integer conversion helpers (`ToPoint64`, `ToPoint64Displacement`, `ToVector2d(Point64)`, `ToPath64`, `ToPaths64`, `ToPolygon2d(Path64)`, `ToPolyLine2d(Path64)`, `ToGeneralPolygons(PolyTree64)`). `Origin`, `Scale`, `Resolution`, constructors, `ForBounds`, and constants remain public.

## 2D Irregular Polygon Nesting (`Nesting2d`)

`Nesting2d` deterministically packs irregular `GeneralPolygon2d` parts (including concave outlines and holes) onto rectangular sheets (`Nesting2dOptions`: `SheetWidth`, `SheetHeight`, `Margin`, `PartSpacing`, `RotationStepDegrees`, `MaxSheets`, `MaxCandidatesPerOrientation`, `MaxPlacementAttempts`, `Cancel`).

- Input parts are centered at their local bounding-box minimum, cleaned via `Clipper2Polygons.Union` (empty or multi-region splits fail with `InvalidInput`), snapped onto the sheet's shared `ClipperFrame` grid, sorted by descending net area (then bounding-box area, then original index), and packed via bottom-left-fill over vertex-alignment candidates.
- All clearance offsets (`PartSpacing / 2`; sub-grid positive spacing is conservatively rounded up to one grid unit per part) and overlap checks execute on the shared `ClipperFrame` per sheet, guaranteeing zero pairwise overlap for returned `PlacedPolygon`s and every placed vertex inside `[Margin, SheetWidth - Margin] × [Margin, SheetHeight - Margin]`.
- Unplaceable or oversized parts are reported in `UnplacedPartIndices` (`Nesting2dStatus.PartialPlacement`). Power-of-two scaling produces bit-identical scaled placements. `Nesting2d`'s own rotation trigonometry (`CosSinDegrees`) is libm-free; vendored `ClipperOffset` (used when `PartSpacing > 0`) calls `System.Math` transcendentals/`Pow`.

## Further Reading

- [2D Polygon Booleans & Offsets guide](https://github.com/HarmenGrosseDeters/geometry3Sharp/blob/master/docs/guides/meshing-2d-and-tet.md#2d-polygon-booleans--offsets-geometry3sharpclipper2) and [Operations Index](https://github.com/HarmenGrosseDeters/geometry3Sharp/blob/master/docs/OPERATIONS.md#2d-polygon-booleans-and-offsets-optional-package).
- [Clipper2 Precision & Fuzz-Campaign Analysis](https://github.com/HarmenGrosseDeters/geometry3Sharp/blob/f30fc4b172493fbbe0a9ee4e6cbbd556a96aa0eb/docs/research/CLIPPER2_PRECISION_ANALYSIS_2026-11.md) (`#756`, `#949`, `#955`).
