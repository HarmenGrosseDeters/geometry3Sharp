// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using g3;
using gs;

namespace g3.Examples
{
    /// <summary>
    /// Builds a 2D sidescroller terrain silhouette from a closed centripetal Catmull-Rom spline
    /// (<see cref="CatmullRomCurve2"/>), rounds a ledge polygon with <see cref="PolygonFillet2d"/>,
    /// generates normal-classified edge trim ribbons (<see cref="PolygonEdgeRibbon2d"/>), and builds
    /// an opaque core plus feathered alpha skirt (<see cref="FeatheredSkirt2d"/>).
    /// </summary>
    public static class SidescrollerRibbonsExample
    {
        /// <summary> Outputs of the sidescroller 2D geometry pipeline. </summary>
        public sealed class Output
        {
            public Polygon2d SplineIsland;
            public Polygon2d FilletedLedge;
            public int FilletedClampedCorners;
            public DMesh3 EdgeRibbons;
            public int EdgeRunCount;
            public DMesh3 CoreAndSkirt;
            public int CoreTriangles;
            public int SkirtTriangles;
        }

        /// <summary> Runs the full 2D spline, fillet, edge-ribbon, and feathered-skirt pipeline. </summary>
        public static Output Run()
        {
            // 1. Closed centripetal Catmull-Rom spline for an organic floating island silhouette (CCW).
            var controlPts = new[] {
                new Vector2d(0.0, 0.0),
                new Vector2d(4.0, -0.6),
                new Vector2d(8.0, 0.1),
                new Vector2d(7.5, 2.5),
                new Vector2d(4.0, 2.8),
                new Vector2d(0.5, 2.4)
            };
            var curve = new CatmullRomCurve2(controlPts, closed: true, type: CatmullRomType.Centripetal);
            Polygon2d splineIsland = curve.ToPolygon2dAdaptive(maxChordError: 0.02, maxAngleDegrees: 10.0);

            // 2. Corner filleting on a stepped rock ledge with a small cave hole.
            var ledgeOuter = new Polygon2d(new[] {
                new Vector2d(0, 0), new Vector2d(10, 0), new Vector2d(10, 3),
                new Vector2d(6, 3), new Vector2d(6, 5), new Vector2d(0, 5)
            });
            var ledgeHole = new Polygon2d(new[] {
                new Vector2d(2, 1), new Vector2d(2, 2.5), new Vector2d(4.5, 2.5), new Vector2d(4.5, 1)
            });
            var gp = new GeneralPolygon2d(ledgeOuter);
            gp.AddHole(ledgeHole);

            var fillet = new PolygonFillet2d {
                InputGeneralPolygon = gp,
                Radius = 0.6,
                ArcSegments = 6
            };
            if (!fillet.Compute())
                throw new InvalidOperationException("PolygonFillet2d failed: " + fillet.Error);

            // 3. Normal-classified edge trim ribbons (Top = 1, Side = 2, Bottom = 3) around the filleted ledge.
            var ribbon = new PolygonEdgeRibbon2d {
                GeneralPolygon = fillet.ResultGeneralPolygon,
                OuterWidth = 0.2,
                InnerWidth = 0.2,
                TopMinNormalY = 0.5,
                BottomMaxNormalY = -0.5
            };
            if (!ribbon.Compute())
                throw new InvalidOperationException("PolygonEdgeRibbon2d failed: " + ribbon.Error);

            // 4. Opaque triangulated core (group 0) + alpha-feathered outward skirt (group 1).
            var skirt = FeatheredSkirt2d.BuildOpaqueCoreAndSkirt(
                fillet.ResultGeneralPolygon,
                featherWidth: 0.25,
                coreMaxEdgeLength: 1.5);
            if (skirt.Status != RibbonStatus.Success)
                throw new InvalidOperationException("FeatheredSkirt2d failed: " + skirt.Error);

            return new Output {
                SplineIsland = splineIsland,
                FilletedLedge = fillet.ResultGeneralPolygon.Outer,
                FilletedClampedCorners = fillet.ClampedCornerCount,
                EdgeRibbons = ribbon.Result,
                EdgeRunCount = ribbon.RunCount,
                CoreAndSkirt = skirt.Result,
                CoreTriangles = skirt.CoreTriangleCount,
                SkirtTriangles = skirt.SkirtTriangleCount
            };
        }
    }
}
