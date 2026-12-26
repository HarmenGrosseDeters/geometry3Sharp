using System;
using g3;
using gs;

namespace g3.Examples
{
    /// <summary>
    /// Demonstrates 2D/2.5D painterly lighting and relief geometry: <see cref="PolygonGradient2d"/>,
    /// <see cref="SoftVisibility2d"/>, <see cref="DirectionalLightShafts2d"/>, and <see cref="PolygonReliefGenerator"/>.
    /// </summary>
    public static class SoftLightingAndReliefExample
    {
        /// <summary> Outputs produced by <see cref="Run"/>. </summary>
        public sealed class Output
        {
            public PolygonGradient2d Gradient;
            public DMesh3 ShadedGradientMesh;
            public SoftVisibility2dResult SoftVisibility;
            public DMesh3 LightMesh;
            public DirectionalLightShafts2d LightShafts;
            public DMesh3 ShaftMesh;
            public PolygonReliefGenerator Relief;
            public DMesh3 ReliefMesh;
        }

        /// <summary> Builds a courtyard depth/normal map, soft pillar shadows, angled canopy light shafts, and a watertight curved bevel relief. </summary>
        public static Output Run()
        {
            // 1. Interior depth & inward-normal gradient on a 4 x 4 square with a centered 1 x 1 hole
            var outer = new Polygon2d(new[] {
                new Vector2d(0, 0), new Vector2d(4, 0), new Vector2d(4, 4), new Vector2d(0, 4)
            });
            var hole = new Polygon2d(new[] {
                new Vector2d(1.5, 1.5), new Vector2d(1.5, 2.5), new Vector2d(2.5, 2.5), new Vector2d(2.5, 1.5)
            });
            var courtyard = new GeneralPolygon2d(outer);
            courtyard.AddHole(hole, bCheckContainment: true, bCheckOrientation: true);

            var gradient = new PolygonGradient2d {
                GeneralPolygon = courtyard,
                TargetEdgeLength = 0.75,
                UseStraightSkeletonMaxDepth = true
            };
            if (!gradient.Compute())
                throw new InvalidOperationException("PolygonGradient2d failed: " + gradient.Error);
            DMesh3 shadedMesh = gradient.ToShadedMesh2d(uvScale: 0.25);

            // 2. Soft area-light visibility around a pillar in a 10 x 10 room
            var roomInput = new ConstrainedMesh2Input();
            roomInput.Points.AddRange(new[] {
                new Vector2d(0, 0), new Vector2d(10, 0), new Vector2d(10, 10), new Vector2d(0, 10),
                new Vector2d(4, 4), new Vector2d(6, 4), new Vector2d(6, 6), new Vector2d(4, 6)
            });
            roomInput.Rings.Add(new Mesh2Ring(new[] { 0, 1, 2, 3 }));
            roomInput.Rings.Add(new Mesh2Ring(new[] { 4, 5, 6, 7 }, hole: true));
            ConstrainedMesh2 room = new ConstrainedDelaunayMesh2().Compute(roomInput).Mesh;
            SoftVisibility2dResult softVis = new SoftVisibility2d(room).Compute(new Vector2d(2, 5), lightRadius: 0.5);
            DMesh3 lightMesh = softVis.ToLightMesh2d();

            // 3. Angled canopy light shafts through a gap between two horizontal bars
            var shafts = new DirectionalLightShafts2d {
                Bounds = new AxisAlignedBox2d(0, 0, 10, 10),
                LightDirection = new Vector2d(0.25, -1.0),
                OccluderSegments = new[] {
                    new Segment2d(new Vector2d(0, 7), new Vector2d(4, 7)),
                    new Segment2d(new Vector2d(6, 7), new Vector2d(10, 7))
                }
            };
            if (!shafts.Compute())
                throw new InvalidOperationException("DirectionalLightShafts2d failed: " + shafts.Error);
            DMesh3 shaftMesh = shafts.ToShaftMesh2d();

            // 4. Watertight quarter-circle curved bevel relief mesh over the courtyard polygon
            var relief = new PolygonReliefGenerator {
                GeneralPolygon = courtyard,
                BevelWidth = 0.4,
                Height = 0.8,
                ProfileSteps = 4,
                Profile = ReliefBevelProfile.QuarterCircle,
                IncludeBackCap = true,
                UvScale = 0.5
            };
            if (!relief.Compute())
                throw new InvalidOperationException("PolygonReliefGenerator failed: " + relief.Error);

            return new Output {
                Gradient = gradient,
                ShadedGradientMesh = shadedMesh,
                SoftVisibility = softVis,
                LightMesh = lightMesh,
                LightShafts = shafts,
                ShaftMesh = shaftMesh,
                Relief = relief,
                ReliefMesh = relief.Result
            };
        }
    }
}
