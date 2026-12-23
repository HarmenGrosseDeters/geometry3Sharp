using g3;

namespace g3.Examples
{
    /// <summary>
    /// Exact 2D straight skeleton (<see cref="StraightSkeleton2d"/>) and closed 3D roof / flat-top bevel generation
    /// (<see cref="PolygonRoofGenerator"/>) for a polygon with a courtyard hole.
    /// </summary>
    public static class StraightSkeletonExample
    {
        /// <summary> Summary returned by <see cref="CourtyardRoofAndBevel"/>. </summary>
        public sealed class Output
        {
            public GeneralPolygon2d Footprint;
            public StraightSkeleton2dResult Skeleton;
            public PolygonRoofResult FullRoof;
            public PolygonRoofResult Bevel;
        }

        /// <summary>
        /// Builds an L-shaped footprint with an interior courtyard hole, computes its exact straight skeleton, and
        /// generates both a full hipped roof and a beveled roof with a flat top.
        /// </summary>
        public static Output CourtyardRoofAndBevel()
        {
            var outer = new Polygon2d(new[] {
                new Vector2d(0, 0), new Vector2d(16, 0), new Vector2d(16, 8),
                new Vector2d(8, 8), new Vector2d(8, 16), new Vector2d(0, 16)
            });
            var courtyard = new Polygon2d(new[] {
                new Vector2d(2, 2), new Vector2d(2, 5), new Vector2d(5, 5), new Vector2d(5, 2)
            }); // clockwise: hole
            var footprint = new GeneralPolygon2d(outer);
            footprint.AddHole(courtyard, bCheckContainment: true, bCheckOrientation: true);

            StraightSkeleton2dResult skeleton = StraightSkeleton2d.Compute(footprint);
            PolygonRoofResult fullRoof = PolygonRoofGenerator.GenerateFullRoof(footprint, slope: 1.0);
            PolygonRoofResult bevel = PolygonRoofGenerator.GenerateBevel(footprint, bevelWidth: 0.75, slope: 1.0);

            return new Output {
                Footprint = footprint,
                Skeleton = skeleton,
                FullRoof = fullRoof,
                Bevel = bevel
            };
        }
    }
}
