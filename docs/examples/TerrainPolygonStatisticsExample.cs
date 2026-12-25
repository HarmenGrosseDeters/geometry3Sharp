using g3;
using gs;

namespace g3.Examples
{
    /// <summary> Areas, heights and integrals of two terrain surfaces inside a plan polygon with a hole (TerrainPolygonStatistics). </summary>
    public static class TerrainPolygonStatisticsExample
    {
        /// <summary>
        /// The difference between a flat ground at height 10 and a ramp over [0, 8] x [0, 8], inside a 6 x 6 square without a 2 x 2 hole.
        /// Positive parts are fill (the ramp above the ground), negative parts cut.
        /// </summary>
        public static PolygonHeightStatistics CutAndFill()
        {
            var ground = new HeightGrid(new double[] { 10, 10, 10, 10 }, 2, 2, 0, 0, 8).BuildMesh();
            var ramp = new HeightGrid(new double[] { 6, 14, 6, 14 }, 2, 2, 0, 0, 8).BuildMesh();

            var outline = new Polygon2d(new[] { new Vector2d(1, 1), new Vector2d(7, 1), new Vector2d(7, 7), new Vector2d(1, 7) });
            var hole = new Polygon2d(new[] { new Vector2d(3, 3), new Vector2d(5, 3), new Vector2d(5, 5), new Vector2d(3, 5) });
            var polygon = new GeneralPolygon2d(outline);
            polygon.AddHole(hole, false, false);

            var statistics = new TerrainPolygonStatistics(ground, ramp, new[] { polygon });
            statistics.Compute();
            return statistics.Results[0];      // area 32; difference x - 4 from -3 to 3; fill 26, cut 26
        }
    }
}
