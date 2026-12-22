using g3;
using g3.Clipper2;

namespace g3.Examples
{
    /// <summary> Breaks a wall with a window into shards around impact points (<see cref="PolygonFracture2d"/>). </summary>
    public static class PolygonFracture2dExample
    {
        /// <summary> A 10 x 6 wall with a 2 x 2 window, broken at three points. </summary>
        public static Fracture2dResult BreakWall()
        {
            var wall = new GeneralPolygon2d(new Polygon2d(new[] {
                new Vector2d(0, 0), new Vector2d(10, 0), new Vector2d(10, 6), new Vector2d(0, 6) }));
            var window = new Polygon2d(new[] { new Vector2d(4, 2), new Vector2d(4, 4), new Vector2d(6, 4), new Vector2d(6, 2) });
            wall.AddHole(window, false, false);
            return PolygonFracture2d.Voronoi(wall, new[] { new Vector2d(2, 3), new Vector2d(5, 1), new Vector2d(8, 4) });
        }
    }
}
