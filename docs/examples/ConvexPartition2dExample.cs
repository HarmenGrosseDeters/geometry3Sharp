using g3;

namespace g3.Examples
{
    /// <summary>
    /// Convex partition of a polygon with a hole (Hertel-Mehlhorn on the constrained Delaunay triangulation): pieces for
    /// 2D physics after a cut.
    /// </summary>
    public static class ConvexPartition2dExample
    {
        /// <summary> An L shaped room with a square pillar, split into convex pieces. </summary>
        public static ConvexPartition2dResult RoomWithPillar()
        {
            var room = new GeneralPolygon2d(new Polygon2d(new[] {
                new Vector2d(0, 0), new Vector2d(16, 0), new Vector2d(16, 8), new Vector2d(8, 8), new Vector2d(8, 16), new Vector2d(0, 16) }));
            var pillar = new Polygon2d(new[] {
                new Vector2d(2, 2), new Vector2d(2, 5), new Vector2d(5, 5), new Vector2d(5, 2) }); // clockwise: a hole
            room.AddHole(pillar, false, false);
            return ConvexPartition2d.HertelMehlhorn(room);
        }
    }
}
