using g3;

namespace g3.Examples
{
    /// <summary>
    /// What a guard sees in a room with a pillar: constrained Delaunay mesh of the room, then <see cref="Visibility2d"/>.
    /// </summary>
    public static class Visibility2dExample
    {
        /// <summary> A 10 x 10 room with a square pillar in the middle, seen from a point left of it. </summary>
        public static Visibility2dResult GuardBehindPillar()
        {
            var input = new ConstrainedMesh2Input();
            input.Points.AddRange(new[] {
                new Vector2d(0, 0), new Vector2d(10, 0), new Vector2d(10, 10), new Vector2d(0, 10),
                new Vector2d(4, 4), new Vector2d(6, 4), new Vector2d(6, 6), new Vector2d(4, 6) });
            input.Rings.Add(new Mesh2Ring(new[] { 0, 1, 2, 3 }));
            input.Rings.Add(new Mesh2Ring(new[] { 4, 5, 6, 7 }, hole: true));
            ConstrainedMesh2 room = new ConstrainedDelaunayMesh2().Compute(input).Mesh;
            return new Visibility2d(room).Compute(new Vector2d(2, 5));
        }
    }
}
