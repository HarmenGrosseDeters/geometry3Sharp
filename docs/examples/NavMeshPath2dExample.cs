using g3;

namespace g3.Examples
{
    /// <summary>
    /// A shortest walking path inside a room with a pillar: constrained Delaunay mesh of the walkable area, then
    /// <see cref="NavMeshPath2d"/> (triangle corridor and funnel).
    /// </summary>
    public static class NavMeshPath2dExample
    {
        /// <summary> From one corner of a 20 x 20 room around a 10 x 10 pillar to the opposite corner. </summary>
        public static NavPathResult AroundThePillar()
        {
            var input = new ConstrainedMesh2Input();
            input.Points.AddRange(new[] {
                new Vector2d(0, 0), new Vector2d(20, 0), new Vector2d(20, 20), new Vector2d(0, 20),
                new Vector2d(5, 5), new Vector2d(15, 5), new Vector2d(15, 15), new Vector2d(5, 15) });
            input.Rings.Add(new Mesh2Ring(new[] { 0, 1, 2, 3 }));
            input.Rings.Add(new Mesh2Ring(new[] { 4, 5, 6, 7 }, hole: true));
            ConstrainedMesh2 walkable = new ConstrainedDelaunayMesh2().Compute(input).Mesh;
            return new NavMeshPath2d(walkable).Find(new Vector2d(1, 1), new Vector2d(19, 19));
        }
    }
}
