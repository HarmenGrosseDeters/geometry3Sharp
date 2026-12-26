using g3;
using gs;

namespace g3.Examples
{
    /// <summary>
    /// Binds interior points of a concave L-shaped 2D sprite cage with Mean-Value or Harmonic weights
    /// and deforms them when the cage moves.
    /// </summary>
    public static class CageWeights2dExample
    {
        /// <summary> Computes cage weights and returns the deformed positions after shearing the cage. </summary>
        public static Vector2d[] BindAndDeform(CageWeightMethod method, out CageWeights2d solver)
        {
            var cage = new Polygon2d(new[] {
                new Vector2d(0.0, 0.0), new Vector2d(4.0, 0.0), new Vector2d(4.0, 1.5),
                new Vector2d(1.5, 1.5), new Vector2d(1.5, 4.0), new Vector2d(0.0, 4.0)
            });
            var points = new[] {
                new Vector2d(0.75, 0.75),
                new Vector2d(3.0, 0.75),
                new Vector2d(0.75, 3.0)
            };

            solver = new CageWeights2d {
                Cage = cage,
                Points = points,
                Method = method
            };
            if (!solver.Compute())
                return new Vector2d[0];

            var deformedCage = new Vector2d[cage.VertexCount];
            for (int i = 0; i < cage.VertexCount; ++i) {
                Vector2d v = cage[i];
                deformedCage[i] = new Vector2d(v.x + 0.25 * v.y, v.y);
            }
            return solver.Deform(deformedCage);
        }
    }
}
