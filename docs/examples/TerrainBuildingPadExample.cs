using System;
using g3;
using gs;

namespace g3.Examples
{
    /// <summary>
    /// Balanced building pad grading (experimental G3EXP008) on a regular <see cref="HeightGrid"/>.
    /// </summary>
    public static class TerrainBuildingPadExample
    {
        /// <summary>
        /// Solves for the level pad elevation where bank cut (scaled by <paramref name="swellFactor"/>) balances
        /// placed fill on a sloped synthetic terrain, returning the solved pad solver without mutating the input grid.
        /// </summary>
#pragma warning disable G3EXP008
        public static TerrainBuildingPad SolveBalancedPad(double swellFactor = 1.0)
        {
            int n = 61;
            var z = new double[n * n];
            for (int j = 0; j < n; ++j)
                for (int i = 0; i < n; ++i)
                    z[i + n * j] = 0.2 * (i - 30.0);

            var grid = new HeightGrid(z, n, n, x0: 0, y0: 0, cellSize: 1.0);
            var padPoly = new Polygon2d(new[] {
                new Vector2d(22, 22),
                new Vector2d(38, 22),
                new Vector2d(38, 38),
                new Vector2d(22, 38)
            });

            var pad = new TerrainBuildingPad {
                Grid = grid,
                Polygon = padPoly,
                CutSlope = SlopeSpec.Ratio(1.0),
                FillSlope = SlopeSpec.Ratio(1.0),
                SwellFactor = swellFactor
            };
            pad.Compute();
            return pad;
        }
#pragma warning restore G3EXP008
    }
}
