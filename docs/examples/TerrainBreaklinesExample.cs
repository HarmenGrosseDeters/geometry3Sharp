using System;
using System.Collections.Generic;
using g3;
using gs;

namespace g3.Examples
{
    /// <summary>
    /// Triangulates scattered points of a bench together with its surveyed crest and toe, a site outline and a hole
    /// (<see cref="TerrainScatteredTIN.Breaklines"/>, <see cref="TerrainScatteredTIN.Outline"/>, <see cref="TerrainScatteredTIN.Holes"/>).
    /// </summary>
    public static class TerrainBreaklinesExample
    {
        /// <summary>
        /// Points 2 m apart on two levels, 4 m of height between them on 3 m in plan. The points miss the crest and the toe; as lines
        /// both become edges. <paramref name="lineOffset"/> raises the lines, as a survey with a wrong height would.
        /// </summary>
        public static TerrainScatteredTIN Run(double lineOffset = 0)
        {
            const double E = 324000, N = 5642000;
            double Height(double x) => 100 + 4 * Math.Max(0, Math.Min(1, (x - 40) / 3));

            var rng = new Random(42);
            var points = new List<Vector3d>();
            for (int i = 0; i <= 40; ++i)
                for (int j = 0; j <= 40; ++j) {
                    double x = 2 * i + 0.4 * (rng.NextDouble() - 0.5), y = 2 * j + 0.4 * (rng.NextDouble() - 0.5);
                    points.Add(new Vector3d(E + x, N + y, Height(x)));
                }

            TerrainBreakline Line(double x) => new TerrainBreakline(
                new[] { new Vector3d(E + x, N + 5, Height(x) + lineOffset), new Vector3d(E + x, N + 75, Height(x) + lineOffset) },
                TerrainBreaklineHeights.FromInput);

            var tin = new TerrainScatteredTIN(points) {
                MaxError = 0.2,
                Breaklines = new[] { Line(40), Line(43) },
                Outline = new[] { new Vector2d(E + 5, N + 5), new Vector2d(E + 75, N + 5), new Vector2d(E + 75, N + 75), new Vector2d(E + 5, N + 75) },
                Holes = new[] { new[] { new Vector2d(E + 10, N + 10), new Vector2d(E + 20, N + 10), new Vector2d(E + 20, N + 25) } }
            };
            if (!tin.Compute())
                throw new InvalidOperationException(tin.Status + ": " + tin.Message);   // eg ContradictingLines, see ContradictingPlaces
            // The bound says how the surface fits the points. Whether the lines fit them is a question of its own: LinesAgree,
            // LineHeightGap (per line), Conflicts and StepTriangles.
            return tin;
        }
    }
}
