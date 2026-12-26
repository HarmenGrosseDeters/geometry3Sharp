using System;
using System.Collections.Generic;
using g3;
using gs;

namespace g3.Examples
{
    /// <summary>
    /// Builds a height-field TIN directly from scattered (x, y, z) points with a guaranteed vertical height error
    /// against one representative height per unique (x, y) position, without snapping points to a grid first.
    /// </summary>
    public static class TerrainScatteredTINExample
    {
        /// <summary>
        /// Triangulates scattered points on a procedural benched slope (UTM 32N coordinates) with <paramref name="maxError"/>.
        /// Set <paramref name="maxVertices"/> on noisy unfiltered scans to cap output size, and check
        /// <see cref="TerrainScatteredTIN.RawMaxErrorMet"/> when exact (x, y) duplicates may have different heights.
        /// </summary>
        public static TerrainScatteredTIN Run(double maxError = 0.2, int maxVertices = int.MaxValue)
        {
            var rng = new Random(42);
            var points = new List<Vector3d>();
            double e0 = 324000.0, n0 = 5642000.0;
            for (int j = 0; j <= 40; ++j) {
                for (int i = 0; i <= 40; ++i) {
                    double x = i * 2.0 + (rng.NextDouble() - 0.5) * 0.4;
                    double y = j * 2.0 + (rng.NextDouble() - 0.5) * 0.4;
                    // Smooth ground with a sharp 4 m step bench.
                    double z = 100.0 + 0.02 * x + (x > 40.0 ? 4.0 : 0.0) + (rng.NextDouble() - 0.5) * 0.04;
                    points.Add(new Vector3d(e0 + x, n0 + y, z));
                }
            }

            var tin = new TerrainScatteredTIN(points) {
                MaxError = maxError,
                MaxVertices = maxVertices,
                DuplicateMode = DuplicateHeightMode.Mean
            };
            tin.Compute();
            return tin;
        }
    }
}
