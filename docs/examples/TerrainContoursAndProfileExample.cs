using System;
using System.Collections.Generic;
using g3;
using gs;

namespace g3.Examples
{
    /// <summary>
    /// Extracts unsmoothed contour lines (<see cref="TerrainContours"/>) and a piecewise-linear height
    /// profile (<see cref="TerrainProfile"/>) on a procedural terrain TIN with a conical hill and an interior hole.
    /// </summary>
    public static class TerrainContoursAndProfileExample
    {
        /// <summary>Builds a 17x17 TIN of a 10 m conical hill over [0, 16]^2 with a central-offside square hole.</summary>
        public static DMesh3 BuildHillWithHole()
        {
            int nx = 17, ny = 17;
            var grid = new HeightGrid(new double[nx * ny], nx, ny, 0.0, 0.0, 1.0);
            for (int j = 0; j < ny; ++j)
                for (int i = 0; i < nx; ++i) {
                    if (i >= 12 && i <= 13 && j >= 7 && j <= 9) {
                        grid[i, j] = double.NaN;
                        continue;
                    }
                    double r = Math.Sqrt((i - 6.0) * (i - 6.0) + (j - 8.0) * (j - 8.0));
                    double h = 10.0 - r;
                    grid[i, j] = h > 0.0 ? h : 0.0;
                }
            return grid.BuildMesh();
        }

        /// <summary>
        /// Runs <see cref="TerrainContours"/> at 2 m intervals and <see cref="TerrainProfile"/> along a straight
        /// section across the peak and through the hole.
        /// </summary>
        public static void Run(out TerrainContours contours, out TerrainProfile profile)
        {
            DMesh3 tin = BuildHillWithHole();

            contours = new TerrainContours(tin) {
                Interval = 2.0,
                Base = 0.0,
                UpAxis = TerrainUpAxis.Z
            };
            contours.Compute();

            profile = new TerrainProfile(tin) {
                Path = new List<Vector2d> {
                    new Vector2d(0.0, 8.0),
                    new Vector2d(16.0, 8.0)
                },
                UpAxis = TerrainUpAxis.Z
            };
            profile.Compute();
        }
    }
}
