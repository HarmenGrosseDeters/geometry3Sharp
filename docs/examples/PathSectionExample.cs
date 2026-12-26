using System;
using System.Collections.Generic;
using g3;
using gs;

namespace g3.Examples
{
    /// <summary>
    /// Cuts a mixed multi-mesh scene (a sloped terrain TIN, a closed solid box, and a sloped open sheet)
    /// with a two-segment vertical curtain using <see cref="PathSection"/>.
    /// </summary>
    public static class PathSectionExample
    {
        /// <summary>Builds a mixed terrain, solid box, and open sheet scene and sections all three along an L-shaped path.</summary>
        public static PathSection Run()
        {
            // 1. Sloped terrain TIN over [0, 10] x [-2, 6] with z = 0.2 * x + 0.1 * y.
            var grid = new HeightGrid(new double[11 * 9], 11, 9, 0.0, -2.0, 1.0);
            for (int j = 0; j < 9; ++j)
                for (int i = 0; i < 11; ++i)
                    grid[i, j] = 0.2 * i + 0.1 * (j - 2);
            DMesh3 terrain = grid.BuildMesh();

            // 2. Closed solid box spanning [3, 6] x [-1, 1] x [-1, 4] (extends above and below the terrain).
            var boxGen = new TrivialBox3Generator {
                Box = new Box3d(new Vector3d(4.5, 0.0, 1.5), new Vector3d(1.5, 1.0, 2.5))
            };
            DMesh3 solid = boxGen.Generate().MakeDMesh();

            // 3. Open sheet (roof canopy) over [6, 9] x [-1, 3] at z = 5 + 0.5 * y.
            var sheet = new DMesh3();
            int s0 = sheet.AppendVertex(new Vector3d(6.0, -1.0, 4.5));
            int s1 = sheet.AppendVertex(new Vector3d(9.0, -1.0, 4.5));
            int s2 = sheet.AppendVertex(new Vector3d(9.0, 3.0, 6.5));
            int s3 = sheet.AppendVertex(new Vector3d(6.0, 3.0, 6.5));
            sheet.AppendTriangle(s0, s1, s2);
            sheet.AppendTriangle(s0, s2, s3);

            var section = new PathSection(
                new[] { terrain, solid, sheet },
                new[] { new Vector2d(0.0, 0.0), new Vector2d(8.0, 0.0), new Vector2d(8.0, 4.0) })
            {
                UpAxis = TerrainUpAxis.Z
            };
            section.Compute();
            return section;
        }
    }
}
