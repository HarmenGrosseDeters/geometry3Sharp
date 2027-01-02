using System;
using g3;
using gs;

namespace g3.Examples
{
    /// <summary>
    /// Tiled multi-LOD terrain pyramid (its exports are experimental, G3EXP006) with guaranteed vertical surface error
    /// and crack-free per-seam common-bottom walls.
    /// </summary>
    public static class TerrainTilePyramidExample
    {
        /// <summary>
        /// Splits a procedural hilly height grid into tiles across 3 detail levels (error eps * 4^level).
        /// Each tile exposes both its pure <see cref="TerrainTile.SurfaceMesh"/> and its manifold
        /// <see cref="TerrainTile.MeshWithWalls"/> for crack-free rendering across arbitrary level pairs.
        /// </summary>
#pragma warning disable G3EXP006
        public static TerrainTilePyramid BuildPyramid(double heightError = 0.1)
        {
            int n = 65;
            var z = new double[n * n];
            for (int j = 0; j < n; ++j)
                for (int i = 0; i < n; ++i)
                    z[i + n * j] = 6.0 * Math.Sin(i * 0.12) * Math.Cos(j * 0.1) + 0.015 * (i - 32.0) * (j - 32.0);

            var grid = new HeightGrid(z, n, n, x0: 0, y0: 0, cellSize: 1.0);
            var pyramid = new TerrainTilePyramid {
                Grid = grid,
                TileSize = 16,
                LevelCount = 3,
                HeightError = heightError
            };
            pyramid.Compute();
            return pyramid;
        }

        /// <summary>
        /// Lowers a small pit inside the built pyramid's <see cref="TerrainTilePyramid.Grid"/> and updates only
        /// the affected tiles and seams via <see cref="TerrainTilePyramid.UpdateRegion(int, int, int, int)"/>.
        /// </summary>
        public static TerrainTileUpdateResult DigAndUpdate(TerrainTilePyramid pyramid)
        {
            HeightGrid grid = pyramid.Grid;
            for (int j = 20; j <= 24; ++j)
                for (int i = 20; i <= 24; ++i)
                    grid[i, j] -= 2.5;
            return pyramid.UpdateRegion(20, 20, 24, 24);
        }

        /// <summary>
        /// Exports a built pyramid as an OGC 3D Tiles 1.1 tileset (<c>tileset.json</c> + Y-up <c>.glb</c> tiles)
        /// with cross-edge matching vertex normals in local coordinates (no map projections).
        /// </summary>
        public static TerrainTile3DTilesResult Export3DTiles(TerrainTilePyramid pyramid, string outputDirectory)
        {
            var writer = new TerrainTile3DTilesWriter { IncludeWalls = true };
            return writer.Write(pyramid, outputDirectory);
        }
#pragma warning restore G3EXP006
    }
}
