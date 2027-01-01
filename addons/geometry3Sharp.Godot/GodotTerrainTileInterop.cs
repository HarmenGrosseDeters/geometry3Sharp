// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Diagnostics.CodeAnalysis;
using gs;

namespace g3
{
    /// <summary>
    /// Godot 4 interop helpers for exporting <see cref="TerrainTilePyramid"/> tiles with cross-edge matching vertex
    /// normals into headless-testable <see cref="GodotMeshData"/> buffers.
    /// </summary>
    [Experimental("G3EXP006")]
    public static class GodotTerrainTileInterop
    {
        /// <summary>
        /// Exports tile <c>(tileX, tileY, level)</c> from <paramref name="pyramid"/> into <see cref="GodotMeshData"/>
        /// using bit-identical cross-edge vertex normals from <see cref="TerrainTileNormals.BuildTileMeshWithSharedNormals"/>.
        /// Subtracts <paramref name="originOffset"/> (defaults to <see cref="TerrainTile.TileOrigin"/>) in <c>double</c>
        /// precision before narrowing to <c>float</c>, keeping precision at large (e.g. UTM) coordinates.
        /// Uses Godot's CW front-face winding (<c>FlipWinding = true</c>) and never mutates <paramref name="pyramid"/>.
        /// After an incremental <see cref="TerrainTilePyramid.UpdateRegion(int, int, int, int)"/>, refresh every tile
        /// returned by <see cref="TerrainTileNormals.GetTilesToRefresh"/> (not only <c>RebuiltTileCoords</c>) so
        /// neighbouring tiles along edited seams and corners keep matching normals.
        /// </summary>
        /// <param name="pyramid">A successfully computed <see cref="TerrainTilePyramid"/> (<c>Status == Ok</c>).</param>
        /// <param name="tileX">Zero-based tile index along X.</param>
        /// <param name="tileY">Zero-based tile index along Y.</param>
        /// <param name="level">Zero-based level index (0 is finest).</param>
        /// <param name="includeWalls">Include per-seam crack-closure walls when <c>true</c>.</param>
        /// <param name="originOffset">Optional world-space offset subtracted in double precision; defaults to <see cref="TerrainTile.TileOrigin"/>.</param>
        /// <returns>Headless-testable <see cref="GodotMeshData"/> with CW winding and matched vertex normals.</returns>
        /// <exception cref="ArgumentNullException"><paramref name="pyramid"/> is <c>null</c>.</exception>
        /// <exception cref="InvalidOperationException"><paramref name="pyramid"/> has not succeeded (<c>Status != Ok</c>) or the requested tile is unavailable.</exception>
        /// <exception cref="ArgumentOutOfRangeException"><paramref name="tileX"/>, <paramref name="tileY"/>, or <paramref name="level"/> is outside the pyramid bounds.</exception>
        /// <exception cref="ArgumentException"><paramref name="originOffset"/> (or the tile's <see cref="TerrainTile.TileOrigin"/>) is non-finite, or exported vertex coordinates/normals are non-finite after offset subtraction.</exception>
        public static GodotMeshData ToGodotMeshData(
            this TerrainTilePyramid pyramid,
            int tileX,
            int tileY,
            int level,
            bool includeWalls = true,
            Vector3d? originOffset = null)
        {
            if (pyramid == null)
                throw new ArgumentNullException(nameof(pyramid));
            if (pyramid.Status != TerrainTilePyramidStatus.Ok)
                throw new InvalidOperationException("TerrainTilePyramid must succeed (Status == Ok) before Godot export.");

            TerrainTile tile = pyramid.GetTile(tileX, tileY, level);
            if (tile == null)
                throw new InvalidOperationException($"Tile ({tileX},{tileY}) at level {level} is unavailable.");
            Vector3d effectiveOffset = originOffset ?? tile.TileOrigin;
            if (!effectiveOffset.IsFinite)
                throw new ArgumentException("OriginOffset must be finite.", nameof(originOffset));
            if (!tile.HasData)
                return new GodotMeshData(Array.Empty<GodotSurfaceData>());

            DMesh3 withNormals = TerrainTileNormals.BuildTileMeshWithSharedNormals(pyramid, tileX, tileY, level, includeWalls);
            var options = new GodotMeshExportOptions {
                FlipWinding = true,
                OriginOffset = effectiveOffset,
                SplitByFaceGroups = false,
                IncludeNormals = true,
                IncludeUVs = false,
                IncludeColors = false,
                ComputeNormalsIfMissing = false,
                RejectNonFinite = true
            };
            return GodotMeshData.FromDMesh3(withNormals, options);
        }
    }
}
