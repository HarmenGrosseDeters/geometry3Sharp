// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Diagnostics.CodeAnalysis;
using g3;

namespace gs
{
    /// <summary>
    /// Builds per-tile render meshes with vertex normals that match bit-for-bit across shared interior edges
    /// between adjacent tiles at the same level of a <see cref="TerrainTilePyramid"/>.
    /// </summary>
    [Experimental("G3EXP006")]
    public static class TerrainTileNormals
    {
        /// <summary>
        /// Returns the deduplicated list of <c>(tileX, tileY, level)</c> coordinates whose shared-normal render meshes
        /// should be refreshed after <see cref="TerrainTilePyramid.UpdateRegion(int, int, int, int)"/>: every entry in
        /// <see cref="TerrainTileUpdateResult.RebuiltTileCoords"/>, its up to 8 same-level neighbours (whose shared edge
        /// or corner normals depend on the rebuilt surface triangles), and every entry in
        /// <see cref="TerrainTileUpdateResult.RebuiltWallTileCoords"/>. Sorted deterministically by
        /// <c>(level, tileY, tileX)</c>. Returns an empty list if <paramref name="update"/> did not succeed.
        /// Note: if <see cref="TerrainTileUpdateResult.SharedDatumChanged"/> is <c>true</c>, untouched tiles outside this
        /// list keep their existing normals and only need their <see cref="TerrainTile.TileOrigin"/> Z updated.
        /// </summary>
        /// <exception cref="ArgumentNullException"><paramref name="pyramid"/> or <paramref name="update"/> is <c>null</c>.</exception>
        /// <exception cref="InvalidOperationException"><paramref name="pyramid"/> has not succeeded (<c>Status != Ok</c>).</exception>
        public static IReadOnlyList<Index3i> GetTilesToRefresh(
            TerrainTilePyramid pyramid, TerrainTileUpdateResult update)
        {
            if (pyramid == null)
                throw new ArgumentNullException(nameof(pyramid));
            if (update == null)
                throw new ArgumentNullException(nameof(update));
            if (pyramid.Status != TerrainTilePyramidStatus.Ok || pyramid.TilesX <= 0 || pyramid.TilesY <= 0)
                throw new InvalidOperationException("TerrainTilePyramid must succeed (Status == Ok) before computing tiles to refresh.");
            if (update.Status != TerrainTilePyramidStatus.Ok)
                return new Index3i[0];

            int tilesX = pyramid.TilesX, tilesY = pyramid.TilesY;
            int levelCount = pyramid.LevelErrors != null ? pyramid.LevelErrors.Count : 0;
            var set = new SortedSet<(int level, int ty, int tx)>();

            IReadOnlyList<Index3i> rebuilt = update.RebuiltTileCoords;
            for (int i = 0; i < rebuilt.Count; ++i) {
                Index3i c = rebuilt[i];
                int tx = c.a, ty = c.b, l = c.c;
                if (l < 0 || l >= levelCount || tx < 0 || tx >= tilesX || ty < 0 || ty >= tilesY)
                    continue;
                int minNx = Math.Max(0, tx - 1), maxNx = Math.Min(tilesX - 1, tx + 1);
                int minNy = Math.Max(0, ty - 1), maxNy = Math.Min(tilesY - 1, ty + 1);
                for (int ny = minNy; ny <= maxNy; ++ny)
                    for (int nx = minNx; nx <= maxNx; ++nx)
                        set.Add((l, ny, nx));
            }

            IReadOnlyList<Index3i> rebuiltWalls = update.RebuiltWallTileCoords;
            for (int i = 0; i < rebuiltWalls.Count; ++i) {
                Index3i c = rebuiltWalls[i];
                int tx = c.a, ty = c.b, l = c.c;
                if (l < 0 || l >= levelCount || tx < 0 || tx >= tilesX || ty < 0 || ty >= tilesY)
                    continue;
                set.Add((l, ty, tx));
            }

            var result = new List<Index3i>(set.Count);
            foreach (var item in set)
                result.Add(new Index3i(item.tx, item.ty, item.level));
            return result.AsReadOnly();
        }

        /// <summary>
        /// Returns a fresh copy of tile <c>(tileX, tileY, level)</c> with vertex normals populated so every shared
        /// interior seam and corner vertex matches adjacent same-level tiles bit-for-bit. Never mutates
        /// <paramref name="pyramid"/>. On <paramref name="includeWalls"/> = <c>true</c>, top surface vertices keep
        /// their stitched terrain normals while bottom wall vertices receive outward horizontal wall normals.
        /// Uses the grid dimensions/origin/cell size captured at <see cref="TerrainTilePyramid.Compute"/> time and
        /// a level-wide power-of-two scale factor computed on demand so normals remain finite and scale-invariant across
        /// extreme ranges and after incremental <see cref="TerrainTilePyramid.UpdateRegion(int, int, int, int)"/> calls.
        /// After an incremental update, refresh every tile returned by <see cref="GetTilesToRefresh"/> so neighbouring
        /// tiles along edited seams and corners stay free of shading seams.
        /// Extreme single-tile height spikes spanning more than ~150 orders of magnitude above <c>CellSize</c> can
        /// underflow surface cross products on ordinary neighbor tiles to <c>(0, 0, 1)</c>.
        /// </summary>
        public static DMesh3 BuildTileMeshWithSharedNormals(
            TerrainTilePyramid pyramid, int tileX, int tileY, int level, bool includeWalls = true)
        {
            if (pyramid == null)
                throw new ArgumentNullException(nameof(pyramid));
            if (pyramid.Status != TerrainTilePyramidStatus.Ok)
                throw new InvalidOperationException("TerrainTilePyramid must succeed (Status == Ok) before building shared normals.");
            TerrainTile tile = pyramid.GetTile(tileX, tileY, level);
            if (tile == null)
                throw new InvalidOperationException($"Tile ({tileX},{tileY}) at level {level} is unavailable.");
            if (!tile.HasData)
                return new DMesh3(MeshComponents.VertexNormals);

            double invScale = ComputeLevelNormalInvScale(pyramid, level, includeWalls);
            var boundaryCache = new Dictionary<(int tx, int ty), Dictionary<(int gi, int gj), Vector3d>>();
            return BuildTileMeshCore(pyramid, tile, includeWalls, invScale, boundaryCache);
        }

        internal static double ComputeLevelNormalInvScale(TerrainTilePyramid pyramid, int level, bool includeWalls)
        {
            double minZ = double.PositiveInfinity, maxZ = double.NegativeInfinity;
            for (int ty = 0; ty < pyramid.TilesY; ++ty) {
                for (int tx = 0; tx < pyramid.TilesX; ++tx) {
                    TerrainTile t = pyramid.GetTile(tx, ty, level);
                    if (t == null || !t.HasData) continue;
                    DMesh3 m = includeWalls ? t.MeshWithWalls : t.SurfaceMesh;
                    foreach (int vid in m.VertexIndices()) {
                        double z = m.GetVertex(vid).z;
                        if (z < minZ) minZ = z;
                        if (z > maxZ) maxZ = z;
                    }
                }
            }
            double zHalfSpan = minZ <= maxZ ? Math.Abs(0.5 * maxZ - 0.5 * minZ) : 0.0;
            double maxSpan = Math.Max(zHalfSpan, Math.Abs(pyramid._computedCellSize));
            if (!(maxSpan > 0.0) || double.IsInfinity(maxSpan) || double.IsNaN(maxSpan))
                return 1.0;
            int exp = (int)((BitConverter.DoubleToInt64Bits(maxSpan) >> 52) & 0x7FF) - 1023;
            if (exp > 1022) exp = 1022;
            if (exp < -1022) exp = -1022;
            return Math.Pow(2.0, -exp);
        }

        internal static DMesh3 BuildTileMeshWithSharedNormalsCached(
            TerrainTilePyramid pyramid, TerrainTile tile, bool includeWalls, double invScale,
            Dictionary<(int tx, int ty), Dictionary<(int gi, int gj), Vector3d>> boundaryCache)
        {
            if (!tile.HasData)
                return new DMesh3(MeshComponents.VertexNormals);
            return BuildTileMeshCore(pyramid, tile, includeWalls, invScale, boundaryCache);
        }

        static DMesh3 BuildTileMeshCore(
            TerrainTilePyramid pyramid, TerrainTile tile, bool includeWalls, double invScale,
            Dictionary<(int tx, int ty), Dictionary<(int gi, int gj), Vector3d>> boundaryCache)
        {
            double x0 = pyramid._computedX0, y0 = pyramid._computedY0, cellSize = pyramid._computedCellSize;
            DMesh3 surf = tile.SurfaceMesh;
            DMesh3 src = includeWalls ? tile.MeshWithWalls : surf;
            var outMesh = new DMesh3(src, false, false, false, false);
            outMesh.EnableVertexNormals(Vector3f.AxisZ);

            // Compute area-weighted surface face-normal sums for this tile in ascending triangle ID order.
            var localSurfSums = new Vector3d[surf.MaxVertexID];
            AccumulateFaceNormals(surf, invScale, localSurfSums);

            // Precompute canonical boundary sums for this tile and any neighbor touching its border/corners.
            int tx = tile.TileX, ty = tile.TileY, level = tile.Level;
            int minNx = Math.Max(0, tx - 1), maxNx = Math.Min(pyramid.TilesX - 1, tx + 1);
            int minNy = Math.Max(0, ty - 1), maxNy = Math.Min(pyramid.TilesY - 1, ty + 1);
            for (int ny = minNy; ny <= maxNy; ++ny) {
                for (int nx = minNx; nx <= maxNx; ++nx) {
                    if (boundaryCache.ContainsKey((nx, ny))) continue;
                    TerrainTile nt = pyramid.GetTile(nx, ny, level);
                    if (!nt.HasData) {
                        boundaryCache[(nx, ny)] = null;
                        continue;
                    }
                    if (nx == tx && ny == ty) {
                        boundaryCache[(nx, ny)] = ExtractBoundarySums(x0, y0, cellSize, pyramid.TilesX, pyramid.TilesY, nt, localSurfSums);
                    } else {
                        var nSums = new Vector3d[nt.SurfaceMesh.MaxVertexID];
                        AccumulateFaceNormals(nt.SurfaceMesh, invScale, nSums);
                        boundaryCache[(nx, ny)] = ExtractBoundarySums(x0, y0, cellSize, pyramid.TilesX, pyramid.TilesY, nt, nSums);
                    }
                }
            }

            // Compute wall-bottom vertex normals from incident wall triangles only (when walls are included).
            Vector3d[] wallBottomSums = null;
            bool[] isSurfaceVertex = null;
            if (includeWalls && outMesh.TriangleCount > surf.TriangleCount) {
                isSurfaceVertex = new bool[outMesh.MaxVertexID];
                foreach (int vid in surf.VertexIndices()) {
                    if (outMesh.IsVertex(vid) && outMesh.GetVertex(vid) == surf.GetVertex(vid))
                        isSurfaceVertex[vid] = true;
                }
                wallBottomSums = new Vector3d[outMesh.MaxVertexID];
                foreach (int tid in outMesh.TriangleIndices()) {
                    Index3i tr = outMesh.GetTriangle(tid);
                    bool allSurf = tr.a < isSurfaceVertex.Length && isSurfaceVertex[tr.a]
                                && tr.b < isSurfaceVertex.Length && isSurfaceVertex[tr.b]
                                && tr.c < isSurfaceVertex.Length && isSurfaceVertex[tr.c];
                    if (allSurf) continue;
                    Vector3d fn = CrossNormalScaled(outMesh, tr, invScale);
                    if (!isSurfaceVertex[tr.a]) wallBottomSums[tr.a] += fn;
                    if (!isSurfaceVertex[tr.b]) wallBottomSums[tr.b] += fn;
                    if (!isSurfaceVertex[tr.c]) wallBottomSums[tr.c] += fn;
                }
            }

            // Assign final unit normals. Shared interior boundary/corner vertices sum contributions
            // across all covering tiles in strict ascending (tileY, tileX) order for bit-identity.
            foreach (int vid in outMesh.VertexIndices()) {
                bool isSurf = isSurfaceVertex == null ? surf.IsVertex(vid) : isSurfaceVertex[vid];
                if (!isSurf) {
                    Vector3d wn = wallBottomSums != null ? wallBottomSums[vid] : Vector3d.Zero;
                    outMesh.SetVertexNormal(vid, NormalizeSafe(wn, Vector3d.AxisZ));
                    continue;
                }

                Vector3d p = surf.GetVertex(vid);
                GetGridNode(x0, y0, cellSize, p, out int gi, out int gj);
                if (IsOnSharedInteriorBorder(tile, pyramid.TilesX, pyramid.TilesY, gi, gj)) {
                    Vector3d sum = Vector3d.Zero;
                    for (int ny = minNy; ny <= maxNy; ++ny) {
                        for (int nx = minNx; nx <= maxNx; ++nx) {
                            Dictionary<(int gi, int gj), Vector3d> map = boundaryCache[(nx, ny)];
                            if (map != null && map.TryGetValue((gi, gj), out Vector3d contrib))
                                sum += contrib;
                        }
                    }
                    outMesh.SetVertexNormal(vid, NormalizeSafe(sum, Vector3d.AxisZ));
                } else {
                    outMesh.SetVertexNormal(vid, NormalizeSafe(localSurfSums[vid], Vector3d.AxisZ));
                }
            }

            return outMesh;
        }

        static Dictionary<(int gi, int gj), Vector3d> ExtractBoundarySums(
            double x0, double y0, double cellSize, int tilesX, int tilesY, TerrainTile tile, Vector3d[] localSums)
        {
            var dict = new Dictionary<(int gi, int gj), Vector3d>();
            DMesh3 surf = tile.SurfaceMesh;
            foreach (int vid in surf.VertexIndices()) {
                GetGridNode(x0, y0, cellSize, surf.GetVertex(vid), out int gi, out int gj);
                if (!IsOnSharedInteriorBorder(tile, tilesX, tilesY, gi, gj)) continue;
                var key = (gi, gj);
                dict[key] = dict.TryGetValue(key, out Vector3d prev) ? prev + localSums[vid] : localSums[vid];
            }
            return dict;
        }

        static bool IsOnSharedInteriorBorder(TerrainTile tile, int tilesX, int tilesY, int gi, int gj)
        {
            return (tile.TileX > 0 && gi == tile.CellX0)
                || (tile.TileX + 1 < tilesX && gi == tile.CellX1)
                || (tile.TileY > 0 && gj == tile.CellY0)
                || (tile.TileY + 1 < tilesY && gj == tile.CellY1);
        }

        static void GetGridNode(double x0, double y0, double cellSize, Vector3d p, out int gi, out int gj)
        {
            gi = MathUtil.ToIntSaturating(Math.Round((p.x - x0) / cellSize));
            gj = MathUtil.ToIntSaturating(Math.Round((p.y - y0) / cellSize));
        }

        static void AccumulateFaceNormals(DMesh3 mesh, double invScale, Vector3d[] sums)
        {
            foreach (int tid in mesh.TriangleIndices()) {
                Index3i tr = mesh.GetTriangle(tid);
                Vector3d fn = CrossNormalScaled(mesh, tr, invScale);
                sums[tr.a] += fn;
                sums[tr.b] += fn;
                sums[tr.c] += fn;
            }
        }

        static Vector3d CrossNormalScaled(DMesh3 mesh, Index3i tr, double invScale)
        {
            Vector3d a = mesh.GetVertex(tr.a);
            Vector3d b = mesh.GetVertex(tr.b);
            Vector3d c = mesh.GetVertex(tr.c);
            // Multiply by exact power-of-two invScale before subtracting to avoid overflow at extreme scales
            // and keep 2^k scale invariance bit-identical.
            Vector3d u = new Vector3d(b.x * invScale - a.x * invScale, b.y * invScale - a.y * invScale, b.z * invScale - a.z * invScale);
            Vector3d v = new Vector3d(c.x * invScale - a.x * invScale, c.y * invScale - a.y * invScale, c.z * invScale - a.z * invScale);
            return u.Cross(v);
        }

        static Vector3f NormalizeSafe(Vector3d n, Vector3d fallback)
        {
            double m = Math.Max(Math.Abs(n.x), Math.Max(Math.Abs(n.y), Math.Abs(n.z)));
            if (!(m > 0.0) || double.IsInfinity(m) || double.IsNaN(m))
                return (Vector3f)fallback;
            Vector3d scaled = new Vector3d(n.x / m, n.y / m, n.z / m);
            double len = scaled.Length;
            if (!(len > 0.0) || double.IsInfinity(len) || double.IsNaN(len))
                return (Vector3f)fallback;
            return new Vector3f((float)(scaled.x / len), (float)(scaled.y / len), (float)(scaled.z / len));
        }
    }
}
