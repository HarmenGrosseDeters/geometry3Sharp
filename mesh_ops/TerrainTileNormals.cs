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
        /// Returns a fresh copy of tile <c>(tileX, tileY, level)</c> with vertex normals populated so every shared
        /// interior seam and corner vertex matches adjacent same-level tiles bit-for-bit. Never mutates
        /// <paramref name="pyramid"/>. On <paramref name="includeWalls"/> = <c>true</c>, top surface vertices keep
        /// their stitched terrain normals while bottom wall vertices receive outward horizontal wall normals.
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

            var boundaryCache = new Dictionary<(int tx, int ty), Dictionary<(int gi, int gj), Vector3d>>();
            return BuildTileMeshCore(pyramid, tile, includeWalls, boundaryCache);
        }

        internal static DMesh3 BuildTileMeshWithSharedNormalsCached(
            TerrainTilePyramid pyramid, TerrainTile tile, bool includeWalls,
            Dictionary<(int tx, int ty), Dictionary<(int gi, int gj), Vector3d>> boundaryCache)
        {
            if (!tile.HasData)
                return new DMesh3(MeshComponents.VertexNormals);
            return BuildTileMeshCore(pyramid, tile, includeWalls, boundaryCache);
        }

        static DMesh3 BuildTileMeshCore(
            TerrainTilePyramid pyramid, TerrainTile tile, bool includeWalls,
            Dictionary<(int tx, int ty), Dictionary<(int gi, int gj), Vector3d>> boundaryCache)
        {
            HeightGrid g = pyramid.Grid;
            DMesh3 surf = tile.SurfaceMesh;
            DMesh3 src = includeWalls ? tile.MeshWithWalls : surf;
            var outMesh = new DMesh3(src, false, false, false, false);
            outMesh.EnableVertexNormals(Vector3f.AxisZ);

            // Compute area-weighted surface face-normal sums for this tile in ascending triangle ID order.
            var localSurfSums = new Vector3d[surf.MaxVertexID];
            AccumulateFaceNormals(surf, localSurfSums);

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
                        boundaryCache[(nx, ny)] = ExtractBoundarySums(g, pyramid.TilesX, pyramid.TilesY, nt, localSurfSums);
                    } else {
                        var nSums = new Vector3d[nt.SurfaceMesh.MaxVertexID];
                        AccumulateFaceNormals(nt.SurfaceMesh, nSums);
                        boundaryCache[(nx, ny)] = ExtractBoundarySums(g, pyramid.TilesX, pyramid.TilesY, nt, nSums);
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
                    Vector3d fn = CrossNormal(outMesh, tr);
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
                GetGridNode(g, p, out int gi, out int gj);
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
            HeightGrid g, int tilesX, int tilesY, TerrainTile tile, Vector3d[] localSums)
        {
            var dict = new Dictionary<(int gi, int gj), Vector3d>();
            DMesh3 surf = tile.SurfaceMesh;
            foreach (int vid in surf.VertexIndices()) {
                GetGridNode(g, surf.GetVertex(vid), out int gi, out int gj);
                if (!IsOnSharedInteriorBorder(tile, tilesX, tilesY, gi, gj)) continue;
                dict[(gi, gj)] = localSums[vid];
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

        static void GetGridNode(HeightGrid g, Vector3d p, out int gi, out int gj)
        {
            gi = MathUtil.ToIntSaturating(Math.Round((p.x - g.X0) / g.CellSize));
            gj = MathUtil.ToIntSaturating(Math.Round((p.y - g.Y0) / g.CellSize));
        }

        static void AccumulateFaceNormals(DMesh3 mesh, Vector3d[] sums)
        {
            foreach (int tid in mesh.TriangleIndices()) {
                Index3i tr = mesh.GetTriangle(tid);
                Vector3d fn = CrossNormal(mesh, tr);
                sums[tr.a] += fn;
                sums[tr.b] += fn;
                sums[tr.c] += fn;
            }
        }

        static Vector3d CrossNormal(DMesh3 mesh, Index3i tr)
        {
            Vector3d a = mesh.GetVertex(tr.a);
            Vector3d b = mesh.GetVertex(tr.b);
            Vector3d c = mesh.GetVertex(tr.c);
            return (b - a).Cross(c - a);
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
