#pragma warning disable G3EXP006
using System;
using System.Collections.Generic;
using g3;
using Godot;
using gs;
using Xunit;

namespace geometry3Sharp.Godot.Tests
{
    public class GodotTerrainTileInteropTests
    {
        static HeightGrid MakeHills(int nx, int ny, double x0 = 0, double y0 = 0, double cell = 1.0, bool withNoData = false)
        {
            var g = new HeightGrid(new double[nx * ny], nx, ny, x0, y0, cell);
            for (int j = 0; j < ny; ++j)
                for (int i = 0; i < nx; ++i)
                    g[i, j] = 8.0 * Math.Sin(i * 0.13) * Math.Cos(j * 0.11) + 0.4 * Math.Sin(0.05 * i * j);
            if (withNoData) {
                for (int j = 0; j < 17; ++j)
                    for (int i = 0; i < 17; ++i)
                        g[i, j] = double.NaN;
            }
            return g;
        }

        [Fact]
        public void ToGodotMeshData_CrossEdgeNormalsMatchBitForBit_AndWindingIsCW()
        {
            HeightGrid g = MakeHills(49, 49, x0: 565626.5, y0: 4909493.5, cell: 1.0, withNoData: true);
            var p = new TerrainTilePyramid { Grid = g, TileSize = 16, LevelCount = 3, HeightError = 0.15 };
            Assert.True(p.Compute(), p.Status + ": " + p.Message);

            // Empty tile returns 0 surfaces.
            GodotMeshData empty = p.ToGodotMeshData(0, 0, 0);
            Assert.Empty(empty.Surfaces);
            Assert.Equal(0, empty.TotalTriangleCount);

            // Export adjacent tiles (1,1) and (2,1) sharing vertical seam x = x0 + 32 at UTM coordinates.
            Vector3d sharedOffset = p.GetTile(1, 1, 0).TileOrigin;
            GodotMeshData left = p.ToGodotMeshData(1, 1, 0, includeWalls: true, originOffset: sharedOffset);
            GodotMeshData right = p.ToGodotMeshData(2, 1, 0, includeWalls: true, originOffset: sharedOffset);
            Assert.Single(left.Surfaces);
            Assert.Single(right.Surfaces);
            Assert.NotNull(left.Surfaces[0].Normals);
            Assert.NotNull(right.Surfaces[0].Normals);

            // Verify CW front-face winding on surface triangles (normal dot ((b-a) x (c-a)) < 0 for Godot CW).
            GodotSurfaceData sl = left.Surfaces[0];
            int checkedCw = 0;
            for (int i = 0; i < sl.Indices.Length; i += 3) {
                Vector3 a = sl.Vertices[sl.Indices[i]];
                Vector3 b = sl.Vertices[sl.Indices[i + 1]];
                Vector3 c = sl.Vertices[sl.Indices[i + 2]];
                Vector3 cross = (b - a).Cross(c - a);
                Vector3 nAvg = sl.Normals![sl.Indices[i]] + sl.Normals[sl.Indices[i + 1]] + sl.Normals[sl.Indices[i + 2]];
                if (Math.Abs(cross.Z) > 0.1f && Math.Abs(nAvg.Z) > 0.5f) {
                    Assert.True(cross.Dot(nAvg) < 0.0f, "Expected Godot CW front-face winding on terrain surface triangle");
                    checkedCw++;
                }
            }
            Assert.True(checkedCw > 0);

            // Verify cross-edge normals along x = 32 match bit-for-bit.
            float seamX = (float)(g.X0 + 32 * g.CellSize - sharedOffset.x);
            var leftNorms = new Dictionary<int, Vector3>();
            for (int i = 0; i < sl.Vertices.Length; ++i) {
                Vector3 v = sl.Vertices[i];
                if (Math.Abs(v.X - seamX) < 1e-4f && sl.Normals![i].Z > 0.1f) {
                    int gj = (int)Math.Round(v.Y + sharedOffset.y - g.Y0);
                    leftNorms[gj] = sl.Normals[i];
                }
            }
            GodotSurfaceData sr = right.Surfaces[0];
            int matched = 0;
            for (int i = 0; i < sr.Vertices.Length; ++i) {
                Vector3 v = sr.Vertices[i];
                if (Math.Abs(v.X - seamX) < 1e-4f && sr.Normals![i].Z > 0.1f) {
                    int gj = (int)Math.Round(v.Y + sharedOffset.y - g.Y0);
                    if (leftNorms.TryGetValue(gj, out Vector3 ln)) {
                        Assert.Equal(ln.X, sr.Normals[i].X);
                        Assert.Equal(ln.Y, sr.Normals[i].Y);
                        Assert.Equal(ln.Z, sr.Normals[i].Z);
                        matched++;
                    }
                }
            }
            Assert.True(matched >= 2);

            // Default OriginOffset (= TileOrigin) produces identical normals and finite local float32 vertices.
            GodotMeshData def = p.ToGodotMeshData(1, 1, 0, includeWalls: false);
            Assert.Equal(p.GetTile(1, 1, 0).SurfaceMesh.TriangleCount, def.TotalTriangleCount);
            foreach (Vector3 v in def.Surfaces[0].Vertices)
                Assert.True(Math.Abs(v.X) < 20.0f && Math.Abs(v.Y) < 20.0f && Math.Abs(v.Z) < 20.0f);

            // Determinism: repeated calls produce identical arrays.
            GodotMeshData left2 = p.ToGodotMeshData(1, 1, 0, includeWalls: true, originOffset: sharedOffset);
            Assert.Equal(left.Surfaces[0].Vertices, left2.Surfaces[0].Vertices);
            Assert.Equal(left.Surfaces[0].Normals, left2.Surfaces[0].Normals);
            Assert.Equal(left.Surfaces[0].Indices, left2.Surfaces[0].Indices);
        }

        [Fact]
        public void ToGodotMeshData_RejectsInvalidInput()
        {
            TerrainTilePyramid? nullP = null;
            Assert.Throws<ArgumentNullException>(() => nullP!.ToGodotMeshData(0, 0, 0));
            Assert.Throws<InvalidOperationException>(() => new TerrainTilePyramid().ToGodotMeshData(0, 0, 0));
        }
    }
}
#pragma warning restore G3EXP006
