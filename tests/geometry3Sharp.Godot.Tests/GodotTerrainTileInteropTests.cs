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

            // Export adjacent tiles sharing vertical (1,1)-(2,1), horizontal (1,1)-(1,2), and diagonal corner (1,1)-(2,2) seams.
            Vector3d sharedOffset = p.GetTile(1, 1, 0).TileOrigin;
            GodotMeshData left = p.ToGodotMeshData(1, 1, 0, includeWalls: true, originOffset: sharedOffset);
            GodotMeshData right = p.ToGodotMeshData(2, 1, 0, includeWalls: true, originOffset: sharedOffset);
            GodotMeshData north = p.ToGodotMeshData(1, 2, 0, includeWalls: true, originOffset: sharedOffset);
            GodotMeshData diag = p.ToGodotMeshData(2, 2, 0, includeWalls: true, originOffset: sharedOffset);
            Assert.Single(left.Surfaces);
            Assert.Single(right.Surfaces);
            Assert.Single(north.Surfaces);
            Assert.Single(diag.Surfaces);
            Assert.NotNull(left.Surfaces[0].Normals);
            Assert.NotNull(right.Surfaces[0].Normals);
            Assert.NotNull(north.Surfaces[0].Normals);
            Assert.NotNull(diag.Surfaces[0].Normals);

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

            // Verify cross-edge normals along vertical seam x = 32, horizontal seam y = 32, and corner (32, 32) match bit-for-bit.
            float seamX = (float)(g.X0 + 32 * g.CellSize - sharedOffset.x);
            float seamY = (float)(g.Y0 + 32 * g.CellSize - sharedOffset.y);
            var leftNormsV = new Dictionary<int, Vector3>();
            var leftNormsH = new Dictionary<int, Vector3>();
            Vector3? leftCorner = null;
            for (int i = 0; i < sl.Vertices.Length; ++i) {
                Vector3 v = sl.Vertices[i];
                if (sl.Normals![i].Z <= 0.1f) continue;
                int gi = (int)Math.Round(v.X + sharedOffset.x - g.X0);
                int gj = (int)Math.Round(v.Y + sharedOffset.y - g.Y0);
                if (Math.Abs(v.X - seamX) < 1e-4f) leftNormsV[gj] = sl.Normals[i];
                if (Math.Abs(v.Y - seamY) < 1e-4f) leftNormsH[gi] = sl.Normals[i];
                if (Math.Abs(v.X - seamX) < 1e-4f && Math.Abs(v.Y - seamY) < 1e-4f) leftCorner = sl.Normals[i];
            }
            Assert.NotNull(leftCorner);

            GodotSurfaceData sr = right.Surfaces[0];
            int matchedV = 0;
            for (int i = 0; i < sr.Vertices.Length; ++i) {
                Vector3 v = sr.Vertices[i];
                if (Math.Abs(v.X - seamX) < 1e-4f && sr.Normals![i].Z > 0.1f) {
                    int gj = (int)Math.Round(v.Y + sharedOffset.y - g.Y0);
                    if (leftNormsV.TryGetValue(gj, out Vector3 ln)) {
                        Assert.Equal(ln.X, sr.Normals[i].X);
                        Assert.Equal(ln.Y, sr.Normals[i].Y);
                        Assert.Equal(ln.Z, sr.Normals[i].Z);
                        matchedV++;
                    }
                }
            }
            Assert.True(matchedV >= 2);

            GodotSurfaceData sn = north.Surfaces[0];
            int matchedH = 0;
            for (int i = 0; i < sn.Vertices.Length; ++i) {
                Vector3 v = sn.Vertices[i];
                if (Math.Abs(v.Y - seamY) < 1e-4f && sn.Normals![i].Z > 0.1f) {
                    int gi = (int)Math.Round(v.X + sharedOffset.x - g.X0);
                    if (leftNormsH.TryGetValue(gi, out Vector3 ln)) {
                        Assert.Equal(ln.X, sn.Normals[i].X);
                        Assert.Equal(ln.Y, sn.Normals[i].Y);
                        Assert.Equal(ln.Z, sn.Normals[i].Z);
                        matchedH++;
                    }
                }
            }
            Assert.True(matchedH >= 2);

            GodotSurfaceData sd = diag.Surfaces[0];
            bool matchedCorner = false;
            for (int i = 0; i < sd.Vertices.Length; ++i) {
                Vector3 v = sd.Vertices[i];
                if (Math.Abs(v.X - seamX) < 1e-4f && Math.Abs(v.Y - seamY) < 1e-4f && sd.Normals![i].Z > 0.1f) {
                    Assert.Equal(leftCorner.Value.X, sd.Normals[i].X);
                    Assert.Equal(leftCorner.Value.Y, sd.Normals[i].Y);
                    Assert.Equal(leftCorner.Value.Z, sd.Normals[i].Z);
                    matchedCorner = true;
                }
            }
            Assert.True(matchedCorner);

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

            HeightGrid g = MakeHills(33, 33, withNoData: true);
            var p = new TerrainTilePyramid { Grid = g, TileSize = 16, LevelCount = 2, HeightError = 0.15 };
            Assert.True(p.Compute(), p.Status + ": " + p.Message);

            // Empty tile (0,0,0) and non-empty tile (1,1,0) must both reject non-finite originOffset.
            Assert.Throws<ArgumentException>(() => p.ToGodotMeshData(0, 0, 0, originOffset: new Vector3d(double.NaN, 0, 0)));
            Assert.Throws<ArgumentException>(() => p.ToGodotMeshData(0, 0, 0, originOffset: new Vector3d(0, double.PositiveInfinity, 0)));
            Assert.Throws<ArgumentException>(() => p.ToGodotMeshData(1, 1, 0, originOffset: new Vector3d(double.NaN, 0, 0)));
            Assert.Throws<ArgumentException>(() => p.ToGodotMeshData(1, 1, 0, originOffset: new Vector3d(0, double.PositiveInfinity, 0)));

            // Out-of-range tile and level indices throw ArgumentOutOfRangeException.
            Assert.Throws<ArgumentOutOfRangeException>(() => p.ToGodotMeshData(-1, 0, 0));
            Assert.Throws<ArgumentOutOfRangeException>(() => p.ToGodotMeshData(p.TilesX, 0, 0));
            Assert.Throws<ArgumentOutOfRangeException>(() => p.ToGodotMeshData(0, p.TilesY, 0));
            Assert.Throws<ArgumentOutOfRangeException>(() => p.ToGodotMeshData(0, 0, p.LevelCount));
        }

        [Fact]
        public void GodotTerrainTileInterop_IsMarkedG3EXP006()
        {
            string? foundId = null;
            foreach (var cad in typeof(GodotTerrainTileInterop).GetCustomAttributesData()) {
                if (cad.AttributeType.FullName == "System.Diagnostics.CodeAnalysis.ExperimentalAttribute"
                    && cad.ConstructorArguments.Count == 1
                    && cad.ConstructorArguments[0].Value is string id)
                    foundId = id;
            }
            Assert.Equal("G3EXP006", foundId);
        }
    }
}
#pragma warning restore G3EXP006
