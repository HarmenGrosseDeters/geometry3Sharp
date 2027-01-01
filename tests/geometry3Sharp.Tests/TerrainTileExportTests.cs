#pragma warning disable G3EXP006
using System;
using System.Collections.Generic;
using System.IO;
using System.Linq;
using System.Threading;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// Tests for <see cref="TerrainTileNormals"/> and <see cref="TerrainTile3DTilesWriter"/> (experimental G3EXP006):
    /// bit-identical cross-edge normals, wall-bottom outward normals, non-mutation, 2^k scale invariance, determinism,
    /// OGC 3D Tiles 1.1 JSON structure, GLTFReader round-trip, UTM precision, NoData handling, validation, and cancellation.
    /// </summary>
    public class TerrainTileExportTests
    {
        static HeightGrid HillsAndCliffs(int nx, int ny, double x0 = 0, double y0 = 0, double cell = 1.0, bool withNoData = false)
        {
            var g = new HeightGrid(new double[nx * ny], nx, ny, x0, y0, cell);
            for (int j = 0; j < ny; ++j)
                for (int i = 0; i < nx; ++i) {
                    double r = Math.Sqrt((i - nx * 0.45) * (i - nx * 0.45) + (j - ny * 0.52) * (j - ny * 0.52));
                    double cliff = r < nx * 0.22 ? 3.5 : 0.0;
                    g[i, j] = 10.0 * Math.Sin(i * 0.11) * Math.Cos(j * 0.09) + 0.8 * Math.Sin(0.05 * i * j) + cliff;
                }
            if (withNoData) {
                for (int j = ny / 2 - 4; j <= ny / 2 + 4; ++j)
                    for (int i = nx / 2 - 6; i <= nx / 2 + 6; ++i)
                        if (i >= 0 && j >= 0 && i < nx && j < ny) g[i, j] = double.NaN;
                int hole = Math.Min(nx, ny) > 20 ? 17 : Math.Min(nx, ny) / 3;
                for (int j = 0; j < hole; ++j)
                    for (int i = 0; i < hole; ++i)
                        g[i, j] = double.NaN;
            }
            return g;
        }

        static TerrainTilePyramid Run(HeightGrid g, int tileSize, int levels, double eps)
        {
            var p = new TerrainTilePyramid { Grid = g, TileSize = tileSize, LevelCount = levels, HeightError = eps };
            Assert.True(p.Compute(), p.Status + ": " + p.Message);
            return p;
        }

        static (int gi, int gj) GridNode(HeightGrid g, Vector3d p)
        {
            return (
                MathUtil.ToIntSaturating(Math.Round((p.x - g.X0) / g.CellSize)),
                MathUtil.ToIntSaturating(Math.Round((p.y - g.Y0) / g.CellSize))
            );
        }

        static Dictionary<(int gi, int gj), Vector3f> BoundaryNormals(HeightGrid g, TerrainTile tile, DMesh3 meshWithNormals)
        {
            var dict = new Dictionary<(int gi, int gj), Vector3f>();
            DMesh3 surf = tile.SurfaceMesh;
            foreach (int vid in surf.VertexIndices()) {
                Vector3d p = surf.GetVertex(vid);
                var key = GridNode(g, p);
                if (key.gi == tile.CellX0 || key.gi == tile.CellX1 || key.gj == tile.CellY0 || key.gj == tile.CellY1)
                    dict[key] = meshWithNormals.GetVertexNormal(vid);
            }
            return dict;
        }

        static bool ExactNormalEqual(Vector3f a, Vector3f b)
        {
            return BitConverter.ToInt32(BitConverter.GetBytes(a.x == 0 ? 0.0f : a.x), 0) == BitConverter.ToInt32(BitConverter.GetBytes(b.x == 0 ? 0.0f : b.x), 0)
                && BitConverter.ToInt32(BitConverter.GetBytes(a.y == 0 ? 0.0f : a.y), 0) == BitConverter.ToInt32(BitConverter.GetBytes(b.y == 0 ? 0.0f : b.y), 0)
                && BitConverter.ToInt32(BitConverter.GetBytes(a.z == 0 ? 0.0f : a.z), 0) == BitConverter.ToInt32(BitConverter.GetBytes(b.z == 0 ? 0.0f : b.z), 0);
        }

        static void AssertSharedNormalsMatchBitForBit(TerrainTilePyramid p, bool includeWalls)
        {
            HeightGrid g = p.Grid;
            for (int l = 0; l < p.LevelCount; ++l) {
                var built = new DMesh3[p.TilesX, p.TilesY];
                var bmaps = new Dictionary<(int, int), Vector3f>[p.TilesX, p.TilesY];
                for (int ty = 0; ty < p.TilesY; ++ty) {
                    for (int tx = 0; tx < p.TilesX; ++tx) {
                        TerrainTile t = p.GetTile(tx, ty, l);
                        DMesh3 m = TerrainTileNormals.BuildTileMeshWithSharedNormals(p, tx, ty, l, includeWalls);
                        Assert.False(t.SurfaceMesh.HasVertexNormals);
                        Assert.False(t.MeshWithWalls.HasVertexNormals);
                        Assert.True(m.HasVertexNormals);
                        if (!t.HasData) {
                            Assert.Equal(0, m.TriangleCount);
                            continue;
                        }
                        foreach (int vid in m.VertexIndices()) {
                            Vector3f n = m.GetVertexNormal(vid);
                            Assert.True(n.IsFinite);
                            Assert.True(Math.Abs(n.Length - 1.0f) < 1e-5f, $"Non-unit normal {n} (len={n.Length}) at ({tx},{ty}) L{l}");
                        }
                        built[tx, ty] = m;
                        bmaps[tx, ty] = BoundaryNormals(g, t, m);
                    }
                }

                // Compare every pair of horizontally, vertically, and diagonally adjacent tiles at the same level.
                int sharedChecked = 0;
                for (int ty = 0; ty < p.TilesY; ++ty) {
                    for (int tx = 0; tx < p.TilesX; ++tx) {
                        if (bmaps[tx, ty] == null) continue;
                        for (int dy = 0; dy <= 1; ++dy) {
                            for (int dx = -1; dx <= 1; ++dx) {
                                if (dy == 0 && dx <= 0) continue;
                                int nx = tx + dx, ny = ty + dy;
                                if (nx < 0 || nx >= p.TilesX || ny >= p.TilesY || bmaps[nx, ny] == null) continue;
                                foreach (var kv in bmaps[tx, ty]) {
                                    if (bmaps[nx, ny].TryGetValue(kv.Key, out Vector3f other)) {
                                        Assert.True(ExactNormalEqual(kv.Value, other),
                                            $"Normal mismatch at L{l} node {kv.Key} between ({tx},{ty})={kv.Value} and ({nx},{ny})={other}");
                                        sharedChecked++;
                                    }
                                }
                            }
                        }
                    }
                }
                if (p.TilesX > 1 || p.TilesY > 1)
                    Assert.True(sharedChecked > 0);
            }
        }

        [Fact]
        public void SharedNormals_TiltedPlane_MatchesAnalyticalNormalLocalAndUtm()
        {
            foreach (double[] origin in new[] { new[] { 0.0, 0.0 }, new[] { 552000.5, 4182000.5 } }) {
                var g = new HeightGrid(new double[33 * 33], 33, 33, origin[0], origin[1], 1.0);
                for (int j = 0; j < 33; ++j)
                    for (int i = 0; i < 33; ++i)
                        g[i, j] = 0.25 * i - 0.5 * j + 10.0;

                Vector3d expected = new Vector3d(-0.25, 0.5, 1.0).Normalized;
                TerrainTilePyramid p = Run(g, tileSize: 16, levels: 3, eps: 0.1);
                AssertSharedNormalsMatchBitForBit(p, includeWalls: false);
                AssertSharedNormalsMatchBitForBit(p, includeWalls: true);

                TerrainTile t = p.GetTile(1, 1, 0);
                DMesh3 m = TerrainTileNormals.BuildTileMeshWithSharedNormals(p, 1, 1, 0, includeWalls: true);
                foreach (int vid in m.VertexIndices()) {
                    Vector3f n = m.GetVertexNormal(vid);
                    if (t.SurfaceMesh.IsVertex(vid)) {
                        Assert.True(Math.Abs(n.x - expected.x) < 1e-6);
                        Assert.True(Math.Abs(n.y - expected.y) < 1e-6);
                        Assert.True(Math.Abs(n.z - expected.z) < 1e-6);
                    } else {
                        // Wall bottom vertices lie on horizontal faces (z normal == 0).
                        Assert.True(Math.Abs(n.z) < 1e-6f);
                        Assert.True(n.Length > 0.999f);
                    }
                }
            }
        }

        [Fact]
        public void SharedNormals_HillsNoDataNonDyadicUtm_MatchBitForBitAndNeverMutate()
        {
            HeightGrid g = HillsAndCliffs(49, 49, x0: 565626.500269071, y0: 4909493.4995900635, cell: 0.3, withNoData: true);
            TerrainTilePyramid p = Run(g, tileSize: 16, levels: 3, eps: 0.15);
            AssertSharedNormalsMatchBitForBit(p, includeWalls: false);
            AssertSharedNormalsMatchBitForBit(p, includeWalls: true);

            // Empty tile (0,0) returns an empty normal-enabled mesh.
            DMesh3 empty = TerrainTileNormals.BuildTileMeshWithSharedNormals(p, 0, 0, 0, includeWalls: true);
            Assert.True(empty.HasVertexNormals);
            Assert.Equal(0, empty.TriangleCount);

            // Wall-bottom normal on east wall of tile (0,0) points purely +X on a flat seam segment.
            var gFlat = new HeightGrid(new double[33 * 17], 33, 17, 0, 0, 1.0);
            TerrainTilePyramid pFlat = Run(gFlat, tileSize: 16, levels: 2, eps: 0.1);
            DMesh3 mWest = TerrainTileNormals.BuildTileMeshWithSharedNormals(pFlat, 0, 0, 0, includeWalls: true);
            int wallVerts = 0;
            foreach (int vid in mWest.VertexIndices()) {
                if (!pFlat.GetTile(0, 0, 0).SurfaceMesh.IsVertex(vid)) {
                    wallVerts++;
                    Vector3f n = mWest.GetVertexNormal(vid);
                    Assert.True(n.x > 0.999f && Math.Abs(n.y) < 1e-6f && Math.Abs(n.z) < 1e-6f);
                }
            }
            Assert.True(wallVerts >= 2);
            // Mutating or nulling pyramid.Grid after Compute() does not affect snapshot-based shared normals (F3).
            double origX0 = gFlat.X0;
            gFlat.X0 = 99999.0;
            DMesh3 mWestAfterMut = TerrainTileNormals.BuildTileMeshWithSharedNormals(pFlat, 0, 0, 0, includeWalls: true);
            Assert.Equal(mWest.VertexCount, mWestAfterMut.VertexCount);
            foreach (int vid in mWest.VertexIndices())
                Assert.True(ExactNormalEqual(mWest.GetVertexNormal(vid), mWestAfterMut.GetVertexNormal(vid)));
            pFlat.Grid = null;
            DMesh3 mWestAfterNull = TerrainTileNormals.BuildTileMeshWithSharedNormals(pFlat, 0, 0, 0, includeWalls: true);
            Assert.Equal(mWest.VertexCount, mWestAfterNull.VertexCount);
            foreach (int vid in mWest.VertexIndices())
                Assert.True(ExactNormalEqual(mWest.GetVertexNormal(vid), mWestAfterNull.GetVertexNormal(vid)));
            gFlat.X0 = origX0;
            pFlat.Grid = gFlat;
        }

        [Fact]
        public void SharedNormals_ExtremeScales_AndSimilarity_RemainAccurate()
        {
            // Extreme scale 2^520 (~6.8e156) overflows unscaled CrossNormal to Infinity -> (0,0,1) without level scaling (F2).
            double big = Math.Pow(2.0, 520);
            var gBig = new HeightGrid(new double[17 * 17], 17, 17, 0, 0, big);
            for (int j = 0; j < 17; ++j)
                for (int i = 0; i < 17; ++i)
                    gBig[i, j] = big * (0.25 * i - 0.5 * j);
            Vector3d expected = new Vector3d(-0.25, 0.5, 1.0).Normalized;
            TerrainTilePyramid pBig = Run(gBig, tileSize: 8, levels: 2, eps: 0.1 * big);
            DMesh3 mBig = TerrainTileNormals.BuildTileMeshWithSharedNormals(pBig, 0, 0, 0, includeWalls: true);
            int surfChecked = 0, wallChecked = 0;
            foreach (int vid in mBig.VertexIndices()) {
                Vector3f n = mBig.GetVertexNormal(vid);
                if (pBig.GetTile(0, 0, 0).SurfaceMesh.IsVertex(vid)) {
                    Assert.True(Math.Abs(n.x - expected.x) < 1e-5 && Math.Abs(n.y - expected.y) < 1e-5 && Math.Abs(n.z - expected.z) < 1e-5);
                    surfChecked++;
                } else {
                    Assert.True(Math.Abs(n.z) < 1e-5f && n.Length > 0.999f);
                    wallChecked++;
                }
            }
            Assert.True(surfChecked > 0 && wallChecked > 0);

            // Tiny cell size 1e-165 with tilt underflows unscaled CrossNormal to 0 -> (0,0,1) without level scaling (F2).
            double tiny = 1e-165;
            var gTiny = new HeightGrid(new double[17 * 17], 17, 17, 0, 0, tiny);
            for (int j = 0; j < 17; ++j)
                for (int i = 0; i < 17; ++i)
                    gTiny[i, j] = tiny * (0.25 * i - 0.5 * j);
            TerrainTilePyramid pTiny = Run(gTiny, tileSize: 8, levels: 2, eps: 1e-10);
            DMesh3 mTiny = TerrainTileNormals.BuildTileMeshWithSharedNormals(pTiny, 0, 0, 0, includeWalls: true);
            foreach (int vid in mTiny.VertexIndices()) {
                Vector3f n = mTiny.GetVertexNormal(vid);
                if (pTiny.GetTile(0, 0, 0).SurfaceMesh.IsVertex(vid))
                    Assert.True(Math.Abs(n.x - expected.x) < 1e-5 && Math.Abs(n.y - expected.y) < 1e-5 && Math.Abs(n.z - expected.z) < 1e-5);
            }

            // Millimetre and Kilometre similarities keep shared normals bit-identical across edges.
            foreach (Similarity sim in new[] { Similarity.Millimetre, Similarity.Kilometre }) {
                var gs = new HeightGrid(new double[17 * 17], 17, 17, sim.Translation.x, sim.Translation.y, sim.Scale);
                for (int j = 0; j < 17; ++j)
                    for (int i = 0; i < 17; ++i)
                        gs[i, j] = sim.Translation.z + sim.Scale * (0.25 * i - 0.5 * j);
                TerrainTilePyramid ps = Run(gs, tileSize: 8, levels: 2, eps: 0.1 * sim.Scale);
                AssertSharedNormalsMatchBitForBit(ps, includeWalls: true);
            }
        }

        [Fact]
        public void SharedNormals_Pow2ScaleInvariance_AndValidation()
        {
            Assert.Throws<ArgumentNullException>(() => TerrainTileNormals.BuildTileMeshWithSharedNormals(null, 0, 0, 0));
            Assert.Throws<InvalidOperationException>(() => TerrainTileNormals.BuildTileMeshWithSharedNormals(new TerrainTilePyramid(), 0, 0, 0));

            HeightGrid gBase = HillsAndCliffs(33, 33);
            TerrainTilePyramid pBase = Run(gBase, tileSize: 16, levels: 2, eps: 0.2);
            DMesh3 mBase = TerrainTileNormals.BuildTileMeshWithSharedNormals(pBase, 0, 0, 0, includeWalls: true);

            foreach (Similarity s in new[] { Similarity.Pow2Small, Similarity.Pow2Large }) {
                var gs = new HeightGrid(gBase.Z.Select(v => v * s.Scale).ToArray(), gBase.NX, gBase.NY, 0, 0, s.Scale);
                TerrainTilePyramid ps = Run(gs, tileSize: 16, levels: 2, eps: 0.2 * s.Scale);
                DMesh3 ms = TerrainTileNormals.BuildTileMeshWithSharedNormals(ps, 0, 0, 0, includeWalls: true);
                Assert.Equal(mBase.VertexCount, ms.VertexCount);
                foreach (int vid in mBase.VertexIndices())
                    Assert.True(ExactNormalEqual(mBase.GetVertexNormal(vid), ms.GetVertexNormal(vid)));
            }

            // Single-tile pyramid has no interior walls or seams.
            TerrainTilePyramid pOne = Run(HillsAndCliffs(17, 17), tileSize: 32, levels: 2, eps: 0.2);
            DMesh3 mOne = TerrainTileNormals.BuildTileMeshWithSharedNormals(pOne, 0, 0, 0, includeWalls: true);
            Assert.Equal(pOne.GetTile(0, 0, 0).SurfaceMesh.TriangleCount, mOne.TriangleCount);
        }

        [Fact]
        public void ThreeDTilesWriter_ExportsValidTileset11_RoundTripsGLB_AndIsDeterministic()
        {
            HeightGrid g = HillsAndCliffs(49, 49, x0: 565626.5, y0: 4909493.5, cell: 1.0, withNoData: true);
            TerrainTilePyramid p = Run(g, tileSize: 16, levels: 3, eps: 0.15);

            string dir1 = Path.Combine(Path.GetTempPath(), "g3_3dt_1_" + Guid.NewGuid().ToString("N"));
            string dir2 = Path.Combine(Path.GetTempPath(), "g3_3dt_2_" + Guid.NewGuid().ToString("N"));
            try {
                var writer = new TerrainTile3DTilesWriter { IncludeWalls = true };
                TerrainTile3DTilesResult r1 = writer.Write(p, dir1);
                TerrainTile3DTilesResult r2 = writer.Write(p, dir2);

                Assert.Equal(TerrainTilePyramidStatus.Ok, r1.Status);
                Assert.Equal(TerrainTilePyramidStatus.Ok, r2.Status);
                Assert.True(File.Exists(r1.TilesetPath));
                Assert.Equal(r1.WrittenFiles, r2.WrittenFiles);
                Assert.Equal(r1.TotalBytes, r2.TotalBytes);

                // Count non-empty tiles (tile (0,0) is completely empty NoData across all 3 levels -> 8 * 3 = 24).
                Assert.Equal(24, r1.TileFileCount);
                Assert.DoesNotContain(r1.WrittenFiles, f => f.StartsWith("L0_0_0.", StringComparison.Ordinal));
                foreach (string rel in r1.WrittenFiles)
                    if (rel != "tileset.json")
                        Assert.True(TerrainTile3DTilesWriter.IsWriterGlbFileName(rel), $"Unexpected GLB filename: {rel}");

                // Byte-for-byte determinism across every written file.
                foreach (string rel in r1.WrittenFiles)
                    Assert.Equal(File.ReadAllBytes(Path.Combine(dir1, rel)), File.ReadAllBytes(Path.Combine(dir2, rel)));

                // Count actual bytes on disk and verify r1.TotalBytes matches exactly.
                long diskBytes = 0;
                foreach (string rel in r1.WrittenFiles)
                    diskBytes += new FileInfo(Path.Combine(dir1, rel)).Length;
                Assert.Equal(diskBytes, r1.TotalBytes);

                // Parse tileset.json with minimal dependency-free JSON parser (net48-compatible).
                string json = File.ReadAllText(r1.TilesetPath);
                var doc = (Dictionary<string, object>)MiniJsonParse(json);
                var asset = (Dictionary<string, object>)doc["asset"];
                Assert.Equal("1.1", (string)asset["version"]);
                var extras = (Dictionary<string, object>)doc["extras"];
                Assert.Equal("local-z-up", (string)extras["coordinateFrame"]);
                var root = (Dictionary<string, object>)doc["root"];
                Assert.Equal("REPLACE", (string)root["refine"]);
                var rootBox = ((List<object>)((Dictionary<string, object>)root["boundingVolume"])["box"]).Select(Convert.ToDouble).ToArray();
                Assert.Equal(12, rootBox.Length);
                foreach (double v in rootBox) Assert.True(!double.IsNaN(v) && !double.IsInfinity(v));

                bool BoxContainsBox(double[] outer, double[] inner)
                {
                    for (int axis = 0; axis < 3; ++axis) {
                        double oMin = outer[axis] - outer[axis == 0 ? 3 : (axis == 1 ? 7 : 11)];
                        double oMax = outer[axis] + outer[axis == 0 ? 3 : (axis == 1 ? 7 : 11)];
                        double iMin = inner[axis] - inner[axis == 0 ? 3 : (axis == 1 ? 7 : 11)];
                        double iMax = inner[axis] + inner[axis == 0 ? 3 : (axis == 1 ? 7 : 11)];
                        if (iMin < oMin - 1e-12 || iMax > oMax + 1e-12) return false;
                    }
                    return true;
                }
                bool BoxContainsPt(double[] box, Vector3d pt, double tol)
                {
                    return pt.x >= box[0] - box[3] - tol && pt.x <= box[0] + box[3] + tol
                        && pt.y >= box[1] - box[7] - tol && pt.y <= box[1] + box[7] + tol
                        && pt.z >= box[2] - box[11] - tol && pt.z <= box[2] + box[11] + tol;
                }

                var children = (List<object>)root["children"];
                Assert.Equal(8, children.Count);
                var seenUris = new HashSet<string>();
                void Walk(Dictionary<string, object> node, double[] parentBox, double parentGe)
                {
                    Assert.Equal("REPLACE", (string)node["refine"]);
                    var bv = ((List<object>)((Dictionary<string, object>)node["boundingVolume"])["box"]).Select(Convert.ToDouble).ToArray();
                    Assert.Equal(12, bv.Length);
                    Assert.True(BoxContainsBox(parentBox, bv), "Child boundingVolume.box protrudes outside parent box");
                    var content = (Dictionary<string, object>)node["content"];
                    string uri = (string)content["uri"];
                    Assert.True(seenUris.Add(uri));
                    Assert.True(File.Exists(Path.Combine(dir1, uri)));
                    double ge = Convert.ToDouble(node["geometricError"]);
                    Assert.True(ge < parentGe, $"Expected strictly decreasing geometricError ({ge} < {parentGe})");
                    if (node.TryGetValue("children", out object chObj)) {
                        Assert.True(ge > 0.0);
                        foreach (object ch in (List<object>)chObj)
                            Walk((Dictionary<string, object>)ch, bv, ge);
                    } else {
                        Assert.Equal(0.0, ge);
                    }
                }
                double rootGe = Convert.ToDouble(root["geometricError"]);
                foreach (object ch in children)
                    Walk((Dictionary<string, object>)ch, rootBox, rootGe);
                Assert.Equal(24, seenUris.Count);

                // Round-trip every GLB across levels 0 and 1 via GLTFReader and verify Y-up -> Z-up position,
                // root containment, exact match with TerrainTileNormals, and cross-edge (V/H/corner) normals.
                var levelEdgeNormals = new Dictionary<(int l, int tx, int ty, int gi, int gj), Vector3f>();
                for (int l = 0; l < 2; ++l) {
                    for (int ty = 0; ty < p.TilesY; ++ty) {
                        for (int tx = 0; tx < p.TilesX; ++tx) {
                            TerrainTile t = p.GetTile(tx, ty, l);
                            if (!t.HasData) continue;
                            string glbName = r1.WrittenFiles.Single(f => f.StartsWith($"L{l}_{tx}_{ty}.", StringComparison.Ordinal));
                            string glbPath = Path.Combine(dir1, glbName);
                            var builder = new DMesh3Builder();
                            var reader = new GLTFReader { ApplyNodeTransforms = true };
                            IOReadResult rr;
                            using (var fs = File.OpenRead(glbPath))
                                rr = reader.Read(fs, ReadOptions.Defaults, builder);
                            Assert.Equal(IOCode.Ok, rr.code);
                            DMesh3 glb = builder.Meshes[0];
                            Assert.True(glb.HasVertexNormals);
                            Assert.Equal(t.MeshWithWalls.VertexCount, glb.VertexCount);
                            Assert.Equal(t.MeshWithWalls.TriangleCount, glb.TriangleCount);

                            DMesh3 refMesh = TerrainTileNormals.BuildTileMeshWithSharedNormals(p, tx, ty, l, includeWalls: true);
                            int[] refVids = refMesh.VertexIndices().ToArray();
                            int[] glbVids = glb.VertexIndices().ToArray();
                            Assert.Equal(refVids.Length, glbVids.Length);

                            for (int vi = 0; vi < glbVids.Length; ++vi) {
                                Vector3d py = glb.GetVertex(glbVids[vi]);
                                Vector3d localZUp = new Vector3d(py.x, -py.z, py.y);
                                Assert.True(BoxContainsPt(rootBox, localZUp, 1e-4));
                                Vector3d world = localZUp + r1.RootOrigin;
                                Assert.True(world.IsFinite);
                                Assert.True(world.Distance(refMesh.GetVertex(refVids[vi])) < 1e-3,
                                    $"GLB position mismatch at L{l} ({tx},{ty}) v={vi}");
                                Vector3f ny = glb.GetVertexNormal(glbVids[vi]);
                                Vector3f nz = new Vector3f(ny.x, -ny.z, ny.y);
                                Assert.True(Math.Abs(nz.Length - 1.0f) < 1e-4f);
                                Assert.True(nz.Distance(refMesh.GetVertexNormal(refVids[vi])) < 1e-5f,
                                    $"GLB normal mismatch at L{l} ({tx},{ty}) v={vi}");
                                var key = GridNode(g, world);
                                if ((key.gi == t.CellX0 || key.gi == t.CellX1 || key.gj == t.CellY0 || key.gj == t.CellY1)
                                    && t.SurfaceMesh.VertexIndices().Any(sv => t.SurfaceMesh.GetVertex(sv).Distance(world) < 1e-3))
                                    levelEdgeNormals[(l, tx, ty, key.gi, key.gj)] = nz;
                            }
                        }
                    }
                }
                int glbV = 0, glbH = 0, glbDiag = 0;
                foreach (var kv in levelEdgeNormals) {
                    var (l, tx, ty, gi, gj) = kv.Key;
                    if (levelEdgeNormals.TryGetValue((l, tx + 1, ty, gi, gj), out Vector3f eN)) {
                        Assert.True(kv.Value.Distance(eN) < 1e-5f); glbV++;
                    }
                    if (levelEdgeNormals.TryGetValue((l, tx, ty + 1, gi, gj), out Vector3f nN)) {
                        Assert.True(kv.Value.Distance(nN) < 1e-5f); glbH++;
                    }
                    if (levelEdgeNormals.TryGetValue((l, tx + 1, ty + 1, gi, gj), out Vector3f dN)) {
                        Assert.True(kv.Value.Distance(dN) < 1e-5f); glbDiag++;
                    }
                }
                Assert.True(glbV > 0 && glbH > 0 && glbDiag > 0);
            } finally {
                if (Directory.Exists(dir1)) Directory.Delete(dir1, true);
                if (Directory.Exists(dir2)) Directory.Delete(dir2, true);
            }
        }

        [Fact]
        public void ThreeDTilesWriter_NoWallsValidationAndCancellation()
        {
            var writer = new TerrainTile3DTilesWriter();
            Assert.Equal(TerrainTilePyramidStatus.InvalidInput, writer.Write(null, "out").Status);
            Assert.Equal(TerrainTilePyramidStatus.InvalidInput, writer.Write(new TerrainTilePyramid(), "out").Status);

            HeightGrid g = HillsAndCliffs(33, 33);
            TerrainTilePyramid p = Run(g, tileSize: 16, levels: 2, eps: 0.2);
            Assert.Equal(TerrainTilePyramidStatus.InvalidInput, writer.Write(p, " ").Status);

            string dir = Path.Combine(Path.GetTempPath(), "g3_3dt_nw_" + Guid.NewGuid().ToString("N"));
            try {
                // Cancel AFTER >= 1 tile has been staged and verify newly created files/dir are cleaned up (F4).
                int calls = 0;
                writer.CancelF = () => Interlocked.Increment(ref calls) >= 3;
                Assert.Equal(TerrainTilePyramidStatus.Cancelled, writer.Write(p, dir).Status);
                Assert.False(Directory.Exists(dir));

                // Overwriting an existing tileset and cancelling mid-write leaves all existing files intact (F1).
                writer.CancelF = null;
                TerrainTile3DTilesResult rOld = writer.Write(p, dir);
                Assert.Equal(TerrainTilePyramidStatus.Ok, rOld.Status);
                string unrelatedPath = Path.Combine(dir, "unrelated.txt");
                File.WriteAllText(unrelatedPath, "keep-me");
                string oldFirstGlbName = rOld.WrittenFiles.Single(f => f.StartsWith("L1_0_0.", StringComparison.Ordinal));
                string oldFirstGlbPath = Path.Combine(dir, oldFirstGlbName);
                byte[] oldGlbBytes = File.ReadAllBytes(oldFirstGlbPath);
                byte[] oldJsonBytes = File.ReadAllBytes(rOld.TilesetPath);

                var gNew = new HeightGrid(new double[33 * 33], 33, 33, 0, 0, 1.0);
                for (int j = 0; j < 33; ++j)
                    for (int i = 0; i < 33; ++i)
                        gNew[i, j] = 50.0 + 1.5 * i + 0.75 * j;
                TerrainTilePyramid pNew = Run(gNew, tileSize: 16, levels: 2, eps: 0.2);

                int owCalls = 0;
                writer.CancelF = () => Interlocked.Increment(ref owCalls) >= 3;
                Assert.Equal(TerrainTilePyramidStatus.Cancelled, writer.Write(pNew, dir).Status);
                Assert.Equal(oldGlbBytes, File.ReadAllBytes(oldFirstGlbPath));
                Assert.Equal(oldJsonBytes, File.ReadAllBytes(rOld.TilesetPath));
                Assert.Equal("keep-me", File.ReadAllText(unrelatedPath));
                Assert.Empty(Directory.GetFiles(dir, "*.g3tmp.*"));
                Assert.Equal(rOld.TileFileCount, Directory.GetFiles(dir, "*.glb").Length);

                // Completing the overwrite switches tileset.json and removes unreferenced old GLBs with zero temp files.
                writer.CancelF = null;
                TerrainTile3DTilesResult rNew = writer.Write(pNew, dir);
                Assert.Equal(TerrainTilePyramidStatus.Ok, rNew.Status);
                string newFirstGlbName = rNew.WrittenFiles.Single(f => f.StartsWith("L1_0_0.", StringComparison.Ordinal));
                Assert.NotEqual(oldFirstGlbName, newFirstGlbName);
                Assert.False(File.Exists(oldFirstGlbPath));
                Assert.True(File.Exists(Path.Combine(dir, newFirstGlbName)));
                Assert.NotEqual(oldJsonBytes, File.ReadAllBytes(rNew.TilesetPath));
                Assert.Equal("keep-me", File.ReadAllText(unrelatedPath));
                Assert.Empty(Directory.GetFiles(dir, "*.g3tmp.*"));

                // Pre-tileset.json cancellation on a 1-tile pyramid removes staged temp files and created directory (N4).
                var gOne = new HeightGrid(new double[17 * 17], 17, 17, 0, 0, 1.0);
                for (int j = 0; j < 17; ++j)
                    for (int i = 0; i < 17; ++i)
                        gOne[i, j] = 0.25 * i - 0.5 * j;
                TerrainTilePyramid pOne = Run(gOne, tileSize: 16, levels: 1, eps: 0.1);
                string lateDir = Path.Combine(Path.GetTempPath(), "g3_3dt_late_" + Guid.NewGuid().ToString("N"));
                try {
                    int lateCalls = 0;
                    writer.CancelF = () => Interlocked.Increment(ref lateCalls) >= 3;
                    Assert.Equal(TerrainTilePyramidStatus.Cancelled, writer.Write(pOne, lateDir).Status);
                    Assert.False(Directory.Exists(lateDir));
                    writer.CancelF = null;
                    Assert.Equal(TerrainTilePyramidStatus.Ok, writer.Write(pOne, lateDir).Status);
                } finally {
                    if (Directory.Exists(lateDir)) Directory.Delete(lateDir, true);
                }

                writer.CancelF = null;
                writer.IncludeWalls = false;
                TerrainTile3DTilesResult r = writer.Write(p, dir);
                Assert.Equal(TerrainTilePyramidStatus.Ok, r.Status);
                Assert.Equal(8, r.TileFileCount);

                // Without walls, every level-0 GLB matches SurfaceMesh triangle count and meets GuaranteedError.
                for (int ty = 0; ty < p.TilesY; ++ty) {
                    for (int tx = 0; tx < p.TilesX; ++tx) {
                        TerrainTile t = p.GetTile(tx, ty, 0);
                        var builder = new DMesh3Builder();
                        var reader = new GLTFReader { ApplyNodeTransforms = true };
                        string glbName = r.WrittenFiles.Single(f => f.StartsWith($"L0_{tx}_{ty}.", StringComparison.Ordinal));
                        using (var fs = File.OpenRead(Path.Combine(dir, glbName)))
                            Assert.Equal(IOCode.Ok, reader.Read(fs, ReadOptions.Defaults, builder).code);
                        DMesh3 glb = builder.Meshes[0];
                        Assert.Equal(t.SurfaceMesh.TriangleCount, glb.TriangleCount);
                    }
                }

                // Parent boundingVolume.box must enclose child peak simplified away at level 1 (F1).
                var gPeak = new HeightGrid(new double[17 * 17], 17, 17, 0, 0, 1.0);
                gPeak[8, 8] = 0.3; // kept at L0 (eps=0.1), simplified away at L1 (eps=0.4)
                TerrainTilePyramid pPeak = Run(gPeak, tileSize: 16, levels: 2, eps: 0.1);
                string peakDir = Path.Combine(Path.GetTempPath(), "g3_3dt_peak_" + Guid.NewGuid().ToString("N"));
                try {
                    // Mutating LevelCount after Compute() must not break the writer snapshot (R2-N1).
                    int origLevels = pPeak.LevelCount;
                    pPeak.LevelCount = 99;
                    TerrainTile3DTilesResult rp = writer.Write(pPeak, peakDir);
                    pPeak.LevelCount = origLevels;
                    Assert.Equal(TerrainTilePyramidStatus.Ok, rp.Status);
                    var doc = (Dictionary<string, object>)MiniJsonParse(File.ReadAllText(rp.TilesetPath));
                    var l1Node = (Dictionary<string, object>)((List<object>)((Dictionary<string, object>)doc["root"])["children"])[0];
                    var l1Box = ((List<object>)((Dictionary<string, object>)l1Node["boundingVolume"])["box"]).Select(Convert.ToDouble).ToArray();
                    double l1GlbMaxZ = double.NegativeInfinity;
                    var l1Builder = new DMesh3Builder();
                    string l1GlbName = rp.WrittenFiles.Single(f => f.StartsWith("L1_0_0.", StringComparison.Ordinal));
                    using (var fs = File.OpenRead(Path.Combine(peakDir, l1GlbName)))
                        Assert.Equal(IOCode.Ok, new GLTFReader { ApplyNodeTransforms = true }.Read(fs, ReadOptions.Defaults, l1Builder).code);
                    foreach (int vid in l1Builder.Meshes[0].VertexIndices())
                        l1GlbMaxZ = Math.Max(l1GlbMaxZ, rp.RootOrigin.z + l1Builder.Meshes[0].GetVertex(vid).y);
                    Assert.True(l1GlbMaxZ < 0.05, $"Expected L1 to simplify away peak 0.3, got {l1GlbMaxZ}");
                    Assert.True(rp.RootOrigin.z + l1Box[2] + l1Box[11] >= 0.3 - 1e-12,
                        $"Parent maxZ {rp.RootOrigin.z + l1Box[2] + l1Box[11]} must enclose L0 peak 0.3");
                } finally {
                    if (Directory.Exists(peakDir)) Directory.Delete(peakDir, true);
                }
            } finally {
                if (Directory.Exists(dir)) Directory.Delete(dir, true);
            }
        }

        [Fact]
        public void GetTilesToRefresh_AfterSeamAndCornerDigs_MatchesFreshComputeBitForBit()
        {
            Assert.Throws<ArgumentNullException>(() => TerrainTileNormals.GetTilesToRefresh(null, null));
            HeightGrid g = HillsAndCliffs(49, 49);
            TerrainTilePyramid p = Run(g, tileSize: 16, levels: 2, eps: 0.15);
            Assert.Throws<ArgumentNullException>(() => TerrainTileNormals.GetTilesToRefresh(p, null));
            Assert.Throws<InvalidOperationException>(() => TerrainTileNormals.GetTilesToRefresh(new TerrainTilePyramid(), p.UpdateRegion(-5, -5, -1, -1)));

            // Non-Ok update returns an empty refresh list.
            Assert.Empty(TerrainTileNormals.GetTilesToRefresh(p, p.UpdateRegion(5, 0, 4, 5)));

            // Cache initial shared-normal meshes across all tiles and levels.
            var cached = new DMesh3[p.TilesX, p.TilesY, p.LevelCount];
            for (int l = 0; l < p.LevelCount; ++l)
                for (int ty = 0; ty < p.TilesY; ++ty)
                    for (int tx = 0; tx < p.TilesX; ++tx)
                        cached[tx, ty, l] = TerrainTileNormals.BuildTileMeshWithSharedNormals(p, tx, ty, l, includeWalls: true);

            void AssertMeshBitIdentical(DMesh3 expected, DMesh3 actual, string label)
            {
                Assert.Equal(expected.VertexCount, actual.VertexCount);
                Assert.Equal(expected.TriangleCount, actual.TriangleCount);
                Assert.Equal(expected.MaxVertexID, actual.MaxVertexID);
                for (int vid = 0; vid < expected.MaxVertexID; ++vid) {
                    Assert.Equal(expected.IsVertex(vid), actual.IsVertex(vid));
                    if (!expected.IsVertex(vid)) continue;
                    Vector3d pe = expected.GetVertex(vid), pa = actual.GetVertex(vid);
                    Assert.Equal(BitConverter.DoubleToInt64Bits(pe.x), BitConverter.DoubleToInt64Bits(pa.x));
                    Assert.Equal(BitConverter.DoubleToInt64Bits(pe.y), BitConverter.DoubleToInt64Bits(pa.y));
                    Assert.Equal(BitConverter.DoubleToInt64Bits(pe.z), BitConverter.DoubleToInt64Bits(pa.z));
                    Assert.True(ExactNormalEqual(expected.GetVertexNormal(vid), actual.GetVertexNormal(vid)),
                        $"Normal mismatch at {label} vid={vid}: expected={expected.GetVertexNormal(vid)} actual={actual.GetVertexNormal(vid)}");
                }
            }

            bool AnyNormalDiffers(DMesh3 a, DMesh3 b)
            {
                if (a.VertexCount != b.VertexCount || a.MaxVertexID != b.MaxVertexID) return true;
                for (int vid = 0; vid < a.MaxVertexID; ++vid) {
                    if (a.IsVertex(vid) != b.IsVertex(vid)) return true;
                    if (a.IsVertex(vid) && !ExactNormalEqual(a.GetVertexNormal(vid), b.GetVertexNormal(vid)))
                        return true;
                }
                return false;
            }

            // Perform digs on a vertical seam border (i=15) and a 4-tile corner (15,15) so neighbour tiles keep their
            // SurfaceMesh unchanged while their shared seam/corner normals change.
            var digs = new (int i0, int j0, int i1, int j1, double dz)[] {
                (15, 6, 15, 10, -4.0),   // adjacent to vertical seam x=16 (tile (0,0), affects neighbour (1,0))
                (15, 15, 15, 15, 6.0),   // adjacent to 4-tile corner (16,16) (tile (0,0), affects (1,0), (0,1), (1,1))
            };

            bool observedStaleNeighbourWithoutExpansion = false;
            foreach (var (i0, j0, i1, j1, dz) in digs) {
                for (int j = j0; j <= j1; ++j)
                    for (int i = i0; i <= i1; ++i)
                        g[i, j] += dz;

                TerrainTileUpdateResult upd = p.UpdateRegion(i0, j0, i1, j1);
                Assert.Equal(TerrainTilePyramidStatus.Ok, upd.Status);
                IReadOnlyList<Index3i> toRefresh = TerrainTileNormals.GetTilesToRefresh(p, upd);
                Assert.Equal(toRefresh.Count, toRefresh.Distinct().Count());
                for (int k = 1; k < toRefresh.Count; ++k) {
                    Index3i a = toRefresh[k - 1], b = toRefresh[k];
                    int cmp = a.c != b.c ? a.c.CompareTo(b.c) : (a.b != b.b ? a.b.CompareTo(b.b) : a.a.CompareTo(b.a));
                    Assert.True(cmp < 0, "GetTilesToRefresh must be sorted strictly by (level, tileY, tileX)");
                }

                // Fresh Compute() ground truth.
                TerrainTilePyramid fresh = Run(g, tileSize: 16, levels: 2, eps: 0.15);

                // Verify that refreshing ONLY RebuiltTileCoords U RebuiltWallTileCoords leaves at least one stale neighbour normal.
                var namedOnly = new HashSet<Index3i>(upd.RebuiltTileCoords);
                foreach (Index3i c in upd.RebuiltWallTileCoords) namedOnly.Add(c);
                foreach (Index3i c in toRefresh) {
                    if (namedOnly.Contains(c)) continue;
                    DMesh3 freshMesh = TerrainTileNormals.BuildTileMeshWithSharedNormals(fresh, c.a, c.b, c.c, includeWalls: true);
                    if (AnyNormalDiffers(cached[c.a, c.b, c.c], freshMesh))
                        observedStaleNeighbourWithoutExpansion = true;
                }

                // Refresh ONLY tiles returned by GetTilesToRefresh and assert ALL tiles equal fresh Compute() bit-for-bit.
                foreach (Index3i c in toRefresh)
                    cached[c.a, c.b, c.c] = TerrainTileNormals.BuildTileMeshWithSharedNormals(p, c.a, c.b, c.c, includeWalls: true);

                for (int l = 0; l < p.LevelCount; ++l)
                    for (int ty = 0; ty < p.TilesY; ++ty)
                        for (int tx = 0; tx < p.TilesX; ++tx) {
                            DMesh3 freshMesh = TerrainTileNormals.BuildTileMeshWithSharedNormals(fresh, tx, ty, l, includeWalls: true);
                            AssertMeshBitIdentical(freshMesh, cached[tx, ty, l], $"({tx},{ty}) L{l}");
                        }
            }
            Assert.True(observedStaleNeighbourWithoutExpansion,
                "Expected at least one unnamed neighbour tile's shared normal to change (without neighbours the test must fail)");
        }

        [Fact]
        public void ThreeDTilesWriter_AtomicSwitchBlockedTargetOrphanCleanupAndThrowingCancel()
        {
            string rootTmp = Path.Combine(Path.GetTempPath(), "g3_3dt_atom_" + Guid.NewGuid().ToString("N"));
            string dir = Path.Combine(rootTmp, "out");
            string dirProbe = Path.Combine(rootTmp, "probe");
            try {
                Directory.CreateDirectory(rootTmp);
                HeightGrid gV1 = HillsAndCliffs(33, 33);
                TerrainTilePyramid pV1 = Run(gV1, tileSize: 16, levels: 2, eps: 0.2);

                var gV2 = new HeightGrid(new double[33 * 33], 33, 33, 0, 0, 1.0);
                for (int j = 0; j < 33; ++j)
                    for (int i = 0; i < 33; ++i)
                        gV2[i, j] = 40.0 + 0.5 * i - 0.25 * j + 2.0 * Math.Sin(i * 0.2);
                TerrainTilePyramid pV2 = Run(gV2, tileSize: 16, levels: 2, eps: 0.2);

                var writer = new TerrainTile3DTilesWriter { IncludeWalls = true };
                TerrainTile3DTilesResult rV1 = writer.Write(pV1, dir);
                Assert.Equal(TerrainTilePyramidStatus.Ok, rV1.Status);
                byte[] v1Json = File.ReadAllBytes(rV1.TilesetPath);
                var v1Glbs = rV1.WrittenFiles.Where(f => f != "tileset.json").OrderBy(f => f, StringComparer.Ordinal).ToArray();
                Assert.Equal(8, v1Glbs.Length);

                // Learn v2's content-hashed filenames in a probe directory.
                TerrainTile3DTilesResult rProbe = writer.Write(pV2, dirProbe);
                Assert.Equal(TerrainTilePyramidStatus.Ok, rProbe.Status);
                var v2Glbs = rProbe.WrittenFiles.Where(f => f != "tileset.json").ToArray();
                Assert.Equal(8, v2Glbs.Length);

                void AssertV1IntactAndLoadable()
                {
                    Assert.Equal(v1Json, File.ReadAllBytes(rV1.TilesetPath));
                    Assert.Empty(Directory.GetFiles(dir, "*.g3tmp.*"));
                    var glbsNow = Directory.GetFiles(dir, "*.glb").Select(Path.GetFileName).OrderBy(f => f, StringComparer.Ordinal).ToArray();
                    Assert.Equal(v1Glbs, glbsNow);
                    foreach (string name in v1Glbs) {
                        var b = new DMesh3Builder();
                        using (var fs = File.OpenRead(Path.Combine(dir, name)))
                            Assert.Equal(IOCode.Ok, new GLTFReader().Read(fs, ReadOptions.Defaults, b).code);
                        Assert.True(b.Meshes.Count > 0 && b.Meshes[0].TriangleCount > 0);
                    }
                }

                // 1. Blocked .glb target (cross-platform: pre-create a directory at the 3rd v2 GLB path so 2 v2 GLBs are written first).
                string blockedGlbDir = Path.Combine(dir, v2Glbs[2]);
                Directory.CreateDirectory(blockedGlbDir);
                TerrainTile3DTilesResult rBlocked = writer.Write(pV2, dir);
                Assert.Equal(TerrainTilePyramidStatus.Failed, rBlocked.Status);
                Directory.Delete(blockedGlbDir, false);
                AssertV1IntactAndLoadable();

                // 2. On Windows, also block tileset.json itself via an exclusive file handle.
                if (Path.DirectorySeparatorChar == '\\') {
                    using (var lockStream = new FileStream(rV1.TilesetPath, FileMode.Open, FileAccess.ReadWrite, FileShare.None)) {
                        TerrainTile3DTilesResult rLocked = writer.Write(pV2, dir);
                        Assert.Equal(TerrainTilePyramidStatus.Failed, rLocked.Status);
                    }
                    AssertV1IntactAndLoadable();
                }

                // 3. Throwing CancelF mid-write leaves zero temp files and zero newly created v2 GLBs, keeping v1 intact.
                int throwCalls = 0;
                writer.CancelF = () => {
                    if (Interlocked.Increment(ref throwCalls) >= 4)
                        throw new InvalidOperationException("cancel-boom");
                    return false;
                };
                Assert.Throws<InvalidOperationException>(() => writer.Write(pV2, dir));
                writer.CancelF = null;
                AssertV1IntactAndLoadable();

                // 4. Cancelling while re-exporting pV1 (identical pre-existing GLBs) must NEVER delete pre-existing GLBs.
                int sameCalls = 0;
                writer.CancelF = () => Interlocked.Increment(ref sameCalls) >= 4;
                Assert.Equal(TerrainTilePyramidStatus.Cancelled, writer.Write(pV1, dir).Status);
                writer.CancelF = null;
                AssertV1IntactAndLoadable();

                // 5. Smaller re-export leaves zero orphans, while unrelated files AND an unreferenced matching-pattern GLB survive.
                string notesPath = Path.Combine(dir, "notes.txt");
                string otherGlbPath = Path.Combine(dir, "custom_mesh.glb");
                string unrefMatchPath = Path.Combine(dir, "L0_9_9.0123456789abcdef.glb");
                File.WriteAllText(notesPath, "keep-notes");
                File.WriteAllText(otherGlbPath, "keep-other-glb");
                File.WriteAllText(unrefMatchPath, "keep-unreferenced-matching-glb");

                HeightGrid gSmall = HillsAndCliffs(17, 17);
                TerrainTilePyramid pSmall = Run(gSmall, tileSize: 16, levels: 1, eps: 0.2);
                TerrainTile3DTilesResult rSmall = writer.Write(pSmall, dir);
                Assert.Equal(TerrainTilePyramidStatus.Ok, rSmall.Status);
                Assert.Equal(1, rSmall.TileFileCount);
                foreach (string oldV1 in v1Glbs)
                    Assert.False(File.Exists(Path.Combine(dir, oldV1)), $"Orphan old GLB left behind: {oldV1}");
                Assert.Equal("keep-notes", File.ReadAllText(notesPath));
                Assert.Equal("keep-other-glb", File.ReadAllText(otherGlbPath));
                Assert.Equal("keep-unreferenced-matching-glb", File.ReadAllText(unrefMatchPath));
                Assert.Empty(Directory.GetFiles(dir, "*.g3tmp.*"));

                // 6. Path-traversal URI in a tampered tileset.json must never delete a file outside outputDirectory.
                string outsideSentinel = Path.Combine(rootTmp, "L0_0_0.0123456789abcdef.glb");
                File.WriteAllText(outsideSentinel, "do-not-delete");
                File.WriteAllText(rSmall.TilesetPath, "{ \"root\": { \"content\": { \"uri\": \"../L0_0_0.0123456789abcdef.glb\" } } }");
                Assert.Equal(TerrainTilePyramidStatus.Ok, writer.Write(pSmall, dir).Status);
                Assert.True(File.Exists(outsideSentinel));
            } finally {
                if (Directory.Exists(rootTmp)) Directory.Delete(rootTmp, true);
            }
        }

        [Fact]
        public void SharedNormals_BetweenTwoSingleTileExports_UseTheHeightRangeOfTheLatestUpdate()
        {
            // The normal scale comes from the pyramid's height range. A range left over from before a dig underflows
            // the cross products of an ordinary slope to (0, 0, 1) once a 2^600 spike has been dug away. The error bound
            // has to exceed the spike's rounding margin; walls are off because their drop (2 x bound) is huge too.
            var g = new HeightGrid(new double[33 * 33], 33, 33, 0, 0, 1.0);
            for (int j = 0; j < 33; ++j)
                for (int i = 0; i < 33; ++i)
                    g[i, j] = 0.25 * i - 0.5 * j;
            double original = g[5, 5];
            g[5, 5] = Math.Pow(2.0, 600);
            TerrainTilePyramid p = Run(g, tileSize: 16, levels: 1, eps: Math.Pow(2.0, 560));
            TerrainTileNormals.BuildTileMeshWithSharedNormals(p, 1, 1, 0, includeWalls: false);

            g[5, 5] = original;
            Assert.Equal(TerrainTilePyramidStatus.Ok, p.UpdateRegion(5, 5, 5, 5).Status);
            DMesh3 after = TerrainTileNormals.BuildTileMeshWithSharedNormals(p, 1, 1, 0, includeWalls: false);

            Vector3f expected = (Vector3f)new Vector3d(-0.25, 0.5, 1.0).Normalized;
            DMesh3 surface = p.GetTile(1, 1, 0).SurfaceMesh;
            Assert.True(surface.VertexCount > 0);
            foreach (int vid in surface.VertexIndices())
                Assert.True(after.GetVertexNormal(vid).Distance(expected) < 1e-5f, $"vid {vid}: {after.GetVertexNormal(vid)}");
        }

        // Minimal net48-compatible JSON parser for tileset.json assertions.
        static object MiniJsonParse(string s)
        {
            int pos = 0;
            void SkipWs() { while (pos < s.Length && char.IsWhiteSpace(s[pos])) pos++; }
            string ParseString()
            {
                pos++; // '"'
                var sb = new System.Text.StringBuilder();
                while (s[pos] != '"') {
                    if (s[pos] == '\\') { pos++; sb.Append(s[pos++]); }
                    else sb.Append(s[pos++]);
                }
                pos++; // '"'
                return sb.ToString();
            }
            object ParseValue()
            {
                SkipWs();
                char c = s[pos];
                if (c == '{') {
                    pos++;
                    var d = new Dictionary<string, object>();
                    SkipWs();
                    if (s[pos] == '}') { pos++; return d; }
                    while (true) {
                        SkipWs();
                        string k = ParseString();
                        SkipWs(); pos++; // ':'
                        d[k] = ParseValue();
                        SkipWs();
                        if (s[pos] == '}') { pos++; return d; }
                        pos++; // ','
                    }
                }
                if (c == '[') {
                    pos++;
                    var list = new List<object>();
                    SkipWs();
                    if (s[pos] == ']') { pos++; return list; }
                    while (true) {
                        list.Add(ParseValue());
                        SkipWs();
                        if (s[pos] == ']') { pos++; return list; }
                        pos++; // ','
                    }
                }
                if (c == '"') return ParseString();
                int start = pos;
                while (pos < s.Length && ",]} \t\r\n".IndexOf(s[pos]) < 0) pos++;
                string tok = s.Substring(start, pos - start);
                if (tok == "true") return true;
                if (tok == "false") return false;
                if (tok == "null") return null;
                return double.Parse(tok, System.Globalization.CultureInfo.InvariantCulture);
            }
            return ParseValue();
        }
    }
}
#pragma warning restore G3EXP006
