// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Diagnostics.CodeAnalysis;
using System.Globalization;
using System.IO;
using System.Text;
using g3;

namespace gs
{
    /// <summary>
    /// Summary returned by <see cref="TerrainTile3DTilesWriter.Write(TerrainTilePyramid, string)"/>.
    /// </summary>
    [Experimental("G3EXP006")]
    public sealed class TerrainTile3DTilesResult
    {
        /// <summary> Status of the 3D Tiles 1.1 export. </summary>
        public TerrainTilePyramidStatus Status { get; }
        /// <summary> Diagnostic message when <see cref="Status"/> is not <see cref="TerrainTilePyramidStatus.Ok"/>. </summary>
        public string Message { get; }
        /// <summary> Full path to the written <c>tileset.json</c> file on success, or empty string on failure. </summary>
        public string TilesetPath { get; }
        /// <summary>
        /// Double-precision local Z-up origin subtracted from every exported tile and bounding box so 32-bit positions
        /// stay accurate at large (e.g. UTM) coordinates without applying any map projection.
        /// </summary>
        public Vector3d RootOrigin { get; }
        /// <summary> Number of <c>.glb</c> tile files written. </summary>
        public int TileFileCount { get; }
        /// <summary> Total bytes written across <c>tileset.json</c> and all <c>.glb</c> files. </summary>
        public long TotalBytes { get; }
        /// <summary> Relative filenames written inside the output directory, in deterministic order. </summary>
        public IReadOnlyList<string> WrittenFiles { get; }

        internal TerrainTile3DTilesResult(
            TerrainTilePyramidStatus status,
            string message,
            string tilesetPath,
            Vector3d rootOrigin,
            int tileFileCount,
            long totalBytes,
            IReadOnlyList<string> writtenFiles)
        {
            Status = status;
            Message = message ?? "";
            TilesetPath = tilesetPath ?? "";
            RootOrigin = rootOrigin;
            TileFileCount = tileFileCount;
            TotalBytes = totalBytes;
            WrittenFiles = writtenFiles ?? new string[0];
        }
    }

    /// <summary>
    /// Exports a <see cref="TerrainTilePyramid"/> as an OGC 3D Tiles 1.1 tileset (<c>tileset.json</c> referencing
    /// binary glTF 2.0 <c>.glb</c> tiles directly via <see cref="GLTFWriter"/>) in local coordinates with no map
    /// projections and with cross-edge matching vertex normals from <see cref="TerrainTileNormals"/>.
    /// <para>
    /// Coordinate convention: <c>tileset.json</c> bounding boxes use local Z-up meters relative to
    /// <see cref="TerrainTile3DTilesResult.RootOrigin"/>. Each <c>.glb</c> mesh is rotated by <c>-90°</c> about
    /// <c>+X</c> (<c>(x, y, z) -&gt; (x, z, -y)</c>) into glTF 2.0 Y-up meters (with <c>GLTFWriter.CenterNodes = true</c>
    /// for 32-bit float precision), so standard 3D Tiles 1.1 viewers align the Y-up <c>.glb</c> tiles directly with
    /// the Z-up bounding boxes.
    /// </para>
    /// </summary>
    [Experimental("G3EXP006")]
    public sealed class TerrainTile3DTilesWriter
    {
        /// <summary> Include per-seam common-bottom crack-closure walls in exported <c>.glb</c> tiles (default <c>true</c>). </summary>
        public bool IncludeWalls = true;

        /// <summary> Cooperative cancellation callback polled between tiles. </summary>
        public Func<bool> CancelF = () => false;

        /// <summary>
        /// Writes <c>tileset.json</c> and one <c>.glb</c> file per non-empty <c>(tile, level)</c> into
        /// <paramref name="outputDirectory"/>, creating the directory if needed.
        /// </summary>
        public TerrainTile3DTilesResult Write(TerrainTilePyramid pyramid, string outputDirectory)
        {
            if (pyramid == null || pyramid.Status != TerrainTilePyramidStatus.Ok || pyramid.Grid == null)
                return Fail(TerrainTilePyramidStatus.InvalidInput, "Provide a successfully computed TerrainTilePyramid (Status == Ok).");
            if (string.IsNullOrWhiteSpace(outputDirectory))
                return Fail(TerrainTilePyramidStatus.InvalidInput, "Output directory must be non-empty.");
            if (IsCancelled())
                return Fail(TerrainTilePyramidStatus.Cancelled, "cancelled");

            HeightGrid g = pyramid.Grid;
            Vector3d rootOrigin = new Vector3d(
                g.X0 + 0.5 * (g.NX - 1) * g.CellSize,
                g.Y0 + 0.5 * (g.NY - 1) * g.CellSize,
                pyramid.SharedDatumZ);
            if (!rootOrigin.IsFinite)
                return Fail(TerrainTilePyramidStatus.InvalidInput, "Computed root origin is non-finite.");

            string fullDir;
            try {
                fullDir = Path.GetFullPath(outputDirectory);
                Directory.CreateDirectory(fullDir);
            } catch (Exception ex) when (ex is IOException || ex is UnauthorizedAccessException || ex is ArgumentException || ex is NotSupportedException) {
                return Fail(TerrainTilePyramidStatus.Failed, "Cannot create output directory: " + ex.Message);
            }

            var writtenFiles = new List<string>();
            var gltfWriter = new GLTFWriter { CenterNodes = true, WriteMaterials = false };
            var writeOpts = new WriteOptions {
                bPerVertexNormals = true,
                bPerVertexColors = false,
                bPerVertexUVs = false,
                bWriteMaterials = false
            };

            long totalBytes = 0;
            int tileFileCount = 0;
            var tileBoxesZUp = new AxisAlignedBox3d[pyramid.TilesX, pyramid.TilesY, pyramid.LevelCount];
            var tileHasFile = new bool[pyramid.TilesX, pyramid.TilesY, pyramid.LevelCount];
            var tileFileNames = new string[pyramid.TilesX, pyramid.TilesY, pyramid.LevelCount];
            AxisAlignedBox3d rootBox = AxisAlignedBox3d.Empty;

            // Export coarsest to finest so output order is deterministic and each level builds shared normals once.
            for (int l = pyramid.LevelCount - 1; l >= 0; --l) {
                var boundaryCache = new Dictionary<(int tx, int ty), Dictionary<(int gi, int gj), Vector3d>>();
                for (int ty = 0; ty < pyramid.TilesY; ++ty) {
                    for (int tx = 0; tx < pyramid.TilesX; ++tx) {
                        if (IsCancelled())
                            return Fail(TerrainTilePyramidStatus.Cancelled, "cancelled");

                        TerrainTile tile = pyramid.GetTile(tx, ty, l);
                        if (tile == null || !tile.HasData) continue;

                        DMesh3 zUpShared = TerrainTileNormals.BuildTileMeshWithSharedNormalsCached(
                            pyramid, tile, IncludeWalls, boundaryCache);
                        if (zUpShared.TriangleCount == 0) continue;

                        DMesh3 yUp = ToLocalGlTFYUp(zUpShared, rootOrigin, out AxisAlignedBox3d localZUpBox);
                        if (!localZUpBox.Min.IsFinite || !localZUpBox.Max.IsFinite)
                            return Fail(TerrainTilePyramidStatus.Failed, $"Tile ({tx},{ty}) level {l} has non-finite bounds.");

                        string fileName = string.Format(CultureInfo.InvariantCulture, "L{0}_{1}_{2}.glb", l, tx, ty);
                        string filePath = Path.Combine(fullDir, fileName);
                        var writeMeshes = new List<WriteMesh> { new WriteMesh(yUp, string.Format(CultureInfo.InvariantCulture, "tile_L{0}_{1}_{2}", l, tx, ty)) };

                        byte[] glbBytes;
                        using (var ms = new MemoryStream()) {
                            IOWriteResult wr = gltfWriter.WriteGLB(ms, writeMeshes, writeOpts);
                            if (wr.code != IOCode.Ok)
                                return Fail(TerrainTilePyramidStatus.Failed, $"GLB write failed for {fileName}: {wr.message}");
                            glbBytes = ms.ToArray();
                        }

                        try {
                            File.WriteAllBytes(filePath, glbBytes);
                        } catch (Exception ex) when (ex is IOException || ex is UnauthorizedAccessException) {
                            return Fail(TerrainTilePyramidStatus.Failed, $"Cannot write {fileName}: {ex.Message}");
                        }

                        tileBoxesZUp[tx, ty, l] = localZUpBox;
                        tileHasFile[tx, ty, l] = true;
                        tileFileNames[tx, ty, l] = fileName;
                        writtenFiles.Add(fileName);
                        totalBytes += glbBytes.Length;
                        tileFileCount++;
                        rootBox.Contain(localZUpBox);
                    }
                }
            }

            if (tileFileCount == 0)
                return Fail(TerrainTilePyramidStatus.NoData, "Pyramid contains no non-empty tiles to export.");

            double maxLevelError = pyramid.LevelErrors[pyramid.LevelCount - 1];
            double rootGeometricError = Math.Max(maxLevelError * 2.0, rootBox.DiagonalLength);
            if (!IsFinite(rootGeometricError))
                return Fail(TerrainTilePyramidStatus.Failed, "Root geometricError overflowed finite double range.");

            string json = BuildTilesetJson(pyramid, rootOrigin, rootBox, rootGeometricError, tileHasFile, tileBoxesZUp, tileFileNames);
            string tilesetPath = Path.Combine(fullDir, "tileset.json");
            byte[] jsonBytes = new UTF8Encoding(false).GetBytes(json);
            try {
                File.WriteAllBytes(tilesetPath, jsonBytes);
            } catch (Exception ex) when (ex is IOException || ex is UnauthorizedAccessException) {
                return Fail(TerrainTilePyramidStatus.Failed, "Cannot write tileset.json: " + ex.Message);
            }

            writtenFiles.Add("tileset.json");
            totalBytes += jsonBytes.Length;
            return new TerrainTile3DTilesResult(
                TerrainTilePyramidStatus.Ok, "", tilesetPath, rootOrigin,
                tileFileCount, totalBytes, writtenFiles.AsReadOnly());
        }

        /// <summary>
        /// Converts a local Z-up mesh (with vertex normals) into glTF 2.0 Y-up coordinates relative to
        /// <paramref name="rootOrigin"/> via <c>(x, y, z) -&gt; (x, z, -y)</c>, preserving CCW winding and right-handedness.
        /// </summary>
        static DMesh3 ToLocalGlTFYUp(DMesh3 zUpMesh, Vector3d rootOrigin, out AxisAlignedBox3d localZUpBox)
        {
            var yUp = new DMesh3(MeshComponents.VertexNormals);
            localZUpBox = AxisAlignedBox3d.Empty;
            var map = new int[zUpMesh.MaxVertexID];
            foreach (int vid in zUpMesh.VertexIndices()) {
                Vector3d pLocal = zUpMesh.GetVertex(vid) - rootOrigin;
                localZUpBox.Contain(pLocal);
                Vector3d pYUp = new Vector3d(pLocal.x, pLocal.z, -pLocal.y);
                Vector3f n = zUpMesh.GetVertexNormal(vid);
                Vector3f nYUp = new Vector3f(n.x, n.z, -n.y);
                map[vid] = yUp.AppendVertex(new NewVertexInfo(pYUp, nYUp));
            }
            foreach (int tid in zUpMesh.TriangleIndices()) {
                Index3i tr = zUpMesh.GetTriangle(tid);
                yUp.AppendTriangle(map[tr.a], map[tr.b], map[tr.c]);
            }
            return yUp;
        }

        static string BuildTilesetJson(
            TerrainTilePyramid pyramid,
            Vector3d rootOrigin,
            AxisAlignedBox3d rootBox,
            double rootGeometricError,
            bool[,,] tileHasFile,
            AxisAlignedBox3d[,,] tileBoxes,
            string[,,] tileFiles)
        {
            var sb = new StringBuilder();
            sb.Append("{\n");
            sb.Append("  \"asset\": {\n");
            sb.Append("    \"version\": \"1.1\",\n");
            sb.Append("    \"generator\": \"geometry3Sharp\"\n");
            sb.Append("  },\n");
            sb.Append("  \"geometricError\": ").Append(FormatDouble(rootGeometricError)).Append(",\n");
            sb.Append("  \"extras\": {\n");
            sb.Append("    \"coordinateFrame\": \"local-z-up\",\n");
            sb.Append("    \"localOrigin\": [")
              .Append(FormatDouble(rootOrigin.x)).Append(", ")
              .Append(FormatDouble(rootOrigin.y)).Append(", ")
              .Append(FormatDouble(rootOrigin.z)).Append("]\n");
            sb.Append("  },\n");
            sb.Append("  \"root\": {\n");
            sb.Append("    \"boundingVolume\": ").Append(FormatBox(rootBox)).Append(",\n");
            sb.Append("    \"geometricError\": ").Append(FormatDouble(rootGeometricError)).Append(",\n");
            sb.Append("    \"refine\": \"REPLACE\",\n");
            sb.Append("    \"children\": [\n");

            bool firstChild = true;
            for (int ty = 0; ty < pyramid.TilesY; ++ty) {
                for (int tx = 0; tx < pyramid.TilesX; ++tx) {
                    int topLevel = -1;
                    for (int l = pyramid.LevelCount - 1; l >= 0; --l) {
                        if (tileHasFile[tx, ty, l]) { topLevel = l; break; }
                    }
                    if (topLevel < 0) continue;

                    if (!firstChild) sb.Append(",\n");
                    firstChild = false;
                    AppendTileChain(sb, pyramid, tx, ty, topLevel, tileHasFile, tileBoxes, tileFiles, indent: "      ");
                }
            }

            sb.Append("\n    ]\n");
            sb.Append("  }\n");
            sb.Append("}\n");
            return sb.ToString();
        }

        static void AppendTileChain(
            StringBuilder sb,
            TerrainTilePyramid pyramid,
            int tx, int ty, int level,
            bool[,,] tileHasFile,
            AxisAlignedBox3d[,,] tileBoxes,
            string[,,] tileFiles,
            string indent)
        {
            // Find the next finer non-empty level for this tile column.
            int nextLevel = -1;
            for (int l = level - 1; l >= 0; --l) {
                if (tileHasFile[tx, ty, l]) { nextLevel = l; break; }
            }

            // Standard 3D Tiles 1.1: leaf tiles use geometricError = 0.
            double geomErr = nextLevel < 0 ? 0.0 : pyramid.LevelErrors[level];
            sb.Append(indent).Append("{\n");
            sb.Append(indent).Append("  \"boundingVolume\": ").Append(FormatBox(tileBoxes[tx, ty, level])).Append(",\n");
            sb.Append(indent).Append("  \"geometricError\": ").Append(FormatDouble(geomErr)).Append(",\n");
            sb.Append(indent).Append("  \"refine\": \"REPLACE\",\n");
            sb.Append(indent).Append("  \"content\": { \"uri\": \"").Append(tileFiles[tx, ty, level]).Append("\" }");
            if (nextLevel >= 0) {
                sb.Append(",\n");
                sb.Append(indent).Append("  \"children\": [\n");
                AppendTileChain(sb, pyramid, tx, ty, nextLevel, tileHasFile, tileBoxes, tileFiles, indent + "    ");
                sb.Append("\n").Append(indent).Append("  ]\n");
            } else {
                sb.Append('\n');
            }
            sb.Append(indent).Append('}');
        }

        static string FormatBox(AxisAlignedBox3d box)
        {
            Vector3d c = box.Center;
            Vector3d h = box.Extents;
            return "{\"box\":["
                + FormatDouble(c.x) + "," + FormatDouble(c.y) + "," + FormatDouble(c.z) + ","
                + FormatDouble(h.x) + ",0,0,"
                + "0," + FormatDouble(h.y) + ",0,"
                + "0,0," + FormatDouble(h.z)
                + "]}";
        }

        static string FormatDouble(double d)
        {
            return MeshIOUtil.FormatDouble(d == 0.0 ? 0.0 : d);
        }

        bool IsCancelled()
        {
            return CancelF != null && CancelF();
        }

        static bool IsFinite(double d)
        {
            return !double.IsNaN(d) && !double.IsInfinity(d);
        }

        static TerrainTile3DTilesResult Fail(TerrainTilePyramidStatus status, string message)
        {
            return new TerrainTile3DTilesResult(status, message, "", Vector3d.Zero, 0, 0, new string[0]);
        }
    }
}
