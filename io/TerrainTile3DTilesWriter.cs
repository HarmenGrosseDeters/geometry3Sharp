// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Diagnostics.CodeAnalysis;
using System.Globalization;
using System.IO;
using System.Security.Cryptography;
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
        /// Writes <c>tileset.json</c> and one content-hashed <c>.glb</c> file
        /// (<c>L&lt;level&gt;_&lt;tileX&gt;_&lt;tileY&gt;.&lt;16-hex-sha256&gt;.glb</c>) per non-empty
        /// <c>(tile, level)</c> into <paramref name="outputDirectory"/>, creating the directory only once a tile is
        /// ready to write. New <c>.glb</c> files are staged and moved into place first, and <c>tileset.json</c> is
        /// replaced last as the single atomic switch. After the switch, only files that the replaced
        /// <c>tileset.json</c> referenced, that the new <c>tileset.json</c> no longer references, and whose names match
        /// the writer's exact pattern inside <paramref name="outputDirectory"/> are deleted; unrelated or unreferenced
        /// files are never touched. On cancellation, failure, or an exception from <see cref="CancelF"/>, temporary
        /// files and any <c>.glb</c> files newly created by this run are removed while pre-existing files remain intact.
        /// </summary>
        public TerrainTile3DTilesResult Write(TerrainTilePyramid pyramid, string outputDirectory)
        {
            if (pyramid == null || pyramid.Status != TerrainTilePyramidStatus.Ok
                || pyramid.TilesX <= 0 || pyramid.TilesY <= 0
                || pyramid.LevelErrors == null || pyramid.LevelErrors.Count <= 0)
                return Fail(TerrainTilePyramidStatus.InvalidInput, "Provide a successfully computed TerrainTilePyramid (Status == Ok).");
            int levelCount = pyramid.LevelErrors.Count;
            if (string.IsNullOrWhiteSpace(outputDirectory))
                return Fail(TerrainTilePyramidStatus.InvalidInput, "Output directory must be non-empty.");
            if (IsCancelled())
                return Fail(TerrainTilePyramidStatus.Cancelled, "cancelled");

            Vector3d rootOrigin = new Vector3d(
                pyramid._computedX0 + 0.5 * (pyramid._computedNX - 1) * pyramid._computedCellSize,
                pyramid._computedY0 + 0.5 * (pyramid._computedNY - 1) * pyramid._computedCellSize,
                pyramid.SharedDatumZ);
            if (!rootOrigin.IsFinite)
                return Fail(TerrainTilePyramidStatus.InvalidInput, "Computed root origin is non-finite.");

            string fullDir;
            try {
                fullDir = Path.GetFullPath(outputDirectory);
            } catch (Exception ex) when (ex is IOException || ex is UnauthorizedAccessException || ex is System.Security.SecurityException || ex is ArgumentException || ex is NotSupportedException) {
                return Fail(TerrainTilePyramidStatus.Failed, "Invalid output directory: " + ex.Message);
            }
            string fullDirNormalized = fullDir.TrimEnd(Path.DirectorySeparatorChar, Path.AltDirectorySeparatorChar);

            var writtenFiles = new List<string>();
            var newGlbSet = new HashSet<string>(StringComparer.Ordinal);
            var tempFiles = new List<string>();
            var newlyCreatedGlbs = new List<string>();
            string stageSuffix = ".g3tmp." + Guid.NewGuid().ToString("N");
            bool dirCreated = false;
            bool committed = false;
            var gltfWriter = new GLTFWriter { CenterNodes = true, WriteMaterials = false };
            var writeOpts = new WriteOptions {
                bPerVertexNormals = true,
                bPerVertexColors = false,
                bPerVertexUVs = false,
                bWriteMaterials = false
            };

            long totalBytes = 0;
            int tileFileCount = 0;
            var tileBoxesZUp = new AxisAlignedBox3d[pyramid.TilesX, pyramid.TilesY, levelCount];
            var tileHasFile = new bool[pyramid.TilesX, pyramid.TilesY, levelCount];
            var tileFileNames = new string[pyramid.TilesX, pyramid.TilesY, levelCount];
            AxisAlignedBox3d rootBox = AxisAlignedBox3d.Empty;

            try {
                using (SHA256 sha = SHA256.Create()) {
                    // Export coarsest to finest so output order is deterministic and each level builds shared normals once.
                    for (int l = levelCount - 1; l >= 0; --l) {
                        double invScale = TerrainTileNormals.ComputeLevelNormalInvScale(pyramid, l, IncludeWalls);
                        var boundaryCache = new Dictionary<(int tx, int ty), Dictionary<(int gi, int gj), Vector3d>>();
                        for (int ty = 0; ty < pyramid.TilesY; ++ty) {
                            for (int tx = 0; tx < pyramid.TilesX; ++tx) {
                                if (IsCancelled())
                                    return Fail(TerrainTilePyramidStatus.Cancelled, "cancelled");

                                TerrainTile tile = pyramid.GetTile(tx, ty, l);
                                if (tile == null || !tile.HasData) continue;

                                DMesh3 zUpShared = TerrainTileNormals.BuildTileMeshWithSharedNormalsCached(
                                    pyramid, tile, IncludeWalls, invScale, boundaryCache);
                                if (zUpShared.TriangleCount == 0) continue;

                                DMesh3 yUp = ToLocalGlTFYUp(zUpShared, rootOrigin, out AxisAlignedBox3d localZUpBox);
                                if (!localZUpBox.Min.IsFinite || !localZUpBox.Max.IsFinite)
                                    return Fail(TerrainTilePyramidStatus.Failed, $"Tile ({tx},{ty}) level {l} has non-finite bounds.");

                                var writeMeshes = new List<WriteMesh> { new WriteMesh(yUp, string.Format(CultureInfo.InvariantCulture, "tile_L{0}_{1}_{2}", l, tx, ty)) };

                                byte[] glbBytes;
                                using (var ms = new MemoryStream()) {
                                    IOWriteResult wr = gltfWriter.WriteGLB(ms, writeMeshes, writeOpts);
                                    if (wr.code != IOCode.Ok)
                                        return Fail(TerrainTilePyramidStatus.Failed, $"GLB write failed for L{l}_{tx}_{ty}: {wr.message}");
                                    glbBytes = ms.ToArray();
                                }

                                string hash16 = FormatHash16(sha.ComputeHash(glbBytes));
                                string fileName = string.Format(CultureInfo.InvariantCulture, "L{0}_{1}_{2}.{3}.glb", l, tx, ty, hash16);
                                string filePath = Path.Combine(fullDir, fileName);

                                try {
                                    if (!Directory.Exists(fullDir)) {
                                        Directory.CreateDirectory(fullDir);
                                        dirCreated = true;
                                    }
                                    if (!File.Exists(filePath)) {
                                        string tempPath = filePath + stageSuffix;
                                        tempFiles.Add(tempPath);
                                        File.WriteAllBytes(tempPath, glbBytes);
                                        File.Move(tempPath, filePath);
                                        newlyCreatedGlbs.Add(filePath);
                                    }
                                } catch (Exception ex) when (ex is IOException || ex is UnauthorizedAccessException || ex is System.Security.SecurityException) {
                                    return Fail(TerrainTilePyramidStatus.Failed, $"Cannot write {fileName}: {ex.Message}");
                                }

                                tileBoxesZUp[tx, ty, l] = localZUpBox;
                                tileHasFile[tx, ty, l] = true;
                                tileFileNames[tx, ty, l] = fileName;
                                writtenFiles.Add(fileName);
                                newGlbSet.Add(fileName);
                                totalBytes += glbBytes.Length;
                                tileFileCount++;
                                rootBox.Contain(localZUpBox);
                            }
                        }
                    }
                }

                if (tileFileCount == 0)
                    return Fail(TerrainTilePyramidStatus.NoData, "Pyramid contains no non-empty tiles to export.");

                // Propagate descendant bounding boxes upward so every parent boundingVolume.box encloses all children (3D Tiles 1.1).
                for (int ty = 0; ty < pyramid.TilesY; ++ty) {
                    for (int tx = 0; tx < pyramid.TilesX; ++tx) {
                        AxisAlignedBox3d acc = AxisAlignedBox3d.Empty;
                        for (int l = 0; l < levelCount; ++l) {
                            if (!tileHasFile[tx, ty, l]) continue;
                            acc.Contain(tileBoxesZUp[tx, ty, l]);
                            tileBoxesZUp[tx, ty, l] = acc;
                        }
                    }
                }

                double maxLevelError = pyramid.LevelErrors[levelCount - 1];
                double rootGeometricError = Math.Max(maxLevelError * 2.0, rootBox.DiagonalLength);
                if (!IsFinite(rootGeometricError))
                    return Fail(TerrainTilePyramidStatus.Failed, "Root geometricError overflowed finite double range.");

                if (IsCancelled())
                    return Fail(TerrainTilePyramidStatus.Cancelled, "cancelled");

                string json = BuildTilesetJson(pyramid, levelCount, rootOrigin, rootBox, rootGeometricError, tileHasFile, tileBoxesZUp, tileFileNames);
                string tilesetPath = Path.Combine(fullDir, "tileset.json");
                List<string> oldReferencedGlbs = ReadOldReferencedGlbs(tilesetPath);

                string tilesetTempPath = tilesetPath + stageSuffix;
                byte[] jsonBytes = new UTF8Encoding(false).GetBytes(json);
                try {
                    tempFiles.Add(tilesetTempPath);
                    File.WriteAllBytes(tilesetTempPath, jsonBytes);
                    if (File.Exists(tilesetPath))
                        File.Replace(tilesetTempPath, tilesetPath, null);
                    else
                        File.Move(tilesetTempPath, tilesetPath);
                    committed = true;
                } catch (Exception ex) when (ex is IOException || ex is UnauthorizedAccessException || ex is System.Security.SecurityException) {
                    return Fail(TerrainTilePyramidStatus.Failed, "Cannot write tileset.json: " + ex.Message);
                }

                // Best-effort cleanup of old .glb files that were referenced by the replaced tileset.json,
                // are not referenced by the new tileset.json, and match the writer's exact pattern inside fullDir.
                for (int i = 0; i < oldReferencedGlbs.Count; ++i) {
                    string oldName = oldReferencedGlbs[i];
                    if (newGlbSet.Contains(oldName) || !IsWriterGlbFileName(oldName))
                        continue;
                    try {
                        string candidatePath = Path.GetFullPath(Path.Combine(fullDir, oldName));
                        string candidateDir = Path.GetDirectoryName(candidatePath);
                        if (candidateDir != null
                            && string.Equals(candidateDir.TrimEnd(Path.DirectorySeparatorChar, Path.AltDirectorySeparatorChar), fullDirNormalized, StringComparison.OrdinalIgnoreCase)
                            && File.Exists(candidatePath)) {
                            File.Delete(candidatePath);
                        }
                    } catch { }
                }

                writtenFiles.Add("tileset.json");
                totalBytes += jsonBytes.Length;
                return new TerrainTile3DTilesResult(
                    TerrainTilePyramidStatus.Ok, "", tilesetPath, rootOrigin,
                    tileFileCount, totalBytes, writtenFiles.AsReadOnly());
            } finally {
                for (int i = 0; i < tempFiles.Count; ++i) {
                    try { if (File.Exists(tempFiles[i])) File.Delete(tempFiles[i]); } catch { }
                }
                if (!committed) {
                    for (int i = 0; i < newlyCreatedGlbs.Count; ++i) {
                        try { if (File.Exists(newlyCreatedGlbs[i])) File.Delete(newlyCreatedGlbs[i]); } catch { }
                    }
                    if (dirCreated) {
                        try {
                            if (Directory.Exists(fullDir) && Directory.GetFileSystemEntries(fullDir).Length == 0)
                                Directory.Delete(fullDir, false);
                        } catch { }
                    }
                }
            }
        }

        static string FormatHash16(byte[] sha256)
        {
            const string hex = "0123456789abcdef";
            var chars = new char[16];
            for (int i = 0; i < 8; ++i) {
                byte b = sha256[i];
                chars[2 * i] = hex[b >> 4];
                chars[2 * i + 1] = hex[b & 0xF];
            }
            return new string(chars);
        }

        internal static bool IsWriterGlbFileName(string name)
        {
            if (string.IsNullOrEmpty(name)) return false;
            if (name.IndexOf('/') >= 0 || name.IndexOf('\\') >= 0 || name.IndexOf("..", StringComparison.Ordinal) >= 0)
                return false;
            // Exact pattern: L<digits>_<digits>_<digits>.<16 lowercase hex>.glb
            if (name.Length < 27 || name[0] != 'L' || !name.EndsWith(".glb", StringComparison.Ordinal))
                return false;
            int dotHash = name.Length - 21;
            if (dotHash < 6 || name[dotHash] != '.')
                return false;
            for (int i = dotHash + 1; i <= dotHash + 16; ++i) {
                char c = name[i];
                if (!((c >= '0' && c <= '9') || (c >= 'a' && c <= 'f')))
                    return false;
            }
            int pos = 1;
            for (int part = 0; part < 3; ++part) {
                int start = pos;
                while (pos < dotHash && name[pos] >= '0' && name[pos] <= '9') pos++;
                if (pos == start) return false;
                if (part < 2) {
                    if (pos >= dotHash || name[pos] != '_') return false;
                    pos++;
                }
            }
            return pos == dotHash;
        }

        static List<string> ReadOldReferencedGlbs(string tilesetPath)
        {
            var refs = new List<string>();
            if (!File.Exists(tilesetPath)) return refs;
            string text;
            try {
                text = File.ReadAllText(tilesetPath);
            } catch {
                return refs;
            }
            var seen = new HashSet<string>(StringComparer.Ordinal);
            int idx = 0;
            while (idx < text.Length) {
                int keyPos = text.IndexOf("\"uri\"", idx, StringComparison.Ordinal);
                if (keyPos < 0) break;
                int p = keyPos + 5;
                while (p < text.Length && char.IsWhiteSpace(text[p])) p++;
                if (p >= text.Length || text[p] != ':') { idx = keyPos + 5; continue; }
                p++;
                while (p < text.Length && char.IsWhiteSpace(text[p])) p++;
                if (p >= text.Length || text[p] != '"') { idx = p; continue; }
                p++;
                var sb = new StringBuilder();
                bool closed = false;
                while (p < text.Length) {
                    char c = text[p++];
                    if (c == '"') { closed = true; break; }
                    if (c == '\\') {
                        if (p >= text.Length) break;
                        char esc = text[p++];
                        if (esc == '"' || esc == '\\' || esc == '/') sb.Append(esc);
                        else { sb.Append('\\'); sb.Append(esc); }
                    } else {
                        sb.Append(c);
                    }
                }
                idx = p;
                if (!closed) break;
                string uri = sb.ToString();
                if (IsWriterGlbFileName(uri) && seen.Add(uri))
                    refs.Add(uri);
            }
            return refs;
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
            int levelCount,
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
                    for (int l = levelCount - 1; l >= 0; --l) {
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
            Func<bool> cf = CancelF;
            return cf != null && cf();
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
