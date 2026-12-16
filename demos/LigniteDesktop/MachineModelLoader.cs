using System;
using System.Collections.Generic;
using System.IO;
using System.Linq;
using System.Net.Http;
using System.Numerics;
using System.Security.Cryptography;
using System.Text;
using System.Text.Json;
using System.Threading;
using System.Threading.Tasks;
using G3Demos.Demos;

namespace LigniteDesktop
{
    public enum MachinePartKind
    {
        Undercarriage = 0,
        Superstructure = 1,
        Boom = 2,
        Wheel = 3
    }

    public enum MachineSplitTier
    {
        NamedNodes = 1,
        ConnectedComponents = 2,
        CuttingPlanes = 3,
        RigidFallback = 4
    }

    /// <summary> Vertex format produced by <see cref="MachineModelLoader"/> (position, normal, RGB colour, UV). </summary>
    public struct MachineModelVertex
    {
        public Vector3 Pos;
        public Vector3 Normal;
        public Vector3 Color;
        public Vector2 UV;
    }

    /// <summary> One named or merged sub-mesh extracted from a GLB 2.0 file in Z-up right-handed metres. </summary>
    public sealed class GlbNodeMesh
    {
        public string Name { get; set; } = "";
        public List<MachineModelVertex> Vertices { get; } = new List<MachineModelVertex>();
        public List<uint> Indices { get; } = new List<uint>();
        public Vector3 BaseColor { get; set; } = new Vector3(0.85f, 0.65f, 0.12f);
        public int BaseColorImageIndex { get; set; } = -1;
    }

    /// <summary> Embedded texture payload extracted from a GLB binary chunk (no external URIs allowed). </summary>
    public sealed class GlbEmbeddedImage
    {
        public string MimeType { get; set; } = "";
        public byte[] Bytes { get; set; } = Array.Empty<byte>();
    }

    /// <summary> Parsed self-contained binary glTF 2.0 scene in Z-up coordinates. </summary>
    public sealed class GlbScene
    {
        public List<GlbNodeMesh> Nodes { get; } = new List<GlbNodeMesh>();
        public List<GlbEmbeddedImage> Images { get; } = new List<GlbEmbeddedImage>();
        public Vector3 BoundsMin { get; set; }
        public Vector3 BoundsMax { get; set; }
        public int TotalTriangles { get; set; }
        public int TotalVertices { get; set; }
    }

    /// <summary> Optional sidecar metadata guiding part naming, cutting planes, orientation, and seam-gap threshold. </summary>
    public sealed class MachineModelSidecar
    {
        public float YawOffsetDeg { get; set; } = 0f;
        public float? UniformScaleOverride { get; set; }
        /// <summary> Maximum allowed seam opening (m) across cut planes at boom pitch 0.34 rad before falling back to Tier 4 rigid. </summary>
        public double SeamGapLimitM { get; set; } = 0.5;
        /// <summary> Fractional height [0..1] separating undercarriage from superstructure for Tier 3 plane split. </summary>
        public float UndercarriageMaxZFrac { get; set; } = 0.14f;
        /// <summary> Fractional X along length [0..1] (minX..maxX) where the boom begins for Tier 3 plane split. </summary>
        public float BoomStartXFrac { get; set; } = 0.52f;
        /// <summary> Fractional X along length [0..1] (minX..maxX) where the bucket wheel begins for Tier 3 plane split. </summary>
        public float WheelStartXFrac { get; set; } = 0.86f;
        /// <summary> Optional explicit pivot coordinates (in scaled excavator local metres) for boom and wheel. </summary>
        public Vector3? BoomPivot { get; set; }
        public Vector3? WheelPivot { get; set; }
        public Dictionary<string, string> NodePartOverrides { get; set; } = new Dictionary<string, string>(StringComparer.OrdinalIgnoreCase);

        public const int MaxSidecarBytes = 256_000;

        public static MachineModelSidecar LoadFile(string path)
        {
            if (string.IsNullOrWhiteSpace(path)) return new MachineModelSidecar();
            var fi = new FileInfo(path);
            if (!fi.Exists) return new MachineModelSidecar();
            if (fi.Length > MaxSidecarBytes)
                throw new InvalidDataException($"Sidecar JSON file size ({fi.Length:N0} bytes) exceeds cap ({MaxSidecarBytes:N0} bytes).");
            return FromJson(File.ReadAllText(path));
        }

        public static MachineModelSidecar FromJson(string json)
        {
            if (string.IsNullOrWhiteSpace(json)) return new MachineModelSidecar();
            if (json.Length > MaxSidecarBytes) throw new InvalidDataException("Sidecar JSON too large.");
            try {
                var opts = new JsonSerializerOptions { PropertyNameCaseInsensitive = true, MaxDepth = 16 };
                var sc = JsonSerializer.Deserialize<MachineModelSidecar>(json, opts) ?? new MachineModelSidecar();
                if (!float.IsFinite(sc.YawOffsetDeg)) sc.YawOffsetDeg = 0f;
                if (sc.UniformScaleOverride.HasValue && (!float.IsFinite(sc.UniformScaleOverride.Value) || sc.UniformScaleOverride.Value <= 0f))
                    sc.UniformScaleOverride = null;
                if (!double.IsFinite(sc.SeamGapLimitM) || sc.SeamGapLimitM <= 0.0) sc.SeamGapLimitM = 0.5;
                if (!float.IsFinite(sc.UndercarriageMaxZFrac)) sc.UndercarriageMaxZFrac = 0.14f;
                if (!float.IsFinite(sc.BoomStartXFrac)) sc.BoomStartXFrac = 0.52f;
                if (!float.IsFinite(sc.WheelStartXFrac)) sc.WheelStartXFrac = 0.86f;
                return sc;
            } catch (JsonException ex) {
                throw new InvalidDataException("Malformed sidecar JSON: " + ex.Message, ex);
            }
        }
    }

    /// <summary> Mesh geometry of one articulated excavator part in its own pivot-local frame. </summary>
    public sealed class ArticulatedPartMesh
    {
        public MachinePartKind Kind { get; set; }
        public Vector3 Pivot { get; set; }
        public MachineModelVertex[] Vertices { get; set; } = Array.Empty<MachineModelVertex>();
        public uint[] Indices { get; set; } = Array.Empty<uint>();
        public int TriangleCount => Indices.Length / 3;
    }

    /// <summary> Complete scaled, split, and verified excavator model ready for DX11 upload. </summary>
    public sealed class LoadedExcavatorModel
    {
        public MachineSplitTier SplitTier { get; set; }
        public string SplitDiagnostic { get; set; } = "";
        public string ScaleWarning { get; set; } = "";
        public double MaxSeamGapAtMaxPitchM { get; set; }
        public float UniformScale { get; set; } = 1f;
        public Vector3 RawBoundsSize { get; set; }
        public Vector3 FittedBoundsSize { get; set; }
        public int TotalTriangles { get; set; }
        public Dictionary<MachinePartKind, ArticulatedPartMesh> Parts { get; } = new Dictionary<MachinePartKind, ArticulatedPartMesh>();
        public List<GlbEmbeddedImage> Images { get; } = new List<GlbEmbeddedImage>();
    }

    /// <summary> Verified CC0 external model catalogue entry (auto-download only for CC0 with pinned SHA-256). </summary>
    public sealed class ExternalCc0ModelEntry
    {
        public string Id { get; init; } = "";
        public string DisplayName { get; init; } = "";
        public string Licence { get; init; } = "CC0 1.0 Universal";
        public string AttributionNote { get; init; } = "";
        public string DownloadUrl { get; init; } = "";
        public string FileName { get; init; } = "";
        public string ExpectedSha256 { get; init; } = "";
    }

    /// <summary>
    /// Minimal in-house binary glTF 2.0 (.glb) reader, uniform scale fitter, 4-tier articulated part splitter,
    /// and SHA-256 pinned local model cache. Uses only BCL (<see cref="System.Text.Json"/>, <see cref="SHA256"/>)
    /// with strict untrusted-input caps and explicit refusals for unsupported extensions/features.
    /// </summary>
    public static class MachineModelLoader
    {
        public const uint GlbMagic = 0x46546C67u;     // "glTF"
        public const uint GlbVersion2 = 2u;
        public const uint ChunkJson = 0x4E4F534Au;    // "JSON"
        public const uint ChunkBin = 0x004E4942u;     // "BIN\0"

        public const int MaxFileBytes = 64 * 1024 * 1024;
        public const int MaxJsonBytes = 8 * 1024 * 1024;
        public const int MaxVertices = 2_000_000;
        public const int MaxIndices = 6_000_000;
        public const int MaxNodes = 4_096;
        public const int MaxNodeDepth = 64;
        public const int MaxPrimitives = 2_048;
        public const int MaxBufferViews = 16_384;
        public const int MaxAccessors = 16_384;
        public const int MaxImages = 256;
        public const int MaxEmbeddedImageBytes = 32 * 1024 * 1024;
        public const float MaxBoomPitchTestRad = 0.34f;
        public const double DefaultSeamGapLimitM = 0.5;
        public const double AspectRatioWarningThreshold = 0.15;

        /// <summary>
        /// Verified CC0 1.0 Universal excavator entry (Mint.gg, AI-generated, unauthenticated direct download).
        /// Procedural machines remain the default; this entry is strictly opt-in.
        /// </summary>
        public static readonly ExternalCc0ModelEntry MintCc0Excavator = new ExternalCc0ModelEntry {
            Id = "mint-bwe-cc0",
            DisplayName = "Mint.gg Bucket Wheel Excavator (CC0, AI-generated, 19.9k tris)",
            Licence = "CC0 1.0 Universal",
            AttributionNote = "AI-generated by Mint (mint.gg) and released under CC0 1.0 Universal.",
            DownloadUrl = "https://mint.gg/free-3d-models/download/bucket-wheel-excavator",
            FileName = "mint-bucket-wheel-excavator.glb",
            ExpectedSha256 = "BDC162401D2EE5BB54164577CA72453D98C2023A5184D3161D22EA734E03606C"
        };

        /// <summary> Default per-user local cache folder (%LocalAppData%\LigniteDesktop\models). </summary>
        public static string DefaultCacheDirectory()
            => Path.Combine(Environment.GetFolderPath(Environment.SpecialFolder.LocalApplicationData), "LigniteDesktop", "models");

        /// <summary> Loads and parses a GLB 2.0 file from disk with strict size caps. </summary>
        public static GlbScene LoadGlbFile(string path, int maxFileBytes = MaxFileBytes)
        {
            if (string.IsNullOrWhiteSpace(path)) throw new ArgumentException("Path is required.", nameof(path));
            var fi = new FileInfo(path);
            if (!fi.Exists) throw new FileNotFoundException("GLB file not found.", path);
            if (fi.Length > maxFileBytes)
                throw new InvalidDataException($"GLB file size ({fi.Length:N0} bytes) exceeds cap ({maxFileBytes:N0} bytes).");
            return ParseGlb(File.ReadAllBytes(path), maxFileBytes);
        }

        /// <summary>
        /// Parses a self-contained binary glTF 2.0 (.glb) buffer in memory and converts coordinates
        /// from glTF Y-up right-handed to LigniteDesktop Z-up right-handed metres.
        /// </summary>
        public static GlbScene ParseGlb(byte[] data, int maxFileBytes = MaxFileBytes)
        {
            if (data == null) throw new ArgumentNullException(nameof(data));
            if (data.Length > maxFileBytes)
                throw new InvalidDataException($"GLB size ({data.Length:N0} bytes) exceeds cap ({maxFileBytes:N0} bytes).");
            if (data.Length < 20)
                throw new InvalidDataException("GLB truncated: shorter than 20-byte header + chunk header.");

            uint magic = BitConverter.ToUInt32(data, 0);
            uint version = BitConverter.ToUInt32(data, 4);
            uint declaredLen = BitConverter.ToUInt32(data, 8);
            if (magic != GlbMagic)
                throw new InvalidDataException($"Invalid GLB magic 0x{magic:X8} (expected 0x{GlbMagic:X8} 'glTF').");
            if (version != GlbVersion2)
                throw new InvalidDataException($"Unsupported GLB version {version} (only glTF 2.0 is supported).");
            if (declaredLen < 20 || declaredLen > data.Length)
                throw new InvalidDataException($"GLB length header ({declaredLen}) is invalid or truncated (buffer has {data.Length} bytes).");

            // Chunk 0 must be JSON
            long pos = 12;
            uint jsonLen = BitConverter.ToUInt32(data, (int)pos);
            uint jsonType = BitConverter.ToUInt32(data, (int)pos + 4);
            pos += 8;
            if (jsonType != ChunkJson)
                throw new InvalidDataException($"First GLB chunk must be JSON (0x{ChunkJson:X8}), got 0x{jsonType:X8}.");
            if (jsonLen == 0 || jsonLen > MaxJsonBytes || pos + jsonLen > declaredLen)
                throw new InvalidDataException($"Invalid or truncated JSON chunk length ({jsonLen}).");

            ReadOnlyMemory<byte> jsonSlice = new ReadOnlyMemory<byte>(data, (int)pos, (int)jsonLen);
            pos += jsonLen;

            // Optional BIN chunk
            int binOffset = 0, binLength = 0;
            bool hasBin = false;
            while (pos + 8 <= declaredLen) {
                uint cLen = BitConverter.ToUInt32(data, (int)pos);
                uint cType = BitConverter.ToUInt32(data, (int)pos + 4);
                pos += 8;
                if (pos + cLen > declaredLen)
                    throw new InvalidDataException($"GLB chunk 0x{cType:X8} length ({cLen}) exceeds declared file length.");
                if (cType == ChunkBin && !hasBin) {
                    binOffset = (int)pos;
                    binLength = (int)cLen;
                    hasBin = true;
                }
                pos += cLen;
            }

            JsonDocument doc;
            try {
                doc = JsonDocument.Parse(jsonSlice, new JsonDocumentOptions {
                    MaxDepth = 64,
                    CommentHandling = JsonCommentHandling.Disallow
                });
            } catch (JsonException ex) {
                throw new InvalidDataException("Malformed glTF JSON chunk: " + ex.Message, ex);
            }

            using (doc) {
                var root = doc.RootElement;
                if (root.ValueKind != JsonValueKind.Object)
                    throw new InvalidDataException("glTF JSON root must be an object.");

                ValidateUnsupportedFeatures(root);

                var bufferViews = ParseBufferViews(root, binLength, hasBin);
                var accessors = ParseAccessors(root, bufferViews);
                int imageCount = root.TryGetProperty("images", out var imgCountEl) && imgCountEl.ValueKind == JsonValueKind.Array
                    ? imgCountEl.GetArrayLength() : 0;
                var materials = ParseMaterials(root, imageCount);
                var scene = new GlbScene();
                ExtractEmbeddedImages(root, bufferViews, data, binOffset, scene.Images);

                if (!root.TryGetProperty("meshes", out var meshesEl) || meshesEl.ValueKind != JsonValueKind.Array || meshesEl.GetArrayLength() == 0)
                    throw new InvalidDataException("glTF contains no meshes.");

                int meshCount = meshesEl.GetArrayLength();
                if (meshCount > MaxNodes)
                    throw new InvalidDataException($"glTF mesh count ({meshCount}) exceeds cap ({MaxNodes}).");
                var meshEls = new JsonElement[meshCount];
                for (int i = 0; i < meshCount; ++i) meshEls[i] = meshesEl[i];

                var nodeEls = new List<JsonElement>();
                if (root.TryGetProperty("nodes", out var nodesEl) && nodesEl.ValueKind == JsonValueKind.Array) {
                    if (nodesEl.GetArrayLength() > MaxNodes)
                        throw new InvalidDataException($"glTF node count ({nodesEl.GetArrayLength()}) exceeds cap ({MaxNodes}).");
                    foreach (var n in nodesEl.EnumerateArray()) {
                        if (n.ValueKind != JsonValueKind.Object)
                            throw new InvalidDataException("glTF node entry must be a JSON object.");
                        nodeEls.Add(n);
                    }
                }

                // Determine root node indices from default scene or all unparented nodes
                var rootNodes = new List<int>();
                if (nodeEls.Count > 0) {
                    if (root.TryGetProperty("scenes", out var scenesEl) && scenesEl.ValueKind == JsonValueKind.Array && scenesEl.GetArrayLength() > 0) {
                        int sIdx = root.TryGetProperty("scene", out var scIdxEl)
                            ? ReadInt32(scIdxEl, "scene") : 0;
                        if (sIdx < 0 || sIdx >= scenesEl.GetArrayLength())
                            throw new InvalidDataException($"glTF scene index {sIdx} out of range.");
                        var sc = scenesEl[sIdx];
                        if (sc.ValueKind == JsonValueKind.Object && sc.TryGetProperty("nodes", out var snEl) && snEl.ValueKind == JsonValueKind.Array) {
                            foreach (var ni in snEl.EnumerateArray()) {
                                int idx = ReadInt32(ni, "scene.nodes[]");
                                if (idx < 0 || idx >= nodeEls.Count)
                                    throw new InvalidDataException($"Scene node index {idx} out of range.");
                                rootNodes.Add(idx);
                            }
                        }
                    }
                    if (rootNodes.Count == 0) {
                        var hasParent = new bool[nodeEls.Count];
                        foreach (var n in nodeEls) {
                            if (n.TryGetProperty("children", out var ch) && ch.ValueKind == JsonValueKind.Array)
                                foreach (var c in ch.EnumerateArray()) {
                                    int ci = ReadInt32(c, "node.children[]");
                                    if (ci >= 0 && ci < hasParent.Length) hasParent[ci] = true;
                                }
                        }
                        for (int i = 0; i < nodeEls.Count; ++i)
                            if (!hasParent[i]) rootNodes.Add(i);
                    }
                }

                // Y-up -> Z-up right-handed basis change: (x, y, z) -> (x, -z, y), det = +1
                var yUpToZUp = new Matrix4x4(
                    1f, 0f, 0f, 0f,
                    0f, 0f, 1f, 0f,
                    0f, -1f, 0f, 0f,
                    0f, 0f, 0f, 1f);

                int totalVerts = 0, totalIndices = 0, totalPrims = 0, visitedNodes = 0;
                var activePath = new HashSet<int>();

                void WalkNode(int nodeIdx, Matrix4x4 parentWorld, int depth)
                {
                    if (++visitedNodes > MaxNodes)
                        throw new InvalidDataException($"glTF visited node count exceeds cap ({MaxNodes}) — possible DAG expansion.");
                    if (depth > MaxNodeDepth)
                        throw new InvalidDataException($"glTF node hierarchy depth exceeds {MaxNodeDepth}.");
                    if (!activePath.Add(nodeIdx))
                        throw new InvalidDataException("glTF node hierarchy contains a cycle.");
                    try {
                        var node = nodeEls[nodeIdx];
                        if (node.TryGetProperty("skin", out _))
                            throw new InvalidDataException("Unsupported glTF feature: skinned meshes (skins) are not supported.");

                        Matrix4x4 local = ReadNodeTransform(node);
                        Matrix4x4 world = local * parentWorld;
                        string nodeName = node.TryGetProperty("name", out var nm) && nm.ValueKind == JsonValueKind.String
                            ? (nm.GetString() ?? $"node_{nodeIdx}")
                            : $"node_{nodeIdx}";

                        if (node.TryGetProperty("mesh", out var meshIdxEl)) {
                            int mi = ReadInt32(meshIdxEl, "node.mesh");
                            if (mi < 0 || mi >= meshCount)
                                throw new InvalidDataException($"Node '{nodeName}' references mesh {mi} out of range.");
                            var gm = ExtractMesh(meshEls[mi], nodeName, world * yUpToZUp, accessors, bufferViews, materials, data, binOffset,
                                ref totalVerts, ref totalIndices, ref totalPrims);
                            if (gm.Indices.Count > 0) scene.Nodes.Add(gm);
                        }

                        if (node.TryGetProperty("children", out var chEl) && chEl.ValueKind == JsonValueKind.Array) {
                            foreach (var c in chEl.EnumerateArray()) {
                                int ci = ReadInt32(c, "node.children[]");
                                if (ci < 0 || ci >= nodeEls.Count)
                                    throw new InvalidDataException($"Child node index {ci} out of range.");
                                WalkNode(ci, world, depth + 1);
                            }
                        }
                    } finally {
                        activePath.Remove(nodeIdx);
                    }
                }

                if (rootNodes.Count > 0) {
                    foreach (int rn in rootNodes) WalkNode(rn, Matrix4x4.Identity, 0);
                } else {
                    for (int mi = 0; mi < meshCount; ++mi) {
                        var gm = ExtractMesh(meshEls[mi], $"mesh_{mi}", yUpToZUp, accessors, bufferViews, materials, data, binOffset,
                            ref totalVerts, ref totalIndices, ref totalPrims);
                        if (gm.Indices.Count > 0) scene.Nodes.Add(gm);
                    }
                }

                if (scene.Nodes.Count == 0 || totalIndices == 0)
                    throw new InvalidDataException("glTF scene contains no triangle geometry.");

                Vector3 bMin = new Vector3(float.PositiveInfinity);
                Vector3 bMax = new Vector3(float.NegativeInfinity);
                foreach (var n in scene.Nodes) {
                    foreach (var v in n.Vertices) {
                        bMin = Vector3.Min(bMin, v.Pos);
                        bMax = Vector3.Max(bMax, v.Pos);
                    }
                }
                scene.BoundsMin = bMin;
                scene.BoundsMax = bMax;
                scene.TotalVertices = totalVerts;
                scene.TotalTriangles = totalIndices / 3;
                return scene;
            }
        }

        /// <summary>
        /// Fits a parsed <see cref="GlbScene"/> uniformly to <paramref name="spec"/> and runs the 4-tier
        /// part splitter (NamedNodes -> ConnectedComponents -> CuttingPlanes with seam-gap kill rule -> RigidFallback).
        /// </summary>
        public static LoadedExcavatorModel FitAndSplitExcavator(GlbScene scene, ExcavatorSpec spec, MachineModelSidecar sidecar = null)
        {
            if (scene == null) throw new ArgumentNullException(nameof(scene));
            spec ??= ExcavatorSpec.Bagger288;
            sidecar ??= new MachineModelSidecar();

            Vector3 rawSize = scene.BoundsMax - scene.BoundsMin;
            float horizX = MathF.Max(1e-5f, rawSize.X);
            float horizY = MathF.Max(1e-5f, rawSize.Y);
            float rawZ = MathF.Max(1e-5f, rawSize.Z);

            // Auto-orient longest horizontal axis along +X (unless overridden by sidecar)
            float yawRad = sidecar.YawOffsetDeg * MathF.PI / 180f;
            if (MathF.Abs(sidecar.YawOffsetDeg) < 1e-4f && horizY > horizX * 1.05f)
                yawRad = MathF.PI * 0.5f;

            // Compute rotated raw bounds
            Matrix4x4 rotZ = Matrix4x4.CreateRotationZ(yawRad);
            Vector3 rMin = new Vector3(float.PositiveInfinity);
            Vector3 rMax = new Vector3(float.NegativeInfinity);
            foreach (var n in scene.Nodes) {
                foreach (var v in n.Vertices) {
                    Vector3 p = Vector3.Transform(v.Pos, rotZ);
                    rMin = Vector3.Min(rMin, p);
                    rMax = Vector3.Max(rMax, p);
                }
            }

            Vector3 rotSize = rMax - rMin;
            float maxLen = MathF.Max(1e-4f, rotSize.X);
            float scale = sidecar.UniformScaleOverride.HasValue && sidecar.UniformScaleOverride.Value > 0f
                ? sidecar.UniformScaleOverride.Value
                : (float)spec.Length / maxLen;

            // Uniform scale + translate so bottom Z = 0 and horizontal center = (0, 0)
            Vector3 centerOffset = new Vector3((rMin.X + rMax.X) * 0.5f, (rMin.Y + rMax.Y) * 0.5f, rMin.Z);
            var scaledNodes = new List<GlbNodeMesh>(scene.Nodes.Count);
            Vector3 fMin = new Vector3(float.PositiveInfinity);
            Vector3 fMax = new Vector3(float.NegativeInfinity);
            foreach (var n in scene.Nodes) {
                var sn = new GlbNodeMesh { Name = n.Name, BaseColor = n.BaseColor, BaseColorImageIndex = n.BaseColorImageIndex };
                foreach (var v in n.Vertices) {
                    Vector3 p = (Vector3.Transform(v.Pos, rotZ) - centerOffset) * scale;
                    Vector3 nrm = Vector3.TransformNormal(v.Normal, rotZ);
                    float nl = nrm.Length();
                    nrm = nl > 1e-6f ? nrm / nl : Vector3.UnitZ;
                    sn.Vertices.Add(new MachineModelVertex { Pos = p, Normal = nrm, Color = v.Color, UV = v.UV });
                    fMin = Vector3.Min(fMin, p);
                    fMax = Vector3.Max(fMax, p);
                }
                sn.Indices.AddRange(n.Indices);
                scaledNodes.Add(sn);
            }

            Vector3 fittedSize = fMax - fMin;
            string scaleWarning = CheckAspectRatioWarning(fittedSize, spec);

            var result = new LoadedExcavatorModel {
                UniformScale = scale,
                RawBoundsSize = rotSize,
                FittedBoundsSize = fittedSize,
                ScaleWarning = scaleWarning,
                TotalTriangles = scene.TotalTriangles
            };
            result.Images.AddRange(scene.Images);

            // Default articulation pivots matching procedural excavator coordinates
            float hubZ = (float)spec.Wheel * 0.5f + 1f;
            Vector3 defaultBoomPivot = sidecar.BoomPivot ?? new Vector3(4f, 0f, MathF.Min(30f, fittedSize.Z * 0.35f));
            Vector3 defaultWheelPivot = sidecar.WheelPivot ?? new Vector3(fMax.X - (float)spec.Wheel * 0.5f, 0f, hubZ);

            // Tier 1: Named glTF nodes
            if (TrySplitTier1NamedNodes(scaledNodes, sidecar, defaultBoomPivot, defaultWheelPivot, result))
                return result;

            // Flatten all vertices & triangles for Tiers 2, 3, and 4
            FlattenNodes(scaledNodes, out var allVerts, out var allIndices);

            // Tier 2: Connected components
            if (TrySplitTier2ConnectedComponents(allVerts, allIndices, fMin, fMax, sidecar, defaultBoomPivot, defaultWheelPivot, result))
                return result;

            // Tier 3: Sidecar / proportional cutting planes with mandatory 0.5 m seam-gap kill rule at pitch 0.34 rad
            if (TrySplitTier3CuttingPlanes(allVerts, allIndices, fMin, fMax, sidecar, defaultBoomPivot, defaultWheelPivot, result, out double gapM, out string tier3Note))
                return result;

            // Tier 4: Rigid fallback (no torn joints)
            BuildTier4Rigid(allVerts, allIndices, result, gapM, tier3Note);
            return result;
        }

        static string CheckAspectRatioWarning(Vector3 fitted, ExcavatorSpec spec)
        {
            double specHL = spec.Height / Math.Max(1.0, spec.Length);
            double specWL = spec.Width / Math.Max(1.0, spec.Length);
            double modHL = fitted.Z / Math.Max(1.0, fitted.X);
            double modWL = fitted.Y / Math.Max(1.0, fitted.X);
            double errH = Math.Abs(modHL - specHL) / Math.Max(1e-6, specHL);
            double errW = Math.Abs(modWL - specWL) / Math.Max(1e-6, specWL);
            if (errH > AspectRatioWarningThreshold || errW > AspectRatioWarningThreshold) {
                return FormattableString.Invariant($"Aspect ratio differs from {spec.Name} by >15% (fitted {fitted.X:F1}x{fitted.Y:F1}x{fitted.Z:F1} m vs spec {spec.Length:F0}x{spec.Width:F0}x{spec.Height:F0} m; uniform scale kept).");
            }
            return "";
        }

        static bool TrySplitTier1NamedNodes(
            List<GlbNodeMesh> nodes,
            MachineModelSidecar sidecar,
            Vector3 boomPivot,
            Vector3 wheelPivot,
            LoadedExcavatorModel dst)
        {
            if (nodes.Count < 2) return false;
            var buckets = new Dictionary<MachinePartKind, List<GlbNodeMesh>>();
            int matchedCount = 0;
            foreach (var n in nodes) {
                if (TryClassifyNodeName(n.Name, sidecar, out MachinePartKind kind)) {
                    matchedCount++;
                    if (!buckets.TryGetValue(kind, out var list)) { list = new List<GlbNodeMesh>(); buckets[kind] = list; }
                    list.Add(n);
                }
            }
            if (matchedCount != nodes.Count) return false;
            if (!buckets.ContainsKey(MachinePartKind.Superstructure) || !buckets.ContainsKey(MachinePartKind.Boom) || !buckets.ContainsKey(MachinePartKind.Wheel))
                return false;

            // Derive tight pivots from actual boom/wheel node bounds when sidecar didn't specify explicit pivots
            Vector3 bp = sidecar.BoomPivot ?? EstimateBoomPivot(buckets[MachinePartKind.Boom], boomPivot);
            Vector3 wp = sidecar.WheelPivot ?? EstimatePartCentroid(buckets[MachinePartKind.Wheel], wheelPivot);

            foreach (MachinePartKind kind in Enum.GetValues<MachinePartKind>()) {
                Vector3 piv = kind == MachinePartKind.Boom ? bp : kind == MachinePartKind.Wheel ? wp : Vector3.Zero;
                if (buckets.TryGetValue(kind, out var list))
                    dst.Parts[kind] = MergeNodesIntoPart(kind, list, piv);
                else
                    dst.Parts[kind] = new ArticulatedPartMesh { Kind = kind, Pivot = piv };
            }
            dst.SplitTier = MachineSplitTier.NamedNodes;
            dst.MaxSeamGapAtMaxPitchM = 0.0;
            dst.SplitDiagnostic = $"Tier 1 (named glTF nodes): {nodes.Count} nodes mapped cleanly across {buckets.Count} parts.";
            return true;
        }

        static bool TryClassifyNodeName(string name, MachineModelSidecar sidecar, out MachinePartKind kind)
        {
            kind = MachinePartKind.Superstructure;
            if (string.IsNullOrWhiteSpace(name)) return false;
            if (sidecar?.NodePartOverrides != null && sidecar.NodePartOverrides.TryGetValue(name, out string ov) && Enum.TryParse(ov, true, out kind))
                return true;
            string low = name.ToLowerInvariant();
            if (low.Contains("boom") || low.Contains("ausleger") || low.Contains("arm")) { kind = MachinePartKind.Boom; return true; }
            if (low.Contains("wheel") || low.Contains("bucket") || low.Contains("schaufelrad")) { kind = MachinePartKind.Wheel; return true; }
            if (low.Contains("under") || low.Contains("crawler") || low.Contains("track") || low.Contains("chassis") || low.Contains("fahrwerk")) { kind = MachinePartKind.Undercarriage; return true; }
            if (low.Contains("super") || low.Contains("house") || low.Contains("tower") || low.Contains("pylon") || low.Contains("cab") || low.Contains("oberwagen") || low.Contains("counterweight")) { kind = MachinePartKind.Superstructure; return true; }
            return false;
        }

        static Vector3 EstimateBoomPivot(List<GlbNodeMesh> boomNodes, Vector3 fallback)
        {
            Vector3 min = new Vector3(float.PositiveInfinity), max = new Vector3(float.NegativeInfinity);
            foreach (var n in boomNodes)
                foreach (var v in n.Vertices) { min = Vector3.Min(min, v.Pos); max = Vector3.Max(max, v.Pos); }
            if (!float.IsFinite(min.X)) return fallback;
            return new Vector3(min.X, (min.Y + max.Y) * 0.5f, (min.Z + max.Z) * 0.5f);
        }

        static Vector3 EstimatePartCentroid(List<GlbNodeMesh> nodes, Vector3 fallback)
        {
            Vector3 min = new Vector3(float.PositiveInfinity), max = new Vector3(float.NegativeInfinity);
            foreach (var n in nodes)
                foreach (var v in n.Vertices) { min = Vector3.Min(min, v.Pos); max = Vector3.Max(max, v.Pos); }
            if (!float.IsFinite(min.X)) return fallback;
            return (min + max) * 0.5f;
        }

        static bool TrySplitTier2ConnectedComponents(
            MachineModelVertex[] verts,
            uint[] indices,
            Vector3 fMin,
            Vector3 fMax,
            MachineModelSidecar sidecar,
            Vector3 boomPivot,
            Vector3 wheelPivot,
            LoadedExcavatorModel dst)
        {
            int triCount = indices.Length / 3;
            if (triCount < 4) return false;

            // Weld vertices spatially (1 mm tolerance) so disconnected UV seams still count as one component
            int[] weldId = WeldVertices(verts, 1e-3f);
            int[] parent = new int[triCount];
            for (int i = 0; i < triCount; ++i) parent[i] = i;
            int Find(int x) { while (parent[x] != x) { parent[x] = parent[parent[x]]; x = parent[x]; } return x; }
            void Union(int a, int b) { a = Find(a); b = Find(b); if (a != b) parent[a] = b; }

            var firstTriByVert = new Dictionary<int, int>(verts.Length);
            for (int t = 0; t < triCount; ++t) {
                for (int k = 0; k < 3; ++k) {
                    int w = weldId[indices[t * 3 + k]];
                    if (firstTriByVert.TryGetValue(w, out int other)) Union(t, other);
                    else firstTriByVert[w] = t;
                }
            }

            var comps = new Dictionary<int, List<int>>();
            for (int t = 0; t < triCount; ++t) {
                int r = Find(t);
                if (!comps.TryGetValue(r, out var list)) { list = new List<int>(); comps[r] = list; }
                list.Add(t);
            }
            if (comps.Count < 4) return false;

            float spanX = MathF.Max(1e-3f, fMax.X - fMin.X);
            float spanZ = MathF.Max(1e-3f, fMax.Z - fMin.Z);
            float underZ = fMin.Z + spanZ * sidecar.UndercarriageMaxZFrac;
            float boomX = fMin.X + spanX * sidecar.BoomStartXFrac;
            float wheelX = fMin.X + spanX * sidecar.WheelStartXFrac;

            var triPart = new MachinePartKind[triCount];
            var counts = new int[4];
            foreach (var kv in comps) {
                Vector3 cSum = Vector3.Zero;
                foreach (int t in kv.Value) {
                    Vector3 c = (verts[indices[t * 3]].Pos + verts[indices[t * 3 + 1]].Pos + verts[indices[t * 3 + 2]].Pos) / 3f;
                    cSum += c;
                }
                Vector3 cent = cSum / kv.Value.Count;
                MachinePartKind pk = ClassifyPointByPlanes(cent, underZ, boomX, wheelX);
                foreach (int t in kv.Value) triPart[t] = pk;
                counts[(int)pk] += kv.Value.Count;
            }

            if (counts[(int)MachinePartKind.Undercarriage] == 0
                || counts[(int)MachinePartKind.Superstructure] == 0
                || counts[(int)MachinePartKind.Boom] == 0
                || counts[(int)MachinePartKind.Wheel] == 0)
                return false;

            BuildPartsFromTriAssignment(verts, indices, triPart, sidecar, boomPivot, wheelPivot, dst);
            dst.SplitTier = MachineSplitTier.ConnectedComponents;
            dst.MaxSeamGapAtMaxPitchM = 0.0;
            dst.SplitDiagnostic = $"Tier 2 (connected components): {comps.Count} components assigned across all 4 parts with 0 cut seams.";
            return true;
        }

        static bool TrySplitTier3CuttingPlanes(
            MachineModelVertex[] verts,
            uint[] indices,
            Vector3 fMin,
            Vector3 fMax,
            MachineModelSidecar sidecar,
            Vector3 boomPivot,
            Vector3 wheelPivot,
            LoadedExcavatorModel dst,
            out double maxSeamGapM,
            out string note)
        {
            int triCount = indices.Length / 3;
            float spanX = MathF.Max(1e-3f, fMax.X - fMin.X);
            float spanZ = MathF.Max(1e-3f, fMax.Z - fMin.Z);
            float underZ = fMin.Z + spanZ * sidecar.UndercarriageMaxZFrac;
            float boomX = fMin.X + spanX * sidecar.BoomStartXFrac;
            float wheelX = fMin.X + spanX * sidecar.WheelStartXFrac;

            var triPart = new MachinePartKind[triCount];
            var counts = new int[4];
            for (int t = 0; t < triCount; ++t) {
                Vector3 cent = (verts[indices[t * 3]].Pos + verts[indices[t * 3 + 1]].Pos + verts[indices[t * 3 + 2]].Pos) / 3f;
                MachinePartKind pk = ClassifyPointByPlanes(cent, underZ, boomX, wheelX);
                triPart[t] = pk;
                counts[(int)pk]++;
            }

            // Compute boom pivot on the cutting plane (centroid of Boom-Superstructure seam vertices if present)
            int[] weldId = WeldVertices(verts, 1e-3f);
            Vector3 bp = sidecar.BoomPivot ?? EstimateSeamPivot(verts, indices, triPart, weldId, MachinePartKind.Superstructure, MachinePartKind.Boom, boomPivot);

            // Measure seam gap across every vertex shared between a boom-pitching part (Boom/Wheel) and a non-pitching part (Superstructure/Undercarriage)
            // when the boom pitches by MaxBoomPitchTestRad (0.34 rad) around bp.
            maxSeamGapM = MeasureMaxSeamGapAtPitch(verts, indices, triPart, weldId, bp, MaxBoomPitchTestRad);

            double limitM = sidecar.SeamGapLimitM > 0.0 ? sidecar.SeamGapLimitM : DefaultSeamGapLimitM;
            bool allNonEmpty = counts[(int)MachinePartKind.Superstructure] > 0 && counts[(int)MachinePartKind.Boom] > 0 && counts[(int)MachinePartKind.Wheel] > 0;

            if (!allNonEmpty) {
                note = FormattableString.Invariant($"Tier 3 cutting planes rejected (missing required part: U={counts[0]}, S={counts[1]}, B={counts[2]}, W={counts[3]}); fell back to Tier 4 rigid.");
                return false;
            }
            if (maxSeamGapM > limitM) {
                note = FormattableString.Invariant($"Tier 3 cutting planes rejected by kill rule: seam gap {maxSeamGapM:F2} m at boom pitch {MaxBoomPitchTestRad:F2} rad exceeds {limitM:F2} m limit; fell back to Tier 4 rigid.");
                return false;
            }

            BuildPartsFromTriAssignment(verts, indices, triPart, sidecar, bp, wheelPivot, dst);
            dst.SplitTier = MachineSplitTier.CuttingPlanes;
            dst.MaxSeamGapAtMaxPitchM = maxSeamGapM;
            note = FormattableString.Invariant($"Tier 3 (cutting planes): max seam gap {maxSeamGapM:F3} m <= {limitM:F2} m at boom pitch {MaxBoomPitchTestRad:F2} rad.");
            dst.SplitDiagnostic = note;
            return true;
        }

        static void BuildTier4Rigid(MachineModelVertex[] verts, uint[] indices, LoadedExcavatorModel dst, double maxSeamGapM, string reason)
        {
            dst.Parts.Clear();
            dst.Parts[MachinePartKind.Undercarriage] = new ArticulatedPartMesh { Kind = MachinePartKind.Undercarriage, Pivot = Vector3.Zero };
            dst.Parts[MachinePartKind.Superstructure] = new ArticulatedPartMesh { Kind = MachinePartKind.Superstructure, Pivot = Vector3.Zero, Vertices = verts, Indices = indices };
            dst.Parts[MachinePartKind.Boom] = new ArticulatedPartMesh { Kind = MachinePartKind.Boom, Pivot = Vector3.Zero };
            dst.Parts[MachinePartKind.Wheel] = new ArticulatedPartMesh { Kind = MachinePartKind.Wheel, Pivot = Vector3.Zero };
            dst.SplitTier = MachineSplitTier.RigidFallback;
            dst.MaxSeamGapAtMaxPitchM = maxSeamGapM;
            dst.SplitDiagnostic = string.IsNullOrEmpty(reason) ? "Tier 4 (rigid fallback)." : reason;
        }

        static MachinePartKind ClassifyPointByPlanes(Vector3 p, float underZ, float boomX, float wheelX)
        {
            if (p.Z <= underZ && p.X < boomX) return MachinePartKind.Undercarriage;
            if (p.X >= wheelX) return MachinePartKind.Wheel;
            if (p.X >= boomX) return MachinePartKind.Boom;
            return MachinePartKind.Superstructure;
        }

        static Vector3 EstimateSeamPivot(
            MachineModelVertex[] verts,
            uint[] indices,
            MachinePartKind[] triPart,
            int[] weldId,
            MachinePartKind a,
            MachinePartKind b,
            Vector3 fallback)
        {
            var maskByWeld = new Dictionary<int, int>();
            int triCount = indices.Length / 3;
            for (int t = 0; t < triCount; ++t) {
                int bit = 1 << (int)triPart[t];
                for (int k = 0; k < 3; ++k) {
                    int w = weldId[indices[t * 3 + k]];
                    maskByWeld[w] = (maskByWeld.TryGetValue(w, out int m) ? m : 0) | bit;
                }
            }
            int want = (1 << (int)a) | (1 << (int)b);
            Vector3 sum = Vector3.Zero;
            int cnt = 0;
            var seen = new HashSet<int>();
            for (int i = 0; i < verts.Length; ++i) {
                int w = weldId[i];
                if (!seen.Add(w)) continue;
                if (maskByWeld.TryGetValue(w, out int m) && (m & want) == want) {
                    sum += verts[i].Pos;
                    cnt++;
                }
            }
            return cnt > 0 ? sum / cnt : fallback;
        }

        /// <summary>
        /// Computes the maximum opening distance (m) at welded seam vertices shared between a boom-pitching part
        /// (Boom/Wheel) and a non-pitching part (Superstructure/Undercarriage) when rotated by <paramref name="pitchRad"/>
        /// around <paramref name="boomPivot"/>.
        /// </summary>
        public static double MeasureMaxSeamGapAtPitch(
            MachineModelVertex[] verts,
            uint[] indices,
            MachinePartKind[] triPart,
            int[] weldId,
            Vector3 boomPivot,
            float pitchRad)
        {
            var maskByWeld = new Dictionary<int, int>();
            int triCount = indices.Length / 3;
            for (int t = 0; t < triCount; ++t) {
                int bit = 1 << (int)triPart[t];
                for (int k = 0; k < 3; ++k) {
                    int w = weldId[indices[t * 3 + k]];
                    maskByWeld[w] = (maskByWeld.TryGetValue(w, out int m) ? m : 0) | bit;
                }
            }
            const int fixedMask = (1 << (int)MachinePartKind.Undercarriage) | (1 << (int)MachinePartKind.Superstructure);
            const int pitchingMask = (1 << (int)MachinePartKind.Boom) | (1 << (int)MachinePartKind.Wheel);

            Matrix4x4 rot = Matrix4x4.CreateRotationY(pitchRad);
            double maxGap = 0.0;
            var seen = new HashSet<int>();
            for (int i = 0; i < verts.Length; ++i) {
                int w = weldId[i];
                if (!seen.Add(w)) continue;
                if (maskByWeld.TryGetValue(w, out int m) && (m & fixedMask) != 0 && (m & pitchingMask) != 0) {
                    Vector3 rel = verts[i].Pos - boomPivot;
                    Vector3 rotated = boomPivot + Vector3.Transform(rel, rot);
                    double gap = Vector3.Distance(verts[i].Pos, rotated);
                    if (gap > maxGap) maxGap = gap;
                }
            }
            return maxGap;
        }

        static void BuildPartsFromTriAssignment(
            MachineModelVertex[] verts,
            uint[] indices,
            MachinePartKind[] triPart,
            MachineModelSidecar sidecar,
            Vector3 boomPivot,
            Vector3 wheelPivot,
            LoadedExcavatorModel dst)
        {
            var partVerts = new List<MachineModelVertex>[4];
            var partIdx = new List<uint>[4];
            var remap = new Dictionary<uint, uint>[4];
            for (int p = 0; p < 4; ++p) {
                partVerts[p] = new List<MachineModelVertex>();
                partIdx[p] = new List<uint>();
                remap[p] = new Dictionary<uint, uint>();
            }
            int triCount = indices.Length / 3;
            for (int t = 0; t < triCount; ++t) {
                int p = (int)triPart[t];
                for (int k = 0; k < 3; ++k) {
                    uint srcIdx = indices[t * 3 + k];
                    if (!remap[p].TryGetValue(srcIdx, out uint dstIdx)) {
                        dstIdx = (uint)partVerts[p].Count;
                        remap[p][srcIdx] = dstIdx;
                        partVerts[p].Add(verts[srcIdx]);
                    }
                    partIdx[p].Add(dstIdx);
                }
            }

            // Refine wheel pivot to actual wheel centroid if not provided by sidecar
            Vector3 wp = wheelPivot;
            if (!sidecar.WheelPivot.HasValue && partVerts[(int)MachinePartKind.Wheel].Count > 0) {
                Vector3 mn = new Vector3(float.PositiveInfinity), mx = new Vector3(float.NegativeInfinity);
                foreach (var v in partVerts[(int)MachinePartKind.Wheel]) { mn = Vector3.Min(mn, v.Pos); mx = Vector3.Max(mx, v.Pos); }
                wp = (mn + mx) * 0.5f;
            }

            for (int p = 0; p < 4; ++p) {
                var kind = (MachinePartKind)p;
                Vector3 piv = kind == MachinePartKind.Boom ? boomPivot : kind == MachinePartKind.Wheel ? wp : Vector3.Zero;
                var arr = partVerts[p].ToArray();
                if (piv != Vector3.Zero) {
                    for (int i = 0; i < arr.Length; ++i) arr[i].Pos -= piv;
                }
                dst.Parts[kind] = new ArticulatedPartMesh { Kind = kind, Pivot = piv, Vertices = arr, Indices = partIdx[p].ToArray() };
            }
        }

        static ArticulatedPartMesh MergeNodesIntoPart(MachinePartKind kind, List<GlbNodeMesh> nodes, Vector3 pivot)
        {
            var vs = new List<MachineModelVertex>();
            var ix = new List<uint>();
            foreach (var n in nodes) {
                uint baseV = (uint)vs.Count;
                foreach (var v in n.Vertices) {
                    var copy = v;
                    copy.Pos -= pivot;
                    vs.Add(copy);
                }
                foreach (uint i in n.Indices) ix.Add(baseV + i);
            }
            return new ArticulatedPartMesh { Kind = kind, Pivot = pivot, Vertices = vs.ToArray(), Indices = ix.ToArray() };
        }

        static void FlattenNodes(List<GlbNodeMesh> nodes, out MachineModelVertex[] verts, out uint[] indices)
        {
            var vs = new List<MachineModelVertex>();
            var ix = new List<uint>();
            foreach (var n in nodes) {
                uint baseV = (uint)vs.Count;
                vs.AddRange(n.Vertices);
                foreach (uint i in n.Indices) ix.Add(baseV + i);
            }
            verts = vs.ToArray();
            indices = ix.ToArray();
        }

        static int[] WeldVertices(MachineModelVertex[] verts, float tol)
        {
            float inv = 1f / MathF.Max(1e-6f, tol);
            var map = new Dictionary<(long, long, long), int>(verts.Length);
            var ids = new int[verts.Length];
            int next = 0;
            for (int i = 0; i < verts.Length; ++i) {
                var key = (
                    (long)MathF.Round(verts[i].Pos.X * inv),
                    (long)MathF.Round(verts[i].Pos.Y * inv),
                    (long)MathF.Round(verts[i].Pos.Z * inv));
                if (!map.TryGetValue(key, out int id)) { id = next++; map[key] = id; }
                ids[i] = id;
            }
            return ids;
        }

        // ---- SHA-256 pinned local cache (CC0 auto-download only) ----

        public static string ComputeSha256Hex(byte[] data)
        {
            using var sha = SHA256.Create();
            return Convert.ToHexString(sha.ComputeHash(data));
        }

        public static string ComputeFileSha256Hex(string path)
        {
            using var fs = File.OpenRead(path);
            using var sha = SHA256.Create();
            return Convert.ToHexString(sha.ComputeHash(fs));
        }

        public static bool VerifyFileSha256(string path, string expectedSha256Hex)
        {
            if (string.IsNullOrWhiteSpace(path) || !File.Exists(path) || string.IsNullOrWhiteSpace(expectedSha256Hex))
                return false;
            string actual = ComputeFileSha256Hex(path);
            return string.Equals(actual, expectedSha256Hex.Trim(), StringComparison.OrdinalIgnoreCase);
        }

        /// <summary>
        /// Downloads a CC0 GLB over HTTPS into <paramref name="cacheDir"/> only if its streamed payload stays within
        /// <paramref name="maxBytes"/> and matches <paramref name="expectedSha256Hex"/>. Does not follow redirects to
        /// other hosts (only same host or strict subdomains of <paramref name="url"/> over HTTPS, max 3 hops). On hash
        /// mismatch, cross-host redirect, or size-cap overflow, any temporary file is deleted and an
        /// <see cref="InvalidDataException"/> is thrown.
        /// </summary>
        public static Task<string> DownloadVerifiedCc0Async(
            Uri url,
            string expectedSha256Hex,
            string cacheFileName,
            string cacheDir = null,
            HttpMessageHandler httpHandler = null,
            int maxBytes = MaxFileBytes,
            CancellationToken ct = default)
            => DownloadVerifiedCc0CoreAsync(url, expectedSha256Hex, cacheFileName, cacheDir, httpHandler, maxBytes, allowLoopbackHttp: false, ct);

        /// <summary> Test-only entry point that permits loopback HTTP (<c>http://127.0.0.1</c> / <c>localhost</c>) for local stub servers. </summary>
        internal static Task<string> DownloadVerifiedCc0ForTestsAsync(
            Uri url,
            string expectedSha256Hex,
            string cacheFileName,
            string cacheDir = null,
            HttpMessageHandler httpHandler = null,
            int maxBytes = MaxFileBytes,
            CancellationToken ct = default)
            => DownloadVerifiedCc0CoreAsync(url, expectedSha256Hex, cacheFileName, cacheDir, httpHandler, maxBytes, allowLoopbackHttp: true, ct);

        internal static bool IsAllowedRedirectHost(Uri origin, Uri target)
        {
            if (origin == null || target == null) return false;
            string oh = origin.Host;
            string th = target.Host;
            if (string.IsNullOrEmpty(oh) || string.IsNullOrEmpty(th)) return false;
            if (string.Equals(oh, th, StringComparison.OrdinalIgnoreCase)) return true;
            // Allow strict subdomains for DNS hosts (e.g. mint.gg -> cdn.mint.gg), never for IP addresses or loopback
            if (origin.HostNameType != UriHostNameType.Dns || target.HostNameType != UriHostNameType.Dns) return false;
            if (origin.IsLoopback || target.IsLoopback) return false;
            return th.EndsWith("." + oh, StringComparison.OrdinalIgnoreCase);
        }

        static void ValidateDownloadUri(Uri uri, bool allowLoopbackHttp)
        {
            bool isHttps = string.Equals(uri.Scheme, "https", StringComparison.OrdinalIgnoreCase);
            bool isAllowedTestLoopback = allowLoopbackHttp && uri.IsLoopback && string.Equals(uri.Scheme, "http", StringComparison.OrdinalIgnoreCase);
            if (!isHttps && !isAllowedTestLoopback)
                throw new InvalidDataException($"Refused download scheme '{uri.Scheme}': only HTTPS is allowed.");
        }

        static async Task<string> DownloadVerifiedCc0CoreAsync(
            Uri url,
            string expectedSha256Hex,
            string cacheFileName,
            string cacheDir,
            HttpMessageHandler httpHandler,
            int maxBytes,
            bool allowLoopbackHttp,
            CancellationToken ct)
        {
            if (url == null) throw new ArgumentNullException(nameof(url));
            ValidateDownloadUri(url, allowLoopbackHttp);
            if (string.IsNullOrWhiteSpace(expectedSha256Hex))
                throw new ArgumentException("Pinned SHA-256 hash is required for auto-download.", nameof(expectedSha256Hex));
            if (string.IsNullOrWhiteSpace(cacheFileName) || cacheFileName.IndexOfAny(new[] { '/', '\\' }) >= 0 || cacheFileName.Contains(".."))
                throw new ArgumentException("Cache filename must be a single safe filename.", nameof(cacheFileName));

            string dir = string.IsNullOrWhiteSpace(cacheDir) ? DefaultCacheDirectory() : cacheDir;
            Directory.CreateDirectory(dir);
            string targetPath = Path.Combine(dir, cacheFileName);

            if (File.Exists(targetPath) && VerifyFileSha256(targetPath, expectedSha256Hex))
                return targetPath;

            string tmpPath = targetPath + "." + Guid.NewGuid().ToString("N") + ".tmp";
            HttpClientHandler ownedHandler = httpHandler == null ? new HttpClientHandler { AllowAutoRedirect = false } : null;
            using var client = ownedHandler != null
                ? new HttpClient(ownedHandler, disposeHandler: true)
                : new HttpClient(httpHandler, disposeHandler: false);
            client.Timeout = TimeSpan.FromSeconds(60);

            try {
                const int maxRedirects = 3;
                Uri currentUri = url;
                HttpResponseMessage resp = null;
                try {
                    for (int hop = 0; ; ++hop) {
                        resp = await client.GetAsync(currentUri, HttpCompletionOption.ResponseHeadersRead, ct).ConfigureAwait(false);
                        int code = (int)resp.StatusCode;
                        if (code == 301 || code == 302 || code == 303 || code == 307 || code == 308) {
                            Uri loc = resp.Headers.Location;
                            resp.Dispose();
                            resp = null;
                            if (loc == null)
                                throw new InvalidDataException($"Refused HTTP {code} redirect without Location header.");
                            Uri nextUri = loc.IsAbsoluteUri ? loc : new Uri(currentUri, loc);
                            ValidateDownloadUri(nextUri, allowLoopbackHttp);
                            if (!IsAllowedRedirectHost(url, nextUri))
                                throw new InvalidDataException($"Refused cross-host redirect from '{url.Host}' to '{nextUri.Host}'.");
                            if (hop >= maxRedirects)
                                throw new InvalidDataException($"Refused download: exceeded maximum redirect hops ({maxRedirects}).");
                            currentUri = nextUri;
                            continue;
                        }
                        break;
                    }

                    // Also guard against any custom HttpMessageHandler that followed a redirect internally
                    Uri finalUri = resp.RequestMessage?.RequestUri ?? currentUri;
                    ValidateDownloadUri(finalUri, allowLoopbackHttp);
                    if (!IsAllowedRedirectHost(url, finalUri))
                        throw new InvalidDataException($"Refused cross-host redirect from '{url.Host}' to '{finalUri.Host}'.");

                    resp.EnsureSuccessStatusCode();
                    if (resp.Content.Headers.ContentLength.HasValue && resp.Content.Headers.ContentLength.Value > maxBytes)
                        throw new InvalidDataException($"Remote GLB Content-Length ({resp.Content.Headers.ContentLength.Value:N0}) exceeds cap ({maxBytes:N0}).");

                    using var netStream = await resp.Content.ReadAsStreamAsync(ct).ConfigureAwait(false);
                    using var hasher = IncrementalHash.CreateHash(HashAlgorithmName.SHA256);
                    long total = 0;
                    byte[] buf = new byte[65536];
                    using (var fs = File.Create(tmpPath)) {
                        int n;
                        while ((n = await netStream.ReadAsync(buf, 0, buf.Length, ct).ConfigureAwait(false)) > 0) {
                            total += n;
                            if (total > maxBytes)
                                throw new InvalidDataException($"Downloaded GLB exceeded cap ({maxBytes:N0} bytes).");
                            hasher.AppendData(buf, 0, n);
                            await fs.WriteAsync(buf, 0, n, ct).ConfigureAwait(false);
                        }
                    }
                    string actualHash = Convert.ToHexString(hasher.GetHashAndReset());
                    if (!string.Equals(actualHash, expectedSha256Hex.Trim(), StringComparison.OrdinalIgnoreCase))
                        throw new InvalidDataException($"SHA-256 mismatch for '{cacheFileName}': expected {expectedSha256Hex.Trim()}, got {actualHash}.");

                    File.Move(tmpPath, targetPath, overwrite: true);
                    return targetPath;
                } finally {
                    resp?.Dispose();
                }
            } catch {
                try { if (File.Exists(tmpPath)) File.Delete(tmpPath); } catch { }
                throw;
            }
        }

        // ---- glTF 2.0 binary/JSON parsing internals ----

        readonly struct BufferViewInfo
        {
            public readonly int Buffer, ByteOffset, ByteLength, ByteStride;
            public BufferViewInfo(int buffer, int offset, int length, int stride) { Buffer = buffer; ByteOffset = offset; ByteLength = length; ByteStride = stride; }
        }

        readonly struct AccessorInfo
        {
            public readonly int BufferView, ByteOffset, ComponentType, Count;
            public readonly string Type;
            public AccessorInfo(int bv, int offset, int compType, int count, string type) { BufferView = bv; ByteOffset = offset; ComponentType = compType; Count = count; Type = type; }
        }

        readonly struct MaterialInfo
        {
            public readonly Vector3 BaseColor;
            public readonly int BaseColorImageIndex;
            public MaterialInfo(Vector3 color, int imgIdx) { BaseColor = color; BaseColorImageIndex = imgIdx; }
        }

        static void ValidateUnsupportedFeatures(JsonElement root)
        {
            void CheckExtArray(string propName)
            {
                if (!root.TryGetProperty(propName, out var arr)) return;
                if (arr.ValueKind != JsonValueKind.Array)
                    throw new InvalidDataException($"glTF '{propName}' must be an array.");
                foreach (var e in arr.EnumerateArray()) {
                    if (e.ValueKind != JsonValueKind.String)
                        throw new InvalidDataException($"glTF '{propName}' entries must be strings.");
                    string name = e.GetString() ?? "";
                    if (name == "KHR_draco_mesh_compression")
                        throw new InvalidDataException("Unsupported glTF extension: KHR_draco_mesh_compression (Draco-compressed GLB is not supported).");
                    if (name == "EXT_meshopt_compression")
                        throw new InvalidDataException("Unsupported glTF extension: EXT_meshopt_compression (meshopt-compressed GLB is not supported).");
                }
            }
            CheckExtArray("extensionsRequired");
            CheckExtArray("extensionsUsed");

            if (root.TryGetProperty("skins", out var skins) && skins.ValueKind == JsonValueKind.Array && skins.GetArrayLength() > 0)
                throw new InvalidDataException("Unsupported glTF feature: skinned meshes (skins) are not supported.");

            if (root.TryGetProperty("buffers", out var buffers) && buffers.ValueKind == JsonValueKind.Array) {
                foreach (var b in buffers.EnumerateArray()) {
                    if (b.ValueKind != JsonValueKind.Object)
                        throw new InvalidDataException("glTF buffer entry must be an object.");
                    if (b.TryGetProperty("uri", out var uri)) {
                        if (uri.ValueKind != JsonValueKind.String || !string.IsNullOrEmpty(uri.GetString()))
                            throw new InvalidDataException("Unsupported glTF external URI in buffers: only self-contained binary GLB buffers are allowed.");
                    }
                }
            }
            if (root.TryGetProperty("images", out var images) && images.ValueKind == JsonValueKind.Array) {
                foreach (var img in images.EnumerateArray()) {
                    if (img.ValueKind != JsonValueKind.Object)
                        throw new InvalidDataException("glTF image entry must be an object.");
                    if (img.TryGetProperty("uri", out var uri)) {
                        if (uri.ValueKind != JsonValueKind.String || !string.IsNullOrEmpty(uri.GetString()))
                            throw new InvalidDataException("Unsupported glTF external URI in images: only self-contained binary GLB images are allowed.");
                    }
                }
            }
        }

        static int ReadInt32(JsonElement el, string fieldName)
        {
            if (el.ValueKind != JsonValueKind.Number || !el.TryGetInt32(out int v))
                throw new InvalidDataException($"glTF field '{fieldName}' must be a 32-bit integer.");
            return v;
        }

        static float ReadSingle(JsonElement el, string fieldName)
        {
            if (el.ValueKind != JsonValueKind.Number || !el.TryGetSingle(out float v) || !float.IsFinite(v))
                throw new InvalidDataException($"glTF field '{fieldName}' must be a finite number.");
            return v;
        }

        static JsonElement RequireProperty(JsonElement obj, string propName, string context)
        {
            if (obj.ValueKind != JsonValueKind.Object || !obj.TryGetProperty(propName, out var val))
                throw new InvalidDataException($"glTF {context} missing required property '{propName}'.");
            return val;
        }

        static BufferViewInfo[] ParseBufferViews(JsonElement root, int binLength, bool hasBin)
        {
            if (!root.TryGetProperty("bufferViews", out var arr) || arr.ValueKind != JsonValueKind.Array)
                return Array.Empty<BufferViewInfo>();
            int n = arr.GetArrayLength();
            if (n > MaxBufferViews)
                throw new InvalidDataException($"glTF bufferViews count ({n}) exceeds cap ({MaxBufferViews}).");
            var list = new BufferViewInfo[n];
            for (int i = 0; i < n; ++i) {
                var bv = arr[i];
                if (bv.ValueKind != JsonValueKind.Object)
                    throw new InvalidDataException($"glTF bufferView {i} must be an object.");
                if (bv.TryGetProperty("extensions", out var exts) && exts.ValueKind == JsonValueKind.Object && exts.TryGetProperty("EXT_meshopt_compression", out _))
                    throw new InvalidDataException("Unsupported glTF extension: EXT_meshopt_compression on bufferView.");
                int buffer = bv.TryGetProperty("buffer", out var bEl) ? ReadInt32(bEl, "bufferView.buffer") : 0;
                int offset = bv.TryGetProperty("byteOffset", out var oEl) ? ReadInt32(oEl, "bufferView.byteOffset") : 0;
                int length = ReadInt32(RequireProperty(bv, "byteLength", $"bufferView[{i}]"), "bufferView.byteLength");
                int stride = 0;
                if (bv.TryGetProperty("byteStride", out var sEl)) {
                    stride = ReadInt32(sEl, "bufferView.byteStride");
                    if (stride < 4 || stride > 252 || (stride % 4) != 0)
                        throw new InvalidDataException($"glTF bufferView {i} byteStride ({stride}) must be between 4 and 252 and a multiple of 4.");
                }
                if (buffer != 0 || !hasBin)
                    throw new InvalidDataException($"glTF bufferView {i} references missing BIN chunk (buffer={buffer}).");
                if (offset < 0 || length < 0 || (long)offset + length > binLength)
                    throw new InvalidDataException($"glTF bufferView {i} out of BIN chunk bounds (offset={offset}, len={length}, bin={binLength}).");
                list[i] = new BufferViewInfo(buffer, offset, length, stride);
            }
            return list;
        }

        static AccessorInfo[] ParseAccessors(JsonElement root, BufferViewInfo[] bufferViews)
        {
            if (!root.TryGetProperty("accessors", out var arr) || arr.ValueKind != JsonValueKind.Array)
                return Array.Empty<AccessorInfo>();
            int n = arr.GetArrayLength();
            if (n > MaxAccessors)
                throw new InvalidDataException($"glTF accessors count ({n}) exceeds cap ({MaxAccessors}).");
            var list = new AccessorInfo[n];
            for (int i = 0; i < n; ++i) {
                var ac = arr[i];
                if (ac.ValueKind != JsonValueKind.Object)
                    throw new InvalidDataException($"glTF accessor {i} must be an object.");
                if (ac.TryGetProperty("sparse", out _))
                    throw new InvalidDataException("Unsupported glTF feature: sparse accessors are not supported.");
                if (!ac.TryGetProperty("bufferView", out var bvEl))
                    throw new InvalidDataException($"glTF accessor {i} has no bufferView (zero-initialized accessors are not supported).");
                int bv = ReadInt32(bvEl, "accessor.bufferView");
                if (bv < 0 || bv >= bufferViews.Length)
                    throw new InvalidDataException($"glTF accessor {i} bufferView {bv} out of range.");
                int offset = ac.TryGetProperty("byteOffset", out var oEl) ? ReadInt32(oEl, "accessor.byteOffset") : 0;
                int compType = ReadInt32(RequireProperty(ac, "componentType", $"accessor[{i}]"), "accessor.componentType");
                int count = ReadInt32(RequireProperty(ac, "count", $"accessor[{i}]"), "accessor.count");
                var typeEl = RequireProperty(ac, "type", $"accessor[{i}]");
                string type = typeEl.ValueKind == JsonValueKind.String ? (typeEl.GetString() ?? "") : "";
                if (offset < 0 || count < 0)
                    throw new InvalidDataException($"glTF accessor {i} has negative offset or count.");
                list[i] = new AccessorInfo(bv, offset, compType, count, type);
            }
            return list;
        }

        static MaterialInfo[] ParseMaterials(JsonElement root, int imageCount)
        {
            var texToImage = new List<int>();
            if (root.TryGetProperty("textures", out var texArr) && texArr.ValueKind == JsonValueKind.Array) {
                if (texArr.GetArrayLength() > MaxImages * 4)
                    throw new InvalidDataException($"glTF textures count exceeds cap ({MaxImages * 4}).");
                int tIdxCheck = 0;
                foreach (var t in texArr.EnumerateArray()) {
                    if (t.ValueKind != JsonValueKind.Object)
                        throw new InvalidDataException($"glTF texture {tIdxCheck} must be an object.");
                    int srcImg = -1;
                    if (t.TryGetProperty("source", out var src)) {
                        srcImg = ReadInt32(src, "texture.source");
                        if (srcImg < 0 || srcImg >= imageCount)
                            throw new InvalidDataException($"glTF texture {tIdxCheck} source image index {srcImg} out of range (images={imageCount}).");
                    }
                    texToImage.Add(srcImg);
                    tIdxCheck++;
                }
            }
            if (!root.TryGetProperty("materials", out var arr) || arr.ValueKind != JsonValueKind.Array)
                return Array.Empty<MaterialInfo>();
            int n = arr.GetArrayLength();
            if (n > MaxNodes)
                throw new InvalidDataException($"glTF materials count ({n}) exceeds cap ({MaxNodes}).");
            var list = new MaterialInfo[n];
            for (int i = 0; i < n; ++i) {
                Vector3 col = new Vector3(0.82f, 0.68f, 0.18f);
                int imgIdx = -1;
                if (arr[i].ValueKind == JsonValueKind.Object && arr[i].TryGetProperty("pbrMetallicRoughness", out var pbr) && pbr.ValueKind == JsonValueKind.Object) {
                    if (pbr.TryGetProperty("baseColorFactor", out var bcf) && bcf.ValueKind == JsonValueKind.Array && bcf.GetArrayLength() >= 3) {
                        col = new Vector3(
                            Math.Clamp(ReadSingle(bcf[0], "baseColorFactor[0]"), 0f, 1f),
                            Math.Clamp(ReadSingle(bcf[1], "baseColorFactor[1]"), 0f, 1f),
                            Math.Clamp(ReadSingle(bcf[2], "baseColorFactor[2]"), 0f, 1f));
                    }
                    if (pbr.TryGetProperty("baseColorTexture", out var bct) && bct.ValueKind == JsonValueKind.Object
                        && bct.TryGetProperty("index", out var ti)) {
                        int tIdx = ReadInt32(ti, "baseColorTexture.index");
                        if (tIdx < 0 || tIdx >= texToImage.Count)
                            throw new InvalidDataException($"glTF material {i} baseColorTexture index {tIdx} out of range (textures={texToImage.Count}).");
                        imgIdx = texToImage[tIdx];
                        if (imgIdx >= imageCount)
                            throw new InvalidDataException($"glTF material {i} resolved image index {imgIdx} out of range (images={imageCount}).");
                    }
                }
                list[i] = new MaterialInfo(col, imgIdx);
            }
            return list;
        }

        static void ExtractEmbeddedImages(JsonElement root, BufferViewInfo[] bufferViews, byte[] data, int binOffset, List<GlbEmbeddedImage> dst)
        {
            if (!root.TryGetProperty("images", out var arr) || arr.ValueKind != JsonValueKind.Array) return;
            if (arr.GetArrayLength() > MaxImages)
                throw new InvalidDataException($"glTF image count ({arr.GetArrayLength()}) exceeds cap ({MaxImages}).");
            long totalImgBytes = 0;
            foreach (var img in arr.EnumerateArray()) {
                if (img.ValueKind != JsonValueKind.Object)
                    throw new InvalidDataException("glTF image entry must be an object.");
                string mime = img.TryGetProperty("mimeType", out var m) && m.ValueKind == JsonValueKind.String ? (m.GetString() ?? "") : "";
                if (img.TryGetProperty("bufferView", out var bvEl)) {
                    int bvi = ReadInt32(bvEl, "image.bufferView");
                    if (bvi < 0 || bvi >= bufferViews.Length)
                        throw new InvalidDataException($"glTF image bufferView {bvi} out of range.");
                    var bv = bufferViews[bvi];
                    totalImgBytes += bv.ByteLength;
                    if (totalImgBytes > MaxEmbeddedImageBytes)
                        throw new InvalidDataException($"Embedded GLB image payload exceeds cap ({MaxEmbeddedImageBytes:N0} bytes).");
                    byte[] copy = new byte[bv.ByteLength];
                    Buffer.BlockCopy(data, binOffset + bv.ByteOffset, copy, 0, bv.ByteLength);
                    dst.Add(new GlbEmbeddedImage { MimeType = mime, Bytes = copy });
                } else {
                    dst.Add(new GlbEmbeddedImage { MimeType = mime, Bytes = Array.Empty<byte>() });
                }
            }
        }

        static Matrix4x4 ReadNodeTransform(JsonElement node)
        {
            if (node.TryGetProperty("matrix", out var mEl) && mEl.ValueKind == JsonValueKind.Array && mEl.GetArrayLength() == 16) {
                float[] m = new float[16];
                for (int i = 0; i < 16; ++i)
                    m[i] = ReadSingle(mEl[i], $"node.matrix[{i}]");
                // glTF stores column-major matrices; System.Numerics.Matrix4x4 uses row-vector convention (transpose)
                return new Matrix4x4(
                    m[0], m[1], m[2], m[3],
                    m[4], m[5], m[6], m[7],
                    m[8], m[9], m[10], m[11],
                    m[12], m[13], m[14], m[15]);
            }

            Vector3 t = Vector3.Zero;
            if (node.TryGetProperty("translation", out var tEl) && tEl.ValueKind == JsonValueKind.Array && tEl.GetArrayLength() == 3)
                t = new Vector3(ReadSingle(tEl[0], "translation[0]"), ReadSingle(tEl[1], "translation[1]"), ReadSingle(tEl[2], "translation[2]"));

            Quaternion r = Quaternion.Identity;
            if (node.TryGetProperty("rotation", out var rEl) && rEl.ValueKind == JsonValueKind.Array && rEl.GetArrayLength() == 4) {
                var q = new Quaternion(ReadSingle(rEl[0], "rotation[0]"), ReadSingle(rEl[1], "rotation[1]"), ReadSingle(rEl[2], "rotation[2]"), ReadSingle(rEl[3], "rotation[3]"));
                float ql = q.Length();
                if (!float.IsFinite(ql) || ql < 1e-6f)
                    throw new InvalidDataException("glTF node rotation quaternion has zero length.");
                r = Quaternion.Normalize(q);
            }

            Vector3 s = Vector3.One;
            if (node.TryGetProperty("scale", out var sEl) && sEl.ValueKind == JsonValueKind.Array && sEl.GetArrayLength() == 3)
                s = new Vector3(ReadSingle(sEl[0], "scale[0]"), ReadSingle(sEl[1], "scale[1]"), ReadSingle(sEl[2], "scale[2]"));

            return Matrix4x4.CreateScale(s) * Matrix4x4.CreateFromQuaternion(r) * Matrix4x4.CreateTranslation(t);
        }

        static GlbNodeMesh ExtractMesh(
            JsonElement meshEl,
            string nodeName,
            Matrix4x4 world,
            AccessorInfo[] accessors,
            BufferViewInfo[] bufferViews,
            MaterialInfo[] materials,
            byte[] data,
            int binOffset,
            ref int totalVerts,
            ref int totalIndices,
            ref int totalPrims)
        {
            var result = new GlbNodeMesh { Name = nodeName };
            if (meshEl.ValueKind != JsonValueKind.Object || !meshEl.TryGetProperty("primitives", out var prims) || prims.ValueKind != JsonValueKind.Array)
                return result;

            bool negativeDet = world.GetDeterminant() < 0f;

            foreach (var prim in prims.EnumerateArray()) {
                if (prim.ValueKind != JsonValueKind.Object)
                    throw new InvalidDataException("glTF mesh primitive must be an object.");
                if (++totalPrims > MaxPrimitives)
                    throw new InvalidDataException($"glTF primitive count exceeds cap ({MaxPrimitives}).");

                if (prim.TryGetProperty("extensions", out var exts) && exts.ValueKind == JsonValueKind.Object) {
                    if (exts.TryGetProperty("KHR_draco_mesh_compression", out _))
                        throw new InvalidDataException("Unsupported glTF extension: KHR_draco_mesh_compression on primitive.");
                    if (exts.TryGetProperty("EXT_meshopt_compression", out _))
                        throw new InvalidDataException("Unsupported glTF extension: EXT_meshopt_compression on primitive.");
                }

                int mode = prim.TryGetProperty("mode", out var modeEl) ? ReadInt32(modeEl, "primitive.mode") : 4;
                if (mode != 4) continue; // Only TRIANGLES (mode 4)

                var attrs = RequireProperty(prim, "attributes", "primitive");
                if (attrs.ValueKind != JsonValueKind.Object || !attrs.TryGetProperty("POSITION", out var posAccEl))
                    throw new InvalidDataException("glTF mesh primitive missing POSITION attribute.");

                int posAccIdx = ReadInt32(posAccEl, "attributes.POSITION");
                int remainingVertBudget = MaxVertices - totalVerts;
                Vector3[] positions = ReadVec3Float(accessors, bufferViews, data, binOffset, posAccIdx, "POSITION", remainingVertBudget);
                int vCount = positions.Length;
                if (vCount == 0) continue;

                totalVerts += vCount;

                Vector3[] normals = attrs.TryGetProperty("NORMAL", out var nrmAccEl)
                    ? ReadVec3Float(accessors, bufferViews, data, binOffset, ReadInt32(nrmAccEl, "attributes.NORMAL"), "NORMAL", vCount)
                    : null;
                if (normals != null && normals.Length != vCount)
                    throw new InvalidDataException("glTF NORMAL accessor count does not match POSITION count.");

                Vector2[] uvs = attrs.TryGetProperty("TEXCOORD_0", out var uvAccEl)
                    ? ReadVec2Float(accessors, bufferViews, data, binOffset, ReadInt32(uvAccEl, "attributes.TEXCOORD_0"), vCount)
                    : null;

                Vector3[] colors = attrs.TryGetProperty("COLOR_0", out var colAccEl)
                    ? ReadColorAccessor(accessors, bufferViews, data, binOffset, ReadInt32(colAccEl, "attributes.COLOR_0"), vCount)
                    : null;

                Vector3 matColor = new Vector3(0.82f, 0.68f, 0.18f);
                if (prim.TryGetProperty("material", out var matIdxEl)) {
                    int mi = ReadInt32(matIdxEl, "primitive.material");
                    if (mi >= 0 && mi < materials.Length) {
                        matColor = materials[mi].BaseColor;
                        result.BaseColor = matColor;
                        if (result.BaseColorImageIndex < 0) result.BaseColorImageIndex = materials[mi].BaseColorImageIndex;
                    }
                }

                int remainingIdxBudget = MaxIndices - totalIndices;
                uint[] primIndices;
                if (prim.TryGetProperty("indices", out var idxAccEl)) {
                    primIndices = ReadIndices(accessors, bufferViews, data, binOffset, ReadInt32(idxAccEl, "primitive.indices"), vCount, remainingIdxBudget);
                } else {
                    int tc = (vCount / 3) * 3;
                    if (tc > remainingIdxBudget)
                        throw new InvalidDataException($"glTF index count ({totalIndices + tc:N0}) exceeds cap ({MaxIndices:N0}).");
                    primIndices = new uint[tc];
                    for (int i = 0; i < tc; ++i) primIndices[i] = (uint)i;
                }
                if (primIndices.Length % 3 != 0)
                    throw new InvalidDataException("glTF triangle index count is not a multiple of 3.");

                totalIndices += primIndices.Length;

                uint baseV = (uint)result.Vertices.Count;
                for (int i = 0; i < vCount; ++i) {
                    Vector3 wp = Vector3.Transform(positions[i], world);
                    if (!float.IsFinite(wp.X) || !float.IsFinite(wp.Y) || !float.IsFinite(wp.Z))
                        throw new InvalidDataException("glTF vertex transformed to non-finite coordinates.");
                    Vector3 wn = Vector3.UnitZ;
                    if (normals != null) {
                        wn = Vector3.TransformNormal(normals[i], world);
                        float len = wn.Length();
                        wn = len > 1e-6f ? wn / len : Vector3.UnitZ;
                    }
                    Vector3 vc = colors != null ? colors[i] * matColor : matColor;
                    Vector2 uv = uvs != null && i < uvs.Length ? uvs[i] : Vector2.Zero;
                    result.Vertices.Add(new MachineModelVertex { Pos = wp, Normal = wn, Color = vc, UV = uv });
                }

                for (int i = 0; i < primIndices.Length; i += 3) {
                    uint i0 = baseV + primIndices[i];
                    uint i1 = baseV + primIndices[negativeDet ? i + 2 : i + 1];
                    uint i2 = baseV + primIndices[negativeDet ? i + 1 : i + 2];
                    result.Indices.Add(i0);
                    result.Indices.Add(i1);
                    result.Indices.Add(i2);
                    if (normals == null) {
                        Vector3 fn = Vector3.Cross(result.Vertices[(int)i1].Pos - result.Vertices[(int)i0].Pos,
                            result.Vertices[(int)i2].Pos - result.Vertices[(int)i0].Pos);
                        float fl = fn.Length();
                        fn = fl > 1e-6f ? fn / fl : Vector3.UnitZ;
                        SetVertexNormal(result.Vertices, (int)i0, fn);
                        SetVertexNormal(result.Vertices, (int)i1, fn);
                        SetVertexNormal(result.Vertices, (int)i2, fn);
                    }
                }
            }
            return result;
        }

        static void SetVertexNormal(List<MachineModelVertex> verts, int idx, Vector3 n)
        {
            var v = verts[idx];
            v.Normal = n;
            verts[idx] = v;
        }

        static void ValidateAccessorSpan(AccessorInfo ac, BufferViewInfo bv, int elemBytes, out long start, out long stride)
        {
            stride = bv.ByteStride > 0 ? bv.ByteStride : elemBytes;
            if (stride < elemBytes)
                throw new InvalidDataException($"glTF bufferView stride ({stride}) smaller than element size ({elemBytes}).");
            start = (long)bv.ByteOffset + ac.ByteOffset;
            if (ac.Count == 0) return;
            long endRel = (long)ac.ByteOffset + (long)(ac.Count - 1) * stride + elemBytes;
            if (endRel > bv.ByteLength)
                throw new InvalidDataException($"glTF accessor exceeds bufferView bounds ({endRel} > {bv.ByteLength}).");
        }

        static Vector3[] ReadVec3Float(AccessorInfo[] accessors, BufferViewInfo[] bufferViews, byte[] data, int binOffset, int accIdx, string attrName, int maxAllowedCount)
        {
            if (accIdx < 0 || accIdx >= accessors.Length) throw new InvalidDataException($"glTF {attrName} accessor {accIdx} out of range.");
            var ac = accessors[accIdx];
            if (ac.ComponentType != 5126 || ac.Type != "VEC3")
                throw new InvalidDataException($"glTF {attrName} accessor must be FLOAT VEC3 (got comp={ac.ComponentType}, type={ac.Type}).");
            if (ac.Count > maxAllowedCount)
                throw new InvalidDataException($"glTF {attrName} vertex count ({ac.Count:N0}) exceeds remaining cap ({maxAllowedCount:N0}).");
            ValidateAccessorSpan(ac, bufferViews[ac.BufferView], 12, out long relStart, out long stride);
            var arr = new Vector3[ac.Count];
            for (int i = 0; i < ac.Count; ++i) {
                int o = checked((int)((long)binOffset + relStart + (long)i * stride));
                float x = BitConverter.ToSingle(data, o);
                float y = BitConverter.ToSingle(data, o + 4);
                float z = BitConverter.ToSingle(data, o + 8);
                if (!float.IsFinite(x) || !float.IsFinite(y) || !float.IsFinite(z))
                    throw new InvalidDataException($"glTF {attrName} contains non-finite float at vertex {i}.");
                arr[i] = new Vector3(x, y, z);
            }
            return arr;
        }

        static Vector2[] ReadVec2Float(AccessorInfo[] accessors, BufferViewInfo[] bufferViews, byte[] data, int binOffset, int accIdx, int expectedCount)
        {
            if (accIdx < 0 || accIdx >= accessors.Length) return null;
            var ac = accessors[accIdx];
            if (ac.ComponentType != 5126 || ac.Type != "VEC2" || ac.Count != expectedCount) return null;
            ValidateAccessorSpan(ac, bufferViews[ac.BufferView], 8, out long relStart, out long stride);
            var arr = new Vector2[ac.Count];
            for (int i = 0; i < ac.Count; ++i) {
                int o = checked((int)((long)binOffset + relStart + (long)i * stride));
                float u = BitConverter.ToSingle(data, o);
                float v = BitConverter.ToSingle(data, o + 4);
                arr[i] = new Vector2(float.IsFinite(u) ? u : 0f, float.IsFinite(v) ? v : 0f);
            }
            return arr;
        }

        static Vector3[] ReadColorAccessor(AccessorInfo[] accessors, BufferViewInfo[] bufferViews, byte[] data, int binOffset, int accIdx, int expectedCount)
        {
            if (accIdx < 0 || accIdx >= accessors.Length) return null;
            var ac = accessors[accIdx];
            if (ac.Count != expectedCount) return null;
            int comps = ac.Type == "VEC3" ? 3 : ac.Type == "VEC4" ? 4 : 0;
            if (comps == 0) return null;
            int compBytes = ac.ComponentType == 5126 ? 4 : ac.ComponentType == 5123 ? 2 : ac.ComponentType == 5121 ? 1 : 0;
            if (compBytes == 0) return null;
            ValidateAccessorSpan(ac, bufferViews[ac.BufferView], comps * compBytes, out long relStart, out long stride);
            var arr = new Vector3[ac.Count];
            for (int i = 0; i < ac.Count; ++i) {
                int o = checked((int)((long)binOffset + relStart + (long)i * stride));
                float r, g, b;
                if (ac.ComponentType == 5126) {
                    r = BitConverter.ToSingle(data, o); g = BitConverter.ToSingle(data, o + 4); b = BitConverter.ToSingle(data, o + 8);
                    if (!float.IsFinite(r) || !float.IsFinite(g) || !float.IsFinite(b))
                        throw new InvalidDataException($"glTF COLOR_0 contains non-finite float at vertex {i}.");
                } else if (ac.ComponentType == 5123) {
                    r = BitConverter.ToUInt16(data, o) / 65535f; g = BitConverter.ToUInt16(data, o + 2) / 65535f; b = BitConverter.ToUInt16(data, o + 4) / 65535f;
                } else {
                    r = data[o] / 255f; g = data[o + 1] / 255f; b = data[o + 2] / 255f;
                }
                arr[i] = new Vector3(Math.Clamp(r, 0f, 1f), Math.Clamp(g, 0f, 1f), Math.Clamp(b, 0f, 1f));
            }
            return arr;
        }

        static uint[] ReadIndices(AccessorInfo[] accessors, BufferViewInfo[] bufferViews, byte[] data, int binOffset, int accIdx, int vertexCount, int maxAllowedCount)
        {
            if (accIdx < 0 || accIdx >= accessors.Length) throw new InvalidDataException($"glTF indices accessor {accIdx} out of range.");
            var ac = accessors[accIdx];
            if (ac.Type != "SCALAR") throw new InvalidDataException($"glTF indices accessor must be SCALAR (got {ac.Type}).");
            if (ac.Count > maxAllowedCount)
                throw new InvalidDataException($"glTF index count ({ac.Count:N0}) exceeds remaining cap ({maxAllowedCount:N0}).");
            int elemBytes = ac.ComponentType switch { 5121 => 1, 5123 => 2, 5125 => 4, _ => throw new InvalidDataException($"Unsupported glTF index componentType {ac.ComponentType}.") };
            ValidateAccessorSpan(ac, bufferViews[ac.BufferView], elemBytes, out long relStart, out long stride);
            var arr = new uint[ac.Count];
            for (int i = 0; i < ac.Count; ++i) {
                int o = checked((int)((long)binOffset + relStart + (long)i * stride));
                uint v = ac.ComponentType switch {
                    5121 => data[o],
                    5123 => BitConverter.ToUInt16(data, o),
                    _ => BitConverter.ToUInt32(data, o)
                };
                if (v >= (uint)vertexCount)
                    throw new InvalidDataException($"glTF index {v} out of range for {vertexCount} vertices.");
                arr[i] = v;
            }
            return arr;
        }
    }
}
