// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
#nullable enable

using System;
using System.Collections.Generic;
using System.IO;
using System.Text.Json.Nodes;
using SharpGLTF.Memory;
using SharpGLTF.Schema2;
using SharpGLTF.Transforms;
using SharpGLTF.Validation;
using SysMat4 = System.Numerics.Matrix4x4;
using SysQuat = System.Numerics.Quaternion;
using SysVec2 = System.Numerics.Vector2;
using SysVec3 = System.Numerics.Vector3;
using SysVec4 = System.Numerics.Vector4;

namespace g3.SharpGLTF
{
    /// <summary>
    /// Immutable embedded image payload extracted from or exported to a glTF 2.0 / GLB scene.
    /// </summary>
    public sealed class GltfTextureAsset
    {
        private readonly byte[] _bytes;

        /// <summary> Display name or original filename of the texture image. </summary>
        public string Name { get; }

        /// <summary> MIME type of the encoded image bytes (for example, <c>"image/png"</c>). </summary>
        public string MimeType { get; }

        /// <summary> Size of the encoded image payload in bytes. </summary>
        public int ByteLength => _bytes.Length;

        /// <summary>
        /// Construct a texture asset, taking a defensive copy of <paramref name="bytes"/>.
        /// </summary>
        public GltfTextureAsset(string name, string mimeType, byte[] bytes)
        {
            if (bytes == null)
                throw new ArgumentNullException(nameof(bytes));
            Name = name ?? string.Empty;
            MimeType = string.IsNullOrEmpty(mimeType) ? "application/octet-stream" : mimeType;
            _bytes = new byte[bytes.Length];
            if (bytes.Length > 0)
                System.Buffer.BlockCopy(bytes, 0, _bytes, 0, bytes.Length);
        }

        /// <summary>
        /// Return an independent copy of the encoded image bytes.
        /// </summary>
        public byte[] GetBytes()
        {
            byte[] copy = new byte[_bytes.Length];
            if (_bytes.Length > 0)
                System.Buffer.BlockCopy(_bytes, 0, copy, 0, _bytes.Length);
            return copy;
        }
    }

    /// <summary>
    /// A single mesh node in a <see cref="GltfMeshScene"/> with its world-space transform (relative to
    /// <see cref="GltfMeshScene.OriginOffset"/>) and optional PBR material assignments.
    /// </summary>
    public sealed class GltfSceneNode
    {
        /// <summary> Node name (may be empty). </summary>
        public string Name { get; set; }

        /// <summary>
        /// Rigid world transform relative to <see cref="GltfMeshScene.OriginOffset"/>. When a loaded glTF node carries
        /// non-unit scale, shear, or reflection, the linear component is baked into <see cref="Mesh"/> vertices.
        /// </summary>
        public Frame3d Transform { get; set; }

        /// <summary> Geometry mesh belonging to this node. </summary>
        public DMesh3 Mesh { get; set; }

        /// <summary> Default PBR material for the node (or first primitive material when merged). </summary>
        public PbrMaterial? Material { get; set; }

        /// <summary>
        /// Optional map from <see cref="DMesh3.GetTriangleGroup(int)"/> ID to PBR material for multi-material meshes.
        /// Requires <see cref="DMesh3.HasTriangleGroups"/> to be true on <see cref="Mesh"/>; otherwise <see cref="Material"/> is used.
        /// </summary>
        public IReadOnlyDictionary<int, PbrMaterial>? GroupMaterials { get; set; }

        /// <summary>
        /// Create a scene node with a mesh, transform, and optional material assignments.
        /// </summary>
        public GltfSceneNode(
            string name,
            Frame3d transform,
            DMesh3 mesh,
            PbrMaterial? material = null,
            IReadOnlyDictionary<int, PbrMaterial>? groupMaterials = null)
        {
            Name = name ?? string.Empty;
            Transform = transform;
            Mesh = mesh ?? throw new ArgumentNullException(nameof(mesh));
            Material = material;
            GroupMaterials = groupMaterials;
        }
    }

    /// <summary>
    /// Scene graph snapshot bridging glTF 2.0 / GLB models and <see cref="DMesh3"/> geometry with
    /// double-precision <see cref="OriginOffset"/>, <see cref="PbrMaterial"/> definitions, and embedded textures.
    /// </summary>
    public sealed class GltfMeshScene
    {
        /// <summary> Scene nodes containing meshes, transforms, and material bindings. </summary>
        public IReadOnlyList<GltfSceneNode> Nodes { get; }

        /// <summary>
        /// Double-precision origin offset added to node positions to reconstruct full world coordinates
        /// (for example, UTM coordinates that would lose precision in 32-bit float).
        /// </summary>
        public Vector3d OriginOffset { get; }

        /// <summary>
        /// PBR materials present in the scene. On export, materials are deduplicated by reference identity.
        /// </summary>
        public IReadOnlyList<PbrMaterial> Materials { get; }

        /// <summary>
        /// Embedded texture images present in the scene. Material texture URIs produced on load use the
        /// <c>"embedded:&lt;index&gt;"</c> convention referencing this list. On export, URIs that do not match an
        /// <c>"embedded:&lt;index&gt;"</c> entry or texture name are omitted rather than resolved externally.
        /// </summary>
        public IReadOnlyList<GltfTextureAsset> Textures { get; }

        /// <summary>
        /// Construct a scene container, copying the supplied collections defensively.
        /// </summary>
        public GltfMeshScene(
            IReadOnlyList<GltfSceneNode> nodes,
            Vector3d originOffset = default,
            IReadOnlyList<PbrMaterial>? materials = null,
            IReadOnlyList<GltfTextureAsset>? textures = null)
        {
            if (nodes == null)
                throw new ArgumentNullException(nameof(nodes));
            Nodes = new List<GltfSceneNode>(nodes);
            OriginOffset = originOffset;
            Materials = materials != null ? new List<PbrMaterial>(materials) : new List<PbrMaterial>();
            Textures = textures != null ? new List<GltfTextureAsset>(textures) : new List<GltfTextureAsset>();
        }
    }

    /// <summary>
    /// Options controlling <see cref="GltfSceneBridge.Load"/> and <see cref="GltfSceneBridge.LoadFromStream"/>.
    /// </summary>
    public sealed class GltfSceneLoadOptions
    {
        /// <summary>
        /// Optional world origin offset subtracted from loaded node translations in double precision. When zero
        /// (default), any <c>g3OriginOffset</c> stored in scene extras is preserved as <see cref="GltfMeshScene.OriginOffset"/>.
        /// </summary>
        public Vector3d OriginOffset { get; set; } = Vector3d.Zero;

        /// <summary>
        /// If true (default), merge all triangle primitives of a glTF node into a single <see cref="DMesh3"/> with
        /// primitive index stored as triangle group and per-group entries in <see cref="GltfSceneNode.GroupMaterials"/>.
        /// </summary>
        public bool MergePrimitivesPerNode { get; set; } = true;

        /// <summary> Maximum total vertices allowed across the loaded scene before aborting allocation. </summary>
        public int MaxVertices { get; set; } = 10_000_000;

        /// <summary> Maximum total triangles allowed across the loaded scene before aborting allocation. </summary>
        public int MaxTriangles { get; set; } = 20_000_000;

        /// <summary> Maximum byte count allowed when reading from a stream in <see cref="GltfSceneBridge.LoadFromStream"/> (default 256 MiB). </summary>
        public long MaxStreamBytes { get; set; } = 256L * 1024 * 1024;

        /// <summary> If true (default), reject non-finite vertex attributes, transforms, and material factors. </summary>
        public bool RejectNonFinite { get; set; } = true;

        /// <summary> If true, flip the V texture coordinate (<c>1 - v</c>) on load (default false). </summary>
        public bool FlipV { get; set; } = false;
    }

    /// <summary>
    /// Options controlling <see cref="GltfSceneBridge.ExportToModelRoot(GltfMeshScene, GltfSceneExportOptions?)"/>
    /// and <see cref="GltfSceneBridge.WriteGlbToStream"/>.
    /// </summary>
    public sealed class GltfSceneExportOptions
    {
        /// <summary>
        /// Explicit double-precision origin offset subtracted from world coordinates before casting to glTF 32-bit floats.
        /// </summary>
        public Vector3d OriginOffset { get; set; } = Vector3d.Zero;

        /// <summary>
        /// If true and <see cref="OriginOffset"/> is zero, compute the double-precision bounding-box center of the scene
        /// and store it as <c>g3OriginOffset</c> in scene extras while shifting vertices and node origins near zero.
        /// </summary>
        public bool AutoCenterOrigin { get; set; } = false;

        /// <summary> Export per-vertex normals when present on a node mesh (default true). </summary>
        public bool ExportNormals { get; set; } = true;

        /// <summary> Export per-vertex UVs (<c>TEXCOORD_0</c>) when present on a node mesh (default true). </summary>
        public bool ExportUVs { get; set; } = true;

        /// <summary> Export per-vertex RGB colors (<c>COLOR_0</c>) when present on a node mesh (default true). </summary>
        public bool ExportColors { get; set; } = true;

        /// <summary>
        /// Stored for API clarity; glTF 2.0 <c>POSITION</c> accessors always encode 32-bit floats. When false,
        /// centering and transform arithmetic still run in double precision before narrowing residuals to float.
        /// </summary>
        public bool UseSinglePrecision { get; set; } = true;

        /// <summary> If true, flip the V texture coordinate (<c>1 - v</c>) on export (default false). </summary>
        public bool FlipV { get; set; } = false;
    }

    /// <summary>
    /// Bridges SharpGLTF <see cref="ModelRoot"/> scenes and streams with <see cref="DMesh3"/>,
    /// <see cref="PbrMaterial"/>, embedded textures, and double-precision origin offsets.
    /// </summary>
    public static class GltfSceneBridge
    {
        private const string OriginOffsetExtraKey = "g3OriginOffset";
        private const string EmbeddedUriPrefix = "embedded:";
        private const int MaxNodeDepth = 256;
        private const uint GlbMagic = 0x46546C67u;

        /// <summary>
        /// Convert a loaded SharpGLTF <see cref="ModelRoot"/> into a <see cref="GltfMeshScene"/>.
        /// Non-triangle primitives (points and lines) are omitted.
        /// </summary>
        public static GltfMeshScene Load(ModelRoot model, GltfSceneLoadOptions? options = null)
        {
            if (model == null)
                throw new ArgumentNullException(nameof(model));
            options ??= new GltfSceneLoadOptions();
            if (options.MaxVertices < 0)
                throw new ArgumentOutOfRangeException(nameof(options), "MaxVertices must be non-negative.");
            if (options.MaxTriangles < 0)
                throw new ArgumentOutOfRangeException(nameof(options), "MaxTriangles must be non-negative.");
            if (options.MaxStreamBytes < 0)
                throw new ArgumentOutOfRangeException(nameof(options), "MaxStreamBytes must be non-negative.");
            if (options.RejectNonFinite && !options.OriginOffset.IsFinite)
                throw new InvalidDataException("OriginOffset must be finite.");

            // Extract embedded images defensively
            List<GltfTextureAsset> textures = new List<GltfTextureAsset>(model.LogicalImages.Count);
            Dictionary<int, string> imageIndexToUri = new Dictionary<int, string>();
            for (int i = 0; i < model.LogicalImages.Count; ++i)
            {
                Image img = model.LogicalImages[i];
                byte[] imgBytes = img.Content.Content.ToArray();
                string mime = img.Content.MimeType ?? "application/octet-stream";
                string imgName = !string.IsNullOrEmpty(img.Name) ? img.Name : "texture_" + i;
                int texIdx = textures.Count;
                textures.Add(new GltfTextureAsset(imgName, mime, imgBytes));
                imageIndexToUri[img.LogicalIndex] = EmbeddedUriPrefix + texIdx;
            }

            // Extract PBR materials
            List<PbrMaterial> materials = new List<PbrMaterial>(model.LogicalMaterials.Count);
            Dictionary<int, PbrMaterial> matIndexToPbr = new Dictionary<int, PbrMaterial>();
            for (int i = 0; i < model.LogicalMaterials.Count; ++i)
            {
                Material srcMat = model.LogicalMaterials[i];
                PbrMaterial pbr = ConvertMaterial(srcMat, imageIndexToUri, options.RejectNonFinite);
                materials.Add(pbr);
                matIndexToPbr[srcMat.LogicalIndex] = pbr;
            }

            // Recover double-precision origin offset if embedded by ExportToModelRoot
            Scene? defaultScene = model.DefaultScene ?? (model.LogicalScenes.Count > 0 ? model.LogicalScenes[0] : null);
            Vector3d fileOriginOffset = ReadOriginOffsetExtra(defaultScene, options.RejectNonFinite);
            Vector3d sceneOriginOffset = options.OriginOffset != Vector3d.Zero ? options.OriginOffset : fileOriginOffset;
            Vector3d originDelta = fileOriginOffset - sceneOriginOffset;
            if (options.RejectNonFinite && !originDelta.IsFinite)
                throw new InvalidDataException("Origin offset delta overflows double precision.");

            // Gather scene nodes with meshes in deterministic depth-first order
            List<Node> meshNodes = new List<Node>();
            HashSet<int> visited = new HashSet<int>();
            if (defaultScene != null)
            {
                foreach (Node root in defaultScene.VisualChildren)
                    CollectMeshNodes(root, meshNodes, visited, 0);
            }
            else
            {
                foreach (Node node in model.LogicalNodes)
                {
                    if (node.VisualParent == null)
                        CollectMeshNodes(node, meshNodes, visited, 0);
                }
            }

            // Validate total vertex and triangle budgets before allocating meshes
            long totalVerts = 0;
            long totalTris = 0;
            for (int ni = 0; ni < meshNodes.Count; ++ni)
            {
                Mesh? mesh = meshNodes[ni].Mesh;
                if (mesh == null)
                    continue;
                foreach (MeshPrimitive prim in mesh.Primitives)
                {
                    if (!IsTrianglePrimitive(prim.DrawPrimitiveType))
                        continue;
                    Accessor? posAcc = prim.GetVertexAccessor("POSITION");
                    if (posAcc == null)
                        continue;
                    long pv = posAcc.Count;
                    if (pv < 0)
                        throw new InvalidDataException("glTF primitive has a negative vertex count.");
                    totalVerts += pv;
                    if (totalVerts > options.MaxVertices)
                        throw new InvalidDataException("glTF scene exceeds MaxVertices limit (" + options.MaxVertices + ").");

                    long pt = EstimateTriangleCount(prim, pv);
                    if (pt < 0)
                        throw new InvalidDataException("glTF primitive has a negative triangle count.");
                    totalTris += pt;
                    if (totalTris > options.MaxTriangles)
                        throw new InvalidDataException("glTF scene exceeds MaxTriangles limit (" + options.MaxTriangles + ").");
                }
            }

            List<GltfSceneNode> outNodes = new List<GltfSceneNode>();
            for (int ni = 0; ni < meshNodes.Count; ++ni)
            {
                Node srcNode = meshNodes[ni];
                Mesh? srcMesh = srcNode.Mesh;
                if (srcMesh == null)
                    continue;

                SysMat4 wm = srcNode.WorldMatrix;
                if (options.RejectNonFinite && !IsFinite(wm))
                    throw new InvalidDataException("glTF node '" + (srcNode.Name ?? string.Empty) + "' has a non-finite transform matrix.");

                DecomposeNodeMatrix(wm, originDelta, out Frame3d frame, out Matrix3d bakeLinear, out bool hasBakeLinear);
                if (options.RejectNonFinite && !frame.Origin.IsFinite)
                    throw new InvalidDataException("glTF node '" + (srcNode.Name ?? string.Empty) + "' has a non-finite translated origin.");
                string nodeName = !string.IsNullOrEmpty(srcNode.Name) ? srcNode.Name : (srcMesh.Name ?? string.Empty);

                List<MeshPrimitive> triPrims = new List<MeshPrimitive>();
                foreach (MeshPrimitive prim in srcMesh.Primitives)
                {
                    if (IsTrianglePrimitive(prim.DrawPrimitiveType) && prim.GetVertexAccessor("POSITION") != null)
                        triPrims.Add(prim);
                }
                if (triPrims.Count == 0)
                    continue;

                if (options.MergePrimitivesPerNode)
                {
                    GltfSceneNode merged = BuildMergedNode(nodeName, frame, triPrims, bakeLinear, hasBakeLinear, matIndexToPbr, options);
                    outNodes.Add(merged);
                }
                else
                {
                    for (int pi = 0; pi < triPrims.Count; ++pi)
                    {
                        string primName = triPrims.Count == 1 ? nodeName : nodeName + "[" + pi + "]";
                        GltfSceneNode single = BuildSinglePrimitiveNode(primName, frame, triPrims[pi], bakeLinear, hasBakeLinear, matIndexToPbr, options);
                        outNodes.Add(single);
                    }
                }
            }

            return new GltfMeshScene(outNodes, sceneOriginOffset, materials, textures);
        }

        /// <summary>
        /// Load a GLB or self-contained glTF 2.0 stream (no external file references) into a <see cref="GltfMeshScene"/>.
        /// Enforces <see cref="GltfSceneLoadOptions.MaxStreamBytes"/> before decoding. The caller retains ownership of <paramref name="stream"/>.
        /// </summary>
        public static GltfMeshScene LoadFromStream(Stream stream, GltfSceneLoadOptions? options = null)
        {
            if (stream == null)
                throw new ArgumentNullException(nameof(stream));
            if (!stream.CanRead)
                throw new ArgumentException("Stream must be readable.", nameof(stream));
            options ??= new GltfSceneLoadOptions();
            if (options.MaxStreamBytes < 0)
                throw new ArgumentOutOfRangeException(nameof(options), "MaxStreamBytes must be non-negative.");

            byte[] data = ReadStreamBounded(stream, options.MaxStreamBytes);
            if (data.Length < 4)
                throw new InvalidDataException("glTF stream is too short.");

            ReadSettings settings = new ReadSettings { Validation = ValidationMode.Strict };
            ModelRoot model;
            uint magic = BitConverter.ToUInt32(data, 0);
            using (MemoryStream readMs = new MemoryStream(data, writable: false))
            {
                if (magic == GlbMagic)
                {
                    model = ModelRoot.ReadGLB(readMs, settings);
                }
                else
                {
                    ReadContext ctx = ReadContext.Create(path =>
                        throw new InvalidDataException("External glTF references are not allowed when loading from a stream: " + path));
                    ctx.Validation = settings.Validation;
                    model = ctx.ReadSchema2(readMs);
                }
            }
            return Load(model, options);
        }

        private static byte[] ReadStreamBounded(Stream stream, long maxBytes)
        {
            using MemoryStream ms = new MemoryStream();
            byte[] buffer = new byte[81920];
            long total = 0;
            int read;
            while ((read = stream.Read(buffer, 0, buffer.Length)) > 0)
            {
                total += read;
                if (total > maxBytes)
                    throw new InvalidDataException("glTF stream exceeds MaxStreamBytes limit (" + maxBytes + ").");
                ms.Write(buffer, 0, read);
            }
            return ms.ToArray();
        }

        /// <summary>
        /// Export a <see cref="GltfMeshScene"/> to a SharpGLTF <see cref="ModelRoot"/>.
        /// Nodes with zero vertices or zero triangles are exported as transform-only nodes (point sets are omitted).
        /// </summary>
        public static ModelRoot ExportToModelRoot(GltfMeshScene scene, GltfSceneExportOptions? options = null)
        {
            return ExportToModelRoot(scene, options, out _);
        }

        /// <summary>
        /// Export a <see cref="GltfMeshScene"/> to a SharpGLTF <see cref="ModelRoot"/> and report the exact
        /// double-precision origin offset applied to keep glTF 32-bit float positions accurate.
        /// Nodes with zero vertices or zero triangles are exported as transform-only nodes (point sets are omitted).
        /// </summary>
        public static ModelRoot ExportToModelRoot(GltfMeshScene scene, GltfSceneExportOptions? options, out Vector3d appliedOriginOffset)
        {
            if (scene == null)
                throw new ArgumentNullException(nameof(scene));
            options ??= new GltfSceneExportOptions();
            if (!options.OriginOffset.IsFinite)
                throw new ArgumentException("OriginOffset must be finite.", nameof(options));
            if (!scene.OriginOffset.IsFinite)
                throw new ArgumentException("Scene OriginOffset must be finite.", nameof(scene));

            // Validate node transforms and cache normalized quaternions so ComputeWorldBounds and export agree bit-for-bit
            Quaterniond[] unitRotations = new Quaterniond[scene.Nodes.Count];
            for (int ni = 0; ni < scene.Nodes.Count; ++ni)
            {
                GltfSceneNode? sn = scene.Nodes[ni];
                if (sn == null)
                    throw new ArgumentException("Scene Nodes contains a null entry at index " + ni + ".", nameof(scene));
                if (!sn.Transform.Origin.IsFinite)
                    throw new InvalidDataException("Node '" + sn.Name + "' has a non-finite transform origin.");
                unitRotations[ni] = ValidateAndNormalizeQuaternion(sn.Transform.Rotation, sn.Name);
            }

            // Validate and determine effective origin offset in double precision
            if (options.OriginOffset != Vector3d.Zero)
            {
                appliedOriginOffset = options.OriginOffset;
            }
            else if (options.AutoCenterOrigin)
            {
                AxisAlignedBox3d worldBounds = ComputeWorldBounds(scene, unitRotations);
                appliedOriginOffset = worldBounds.Max.x >= worldBounds.Min.x ? worldBounds.Center : scene.OriginOffset;
            }
            else
            {
                appliedOriginOffset = scene.OriginOffset;
            }

            if (!appliedOriginOffset.IsFinite)
                throw new InvalidDataException("Computed origin offset is not finite.");

            bool useLocalShift = options.AutoCenterOrigin || appliedOriginOffset != Vector3d.Zero;

            ModelRoot model = ModelRoot.CreateModel();
            model.Asset.Generator = "geometry3Sharp.SharpGLTF";
            Scene gltfScene = model.UseScene("default");
            model.DefaultScene = gltfScene;

            if (appliedOriginOffset != Vector3d.Zero)
            {
                gltfScene.Extras = new JsonObject
                {
                    [OriginOffsetExtraKey] = new JsonArray(appliedOriginOffset.x, appliedOriginOffset.y, appliedOriginOffset.z)
                };
            }

            // Register embedded textures: bind all "embedded:<i>" keys first so a texture named "embedded:<j>" cannot shadow index j
            Image[] createdImages = new Image[scene.Textures.Count];
            Dictionary<string, Image> imageLookup = new Dictionary<string, Image>(StringComparer.Ordinal);
            for (int i = 0; i < scene.Textures.Count; ++i)
            {
                GltfTextureAsset? tex = scene.Textures[i];
                if (tex == null)
                    throw new ArgumentException("Scene Textures contains a null entry at index " + i + ".", nameof(scene));
                byte[] bytes = tex.GetBytes();
                Image img = model.CreateImage(string.IsNullOrEmpty(tex.Name) ? "texture_" + i : tex.Name);
                img.Content = new MemoryImage(bytes);
                createdImages[i] = img;
                imageLookup[EmbeddedUriPrefix + i] = img;
            }
            for (int i = 0; i < scene.Textures.Count; ++i)
            {
                string texName = scene.Textures[i].Name;
                if (!string.IsNullOrEmpty(texName) && !imageLookup.ContainsKey(texName))
                    imageLookup[texName] = createdImages[i];
            }

            // Register materials deterministically by reference identity
            Dictionary<PbrMaterial, Material> matLookup = new Dictionary<PbrMaterial, Material>();
            Func<PbrMaterial, Material> getOrCreateMaterial = pm =>
            {
                Material? existing;
                if (matLookup.TryGetValue(pm, out existing))
                    return existing;
                Material created = CreateSharpGltfMaterial(model, pm, imageLookup);
                matLookup[pm] = created;
                return created;
            };

            for (int i = 0; i < scene.Materials.Count; ++i)
            {
                if (scene.Materials[i] != null)
                    getOrCreateMaterial(scene.Materials[i]);
            }

            for (int ni = 0; ni < scene.Nodes.Count; ++ni)
            {
                GltfSceneNode sceneNode = scene.Nodes[ni];
                DMesh3 mesh = sceneNode.Mesh;
                Node gltfNode = gltfScene.CreateNode(string.IsNullOrEmpty(sceneNode.Name) ? null : sceneNode.Name);
                Quaterniond q = unitRotations[ni];

                Vector3d localCenter = Vector3d.Zero;
                if (useLocalShift && mesh.TriangleCount > 0)
                {
                    AxisAlignedBox3d localBounds = ComputeUsedLocalBounds(mesh, sceneNode.Name);
                    if (localBounds.Max.x >= localBounds.Min.x)
                        localCenter = localBounds.Center;
                }

                Vector3d translationD = sceneNode.Transform.Origin + scene.OriginOffset - appliedOriginOffset + (useLocalShift ? (q * localCenter) : Vector3d.Zero);
                if (!translationD.IsFinite)
                    throw new InvalidDataException("Node '" + sceneNode.Name + "' has a non-finite translation.");
                float tx = (float)translationD.x;
                float ty = (float)translationD.y;
                float tz = (float)translationD.z;
                if (!MathUtil.IsFinite(tx) || !MathUtil.IsFinite(ty) || !MathUtil.IsFinite(tz))
                    throw new InvalidDataException("Node '" + sceneNode.Name + "' translation overflows float32.");

                gltfNode.LocalTransform = new AffineTransform(
                    SysVec3.One,
                    new SysQuat((float)q.x, (float)q.y, (float)q.z, (float)q.w),
                    new SysVec3(tx, ty, tz));

                if (mesh.VertexCount == 0 || mesh.TriangleCount == 0)
                    continue;

                Mesh gltfMesh = BuildSharpGltfMesh(model, sceneNode, localCenter, options, getOrCreateMaterial);
                gltfNode.Mesh = gltfMesh;
            }

            return model;
        }

        /// <summary>
        /// Export a <see cref="GltfMeshScene"/> as binary GLB bytes into <paramref name="stream"/>,
        /// leaving <paramref name="stream"/> open and flushed.
        /// </summary>
        public static void WriteGlbToStream(GltfMeshScene scene, Stream stream, GltfSceneExportOptions? options = null)
        {
            if (scene == null)
                throw new ArgumentNullException(nameof(scene));
            if (stream == null)
                throw new ArgumentNullException(nameof(stream));
            if (!stream.CanWrite)
                throw new ArgumentException("Stream must be writable.", nameof(stream));

            ModelRoot model = ExportToModelRoot(scene, options);
            ArraySegment<byte> bytes = model.WriteGLB(new WriteSettings { Validation = ValidationMode.Strict });
            if (bytes.Array != null && bytes.Count > 0)
                stream.Write(bytes.Array, bytes.Offset, bytes.Count);
            stream.Flush();
        }

        /// <summary>
        /// Transfer UVs, normals, colors, and triangle material groups from <paramref name="source"/> onto
        /// <paramref name="modified"/> using <see cref="MeshAttributeTransfer"/>. When <paramref name="sourceMap"/>
        /// is null, correspondence is computed automatically with <see cref="SourceTracker"/>.
        /// Triangles classified as <see cref="SourceKind.New"/> or <see cref="SourceKind.Unknown"/> receive group <c>0</c>
        /// when triangle groups are newly enabled on <paramref name="modified"/>.
        /// Returns the number of vertices split along seams (0 when <see cref="AttributeTransferOptions.SplitAttributeSeams"/> is false).
        /// </summary>
        public static int TransferSceneAttributes(
            DMesh3 source,
            DMesh3 modified,
            SourceMap? sourceMap = null,
            AttributeTransferOptions? options = null)
        {
            if (source == null)
                throw new ArgumentNullException(nameof(source));
            if (modified == null)
                throw new ArgumentNullException(nameof(modified));

            SourceMap map = sourceMap ?? new SourceTracker(source).Trace(modified);
            int maxTid = modified.MaxTriangleID;
            TriangleProvenance[] prov = new TriangleProvenance[maxTid];
            for (int i = 0; i < maxTid; ++i)
                prov[i] = TriangleProvenance.None;
            foreach (int tid in modified.TriangleIndices())
            {
                if (tid >= map.MaxTriangleID)
                    continue;
                SourceKind kind = map.Kind(tid);
                if (kind == SourceKind.On || kind == SourceKind.Carried)
                {
                    TriangleProvenance primary = map.Primary(tid);
                    if (primary.IsValid)
                        prov[tid] = primary;
                }
            }

            if (source.HasTriangleGroups)
            {
                if (!modified.HasTriangleGroups)
                    modified.EnableTriangleGroups(0);
                foreach (int tid in modified.TriangleIndices())
                {
                    TriangleProvenance tp = prov[tid];
                    if (tp.IsValid && tp.MeshIndex == 0 && source.IsTriangle(tp.SourceTriangle))
                        modified.SetTriangleGroup(tid, source.GetTriangleGroup(tp.SourceTriangle));
                }
            }

            return MeshAttributeTransfer.Transfer(modified, prov, new[] { source }, options);
        }

        private static PbrMaterial ConvertMaterial(Material src, Dictionary<int, string> imageIndexToUri, bool rejectNonFinite)
        {
            PbrMaterial mat = new PbrMaterial
            {
                id = src.LogicalIndex,
                name = src.Name ?? string.Empty,
                DoubleSided = src.DoubleSided,
                AlphaMode = src.Alpha switch
                {
                    AlphaMode.MASK => PbrAlphaMode.Mask,
                    AlphaMode.BLEND => PbrAlphaMode.Blend,
                    _ => PbrAlphaMode.Opaque
                },
                AlphaCutoff = src.AlphaCutoff
            };

            if (rejectNonFinite && (!MathUtil.IsFinite(mat.AlphaCutoff) || mat.AlphaCutoff < 0.0f))
                throw new InvalidDataException("Material '" + mat.name + "' has an invalid AlphaCutoff.");

            MaterialChannel? baseCh = src.FindChannel("BaseColor");
            if (baseCh.HasValue)
            {
                SysVec4 c = baseCh.Value.Color;
                mat.BaseColorFactor = new Vector4f(c.X, c.Y, c.Z, c.W);
                mat.BaseColorTextureUri = LookupTextureUri(baseCh.Value, imageIndexToUri);
            }

            MaterialChannel? mrCh = src.FindChannel("MetallicRoughness");
            if (mrCh.HasValue)
            {
                mat.MetallicFactor = mrCh.Value.GetFactor("MetallicFactor");
                mat.RoughnessFactor = mrCh.Value.GetFactor("RoughnessFactor");
                mat.MetallicRoughnessTextureUri = LookupTextureUri(mrCh.Value, imageIndexToUri);
            }

            MaterialChannel? normCh = src.FindChannel("Normal");
            if (normCh.HasValue)
                mat.NormalTextureUri = LookupTextureUri(normCh.Value, imageIndexToUri);

            MaterialChannel? occCh = src.FindChannel("Occlusion");
            if (occCh.HasValue)
                mat.OcclusionTextureUri = LookupTextureUri(occCh.Value, imageIndexToUri);

            MaterialChannel? emCh = src.FindChannel("Emissive");
            if (emCh.HasValue)
            {
                SysVec4 e = emCh.Value.Color;
                mat.EmissiveFactor = new Vector3f(e.X, e.Y, e.Z);
                mat.EmissiveTextureUri = LookupTextureUri(emCh.Value, imageIndexToUri);
            }

            if (rejectNonFinite)
            {
                if (!mat.BaseColorFactor.IsFinite
                    || !MathUtil.IsFinite(mat.MetallicFactor)
                    || !MathUtil.IsFinite(mat.RoughnessFactor)
                    || !mat.EmissiveFactor.IsFinite)
                {
                    throw new InvalidDataException("Material '" + mat.name + "' contains non-finite PBR factors.");
                }
            }

            return mat;
        }

        private static string? LookupTextureUri(MaterialChannel channel, Dictionary<int, string> imageIndexToUri)
        {
            Image? img = channel.Texture?.PrimaryImage;
            if (img == null)
                return null;
            string? uri;
            return imageIndexToUri.TryGetValue(img.LogicalIndex, out uri) ? uri : null;
        }

        private static Material CreateSharpGltfMaterial(ModelRoot model, PbrMaterial pm, Dictionary<string, Image> imageLookup)
        {
            if (!pm.BaseColorFactor.IsFinite
                || pm.BaseColorFactor.x < 0.0f || pm.BaseColorFactor.x > 1.0f
                || pm.BaseColorFactor.y < 0.0f || pm.BaseColorFactor.y > 1.0f
                || pm.BaseColorFactor.z < 0.0f || pm.BaseColorFactor.z > 1.0f
                || pm.BaseColorFactor.w < 0.0f || pm.BaseColorFactor.w > 1.0f
                || !MathUtil.IsFinite(pm.MetallicFactor) || pm.MetallicFactor < 0.0f || pm.MetallicFactor > 1.0f
                || !MathUtil.IsFinite(pm.RoughnessFactor) || pm.RoughnessFactor < 0.0f || pm.RoughnessFactor > 1.0f
                || !pm.EmissiveFactor.IsFinite
                || pm.EmissiveFactor.x < 0.0f || pm.EmissiveFactor.x > 1.0f
                || pm.EmissiveFactor.y < 0.0f || pm.EmissiveFactor.y > 1.0f
                || pm.EmissiveFactor.z < 0.0f || pm.EmissiveFactor.z > 1.0f
                || (pm.AlphaMode != PbrAlphaMode.Opaque && pm.AlphaMode != PbrAlphaMode.Mask && pm.AlphaMode != PbrAlphaMode.Blend)
                || !MathUtil.IsFinite(pm.AlphaCutoff)
                || pm.AlphaCutoff < 0.0f)
            {
                throw new InvalidDataException("PbrMaterial '" + pm.name + "' contains invalid, out-of-range, or non-finite parameters.");
            }

            Material mat = model.CreateMaterial(string.IsNullOrEmpty(pm.name) ? null : pm.name);
            mat.InitializePBRMetallicRoughness();
            mat.DoubleSided = pm.DoubleSided;
            mat.Alpha = pm.AlphaMode switch
            {
                PbrAlphaMode.Mask => AlphaMode.MASK,
                PbrAlphaMode.Blend => AlphaMode.BLEND,
                _ => AlphaMode.OPAQUE
            };
            mat.AlphaCutoff = pm.AlphaCutoff;

            MaterialChannel baseCh = mat.FindChannel("BaseColor")!.Value;
            baseCh.Color = new SysVec4(
                pm.BaseColorFactor.x,
                pm.BaseColorFactor.y,
                pm.BaseColorFactor.z,
                pm.BaseColorFactor.w);
            BindTextureIfPresent(baseCh, pm.BaseColorTextureUri, imageLookup);

            MaterialChannel mrCh = mat.FindChannel("MetallicRoughness")!.Value;
            mrCh.SetFactor("MetallicFactor", pm.MetallicFactor);
            mrCh.SetFactor("RoughnessFactor", pm.RoughnessFactor);
            BindTextureIfPresent(mrCh, pm.MetallicRoughnessTextureUri, imageLookup);

            if (!string.IsNullOrEmpty(pm.NormalTextureUri))
            {
                MaterialChannel normCh = mat.FindChannel("Normal")!.Value;
                BindTextureIfPresent(normCh, pm.NormalTextureUri, imageLookup);
            }
            if (!string.IsNullOrEmpty(pm.OcclusionTextureUri))
            {
                MaterialChannel occCh = mat.FindChannel("Occlusion")!.Value;
                BindTextureIfPresent(occCh, pm.OcclusionTextureUri, imageLookup);
            }
            if (pm.EmissiveFactor.x != 0.0f || pm.EmissiveFactor.y != 0.0f || pm.EmissiveFactor.z != 0.0f
                || !string.IsNullOrEmpty(pm.EmissiveTextureUri))
            {
                MaterialChannel emCh = mat.FindChannel("Emissive")!.Value;
                emCh.Color = new SysVec4(
                    pm.EmissiveFactor.x,
                    pm.EmissiveFactor.y,
                    pm.EmissiveFactor.z,
                    1.0f);
                BindTextureIfPresent(emCh, pm.EmissiveTextureUri, imageLookup);
            }

            return mat;
        }

        private static void BindTextureIfPresent(MaterialChannel channel, string? uri, Dictionary<string, Image> imageLookup)
        {
            if (string.IsNullOrEmpty(uri))
                return;
            Image? img;
            if (imageLookup.TryGetValue(uri!, out img))
                channel.SetTexture(0, img);
        }

        private static int CheckedByteLength(int count, int bytesPerItem, string label)
        {
            try
            {
                return checked(count * bytesPerItem);
            }
            catch (OverflowException ex)
            {
                throw new InvalidDataException(label + " byte length overflows 32-bit integer range.", ex);
            }
        }

        private static Vector3f NormalizeSafe(double x, double y, double z)
        {
            double maxAbs = Math.Max(Math.Abs(x), Math.Max(Math.Abs(y), Math.Abs(z)));
            if (maxAbs == 0.0 || !MathUtil.IsFinite(maxAbs))
                return Vector3f.AxisY;
            double sx = x / maxAbs;
            double sy = y / maxAbs;
            double sz = z / maxAbs;
            double len = Math.Sqrt(sx * sx + sy * sy + sz * sz);
            if (len <= 0.0 || !MathUtil.IsFinite(len))
                return Vector3f.AxisY;
            return new Vector3f((float)(sx / len), (float)(sy / len), (float)(sz / len));
        }

        private static Mesh BuildSharpGltfMesh(
            ModelRoot model,
            GltfSceneNode sceneNode,
            Vector3d localCenter,
            GltfSceneExportOptions options,
            Func<PbrMaterial, Material> getOrCreateMaterial)
        {
            DMesh3 mesh = sceneNode.Mesh;
            bool hasNormals = options.ExportNormals && mesh.HasVertexNormals;
            bool hasUVs = options.ExportUVs && mesh.HasVertexUVs;
            bool hasColors = options.ExportColors && mesh.HasVertexColors;

            int[] map = new int[mesh.MaxVertexID];
            int nv = mesh.VertexCount;
            byte[] posBytes = new byte[CheckedByteLength(nv, 12, "POSITION")];
            byte[]? normBytes = hasNormals ? new byte[CheckedByteLength(nv, 12, "NORMAL")] : null;
            byte[]? uvBytes = hasUVs ? new byte[CheckedByteLength(nv, 8, "TEXCOORD_0")] : null;
            byte[]? colBytes = hasColors ? new byte[CheckedByteLength(nv, 12, "COLOR_0")] : null;

            using MemoryStream posMs = new MemoryStream(posBytes);
            using BinaryWriter posBw = new BinaryWriter(posMs);
            using MemoryStream? normMs = normBytes != null ? new MemoryStream(normBytes) : null;
            using BinaryWriter? normBw = normMs != null ? new BinaryWriter(normMs) : null;
            using MemoryStream? uvMs = uvBytes != null ? new MemoryStream(uvBytes) : null;
            using BinaryWriter? uvBw = uvMs != null ? new BinaryWriter(uvMs) : null;
            using MemoryStream? colMs = colBytes != null ? new MemoryStream(colBytes) : null;
            using BinaryWriter? colBw = colMs != null ? new BinaryWriter(colMs) : null;

            int vi = 0;
            foreach (int vid in mesh.VertexIndices())
            {
                map[vid] = vi++;
                Vector3d p = mesh.GetVertex(vid) - localCenter;
                float px = (float)p.x;
                float py = (float)p.y;
                float pz = (float)p.z;
                if (!p.IsFinite || !MathUtil.IsFinite(px) || !MathUtil.IsFinite(py) || !MathUtil.IsFinite(pz))
                    throw new InvalidDataException("Mesh node '" + sceneNode.Name + "' has a non-finite vertex position.");
                posBw.Write(px);
                posBw.Write(py);
                posBw.Write(pz);

                if (normBw != null)
                {
                    Vector3f n = mesh.GetVertexNormal(vid);
                    if (!n.IsFinite)
                        throw new InvalidDataException("Mesh node '" + sceneNode.Name + "' has a non-finite vertex normal.");
                    n = NormalizeSafe(n.x, n.y, n.z);
                    normBw.Write(n.x);
                    normBw.Write(n.y);
                    normBw.Write(n.z);
                }

                if (uvBw != null)
                {
                    Vector2f uv = mesh.GetVertexUV(vid);
                    if (!uv.IsFinite)
                        throw new InvalidDataException("Mesh node '" + sceneNode.Name + "' has a non-finite vertex UV.");
                    uvBw.Write(uv.x);
                    uvBw.Write(options.FlipV ? (1.0f - uv.y) : uv.y);
                }

                if (colBw != null)
                {
                    Vector3f c = mesh.GetVertexColor(vid);
                    if (!c.IsFinite)
                        throw new InvalidDataException("Mesh node '" + sceneNode.Name + "' has a non-finite vertex color.");
                    colBw.Write(MathUtil.Clamp(c.x, 0.0f, 1.0f));
                    colBw.Write(MathUtil.Clamp(c.y, 0.0f, 1.0f));
                    colBw.Write(MathUtil.Clamp(c.z, 0.0f, 1.0f));
                }
            }

            Accessor posAcc = CreateVertexAccessor(model, posBytes, nv, DimensionType.VEC3);
            Accessor? normAcc = normBytes != null ? CreateVertexAccessor(model, normBytes, nv, DimensionType.VEC3) : null;
            Accessor? uvAcc = uvBytes != null ? CreateVertexAccessor(model, uvBytes, nv, DimensionType.VEC2) : null;
            Accessor? colAcc = colBytes != null ? CreateVertexAccessor(model, colBytes, nv, DimensionType.VEC3) : null;

            Mesh gltfMesh = model.CreateMesh(string.IsNullOrEmpty(sceneNode.Name) ? null : sceneNode.Name);

            bool hasGroupMats = sceneNode.GroupMaterials != null && sceneNode.GroupMaterials.Count > 0 && mesh.HasTriangleGroups;
            if (hasGroupMats)
            {
                SortedDictionary<int, List<int>> groups = new SortedDictionary<int, List<int>>();
                foreach (int tid in mesh.TriangleIndices())
                {
                    int gid = mesh.GetTriangleGroup(tid);
                    List<int>? list;
                    if (!groups.TryGetValue(gid, out list))
                    {
                        list = new List<int>();
                        groups[gid] = list;
                    }
                    list.Add(tid);
                }

                foreach (KeyValuePair<int, List<int>> kv in groups)
                {
                    PbrMaterial? pm = null;
                    if (!sceneNode.GroupMaterials!.TryGetValue(kv.Key, out pm))
                        pm = sceneNode.Material;
                    Material? gltfMat = pm != null ? getOrCreateMaterial(pm) : null;
                    AddPrimitive(model, gltfMesh, mesh, map, kv.Value, posAcc, normAcc, uvAcc, colAcc, gltfMat);
                }
            }
            else
            {
                List<int> allTris = new List<int>(mesh.TriangleCount);
                foreach (int tid in mesh.TriangleIndices())
                    allTris.Add(tid);
                Material? gltfMat = sceneNode.Material != null ? getOrCreateMaterial(sceneNode.Material) : null;
                AddPrimitive(model, gltfMesh, mesh, map, allTris, posAcc, normAcc, uvAcc, colAcc, gltfMat);
            }

            return gltfMesh;
        }

        private static Accessor CreateVertexAccessor(ModelRoot model, byte[] bytes, int count, DimensionType dims)
        {
            BufferView bv = model.UseBufferView(bytes, 0, bytes.Length, 0, BufferMode.ARRAY_BUFFER);
            Accessor acc = model.CreateAccessor();
            acc.SetVertexData(bv, 0, count, new AttributeFormat(dims, EncodingType.FLOAT, false));
            return acc;
        }

        private static void AddPrimitive(
            ModelRoot model,
            Mesh gltfMesh,
            DMesh3 mesh,
            int[] map,
            List<int> triIds,
            Accessor posAcc,
            Accessor? normAcc,
            Accessor? uvAcc,
            Accessor? colAcc,
            Material? material)
        {
            byte[] idxBytes = new byte[CheckedByteLength(triIds.Count, 12, "INDEX")];
            int indexCount = CheckedByteLength(triIds.Count, 3, "INDEX_COUNT");
            using MemoryStream idxMs = new MemoryStream(idxBytes);
            using BinaryWriter idxBw = new BinaryWriter(idxMs);
            for (int i = 0; i < triIds.Count; ++i)
            {
                Index3i t = mesh.GetTriangle(triIds[i]);
                idxBw.Write((uint)map[t.a]);
                idxBw.Write((uint)map[t.b]);
                idxBw.Write((uint)map[t.c]);
            }

            BufferView idxBv = model.UseBufferView(idxBytes, 0, idxBytes.Length, 0, BufferMode.ELEMENT_ARRAY_BUFFER);
            Accessor idxAcc = model.CreateAccessor();
            idxAcc.SetIndexData(idxBv, 0, indexCount, IndexEncodingType.UNSIGNED_INT);

            MeshPrimitive prim = gltfMesh.CreatePrimitive();
            prim.DrawPrimitiveType = PrimitiveType.TRIANGLES;
            prim.SetVertexAccessor("POSITION", posAcc);
            if (normAcc != null)
                prim.SetVertexAccessor("NORMAL", normAcc);
            if (uvAcc != null)
                prim.SetVertexAccessor("TEXCOORD_0", uvAcc);
            if (colAcc != null)
                prim.SetVertexAccessor("COLOR_0", colAcc);
            prim.SetIndexAccessor(idxAcc);
            if (material != null)
                prim.Material = material;
        }

        private static GltfSceneNode BuildMergedNode(
            string nodeName,
            Frame3d frame,
            List<MeshPrimitive> prims,
            Matrix3d bakeLinear,
            bool hasBakeLinear,
            Dictionary<int, PbrMaterial> matIndexToPbr,
            GltfSceneLoadOptions options)
        {
            bool anyNorm = false;
            bool anyColor = false;
            bool anyUV = false;
            for (int pi = 0; pi < prims.Count; ++pi)
            {
                anyNorm |= prims[pi].GetVertexAccessor("NORMAL") != null;
                anyColor |= prims[pi].GetVertexAccessor("COLOR_0") != null;
                anyUV |= prims[pi].GetVertexAccessor("TEXCOORD_0") != null;
            }

            DMesh3Builder builder = new DMesh3Builder();
            bool useGroups = prims.Count > 1;
            int meshId = builder.AppendNewMesh(anyNorm, anyColor, anyUV, useGroups);
            DMesh3 mesh = builder.Meshes[meshId];
            Dictionary<int, PbrMaterial>? groupMats = useGroups ? new Dictionary<int, PbrMaterial>() : null;
            PbrMaterial? firstMat = null;
            bool flipWinding = hasBakeLinear && bakeLinear.Determinant < 0.0;
            Matrix3d normalMat = hasBakeLinear ? CofactorNormalMatrix(bakeLinear) : Matrix3d.Identity;

            for (int pi = 0; pi < prims.Count; ++pi)
            {
                MeshPrimitive prim = prims[pi];
                PbrMaterial? pm = ResolvePrimitiveMaterial(prim, matIndexToPbr);
                if (pm != null)
                {
                    if (firstMat == null)
                        firstMat = pm;
                    if (groupMats != null)
                        groupMats[pi] = pm;
                }
                AppendPrimitiveIntoBuilder(builder, prim, pi, useGroups, anyNorm, anyColor, anyUV, bakeLinear, hasBakeLinear, normalMat, flipWinding, options);
            }

            return new GltfSceneNode(nodeName, frame, mesh, firstMat, groupMats);
        }

        private static GltfSceneNode BuildSinglePrimitiveNode(
            string nodeName,
            Frame3d frame,
            MeshPrimitive prim,
            Matrix3d bakeLinear,
            bool hasBakeLinear,
            Dictionary<int, PbrMaterial> matIndexToPbr,
            GltfSceneLoadOptions options)
        {
            bool hasNorm = prim.GetVertexAccessor("NORMAL") != null;
            bool hasColor = prim.GetVertexAccessor("COLOR_0") != null;
            bool hasUV = prim.GetVertexAccessor("TEXCOORD_0") != null;

            DMesh3Builder builder = new DMesh3Builder();
            int meshId = builder.AppendNewMesh(hasNorm, hasColor, hasUV, false);
            bool flipWinding = hasBakeLinear && bakeLinear.Determinant < 0.0;
            Matrix3d normalMat = hasBakeLinear ? CofactorNormalMatrix(bakeLinear) : Matrix3d.Identity;
            AppendPrimitiveIntoBuilder(builder, prim, 0, false, hasNorm, hasColor, hasUV, bakeLinear, hasBakeLinear, normalMat, flipWinding, options);

            PbrMaterial? pm = ResolvePrimitiveMaterial(prim, matIndexToPbr);
            return new GltfSceneNode(nodeName, frame, builder.Meshes[meshId], pm, null);
        }

        private static void AppendPrimitiveIntoBuilder(
            DMesh3Builder builder,
            MeshPrimitive prim,
            int groupId,
            bool useGroups,
            bool wantNorm,
            bool wantColor,
            bool wantUV,
            Matrix3d bakeLinear,
            bool hasBakeLinear,
            Matrix3d normalMat,
            bool flipWinding,
            GltfSceneLoadOptions options)
        {
            IList<SysVec3> positions = prim.GetVertexAccessor("POSITION")!.AsVector3Array();
            IList<SysVec3>? normals = prim.GetVertexAccessor("NORMAL")?.AsVector3Array();
            IList<SysVec4>? colors = prim.GetVertexAccessor("COLOR_0")?.AsColorArray(0);
            IList<SysVec2>? uvs = prim.GetVertexAccessor("TEXCOORD_0")?.AsVector2Array();

            int nv = positions.Count;
            int[] map = new int[nv];
            for (int i = 0; i < nv; ++i)
            {
                SysVec3 sp = positions[i];
                Vector3d pos = new Vector3d(sp.X, sp.Y, sp.Z);
                if (hasBakeLinear)
                    pos = bakeLinear * pos;
                if (options.RejectNonFinite && !pos.IsFinite)
                    throw new InvalidDataException("glTF primitive contains a non-finite vertex position.");

                NewVertexInfo info = new NewVertexInfo(pos);
                if (wantNorm)
                {
                    info.bHaveN = true;
                    if (normals != null && i < normals.Count)
                    {
                        SysVec3 sn = normals[i];
                        Vector3d nd = new Vector3d(sn.X, sn.Y, sn.Z);
                        if (options.RejectNonFinite && !nd.IsFinite)
                            throw new InvalidDataException("glTF primitive contains a non-finite vertex normal.");
                        if (hasBakeLinear)
                            nd = normalMat * nd;
                        info.n = NormalizeSafe(nd.x, nd.y, nd.z);
                    }
                    else
                    {
                        info.n = Vector3f.AxisY;
                    }
                }
                if (wantColor)
                {
                    info.bHaveC = true;
                    if (colors != null && i < colors.Count)
                    {
                        SysVec4 sc = colors[i];
                        Vector3f cf = new Vector3f(sc.X, sc.Y, sc.Z);
                        if (options.RejectNonFinite && !cf.IsFinite)
                            throw new InvalidDataException("glTF primitive contains a non-finite vertex color.");
                        info.c = cf;
                    }
                    else
                    {
                        info.c = Vector3f.One;
                    }
                }
                if (wantUV)
                {
                    info.bHaveUV = true;
                    if (uvs != null && i < uvs.Count)
                    {
                        SysVec2 su = uvs[i];
                        Vector2f uv = new Vector2f(su.X, options.FlipV ? (1.0f - su.Y) : su.Y);
                        if (options.RejectNonFinite && !uv.IsFinite)
                            throw new InvalidDataException("glTF primitive contains a non-finite vertex UV.");
                        info.uv = uv;
                    }
                    else
                    {
                        info.uv = Vector2f.Zero;
                    }
                }
                map[i] = builder.AppendVertex(info);
            }

            foreach ((int ia, int ib, int ic) in prim.GetTriangleIndices())
            {
                if (ia < 0 || ib < 0 || ic < 0 || ia >= nv || ib >= nv || ic >= nv)
                    throw new InvalidDataException("glTF triangle index is out of range.");
                if (ia == ib || ib == ic || ia == ic)
                    continue;
                int a = map[ia];
                int b = flipWinding ? map[ic] : map[ib];
                int c = flipWinding ? map[ib] : map[ic];
                if (useGroups)
                    builder.AppendTriangle(a, b, c, groupId);
                else
                    builder.AppendTriangle(a, b, c);
            }
        }

        private static PbrMaterial? ResolvePrimitiveMaterial(MeshPrimitive prim, Dictionary<int, PbrMaterial> matIndexToPbr)
        {
            if (prim.Material == null)
                return null;
            PbrMaterial? pm;
            return matIndexToPbr.TryGetValue(prim.Material.LogicalIndex, out pm) ? pm : null;
        }

        private static void CollectMeshNodes(Node node, List<Node> meshNodes, HashSet<int> visited, int depth)
        {
            if (depth > MaxNodeDepth)
                throw new InvalidDataException("glTF node hierarchy exceeds maximum depth of " + MaxNodeDepth + ".");
            if (!visited.Add(node.LogicalIndex))
                throw new InvalidDataException("glTF node " + node.LogicalIndex + " is referenced more than once.");
            if (node.Mesh != null)
                meshNodes.Add(node);
            foreach (Node child in node.VisualChildren)
                CollectMeshNodes(child, meshNodes, visited, depth + 1);
        }

        private static bool IsTrianglePrimitive(PrimitiveType type)
        {
            return type == PrimitiveType.TRIANGLES
                || type == PrimitiveType.TRIANGLE_STRIP
                || type == PrimitiveType.TRIANGLE_FAN;
        }

        private static long EstimateTriangleCount(MeshPrimitive prim, long vertexCount)
        {
            long indexCount = prim.IndexAccessor != null ? prim.IndexAccessor.Count : vertexCount;
            if (indexCount < 0)
                return -1;
            return prim.DrawPrimitiveType switch
            {
                PrimitiveType.TRIANGLES => indexCount / 3,
                PrimitiveType.TRIANGLE_STRIP => indexCount >= 3 ? indexCount - 2 : 0,
                PrimitiveType.TRIANGLE_FAN => indexCount >= 3 ? indexCount - 2 : 0,
                _ => 0
            };
        }

        private static Quaterniond ValidateAndNormalizeQuaternion(Quaterniond q, string nodeName)
        {
            if (!MathUtil.IsFinite(q.x) || !MathUtil.IsFinite(q.y) || !MathUtil.IsFinite(q.z) || !MathUtil.IsFinite(q.w))
                throw new InvalidDataException("Node '" + nodeName + "' has a non-finite rotation quaternion.");
            double maxAbs = Math.Max(Math.Max(Math.Abs(q.x), Math.Abs(q.y)), Math.Max(Math.Abs(q.z), Math.Abs(q.w)));
            if (maxAbs == 0.0)
                throw new InvalidDataException("Node '" + nodeName + "' has a zero rotation quaternion.");
            double sx = q.x / maxAbs;
            double sy = q.y / maxAbs;
            double sz = q.z / maxAbs;
            double sw = q.w / maxAbs;
            double len = Math.Sqrt(sx * sx + sy * sy + sz * sz + sw * sw);
            if (len <= 0.0 || !MathUtil.IsFinite(len))
                throw new InvalidDataException("Node '" + nodeName + "' has an invalid rotation quaternion.");
            return new Quaterniond(sx / len, sy / len, sz / len, sw / len);
        }

        private static AxisAlignedBox3d ComputeUsedLocalBounds(DMesh3 mesh, string nodeName)
        {
            AxisAlignedBox3d bounds = AxisAlignedBox3d.Empty;
            bool[] used = new bool[mesh.MaxVertexID];
            foreach (int tid in mesh.TriangleIndices())
            {
                Index3i t = mesh.GetTriangle(tid);
                used[t.a] = true;
                used[t.b] = true;
                used[t.c] = true;
            }
            foreach (int vid in mesh.VertexIndices())
            {
                if (!used[vid])
                    continue;
                Vector3d p = mesh.GetVertex(vid);
                if (!p.IsFinite)
                    throw new InvalidDataException("Mesh node '" + nodeName + "' contains a non-finite vertex position.");
                bounds.Contain(p);
            }
            return bounds;
        }

        private static AxisAlignedBox3d ComputeWorldBounds(GltfMeshScene scene, Quaterniond[] unitRotations)
        {
            AxisAlignedBox3d bounds = AxisAlignedBox3d.Empty;
            for (int i = 0; i < scene.Nodes.Count; ++i)
            {
                GltfSceneNode node = scene.Nodes[i];
                DMesh3 mesh = node.Mesh;
                if (mesh.TriangleCount == 0)
                    continue;
                Frame3d frame = new Frame3d(node.Transform.Origin, unitRotations[i]);
                bool[] used = new bool[mesh.MaxVertexID];
                foreach (int tid in mesh.TriangleIndices())
                {
                    Index3i t = mesh.GetTriangle(tid);
                    used[t.a] = true;
                    used[t.b] = true;
                    used[t.c] = true;
                }
                foreach (int vid in mesh.VertexIndices())
                {
                    if (!used[vid])
                        continue;
                    Vector3d p = mesh.GetVertex(vid);
                    if (!p.IsFinite)
                        throw new InvalidDataException("Mesh node '" + node.Name + "' contains a non-finite vertex position.");
                    Vector3d wp = frame.FromFrameP(p) + scene.OriginOffset;
                    if (!wp.IsFinite)
                        throw new InvalidDataException("Mesh node '" + node.Name + "' transformed vertex position is not finite.");
                    bounds.Contain(wp);
                }
            }
            return bounds;
        }

        private static Vector3d ReadOriginOffsetExtra(Scene? scene, bool rejectNonFinite)
        {
            if (scene?.Extras is not JsonObject obj)
                return Vector3d.Zero;
            JsonNode? node;
            if (!obj.TryGetPropertyValue(OriginOffsetExtraKey, out node))
                return Vector3d.Zero;
            if (node is not JsonArray arr || arr.Count != 3)
            {
                if (rejectNonFinite)
                    throw new InvalidDataException("g3OriginOffset extra must be an array of 3 numbers.");
                return Vector3d.Zero;
            }
            try
            {
                if (arr[0] == null || arr[1] == null || arr[2] == null)
                {
                    if (rejectNonFinite)
                        throw new InvalidDataException("g3OriginOffset extra contains null entries.");
                    return Vector3d.Zero;
                }
                double x = arr[0]!.GetValue<double>();
                double y = arr[1]!.GetValue<double>();
                double z = arr[2]!.GetValue<double>();
                Vector3d offset = new Vector3d(x, y, z);
                if (rejectNonFinite && !offset.IsFinite)
                    throw new InvalidDataException("g3OriginOffset extra contains non-finite values.");
                return offset;
            }
            catch (Exception ex) when (ex is not InvalidDataException)
            {
                if (rejectNonFinite)
                    throw new InvalidDataException("g3OriginOffset extra is malformed.", ex);
                return Vector3d.Zero;
            }
        }

        private static void DecomposeNodeMatrix(
            SysMat4 m,
            Vector3d originDelta,
            out Frame3d frame,
            out Matrix3d bakeLinear,
            out bool hasBakeLinear)
        {
            // System.Numerics.Matrix4x4 uses row-vector convention: rows 0..2 are transformed local axes, row 3 is translation.
            Vector3d col0 = new Vector3d(m.M11, m.M12, m.M13);
            Vector3d col1 = new Vector3d(m.M21, m.M22, m.M23);
            Vector3d col2 = new Vector3d(m.M31, m.M32, m.M33);
            Vector3d t = new Vector3d(m.M41, m.M42, m.M43) + originDelta;

            Matrix3d linear = new Matrix3d(
                col0.x, col1.x, col2.x,
                col0.y, col1.y, col2.y,
                col0.z, col1.z, col2.z);

            double det = linear.Determinant;
            const double rigidTol = 1e-6;
            bool isRigid = det > 0.0
                && Math.Abs(det - 1.0) <= rigidTol
                && Math.Abs(col0.LengthSquared - 1.0) <= rigidTol
                && Math.Abs(col1.LengthSquared - 1.0) <= rigidTol
                && Math.Abs(col2.LengthSquared - 1.0) <= rigidTol
                && Math.Abs(col0.Dot(col1)) <= rigidTol
                && Math.Abs(col0.Dot(col2)) <= rigidTol
                && Math.Abs(col1.Dot(col2)) <= rigidTol;

            if (isRigid)
            {
                Quaterniond q = linear.ToQuaternion().Normalized;
                frame = new Frame3d(t, q.LengthSquared > 0.0 ? q : Quaterniond.Identity);
                bakeLinear = Matrix3d.Identity;
                hasBakeLinear = false;
            }
            else
            {
                frame = new Frame3d(t, Quaterniond.Identity);
                bakeLinear = linear;
                hasBakeLinear = true;
            }
        }

        private static Matrix3d CofactorNormalMatrix(Matrix3d linear)
        {
            // Factor linear = U * diag(c0, c1, c2) by scaling each column by its max-abs entry so
            // anisotropic scales (eg (1e-5, 1e-5, 1) or (1e-10, 1, 1)) stay well-conditioned:
            // linear^-T = (1 / det(U)) * cofactor(U) * diag(1/c0, 1/c1, 1/c2), scaled by sign(det(U)) * cMin.
            Vector3d col0 = new Vector3d(linear.Row0.x, linear.Row1.x, linear.Row2.x);
            Vector3d col1 = new Vector3d(linear.Row0.y, linear.Row1.y, linear.Row2.y);
            Vector3d col2 = new Vector3d(linear.Row0.z, linear.Row1.z, linear.Row2.z);
            double c0 = Math.Max(Math.Abs(col0.x), Math.Max(Math.Abs(col0.y), Math.Abs(col0.z)));
            double c1 = Math.Max(Math.Abs(col1.x), Math.Max(Math.Abs(col1.y), Math.Abs(col1.z)));
            double c2 = Math.Max(Math.Abs(col2.x), Math.Max(Math.Abs(col2.y), Math.Abs(col2.z)));
            if (c0 > 0.0 && c1 > 0.0 && c2 > 0.0 && MathUtil.IsFinite(c0) && MathUtil.IsFinite(c1) && MathUtil.IsFinite(c2))
            {
                Vector3d u0 = col0 / c0;
                Vector3d u1 = col1 / c1;
                Vector3d u2 = col2 / c2;
                double detU = u0.Dot(u1.Cross(u2));
                if (Math.Abs(detU) > MathUtil.ZeroTolerance && MathUtil.IsFinite(detU))
                {
                    double sign = detU < 0.0 ? -1.0 : 1.0;
                    double cMin = Math.Min(c0, Math.Min(c1, c2));
                    Vector3d n0 = u1.Cross(u2) * (sign * (cMin / c0));
                    Vector3d n1 = u2.Cross(u0) * (sign * (cMin / c1));
                    Vector3d n2 = u0.Cross(u1) * (sign * (cMin / c2));
                    return new Matrix3d(n0, n1, n2, false);
                }
            }
            return Matrix3d.Identity;
        }

        private static bool IsFinite(SysMat4 m)
        {
            return MathUtil.IsFinite(m.M11) && MathUtil.IsFinite(m.M12) && MathUtil.IsFinite(m.M13) && MathUtil.IsFinite(m.M14)
                && MathUtil.IsFinite(m.M21) && MathUtil.IsFinite(m.M22) && MathUtil.IsFinite(m.M23) && MathUtil.IsFinite(m.M24)
                && MathUtil.IsFinite(m.M31) && MathUtil.IsFinite(m.M32) && MathUtil.IsFinite(m.M33) && MathUtil.IsFinite(m.M34)
                && MathUtil.IsFinite(m.M41) && MathUtil.IsFinite(m.M42) && MathUtil.IsFinite(m.M43) && MathUtil.IsFinite(m.M44);
        }
    }
}
