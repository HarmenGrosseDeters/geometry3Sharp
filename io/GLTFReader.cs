using System;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using System.Text;
using System.Threading;

namespace g3
{
    /// <summary>
    /// Read glTF 2.0 files, as .gltf (JSON) or .glb (binary container); the variant is detected from the data.
    /// https://registry.khronos.org/glTF/specs/2.0/glTF-2.0.html
    /// 
    /// Every node of the default scene that references a mesh becomes one mesh (if there is no scene, all root
    /// nodes are used; if there are no nodes, every glTF mesh is read once). Node transforms (matrix or TRS,
    /// including parents) are applied to positions and normals unless ApplyNodeTransforms is false.
    /// All primitives of a glTF mesh are combined; primitives that reference the exact same attribute accessors
    /// share vertices after loading when they meet the earlier primitives of that vertex set only in plain seams
    /// (one triangle per side on each common edge, in opposite directions, and no triangle that is the back of an
    /// earlier one). Primitives with any different accessor, or that share an edge or triangle in another way
    /// (such as a back side, duplicate layer, or touching body), keep separate vertices; nothing is welded by
    /// position. If there is more than one primitive, the primitive index is stored as face group. The glTF
    /// mesh name is stored as "name" metadata if the builder supports it. Reads POSITION, NORMAL, COLOR_0 (RGB) and
    /// TEXCOORD_0, including sparse and normalized-integer accessors. Triangle lists, strips and fans are read; point
    /// and line primitives are skipped.
    /// Materials are ignored unless <see cref="ReadMaterials"/> or <see cref="ReadOptions.ReadMaterials"/> is true (when
    /// enabled, PBR metallic-roughness parameters, external image URIs, and embedded <c>bufferView</c> or <c>data:</c>
    /// URI images are built as <see cref="PbrMaterial"/> with raw <see cref="PbrImageData"/> bytes); animations are
    /// ignored. A mesh with a skin is read as its joints place it in the file (its rest
    /// pose: each vertex by the weighted joint transforms times their inverse bind matrices; the mesh node's own transform does
    /// not count), unless ApplyNodeTransforms is false. A morph target with a weight, GPU instancing and a mesh that only another
    /// scene shows would change what is read: <see cref="warningEvent"/> says so, as for a skin that cannot be applied. Coordinates are not converted
    /// (glTF is Y-up, in meters). Draco and meshopt compression are not supported (FormatNotSupportedError).
    /// Buffers can be the GLB BIN chunk, base64 data URIs, or external files loaded through ResolveUri.
    /// Errors are returned as an <see cref="IOReadResult"/> code, exceptions are caught.
    /// </summary>
    public class GLTFReader
    {
        /// <summary> connect to this to get warning messages </summary>
        public event ParsingMessagesHandler warningEvent;

        /// <summary>
        /// Resolves external buffer URIs (relative paths, already URI-unescaped) to bytes. When reading from a file,
        /// StandardMeshReader sets this to load files next to the .gltf file. If null (default), files with
        /// external buffers fail with <see cref="IOCode.FileAccessError"/>.
        /// </summary>
        public Func<string, byte[]> ResolveUri = null;

        /// <summary>
        /// If true (default), node transforms are applied to the vertices, and a skinned mesh is placed by its joints
        /// </summary>
        public bool ApplyNodeTransforms = true;

        /// <summary>
        /// If true (or if <see cref="ReadOptions.ReadMaterials"/> is true), glTF PBR metallic-roughness materials
        /// are built as <see cref="PbrMaterial"/> entries via <see cref="IMeshBuilder.BuildMaterial"/> and assigned
        /// via <see cref="IMeshBuilder.AssignMaterial"/>. Default false, preserving previous reader behavior.
        /// Damaged material entries or fields emit warnings and are skipped so the mesh is still read.
        /// </summary>
        public bool ReadMaterials = false;

        internal bool ResolveUriChargesLimits = false;

        sealed class GLTFLimitException : Exception
        {
            public GLTFLimitException(string message) : base(message) { }
        }

        const uint GLBMagic = 0x46546C67;     // "glTF"
        const uint ChunkJSON = 0x4E4F534A;
        const uint ChunkBIN = 0x004E4942;

        Dictionary<string, object> root;
        List<byte[]> buffers;
        bool readMaterialsActive;
        List<PbrMaterial> parsedMaterials;
        MeshReadLimits limits;

        void check_cancel()
        {
            if (limits != null && limits.Cancel.IsCancellationRequested) {
                limits.Cancelled = true;
                throw new OperationCanceledException(limits.Cancel);
            }
        }

        void throw_limit(string format, params object[] args)
        {
            string msg = string.Format(CultureInfo.InvariantCulture, format, args);
            if (limits != null) {
                limits.LimitExceeded = true;
                limits.LimitMessage = msg;
            }
            throw new GLTFLimitException(msg);
        }

        // affine transform x' = Linear*x + T
        struct Affine3d
        {
            public Matrix3d Linear;
            public Vector3d T;
            public static readonly Affine3d Identity = new Affine3d(Matrix3d.Identity, Vector3d.Zero);

            public Affine3d(Matrix3d linear, Vector3d t)
            {
                Linear = linear; T = t;
            }

            // column-major 4x4 matrix as stored in glTF
            public static Affine3d FromColumnMajor(double[] m)
            {
                return new Affine3d(new Matrix3d(m[0], m[4], m[8], m[1], m[5], m[9], m[2], m[6], m[10]), new Vector3d(m[12], m[13], m[14]));
            }

            public Vector3d TransformPoint(Vector3d v)
            {
                return Linear * v + T;
            }

            // apply b first, then a
            public static Affine3d operator *(Affine3d a, Affine3d b)
            {
                return new Affine3d(a.Linear * b.Linear, a.Linear * b.T + a.T);
            }
        }

        class Primitive
        {
            public Vector3d[] Positions;
            public Vector3f[] Normals, Colors;
            public Vector2f[] UVs;
            public List<Index3i> Triangles;
            public Dictionary<string, object> Attributes;     // for JOINTS_n and WEIGHTS_n
            public int MaterialIndex = -1;
            public int VertexSetId = -1;
        }


        /// <summary>
        /// Read a .gltf or .glb file from stream (read to the end) and append one mesh per mesh instance to builder.
        /// Of options, AllowNonFiniteCoordinates and Limits are used. Does not throw. On an error nothing is appended: every instance is read and
        /// checked (mesh index, accessors, unsigned integer index types, finite positions) before the first mesh.
        /// </summary>
        public IOReadResult Read(Stream stream, ReadOptions options, IMeshBuilder builder)
        {
            readOptions = options;
            limits = options != null ? options.Limits : null;
            if (stream == null) return new IOReadResult(IOCode.FileAccessError, "error reading glTF: the stream is null");
            if (builder == null) return new IOReadResult(IOCode.GenericReaderError, "error reading glTF: the builder is null");
            if (limits != null)
                limits.BeginRead();
            try {
                if (limits != null && limits.Cancel.IsCancellationRequested)
                    return limits.CancelRead();
                return read(stream, builder);
            } catch (GLTFLimitException e) {
                return new IOReadResult(IOCode.FileParsingError, e.Message);
            } catch (BoundedMeshIO.IOByteLimitException e) {
                return new IOReadResult(IOCode.FileParsingError, e.Message);
            } catch (OperationCanceledException) when (limits != null && (limits.Cancelled || limits.Cancel.IsCancellationRequested)) {
                return limits.CancelRead();
            } catch (Exception e) {
                if (limits != null) {
                    if (limits.Cancelled || limits.Cancel.IsCancellationRequested)
                        return limits.CancelRead();
                    if (limits.LimitExceeded)
                        return new IOReadResult(IOCode.FileParsingError, limits.LimitMessage ?? e.Message);
                }
                return new IOReadResult(IOCode.FileParsingError, "error reading glTF: " + e.Message);
            } finally {
                if (limits != null)
                    limits.EndRead();
                limits = null;
            }
        }


        IOReadResult read(Stream stream, IMeshBuilder builder)
        {
            viewlessValues = 0;
            viewlessAccessors.Clear();
            readMaterialsActive = ReadMaterials || (readOptions != null && readOptions.ReadMaterials);
            parsedMaterials = null;
            byte[] data = read_all(stream);
            check_cancel();
            byte[] glbBin = null;
            string json;
            if (data.Length >= 12 && BitConverter.ToUInt32(data, 0) == GLBMagic) {
                IOReadResult r = parse_glb(data, out json, out glbBin);
                if (r.code != IOCode.Ok)
                    return r;
                if (BitConverter.ToUInt32(data, 8) > data.Length)
                    emit_warning("GLB file is shorter than its header says: it may be truncated");
            } else {
                json = Encoding.UTF8.GetString(data);
                if (json.Length > 0 && json[0] == '﻿')
                    json = json.Substring(1);
            }

            check_cancel();
            try {
                root = MiniJson.Parse(json) as Dictionary<string, object>;
            } catch (FormatException e) {
                return new IOReadResult(IOCode.FileParsingError, "invalid glTF JSON: " + e.Message);
            }
            if (root == null)
                return new IOReadResult(IOCode.FileParsingError, "glTF JSON root is not an object");

            Dictionary<string, object> asset = get_obj(root, "asset");
            string version = asset != null ? get_string(asset, "version", "") : "";
            if (version.StartsWith("2") == false)
                return new IOReadResult(IOCode.FormatNotSupportedError, "only glTF 2.0 is supported, file has version " + version);

            // extensions that change how geometry is stored; others (materials, KHR_mesh_quantization, ...) do not matter here
            foreach (object ext in get_list(root, "extensionsRequired")) {
                string name = ext as string;
                if (name == "KHR_draco_mesh_compression" || name == "EXT_meshopt_compression" || name == "KHR_meshopt_compression")
                    return new IOReadResult(IOCode.FormatNotSupportedError, "glTF file requires unsupported extension " + name);
            }

            IOReadResult result = load_buffers(glbBin);
            if (result.code != IOCode.Ok)
                return result;

            if (readMaterialsActive) {
                try {
                    parsedMaterials = read_materials();
                } catch (GLTFLimitException) {
                    throw;
                } catch (OperationCanceledException) {
                    throw;
                } catch (Exception e) {
                    emit_warning("error reading glTF materials (skipping all materials): " + e.Message);
                    parsedMaterials = null;
                }
            }

            List<object> meshes = get_list(root, "meshes");
            List<object> nodes = get_list(root, "nodes");
            List<object> scenes = get_list(root, "scenes");

            // collect (mesh, transform) instances
            List<KeyValuePair<int, Affine3d>> instances = new List<KeyValuePair<int, Affine3d>>();
            bool[] visited = new bool[nodes.Count];     // the nodes of the scene that is read
            List<int> instanceNodes = new List<int>();     // the node of each instance (none without nodes)
            if (scenes.Count > 0) {
                int sceneIndex = get_int(root, "scene", 0);
                if (sceneIndex < 0 || sceneIndex >= scenes.Count)
                    return new IOReadResult(IOCode.FileParsingError, "glTF default scene index is invalid");
                Dictionary<string, object> scene = scenes[sceneIndex] as Dictionary<string, object>;
                foreach (object n in get_list(scene, "nodes"))
                    collect_instances(nodes, to_int(n), Affine3d.Identity, instances, instanceNodes, visited, 0);
            } else if (nodes.Count > 0) {
                // no scene: use all root nodes
                bool[] isChild = new bool[nodes.Count];
                foreach (object n in nodes)
                    foreach (object c in get_list(n as Dictionary<string, object>, "children"))
                        if (to_int(c) >= 0 && to_int(c) < nodes.Count)
                            isChild[to_int(c)] = true;
                for (int i = 0; i < nodes.Count; ++i)
                    if (isChild[i] == false)
                        collect_instances(nodes, i, Affine3d.Identity, instances, instanceNodes, visited, 0);
            } else {
                for (int i = 0; i < meshes.Count; ++i) {
                    if (limits != null) {
                        if ((i & 255) == 0) check_cancel();
                        if (limits.MaxElements > 0 && instances.Count >= limits.MaxElements)
                            throw_limit("glTF instance count exceeds MaxElements ({0})", limits.MaxElements);
                    }
                    instances.Add(new KeyValuePair<int, Affine3d>(i, Affine3d.Identity));
                }
            }

            // every instance is read and checked before the first mesh is appended: a failure leaves nothing in the builder (it kept
            // the meshes before the failing instance, and a half-built one for a non-finite position, #1786)
            Dictionary<int, (List<Primitive> Prims, bool[] OwnVertices)> cache = new Dictionary<int, (List<Primitive>, bool[])>();
            var placed = new List<(List<Primitive> Prims, bool[] OwnVertices, Affine3d Xform)>(instances.Count);
            var skins = new SkinPose(this, nodes);
            int nUnposed = 0;
            long totalVerts = 0, totalTris = 0, totalElems = 0;
            for (int ii = 0; ii < instances.Count; ++ii) {
                check_cancel();
                var instance = instances[ii];
                int mi = instance.Key;
                if (mi < 0 || mi >= meshes.Count)
                    return new IOReadResult(IOCode.FileParsingError, "glTF node references invalid mesh " + mi);
                List<Primitive> prims;
                bool[] ownVertices;
                if (cache.TryGetValue(mi, out var cachedMesh)) {
                    prims = cachedMesh.Prims;
                    ownVertices = cachedMesh.OwnVertices;
                } else {
                    try {
                        prims = read_mesh(meshes[mi] as Dictionary<string, object>);
                    } catch (GLTFLimitException) {
                        throw;
                    } catch (OperationCanceledException) when (limits != null && (limits.Cancelled || limits.Cancel.IsCancellationRequested)) {
                        throw;
                    } catch (Exception e) {
                        if (limits != null) {
                            if (limits.Cancelled || limits.Cancel.IsCancellationRequested)
                                return limits.CancelRead();
                            if (limits.LimitExceeded)
                                return new IOReadResult(IOCode.FileParsingError, limits.LimitMessage ?? e.Message);
                        }
                        return new IOReadResult(IOCode.FileParsingError, "error reading glTF mesh " + mi + ": " + e.Message);
                    }
                    ownVertices = resolve_own_vertices(prims);
                    cache[mi] = (prims, ownVertices);
                }
                Affine3d xform = ApplyNodeTransforms ? instance.Value : Affine3d.Identity;
                if (ApplyNodeTransforms && instanceNodes.Count > 0) {
                    Dictionary<string, object> node = nodes[instanceNodes[ii]] as Dictionary<string, object>;
                    if (node.ContainsKey("skin")) {
                        List<Primitive> posed = skins.Apply(prims, node["skin"]);
                        if (limits != null) {
                            if (limits.Cancelled || limits.Cancel.IsCancellationRequested)
                                return limits.CancelRead();
                            if (limits.LimitExceeded)
                                return new IOReadResult(IOCode.FileParsingError, limits.LimitMessage ?? "glTF limit exceeded");
                        }
                        if (posed != null) {
                            prims = posed;
                            ownVertices = resolve_own_vertices(prims);
                            xform = Affine3d.Identity;
                        } else
                            nUnposed++;
                    }
                }
                if (limits != null) {
                    long instVerts = 0, instTris = 0;
                    HashSet<int> countedSets = null;
                    for (int pi = 0; pi < prims.Count; ++pi) {
                        Primitive p = prims[pi];
                        bool own = ownVertices != null && ownVertices[pi];
                        bool countVerts = own || p.VertexSetId < 0;
                        if (!countVerts) {
                            if (countedSets == null)
                                countedSets = new HashSet<int>();
                            countVerts = countedSets.Add(p.VertexSetId);
                        }
                        if (countVerts) {
                            if (limits.HasVerticesLimit && p.Positions.Length > limits.EffectiveVerticesCap - totalVerts - instVerts)
                                throw_limit("glTF vertex count exceeds MaxVertices ({0})", limits.EffectiveVerticesCap);
                            instVerts += p.Positions.Length;
                        }
                        if (limits.HasTrianglesLimit && p.Triangles.Count > limits.EffectiveTrianglesCap - totalTris - instTris)
                            throw_limit("glTF triangle count exceeds MaxTriangles ({0})", limits.EffectiveTrianglesCap);
                        instTris += p.Triangles.Count;
                    }
                    if (limits.MaxElements > 0 && (instVerts > limits.MaxElements - totalElems || instTris > limits.MaxElements - totalElems - instVerts))
                        throw_limit("glTF element count exceeds MaxElements ({0})", limits.MaxElements);
                    totalVerts += instVerts;
                    totalTris += instTris;
                    totalElems += instVerts + instTris;
                }
                placed.Add((prims, ownVertices, xform));
                HashSet<int> checkedSets = null;
                foreach (Primitive p in prims) {
                    if (p.VertexSetId >= 0) {
                        if (checkedSets == null)
                            checkedSets = new HashSet<int>();
                        if (!checkedSets.Add(p.VertexSetId))
                            continue;
                    }
                    Vector3d[] positions = p.Positions;
                    for (int pi = 0; pi < positions.Length; ++pi) {
                        if (limits != null && (pi & 1023) == 0) check_cancel();
                        Vector3d pos = xform.TransformPoint(positions[pi]);
                        if (ReadOptions.RejectsPosition(readOptions, pos.x, pos.y, pos.z))
                            return new IOReadResult(IOCode.FileParsingError, "error reading glTF: " + ReadOptions.NonFinitePosition(pos.x, pos.y, pos.z).message);
                    }
                }
            }
            if (instances.Count == 0 && meshes.Count > 0)
                emit_warning(string.Format("the glTF scene shows none of the {0} meshes of the file", meshes.Count));
            // extensions this reader knows not to move or add triangles; any other required one may
            foreach (object ext in get_list(root, "extensionsRequired")) {
                string name = ext as string;
                if (name != null && name != "KHR_mesh_quantization" && !name.Contains("_materials_") && !name.Contains("_texture_")
                        && name != "KHR_lights_punctual" && name != "KHR_xmp_json_ld")
                    emit_warning("glTF file requires the extension " + name + ", which is not read: geometry may be missing or misplaced");
            }

            if (nUnposed > 0)
                emit_warning(string.Format("{0} glTF mesh(es) have a skin that cannot be applied: size and place may be wrong", nUnposed));
            warn_unread_content(nodes, meshes, visited, instances);

            int[] builderMaterialIds = null;
            if (readMaterialsActive && parsedMaterials != null && parsedMaterials.Count > 0) {
                builderMaterialIds = new int[parsedMaterials.Count];
                for (int i = 0; i < parsedMaterials.Count; ++i)
                    builderMaterialIds[i] = parsedMaterials[i] != null ? builder.BuildMaterial(parsedMaterials[i]) : -1;
            }

            for (int ii = 0; ii < instances.Count; ++ii) {
                check_cancel();
                append_mesh(placed[ii].Prims, placed[ii].OwnVertices, placed[ii].Xform,
                    get_string(meshes[instances[ii].Key] as Dictionary<string, object>, "name", null), builder, builderMaterialIds);
            }
            return IOReadResult.Ok;
        }



        // content that changes where the triangles of the file are, or how many it shows, and that is not read (#3723)
        void warn_unread_content(List<object> nodes, List<object> meshes, bool[] visited, List<KeyValuePair<int, Affine3d>> instances)
        {
            int nMorphed = 0, nInstanced = 0;
            var shown = new HashSet<int>();
            foreach (var instance in instances)
                shown.Add(instance.Key);
            var elsewhere = new HashSet<int>();     // meshes of nodes that the scene does not show
            for (int i = 0; i < nodes.Count; ++i) {
                Dictionary<string, object> node = nodes[i] as Dictionary<string, object>;
                // (a node that is not shown was never read: a bad number there is no error)
                int mi = node != null && node.TryGetValue("mesh", out object m) && m is double dm && dm >= 0 && dm < meshes.Count ? to_int(m) : -1;
                if (mi < 0 || mi >= meshes.Count)
                    continue;
                if (visited[i] == false) {
                    if (shown.Contains(mi) == false)
                        elsewhere.Add(mi);
                    continue;
                }
                if (has_morph_weight(node, meshes[mi] as Dictionary<string, object>))
                    nMorphed++;
                Dictionary<string, object> extensions = get_obj(node, "extensions");
                if (extensions != null && extensions.ContainsKey("EXT_mesh_gpu_instancing"))
                    nInstanced++;
            }
            if (nMorphed > 0)
                emit_warning(string.Format("{0} glTF mesh(es) with morph target weights are read without them: the shape may be wrong", nMorphed));
            if (nInstanced > 0)
                emit_warning(string.Format("{0} glTF node(s) with EXT_mesh_gpu_instancing are read as one instance, without its transforms", nInstanced));
            if (elsewhere.Count > 0 && instances.Count > 0)
                emit_warning(string.Format("{0} glTF mesh(es) are not in the default scene and are not read", elsewhere.Count));
        }

        // true if the mesh has morph targets and a weight that is not 0 (the node's weights replace the mesh's)
        static bool has_morph_weight(Dictionary<string, object> node, Dictionary<string, object> mesh)
        {
            if (mesh == null)
                return false;
            bool bTargets = false;
            foreach (object p in get_list(mesh, "primitives"))
                bTargets |= get_list(p as Dictionary<string, object>, "targets").Count > 0;
            if (bTargets == false)
                return false;
            List<object> weights = get_list(node, "weights");
            if (weights.Count == 0)
                weights = get_list(mesh, "weights");
            foreach (object w in weights)
                if (w is double d && d != 0)
                    return true;
            return false;
        }


        byte[] read_all(Stream stream)
        {
            if (limits == null) {
                using (MemoryStream ms = new MemoryStream()) {
                    stream.CopyTo(ms);
                    return ms.ToArray();
                }
            }

            bool alreadyBounded = stream is BoundedMeshIO.NonClosingBoundedStream;
            using (MemoryStream ms = new MemoryStream()) {
                byte[] buf = new byte[65536];
                while (true) {
                    check_cancel();
                    int toRead = buf.Length;
                    if (!alreadyBounded && limits.HasFileBytesLimit) {
                        long remaining = limits.EffectiveFileBytesCap - limits.BytesRead;
                        if (remaining < 0)
                            throw_limit("glTF input stream exceeded MaxFileBytes ({0} bytes)", limits.EffectiveFileBytesCap);
                        toRead = remaining >= buf.Length ? buf.Length : (int)(remaining + 1L);
                    }
                    int n = stream.Read(buf, 0, toRead);
                    if (n <= 0)
                        break;
                    if (!alreadyBounded) {
                        limits.AddBytes(n);
                        if (limits.HasFileBytesLimit && limits.BytesRead > limits.EffectiveFileBytesCap)
                            throw_limit("glTF input stream exceeded MaxFileBytes ({0} bytes > {1} bytes)", limits.BytesRead, limits.EffectiveFileBytesCap);
                    }
                    ms.Write(buf, 0, n);
                }
                return ms.ToArray();
            }
        }


        static IOReadResult parse_glb(byte[] data, out string json, out byte[] bin)
        {
            json = null; bin = null;
            uint version = BitConverter.ToUInt32(data, 4);
            if (version != 2)
                return new IOReadResult(IOCode.FormatNotSupportedError, "only GLB version 2 is supported");
            long length = Math.Min(BitConverter.ToUInt32(data, 8), data.Length);     // (Read() warns where the header declares more)
            long pos = 12;
            while (pos + 8 <= length) {
                uint chunkLength = BitConverter.ToUInt32(data, (int)pos);
                uint chunkType = BitConverter.ToUInt32(data, (int)pos + 4);
                pos += 8;
                if (pos + chunkLength > length)
                    return new IOReadResult(IOCode.FileParsingError, "GLB chunk extends past end of file");
                if (chunkType == ChunkJSON && json == null)
                    json = Encoding.UTF8.GetString(data, (int)pos, (int)chunkLength);
                else if (chunkType == ChunkBIN && bin == null) {
                    bin = new byte[chunkLength];
                    Buffer.BlockCopy(data, (int)pos, bin, 0, (int)chunkLength);
                }
                pos += chunkLength;
            }
            if (json == null)
                return new IOReadResult(IOCode.FileParsingError, "GLB file has no JSON chunk");
            return IOReadResult.Ok;
        }


        IOReadResult load_buffers(byte[] glbBin)
        {
            buffers = new List<byte[]>();
            List<object> list = get_list(root, "buffers");
            for (int i = 0; i < list.Count; ++i) {
                check_cancel();
                Dictionary<string, object> b = list[i] as Dictionary<string, object>;
                int byteLength = get_int(b, "byteLength", 0);
                string uri = get_string(b, "uri", null);
                byte[] bytes;
                if (uri == null) {
                    if (i != 0 || glbBin == null)
                        return new IOReadResult(IOCode.FileParsingError, "glTF buffer " + i + " has no uri and no GLB BIN chunk");
                    bytes = glbBin;
                } else if (uri.StartsWith("data:")) {
                    int comma = uri.IndexOf(',');
                    if (comma < 0 || uri.Substring(0, comma).EndsWith(";base64") == false)
                        return new IOReadResult(IOCode.FormatNotSupportedError, "glTF buffer " + i + " has a data uri that is not base64");
                    check_cancel();
                    if (limits != null && limits.HasFileBytesLimit) {
                        long b64Len = uri.Length - (comma + 1);
                        long estBytes = (b64Len / 4L) * 3L;
                        if (estBytes > limits.EffectiveFileBytesCap)
                            throw_limit("glTF base64 buffer {0} exceeds MaxFileBytes ({1} bytes > {2} bytes)", i, estBytes, limits.EffectiveFileBytesCap);
                    }
                    bytes = Convert.FromBase64String(uri.Substring(comma + 1));
                    check_cancel();
                } else {
                    if (ResolveUri == null)
                        return new IOReadResult(IOCode.FileAccessError, "glTF buffer " + i + " references external file " + uri + ", but no ResolveUri function is set");
                    try {
                        bytes = ResolveUri(Uri.UnescapeDataString(uri));
                    } catch (BoundedMeshIO.IOByteLimitException) {
                        throw;
                    } catch (OperationCanceledException) when (limits != null && (limits.Cancelled || limits.Cancel.IsCancellationRequested)) {
                        throw;
                    } catch (Exception e) {
                        if (limits != null) {
                            if (limits.Cancelled || limits.Cancel.IsCancellationRequested)
                                return limits.CancelRead();
                            if (limits.LimitExceeded)
                                return new IOReadResult(IOCode.FileParsingError, limits.LimitMessage ?? e.Message);
                        }
                        return new IOReadResult(IOCode.FileAccessError, "could not read glTF buffer " + uri + ": " + e.Message);
                    }
                    if (bytes == null)
                        return new IOReadResult(IOCode.FileAccessError, "could not read glTF buffer " + uri);
                    if (limits != null && !ResolveUriChargesLimits) {
                        limits.AddBytes(bytes.Length);
                        if (limits.HasFileBytesLimit && limits.BytesRead > limits.EffectiveFileBytesCap)
                            throw_limit("External glTF buffer '{0}' exceeded MaxFileBytes ({1} bytes > {2} bytes)", uri, limits.BytesRead, limits.EffectiveFileBytesCap);
                    }
                }
                if (bytes.Length < byteLength)
                    return new IOReadResult(IOCode.FileParsingError, "glTF buffer " + i + " is shorter than its byteLength");
                buffers.Add(bytes);
            }
            return IOReadResult.Ok;
        }


        // The spec requires the node hierarchy to be disjoint strict trees, so each node is visited at most once.
        // A node reached twice (shared child or cycle) is an error: otherwise a few hundred bytes of nodes with
        // two references to the next node each would expand to 2^depth instances.
        void collect_instances(List<object> nodes, int ni, Affine3d parent, List<KeyValuePair<int, Affine3d>> instances,
            List<int> instanceNodes, bool[] visited, int depth)
        {
            if (limits != null && (instances.Count & 255) == 0)
                check_cancel();
            if (ni < 0 || ni >= nodes.Count || depth > 256)
                throw new FormatException("glTF node hierarchy is invalid");
            if (visited[ni])
                throw new FormatException("glTF node " + ni + " is referenced more than once (the node hierarchy must be a tree)");
            visited[ni] = true;
            Dictionary<string, object> node = nodes[ni] as Dictionary<string, object>;
            Affine3d xform = parent * node_matrix(node);
            int mesh = get_int(node, "mesh", -1);
            if (mesh >= 0) {
                if (limits != null && limits.MaxElements > 0 && instances.Count >= limits.MaxElements)
                    throw_limit("glTF instance count exceeds MaxElements ({0})", limits.MaxElements);
                instances.Add(new KeyValuePair<int, Affine3d>(mesh, xform));
                instanceNodes.Add(ni);
            }
            foreach (object c in get_list(node, "children"))
                collect_instances(nodes, to_int(c), xform, instances, instanceNodes, visited, depth + 1);
        }


        static Affine3d node_matrix(Dictionary<string, object> node)
        {
            List<object> m = get_list(node, "matrix");
            if (m.Count == 16) {
                // column-major
                double[] a = new double[16];
                for (int i = 0; i < 16; ++i)
                    a[i] = to_double(m[i]);
                return Affine3d.FromColumnMajor(a);
            }
            List<object> t = get_list(node, "translation"), r = get_list(node, "rotation"), s = get_list(node, "scale");
            Vector3d T = (t.Count == 3) ? new Vector3d(to_double(t[0]), to_double(t[1]), to_double(t[2])) : Vector3d.Zero;
            Vector3d S = (s.Count == 3) ? new Vector3d(to_double(s[0]), to_double(s[1]), to_double(s[2])) : Vector3d.One;
            Matrix3d R = Matrix3d.Identity;
            if (r.Count == 4) {
                double x = to_double(r[0]), y = to_double(r[1]), z = to_double(r[2]), w = to_double(r[3]);
                double len = Math.Sqrt(x * x + y * y + z * z + w * w);
                if (len > 0) { x /= len; y /= len; z /= len; w /= len; }
                R = new Matrix3d(
                    1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w),
                    2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w),
                    2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y));
            }
            Matrix3d RS = R * new Matrix3d(S.x, S.y, S.z);
            return new Affine3d(RS, T);
        }


        void check_viewless_accessor_limit(int ai, string name)
        {
            if (limits == null || !limits.HasVerticesLimit)
                return;
            List<object> accessors = get_list(root, "accessors");
            if (ai < 0 || ai >= accessors.Count)
                return;
            Dictionary<string, object> acc = accessors[ai] as Dictionary<string, object>;
            if (acc != null && !acc.ContainsKey("bufferView")) {
                int count = get_int(acc, "count", 0);
                if (count > limits.EffectiveVerticesCap)
                    throw_limit("glTF viewless {0} accessor count ({1}) exceeds MaxVertices ({2})", name, count, limits.EffectiveVerticesCap);
            }
        }

        void check_attr_limit(Dictionary<string, object> attribs, string name)
        {
            if (limits == null || !attribs.ContainsKey(name))
                return;
            List<object> accessors = get_list(root, "accessors");
            int ai = to_int(attribs[name]);
            if (ai < 0 || ai >= accessors.Count)
                return;
            Dictionary<string, object> acc = accessors[ai] as Dictionary<string, object>;
            if (acc == null)
                return;
            int count = get_int(acc, "count", 0);
            if (!acc.ContainsKey("bufferView")) {
                if (limits.HasVerticesLimit && count > limits.EffectiveVerticesCap)
                    throw_limit("glTF viewless {0} accessor count ({1}) exceeds MaxVertices ({2})", name, count, limits.EffectiveVerticesCap);
                return;
            }
            if (limits.HasVerticesLimit && count > limits.EffectiveVerticesCap)
                throw_limit("glTF {0} accessor count ({1}) exceeds MaxVertices ({2})", name, count, limits.EffectiveVerticesCap);
            if (limits.MaxElements > 0 && count > limits.MaxElements)
                throw_limit("glTF {0} accessor count ({1}) exceeds MaxElements ({2})", name, count, limits.MaxElements);
        }

        string attribute_key(Dictionary<string, object> attribs)
        {
            if (attribs == null || attribs.Count == 0)
                return null;
            List<string> keys = new List<string>(attribs.Count);
            foreach (string k in attribs.Keys)
                keys.Add(k);
            keys.Sort(StringComparer.Ordinal);
            StringBuilder sb = new StringBuilder();
            for (int i = 0; i < keys.Count; ++i) {
                string k = keys[i];
                if (!try_to_int(attribs[k], out int ai))
                    return null;
                if (i > 0)
                    sb.Append('\n');
                sb.Append(k);
                sb.Append('=');
                sb.Append(ai.ToString(CultureInfo.InvariantCulture));
            }
            return sb.ToString();
        }

        List<Primitive> read_mesh(Dictionary<string, object> mesh)
        {
            List<Primitive> result = new List<Primitive>();
            Dictionary<string, Primitive> sharedVerts = new Dictionary<string, Primitive>(StringComparer.Ordinal);
            int nextVertexSetId = 0;
            int nSkipped = 0;
            long meshVerts = 0, meshTris = 0;
            if (get_list(mesh, "primitives").Count == 0)
                emit_warning("a glTF mesh has no primitives, so no triangles");
            foreach (object po in get_list(mesh, "primitives")) {
                check_cancel();
                Dictionary<string, object> p = po as Dictionary<string, object>;
                int mode = get_int(p, "mode", 4);
                if (mode < 4 || mode > 6) {
                    nSkipped++;
                    continue;
                }
                Dictionary<string, object> attribs = get_obj(p, "attributes");
                if (attribs == null || attribs.ContainsKey("POSITION") == false)
                    throw new FormatException("primitive has no POSITION attribute");

                string attrKey = attribute_key(attribs);
                Primitive sharedSrc = null;
                bool reuseVerts = attrKey != null && sharedVerts.TryGetValue(attrKey, out sharedSrc);

                Primitive prim = new Primitive();
                prim.Attributes = attribs;
                if (readMaterialsActive && p.ContainsKey("material")) {
                    if (try_to_int(p["material"], out int matIdx) &&
                        parsedMaterials != null && matIdx >= 0 && matIdx < parsedMaterials.Count &&
                        parsedMaterials[matIdx] != null) {
                        prim.MaterialIndex = matIdx;
                    } else {
                        emit_warning("glTF primitive references invalid or skipped material index; keeping mesh without material");
                    }
                }

                int nv;
                if (reuseVerts) {
                    prim.Positions = sharedSrc.Positions;
                    prim.Normals = sharedSrc.Normals;
                    prim.Colors = sharedSrc.Colors;
                    prim.UVs = sharedSrc.UVs;
                    prim.VertexSetId = sharedSrc.VertexSetId;
                    nv = prim.Positions.Length;
                } else {
                    int posAccIdx = to_int(attribs["POSITION"]);
                    if (limits != null) {
                        List<object> accsPre = get_list(root, "accessors");
                        if (posAccIdx >= 0 && posAccIdx < accsPre.Count) {
                            Dictionary<string, object> posAcc = accsPre[posAccIdx] as Dictionary<string, object>;
                            int posCount = get_int(posAcc, "count", 0);
                            if (posCount >= 0) {
                                if (limits.HasVerticesLimit && posCount > limits.EffectiveVerticesCap - meshVerts)
                                    throw_limit("glTF vertex count exceeds MaxVertices ({0})", limits.EffectiveVerticesCap);
                                if (limits.MaxElements > 0 && posCount > limits.MaxElements - meshVerts - meshTris)
                                    throw_limit("glTF element count exceeds MaxElements ({0})", limits.MaxElements);
                            }
                        }
                        check_attr_limit(attribs, "NORMAL");
                        check_attr_limit(attribs, "COLOR_0");
                        check_attr_limit(attribs, "TEXCOORD_0");
                        check_attr_limit(attribs, "JOINTS_0");
                        check_attr_limit(attribs, "WEIGHTS_0");
                    }

                    double[] pos = read_accessor(posAccIdx, 3);
                    prim.Positions = new Vector3d[pos.Length / 3];
                    for (int i = 0; i < prim.Positions.Length; ++i)
                        prim.Positions[i] = new Vector3d(pos[3 * i], pos[3 * i + 1], pos[3 * i + 2]);
                    nv = prim.Positions.Length;

                    if (attribs.ContainsKey("NORMAL")) {
                        double[] n = read_accessor(to_int(attribs["NORMAL"]), 3);
                        if (n.Length == 3 * nv) {
                            prim.Normals = new Vector3f[nv];
                            for (int i = 0; i < nv; ++i)
                                prim.Normals[i] = new Vector3f(n[3 * i], n[3 * i + 1], n[3 * i + 2]);
                        }
                    }
                    if (attribs.ContainsKey("COLOR_0")) {
                        int comps;
                        double[] c = read_accessor(to_int(attribs["COLOR_0"]), -1, out comps);
                        if (comps >= 3 && c.Length == comps * nv) {
                            prim.Colors = new Vector3f[nv];
                            for (int i = 0; i < nv; ++i)
                                prim.Colors[i] = new Vector3f(c[comps * i], c[comps * i + 1], c[comps * i + 2]);
                        }
                    }
                    if (attribs.ContainsKey("TEXCOORD_0")) {
                        double[] uv = read_accessor(to_int(attribs["TEXCOORD_0"]), 2);
                        if (uv.Length == 2 * nv) {
                            prim.UVs = new Vector2f[nv];
                            for (int i = 0; i < nv; ++i)
                                prim.UVs[i] = new Vector2f(uv[2 * i], uv[2 * i + 1]);
                        }
                    }

                    prim.VertexSetId = nextVertexSetId++;
                    if (attrKey != null)
                        sharedVerts[attrKey] = prim;
                    meshVerts += nv;
                }

                int[] indices;
                if (p.ContainsKey("indices")) {
                    // the indices must be unsigned integers (glTF 2.0 3.7.2.1): a float index was truncated (2.7 -> 2), NaN read as 0 (#1786)
                    List<object> accs = get_list(root, "accessors");
                    int ia = to_int(p["indices"]);
                    if (ia >= 0 && ia < accs.Count && !is_index_type(get_int(accs[ia] as Dictionary<string, object>, "componentType", 5126)))
                        throw new FormatException("index accessor " + ia + " has componentType " + get_int(accs[ia] as Dictionary<string, object>, "componentType", 5126) + ", not an unsigned integer type");
                    if (limits != null && ia >= 0 && ia < accs.Count) {
                        Dictionary<string, object> idxAcc = accs[ia] as Dictionary<string, object>;
                        int idxCount = get_int(idxAcc, "count", 0);
                        if (idxCount >= 0) {
                            long estTris = mode == 4 ? idxCount / 3L : (idxCount >= 3 ? idxCount - 2L : 0L);
                            if (limits.HasTrianglesLimit && estTris > limits.EffectiveTrianglesCap - meshTris)
                                throw_limit("glTF triangle count exceeds MaxTriangles ({0})", limits.EffectiveTrianglesCap);
                            if (limits.MaxElements > 0 && estTris > limits.MaxElements - meshVerts - meshTris)
                                throw_limit("glTF element count exceeds MaxElements ({0})", limits.MaxElements);
                        }
                    }
                    double[] idx = read_accessor(ia, 1);
                    indices = new int[idx.Length];
                    for (int i = 0; i < idx.Length; ++i)
                        indices[i] = MathUtil.ToIntSaturating(idx[i]);
                } else {
                    if (limits != null) {
                        long estTris = mode == 4 ? nv / 3L : (nv >= 3 ? nv - 2L : 0L);
                        if (limits.HasTrianglesLimit && estTris > limits.EffectiveTrianglesCap - meshTris)
                            throw_limit("glTF triangle count exceeds MaxTriangles ({0})", limits.EffectiveTrianglesCap);
                        if (limits.MaxElements > 0 && estTris > limits.MaxElements - meshVerts - meshTris)
                            throw_limit("glTF element count exceeds MaxElements ({0})", limits.MaxElements);
                    }
                    indices = new int[nv];
                    for (int i = 0; i < nv; ++i)
                        indices[i] = i;
                }

                if ((mode == 4 && indices.Length % 3 != 0) || (mode != 4 && indices.Length > 0 && indices.Length < 3))
                    emit_warning(string.Format("glTF primitive has {0} indices, which do not make whole triangles", indices.Length));
                prim.Triangles = new List<Index3i>();
                if (mode == 4) {
                    for (int i = 0; i + 2 < indices.Length; i += 3)
                        prim.Triangles.Add(new Index3i(indices[i], indices[i + 1], indices[i + 2]));
                } else if (mode == 5) {
                    for (int i = 0; i + 2 < indices.Length; ++i) {
                        if (i % 2 == 0)
                            prim.Triangles.Add(new Index3i(indices[i], indices[i + 1], indices[i + 2]));
                        else
                            prim.Triangles.Add(new Index3i(indices[i + 1], indices[i], indices[i + 2]));
                    }
                } else {
                    for (int i = 1; i + 1 < indices.Length; ++i)
                        prim.Triangles.Add(new Index3i(indices[0], indices[i], indices[i + 1]));
                }
                meshTris += prim.Triangles.Count;
                result.Add(prim);
            }
            if (nSkipped > 0)
                emit_warning(string.Format("skipped {0} glTF point/line primitives", nSkipped));
            return result;
        }


        double[] read_accessor(int index, int expectComponents)
        {
            int comps;
            return read_accessor(index, expectComponents, out comps);
        }

        // read accessor as flat array of doubles (normalized integers are mapped to [0,1] / [-1,1])
        double[] read_accessor(int index, int expectComponents, out int nComponents)
        {
            List<object> accessors = get_list(root, "accessors");
            if (index < 0 || index >= accessors.Count)
                throw new FormatException("invalid accessor index " + index);
            Dictionary<string, object> acc = accessors[index] as Dictionary<string, object>;
            int count = get_int(acc, "count", 0);
            int componentType = get_int(acc, "componentType", 5126);
            bool normalized = get_bool(acc, "normalized", false);
            nComponents = type_components(get_string(acc, "type", "SCALAR"));
            if (expectComponents > 0 && nComponents != expectComponents)
                throw new FormatException(string.Format("accessor {0} has {1} components, expected {2}", index, nComponents, expectComponents));
            int compSize = component_size(componentType);

            // every size that the file states is checked against the data that is there BEFORE anything is allocated from it:
            // a count of 1e8 in a 400 byte file must not cost gigabytes (the same class as PolygonFont2d, #1615, and #1872)
            if (count < 0)
                throw new FormatException("accessor " + index + " has a negative count");
            long nValues = (long)count * nComponents;
            bool hasView = acc.ContainsKey("bufferView");
            byte[] dummyBuffer; long dummyStart; int dummyStride;       // (only the checks of locate_view are wanted here)
            if (hasView)
                locate_view(to_int(acc["bufferView"]), get_int(acc, "byteOffset", 0), count, nComponents, compSize, null, out dummyBuffer, out dummyStart, out dummyStride);
            else if (viewlessAccessors.Add(index)) {
                // (all accessors of one read together: a file of many accessors without data must not add up to gigabytes; an
                // accessor that is read again, eg by two primitives, counts once)
                viewlessValues += nValues;
                if (viewlessValues > MaxValuesWithoutView) {
                    if (limits != null)
                        throw_limit("glTF accessors without a bufferView exceed MaxValuesWithoutView ({0} > {1} values, accessor {2})", viewlessValues, MaxValuesWithoutView, index);
                    throw new FormatException("accessors without a bufferView have more than " + MaxValuesWithoutView + " values together (accessor " + index + ")");
                }
            }

            Dictionary<string, object> sparse = get_obj(acc, "sparse");
            int sparseCount = 0;
            Dictionary<string, object> sIdx = null, sVal = null;
            int idxType = 0;
            if (sparse != null) {
                sparseCount = get_int(sparse, "count", 0);
                sIdx = get_obj(sparse, "indices"); sVal = get_obj(sparse, "values");
                if (sIdx == null || sVal == null)
                    throw new FormatException("sparse accessor " + index + " needs both indices and values");
                if (sparseCount < 0 || sparseCount > count)
                    throw new FormatException("sparse accessor count " + sparseCount + " is outside 0 .. " + count);
                idxType = get_int(sIdx, "componentType", 5125);
                if (!is_index_type(idxType))      // (a float index was truncated, NaN read as 0, #1786)
                    throw new FormatException("sparse accessor indices have componentType " + idxType + ", not an unsigned integer type");
                locate_view(get_int(sIdx, "bufferView", -1), get_int(sIdx, "byteOffset", 0), sparseCount, 1, component_size(idxType), -1, out dummyBuffer, out dummyStart, out dummyStride);
                locate_view(get_int(sVal, "bufferView", -1), get_int(sVal, "byteOffset", 0), sparseCount, nComponents, compSize, -1, out dummyBuffer, out dummyStart, out dummyStride);
            }

            double[] values = new double[nValues];
            if (hasView)
                read_view(to_int(acc["bufferView"]), get_int(acc, "byteOffset", 0), count, nComponents, componentType, normalized, compSize, values, null);

            if (sparse != null) {
                double[] idx = new double[sparseCount];
                read_view(get_int(sIdx, "bufferView", -1), get_int(sIdx, "byteOffset", 0), sparseCount, 1, idxType, false, component_size(idxType), idx, -1);
                double[] val = new double[(long)sparseCount * nComponents];
                read_view(get_int(sVal, "bufferView", -1), get_int(sVal, "byteOffset", 0), sparseCount, nComponents, componentType, normalized, compSize, val, -1);
                for (int i = 0; i < sparseCount; ++i) {
                    if (limits != null && (i & 1023) == 0) check_cancel();
                    int k = MathUtil.ToIntSaturating(idx[i]);
                    if (k < 0 || k >= count)
                        throw new FormatException("sparse accessor index out of range");
                    for (int j = 0; j < nComponents; ++j)
                        values[k * nComponents + j] = val[i * nComponents + j];
                }
            }
            return values;
        }


        /// <summary> the most values of an accessor that has no bufferView (all zeros, or only its sparse values) </summary>
        const long MaxValuesWithoutView = 1L << 24;
        long viewlessValues;
        HashSet<int> viewlessAccessors = new HashSet<int>();

        // Finds the data of an accessor: the buffer, the offset of its first element and the distance between elements,
        // after checking that count elements fit in the bufferView and the buffer (nothing is read or allocated here).
        // forceStride: null = use bufferView byteStride, -1 = tightly packed (sparse data)
        void locate_view(int viewIndex, int accessorOffset, int count, int nComponents, int compSize, int? forceStride,
            out byte[] buffer, out long start, out int stride)
        {
            List<object> views = get_list(root, "bufferViews");
            if (viewIndex < 0 || viewIndex >= views.Count)
                throw new FormatException("invalid bufferView index " + viewIndex);
            Dictionary<string, object> view = views[viewIndex] as Dictionary<string, object>;
            int bufferIndex = get_int(view, "buffer", 0);
            if (bufferIndex < 0 || bufferIndex >= buffers.Count)
                throw new FormatException("invalid buffer index " + bufferIndex);
            buffer = buffers[bufferIndex];
            long viewOffset = get_int(view, "byteOffset", 0);
            long viewLength = get_int(view, "byteLength", 0);
            if (viewOffset < 0 || viewLength < 0)
                throw new FormatException("bufferView " + viewIndex + " has a negative byteOffset or byteLength");
            int elemSize = compSize * nComponents;
            stride = (forceStride == null) ? get_int(view, "byteStride", 0) : 0;
            // (0 is packed; the stride of a bufferView is at least the size of an element)
            if (stride < 0 || (stride != 0 && stride < elemSize))
                throw new FormatException("bufferView " + viewIndex + " has a byteStride of " + stride + ", less than the " + elemSize + " bytes of an element");
            if (stride == 0)
                stride = elemSize;
            start = viewOffset + accessorOffset;
            if (count == 0)
                return;
            long end = start + (long)(count - 1) * stride + elemSize;
            if (accessorOffset < 0 || end > viewOffset + viewLength || viewOffset + viewLength > buffer.Length)
                throw new FormatException("accessor data extends past its bufferView or buffer");
        }

        // forceStride: null = use bufferView byteStride, -1 = tightly packed (sparse data)
        void read_view(int viewIndex, int accessorOffset, int count, int nComponents, int componentType, bool normalized, int compSize, double[] values, int? forceStride)
        {
            byte[] buffer;
            long start;
            int stride;
            locate_view(viewIndex, accessorOffset, count, nComponents, compSize, forceStride, out buffer, out start, out stride);
            if (count == 0)
                return;
            for (int i = 0; i < count; ++i) {
                if (limits != null && (i & 1023) == 0) check_cancel();
                long elemStart = start + (long)i * stride;
                for (int j = 0; j < nComponents; ++j)
                    values[(long)i * nComponents + j] = read_component(buffer, (int)(elemStart + j * compSize), componentType, normalized);
            }
        }


        static double read_component(byte[] b, int offset, int componentType, bool normalized)
        {
            switch (componentType) {
                case 5120: { double v = (sbyte)b[offset]; return normalized ? Math.Max(v / 127.0, -1.0) : v; }
                case 5121: { double v = b[offset]; return normalized ? v / 255.0 : v; }
                case 5122: { double v = BitConverter.ToInt16(b, offset); return normalized ? Math.Max(v / 32767.0, -1.0) : v; }
                case 5123: { double v = BitConverter.ToUInt16(b, offset); return normalized ? v / 65535.0 : v; }
                case 5125: return BitConverter.ToUInt32(b, offset);
                case 5126: return BitConverter.ToSingle(b, offset);
            }
            throw new FormatException("unknown componentType " + componentType);
        }

        static int component_size(int componentType)
        {
            switch (componentType) {
                case 5120: case 5121: return 1;
                case 5122: case 5123: return 2;
                case 5125: case 5126: return 4;
            }
            throw new FormatException("unknown componentType " + componentType);
        }

        static int type_components(string type)
        {
            switch (type) {
                case "SCALAR": return 1;
                case "VEC2": return 2;
                case "VEC3": return 3;
                case "VEC4": return 4;
                case "MAT2": return 4;
                case "MAT3": return 9;
                case "MAT4": return 16;
            }
            throw new FormatException("unknown accessor type " + type);
        }



        ReadOptions readOptions;

        static bool is_index_type(int componentType) { return componentType == 5121 || componentType == 5123 || componentType == 5125; }

        // a normal that lies in the plane of a flattened node has no direction there: it stays as in the file
        static Vector3f turned_normal(Matrix3d normalXform, Vector3f normal)
        {
            Vector3d n = (normalXform * (Vector3d)normal).Normalized;
            return (n == Vector3d.Zero) ? (Vector3f)((Vector3d)normal).Normalized : (Vector3f)n;
        }

        // inverse transpose of the linear part without an absolute determinant limit (scale^3 fell below it for a
        // node scale of about 2e-3, #1827): the cofactor matrix is the inverse transpose times the determinant
        static Matrix3d normal_matrix(Matrix3d linear)
        {
            double lmax = Math.Max(Math.Max(Math.Abs(linear.Row0.MaxAbs), Math.Abs(linear.Row1.MaxAbs)), Math.Abs(linear.Row2.MaxAbs));
            if (lmax > 0 && !double.IsInfinity(lmax) && !double.IsNaN(lmax)) {
                Vector3d r0 = linear.Row0 / lmax, r1 = linear.Row1 / lmax, r2 = linear.Row2 / lmax;
                // no limit on the determinant: a node scale of 100 x 0.01 x 0.01 is regular, and its normals must still be turned (#3930).
                // The cofactors are scaled to 1 again, else their small entries are cut off when a normal is normalized
                Vector3d c0 = r1.Cross(r2), c1 = r2.Cross(r0), c2 = r0.Cross(r1);
                double cmax = Math.Max(Math.Max(c0.MaxAbs, c1.MaxAbs), c2.MaxAbs);
                if (cmax > 0) {
                    // the sign by which the triangles are turned round, also where the determinant is only rounding (a flattened node)
                    double s = (linear.Determinant < 0 ? -1 : 1) / cmax;
                    return new Matrix3d(s * c0, s * c1, s * c2, true);
                }
            }
            return Matrix3d.Identity;
        }


        // The rest pose of skinned meshes (glTF 2.0 3.7.3): vertex = sum over its joints of weight * joint node's global
        // transform * inverse bind matrix * stored vertex, the weights taken as shares of their sum (#3723).
        class SkinPose
        {
            readonly GLTFReader reader;
            readonly List<object> nodes;
            int[] parent;
            Affine3d?[] global;
            readonly Dictionary<int, Affine3d[]> skins = new Dictionary<int, Affine3d[]>();

            public SkinPose(GLTFReader reader, List<object> nodes)
            {
                this.reader = reader;
                this.nodes = nodes;
            }

            // the primitives in world coordinates, or null if the skin cannot be applied to all of them (missing or bad data)
            public List<Primitive> Apply(List<Primitive> prims, object skin)
            {
                try {
                    reader.check_cancel();
                    Affine3d[] joints = joint_matrices(to_int(skin));      // (a bad number is a skin that cannot be applied)
                    var result = new List<Primitive>(prims.Count);
                    var posedSets = new Dictionary<int, (Vector3d[] Positions, Vector3f[] Normals, bool[] Mirrored)>();
                    foreach (Primitive p in prims) {
                        reader.check_cancel();
                        result.Add(pose(p, joints, posedSets));
                    }
                    return result;
                } catch (GLTFLimitException) {
                    throw;
                } catch (OperationCanceledException) when (reader.limits != null && (reader.limits.Cancelled || reader.limits.Cancel.IsCancellationRequested)) {
                    throw;
                } catch (Exception) {
                    return null;
                }
            }

            Primitive pose(Primitive p, Affine3d[] joints, Dictionary<int, (Vector3d[] Positions, Vector3f[] Normals, bool[] Mirrored)> posedSets)
            {
                int nv = p.Positions.Length;
                Vector3d[] posedPos;
                Vector3f[] posedNorm;
                bool[] mirrored;
                if (p.VertexSetId >= 0 && posedSets.TryGetValue(p.VertexSetId, out var cached)) {
                    posedPos = cached.Positions;
                    posedNorm = cached.Normals;
                    mirrored = cached.Mirrored;
                } else {
                    var sum = new double[nv];
                    var linear0 = new Vector3d[nv];
                    var linear1 = new Vector3d[nv];
                    var linear2 = new Vector3d[nv];
                    var shift = new Vector3d[nv];
                    for (int set = 0; set == 0 || p.Attributes.ContainsKey("JOINTS_" + set); ++set) {
                        reader.check_cancel();
                        double[] j = reader.read_accessor(to_int(p.Attributes["JOINTS_" + set]), 4);
                        double[] w = reader.read_accessor(to_int(p.Attributes["WEIGHTS_" + set]), 4);
                        if (j.Length != 4 * nv || w.Length != 4 * nv)
                            throw new FormatException("joints or weights do not match the vertices");
                        for (int i = 0; i < 4 * nv; ++i) {
                            if ((i & 1023) == 0)
                                reader.check_cancel();
                            double weight = w[i];
                            if (weight == 0)
                                continue;
                            Affine3d m = joints[(int)j[i]];
                            int v = i / 4;
                            sum[v] += weight;
                            linear0[v] += weight * m.Linear.Row0;
                            linear1[v] += weight * m.Linear.Row1;
                            linear2[v] += weight * m.Linear.Row2;
                            shift[v] += weight * m.T;
                        }
                    }

                    posedPos = new Vector3d[nv];
                    posedNorm = p.Normals != null ? new Vector3f[nv] : null;
                    mirrored = new bool[nv];
                    for (int v = 0; v < nv; ++v) {
                        if ((v & 1023) == 0)
                            reader.check_cancel();
                        if (!(sum[v] > 0))
                            throw new FormatException("a vertex has no joint weight");
                        var linear = new Matrix3d(linear0[v] / sum[v], linear1[v] / sum[v], linear2[v] / sum[v], true);
                        Vector3d pos = linear * p.Positions[v] + shift[v] / sum[v];
                        if (!pos.IsFinite)
                            throw new FormatException("a posed vertex is not finite");
                        posedPos[v] = pos;
                        mirrored[v] = linear.Determinant < 0;
                        if (p.Normals != null)
                            posedNorm[v] = turned_normal(normal_matrix(linear), p.Normals[v]);
                    }
                    if (p.VertexSetId >= 0)
                        posedSets[p.VertexSetId] = (posedPos, posedNorm, mirrored);
                }

                var posed = new Primitive() {
                    Positions = posedPos, Normals = posedNorm,
                    Colors = p.Colors, UVs = p.UVs, Triangles = new List<Index3i>(p.Triangles.Count),
                    MaterialIndex = p.MaterialIndex, VertexSetId = p.VertexSetId
                };
                int ti = 0;
                foreach (Index3i t in p.Triangles) {    // (a mirroring joint turns its triangles round, as a mirroring node does)
                    if ((ti++ & 1023) == 0)
                        reader.check_cancel();
                    posed.Triangles.Add(t.a >= 0 && t.a < nv && mirrored[t.a] ? new Index3i(t.a, t.c, t.b) : t);
                }
                return posed;
            }

            Affine3d[] joint_matrices(int skin)
            {
                Affine3d[] result;
                if (skins.TryGetValue(skin, out result))
                    return result ?? throw new FormatException("the skin cannot be applied");
                skins[skin] = null;     // (until it is complete: a bad skin is tried once, not once per mesh node)
                Dictionary<string, object> s = get_list(reader.root, "skins")[skin] as Dictionary<string, object>;
                List<object> joints = get_list(s, "joints");
                double[] bind = null;
                if (s.ContainsKey("inverseBindMatrices")) {
                    int ibmIdx = to_int(s["inverseBindMatrices"]);
                    reader.check_viewless_accessor_limit(ibmIdx, "inverseBindMatrices");
                    bind = reader.read_accessor(ibmIdx, 16);
                    if (bind.Length < 16 * joints.Count)
                        throw new FormatException("fewer inverse bind matrices than joints");
                }
                result = new Affine3d[joints.Count];
                var m = new double[16];
                for (int k = 0; k < result.Length; ++k) {
                    if ((k & 255) == 0)
                        reader.check_cancel();
                    result[k] = node_global(to_int(joints[k]), 0);
                    if (bind != null) {
                        Array.Copy(bind, 16 * k, m, 0, 16);
                        result[k] = result[k] * Affine3d.FromColumnMajor(m);
                    }
                }
                skins[skin] = result;
                return result;
            }

            Affine3d node_global(int ni, int depth)
            {
                if (parent == null) {
                    parent = new int[nodes.Count];
                    global = new Affine3d?[nodes.Count];
                    for (int i = 0; i < parent.Length; ++i)
                        parent[i] = -1;
                    for (int i = 0; i < nodes.Count; ++i)
                        foreach (object c in get_list(nodes[i] as Dictionary<string, object>, "children")) {
                            int child = to_int(c);
                            if (child >= 0 && child < parent.Length)
                                parent[child] = i;
                        }
                }
                if (depth > 256)
                    throw new FormatException("glTF node hierarchy is invalid");
                if (global[ni] == null) {
                    Affine3d local = node_matrix(nodes[ni] as Dictionary<string, object>);
                    global[ni] = parent[ni] < 0 ? local : node_global(parent[ni], depth + 1) * local;
                }
                return global[ni].Value;
            }
        }


        static (int, int, int) canonical_tri(int a, int b, int c)
        {
            if (a > b) { int t = a; a = b; b = t; }
            if (b > c) { int t = b; b = c; c = t; }
            if (a > b) { int t = a; a = b; b = t; }
            return (a, b, c);
        }

        // usedEdges: directed edges of the earlier primitives on this vertex set, with their counts.
        // usedTris: canonical sorted vertex triples of valid triangles of earlier primitives on this vertex set.
        // Returns true (and adds p's edges and triangles) only if p meets earlier primitives in plain seams:
        // on every common edge there is exactly one earlier triangle and one of p's own, in opposite directions,
        // and no triangle of p is the same as or the back of an earlier one.
        bool take_edges(Primitive p, Dictionary<(int, int), int> usedEdges, HashSet<(int, int, int)> usedTris)
        {
            int nv = p.Positions.Length;
            var own = new Dictionary<(int, int), int>();
            var valid = new List<Index3i>(p.Triangles.Count);
            for (int ti = 0; ti < p.Triangles.Count; ++ti) {
                if (limits != null && (ti & 1023) == 0) check_cancel();
                Index3i t = p.Triangles[ti];
                if (t.a < 0 || t.b < 0 || t.c < 0 || t.a >= nv || t.b >= nv || t.c >= nv || t.a == t.b || t.b == t.c || t.a == t.c)
                    continue;
                valid.Add(t);
                for (int k = 0; k < 3; ++k) {
                    int a = t[k], b = t[(k + 1) % 3];
                    own[(a, b)] = count_edge(own, a, b) + 1;
                }
            }
            if (usedEdges.Count > 0) {
                for (int vi = 0; vi < valid.Count; ++vi) {
                    if (limits != null && (vi & 1023) == 0) check_cancel();
                    Index3i t = valid[vi];
                    int seams = 0;
                    for (int k = 0; k < 3; ++k) {
                        int a = t[k], b = t[(k + 1) % 3];
                        int same = count_edge(usedEdges, a, b), opposite = count_edge(usedEdges, b, a);
                        if (same + opposite == 0)
                            continue;
                        if (same != 0 || opposite != 1 || count_edge(own, a, b) + count_edge(own, b, a) != 1)
                            return false;
                        ++seams;
                    }
                    if (seams == 3 && usedTris.Contains(canonical_tri(t.a, t.b, t.c)))
                        return false;
                }
            }
            foreach (var e in own)
                usedEdges[e.Key] = count_edge(usedEdges, e.Key.Item1, e.Key.Item2) + e.Value;
            for (int vi = 0; vi < valid.Count; ++vi) {
                Index3i t = valid[vi];
                usedTris.Add(canonical_tri(t.a, t.b, t.c));
            }
            return true;
        }
        static int count_edge(Dictionary<(int, int), int> edges, int a, int b) { return edges.TryGetValue((a, b), out int n) ? n : 0; }

        bool[] resolve_own_vertices(List<Primitive> prims)
        {
            if (prims.Count <= 1)
                return null;
            var setUses = new Dictionary<int, int>();
            bool anyShared = false;
            for (int pi = 0; pi < prims.Count; ++pi) {
                int vsid = prims[pi].VertexSetId;
                if (vsid >= 0) {
                    int uses = setUses.TryGetValue(vsid, out int prev) ? prev + 1 : 1;
                    setUses[vsid] = uses;
                    if (uses > 1)
                        anyShared = true;
                }
            }
            if (!anyShared)
                return null;
            var usedEdges = new Dictionary<int, Dictionary<(int, int), int>>();
            var usedTris = new Dictionary<int, HashSet<(int, int, int)>>();
            bool[] ownVertices = null;
            for (int pi = 0; pi < prims.Count; ++pi) {
                Primitive p = prims[pi];
                if (p.VertexSetId < 0 || setUses[p.VertexSetId] <= 1)
                    continue;
                if (!usedEdges.TryGetValue(p.VertexSetId, out Dictionary<(int, int), int> usedE)) {
                    usedEdges[p.VertexSetId] = usedE = new Dictionary<(int, int), int>();
                    usedTris[p.VertexSetId] = new HashSet<(int, int, int)>();
                }
                // A primitive that meets earlier primitives of this block in more than plain seams
                // (a duplicate layer, a back side, or a body sharing an edge/wall) keeps its own vertices:
                // on shared vertices DMesh3Builder would drop duplicate triangles or detach non-manifold ones.
                if (!take_edges(p, usedE, usedTris[p.VertexSetId])) {
                    if (ownVertices == null)
                        ownVertices = new bool[prims.Count];
                    ownVertices[pi] = true;
                }
            }
            return ownVertices;
        }


        void append_mesh(List<Primitive> prims, bool[] ownVertices, Affine3d xform, string name, IMeshBuilder builder, int[] builderMaterialIds)
        {
            bool bNormals = false, bColors = false, bUVs = false;
            foreach (Primitive p in prims) {
                bNormals |= p.Normals != null;
                bColors |= p.Colors != null;
                bUVs |= p.UVs != null;
            }
            if (bNormals && prims.Exists(p => p.Normals == null))
                emit_warning("some primitives of a glTF mesh have no normals: their vertices get a default normal");
            if (bColors && prims.Exists(p => p.Colors == null))
                emit_warning("some primitives of a glTF mesh have no colors: their vertices are white");
            if (bUVs && prims.Exists(p => p.UVs == null))
                emit_warning("some primitives of a glTF mesh have no UVs: their vertices get the UV (0, 0)");
            bool bGroups = prims.Count > 1;
            int meshID = builder.AppendNewMesh(bNormals, bColors, bUVs, bGroups);
            if (builder is DMesh3Builder dmb) {
                long totalV = 0, totalT = 0;
                HashSet<int> reservedSets = null;
                for (int pi = 0; pi < prims.Count; ++pi) {
                    int vsid = prims[pi].VertexSetId;
                    bool own = ownVertices != null && ownVertices[pi];
                    bool addV = own || vsid < 0;
                    if (!addV) {
                        if (reservedSets == null)
                            reservedSets = new HashSet<int>();
                        addV = reservedSets.Add(vsid);
                    }
                    if (addV)
                        totalV += prims[pi].Positions.Length;
                    totalT += prims[pi].Triangles.Count;
                }
                if (totalV <= int.MaxValue && totalT <= int.MaxValue)
                    dmb.ReserveActiveMesh((int)totalV, (int)totalT);
            }
            if (name != null && builder.SupportsMetaData)
                builder.AppendMetaData("name", name);
            if (builderMaterialIds != null) {
                int firstMat = -1;
                bool hasUnassigned = false;
                bool multiDistinct = false;
                for (int pi = 0; pi < prims.Count; ++pi) {
                    int m = prims[pi].MaterialIndex;
                    if (m < 0) {
                        hasUnassigned = true;
                        continue;
                    }
                    if (firstMat < 0)
                        firstMat = m;
                    else if (m != firstMat)
                        multiDistinct = true;
                }
                if (firstMat >= 0 && firstMat < builderMaterialIds.Length && builderMaterialIds[firstMat] >= 0)
                    builder.AssignMaterial(builderMaterialIds[firstMat], meshID);
                if (multiDistinct || (firstMat >= 0 && hasUnassigned))
                    emit_warning("glTF mesh has primitives with multiple distinct materials; IMeshBuilder stores one material per mesh");
            }

            Matrix3d linear = xform.Linear;
            bool bFlip = linear.Determinant < 0;
            Matrix3d normalXform = normal_matrix(linear);

            Dictionary<int, int[]> vertexMaps = new Dictionary<int, int[]>();
            int nInvalid = 0;
            for (int pi = 0; pi < prims.Count; ++pi) {
                Primitive p = prims[pi];
                int[] map;
                bool own = ownVertices != null && ownVertices[pi];
                if (own || p.VertexSetId < 0 || !vertexMaps.TryGetValue(p.VertexSetId, out map)) {
                    map = new int[p.Positions.Length];
                    for (int i = 0; i < p.Positions.Length; ++i) {
                        if (limits != null && (i & 1023) == 0) check_cancel();
                        Vector3d pos = xform.TransformPoint(p.Positions[i]);
                        if (ReadOptions.RejectsPosition(readOptions, pos.x, pos.y, pos.z))
                            throw new FormatException(ReadOptions.NonFinitePosition(pos.x, pos.y, pos.z).message);
                        NewVertexInfo info = new NewVertexInfo(pos);
                        if (bNormals) {
                            info.bHaveN = true;
                            info.n = (p.Normals != null) ? turned_normal(normalXform, p.Normals[i]) : Vector3f.AxisY;
                        }
                        if (bColors) {
                            info.bHaveC = true;
                            info.c = (p.Colors != null) ? p.Colors[i] : Vector3f.One;
                        }
                        if (bUVs) {
                            info.bHaveUV = true;
                            info.uv = (p.UVs != null) ? p.UVs[i] : Vector2f.Zero;
                        }
                        map[i] = builder.AppendVertex(info);
                    }
                    if (p.VertexSetId >= 0 && !own)
                        vertexMaps[p.VertexSetId] = map;
                }
                for (int ti = 0; ti < p.Triangles.Count; ++ti) {
                    if (limits != null && (ti & 1023) == 0) check_cancel();
                    Index3i t = p.Triangles[ti];
                    if (t.a < 0 || t.b < 0 || t.c < 0 || t.a >= map.Length || t.b >= map.Length || t.c >= map.Length
                        || t.a == t.b || t.b == t.c || t.a == t.c) {
                        nInvalid++;
                        continue;
                    }
                    int a = map[t.a], b = bFlip ? map[t.c] : map[t.b], c = bFlip ? map[t.b] : map[t.c];
                    if (bGroups)
                        builder.AppendTriangle(a, b, c, pi);
                    else
                        builder.AppendTriangle(a, b, c);
                }
            }
            if (nInvalid > 0)
                emit_warning(string.Format("skipped {0} degenerate or invalid glTF triangles", nInvalid));
        }


        List<object> get_optional_array_with_warning(Dictionary<string, object> d, string key)
        {
            if (d == null || !d.TryGetValue(key, out object raw))
                return EmptyList;
            if (raw is List<object> list)
                return list;
            emit_warning("glTF '" + key + "' is not an array; ignoring");
            return EmptyList;
        }

        List<PbrMaterial> read_materials()
        {
            List<object> mats = get_optional_array_with_warning(root, "materials");
            List<PbrMaterial> result = new List<PbrMaterial>(mats.Count);
            if (mats.Count == 0)
                return result;
            List<object> textures = get_optional_array_with_warning(root, "textures");
            List<object> images = get_optional_array_with_warning(root, "images");
            List<object> bufferViews = get_optional_array_with_warning(root, "bufferViews");
            Dictionary<int, PbrImageData> parsedImages = new Dictionary<int, PbrImageData>();
            Dictionary<(int bufferIdx, int byteOffset, int byteLength), byte[]> bufferViewBytes = new Dictionary<(int, int, int), byte[]>();
            long maxCopiedImageBytes = 0;
            for (int bi = 0; bi < buffers.Count; ++bi) {
                if (buffers[bi] != null)
                    maxCopiedImageBytes += buffers[bi].Length;
            }
            long copiedImageBytes = 0;
            for (int mi = 0; mi < mats.Count; ++mi) {
                Dictionary<string, object> mObj = mats[mi] as Dictionary<string, object>;
                if (mObj == null) {
                    emit_warning("glTF material " + mi + " is not an object; skipping material");
                    result.Add(null);
                    continue;
                }
                PbrMaterial mat = new PbrMaterial();
                mat.id = mi;
                mat.name = get_string(mObj, "name", string.Empty);
                if (mObj.TryGetValue("doubleSided", out object dsRaw)) {
                    if (dsRaw is bool ds)
                        mat.DoubleSided = ds;
                    else
                        emit_warning("glTF material " + mi + " doubleSided is not a boolean; ignoring");
                }
                if (mObj.TryGetValue("alphaMode", out object amRaw)) {
                    string am = amRaw as string;
                    if (am == null) {
                        emit_warning("glTF material " + mi + " alphaMode is not a string; defaulting to OPAQUE");
                    } else if (am == "OPAQUE") mat.AlphaMode = PbrAlphaMode.Opaque;
                    else if (am == "MASK") mat.AlphaMode = PbrAlphaMode.Mask;
                    else if (am == "BLEND") mat.AlphaMode = PbrAlphaMode.Blend;
                    else {
                        emit_warning("glTF material " + mi + " has unknown alphaMode '" + am + "', defaulting to OPAQUE");
                        mat.AlphaMode = PbrAlphaMode.Opaque;
                    }
                }
                if (mObj.TryGetValue("alphaCutoff", out object cutoffRaw)) {
                    if (try_read_finite_float(cutoffRaw, "material " + mi + " alphaCutoff", out float cutoff)) {
                        if (cutoff < 0.0f)
                            emit_warning("glTF material " + mi + " alphaCutoff is negative; ignoring");
                        else
                            mat.AlphaCutoff = cutoff;
                    }
                }
                if (mObj.TryGetValue("emissiveFactor", out object emRaw)) {
                    if (try_read_unit_vec3(emRaw, "material " + mi + " emissiveFactor", out Vector3f em))
                        mat.EmissiveFactor = em;
                }

                if (mObj.TryGetValue("pbrMetallicRoughness", out object pbrRaw)) {
                    Dictionary<string, object> pbr = pbrRaw as Dictionary<string, object>;
                    if (pbr == null) {
                        emit_warning("glTF material " + mi + " pbrMetallicRoughness is not an object; skipping PBR properties");
                    } else {
                        if (pbr.TryGetValue("baseColorFactor", out object bcRaw)) {
                            if (try_read_unit_vec4(bcRaw, "material " + mi + " baseColorFactor", out Vector4f bc))
                                mat.BaseColorFactor = bc;
                        }
                        if (pbr.TryGetValue("metallicFactor", out object mfRaw)) {
                            if (try_read_unit_float(mfRaw, "material " + mi + " metallicFactor", out float mf))
                                mat.MetallicFactor = mf;
                        }
                        if (pbr.TryGetValue("roughnessFactor", out object rfRaw)) {
                            if (try_read_unit_float(rfRaw, "material " + mi + " roughnessFactor", out float rf))
                                mat.RoughnessFactor = rf;
                        }
                        read_texture_ref(pbr, "baseColorTexture", textures, images, bufferViews, parsedImages, bufferViewBytes, maxCopiedImageBytes, ref copiedImageBytes, mi, out string bcUri, out PbrImageData bcImg);
                        mat.BaseColorTextureUri = bcUri;
                        mat.BaseColorImage = bcImg;
                        read_texture_ref(pbr, "metallicRoughnessTexture", textures, images, bufferViews, parsedImages, bufferViewBytes, maxCopiedImageBytes, ref copiedImageBytes, mi, out string mrUri, out PbrImageData mrImg);
                        mat.MetallicRoughnessTextureUri = mrUri;
                        mat.MetallicRoughnessImage = mrImg;
                    }
                }
                read_texture_ref(mObj, "normalTexture", textures, images, bufferViews, parsedImages, bufferViewBytes, maxCopiedImageBytes, ref copiedImageBytes, mi, out string nUri, out PbrImageData nImg);
                mat.NormalTextureUri = nUri;
                mat.NormalImage = nImg;
                read_texture_ref(mObj, "occlusionTexture", textures, images, bufferViews, parsedImages, bufferViewBytes, maxCopiedImageBytes, ref copiedImageBytes, mi, out string oUri, out PbrImageData oImg);
                mat.OcclusionTextureUri = oUri;
                mat.OcclusionImage = oImg;
                read_texture_ref(mObj, "emissiveTexture", textures, images, bufferViews, parsedImages, bufferViewBytes, maxCopiedImageBytes, ref copiedImageBytes, mi, out string eUri, out PbrImageData eImg);
                mat.EmissiveTextureUri = eUri;
                mat.EmissiveImage = eImg;
                result.Add(mat);
            }
            return result;
        }

        bool try_read_finite_float(object o, string label, out float f)
        {
            f = 0.0f;
            if (!try_to_double(o, out double d)) {
                emit_warning("glTF " + label + " is not a number; ignoring");
                return false;
            }
            f = (float)d;
            if (!MathUtil.IsFinite(d) || !MathUtil.IsFinite(f)) {
                emit_warning("glTF " + label + " is not finite; ignoring");
                return false;
            }
            return true;
        }

        bool try_read_unit_float(object o, string label, out float result)
        {
            if (!try_read_finite_float(o, label, out float f)) {
                result = 0.0f;
                return false;
            }
            if (f < 0.0f || f > 1.0f) {
                emit_warning("glTF " + label + " (" + MeshIOUtil.FormatFloat(f) + ") is outside [0, 1]; clamping");
                result = MathUtil.Clamp(f, 0.0f, 1.0f);
                return true;
            }
            result = f;
            return true;
        }

        bool try_read_unit_vec3(object o, string label, out Vector3f v)
        {
            v = Vector3f.Zero;
            List<object> list = o as List<object>;
            if (list == null || list.Count != 3) {
                emit_warning("glTF " + label + " must be an array of 3 numbers; ignoring");
                return false;
            }
            if (!try_read_unit_float(list[0], label + "[0]", out float x) ||
                !try_read_unit_float(list[1], label + "[1]", out float y) ||
                !try_read_unit_float(list[2], label + "[2]", out float z))
                return false;
            v = new Vector3f(x, y, z);
            return true;
        }

        bool try_read_unit_vec4(object o, string label, out Vector4f v)
        {
            v = Vector4f.One;
            List<object> list = o as List<object>;
            if (list == null || list.Count != 4) {
                emit_warning("glTF " + label + " must be an array of 4 numbers; ignoring");
                return false;
            }
            if (!try_read_unit_float(list[0], label + "[0]", out float x) ||
                !try_read_unit_float(list[1], label + "[1]", out float y) ||
                !try_read_unit_float(list[2], label + "[2]", out float z) ||
                !try_read_unit_float(list[3], label + "[3]", out float w))
                return false;
            v = new Vector4f(x, y, z, w);
            return true;
        }

        void read_texture_ref(
            Dictionary<string, object> parent,
            string key,
            List<object> textures,
            List<object> images,
            List<object> bufferViews,
            Dictionary<int, PbrImageData> parsedImages,
            Dictionary<(int bufferIdx, int byteOffset, int byteLength), byte[]> bufferViewBytes,
            long maxCopiedImageBytes,
            ref long copiedImageBytes,
            int matIndex,
            out string uri,
            out PbrImageData image)
        {
            uri = null;
            image = null;
            if (!parent.TryGetValue(key, out object rawInfo))
                return;
            Dictionary<string, object> info = rawInfo as Dictionary<string, object>;
            if (info == null) {
                emit_warning("glTF material " + matIndex + " " + key + " is not an object; skipping texture");
                return;
            }
            if (!info.TryGetValue("index", out object idxRaw) || !try_to_int(idxRaw, out int texIdx)) {
                emit_warning("glTF material " + matIndex + " " + key + " has missing or invalid texture index; skipping texture");
                return;
            }
            if (texIdx < 0 || texIdx >= textures.Count) {
                emit_warning("glTF material " + matIndex + " " + key + " references invalid texture index " + texIdx + "; skipping texture");
                return;
            }
            Dictionary<string, object> texObj = textures[texIdx] as Dictionary<string, object>;
            if (texObj == null) {
                emit_warning("glTF texture " + texIdx + " is not an object; skipping texture");
                return;
            }
            if (info.TryGetValue("texCoord", out object tcRaw) && try_to_int(tcRaw, out int tc) && tc != 0)
                emit_warning("glTF material " + matIndex + " " + key + " uses texCoord " + tc + ", which is not read (only TEXCOORD_0 is supported)");
            Dictionary<string, object> exts = get_obj(info, "extensions");
            if (exts != null && exts.ContainsKey("KHR_texture_transform"))
                emit_warning("glTF material " + matIndex + " " + key + " uses KHR_texture_transform, which is ignored");
            if (!texObj.TryGetValue("source", out object srcRaw)) {
                emit_warning("glTF material " + matIndex + " " + key + " (texture " + texIdx + ") has no image source; texture ignored");
                return;
            }
            if (!try_to_int(srcRaw, out int imgIdx) || imgIdx < 0 || imgIdx >= images.Count) {
                emit_warning("glTF texture " + texIdx + " references invalid image index; skipping texture");
                return;
            }
            Dictionary<string, object> imgObj = images[imgIdx] as Dictionary<string, object>;
            if (imgObj == null) {
                emit_warning("glTF image " + imgIdx + " is not an object; skipping texture");
                return;
            }
            if (parsedImages.TryGetValue(imgIdx, out PbrImageData cached)) {
                image = cached;
                return;
            }
            string imgName = get_string(imgObj, "name", string.Empty);
            if (imgObj.TryGetValue("uri", out object rawUriObj)) {
                string rawUri = rawUriObj as string;
                if (rawUri == null) {
                    emit_warning("glTF image " + imgIdx + " uri is not a string; skipping texture");
                    parsedImages[imgIdx] = null;
                    return;
                }
                if (rawUri.StartsWith("data:", StringComparison.OrdinalIgnoreCase)) {
                    image = read_data_uri_image(rawUri, imgObj, imgIdx, imgName);
                    parsedImages[imgIdx] = image;
                    return;
                }
                uri = rawUri;
                return;
            }
            if (imgObj.ContainsKey("bufferView")) {
                image = read_buffer_view_image(imgObj, imgIdx, imgName, bufferViews, bufferViewBytes, maxCopiedImageBytes, ref copiedImageBytes);
                parsedImages[imgIdx] = image;
                return;
            }
            emit_warning("glTF material " + matIndex + " " + key + " references image " + imgIdx + " without a URI or bufferView; texture ignored");
            parsedImages[imgIdx] = null;
        }

        PbrImageData read_buffer_view_image(
            Dictionary<string, object> imgObj,
            int imgIdx,
            string imgName,
            List<object> bufferViews,
            Dictionary<(int bufferIdx, int byteOffset, int byteLength), byte[]> bufferViewBytes,
            long maxCopiedImageBytes,
            ref long copiedImageBytes)
        {
            check_cancel();
            string mimeType = get_string(imgObj, "mimeType", null);
            if (string.IsNullOrWhiteSpace(mimeType)) {
                emit_warning("glTF embedded image " + imgIdx + " (bufferView) is missing mimeType; skipping texture");
                return null;
            }
            if (!imgObj.TryGetValue("bufferView", out object bvIdxRaw) || !try_to_int(bvIdxRaw, out int bvIdx) || bvIdx < 0 || bvIdx >= bufferViews.Count) {
                emit_warning("glTF embedded image " + imgIdx + " references invalid bufferView index; skipping texture");
                return null;
            }
            Dictionary<string, object> bv = bufferViews[bvIdx] as Dictionary<string, object>;
            if (bv == null) {
                emit_warning("glTF embedded image " + imgIdx + " references non-object bufferView " + bvIdx + "; skipping texture");
                return null;
            }
            if (!bv.TryGetValue("buffer", out object bufIdxRaw) || !try_to_int(bufIdxRaw, out int bufIdx) || bufIdx < 0 || bufIdx >= buffers.Count) {
                emit_warning("glTF embedded image " + imgIdx + " bufferView " + bvIdx + " references invalid buffer index; skipping texture");
                return null;
            }
            int byteOffset = 0;
            if (bv.TryGetValue("byteOffset", out object offRaw)) {
                if (!try_to_int(offRaw, out byteOffset) || byteOffset < 0) {
                    emit_warning("glTF embedded image " + imgIdx + " bufferView " + bvIdx + " has invalid byteOffset; skipping texture");
                    return null;
                }
            }
            if (!bv.TryGetValue("byteLength", out object lenRaw) || !try_to_int(lenRaw, out int byteLength) || byteLength <= 0) {
                emit_warning("glTF embedded image " + imgIdx + " bufferView " + bvIdx + " has invalid or zero byteLength; skipping texture");
                return null;
            }
            byte[] buf = buffers[bufIdx];
            if ((long)byteOffset + (long)byteLength > buf.Length) {
                emit_warning("glTF embedded image " + imgIdx + " bufferView " + bvIdx + " extends past buffer " + bufIdx + "; skipping texture");
                return null;
            }
            var rangeKey = (bufIdx, byteOffset, byteLength);
            if (!bufferViewBytes.TryGetValue(rangeKey, out byte[] bytes)) {
                if (copiedImageBytes + (long)byteLength > maxCopiedImageBytes) {
                    emit_warning("glTF embedded image " + imgIdx + " bufferView " + bvIdx + " exceeds total buffer bytes budget (" + (copiedImageBytes + byteLength) + " > " + maxCopiedImageBytes + "); skipping texture");
                    return null;
                }
                bytes = new byte[byteLength];
                Buffer.BlockCopy(buf, byteOffset, bytes, 0, byteLength);
                bufferViewBytes[rangeKey] = bytes;
                copiedImageBytes += byteLength;
            }
            return new PbrImageData(bytes, mimeType.Trim(), imgName);
        }

        PbrImageData read_data_uri_image(string rawUri, Dictionary<string, object> imgObj, int imgIdx, string imgName)
        {
            int comma = rawUri.IndexOf(',');
            if (comma < 5) {
                emit_warning("glTF image " + imgIdx + " has malformed data URI; skipping texture");
                return null;
            }
            string header = rawUri.Substring(5, comma - 5);
            if (!header.EndsWith(";base64", StringComparison.OrdinalIgnoreCase)) {
                emit_warning("glTF image " + imgIdx + " has a data URI that is not base64; skipping texture");
                return null;
            }
            string headerNoB64 = header.Substring(0, header.Length - 7);
            int paramSemi = headerNoB64.IndexOf(';');
            string mimeType = (paramSemi >= 0 ? headerNoB64.Substring(0, paramSemi) : headerNoB64).Trim();
            if (mimeType.Length == 0)
                mimeType = get_string(imgObj, "mimeType", string.Empty).Trim();
            if (mimeType.Length == 0) {
                emit_warning("glTF image " + imgIdx + " data URI is missing mimeType; skipping texture");
                return null;
            }
            check_cancel();
            string payload = rawUri.Substring(comma + 1);
            if (limits != null && limits.HasFileBytesLimit) {
                long estBytes = (((long)payload.Length + 3L) / 4L) * 3L;
                if (estBytes > limits.EffectiveFileBytesCap)
                    throw_limit("glTF base64 image {0} exceeds MaxFileBytes ({1} bytes > {2} bytes)", imgIdx, estBytes, limits.EffectiveFileBytesCap);
            }
            if (string.IsNullOrWhiteSpace(payload)) {
                emit_warning("glTF image " + imgIdx + " data URI payload is empty; skipping texture");
                return null;
            }
            byte[] bytes;
            try {
                bytes = Convert.FromBase64String(payload);
            } catch (FormatException) {
                emit_warning("glTF image " + imgIdx + " data URI has invalid base64 payload; skipping texture");
                return null;
            }
            check_cancel();
            if (bytes.Length == 0) {
                emit_warning("glTF image " + imgIdx + " data URI decoded to 0 bytes; skipping texture");
                return null;
            }
            return new PbrImageData(bytes, mimeType, imgName);
        }



        static Dictionary<string, object> get_obj(Dictionary<string, object> d, string key)
        {
            object o;
            return (d != null && d.TryGetValue(key, out o)) ? o as Dictionary<string, object> : null;
        }
        static readonly List<object> EmptyList = new List<object>();
        static List<object> get_list(Dictionary<string, object> d, string key)
        {
            object o;
            return (d != null && d.TryGetValue(key, out o) && o is List<object>) ? (List<object>)o : EmptyList;
        }
        static int get_int(Dictionary<string, object> d, string key, int def)
        {
            object o;
            return (d != null && d.TryGetValue(key, out o) && o is double) ? to_int(o) : def;
        }
        static bool get_bool(Dictionary<string, object> d, string key, bool def)
        {
            object o;
            return (d != null && d.TryGetValue(key, out o) && o is bool) ? (bool)o : def;
        }
        static string get_string(Dictionary<string, object> d, string key, string def)
        {
            object o;
            return (d != null && d.TryGetValue(key, out o) && o is string) ? (string)o : def;
        }
        static bool try_to_int(object o, out int value)
        {
            value = 0;
            if (o is double d && d >= int.MinValue && d <= int.MaxValue && MathUtil.IsFinite(d)) {
                value = MathUtil.ToIntSaturating(d);
                return true;
            }
            return false;
        }
        static bool try_to_double(object o, out double value)
        {
            if (o is double d) {
                value = d;
                return true;
            }
            value = 0.0;
            return false;
        }
        static int to_int(object o)
        {
            if (o is double == false)
                throw new FormatException("expected a number");
            double d = (double)o;
            if (d < int.MinValue || d > int.MaxValue)
                throw new FormatException("number out of range");
            return MathUtil.ToIntSaturating(d);
        }
        static double to_double(object o)
        {
            if (o is double == false)
                throw new FormatException("expected a number");
            return (double)o;
        }


        private void emit_warning(string sMessage)
        {
            var e = warningEvent;
            if (e != null)
                e(sMessage, null);
        }
    }
}
