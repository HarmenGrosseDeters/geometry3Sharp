using System;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using System.Text;

namespace g3
{
    /// <summary>
    /// Write glTF 2.0 files, as .glb (binary container, <see cref="WriteGLB"/>) or .gltf
    /// (JSON with embedded base64 buffer, <see cref="WriteGLTF"/>). No external .bin files are written.
    /// https://registry.khronos.org/glTF/specs/2.0/glTF-2.0.html
    /// 
    /// Each mesh becomes one node with one mesh and one primitive, named by WriteMesh.Name. Writes POSITION and, if enabled
    /// in the options (bPerVertexNormals/Colors/UVs) and present in the mesh, NORMAL, COLOR_0 (RGB, clamped to [0,1])
    /// and TEXCOORD_0. Meshes without triangles are written as point primitives, empty meshes as nodes without mesh.
    /// No materials are written unless <see cref="WriteMaterials"/> or <see cref="WriteOptions.bWriteMaterials"/> is true;
    /// when enabled, <see cref="PbrMaterial"/> entries in <see cref="WriteMesh.Materials"/> are written as glTF 2.0
    /// metallic-roughness materials (with optional texture URIs, embedded <see cref="PbrImageData"/> payloads as
    /// 4-byte aligned GLB <c>bufferView</c> entries or <c>data:</c> URIs in <c>.gltf</c>, and per-material primitives
    /// via <see cref="WriteMesh.TriToMaterialMap"/>).
    /// 
    /// glTF stores positions as 32-bit floats. With CenterNodes = true (default), each mesh is
    /// written relative to the center of its bounding box and the center is stored as node
    /// translation (in double precision), so large coordinates (eg UTM) keep their precision.
    /// GLTFReader applies the translation again when reading. Coordinates are not converted (glTF is Y-up, in meters).
    /// The write methods return Ok (or WriterError for invalid coordinates/materials); exceptions are not caught here.
    /// </summary>
    public class GLTFWriter
    {
        /// <summary>
        /// If true (default), vertices are written relative to the bounding box center and the center is the node translation
        /// </summary>
        public bool CenterNodes = true;

        /// <summary>
        /// If true (or if <see cref="WriteOptions.bWriteMaterials"/> is true), <see cref="PbrMaterial"/> entries in
        /// <see cref="WriteMesh.Materials"/> are written to the glTF materials table (default false, preserving
        /// byte-identical default output).
        /// </summary>
        public bool WriteMaterials = false;


        /// <summary>
        /// Write meshes as binary .glb to stream (the stream is flushed, not closed)
        /// </summary>
        public IOWriteResult WriteGLB(Stream stream, List<WriteMesh> vMeshes, WriteOptions options)
        {
            IOWriteResult nonFinite;
            if (MeshIOUtil.CheckFinite(vMeshes, options, false, true, true, out nonFinite, checkSeparateUVs: false) == false)
                return nonFinite;      // a coordinate that is not finite: the file would be unusable (#1873)
            bool writeMats = WriteMaterials || options.bWriteMaterials;
            if (writeMats && ValidateMaterials(vMeshes, options, out IOWriteResult matError) == false)
                return matError;
            byte[] bin;
            string json = build(vMeshes, options, false, writeMats, out bin, out int skippedNonPbr);
            byte[] jsonBytes = pad(new UTF8Encoding(false).GetBytes(json), (byte)' ');
            byte[] binBytes = pad(bin, 0);

            BinaryWriter w = new BinaryWriter(stream);
            int total = 12 + 8 + jsonBytes.Length + (binBytes.Length > 0 ? 8 + binBytes.Length : 0);
            w.Write(0x46546C67u);   // "glTF"
            w.Write(2u);
            w.Write((uint)total);
            w.Write((uint)jsonBytes.Length);
            w.Write(0x4E4F534Au);   // JSON
            w.Write(jsonBytes);
            if (binBytes.Length > 0) {
                w.Write((uint)binBytes.Length);
                w.Write(0x004E4942u);   // BIN
                w.Write(binBytes);
            }
            w.Flush();
            if (skippedNonPbr > 0)
                return new IOWriteResult(IOCode.Ok, skippedNonPbr + " material(s) are not PbrMaterial and were skipped");
            return IOWriteResult.Ok;
        }


        /// <summary>
        /// Write meshes as .gltf JSON to writer, with the buffer embedded as a base64 data URI
        /// </summary>
        public IOWriteResult WriteGLTF(TextWriter writer, List<WriteMesh> vMeshes, WriteOptions options)
        {
            IOWriteResult nonFinite;
            if (MeshIOUtil.CheckFinite(vMeshes, options, false, true, true, out nonFinite, checkSeparateUVs: false) == false)
                return nonFinite;      // a coordinate that is not finite: the file would be unusable (#1873)
            bool writeMats = WriteMaterials || options.bWriteMaterials;
            if (writeMats && ValidateMaterials(vMeshes, options, out IOWriteResult matError) == false)
                return matError;
            byte[] bin;
            string json = build(vMeshes, options, true, writeMats, out bin, out int skippedNonPbr);
            writer.Write(json);
            if (skippedNonPbr > 0)
                return new IOWriteResult(IOCode.Ok, skippedNonPbr + " material(s) are not PbrMaterial and were skipped");
            return IOWriteResult.Ok;
        }


        static bool has_any_texture(PbrMaterial pm)
        {
            return !string.IsNullOrEmpty(pm.BaseColorTextureUri) || pm.BaseColorImage != null
                || !string.IsNullOrEmpty(pm.MetallicRoughnessTextureUri) || pm.MetallicRoughnessImage != null
                || !string.IsNullOrEmpty(pm.NormalTextureUri) || pm.NormalImage != null
                || !string.IsNullOrEmpty(pm.OcclusionTextureUri) || pm.OcclusionImage != null
                || !string.IsNullOrEmpty(pm.EmissiveTextureUri) || pm.EmissiveImage != null;
        }


        static bool ValidateImageData(string uri, PbrImageData img, string slot, int meshIdx, int matIdx, out IOWriteResult error)
        {
            error = IOWriteResult.Ok;
            if (img == null)
                return true;
            if (!string.IsNullOrEmpty(uri)) {
                error = new IOWriteResult(IOCode.WriterError, "PbrMaterial " + slot + " sets both a texture URI and an embedded image (mesh " + meshIdx + ", material " + matIdx + "); clear one before writing");
                return false;
            }
            if (img.Bytes == null || img.Bytes.Length == 0) {
                error = new IOWriteResult(IOCode.WriterError, "PbrMaterial " + slot + " image Bytes must be non-empty (mesh " + meshIdx + ", material " + matIdx + ")");
                return false;
            }
            if (string.IsNullOrWhiteSpace(img.MimeType)) {
                error = new IOWriteResult(IOCode.WriterError, "PbrMaterial " + slot + " image MimeType must be non-empty (mesh " + meshIdx + ", material " + matIdx + ")");
                return false;
            }
            for (int k = 0; k < img.MimeType.Length; ++k) {
                char c = img.MimeType[k];
                if (c == ',' || c == ';' || char.IsWhiteSpace(c)) {
                    error = new IOWriteResult(IOCode.WriterError, "PbrMaterial " + slot + " image MimeType must not contain ',', ';', or whitespace (mesh " + meshIdx + ", material " + matIdx + ")");
                    return false;
                }
            }
            return true;
        }


        static bool ValidateMaterials(List<WriteMesh> vMeshes, WriteOptions options, out IOWriteResult error)
        {
            error = IOWriteResult.Ok;
            for (int mi = 0; mi < vMeshes.Count; ++mi) {
                List<GenericMaterial> mats = vMeshes[mi].Materials;
                if (mats == null || mats.Count == 0)
                    continue;
                IMesh mesh = vMeshes[mi].Mesh;
                bool hasTriangles = mesh != null && mesh.TriangleCount > 0;
                bool hasUVs = hasTriangles && options.bPerVertexUVs && mesh.HasVertexUVs;
                for (int i = 0; i < mats.Count; ++i) {
                    if (mats[i] is PbrMaterial pm) {
                        if (!pm.BaseColorFactor.IsFinite
                            || pm.BaseColorFactor.x < 0.0f || pm.BaseColorFactor.x > 1.0f
                            || pm.BaseColorFactor.y < 0.0f || pm.BaseColorFactor.y > 1.0f
                            || pm.BaseColorFactor.z < 0.0f || pm.BaseColorFactor.z > 1.0f
                            || pm.BaseColorFactor.w < 0.0f || pm.BaseColorFactor.w > 1.0f) {
                            error = new IOWriteResult(IOCode.WriterError, "PbrMaterial BaseColorFactor must be finite and in [0, 1] (mesh " + mi + ", material " + i + ")");
                            return false;
                        }
                        if (!MathUtil.IsFinite(pm.MetallicFactor) || pm.MetallicFactor < 0.0f || pm.MetallicFactor > 1.0f
                            || !MathUtil.IsFinite(pm.RoughnessFactor) || pm.RoughnessFactor < 0.0f || pm.RoughnessFactor > 1.0f) {
                            error = new IOWriteResult(IOCode.WriterError, "PbrMaterial MetallicFactor/RoughnessFactor must be finite and in [0, 1] (mesh " + mi + ", material " + i + ")");
                            return false;
                        }
                        if (!pm.EmissiveFactor.IsFinite
                            || pm.EmissiveFactor.x < 0.0f || pm.EmissiveFactor.x > 1.0f
                            || pm.EmissiveFactor.y < 0.0f || pm.EmissiveFactor.y > 1.0f
                            || pm.EmissiveFactor.z < 0.0f || pm.EmissiveFactor.z > 1.0f) {
                            error = new IOWriteResult(IOCode.WriterError, "PbrMaterial EmissiveFactor must be finite and in [0, 1] (mesh " + mi + ", material " + i + ")");
                            return false;
                        }
                        if (pm.AlphaMode != PbrAlphaMode.Opaque && pm.AlphaMode != PbrAlphaMode.Mask && pm.AlphaMode != PbrAlphaMode.Blend) {
                            error = new IOWriteResult(IOCode.WriterError, "PbrMaterial AlphaMode is invalid (mesh " + mi + ", material " + i + ")");
                            return false;
                        }
                        if (!MathUtil.IsFinite(pm.AlphaCutoff) || pm.AlphaCutoff < 0.0f) {
                            error = new IOWriteResult(IOCode.WriterError, "PbrMaterial AlphaCutoff must be finite and non-negative (mesh " + mi + ", material " + i + ")");
                            return false;
                        }
                        if (!ValidateImageData(pm.BaseColorTextureUri, pm.BaseColorImage, "BaseColorImage", mi, i, out error)
                            || !ValidateImageData(pm.MetallicRoughnessTextureUri, pm.MetallicRoughnessImage, "MetallicRoughnessImage", mi, i, out error)
                            || !ValidateImageData(pm.NormalTextureUri, pm.NormalImage, "NormalImage", mi, i, out error)
                            || !ValidateImageData(pm.OcclusionTextureUri, pm.OcclusionImage, "OcclusionImage", mi, i, out error)
                            || !ValidateImageData(pm.EmissiveTextureUri, pm.EmissiveImage, "EmissiveImage", mi, i, out error))
                            return false;
                    }
                }
                if (hasTriangles) {
                    IIndexMap triMap = vMeshes[mi].TriToMaterialMap;
                    if (triMap != null) {
                        bool[] checkedMat = new bool[mats.Count];
                        foreach (int tid in mesh.TriangleIndices()) {
                            int idx = triMap[tid];
                            if (idx < -1 || idx >= mats.Count) {
                                error = new IOWriteResult(IOCode.WriterError, "TriToMaterialMap index " + idx + " is out of range for mesh " + mi + " triangle " + tid);
                                return false;
                            }
                            if (idx >= 0 && !checkedMat[idx]) {
                                checkedMat[idx] = true;
                                if (!hasUVs && mats[idx] is PbrMaterial pm && has_any_texture(pm)) {
                                    error = new IOWriteResult(IOCode.WriterError, !options.bPerVertexUVs
                                        ? "PbrMaterial references a texture, but WriteOptions.bPerVertexUVs is false so mesh " + mi + " has no TEXCOORD_0 UVs (material " + idx + ")"
                                        : "PbrMaterial references a texture, but mesh " + mi + " has no TEXCOORD_0 UVs (material " + idx + ")");
                                    return false;
                                }
                            }
                        }
                    } else if (!hasUVs) {
                        for (int i = 0; i < mats.Count; ++i) {
                            if (mats[i] is PbrMaterial pm) {
                                if (has_any_texture(pm)) {
                                    error = new IOWriteResult(IOCode.WriterError, !options.bPerVertexUVs
                                        ? "PbrMaterial references a texture, but WriteOptions.bPerVertexUVs is false so mesh " + mi + " has no TEXCOORD_0 UVs (material " + i + ")"
                                        : "PbrMaterial references a texture, but mesh " + mi + " has no TEXCOORD_0 UVs (material " + i + ")");
                                    return false;
                                }
                                break;
                            }
                        }
                    }
                }
            }
            return true;
        }


        static byte[] pad(byte[] data, byte value)
        {
            int n = (data.Length + 3) & ~3;
            if (n == data.Length)
                return data;
            byte[] result = new byte[n];
            Buffer.BlockCopy(data, 0, result, 0, data.Length);
            for (int i = data.Length; i < n; ++i)
                result[i] = value;
            return result;
        }


        sealed class EmbeddedImageKey : IEquatable<EmbeddedImageKey>
        {
            readonly string mimeType;
            readonly byte[] bytes;
            readonly int hash;

            public EmbeddedImageKey(string mimeType, byte[] bytes)
            {
                this.mimeType = mimeType;
                this.bytes = bytes;
                unchecked {
                    uint h = 2166136261u;
                    for (int i = 0; i < mimeType.Length; ++i)
                        h = (h ^ mimeType[i]) * 16777619u;
                    h = (h ^ (uint)bytes.Length) * 16777619u;
                    for (int i = 0; i < bytes.Length; ++i)
                        h = (h ^ bytes[i]) * 16777619u;
                    this.hash = (int)h;
                }
            }

            public bool Equals(EmbeddedImageKey other)
            {
                if (other == null || hash != other.hash || bytes.Length != other.bytes.Length)
                    return false;
                if (!string.Equals(mimeType, other.mimeType, StringComparison.Ordinal))
                    return false;
                if (ReferenceEquals(bytes, other.bytes))
                    return true;
                for (int i = 0; i < bytes.Length; ++i) {
                    if (bytes[i] != other.bytes[i])
                        return false;
                }
                return true;
            }

            public override bool Equals(object obj) { return Equals(obj as EmbeddedImageKey); }
            public override int GetHashCode() { return hash; }
        }


        class JsonList
        {
            public List<string> Items = new List<string>();
            public int Add(string json) { Items.Add(json); return Items.Count - 1; }
            public override string ToString() { return "[" + string.Join(",", Items.ToArray()) + "]"; }
        }


        static void align4(BinaryWriter bw, MemoryStream data)
        {
            int rem = (int)(data.Length & 3);
            if (rem != 0) {
                for (int i = rem; i < 4; ++i)
                    bw.Write((byte)0);
            }
        }


        sealed class RefEq<T> : IEqualityComparer<T> where T : class
        {
            public static readonly RefEq<T> Instance = new RefEq<T>();
            public bool Equals(T x, T y) { return ReferenceEquals(x, y); }
            public int GetHashCode(T obj) { return System.Runtime.CompilerServices.RuntimeHelpers.GetHashCode(obj); }
        }


        string build(List<WriteMesh> vMeshes, WriteOptions options, bool bEmbedBuffer, bool writeMats, out byte[] bin, out int skippedNonPbr)
        {
            CultureInfo ci = CultureInfo.InvariantCulture;
            MemoryStream data = new MemoryStream();
            BinaryWriter bw = new BinaryWriter(data);
            JsonList views = new JsonList(), accessors = new JsonList(), meshes = new JsonList(), nodes = new JsonList();
            JsonList materials = writeMats ? new JsonList() : null;
            JsonList textures = writeMats ? new JsonList() : null;
            JsonList images = writeMats ? new JsonList() : null;
            Dictionary<PbrMaterial, int> matMap = writeMats ? new Dictionary<PbrMaterial, int>() : null;
            Dictionary<string, int> texUriMap = writeMats ? new Dictionary<string, int>(StringComparer.Ordinal) : null;
            Dictionary<PbrImageData, int> imageObjMap = writeMats ? new Dictionary<PbrImageData, int>(RefEq<PbrImageData>.Instance) : null;
            Dictionary<byte[], List<KeyValuePair<string, int>>> imageBytesRefMap = writeMats ? new Dictionary<byte[], List<KeyValuePair<string, int>>>(RefEq<byte[]>.Instance) : null;
            Dictionary<EmbeddedImageKey, int> texImageMap = writeMats ? new Dictionary<EmbeddedImageKey, int>() : null;
            HashSet<GenericMaterial> skippedMaterials = writeMats ? new HashSet<GenericMaterial>() : null;

            Func<int, int, string> addView = (offset, length) =>
                views.Add(string.Format(ci, "{{\"buffer\":0,\"byteOffset\":{0},\"byteLength\":{1}}}", offset, length)).ToString(ci);

            Func<string, PbrImageData, int> registerTexture = (uri, image) => {
                if (image != null) {
                    if (imageObjMap.TryGetValue(image, out int refTexIdx))
                        return refTexIdx;
                    string mime = image.MimeType;
                    if (imageBytesRefMap.TryGetValue(image.Bytes, out List<KeyValuePair<string, int>> refList)) {
                        for (int ri = 0; ri < refList.Count; ++ri) {
                            if (string.Equals(refList[ri].Key, mime, StringComparison.Ordinal)) {
                                int cachedByBytes = refList[ri].Value;
                                imageObjMap[image] = cachedByBytes;
                                return cachedByBytes;
                            }
                        }
                    }
                    EmbeddedImageKey key = new EmbeddedImageKey(mime, image.Bytes);
                    int texIdx;
                    if (!texImageMap.TryGetValue(key, out texIdx)) {
                        string nameField = string.IsNullOrEmpty(image.Name) ? "" : ",\"name\":" + MiniJson.Quote(image.Name);
                        int imgIdx;
                        if (!bEmbedBuffer) {
                            align4(bw, data);
                            int imgOffset = (int)data.Length;
                            bw.Write(image.Bytes);
                            string imgView = addView(imgOffset, image.Bytes.Length);
                            align4(bw, data);
                            imgIdx = images.Add("{\"bufferView\":" + imgView + ",\"mimeType\":" + MiniJson.Quote(mime) + nameField + "}");
                        } else {
                            string dataUri = "data:" + mime + ";base64," + Convert.ToBase64String(image.Bytes);
                            imgIdx = images.Add("{\"uri\":" + MiniJson.Quote(dataUri) + ",\"mimeType\":" + MiniJson.Quote(mime) + nameField + "}");
                        }
                        texIdx = textures.Add("{\"source\":" + imgIdx.ToString(ci) + "}");
                        texImageMap[key] = texIdx;
                    }
                    imageObjMap[image] = texIdx;
                    if (refList == null) {
                        refList = new List<KeyValuePair<string, int>>(1);
                        imageBytesRefMap[image.Bytes] = refList;
                    }
                    refList.Add(new KeyValuePair<string, int>(mime, texIdx));
                    return texIdx;
                }
                if (string.IsNullOrEmpty(uri))
                    return -1;
                int existing;
                if (texUriMap.TryGetValue(uri, out existing))
                    return existing;
                int uriImgIdx = images.Add("{\"uri\":" + MiniJson.Quote(uri) + "}");
                int uriTexIdx = textures.Add("{\"source\":" + uriImgIdx.ToString(ci) + "}");
                texUriMap[uri] = uriTexIdx;
                return uriTexIdx;
            };

            Func<PbrMaterial, int> registerMaterial = (pm) => {
                int existing;
                if (matMap.TryGetValue(pm, out existing))
                    return existing;
                StringBuilder msb = new StringBuilder();
                msb.Append('{');
                bool needComma = false;
                Action comma = () => { if (needComma) msb.Append(','); needComma = true; };
                if (!string.IsNullOrEmpty(pm.name)) {
                    comma();
                    msb.Append("\"name\":").Append(MiniJson.Quote(pm.name));
                }
                comma();
                msb.Append("\"pbrMetallicRoughness\":{");
                msb.Append(string.Format(ci, "\"baseColorFactor\":[{0},{1},{2},{3}]",
                    f2s(pm.BaseColorFactor.x), f2s(pm.BaseColorFactor.y), f2s(pm.BaseColorFactor.z), f2s(pm.BaseColorFactor.w)));
                msb.Append(string.Format(ci, ",\"metallicFactor\":{0},\"roughnessFactor\":{1}",
                    f2s(pm.MetallicFactor), f2s(pm.RoughnessFactor)));
                int baseTex = registerTexture(pm.BaseColorTextureUri, pm.BaseColorImage);
                if (baseTex >= 0)
                    msb.Append(string.Format(ci, ",\"baseColorTexture\":{{\"index\":{0}}}", baseTex));
                int mrTex = registerTexture(pm.MetallicRoughnessTextureUri, pm.MetallicRoughnessImage);
                if (mrTex >= 0)
                    msb.Append(string.Format(ci, ",\"metallicRoughnessTexture\":{{\"index\":{0}}}", mrTex));
                msb.Append('}');

                int normTex = registerTexture(pm.NormalTextureUri, pm.NormalImage);
                if (normTex >= 0)
                    msb.Append(string.Format(ci, ",\"normalTexture\":{{\"index\":{0}}}", normTex));
                int occTex = registerTexture(pm.OcclusionTextureUri, pm.OcclusionImage);
                if (occTex >= 0)
                    msb.Append(string.Format(ci, ",\"occlusionTexture\":{{\"index\":{0}}}", occTex));
                int emTex = registerTexture(pm.EmissiveTextureUri, pm.EmissiveImage);
                if (emTex >= 0)
                    msb.Append(string.Format(ci, ",\"emissiveTexture\":{{\"index\":{0}}}", emTex));
                if (pm.EmissiveFactor.x != 0.0f || pm.EmissiveFactor.y != 0.0f || pm.EmissiveFactor.z != 0.0f) {
                    msb.Append(string.Format(ci, ",\"emissiveFactor\":[{0},{1},{2}]",
                        f2s(pm.EmissiveFactor.x), f2s(pm.EmissiveFactor.y), f2s(pm.EmissiveFactor.z)));
                }
                if (pm.AlphaMode == PbrAlphaMode.Mask) {
                    msb.Append(",\"alphaMode\":\"MASK\",\"alphaCutoff\":").Append(f2s(pm.AlphaCutoff));
                } else if (pm.AlphaMode == PbrAlphaMode.Blend) {
                    msb.Append(",\"alphaMode\":\"BLEND\"");
                }
                if (pm.DoubleSided) {
                    msb.Append(",\"doubleSided\":true");
                }
                msb.Append('}');
                int matIdx = materials.Add(msb.ToString());
                matMap[pm] = matIdx;
                return matIdx;
            };

            for (int mi = 0; mi < vMeshes.Count; ++mi) {
                IMesh mesh = vMeshes[mi].Mesh;
                if (options.ProgressFunc != null)
                    options.ProgressFunc(mi, vMeshes.Count);
                string name = string.IsNullOrEmpty(vMeshes[mi].Name) ? null : MiniJson.Quote(vMeshes[mi].Name);

                // glTF accessors must not be empty, so an empty mesh becomes a node without mesh
                if (mesh.VertexCount == 0) {
                    nodes.Add("{" + (name != null ? "\"name\":" + name : "") + "}");
                    continue;
                }

                AxisAlignedBox3d bounds = AxisAlignedBox3d.Empty;
                foreach (int vid in mesh.VertexIndices())
                    bounds.Contain(mesh.GetVertex(vid));
                Vector3d origin = CenterNodes ? bounds.Center : Vector3d.Zero;

                bool bNormals = options.bPerVertexNormals && mesh.HasVertexNormals;
                bool bColors = options.bPerVertexColors && mesh.HasVertexColors;
                bool bUVs = options.bPerVertexUVs && mesh.HasVertexUVs;

                int[] map = new int[mesh.MaxVertexID];
                int nv = 0;
                foreach (int vid in mesh.VertexIndices())
                    map[vid] = nv++;

                StringBuilder attribs = new StringBuilder();

                // positions, with float min/max as required by the spec
                int offset = (int)data.Length;
                Vector3f min = new Vector3f(float.MaxValue, float.MaxValue, float.MaxValue);
                Vector3f max = new Vector3f(float.MinValue, float.MinValue, float.MinValue);
                foreach (int vid in mesh.VertexIndices()) {
                    Vector3d v = mesh.GetVertex(vid) - origin;
                    Vector3f f = new Vector3f((float)v.x, (float)v.y, (float)v.z);
                    bw.Write(f.x); bw.Write(f.y); bw.Write(f.z);
                    min = new Vector3f(Math.Min(min.x, f.x), Math.Min(min.y, f.y), Math.Min(min.z, f.z));
                    max = new Vector3f(Math.Max(max.x, f.x), Math.Max(max.y, f.y), Math.Max(max.z, f.z));
                }
                string view = addView(offset, (int)data.Length - offset);
                int posAccessor = accessors.Add(string.Format(ci,
                    "{{\"bufferView\":{0},\"componentType\":5126,\"count\":{1},\"type\":\"VEC3\",\"min\":[{2},{3},{4}],\"max\":[{5},{6},{7}]}}",
                    view, nv, f2s(min.x), f2s(min.y), f2s(min.z), f2s(max.x), f2s(max.y), f2s(max.z)));
                attribs.Append(string.Format(ci, "\"POSITION\":{0}", posAccessor));

                if (bNormals) {
                    offset = (int)data.Length;
                    foreach (int vid in mesh.VertexIndices()) {
                        Vector3f n = mesh.GetVertexNormal(vid);
                        if (n.Length > MathUtil.Epsilonf)
                            n.Normalize();
                        else if (n.x != 0 || n.y != 0 || n.z != 0)
                            n = (Vector3f)((Vector3d)n / ((Vector3d)n).Length);     // (Normalize() would give zero)
                        else
                            n = Vector3f.AxisZ;
                        bw.Write(n.x); bw.Write(n.y); bw.Write(n.z);
                    }
                    int acc = accessors.Add(string.Format(ci, "{{\"bufferView\":{0},\"componentType\":5126,\"count\":{1},\"type\":\"VEC3\"}}",
                        addView(offset, (int)data.Length - offset), nv));
                    attribs.Append(string.Format(ci, ",\"NORMAL\":{0}", acc));
                }
                if (bColors) {
                    offset = (int)data.Length;
                    foreach (int vid in mesh.VertexIndices()) {
                        Vector3f c = mesh.GetVertexColor(vid);
                        bw.Write(MathUtil.Clamp(c.x, 0.0f, 1.0f)); bw.Write(MathUtil.Clamp(c.y, 0.0f, 1.0f)); bw.Write(MathUtil.Clamp(c.z, 0.0f, 1.0f));
                    }
                    int acc = accessors.Add(string.Format(ci, "{{\"bufferView\":{0},\"componentType\":5126,\"count\":{1},\"type\":\"VEC3\"}}",
                        addView(offset, (int)data.Length - offset), nv));
                    attribs.Append(string.Format(ci, ",\"COLOR_0\":{0}", acc));
                }
                if (bUVs) {
                    offset = (int)data.Length;
                    foreach (int vid in mesh.VertexIndices()) {
                        Vector2f uv = mesh.GetVertexUV(vid);
                        bw.Write(uv.x); bw.Write(uv.y);
                    }
                    int acc = accessors.Add(string.Format(ci, "{{\"bufferView\":{0},\"componentType\":5126,\"count\":{1},\"type\":\"VEC2\"}}",
                        addView(offset, (int)data.Length - offset), nv));
                    attribs.Append(string.Format(ci, ",\"TEXCOORD_0\":{0}", acc));
                }

                string primitivesJson;
                if (mesh.TriangleCount > 0) {
                    if (writeMats && vMeshes[mi].Materials != null && vMeshes[mi].Materials.Count > 0) {
                        List<GenericMaterial> meshMats = vMeshes[mi].Materials;
                        int[] mappedMats = new int[meshMats.Count];
                        for (int i = 0; i < meshMats.Count; ++i)
                            mappedMats[i] = -1;

                        if (vMeshes[mi].TriToMaterialMap != null) {
                            IIndexMap triMap = vMeshes[mi].TriToMaterialMap;
                            SortedDictionary<int, List<int>> groups = new SortedDictionary<int, List<int>>();
                            foreach (int tid in mesh.TriangleIndices()) {
                                int rawIdx = triMap[tid];
                                int gltfMat = -1;
                                if (rawIdx >= 0 && rawIdx < meshMats.Count) {
                                    if (mappedMats[rawIdx] >= 0) {
                                        gltfMat = mappedMats[rawIdx];
                                    } else if (meshMats[rawIdx] is PbrMaterial pm) {
                                        gltfMat = registerMaterial(pm);
                                        mappedMats[rawIdx] = gltfMat;
                                    } else if (meshMats[rawIdx] != null) {
                                        skippedMaterials.Add(meshMats[rawIdx]);
                                    }
                                }
                                List<int> list;
                                if (!groups.TryGetValue(gltfMat, out list)) {
                                    list = new List<int>();
                                    groups[gltfMat] = list;
                                }
                                list.Add(tid);
                            }
                            JsonList primList = new JsonList();
                            foreach (KeyValuePair<int, List<int>> kv in groups) {
                                offset = (int)data.Length;
                                List<int> tris = kv.Value;
                                for (int i = 0; i < tris.Count; ++i) {
                                    Index3i t = mesh.GetTriangle(tris[i]);
                                    bw.Write((uint)map[t.a]); bw.Write((uint)map[t.b]); bw.Write((uint)map[t.c]);
                                }
                                int idxAccessor = accessors.Add(string.Format(ci, "{{\"bufferView\":{0},\"componentType\":5125,\"count\":{1},\"type\":\"SCALAR\"}}",
                                    addView(offset, (int)data.Length - offset), 3 * tris.Count));
                                string matField = kv.Key >= 0 ? string.Format(ci, ",\"material\":{0}", kv.Key) : "";
                                primList.Add(string.Format(ci, "{{\"attributes\":{{{0}}},\"indices\":{1},\"mode\":4{2}}}", attribs, idxAccessor, matField));
                            }
                            primitivesJson = primList.ToString();
                        } else {
                            int firstMat = -1;
                            for (int i = 0; i < meshMats.Count; ++i) {
                                if (meshMats[i] is PbrMaterial pm) {
                                    firstMat = registerMaterial(pm);
                                    break;
                                } else if (meshMats[i] != null) {
                                    skippedMaterials.Add(meshMats[i]);
                                }
                            }
                            offset = (int)data.Length;
                            foreach (int tid in mesh.TriangleIndices()) {
                                Index3i t = mesh.GetTriangle(tid);
                                bw.Write((uint)map[t.a]); bw.Write((uint)map[t.b]); bw.Write((uint)map[t.c]);
                            }
                            int idxAccessor = accessors.Add(string.Format(ci, "{{\"bufferView\":{0},\"componentType\":5125,\"count\":{1},\"type\":\"SCALAR\"}}",
                                addView(offset, (int)data.Length - offset), 3 * mesh.TriangleCount));
                            string matField = firstMat >= 0 ? string.Format(ci, ",\"material\":{0}", firstMat) : "";
                            primitivesJson = "[" + string.Format(ci, "{{\"attributes\":{{{0}}},\"indices\":{1},\"mode\":4{2}}}", attribs, idxAccessor, matField) + "]";
                        }
                    } else {
                        offset = (int)data.Length;
                        foreach (int tid in mesh.TriangleIndices()) {
                            Index3i t = mesh.GetTriangle(tid);
                            bw.Write((uint)map[t.a]); bw.Write((uint)map[t.b]); bw.Write((uint)map[t.c]);
                        }
                        int idxAccessor = accessors.Add(string.Format(ci, "{{\"bufferView\":{0},\"componentType\":5125,\"count\":{1},\"type\":\"SCALAR\"}}",
                            addView(offset, (int)data.Length - offset), 3 * mesh.TriangleCount));
                        primitivesJson = "[" + string.Format(ci, "{{\"attributes\":{{{0}}},\"indices\":{1},\"mode\":4}}", attribs, idxAccessor) + "]";
                    }
                } else
                    primitivesJson = "[" + string.Format(ci, "{{\"attributes\":{{{0}}},\"mode\":0}}", attribs) + "]";

                int meshIndex = meshes.Add("{" + (name != null ? "\"name\":" + name + "," : "") + "\"primitives\":" + primitivesJson + "}");
                string translation = (origin != Vector3d.Zero) ?
                    string.Format(ci, ",\"translation\":[{0},{1},{2}]", MeshIOUtil.FormatDouble(origin.x), MeshIOUtil.FormatDouble(origin.y), MeshIOUtil.FormatDouble(origin.z)) : "";
                nodes.Add("{" + (name != null ? "\"name\":" + name + "," : "") + string.Format(ci, "\"mesh\":{0}", meshIndex) + translation + "}");
            }

            bw.Flush();
            bin = data.ToArray();
            skippedNonPbr = skippedMaterials != null ? skippedMaterials.Count : 0;

            StringBuilder sceneNodes = new StringBuilder();
            for (int i = 0; i < nodes.Items.Count; ++i)
                sceneNodes.Append(i == 0 ? "" : ",").Append(i.ToString(ci));

            StringBuilder json = new StringBuilder();
            json.Append("{\"asset\":{\"version\":\"2.0\",\"generator\":\"geometry3Sharp\"}");
            json.Append(",\"scene\":0,\"scenes\":[{\"nodes\":[").Append(sceneNodes).Append("]}]");
            json.Append(",\"nodes\":").Append(nodes);
            json.Append(",\"meshes\":").Append(meshes);
            if (writeMats && materials.Items.Count > 0)
                json.Append(",\"materials\":").Append(materials);
            if (writeMats && textures.Items.Count > 0)
                json.Append(",\"textures\":").Append(textures);
            if (writeMats && images.Items.Count > 0)
                json.Append(",\"images\":").Append(images);
            if (accessors.Items.Count > 0) {
                json.Append(",\"accessors\":").Append(accessors);
                json.Append(",\"bufferViews\":").Append(views);
            }
            if (bin.Length > 0) {
                json.Append(",\"buffers\":[{\"byteLength\":").Append(bin.Length.ToString(ci));
                if (bEmbedBuffer)
                    json.Append(",\"uri\":\"data:application/octet-stream;base64,").Append(Convert.ToBase64String(bin)).Append('"');
                json.Append("}]");
            }
            json.Append('}');
            return json.ToString();
        }


        static string f2s(float f)
        {
            return MeshIOUtil.FormatFloat(f);
        }
    }
}
