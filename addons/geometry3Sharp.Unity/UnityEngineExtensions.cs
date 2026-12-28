// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
#if UNITY_2021_3_OR_NEWER
#nullable enable
using System;
using System.Collections.Generic;
using UnityEngine;
using UnityEngine.Rendering;

namespace g3
{
    /// <summary>
    /// Extension methods bridging <c>geometry3Sharp</c> types and <see cref="UnityMeshData"/> with
    /// <see cref="UnityEngine.Mesh"/>, <see cref="UnityEngine.Mesh.MeshData"/>, and Unity math primitives.
    /// Compiled only inside Unity (<c>UNITY_2021_3_OR_NEWER</c>).
    /// </summary>
    public static class UnityEngineExtensions
    {
        /// <summary>
        /// Writes this <see cref="UnityMeshData"/> into an existing <see cref="Mesh"/>, replacing its geometry and submeshes.
        /// Note that Unity <see cref="Mesh"/> submeshes are indexed sequentially (<c>0..SubMeshCount-1</c>) rather than by
        /// arbitrary <see cref="UnitySubMeshData.FaceGroupId"/>.
        /// </summary>
        public static void ApplyTo(this UnityMeshData data, Mesh mesh)
        {
            if (data == null) throw new ArgumentNullException(nameof(data));
            if (mesh == null) throw new ArgumentNullException(nameof(mesh));

            mesh.Clear(false);
            mesh.indexFormat = data.IndexFormat == UnityIndexFormat.UInt32 ? IndexFormat.UInt32 : IndexFormat.UInt16;

            int nv = data.VertexCount;
            var uVerts = new Vector3[nv];
            for (int i = 0; i < nv; ++i)
            {
                Vector3f v = data.Vertices[i];
                uVerts[i] = new Vector3(v.x, v.y, v.z);
            }
            mesh.vertices = uVerts;

            if (data.Normals != null)
            {
                var uNormals = new Vector3[nv];
                for (int i = 0; i < nv; ++i)
                {
                    Vector3f n = data.Normals[i];
                    uNormals[i] = new Vector3(n.x, n.y, n.z);
                }
                mesh.normals = uNormals;
            }

            if (data.Tangents != null)
            {
                var uTangents = new Vector4[nv];
                for (int i = 0; i < nv; ++i)
                {
                    Vector4f t = data.Tangents[i];
                    uTangents[i] = new Vector4(t.x, t.y, t.z, t.w);
                }
                mesh.tangents = uTangents;
            }

            if (data.UVs != null)
            {
                var uUvs = new Vector2[nv];
                for (int i = 0; i < nv; ++i)
                {
                    Vector2f u = data.UVs[i];
                    uUvs[i] = new Vector2(u.x, u.y);
                }
                mesh.uv = uUvs;
            }

            if (data.Colors != null)
            {
                var uColors = new Color[nv];
                for (int i = 0; i < nv; ++i)
                {
                    Colorf c = data.Colors[i];
                    uColors[i] = new Color(c.r, c.g, c.b, c.a);
                }
                mesh.colors = uColors;
            }

            mesh.subMeshCount = data.SubMeshes.Length;
            for (int s = 0; s < data.SubMeshes.Length; ++s)
            {
                UnitySubMeshData sub = data.SubMeshes[s];
                mesh.SetTriangles(data.Indices, sub.IndexStart, sub.IndexCount, s, false);
            }

            if (nv > 0)
                mesh.RecalculateBounds();
        }

        /// <summary>
        /// Copies this <see cref="UnityMeshData"/> into a writable Unity <see cref="Mesh.MeshData"/> buffer for
        /// <see cref="Mesh.ApplyAndDisposeWritableMeshData(Mesh.MeshDataArray, Mesh, MeshUpdateFlags)"/> workflows.
        /// </summary>
        public static void ApplyTo(this UnityMeshData data, Mesh.MeshData meshData)
        {
            if (data == null) throw new ArgumentNullException(nameof(data));

            bool hasNormals = data.Normals != null;
            bool hasTangents = data.Tangents != null;
            bool hasColors = data.Colors != null;
            bool hasUVs = data.UVs != null;

            var attrs = new List<VertexAttributeDescriptor>(5);
            attrs.Add(new VertexAttributeDescriptor(VertexAttribute.Position, VertexAttributeFormat.Float32, 3));
            int strideFloats = 3;
            if (hasNormals)
            {
                attrs.Add(new VertexAttributeDescriptor(VertexAttribute.Normal, VertexAttributeFormat.Float32, 3));
                strideFloats += 3;
            }
            if (hasTangents)
            {
                attrs.Add(new VertexAttributeDescriptor(VertexAttribute.Tangent, VertexAttributeFormat.Float32, 4));
                strideFloats += 4;
            }
            if (hasColors)
            {
                attrs.Add(new VertexAttributeDescriptor(VertexAttribute.Color, VertexAttributeFormat.Float32, 4));
                strideFloats += 4;
            }
            if (hasUVs)
            {
                attrs.Add(new VertexAttributeDescriptor(VertexAttribute.TexCoord0, VertexAttributeFormat.Float32, 2));
                strideFloats += 2;
            }

            int nv = data.VertexCount;
            meshData.SetVertexBufferParams(nv, attrs.ToArray());
            var vbuf = meshData.GetVertexData<float>(0);

            for (int i = 0; i < nv; ++i)
            {
                int k = i * strideFloats;
                Vector3f p = data.Vertices[i];
                vbuf[k++] = p.x;
                vbuf[k++] = p.y;
                vbuf[k++] = p.z;

                if (hasNormals)
                {
                    Vector3f n = data.Normals![i];
                    vbuf[k++] = n.x;
                    vbuf[k++] = n.y;
                    vbuf[k++] = n.z;
                }

                if (hasTangents)
                {
                    Vector4f t = data.Tangents![i];
                    vbuf[k++] = t.x;
                    vbuf[k++] = t.y;
                    vbuf[k++] = t.z;
                    vbuf[k++] = t.w;
                }

                if (hasColors)
                {
                    Colorf c = data.Colors![i];
                    vbuf[k++] = c.r;
                    vbuf[k++] = c.g;
                    vbuf[k++] = c.b;
                    vbuf[k++] = c.a;
                }

                if (hasUVs)
                {
                    Vector2f u = data.UVs![i];
                    vbuf[k++] = u.x;
                    vbuf[k++] = u.y;
                }
            }

            IndexFormat fmt = data.IndexFormat == UnityIndexFormat.UInt32 ? IndexFormat.UInt32 : IndexFormat.UInt16;
            meshData.SetIndexBufferParams(data.Indices.Length, fmt);
            if (fmt == IndexFormat.UInt32)
            {
                var ibuf = meshData.GetIndexData<uint>();
                for (int i = 0; i < data.Indices.Length; ++i)
                    ibuf[i] = (uint)data.Indices[i];
            }
            else
            {
                var ibuf = meshData.GetIndexData<ushort>();
                for (int i = 0; i < data.Indices.Length; ++i)
                    ibuf[i] = (ushort)data.Indices[i];
            }

            meshData.subMeshCount = data.SubMeshes.Length;
            for (int s = 0; s < data.SubMeshes.Length; ++s)
            {
                UnitySubMeshData sub = data.SubMeshes[s];
                meshData.SetSubMesh(
                    s,
                    new SubMeshDescriptor(sub.IndexStart, sub.IndexCount, MeshTopology.Triangles));
            }
        }

        /// <summary>
        /// Creates a new <see cref="Mesh"/> populated from this <see cref="UnityMeshData"/>.
        /// </summary>
        public static Mesh ToUnityMesh(this UnityMeshData data, string? name = null)
        {
            if (data == null) throw new ArgumentNullException(nameof(data));
            var mesh = new Mesh();
            if (name != null)
                mesh.name = name;
            data.ApplyTo(mesh);
            return mesh;
        }

        /// <summary>
        /// Converts a right-handed <see cref="DMesh3"/> directly to a Unity <see cref="Mesh"/>.
        /// </summary>
        public static Mesh ToUnityMesh(this DMesh3 mesh, UnityMeshExportOptions? options = null, string? name = null)
        {
            return UnityMeshData.FromDMesh3(mesh, options).ToUnityMesh(name);
        }

        /// <summary>
        /// Triangulates a <see cref="DPolyMesh"/> and converts it directly to a Unity <see cref="Mesh"/>.
        /// </summary>
        public static Mesh ToUnityMesh(this DPolyMesh polyMesh, UnityMeshExportOptions? options = null, string? name = null)
        {
            return UnityMeshData.FromDPolyMesh(polyMesh, options).ToUnityMesh(name);
        }

        /// <summary>
        /// Extracts a <see cref="UnityMeshData"/> snapshot from a Unity <see cref="Mesh"/>.
        /// Only <see cref="MeshTopology.Triangles"/> submeshes are supported; submesh index <c>s</c> (<c>0..subMeshCount-1</c>)
        /// is stored as <see cref="UnitySubMeshData.FaceGroupId"/>.
        /// </summary>
        public static UnityMeshData ToUnityMeshData(this Mesh mesh)
        {
            if (mesh == null) throw new ArgumentNullException(nameof(mesh));

            Vector3[] uVerts = mesh.vertices;
            int nv = uVerts.Length;
            var vertices = new Vector3f[nv];
            for (int i = 0; i < nv; ++i)
            {
                Vector3 v = uVerts[i];
                vertices[i] = new Vector3f(v.x, v.y, v.z);
            }

            Vector3[] uNormals = mesh.normals;
            Vector3f[]? normals = null;
            if (uNormals != null && uNormals.Length == nv && nv > 0)
            {
                normals = new Vector3f[nv];
                for (int i = 0; i < nv; ++i)
                {
                    Vector3 n = uNormals[i];
                    normals[i] = new Vector3f(n.x, n.y, n.z);
                }
            }

            Vector4[] uTangents = mesh.tangents;
            Vector4f[]? tangents = null;
            if (uTangents != null && uTangents.Length == nv && nv > 0)
            {
                tangents = new Vector4f[nv];
                for (int i = 0; i < nv; ++i)
                {
                    Vector4 t = uTangents[i];
                    tangents[i] = new Vector4f(t.x, t.y, t.z, t.w);
                }
            }

            Vector2[] uUvs = mesh.uv;
            Vector2f[]? uvs = null;
            if (uUvs != null && uUvs.Length == nv && nv > 0)
            {
                uvs = new Vector2f[nv];
                for (int i = 0; i < nv; ++i)
                {
                    Vector2 u = uUvs[i];
                    uvs[i] = new Vector2f(u.x, u.y);
                }
            }

            Color[] uColors = mesh.colors;
            Colorf[]? colors = null;
            if (uColors != null && uColors.Length == nv && nv > 0)
            {
                colors = new Colorf[nv];
                for (int i = 0; i < nv; ++i)
                {
                    Color c = uColors[i];
                    colors[i] = new Colorf(c.r, c.g, c.b, c.a);
                }
            }

            int subCount = mesh.subMeshCount;
            var allIndices = new List<int>();
            var subMeshes = new UnitySubMeshData[subCount];
            for (int s = 0; s < subCount; ++s)
            {
                MeshTopology topology = mesh.GetTopology(s);
                if (topology != MeshTopology.Triangles)
                    throw new NotSupportedException($"Submesh {s} has topology {topology}; only MeshTopology.Triangles is supported.");
                int[] subTris = mesh.GetTriangles(s);
                int start = allIndices.Count;
                allIndices.AddRange(subTris);
                subMeshes[s] = new UnitySubMeshData(start, subTris.Length, s);
            }

            UnityIndexFormat fmt = (mesh.indexFormat == IndexFormat.UInt32 || nv > UnityMeshData.MaxUInt16VertexCount)
                ? UnityIndexFormat.UInt32
                : UnityIndexFormat.UInt16;

            return new UnityMeshData(
                vertices,
                allIndices.ToArray(),
                normals,
                tangents,
                uvs,
                colors,
                subMeshes,
                fmt);
        }

        /// <summary>
        /// Converts a Unity <see cref="Mesh"/> to a right-handed <see cref="DMesh3"/>.
        /// </summary>
        public static DMesh3 ToDMesh3(this Mesh mesh, UnityMeshImportOptions? options = null)
        {
            return mesh.ToUnityMeshData().ToDMesh3(options);
        }

        // ---- Raw value-type conversions (component-wise) ----

        /// <summary>Converts a Unity <see cref="Vector2"/> to <see cref="Vector2f"/>.</summary>
        public static Vector2f ToG3(this Vector2 v) => new Vector2f(v.x, v.y);

        /// <summary>Converts a <see cref="Vector2f"/> to Unity <see cref="Vector2"/>.</summary>
        public static Vector2 ToUnity(this Vector2f v) => new Vector2(v.x, v.y);

        /// <summary>Converts a Unity <see cref="Vector3"/> to <see cref="Vector3f"/>.</summary>
        public static Vector3f ToG3(this Vector3 v) => new Vector3f(v.x, v.y, v.z);

        /// <summary>Converts a <see cref="Vector3f"/> to Unity <see cref="Vector3"/>.</summary>
        public static Vector3 ToUnity(this Vector3f v) => new Vector3(v.x, v.y, v.z);

        /// <summary>Converts a Unity <see cref="Vector4"/> to <see cref="Vector4f"/>.</summary>
        public static Vector4f ToG3(this Vector4 v) => new Vector4f(v.x, v.y, v.z, v.w);

        /// <summary>Converts a <see cref="Vector4f"/> to Unity <see cref="Vector4"/>.</summary>
        public static Vector4 ToUnity(this Vector4f v) => new Vector4(v.x, v.y, v.z, v.w);

        /// <summary>Converts a Unity <see cref="Quaternion"/> to <see cref="Quaternionf"/>.</summary>
        public static Quaternionf ToG3(this Quaternion q) => new Quaternionf(q.x, q.y, q.z, q.w);

        /// <summary>Converts a <see cref="Quaternionf"/> to Unity <see cref="Quaternion"/>.</summary>
        public static Quaternion ToUnity(this Quaternionf q) => new Quaternion(q.x, q.y, q.z, q.w);

        /// <summary>Converts Unity <see cref="Bounds"/> to <see cref="AxisAlignedBox3f"/>.</summary>
        public static AxisAlignedBox3f ToG3(this Bounds b) => new AxisAlignedBox3f(b.min.ToG3(), b.max.ToG3());

        /// <summary>
        /// Converts an <see cref="AxisAlignedBox3f"/> to Unity <see cref="Bounds"/>.
        /// Empty/inverted boxes map to <c>default(Bounds)</c>; <c>NaN</c> or non-finite center/size throws <see cref="ArgumentException"/>.
        /// </summary>
        public static Bounds ToUnity(this AxisAlignedBox3f b)
        {
            if (float.IsNaN(b.Min.x) || float.IsNaN(b.Min.y) || float.IsNaN(b.Min.z) ||
                float.IsNaN(b.Max.x) || float.IsNaN(b.Max.y) || float.IsNaN(b.Max.z))
            {
                throw new ArgumentException("AxisAlignedBox3f bounds contain NaN.", nameof(b));
            }

            if (b.Max.x < b.Min.x || b.Max.y < b.Min.y || b.Max.z < b.Min.z)
                return default(Bounds);

            double cx = 0.5 * ((double)b.Min.x + (double)b.Max.x);
            double cy = 0.5 * ((double)b.Min.y + (double)b.Max.y);
            double cz = 0.5 * ((double)b.Min.z + (double)b.Max.z);
            double sx = (double)b.Max.x - (double)b.Min.x;
            double sy = (double)b.Max.y - (double)b.Min.y;
            double sz = (double)b.Max.z - (double)b.Min.z;

            float fcx = (float)cx;
            float fcy = (float)cy;
            float fcz = (float)cz;
            float fsx = (float)sx;
            float fsy = (float)sy;
            float fsz = (float)sz;

            if (!MathUtil.IsFinite(fcx) || !MathUtil.IsFinite(fcy) || !MathUtil.IsFinite(fcz) ||
                !MathUtil.IsFinite(fsx) || !MathUtil.IsFinite(fsy) || !MathUtil.IsFinite(fsz))
            {
                throw new ArgumentException("AxisAlignedBox3f bounds cannot be represented as finite UnityEngine.Bounds.", nameof(b));
            }

            return new Bounds(new Vector3(fcx, fcy, fcz), new Vector3(fsx, fsy, fsz));
        }

        /// <summary>Converts a Unity <see cref="Ray"/> to <see cref="Ray3f"/>.</summary>
        public static Ray3f ToG3(this Ray r) => new Ray3f(r.origin.ToG3(), r.direction.ToG3());

        /// <summary>Converts a <see cref="Ray3f"/> to Unity <see cref="Ray"/>.</summary>
        public static Ray ToUnity(this Ray3f r) => new Ray(r.Origin.ToUnity(), r.Direction.ToUnity());

        /// <summary>Converts a Unity <see cref="Color"/> to <see cref="Colorf"/>.</summary>
        public static Colorf ToG3(this Color c) => new Colorf(c.r, c.g, c.b, c.a);

        /// <summary>Converts a <see cref="Colorf"/> to Unity <see cref="Color"/>.</summary>
        public static Color ToUnity(this Colorf c) => new Color(c.r, c.g, c.b, c.a);

        // ---- Handedness-converting value-type helpers ----

        /// <summary>Converts a right-handed <see cref="Vector3f"/> position to a Unity <see cref="Vector3"/>.</summary>
        public static Vector3 ToUnityPosition(this Vector3f v, UnityHandednessFlipAxis flipAxis = UnityHandednessFlipAxis.NegateZ)
            => UnityHandedness.ConvertPosition(v, flipAxis).ToUnity();

        /// <summary>Converts a double-precision right-handed world position to a Unity <see cref="Vector3"/> using <paramref name="originOffset"/>.</summary>
        public static Vector3 ToUnityPosition(this Vector3d v, Vector3d originOffset, UnityHandednessFlipAxis flipAxis = UnityHandednessFlipAxis.NegateZ)
            => UnityHandedness.ToUnityPosition(v, originOffset, flipAxis).ToUnity();

        /// <summary>Converts a Unity <see cref="Vector3"/> position to a right-handed <see cref="Vector3f"/>.</summary>
        public static Vector3f ToG3Position(this Vector3 v, UnityHandednessFlipAxis flipAxis = UnityHandednessFlipAxis.NegateZ)
            => UnityHandedness.ConvertPosition(v.ToG3(), flipAxis);

        /// <summary>Converts a Unity <see cref="Vector3"/> local position back to a double-precision right-handed position using <paramref name="originOffset"/>.</summary>
        public static Vector3d ToG3Position(this Vector3 v, Vector3d originOffset, UnityHandednessFlipAxis flipAxis = UnityHandednessFlipAxis.NegateZ)
            => UnityHandedness.FromUnityPosition(v.ToG3(), originOffset, flipAxis);

        /// <summary>Converts a right-handed <see cref="Quaternionf"/> to a Unity <see cref="Quaternion"/>.</summary>
        public static Quaternion ToUnityQuaternion(this Quaternionf q, UnityHandednessFlipAxis flipAxis = UnityHandednessFlipAxis.NegateZ)
            => UnityHandedness.ConvertQuaternion(q, flipAxis).ToUnity();

        /// <summary>Converts a Unity <see cref="Quaternion"/> to a right-handed <see cref="Quaternionf"/>.</summary>
        public static Quaternionf ToG3Quaternion(this Quaternion q, UnityHandednessFlipAxis flipAxis = UnityHandednessFlipAxis.NegateZ)
            => UnityHandedness.ConvertQuaternion(q.ToG3(), flipAxis);

        /// <summary>Converts a right-handed <see cref="AxisAlignedBox3f"/> to Unity <see cref="Bounds"/>.</summary>
        public static Bounds ToUnityBounds(this AxisAlignedBox3f b, UnityHandednessFlipAxis flipAxis = UnityHandednessFlipAxis.NegateZ)
            => UnityHandedness.ConvertBounds(b, flipAxis).ToUnity();

        /// <summary>Converts Unity <see cref="Bounds"/> to a right-handed <see cref="AxisAlignedBox3f"/>.</summary>
        public static AxisAlignedBox3f ToG3Bounds(this Bounds b, UnityHandednessFlipAxis flipAxis = UnityHandednessFlipAxis.NegateZ)
            => UnityHandedness.ConvertBounds(b.ToG3(), flipAxis);

        /// <summary>Converts a right-handed <see cref="Ray3f"/> to a Unity <see cref="Ray"/>.</summary>
        public static Ray ToUnityRay(this Ray3f r, UnityHandednessFlipAxis flipAxis = UnityHandednessFlipAxis.NegateZ)
            => UnityHandedness.ConvertRay(r, flipAxis).ToUnity();

        /// <summary>Converts a Unity <see cref="Ray"/> to a right-handed <see cref="Ray3f"/>.</summary>
        public static Ray3f ToG3Ray(this Ray r, UnityHandednessFlipAxis flipAxis = UnityHandednessFlipAxis.NegateZ)
            => UnityHandedness.ConvertRay(r.ToG3(), flipAxis);
    }
}
#endif
