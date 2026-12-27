// Test-only minimal Unity 2021.3 LTS API stub used solely to compile-check and unit-test
// addons/geometry3Sharp.Unity/UnityEngineExtensions.cs in this headless Linux environment.
// Never shipped in any NuGet or UPM package.
#nullable enable
using System;
using System.Collections.Generic;
using UnityEngine;
using UnityEngine.Rendering;

namespace Unity.Collections
{
    public struct NativeArray<T> : IDisposable where T : struct
    {
        private T[]? _array;
        private readonly int _length;

        internal NativeArray(T[] array)
        {
            _array = array ?? throw new ArgumentNullException(nameof(array));
            _length = array.Length;
        }

        public int Length => _length;

        public bool IsCreated => _array != null;

        public T this[int index]
        {
            get
            {
                if (_array == null) throw new ObjectDisposedException(nameof(NativeArray<T>));
                if ((uint)index >= (uint)_length) throw new IndexOutOfRangeException();
                return _array[index];
            }
            set
            {
                if (_array == null) throw new ObjectDisposedException(nameof(NativeArray<T>));
                if ((uint)index >= (uint)_length) throw new IndexOutOfRangeException();
                _array[index] = value;
            }
        }

        public void Dispose()
        {
            _array = null;
        }
    }
}

namespace UnityEngine.Rendering
{
    public enum IndexFormat
    {
        UInt16 = 0,
        UInt32 = 1
    }

    public enum VertexAttribute
    {
        Position = 0,
        Normal = 1,
        Tangent = 2,
        Color = 3,
        TexCoord0 = 4,
        TexCoord1 = 5,
        TexCoord2 = 6,
        TexCoord3 = 7,
        TexCoord4 = 8,
        TexCoord5 = 9,
        TexCoord6 = 10,
        TexCoord7 = 11,
        BlendWeight = 12,
        BlendIndices = 13
    }

    public enum VertexAttributeFormat
    {
        Float32 = 0,
        Float16 = 1,
        UNorm8 = 2,
        SNorm8 = 3,
        UNorm16 = 4,
        SNorm16 = 5,
        UInt8 = 6,
        SInt8 = 7,
        UInt16 = 8,
        SInt16 = 9,
        UInt32 = 10,
        SInt32 = 11
    }

    public struct VertexAttributeDescriptor : IEquatable<VertexAttributeDescriptor>
    {
        public VertexAttribute attribute { get; set; }
        public VertexAttributeFormat format { get; set; }
        public int dimension { get; set; }
        public int stream { get; set; }

        public VertexAttributeDescriptor(
            VertexAttribute attribute = VertexAttribute.Position,
            VertexAttributeFormat format = VertexAttributeFormat.Float32,
            int dimension = 3,
            int stream = 0)
        {
            this.attribute = attribute;
            this.format = format;
            this.dimension = dimension;
            this.stream = stream;
        }

        public bool Equals(VertexAttributeDescriptor other)
            => attribute == other.attribute && format == other.format && dimension == other.dimension && stream == other.stream;

        public override bool Equals(object? obj) => obj is VertexAttributeDescriptor other && Equals(other);

        public override int GetHashCode()
        {
            unchecked
            {
                int hash = (int)attribute;
                hash = (hash * 397) ^ (int)format;
                hash = (hash * 397) ^ dimension;
                hash = (hash * 397) ^ stream;
                return hash;
            }
        }
    }

    [Flags]
    public enum MeshUpdateFlags
    {
        Default = 0,
        DontNotifyMeshUsers = 1,
        DontRecalculateBounds = 2,
        DontResetBoneBounds = 4,
        DontValidateIndices = 8
    }

    public struct SubMeshDescriptor
    {
        public Bounds bounds { get; set; }
        public MeshTopology topology { get; set; }
        public int indexStart { get; set; }
        public int indexCount { get; set; }
        public int baseVertex { get; set; }
        public int firstVertex { get; set; }
        public int vertexCount { get; set; }

        public SubMeshDescriptor(int indexStart, int indexCount, MeshTopology topology = MeshTopology.Triangles)
        {
            this.bounds = default;
            this.topology = topology;
            this.indexStart = indexStart;
            this.indexCount = indexCount;
            this.baseVertex = 0;
            this.firstVertex = 0;
            this.vertexCount = 0;
        }
    }
}

namespace UnityEngine
{
    public enum MeshTopology
    {
        Triangles = 0,
        Quads = 2,
        Lines = 3,
        LineStrip = 4,
        Points = 5
    }

    public class Object
    {
        public string name { get; set; } = string.Empty;
    }

    public struct Vector2 : IEquatable<Vector2>
    {
        public float x;
        public float y;

        public Vector2(float x, float y)
        {
            this.x = x;
            this.y = y;
        }

        public static Vector2 zero => new Vector2(0f, 0f);

        public bool Equals(Vector2 other) => x == other.x && y == other.y;
        public override bool Equals(object? obj) => obj is Vector2 other && Equals(other);
        public override int GetHashCode() => unchecked((x.GetHashCode() * 397) ^ y.GetHashCode());
        public static bool operator ==(Vector2 a, Vector2 b) => a.Equals(b);
        public static bool operator !=(Vector2 a, Vector2 b) => !a.Equals(b);
        public override string ToString() => $"({x}, {y})";
    }

    public struct Vector3 : IEquatable<Vector3>
    {
        public float x;
        public float y;
        public float z;

        public Vector3(float x, float y, float z)
        {
            this.x = x;
            this.y = y;
            this.z = z;
        }

        public static Vector3 zero => new Vector3(0f, 0f, 0f);

        public float magnitude => (float)Math.Sqrt((double)x * x + (double)y * y + (double)z * z);

        public Vector3 normalized
        {
            get
            {
                float mag = magnitude;
                return mag > 1e-5f ? new Vector3(x / mag, y / mag, z / mag) : zero;
            }
        }

        public static Vector3 operator +(Vector3 a, Vector3 b) => new Vector3(a.x + b.x, a.y + b.y, a.z + b.z);
        public static Vector3 operator -(Vector3 a, Vector3 b) => new Vector3(a.x - b.x, a.y - b.y, a.z - b.z);
        public static Vector3 operator *(Vector3 a, float d) => new Vector3(a.x * d, a.y * d, a.z * d);
        public static Vector3 operator /(Vector3 a, float d) => new Vector3(a.x / d, a.y / d, a.z / d);

        public static Vector3 Min(Vector3 lhs, Vector3 rhs)
            => new Vector3(Math.Min(lhs.x, rhs.x), Math.Min(lhs.y, rhs.y), Math.Min(lhs.z, rhs.z));

        public static Vector3 Max(Vector3 lhs, Vector3 rhs)
            => new Vector3(Math.Max(lhs.x, rhs.x), Math.Max(lhs.y, rhs.y), Math.Max(lhs.z, rhs.z));

        public bool Equals(Vector3 other) => x == other.x && y == other.y && z == other.z;
        public override bool Equals(object? obj) => obj is Vector3 other && Equals(other);
        public override int GetHashCode()
        {
            unchecked
            {
                int hash = x.GetHashCode();
                hash = (hash * 397) ^ y.GetHashCode();
                hash = (hash * 397) ^ z.GetHashCode();
                return hash;
            }
        }
        public static bool operator ==(Vector3 a, Vector3 b) => a.Equals(b);
        public static bool operator !=(Vector3 a, Vector3 b) => !a.Equals(b);
        public override string ToString() => $"({x}, {y}, {z})";
    }

    public struct Vector4 : IEquatable<Vector4>
    {
        public float x;
        public float y;
        public float z;
        public float w;

        public Vector4(float x, float y, float z, float w)
        {
            this.x = x;
            this.y = y;
            this.z = z;
            this.w = w;
        }

        public bool Equals(Vector4 other) => x == other.x && y == other.y && z == other.z && w == other.w;
        public override bool Equals(object? obj) => obj is Vector4 other && Equals(other);
        public override int GetHashCode()
        {
            unchecked
            {
                int hash = x.GetHashCode();
                hash = (hash * 397) ^ y.GetHashCode();
                hash = (hash * 397) ^ z.GetHashCode();
                hash = (hash * 397) ^ w.GetHashCode();
                return hash;
            }
        }
        public static bool operator ==(Vector4 a, Vector4 b) => a.Equals(b);
        public static bool operator !=(Vector4 a, Vector4 b) => !a.Equals(b);
        public override string ToString() => $"({x}, {y}, {z}, {w})";
    }

    public struct Quaternion : IEquatable<Quaternion>
    {
        public float x;
        public float y;
        public float z;
        public float w;

        public Quaternion(float x, float y, float z, float w)
        {
            this.x = x;
            this.y = y;
            this.z = z;
            this.w = w;
        }

        public static Quaternion identity => new Quaternion(0f, 0f, 0f, 1f);

        public bool Equals(Quaternion other) => x == other.x && y == other.y && z == other.z && w == other.w;
        public override bool Equals(object? obj) => obj is Quaternion other && Equals(other);
        public override int GetHashCode()
        {
            unchecked
            {
                int hash = x.GetHashCode();
                hash = (hash * 397) ^ y.GetHashCode();
                hash = (hash * 397) ^ z.GetHashCode();
                hash = (hash * 397) ^ w.GetHashCode();
                return hash;
            }
        }
        public static bool operator ==(Quaternion a, Quaternion b) => a.Equals(b);
        public static bool operator !=(Quaternion a, Quaternion b) => !a.Equals(b);
        public override string ToString() => $"({x}, {y}, {z}, {w})";
    }

    public struct Color : IEquatable<Color>
    {
        public float r;
        public float g;
        public float b;
        public float a;

        public Color(float r, float g, float b, float a)
        {
            this.r = r;
            this.g = g;
            this.b = b;
            this.a = a;
        }

        public Color(float r, float g, float b) : this(r, g, b, 1f) { }

        public bool Equals(Color other) => r == other.r && g == other.g && b == other.b && a == other.a;
        public override bool Equals(object? obj) => obj is Color other && Equals(other);
        public override int GetHashCode()
        {
            unchecked
            {
                int hash = r.GetHashCode();
                hash = (hash * 397) ^ g.GetHashCode();
                hash = (hash * 397) ^ b.GetHashCode();
                hash = (hash * 397) ^ a.GetHashCode();
                return hash;
            }
        }
        public static bool operator ==(Color a, Color b) => a.Equals(b);
        public static bool operator !=(Color a, Color b) => !a.Equals(b);
        public override string ToString() => $"RGBA({r}, {g}, {b}, {a})";
    }

    public struct Color32
    {
        public byte r;
        public byte g;
        public byte b;
        public byte a;

        public Color32(byte r, byte g, byte b, byte a)
        {
            this.r = r;
            this.g = g;
            this.b = b;
            this.a = a;
        }

        public override string ToString() => $"RGBA({r}, {g}, {b}, {a})";
    }

    public struct Bounds : IEquatable<Bounds>
    {
        private Vector3 _center;
        private Vector3 _extents;

        public Bounds(Vector3 center, Vector3 size)
        {
            _center = center;
            _extents = size * 0.5f;
        }

        public Vector3 center
        {
            get => _center;
            set => _center = value;
        }

        public Vector3 extents
        {
            get => _extents;
            set => _extents = value;
        }

        public Vector3 size
        {
            get => _extents * 2f;
            set => _extents = value * 0.5f;
        }

        public Vector3 min
        {
            get => _center - _extents;
            set => SetMinMax(value, max);
        }

        public Vector3 max
        {
            get => _center + _extents;
            set => SetMinMax(min, value);
        }

        public void SetMinMax(Vector3 min, Vector3 max)
        {
            _extents = (max - min) * 0.5f;
            _center = min + _extents;
        }

        public void Encapsulate(Vector3 point)
        {
            SetMinMax(Vector3.Min(min, point), Vector3.Max(max, point));
        }

        public bool Equals(Bounds other) => _center == other._center && _extents == other._extents;
        public override bool Equals(object? obj) => obj is Bounds other && Equals(other);
        public override int GetHashCode() => unchecked((_center.GetHashCode() * 397) ^ _extents.GetHashCode());
        public static bool operator ==(Bounds a, Bounds b) => a.Equals(b);
        public static bool operator !=(Bounds a, Bounds b) => !a.Equals(b);
        public override string ToString() => $"Center: {_center}, Extents: {_extents}";
    }

    public struct Ray
    {
        private Vector3 _origin;
        private Vector3 _direction;

        public Ray(Vector3 origin, Vector3 direction)
        {
            _origin = origin;
            _direction = direction.normalized;
        }

        public Vector3 origin
        {
            get => _origin;
            set => _origin = value;
        }

        public Vector3 direction
        {
            get => _direction;
            set => _direction = value.normalized;
        }

        public Vector3 GetPoint(float distance) => _origin + _direction * distance;
        public override string ToString() => $"Origin: {_origin}, Dir: {_direction}";
    }

    public struct Matrix4x4 : IEquatable<Matrix4x4>
    {
        public float m00, m10, m20, m30;
        public float m01, m11, m21, m31;
        public float m02, m12, m22, m32;
        public float m03, m13, m23, m33;

        public static Matrix4x4 identity => new Matrix4x4
        {
            m00 = 1f,
            m11 = 1f,
            m22 = 1f,
            m33 = 1f
        };

        public Vector3 MultiplyPoint3x4(Vector3 point)
        {
            return new Vector3(
                m00 * point.x + m01 * point.y + m02 * point.z + m03,
                m10 * point.x + m11 * point.y + m12 * point.z + m13,
                m20 * point.x + m21 * point.y + m22 * point.z + m23);
        }

        public Vector3 MultiplyVector(Vector3 vector)
        {
            return new Vector3(
                m00 * vector.x + m01 * vector.y + m02 * vector.z,
                m10 * vector.x + m11 * vector.y + m12 * vector.z,
                m20 * vector.x + m21 * vector.y + m22 * vector.z);
        }

        public bool Equals(Matrix4x4 other)
            => m00 == other.m00 && m01 == other.m01 && m02 == other.m02 && m03 == other.m03
            && m10 == other.m10 && m11 == other.m11 && m12 == other.m12 && m13 == other.m13
            && m20 == other.m20 && m21 == other.m21 && m22 == other.m22 && m23 == other.m23
            && m30 == other.m30 && m31 == other.m31 && m32 == other.m32 && m33 == other.m33;

        public override bool Equals(object? obj) => obj is Matrix4x4 other && Equals(other);

        public override int GetHashCode()
        {
            unchecked
            {
                int hash = m00.GetHashCode();
                hash = (hash * 397) ^ m11.GetHashCode();
                hash = (hash * 397) ^ m22.GetHashCode();
                hash = (hash * 397) ^ m33.GetHashCode();
                return hash;
            }
        }
    }

    public sealed class Mesh : Object
    {
        private struct SubMeshEntry
        {
            public int[] Indices;
            public MeshTopology Topology;
            public SubMeshDescriptor Descriptor;
        }

        private Vector3[] _vertices = Array.Empty<Vector3>();
        private Vector3[] _normals = Array.Empty<Vector3>();
        private Vector4[] _tangents = Array.Empty<Vector4>();
        private Vector2[] _uv = Array.Empty<Vector2>();
        private Color[] _colors = Array.Empty<Color>();
        private SubMeshEntry[] _subMeshes = Array.Empty<SubMeshEntry>();

        public IndexFormat indexFormat { get; set; } = IndexFormat.UInt16;

        public Bounds bounds { get; set; }

        public int vertexCount => _vertices.Length;

        public Vector3[] vertices
        {
            get => (Vector3[])_vertices.Clone();
            set => _vertices = value != null ? (Vector3[])value.Clone() : Array.Empty<Vector3>();
        }

        public Vector3[] normals
        {
            get => (Vector3[])_normals.Clone();
            set => _normals = value != null ? (Vector3[])value.Clone() : Array.Empty<Vector3>();
        }

        public Vector4[] tangents
        {
            get => (Vector4[])_tangents.Clone();
            set => _tangents = value != null ? (Vector4[])value.Clone() : Array.Empty<Vector4>();
        }

        public Vector2[] uv
        {
            get => (Vector2[])_uv.Clone();
            set => _uv = value != null ? (Vector2[])value.Clone() : Array.Empty<Vector2>();
        }

        public Color[] colors
        {
            get => (Color[])_colors.Clone();
            set => _colors = value != null ? (Color[])value.Clone() : Array.Empty<Color>();
        }

        public int subMeshCount
        {
            get => _subMeshes.Length;
            set
            {
                if (value < 0) throw new ArgumentOutOfRangeException(nameof(value));
                var next = new SubMeshEntry[value];
                int copy = Math.Min(_subMeshes.Length, value);
                for (int i = 0; i < copy; ++i)
                    next[i] = _subMeshes[i];
                for (int i = copy; i < value; ++i)
                {
                    next[i] = new SubMeshEntry
                    {
                        Indices = Array.Empty<int>(),
                        Topology = MeshTopology.Triangles,
                        Descriptor = new SubMeshDescriptor(0, 0, MeshTopology.Triangles)
                    };
                }
                _subMeshes = next;
            }
        }

        public void Clear(bool keepVertexLayout = true)
        {
            _vertices = Array.Empty<Vector3>();
            _normals = Array.Empty<Vector3>();
            _tangents = Array.Empty<Vector4>();
            _uv = Array.Empty<Vector2>();
            _colors = Array.Empty<Color>();
            _subMeshes = Array.Empty<SubMeshEntry>();
            bounds = default;
            if (!keepVertexLayout)
                indexFormat = IndexFormat.UInt16;
        }

        public void SetTriangles(
            int[] triangles,
            int trianglesStart,
            int trianglesLength,
            int submesh,
            bool calculateBounds = true,
            int baseVertex = 0)
        {
            if (triangles == null) throw new ArgumentNullException(nameof(triangles));
            if (submesh < 0 || submesh >= _subMeshes.Length) throw new ArgumentOutOfRangeException(nameof(submesh));
            if (trianglesStart < 0 || trianglesLength < 0 || trianglesStart + trianglesLength > triangles.Length)
                throw new ArgumentOutOfRangeException(nameof(trianglesLength));
            if ((trianglesLength % 3) != 0)
                throw new ArgumentException("Triangle index count must be a multiple of 3.", nameof(trianglesLength));

            if (indexFormat == IndexFormat.UInt16 && _vertices.Length > 65535)
                throw new InvalidOperationException("Cannot write mesh with > 65535 vertices while indexFormat is IndexFormat.UInt16.");

            var copy = new int[trianglesLength];
            for (int i = 0; i < trianglesLength; ++i)
            {
                int raw = triangles[trianglesStart + i];
                if (indexFormat == IndexFormat.UInt16 && (raw < 0 || raw >= 65535))
                    throw new InvalidOperationException($"Index {raw} exceeds IndexFormat.UInt16 range.");
                int idx = raw + baseVertex;
                if (idx < 0 || idx >= _vertices.Length)
                    throw new ArgumentOutOfRangeException(nameof(triangles), idx, "Triangle index out of vertex bounds.");
                copy[i] = idx;
            }

            _subMeshes[submesh] = new SubMeshEntry
            {
                Indices = copy,
                Topology = MeshTopology.Triangles,
                Descriptor = new SubMeshDescriptor(0, trianglesLength, MeshTopology.Triangles) { baseVertex = baseVertex }
            };
            RecomputeSubMeshIndexStarts();

            if (calculateBounds && _vertices.Length > 0)
                RecalculateBounds();
        }

        public void SetIndices(
            int[] indices,
            MeshTopology topology,
            int submesh,
            bool calculateBounds = true,
            int baseVertex = 0)
        {
            if (indices == null) throw new ArgumentNullException(nameof(indices));
            if (submesh < 0 || submesh >= _subMeshes.Length) throw new ArgumentOutOfRangeException(nameof(submesh));
            if (indexFormat == IndexFormat.UInt16 && _vertices.Length > 65535)
                throw new InvalidOperationException("Cannot write mesh with > 65535 vertices while indexFormat is IndexFormat.UInt16.");
            var copy = new int[indices.Length];
            for (int i = 0; i < indices.Length; ++i)
            {
                int raw = indices[i];
                if (indexFormat == IndexFormat.UInt16 && (raw < 0 || raw >= 65535))
                    throw new InvalidOperationException($"Index {raw} exceeds IndexFormat.UInt16 range.");
                copy[i] = raw + baseVertex;
            }
            _subMeshes[submesh] = new SubMeshEntry
            {
                Indices = copy,
                Topology = topology,
                Descriptor = new SubMeshDescriptor(0, indices.Length, topology) { baseVertex = baseVertex }
            };
            RecomputeSubMeshIndexStarts();
            if (calculateBounds && _vertices.Length > 0)
                RecalculateBounds();
        }

        private void RecomputeSubMeshIndexStarts()
        {
            int runningStart = 0;
            for (int i = 0; i < _subMeshes.Length; ++i)
            {
                SubMeshDescriptor desc = _subMeshes[i].Descriptor;
                desc.indexStart = runningStart;
                desc.indexCount = _subMeshes[i].Indices.Length;
                _subMeshes[i].Descriptor = desc;
                runningStart += _subMeshes[i].Indices.Length;
            }
        }

        public int[] GetTriangles(int submesh)
        {
            if (submesh < 0 || submesh >= _subMeshes.Length) throw new ArgumentOutOfRangeException(nameof(submesh));
            if (_subMeshes[submesh].Topology != MeshTopology.Triangles)
                throw new InvalidOperationException($"Submesh {submesh} does not have MeshTopology.Triangles.");
            return (int[])_subMeshes[submesh].Indices.Clone();
        }

        public MeshTopology GetTopology(int submesh)
        {
            if (submesh < 0 || submesh >= _subMeshes.Length) throw new ArgumentOutOfRangeException(nameof(submesh));
            return _subMeshes[submesh].Topology;
        }

        public SubMeshDescriptor GetSubMesh(int index)
        {
            if (index < 0 || index >= _subMeshes.Length) throw new ArgumentOutOfRangeException(nameof(index));
            return _subMeshes[index].Descriptor;
        }

        public void SetSubMesh(int index, SubMeshDescriptor desc, MeshUpdateFlags flags = MeshUpdateFlags.Default)
        {
            if (index < 0 || index >= _subMeshes.Length) throw new ArgumentOutOfRangeException(nameof(index));
            _subMeshes[index].Descriptor = desc;
            _subMeshes[index].Topology = desc.topology;
        }

        public void RecalculateBounds()
        {
            if (_vertices.Length == 0)
            {
                bounds = default;
                return;
            }
            var b = new Bounds(_vertices[0], Vector3.zero);
            for (int i = 1; i < _vertices.Length; ++i)
                b.Encapsulate(_vertices[i]);
            bounds = b;
        }

        public static MeshDataArray AllocateWritableMeshData(int meshCount)
        {
            if (meshCount < 0) throw new ArgumentOutOfRangeException(nameof(meshCount));
            var states = new MeshDataState[meshCount];
            for (int i = 0; i < meshCount; ++i)
                states[i] = new MeshDataState();
            return new MeshDataArray(states);
        }

        public static void ApplyAndDisposeWritableMeshData(
            MeshDataArray data,
            Mesh mesh,
            MeshUpdateFlags flags = MeshUpdateFlags.Default)
        {
            if (mesh == null) throw new ArgumentNullException(nameof(mesh));
            if (data.Length != 1) throw new ArgumentException("Expected MeshDataArray of length 1.", nameof(data));

            MeshDataState state = data.GetState(0);
            mesh.Clear();
            mesh.indexFormat = state.IndexFormat;

            int nv = state.VertexCount;
            int stride = state.StrideFloats;
            var verts = new Vector3[nv];
            Vector3[]? norms = null;
            Vector4[]? tangs = null;
            Color[]? cols = null;
            Vector2[]? uvs = null;

            int posOff = -1, normOff = -1, tangOff = -1, colOff = -1, uvOff = -1;
            int running = 0;
            foreach (VertexAttributeDescriptor attr in state.Attributes)
            {
                if (attr.attribute == VertexAttribute.Position) posOff = running;
                else if (attr.attribute == VertexAttribute.Normal) { normOff = running; norms = new Vector3[nv]; }
                else if (attr.attribute == VertexAttribute.Tangent) { tangOff = running; tangs = new Vector4[nv]; }
                else if (attr.attribute == VertexAttribute.Color) { colOff = running; cols = new Color[nv]; }
                else if (attr.attribute == VertexAttribute.TexCoord0) { uvOff = running; uvs = new Vector2[nv]; }
                running += attr.dimension;
            }

            for (int i = 0; i < nv; ++i)
            {
                int row = i * stride;
                if (posOff >= 0)
                    verts[i] = new Vector3(state.VertexFloats[row + posOff], state.VertexFloats[row + posOff + 1], state.VertexFloats[row + posOff + 2]);
                if (norms != null)
                    norms[i] = new Vector3(state.VertexFloats[row + normOff], state.VertexFloats[row + normOff + 1], state.VertexFloats[row + normOff + 2]);
                if (tangs != null)
                    tangs[i] = new Vector4(state.VertexFloats[row + tangOff], state.VertexFloats[row + tangOff + 1], state.VertexFloats[row + tangOff + 2], state.VertexFloats[row + tangOff + 3]);
                if (cols != null)
                    cols[i] = new Color(state.VertexFloats[row + colOff], state.VertexFloats[row + colOff + 1], state.VertexFloats[row + colOff + 2], state.VertexFloats[row + colOff + 3]);
                if (uvs != null)
                    uvs[i] = new Vector2(state.VertexFloats[row + uvOff], state.VertexFloats[row + uvOff + 1]);
            }

            mesh._vertices = verts;
            mesh._normals = norms ?? Array.Empty<Vector3>();
            mesh._tangents = tangs ?? Array.Empty<Vector4>();
            mesh._colors = cols ?? Array.Empty<Color>();
            mesh._uv = uvs ?? Array.Empty<Vector2>();

            int[] flatIndices = new int[state.IndexCount];
            if (state.IndexFormat == IndexFormat.UInt32)
            {
                for (int i = 0; i < state.IndexCount; ++i)
                    flatIndices[i] = checked((int)state.Indices32[i]);
            }
            else
            {
                for (int i = 0; i < state.IndexCount; ++i)
                    flatIndices[i] = state.Indices16[i];
            }

            mesh.subMeshCount = state.SubMeshes.Length;
            for (int s = 0; s < state.SubMeshes.Length; ++s)
            {
                SubMeshDescriptor desc = state.SubMeshes[s];
                if (desc.topology == MeshTopology.Triangles)
                {
                    mesh.SetTriangles(flatIndices, desc.indexStart, desc.indexCount, s, calculateBounds: false, baseVertex: desc.baseVertex);
                }
                else
                {
                    var slice = new int[desc.indexCount];
                    Array.Copy(flatIndices, desc.indexStart, slice, 0, desc.indexCount);
                    mesh.SetIndices(slice, desc.topology, s, calculateBounds: false, baseVertex: desc.baseVertex);
                }
                mesh._subMeshes[s].Descriptor = desc;
            }

            if ((flags & MeshUpdateFlags.DontRecalculateBounds) == 0 && nv > 0)
                mesh.RecalculateBounds();

            data.Dispose();
        }

        internal sealed class MeshDataState
        {
            public int VertexCount;
            public int StrideFloats;
            public VertexAttributeDescriptor[] Attributes = Array.Empty<VertexAttributeDescriptor>();
            public float[] VertexFloats = Array.Empty<float>();
            public int IndexCount;
            public IndexFormat IndexFormat = IndexFormat.UInt16;
            public ushort[] Indices16 = Array.Empty<ushort>();
            public uint[] Indices32 = Array.Empty<uint>();
            public SubMeshDescriptor[] SubMeshes = Array.Empty<SubMeshDescriptor>();
        }

        public struct MeshData
        {
            private readonly MeshDataState _state;

            internal MeshData(MeshDataState state)
            {
                _state = state ?? throw new ArgumentNullException(nameof(state));
            }

            public int vertexCount => _state.VertexCount;

            public int subMeshCount
            {
                get => _state.SubMeshes.Length;
                set
                {
                    if (value < 0) throw new ArgumentOutOfRangeException(nameof(value));
                    Array.Resize(ref _state.SubMeshes, value);
                }
            }

            public void SetVertexBufferParams(int vertexCount, params VertexAttributeDescriptor[] attributes)
            {
                if (vertexCount < 0) throw new ArgumentOutOfRangeException(nameof(vertexCount));
                if (attributes == null) throw new ArgumentNullException(nameof(attributes));

                int prevAttr = -1;
                int stride = 0;
                for (int i = 0; i < attributes.Length; ++i)
                {
                    VertexAttributeDescriptor a = attributes[i];
                    if (a.stream != 0)
                        throw new NotSupportedException("Test stub supports vertex stream 0 only.");
                    if (a.format != VertexAttributeFormat.Float32)
                        throw new NotSupportedException("Test stub supports Float32 vertex attributes only.");
                    if ((int)a.attribute <= prevAttr)
                        throw new ArgumentException("Vertex attributes in stream 0 must be in strictly ascending VertexAttribute enum order.", nameof(attributes));
                    prevAttr = (int)a.attribute;
                    stride += a.dimension;
                }

                _state.VertexCount = vertexCount;
                _state.StrideFloats = stride;
                _state.Attributes = (VertexAttributeDescriptor[])attributes.Clone();
                _state.VertexFloats = new float[checked(vertexCount * stride)];
            }

            public Unity.Collections.NativeArray<T> GetVertexData<T>(int stream = 0) where T : struct
            {
                if (stream != 0) throw new NotSupportedException("Test stub supports vertex stream 0 only.");
                if (typeof(T) != typeof(float))
                    throw new NotSupportedException("Test stub GetVertexData<T> supports float only.");
                return new Unity.Collections.NativeArray<T>((T[])(object)_state.VertexFloats);
            }

            public void SetIndexBufferParams(int indexCount, IndexFormat format)
            {
                if (indexCount < 0) throw new ArgumentOutOfRangeException(nameof(indexCount));
                if (format != IndexFormat.UInt16 && format != IndexFormat.UInt32)
                    throw new ArgumentOutOfRangeException(nameof(format));
                _state.IndexCount = indexCount;
                _state.IndexFormat = format;
                if (format == IndexFormat.UInt16)
                {
                    _state.Indices16 = new ushort[indexCount];
                    _state.Indices32 = Array.Empty<uint>();
                }
                else
                {
                    _state.Indices16 = Array.Empty<ushort>();
                    _state.Indices32 = new uint[indexCount];
                }
            }

            public Unity.Collections.NativeArray<T> GetIndexData<T>() where T : struct
            {
                if (_state.IndexFormat == IndexFormat.UInt16)
                {
                    if (typeof(T) != typeof(ushort))
                        throw new InvalidOperationException("Index buffer format is UInt16; use GetIndexData<ushort>().");
                    return new Unity.Collections.NativeArray<T>((T[])(object)_state.Indices16);
                }
                if (typeof(T) != typeof(uint))
                    throw new InvalidOperationException("Index buffer format is UInt32; use GetIndexData<uint>().");
                return new Unity.Collections.NativeArray<T>((T[])(object)_state.Indices32);
            }

            public void SetSubMesh(int index, SubMeshDescriptor desc, MeshUpdateFlags flags = MeshUpdateFlags.Default)
            {
                if (index < 0 || index >= _state.SubMeshes.Length) throw new ArgumentOutOfRangeException(nameof(index));
                if (desc.indexStart < 0 || desc.indexCount < 0 || checked(desc.indexStart + desc.indexCount) > _state.IndexCount)
                    throw new ArgumentOutOfRangeException(nameof(desc), "SubMeshDescriptor range exceeds index buffer length.");
                _state.SubMeshes[index] = desc;
            }

            public SubMeshDescriptor GetSubMesh(int index)
            {
                if (index < 0 || index >= _state.SubMeshes.Length) throw new ArgumentOutOfRangeException(nameof(index));
                return _state.SubMeshes[index];
            }
        }

        public struct MeshDataArray : IDisposable
        {
            private MeshDataState[]? _states;

            internal MeshDataArray(MeshDataState[] states)
            {
                _states = states;
            }

            public int Length => _states?.Length ?? 0;

            public MeshData this[int index] => new MeshData(GetState(index));

            internal MeshDataState GetState(int index)
            {
                if (_states == null) throw new ObjectDisposedException(nameof(MeshDataArray));
                return _states[index];
            }

            public void Dispose()
            {
                _states = null;
            }
        }
    }
}
