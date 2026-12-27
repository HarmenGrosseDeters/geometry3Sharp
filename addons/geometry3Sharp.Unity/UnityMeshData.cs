// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
#nullable enable
using System;
using System.Collections.Generic;
using System.Globalization;

namespace g3
{
    /// <summary>
    /// Mesh index buffer precision matching Unity's <c>UnityEngine.Rendering.IndexFormat</c>.
    /// </summary>
    public enum UnityIndexFormat
    {
        /// <summary>16-bit unsigned indices (meshes with at most 65,535 vertices).</summary>
        UInt16 = 0,

        /// <summary>32-bit unsigned indices (meshes with more than 65,535 vertices).</summary>
        UInt32 = 1
    }

    /// <summary>
    /// Options controlling conversion from <see cref="DMesh3"/> or <see cref="DPolyMesh"/> to <see cref="UnityMeshData"/>.
    /// </summary>
    public sealed class UnityMeshExportOptions
    {
        /// <summary>
        /// When <c>true</c> (default), reflects vertex coordinates and normals across <see cref="FlipAxis"/> and
        /// reverses triangle winding <c>(a, b, c) -&gt; (a, c, b)</c> for Unity's left-handed coordinate system.
        /// </summary>
        public bool FlipHandedness { get; set; } = true;

        /// <summary>
        /// Reflection axis used when <see cref="FlipHandedness"/> is <c>true</c>. Defaults to <see cref="UnityHandednessFlipAxis.NegateZ"/>.
        /// </summary>
        public UnityHandednessFlipAxis FlipAxis { get; set; } = UnityHandednessFlipAxis.NegateZ;

        /// <summary>
        /// When <c>true</c>, flips the vertical UV coordinate (<c>v -&gt; 1 - v</c>). Defaults to <c>false</c>.
        /// </summary>
        public bool FlipV { get; set; } = false;

        /// <summary>
        /// Double-precision origin subtracted from vertex positions before reflecting and narrowing to <see cref="float"/>.
        /// Useful for UTM or large-coordinate worlds.
        /// </summary>
        public Vector3d OriginOffset { get; set; } = Vector3d.Zero;

        /// <summary>
        /// When <c>true</c> (default) and the source mesh has face/triangle groups, partitions triangles into submeshes
        /// ordered deterministically by ascending <see cref="UnitySubMeshData.FaceGroupId"/>.
        /// </summary>
        public bool SplitSubMeshesByFaceGroup { get; set; } = true;

        /// <summary>
        /// When <c>true</c> (default), exports vertex normals if present (or computed when <see cref="ComputeNormalsIfMissing"/> is <c>true</c>).
        /// </summary>
        public bool IncludeNormals { get; set; } = true;

        /// <summary>
        /// When <c>true</c> (default), exports vertex UVs if present on the source mesh.
        /// </summary>
        public bool IncludeUVs { get; set; } = true;

        /// <summary>
        /// When <c>true</c> (default), exports vertex colors if present on the source mesh (with alpha <c>1.0f</c>).
        /// </summary>
        public bool IncludeColors { get; set; } = true;

        /// <summary>
        /// When <c>true</c> (default) and <see cref="IncludeNormals"/> is <c>true</c>, computes area-weighted vertex
        /// normals without mutating the source mesh when it lacks stored normals.
        /// </summary>
        public bool ComputeNormalsIfMissing { get; set; } = true;

        /// <summary>
        /// When <c>true</c> (default), throws on <c>NaN</c>, <c>Infinity</c>, or double coordinates whose shifted value overflows <see cref="float"/>.
        /// </summary>
        public bool RejectNonFinite { get; set; } = true;
    }

    /// <summary>
    /// Options controlling conversion from <see cref="UnityMeshData"/> back to <see cref="DMesh3"/>.
    /// </summary>
    public sealed class UnityMeshImportOptions
    {
        /// <summary>
        /// When <c>true</c> (default), reflects vertex coordinates and normals across <see cref="FlipAxis"/> and
        /// reverses triangle winding <c>(a, b, c) -&gt; (a, c, b)</c> back to right-handed <c>g3</c> coordinates.
        /// </summary>
        public bool FlipHandedness { get; set; } = true;

        /// <summary>
        /// Reflection axis used when <see cref="FlipHandedness"/> is <c>true</c>. Defaults to <see cref="UnityHandednessFlipAxis.NegateZ"/>.
        /// </summary>
        public UnityHandednessFlipAxis FlipAxis { get; set; } = UnityHandednessFlipAxis.NegateZ;

        /// <summary>
        /// When <c>true</c>, flips the vertical UV coordinate (<c>v -&gt; 1 - v</c>). Defaults to <c>false</c>.
        /// </summary>
        public bool FlipV { get; set; } = false;

        /// <summary>
        /// Double-precision origin added back to vertex positions after reflecting to right-handed coordinates.
        /// </summary>
        public Vector3d OriginOffset { get; set; } = Vector3d.Zero;

        /// <summary>
        /// When <c>true</c> (default), enables triangle groups on the resulting <see cref="DMesh3"/> and assigns each
        /// submesh's <see cref="UnitySubMeshData.FaceGroupId"/> to its triangles.
        /// </summary>
        public bool PreserveFaceGroups { get; set; } = true;

        /// <summary>
        /// When <c>true</c> (default), throws on <c>NaN</c> or <c>Infinity</c> in vertex positions or enabled attributes.
        /// </summary>
        public bool RejectNonFinite { get; set; } = true;
    }

    /// <summary>
    /// Contiguous range in <see cref="UnityMeshData.Indices"/> belonging to one submesh and its source face group ID.
    /// </summary>
    public readonly struct UnitySubMeshData : IEquatable<UnitySubMeshData>
    {
        /// <summary>Starting offset in <see cref="UnityMeshData.Indices"/>.</summary>
        public int IndexStart { get; }

        /// <summary>Number of triangle vertex indices in this submesh (a multiple of 3).</summary>
        public int IndexCount { get; }

        /// <summary>Source face/triangle group ID (<c>0</c> when ungrouped).</summary>
        public int FaceGroupId { get; }

        /// <summary>
        /// Creates a submesh descriptor.
        /// </summary>
        public UnitySubMeshData(int indexStart, int indexCount, int faceGroupId)
        {
            if (indexStart < 0) throw new ArgumentOutOfRangeException(nameof(indexStart));
            if (indexCount < 0 || (indexCount % 3) != 0) throw new ArgumentOutOfRangeException(nameof(indexCount));
            IndexStart = indexStart;
            IndexCount = indexCount;
            FaceGroupId = faceGroupId;
        }

        /// <inheritdoc />
        public bool Equals(UnitySubMeshData other)
        {
            return IndexStart == other.IndexStart && IndexCount == other.IndexCount && FaceGroupId == other.FaceGroupId;
        }

        /// <inheritdoc />
        public override bool Equals(object? obj)
        {
            return obj is UnitySubMeshData other && Equals(other);
        }

        /// <inheritdoc />
        public override int GetHashCode()
        {
            unchecked
            {
                int hash = IndexStart;
                hash = (hash * 397) ^ IndexCount;
                hash = (hash * 397) ^ FaceGroupId;
                return hash;
            }
        }

        /// <summary>Equality operator.</summary>
        public static bool operator ==(UnitySubMeshData left, UnitySubMeshData right) => left.Equals(right);

        /// <summary>Inequality operator.</summary>
        public static bool operator !=(UnitySubMeshData left, UnitySubMeshData right) => !left.Equals(right);

        /// <inheritdoc />
        public override string ToString()
        {
            return string.Format(
                CultureInfo.InvariantCulture,
                "[SubMesh Start={0}, Count={1}, Group={2}]",
                IndexStart, IndexCount, FaceGroupId);
        }
    }

    /// <summary>
    /// Pure managed representation of a Unity mesh's dense vertex, attribute, index, and submesh buffers.
    /// Compiles and runs headlessly with zero Unity runtime dependencies and converts losslessly to/from
    /// <c>UnityEngine.Mesh</c> when compiled inside Unity.
    /// </summary>
    public sealed class UnityMeshData
    {
        /// <summary>Threshold above which <see cref="UnityIndexFormat.UInt32"/> is selected automatically.</summary>
        public const int MaxUInt16VertexCount = 65535;

        /// <summary>Dense vertex positions.</summary>
        public Vector3f[] Vertices { get; }

        /// <summary>Optional dense vertex normals (length equals <see cref="VertexCount"/> when non-null).</summary>
        public Vector3f[]? Normals { get; }

        /// <summary>Optional dense vertex tangents (length equals <see cref="VertexCount"/> when non-null).</summary>
        public Vector4f[]? Tangents { get; }

        /// <summary>Optional dense primary UV coordinates (length equals <see cref="VertexCount"/> when non-null).</summary>
        public Vector2f[]? UVs { get; }

        /// <summary>Optional dense RGBA vertex colors (length equals <see cref="VertexCount"/> when non-null).</summary>
        public Colorf[]? Colors { get; }

        /// <summary>Flat triangle index list (length is a multiple of 3).</summary>
        public int[] Indices { get; }

        /// <summary>Submesh descriptors partitioning <see cref="Indices"/>.</summary>
        public UnitySubMeshData[] SubMeshes { get; }

        /// <summary>Index format (<see cref="UnityIndexFormat.UInt16"/> up to 65,535 vertices; <see cref="UnityIndexFormat.UInt32"/> above).</summary>
        public UnityIndexFormat IndexFormat { get; }

        /// <summary>Number of vertices in <see cref="Vertices"/>.</summary>
        public int VertexCount => Vertices.Length;

        /// <summary>Number of triangles in <see cref="Indices"/>.</summary>
        public int TriangleCount => Indices.Length / 3;

        /// <summary>Number of submeshes in <see cref="SubMeshes"/>.</summary>
        public int SubMeshCount => SubMeshes.Length;

        /// <summary>
        /// Constructs a <see cref="UnityMeshData"/> instance and validates buffer lengths, index bounds, and submesh ranges.
        /// </summary>
        public UnityMeshData(
            Vector3f[] vertices,
            int[] indices,
            Vector3f[]? normals = null,
            Vector4f[]? tangents = null,
            Vector2f[]? uvs = null,
            Colorf[]? colors = null,
            UnitySubMeshData[]? subMeshes = null,
            UnityIndexFormat? indexFormat = null)
        {
            if (vertices == null) throw new ArgumentNullException(nameof(vertices));
            if (indices == null) throw new ArgumentNullException(nameof(indices));
            if ((indices.Length % 3) != 0)
                throw new ArgumentException("Indices length must be a multiple of 3.", nameof(indices));

            int nVerts = vertices.Length;
            if (normals != null && normals.Length != nVerts)
                throw new ArgumentException("Normals length must match Vertices length.", nameof(normals));
            if (tangents != null && tangents.Length != nVerts)
                throw new ArgumentException("Tangents length must match Vertices length.", nameof(tangents));
            if (uvs != null && uvs.Length != nVerts)
                throw new ArgumentException("UVs length must match Vertices length.", nameof(uvs));
            if (colors != null && colors.Length != nVerts)
                throw new ArgumentException("Colors length must match Vertices length.", nameof(colors));

            for (int i = 0; i < indices.Length; ++i)
            {
                int idx = indices[i];
                if (idx < 0 || idx >= nVerts)
                    throw new ArgumentOutOfRangeException(nameof(indices), idx, $"Triangle index at slot {i} is out of range [0, {nVerts}).");
            }

            UnitySubMeshData[] resolvedSubMeshes;
            if (subMeshes == null)
            {
                resolvedSubMeshes = indices.Length == 0
                    ? Array.Empty<UnitySubMeshData>()
                    : new[] { new UnitySubMeshData(0, indices.Length, 0) };
            }
            else
            {
                if (indices.Length == 0)
                {
                    for (int s = 0; s < subMeshes.Length; ++s)
                    {
                        UnitySubMeshData sm = subMeshes[s];
                        if (sm.IndexStart != 0 || sm.IndexCount != 0)
                            throw new ArgumentOutOfRangeException(nameof(subMeshes), $"Submesh {s} range [{sm.IndexStart}, {sm.IndexStart + sm.IndexCount}) exceeds empty Indices.");
                    }
                }
                else
                {
                    if (subMeshes.Length == 0)
                        throw new ArgumentException("SubMeshes cannot be empty when Indices is non-empty.", nameof(subMeshes));

                    for (int s = 0; s < subMeshes.Length; ++s)
                    {
                        UnitySubMeshData sm = subMeshes[s];
                        int end = checked(sm.IndexStart + sm.IndexCount);
                        if (end > indices.Length)
                            throw new ArgumentOutOfRangeException(nameof(subMeshes), $"Submesh {s} range [{sm.IndexStart}, {end}) exceeds Indices length {indices.Length}.");
                    }

                    int[] order = new int[subMeshes.Length];
                    for (int s = 0; s < subMeshes.Length; ++s)
                        order[s] = s;
                    Array.Sort(order, (a, b) =>
                    {
                        int cmp = subMeshes[a].IndexStart.CompareTo(subMeshes[b].IndexStart);
                        return cmp != 0 ? cmp : subMeshes[a].IndexCount.CompareTo(subMeshes[b].IndexCount);
                    });

                    int expectedStart = 0;
                    for (int i = 0; i < order.Length; ++i)
                    {
                        UnitySubMeshData sm = subMeshes[order[i]];
                        if (sm.IndexStart < expectedStart)
                            throw new ArgumentException($"Submesh {order[i]} overlaps an earlier submesh at index {sm.IndexStart} (expected >= {expectedStart}).", nameof(subMeshes));
                        if (sm.IndexStart > expectedStart)
                            throw new ArgumentException($"SubMeshes leave a gap before index {sm.IndexStart} (expected {expectedStart}).", nameof(subMeshes));
                        expectedStart = checked(expectedStart + sm.IndexCount);
                    }

                    if (expectedStart != indices.Length)
                        throw new ArgumentException($"SubMeshes cover {expectedStart} indices, expected complete partition of {indices.Length}.", nameof(subMeshes));
                }

                resolvedSubMeshes = subMeshes;
            }

            UnityIndexFormat autoFormat = nVerts > MaxUInt16VertexCount ? UnityIndexFormat.UInt32 : UnityIndexFormat.UInt16;
            UnityIndexFormat resolvedFormat;
            if (indexFormat.HasValue)
            {
                if (indexFormat.Value != UnityIndexFormat.UInt16 && indexFormat.Value != UnityIndexFormat.UInt32)
                    throw new ArgumentOutOfRangeException(nameof(indexFormat), indexFormat.Value, "Unsupported UnityIndexFormat.");
                if (indexFormat.Value == UnityIndexFormat.UInt16 && nVerts > MaxUInt16VertexCount)
                    throw new ArgumentOutOfRangeException(nameof(indexFormat), $"UInt16 index format cannot address {nVerts} vertices (> {MaxUInt16VertexCount}).");
                resolvedFormat = indexFormat.Value;
            }
            else
            {
                resolvedFormat = autoFormat;
            }

            Vertices = vertices;
            Indices = indices;
            Normals = normals;
            Tangents = tangents;
            UVs = uvs;
            Colors = colors;
            SubMeshes = resolvedSubMeshes;
            IndexFormat = resolvedFormat;
        }

        private UnityMeshData(
            Vector3f[] vertices,
            int[] indices,
            Vector3f[]? normals,
            Vector4f[]? tangents,
            Vector2f[]? uvs,
            Colorf[]? colors,
            UnitySubMeshData[] subMeshes,
            UnityIndexFormat indexFormat,
            bool skipValidation)
        {
            Vertices = vertices;
            Indices = indices;
            Normals = normals;
            Tangents = tangents;
            UVs = uvs;
            Colors = colors;
            SubMeshes = subMeshes;
            IndexFormat = indexFormat;
        }

        /// <summary>
        /// Converts a <see cref="DMesh3"/> into dense <see cref="UnityMeshData"/> buffers.
        /// Compacts sparse vertex IDs in a single pass, orders submeshes deterministically by ascending
        /// <see cref="UnitySubMeshData.FaceGroupId"/> when enabled, and enforces finite/float-range guards.
        /// </summary>
        public static UnityMeshData FromDMesh3(DMesh3 mesh, UnityMeshExportOptions? options = null)
        {
            if (mesh == null) throw new ArgumentNullException(nameof(mesh));
            options ??= new UnityMeshExportOptions();
            UnityHandedness.ValidateFlipAxis(options.FlipAxis);
            if (!IsFinite(options.OriginOffset))
                throw new ArgumentException("OriginOffset must be finite.", nameof(options));

            int vertexCount = mesh.VertexCount;
            if (vertexCount == 0)
            {
                if (mesh.TriangleCount > 0)
                    throw new ArgumentException("DMesh3 has triangles without vertices.", nameof(mesh));
                return CreateEmpty();
            }

            int triCount = mesh.TriangleCount;
            int indexCount = checked(triCount * 3);

            bool hasStoredNormals = mesh.HasVertexNormals;
            bool computeNormals = options.IncludeNormals && !hasStoredNormals && options.ComputeNormalsIfMissing;
            bool exportNormals = options.IncludeNormals && (hasStoredNormals || options.ComputeNormalsIfMissing);
            bool exportUVs = options.IncludeUVs && mesh.HasVertexUVs;
            bool exportColors = options.IncludeColors && mesh.HasVertexColors;

            Vector3f[] vertices = new Vector3f[vertexCount];
            Vector3d[]? shiftedDoubles = computeNormals ? new Vector3d[vertexCount] : null;
            Vector3f[]? normals = exportNormals ? new Vector3f[vertexCount] : null;
            Vector2f[]? uvs = exportUVs ? new Vector2f[vertexCount] : null;
            Colorf[]? colors = exportColors ? new Colorf[vertexCount] : null;

            int[] mapV = new int[mesh.MaxVertexID];
            int dense = 0;
            foreach (int vid in mesh.VertexIndices())
            {
                mapV[vid] = dense;
                Vector3d p = mesh.GetVertex(vid);
                vertices[dense] = ConvertVertexToUnityFloat(
                    p,
                    options.OriginOffset,
                    options.FlipHandedness,
                    options.FlipAxis,
                    options.RejectNonFinite,
                    vid,
                    out Vector3d shifted);
                if (shiftedDoubles != null)
                    shiftedDoubles[dense] = shifted;

                if (exportNormals && hasStoredNormals)
                {
                    Vector3f n = mesh.GetVertexNormal(vid);
                    if (options.RejectNonFinite && !IsFinite(n))
                        throw new ArgumentException($"Non-finite normal at vertex {vid}: {n}.", nameof(mesh));
                    normals![dense] = options.FlipHandedness ? UnityHandedness.ConvertNormal(n, options.FlipAxis) : n;
                }

                if (exportUVs)
                {
                    Vector2f uv = mesh.GetVertexUV(vid);
                    if (options.RejectNonFinite && !IsFinite(uv))
                        throw new ArgumentException($"Non-finite UV at vertex {vid}: {uv}.", nameof(mesh));
                    uvs![dense] = UnityHandedness.ConvertUV(uv, options.FlipV);
                }

                if (exportColors)
                {
                    Vector3f c = mesh.GetVertexColor(vid);
                    if (options.RejectNonFinite && !IsFinite(c))
                        throw new ArgumentException($"Non-finite color at vertex {vid}: {c}.", nameof(mesh));
                    colors![dense] = new Colorf(c.x, c.y, c.z, 1.0f);
                }

                dense++;
            }

            if (computeNormals)
            {
                ComputeAreaWeightedNormals(
                    mesh,
                    mapV,
                    shiftedDoubles!,
                    normals!,
                    options.FlipHandedness,
                    options.FlipAxis);
            }

            int[] indices;
            UnitySubMeshData[] subMeshes;

            if (triCount == 0)
            {
                indices = Array.Empty<int>();
                subMeshes = Array.Empty<UnitySubMeshData>();
            }
            else if (!options.SplitSubMeshesByFaceGroup || !mesh.HasTriangleGroups)
            {
                indices = new int[indexCount];
                int write = 0;
                foreach (int tid in mesh.TriangleIndices())
                {
                    Index3i tri = mesh.GetTriangle(tid);
                    WriteTriangle(indices, write, mapV[tri.a], mapV[tri.b], mapV[tri.c], options.FlipHandedness);
                    write += 3;
                }
                subMeshes = new[] { new UnitySubMeshData(0, indexCount, 0) };
            }
            else
            {
                var groupCounts = new Dictionary<int, int>();
                foreach (int tid in mesh.TriangleIndices())
                {
                    int gid = mesh.GetTriangleGroup(tid);
                    groupCounts.TryGetValue(gid, out int count);
                    groupCounts[gid] = checked(count + 1);
                }

                if (groupCounts.Count == 1)
                {
                    int soleGroup = 0;
                    foreach (int gid in groupCounts.Keys)
                    {
                        soleGroup = gid;
                        break;
                    }
                    indices = new int[indexCount];
                    int write = 0;
                    foreach (int tid in mesh.TriangleIndices())
                    {
                        Index3i tri = mesh.GetTriangle(tid);
                        WriteTriangle(indices, write, mapV[tri.a], mapV[tri.b], mapV[tri.c], options.FlipHandedness);
                        write += 3;
                    }
                    subMeshes = new[] { new UnitySubMeshData(0, indexCount, soleGroup) };
                }
                else
                {
                    int[] sortedGroups = new int[groupCounts.Count];
                    groupCounts.Keys.CopyTo(sortedGroups, 0);
                    Array.Sort(sortedGroups);

                    subMeshes = new UnitySubMeshData[sortedGroups.Length];
                    var groupCursor = new Dictionary<int, int>(sortedGroups.Length);
                    int offset = 0;
                    for (int g = 0; g < sortedGroups.Length; ++g)
                    {
                        int gid = sortedGroups[g];
                        int countIndices = checked(groupCounts[gid] * 3);
                        subMeshes[g] = new UnitySubMeshData(offset, countIndices, gid);
                        groupCursor[gid] = offset;
                        offset = checked(offset + countIndices);
                    }

                    indices = new int[indexCount];
                    foreach (int tid in mesh.TriangleIndices())
                    {
                        int gid = mesh.GetTriangleGroup(tid);
                        int pos = groupCursor[gid];
                        Index3i tri = mesh.GetTriangle(tid);
                        WriteTriangle(indices, pos, mapV[tri.a], mapV[tri.b], mapV[tri.c], options.FlipHandedness);
                        groupCursor[gid] = pos + 3;
                    }
                }
            }

            UnityIndexFormat format = vertexCount > MaxUInt16VertexCount ? UnityIndexFormat.UInt32 : UnityIndexFormat.UInt16;
            return new UnityMeshData(vertices, indices, normals, null, uvs, colors, subMeshes, format, skipValidation: true);
        }

        /// <summary>
        /// Triangulates a <see cref="DPolyMesh"/> via <see cref="DPolyMesh.ToDMesh3"/> (with edge-avoiding ear clipping
        /// so closed manifold polygon meshes remain manifold) and converts it into dense <see cref="UnityMeshData"/> buffers.
        /// Orders submeshes deterministically by ascending <see cref="UnitySubMeshData.FaceGroupId"/> when enabled
        /// and computes scale-invariant area-weighted vertex normals if requested.
        /// </summary>
        public static UnityMeshData FromDPolyMesh(DPolyMesh polyMesh, UnityMeshExportOptions? options = null)
        {
            if (polyMesh == null) throw new ArgumentNullException(nameof(polyMesh));
            options ??= new UnityMeshExportOptions();
            UnityHandedness.ValidateFlipAxis(options.FlipAxis);
            if (!IsFinite(options.OriginOffset))
                throw new ArgumentException("OriginOffset must be finite.", nameof(options));

            int vertexCount = polyMesh.VertexCount;
            if (vertexCount == 0)
            {
                if (polyMesh.FaceCount > 0)
                    throw new ArgumentException("DPolyMesh has faces without vertices.", nameof(polyMesh));
                return CreateEmpty();
            }

            int faceCount = polyMesh.FaceCount;
            for (int f = 0; f < faceCount; ++f)
            {
                if (!polyMesh.IsFaceValid(f))
                    throw new ArgumentException($"Face {f} in DPolyMesh is invalid (fewer than 3 vertices, out-of-range index, or repeated vertex).", nameof(polyMesh));
            }

            var skipped = new List<int>();
            DMesh3 triMesh = polyMesh.ToDMesh3(out _, skipped);
            if (skipped.Count > 0)
            {
                throw new InvalidOperationException(
                    $"DPolyMesh triangulation skipped {skipped.Count} face(s) (first face {skipped[0]}), e.g. due to non-manifold edges.");
            }

            return FromDMesh3(triMesh, options);
        }

        /// <summary>
        /// Converts this <see cref="UnityMeshData"/> back into a <see cref="DMesh3"/>.
        /// Throws <see cref="InvalidOperationException"/> if <see cref="DMesh3.AppendTriangle(int, int, int, int)"/>
        /// rejects any triangle (e.g. non-manifold edge or degenerate vertex indices).
        /// </summary>
        public DMesh3 ToDMesh3(UnityMeshImportOptions? options = null)
        {
            options ??= new UnityMeshImportOptions();
            UnityHandedness.ValidateFlipAxis(options.FlipAxis);
            if (!IsFinite(options.OriginOffset))
                throw new ArgumentException("OriginOffset must be finite.", nameof(options));

            bool wantNormals = Normals != null;
            bool wantColors = Colors != null;
            bool wantUVs = UVs != null;
            bool wantGroups = options.PreserveFaceGroups;

            var mesh = new DMesh3(wantNormals, wantColors, wantUVs, wantGroups);

            for (int i = 0; i < Vertices.Length; ++i)
            {
                Vector3f v = Vertices[i];
                if (options.RejectNonFinite && !IsFinite(v))
                    throw new ArgumentException($"Non-finite vertex position at index {i}: {v}.");

                Vector3d rhLocal = options.FlipHandedness
                    ? UnityHandedness.ConvertPosition((Vector3d)v, options.FlipAxis)
                    : new Vector3d(v.x, v.y, v.z);
                Vector3d worldPos = rhLocal + options.OriginOffset;
                if (options.RejectNonFinite && !IsFinite(worldPos))
                    throw new OverflowException($"Vertex {i} shifted by OriginOffset overflowed double range: {worldPos}.");

                NewVertexInfo info = new NewVertexInfo();
                info.v = worldPos;

                if (wantNormals)
                {
                    Vector3f n = Normals![i];
                    if (options.RejectNonFinite && !IsFinite(n))
                        throw new ArgumentException($"Non-finite normal at index {i}: {n}.");
                    info.bHaveN = true;
                    info.n = options.FlipHandedness ? UnityHandedness.ConvertNormal(n, options.FlipAxis) : n;
                }

                if (wantUVs)
                {
                    Vector2f uv = UVs![i];
                    if (options.RejectNonFinite && !IsFinite(uv))
                        throw new ArgumentException($"Non-finite UV at index {i}: {uv}.");
                    info.bHaveUV = true;
                    info.uv = UnityHandedness.ConvertUV(uv, options.FlipV);
                }

                if (wantColors)
                {
                    Colorf c = Colors![i];
                    if (options.RejectNonFinite && !IsFinite(c))
                        throw new ArgumentException($"Non-finite color at index {i}: {c}.");
                    info.bHaveC = true;
                    info.c = new Vector3f(c.r, c.g, c.b);
                }

                mesh.AppendVertex(ref info);
            }

            if (SubMeshes.Length > 0)
            {
                for (int s = 0; s < SubMeshes.Length; ++s)
                {
                    UnitySubMeshData sub = SubMeshes[s];
                    int gid = options.PreserveFaceGroups ? sub.FaceGroupId : -1;
                    int end = sub.IndexStart + sub.IndexCount;
                    for (int k = sub.IndexStart; k < end; k += 3)
                    {
                        int a = Indices[k];
                        int b = options.FlipHandedness ? Indices[k + 2] : Indices[k + 1];
                        int c = options.FlipHandedness ? Indices[k + 1] : Indices[k + 2];
                        int tid = mesh.AppendTriangle(a, b, c, gid);
                        if (tid < 0)
                        {
                            throw new InvalidOperationException(
                                $"DMesh3.AppendTriangle rejected triangle ({a}, {b}, {c}) at index {k} in submesh {s} (group {gid}) with code {tid}.");
                        }
                    }
                }
            }
            else
            {
                int gid = options.PreserveFaceGroups ? 0 : -1;
                for (int k = 0; k < Indices.Length; k += 3)
                {
                    int a = Indices[k];
                    int b = options.FlipHandedness ? Indices[k + 2] : Indices[k + 1];
                    int c = options.FlipHandedness ? Indices[k + 1] : Indices[k + 2];
                    int tid = mesh.AppendTriangle(a, b, c, gid);
                    if (tid < 0)
                    {
                        throw new InvalidOperationException(
                            $"DMesh3.AppendTriangle rejected triangle ({a}, {b}, {c}) at index {k} with code {tid}.");
                    }
                }
            }

            return mesh;
        }

        private static UnityMeshData CreateEmpty()
        {
            return new UnityMeshData(
                Array.Empty<Vector3f>(),
                Array.Empty<int>(),
                null,
                null,
                null,
                null,
                Array.Empty<UnitySubMeshData>(),
                UnityIndexFormat.UInt16,
                skipValidation: true);
        }

        private static Vector3f ConvertVertexToUnityFloat(
            Vector3d position,
            Vector3d originOffset,
            bool flipHandedness,
            UnityHandednessFlipAxis flipAxis,
            bool rejectNonFinite,
            int vertexId,
            out Vector3d shifted)
        {
            if (rejectNonFinite && !IsFinite(position))
                throw new ArgumentException($"Non-finite vertex position at vertex {vertexId}: {position}.");

            shifted = position - originOffset;
            if (rejectNonFinite && !IsFinite(shifted))
                throw new OverflowException($"Vertex {vertexId} shifted by OriginOffset overflowed double range: {shifted}.");

            Vector3d target = flipHandedness ? UnityHandedness.ConvertPosition(shifted, flipAxis) : shifted;
            float fx = (float)target.x;
            float fy = (float)target.y;
            float fz = (float)target.z;
            if (rejectNonFinite && (!MathUtil.IsFinite(fx) || !MathUtil.IsFinite(fy) || !MathUtil.IsFinite(fz)))
                throw new OverflowException($"Vertex {vertexId} coordinate overflows single-precision float: {target}.");

            return new Vector3f(fx, fy, fz);
        }

        private static void WriteTriangle(int[] indices, int offset, int a, int b, int c, bool flipWinding)
        {
            if (flipWinding)
            {
                indices[offset] = a;
                indices[offset + 1] = c;
                indices[offset + 2] = b;
            }
            else
            {
                indices[offset] = a;
                indices[offset + 1] = b;
                indices[offset + 2] = c;
            }
        }

        private static readonly double TwoTo54 = BitConverter.Int64BitsToDouble(1077L << 52);
        private static readonly double TwoTo512 = BitConverter.Int64BitsToDouble(1535L << 52);
        private static readonly double TwoToNeg512 = BitConverter.Int64BitsToDouble(511L << 52);

        private static void ComputeAreaWeightedNormals(
            DMesh3 mesh,
            int[] mapV,
            Vector3d[] shiftedVerts,
            Vector3f[] outNormals,
            bool flipHandedness,
            UnityHandednessFlipAxis flipAxis)
        {
            int nv = shiftedVerts.Length;
            int nt = mesh.TriangleCount;
            if (nt == 0)
                return;

            var triNormals = new Vector3d[nt];
            var triExps = new int[nt];
            var triVerts = new int[checked(nt * 3)];
            var maxExp = new int[nv];
            for (int v = 0; v < nv; ++v)
                maxExp[v] = int.MinValue;

            int t = 0;
            foreach (int tid in mesh.TriangleIndices())
            {
                Index3i tri = mesh.GetTriangle(tid);
                int ia = mapV[tri.a];
                int ib = mapV[tri.b];
                int ic = mapV[tri.c];
                triVerts[3 * t] = ia;
                triVerts[3 * t + 1] = ib;
                triVerts[3 * t + 2] = ic;

                Vector3d u = shiftedVerts[ib] - shiftedVerts[ia];
                Vector3d w = shiftedVerts[ic] - shiftedVerts[ia];
                ComputeScaledCross(u, w, out Vector3d unitScaled, out int exp);
                triNormals[t] = unitScaled;
                triExps[t] = exp;

                if (exp != int.MinValue)
                {
                    if (exp > maxExp[ia]) maxExp[ia] = exp;
                    if (exp > maxExp[ib]) maxExp[ib] = exp;
                    if (exp > maxExp[ic]) maxExp[ic] = exp;
                }
                t++;
            }

            var accum = new Vector3d[nv];
            for (int i = 0; i < nt; ++i)
            {
                int exp = triExps[i];
                if (exp == int.MinValue)
                    continue;
                Vector3d n = triNormals[i];
                for (int corner = 0; corner < 3; ++corner)
                {
                    int v = triVerts[3 * i + corner];
                    int shift = exp - maxExp[v];
                    if (shift >= -1074)
                    {
                        accum[v] += new Vector3d(
                            ScalePow2(n.x, shift),
                            ScalePow2(n.y, shift),
                            ScalePow2(n.z, shift));
                    }
                }
            }

            for (int v = 0; v < nv; ++v)
            {
                Vector3d unit = UnitOrZero(accum[v]);
                var nf = new Vector3f((float)unit.x, (float)unit.y, (float)unit.z);
                outNormals[v] = flipHandedness ? UnityHandedness.ConvertNormal(nf, flipAxis) : nf;
            }
        }

        private static void ComputeScaledCross(Vector3d u, Vector3d w, out Vector3d unitScaled, out int exp)
        {
            if (!IsFinite(u) || !IsFinite(w))
            {
                unitScaled = Vector3d.Zero;
                exp = int.MinValue;
                return;
            }

            double mu = u.MaxAbs;
            double mw = w.MaxAbs;
            if (!(mu > 0.0) || !(mw > 0.0))
            {
                unitScaled = Vector3d.Zero;
                exp = int.MinValue;
                return;
            }

            int eu = FloorLog2(mu);
            int ew = FloorLog2(mw);
            var us = new Vector3d(ScalePow2(u.x, -eu), ScalePow2(u.y, -eu), ScalePow2(u.z, -eu));
            var ws = new Vector3d(ScalePow2(w.x, -ew), ScalePow2(w.y, -ew), ScalePow2(w.z, -ew));
            Vector3d cross = us.Cross(ws);
            double mc = cross.MaxAbs;
            if (!(mc > 0.0) || !IsFinite(cross))
            {
                unitScaled = Vector3d.Zero;
                exp = int.MinValue;
                return;
            }

            int ec = FloorLog2(mc);
            unitScaled = new Vector3d(ScalePow2(cross.x, -ec), ScalePow2(cross.y, -ec), ScalePow2(cross.z, -ec));
            exp = eu + ew + ec;
        }

        private static int FloorLog2(double x)
        {
            long bits = BitConverter.DoubleToInt64Bits(x);
            int be = (int)((bits >> 52) & 0x7FF);
            if (be != 0)
                return be - 1023;
            x *= TwoTo54;
            bits = BitConverter.DoubleToInt64Bits(x);
            be = (int)((bits >> 52) & 0x7FF);
            return be - 1023 - 54;
        }

        private static double ScalePow2(double x, int exp)
        {
            if (x == 0.0 || exp == 0)
                return x;
            if (exp < -2100)
                return 0.0;
            while (exp > 1023)
            {
                x *= TwoTo512;
                exp -= 512;
                if (double.IsInfinity(x))
                    return x;
            }
            while (exp < -1022)
            {
                x *= TwoToNeg512;
                exp += 512;
                if (x == 0.0)
                    return 0.0;
            }
            return x * BitConverter.Int64BitsToDouble((long)(1023 + exp) << 52);
        }

        private static Vector3d UnitOrZero(Vector3d v)
        {
            double maxAbs = Math.Max(Math.Abs(v.x), Math.Max(Math.Abs(v.y), Math.Abs(v.z)));
            if (!(maxAbs > 0.0) || double.IsInfinity(maxAbs))
                return Vector3d.Zero;
            Vector3d scaled = v / maxAbs;
            double len = scaled.Length;
            return len > 0.0 ? scaled / len : Vector3d.Zero;
        }

        private static bool IsFinite(Vector2f v) => MathUtil.IsFinite(v.x) && MathUtil.IsFinite(v.y);
        private static bool IsFinite(Vector3f v) => MathUtil.IsFinite(v.x) && MathUtil.IsFinite(v.y) && MathUtil.IsFinite(v.z);
        private static bool IsFinite(Vector3d v) => MathUtil.IsFinite(v.x) && MathUtil.IsFinite(v.y) && MathUtil.IsFinite(v.z);
        private static bool IsFinite(Colorf c) => MathUtil.IsFinite(c.r) && MathUtil.IsFinite(c.g) && MathUtil.IsFinite(c.b) && MathUtil.IsFinite(c.a);
    }
}
