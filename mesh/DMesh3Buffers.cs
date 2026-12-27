#nullable enable
using System;
using System.Collections.Generic;
using System.Runtime.CompilerServices;
#if NET8_0_OR_GREATER
using System.Buffers;
#endif

namespace g3
{
    /// <summary>
    /// Outcome status of importing flat vertex/index buffers into a <see cref="DMesh3"/>.
    /// </summary>
    public enum MeshBufferImportStatus
    {
        /// <summary>Input buffers were non-empty and imported into a valid <see cref="DMesh3"/>.</summary>
        Success = 0,
        /// <summary>Both position and index buffers were empty; an empty <see cref="DMesh3"/> was produced.</summary>
        Empty = 1,
        /// <summary>Input buffers were null, had mismatched or non-multiple lengths, or contained disallowed degenerate triangles.</summary>
        InvalidInput = 2,
        /// <summary>Coordinates, attributes, or <see cref="MeshBufferImportOptions.OriginOffset"/> contained NaN or Infinity.</summary>
        NonFiniteCoordinates = 3,
        /// <summary>At least one triangle index was negative or greater than or equal to the vertex count.</summary>
        IndexOutOfRange = 4,
        /// <summary>An edge had more than two incident triangles or two triangles with conflicting edge orientation under <see cref="NonManifoldPolicy.Refuse"/>.</summary>
        NonManifoldEdge = 5,
        /// <summary>A vertex exceeded <see cref="DMesh3"/>'s maximum incident triangle count (32,766) with <see cref="MeshBufferImportOptions.SplitHighValenceVertices"/> disabled.</summary>
        VertexValenceExceeded = 6
    }

    /// <summary>
    /// Policy controlling how edges shared by more than two triangles (or with conflicting same-direction orientation) are handled on import.
    /// </summary>
    public enum NonManifoldPolicy
    {
        /// <summary>Reject the mesh and report <see cref="MeshBufferImportStatus.NonManifoldEdge"/>.</summary>
        Refuse = 0,
        /// <summary>
        /// Duplicate conflicting corner vertices so every triangle is preserved with manifold edges.
        /// Note: splitting edges can leave bowtie (non-manifold) vertices; <c>DMesh3.CheckValidity(bAllowNonManifoldVertices: true)</c> passes.
        /// </summary>
        SplitVertices = 1,
        /// <summary>Discard conflicting triangles after the first two manifold incident triangles on an edge.</summary>
        SkipTriangles = 2
    }

    /// <summary>
    /// Configuration options for importing flat triangle mesh buffers into a <see cref="DMesh3"/>.
    /// </summary>
    public sealed class MeshBufferImportOptions
    {
        /// <summary>
        /// When true, swaps triangle corners <c>(i0, i1, i2)</c> to <c>(i0, i2, i1)</c> on import (e.g. Godot CW to g3 CCW).
        /// Does not negate supplied per-vertex normals.
        /// </summary>
        public bool FlipTriangleWinding { get; set; } = false;

        /// <summary>Controls handling of non-manifold or orientation-conflicting edges. Defaults to <see cref="NonManifoldPolicy.Refuse"/>.</summary>
        public NonManifoldPolicy NonManifoldPolicy { get; set; } = NonManifoldPolicy.Refuse;

        /// <summary>When true (default), rejects NaN or Infinity coordinates and optional attributes with <see cref="MeshBufferImportStatus.NonFiniteCoordinates"/>.</summary>
        public bool RejectNonFinite { get; set; } = true;

        /// <summary>When true, duplicates vertices that reach <see cref="DMesh3"/>'s 32,766-triangle limit instead of returning <see cref="MeshBufferImportStatus.VertexValenceExceeded"/>.</summary>
        public bool SplitHighValenceVertices { get; set; } = false;

        /// <summary>When true (default), skips triangles with repeated vertex indices instead of failing with <see cref="MeshBufferImportStatus.InvalidInput"/>.</summary>
        public bool SkipDegenerateTriangles { get; set; } = true;

        /// <summary>Offset added to every imported vertex position (e.g. restoring world/UTM coordinates from local float buffers).</summary>
        public Vector3d OriginOffset { get; set; } = Vector3d.Zero;
    }

    /// <summary>
    /// Result returned by <see cref="DMesh3Buffers"/> import methods. Never throws on geometric or buffer defects.
    /// </summary>
    public sealed class MeshBufferImportResult
    {
        /// <summary>Initializes a new <see cref="MeshBufferImportResult"/>.</summary>
        internal MeshBufferImportResult(
            MeshBufferImportStatus status,
            DMesh3? mesh,
            string error,
            int skippedNonManifoldTriangles = 0,
            int skippedDegenerateTriangles = 0,
            int splitNonManifoldVertices = 0,
            int doubledHighValenceVertices = 0)
        {
            Status = status;
            Mesh = mesh;
            Error = error;
            SkippedNonManifoldTriangles = skippedNonManifoldTriangles;
            SkippedDegenerateTriangles = skippedDegenerateTriangles;
            SplitNonManifoldVertices = splitNonManifoldVertices;
            DoubledHighValenceVertices = doubledHighValenceVertices;
        }

        /// <summary>Import outcome status.</summary>
        public MeshBufferImportStatus Status { get; }

        /// <summary>True when <see cref="Status"/> is <see cref="MeshBufferImportStatus.Success"/> or <see cref="MeshBufferImportStatus.Empty"/>.</summary>
        public bool Succeeded => Status == MeshBufferImportStatus.Success || Status == MeshBufferImportStatus.Empty;

        /// <summary>Imported mesh when <see cref="Succeeded"/> is true; otherwise <c>null</c>.</summary>
        public DMesh3? Mesh { get; }

        /// <summary>Diagnostic message describing why import failed, or empty string on success.</summary>
        public string Error { get; }

        /// <summary>Number of triangles skipped due to non-manifold edges under <see cref="NonManifoldPolicy.SkipTriangles"/>.</summary>
        public int SkippedNonManifoldTriangles { get; }

        /// <summary>Number of degenerate triangles skipped under <see cref="MeshBufferImportOptions.SkipDegenerateTriangles"/>.</summary>
        public int SkippedDegenerateTriangles { get; }

        /// <summary>Number of vertex copies created to resolve non-manifold edges under <see cref="NonManifoldPolicy.SplitVertices"/>.</summary>
        public int SplitNonManifoldVertices { get; }

        /// <summary>Number of vertex copies created because a vertex reached the 32,766-triangle valence limit under <see cref="MeshBufferImportOptions.SplitHighValenceVertices"/>.</summary>
        public int DoubledHighValenceVertices { get; }
    }

    /// <summary>
    /// Configuration options for exporting a <see cref="DMesh3"/> into flat compacted or per-group buffers.
    /// </summary>
    public sealed class MeshBufferExportOptions
    {
        /// <summary>
        /// When true, swaps triangle corners <c>(i0, i1, i2)</c> to <c>(i0, i2, i1)</c> on export (e.g. g3 CCW to Godot CW).
        /// Does not negate exported per-vertex normals.
        /// </summary>
        public bool FlipTriangleWinding { get; set; } = false;

        /// <summary>Offset subtracted from vertex coordinates on export (e.g. recentering UTM coordinates before casting to <c>float</c>).</summary>
        public Vector3d OriginOffset { get; set; } = Vector3d.Zero;

        /// <summary>When true (default), includes per-vertex normals if the source mesh has them.</summary>
        public bool IncludeNormals { get; set; } = true;

        /// <summary>When true (default), includes per-vertex UVs if the source mesh has them.</summary>
        public bool IncludeUVs { get; set; } = true;

        /// <summary>When true (default), includes per-vertex colors if the source mesh has them.</summary>
        public bool IncludeColors { get; set; } = true;

        /// <summary>When true (default), includes per-triangle face group IDs if the source mesh has them.</summary>
        public bool IncludeFaceGroups { get; set; } = true;

        /// <summary>When true, populates <see cref="CompactMeshBuffersDouble.CompactToMeshVertexId"/> and <see cref="CompactMeshBuffersDouble.CompactToMeshTriangleId"/> (and float equivalents).</summary>
        public bool IncludeIdMaps { get; set; } = false;

        /// <summary>When true, omits vertices not referenced by any triangle from the compacted vertex buffer.</summary>
        public bool OmitUnusedVertices { get; set; } = false;
    }

    /// <summary>
    /// Compact flat mesh buffers with double-precision vertex positions.
    /// </summary>
    public sealed class CompactMeshBuffersDouble
    {
        /// <summary>Initializes a new <see cref="CompactMeshBuffersDouble"/>.</summary>
        internal CompactMeshBuffersDouble(
            double[] positions,
            int[] indices,
            float[]? normals,
            float[]? uvs,
            float[]? colors,
            int[]? faceGroups,
            int vertexCount,
            int triangleCount,
            int[]? compactToMeshVertexId,
            int[]? compactToMeshTriangleId)
        {
            Positions = positions;
            Indices = indices;
            Normals = normals;
            UVs = uvs;
            Colors = colors;
            FaceGroups = faceGroups;
            VertexCount = vertexCount;
            TriangleCount = triangleCount;
            CompactToMeshVertexId = compactToMeshVertexId;
            CompactToMeshTriangleId = compactToMeshTriangleId;
        }

        /// <summary>Packed vertex positions <c>(x, y, z)</c> of length <c>3 * VertexCount</c>.</summary>
        public double[] Positions { get; }

        /// <summary>Packed triangle vertex indices <c>(i0, i1, i2)</c> of length <c>3 * TriangleCount</c>.</summary>
        public int[] Indices { get; }

        /// <summary>Optional packed vertex normals <c>(nx, ny, nz)</c> of length <c>3 * VertexCount</c>, or <c>null</c>.</summary>
        public float[]? Normals { get; }

        /// <summary>Optional packed vertex UVs <c>(u, v)</c> of length <c>2 * VertexCount</c>, or <c>null</c>.</summary>
        public float[]? UVs { get; }

        /// <summary>Optional packed vertex colors <c>(r, g, b)</c> of length <c>3 * VertexCount</c>, or <c>null</c>.</summary>
        public float[]? Colors { get; }

        /// <summary>Optional per-triangle face group IDs of length <c>TriangleCount</c>, or <c>null</c>.</summary>
        public int[]? FaceGroups { get; }

        /// <summary>Number of vertices in <see cref="Positions"/>.</summary>
        public int VertexCount { get; }

        /// <summary>Number of triangles in <see cref="Indices"/>.</summary>
        public int TriangleCount { get; }

        /// <summary>Optional map from compact vertex index to original <see cref="DMesh3"/> vertex ID, or <c>null</c>.</summary>
        public int[]? CompactToMeshVertexId { get; }

        /// <summary>Optional map from compact triangle index to original <see cref="DMesh3"/> triangle ID, or <c>null</c>.</summary>
        public int[]? CompactToMeshTriangleId { get; }
    }

    /// <summary>
    /// Compact flat mesh buffers with single-precision vertex positions.
    /// </summary>
    public sealed class CompactMeshBuffersFloat
    {
        /// <summary>Initializes a new <see cref="CompactMeshBuffersFloat"/>.</summary>
        internal CompactMeshBuffersFloat(
            float[] positions,
            int[] indices,
            float[]? normals,
            float[]? uvs,
            float[]? colors,
            int[]? faceGroups,
            int vertexCount,
            int triangleCount,
            int[]? compactToMeshVertexId,
            int[]? compactToMeshTriangleId)
        {
            Positions = positions;
            Indices = indices;
            Normals = normals;
            UVs = uvs;
            Colors = colors;
            FaceGroups = faceGroups;
            VertexCount = vertexCount;
            TriangleCount = triangleCount;
            CompactToMeshVertexId = compactToMeshVertexId;
            CompactToMeshTriangleId = compactToMeshTriangleId;
        }

        /// <summary>Packed vertex positions <c>(x, y, z)</c> of length <c>3 * VertexCount</c>.</summary>
        public float[] Positions { get; }

        /// <summary>Packed triangle vertex indices <c>(i0, i1, i2)</c> of length <c>3 * TriangleCount</c>.</summary>
        public int[] Indices { get; }

        /// <summary>Optional packed vertex normals <c>(nx, ny, nz)</c> of length <c>3 * VertexCount</c>, or <c>null</c>.</summary>
        public float[]? Normals { get; }

        /// <summary>Optional packed vertex UVs <c>(u, v)</c> of length <c>2 * VertexCount</c>, or <c>null</c>.</summary>
        public float[]? UVs { get; }

        /// <summary>Optional packed vertex colors <c>(r, g, b)</c> of length <c>3 * VertexCount</c>, or <c>null</c>.</summary>
        public float[]? Colors { get; }

        /// <summary>Optional per-triangle face group IDs of length <c>TriangleCount</c>, or <c>null</c>.</summary>
        public int[]? FaceGroups { get; }

        /// <summary>Number of vertices in <see cref="Positions"/>.</summary>
        public int VertexCount { get; }

        /// <summary>Number of triangles in <see cref="Indices"/>.</summary>
        public int TriangleCount { get; }

        /// <summary>Optional map from compact vertex index to original <see cref="DMesh3"/> vertex ID, or <c>null</c>.</summary>
        public int[]? CompactToMeshVertexId { get; }

        /// <summary>Optional map from compact triangle index to original <see cref="DMesh3"/> triangle ID, or <c>null</c>.</summary>
        public int[]? CompactToMeshTriangleId { get; }
    }

    /// <summary>
    /// One surface partition of a <see cref="DMesh3"/> split by <see cref="GroupId"/> with double-precision positions.
    /// </summary>
    public sealed class SurfaceMeshBuffersDouble
    {
        /// <summary>Initializes a new <see cref="SurfaceMeshBuffersDouble"/>.</summary>
        internal SurfaceMeshBuffersDouble(int groupId, CompactMeshBuffersDouble buffers)
        {
            GroupId = groupId;
            Buffers = buffers;
        }

        /// <summary>Face group ID of this surface (0 when the source mesh has no triangle groups).</summary>
        public int GroupId { get; }

        /// <summary>Compacted mesh buffers containing only the triangles and vertices of this group.</summary>
        public CompactMeshBuffersDouble Buffers { get; }
    }

    /// <summary>
    /// One surface partition of a <see cref="DMesh3"/> split by <see cref="GroupId"/> with single-precision positions.
    /// </summary>
    public sealed class SurfaceMeshBuffersFloat
    {
        /// <summary>Initializes a new <see cref="SurfaceMeshBuffersFloat"/>.</summary>
        internal SurfaceMeshBuffersFloat(int groupId, CompactMeshBuffersFloat buffers)
        {
            GroupId = groupId;
            Buffers = buffers;
        }

        /// <summary>Face group ID of this surface (0 when the source mesh has no triangle groups).</summary>
        public int GroupId { get; }

        /// <summary>Compacted mesh buffers containing only the triangles and vertices of this group.</summary>
        public CompactMeshBuffersFloat Buffers { get; }
    }

    /// <summary>
    /// Fast, allocation-conscious flat-buffer import and export bridge for <see cref="DMesh3"/>,
    /// supporting engine interop (Godot, Unity, glTF), origin shifting for large coordinates, winding reversal,
    /// multi-surface splitting by face group, and flat triangle soup export.
    /// </summary>
    public static class DMesh3Buffers
    {
        const int MaxDMesh3VertexValence = short.MaxValue - 1; // 32,766

        static readonly MeshBufferImportOptions DefaultImportOptions = new MeshBufferImportOptions();
        static readonly MeshBufferExportOptions DefaultExportOptions = new MeshBufferExportOptions();

        // ---------------- Import (array overloads) ----------------

        /// <summary>
        /// Imports flat double-precision indexed triangle buffers into a <see cref="DMesh3"/>.
        /// Never throws on geometric or buffer defects; check <see cref="MeshBufferImportResult.Status"/>.
        /// </summary>
        public static MeshBufferImportResult FromIndexedTriangles(
            double[] positions,
            int[] indices,
            MeshBufferImportOptions? options = null,
            float[]? normals = null,
            float[]? uvs = null,
            float[]? colors = null,
            int[]? faceGroups = null)
        {
            if (positions == null)
                return Fail(MeshBufferImportStatus.InvalidInput, "positions buffer is null.");
            if (indices == null)
                return Fail(MeshBufferImportStatus.InvalidInput, "indices buffer is null.");

            MeshBufferImportOptions opts = options ?? DefaultImportOptions;
            string? policyErr = ValidateImportOptions(opts);
            if (policyErr != null)
                return Fail(MeshBufferImportStatus.InvalidInput, policyErr);

            bool hasN = normals != null, hasU = uvs != null, hasC = colors != null, hasG = faceGroups != null;
            string? err = ValidateAttributeArrays(
                positions.Length, indices.Length,
                normals?.Length, uvs?.Length, colors?.Length, faceGroups?.Length,
                hasN, hasU, hasC, hasG);
            if (err != null)
                return Fail(MeshBufferImportStatus.InvalidInput, err);

            if (opts.RejectNonFinite && !IsFiniteVec3(opts.OriginOffset))
                return Fail(MeshBufferImportStatus.NonFiniteCoordinates, "OriginOffset contains non-finite coordinates.");

            int nv = positions.Length / 3;
            int rawNt = indices.Length / 3;
            if (nv == 0 && rawNt == 0) {
                var emptyComps = BuildComponents(hasN, hasC, hasU, hasG);
                return new MeshBufferImportResult(MeshBufferImportStatus.Empty, new DMesh3(emptyComps), string.Empty);
            }

            if (opts.RejectNonFinite) {
                string? nfErr = CheckFiniteDouble(positions, opts.OriginOffset, normals, uvs, colors);
                if (nfErr != null)
                    return Fail(MeshBufferImportStatus.NonFiniteCoordinates, nfErr);
            }

            return ImportCoreDoubleArray(
                positions, nv, indices, rawNt, opts,
                normals, uvs, colors, faceGroups,
                hasN, hasU, hasC, hasG);
        }

        /// <summary>
        /// Imports flat single-precision indexed triangle buffers into a <see cref="DMesh3"/>.
        /// Never throws on geometric or buffer defects; check <see cref="MeshBufferImportResult.Status"/>.
        /// </summary>
        public static MeshBufferImportResult FromIndexedTriangles(
            float[] positions,
            int[] indices,
            MeshBufferImportOptions? options = null,
            float[]? normals = null,
            float[]? uvs = null,
            float[]? colors = null,
            int[]? faceGroups = null)
        {
            if (positions == null)
                return Fail(MeshBufferImportStatus.InvalidInput, "positions buffer is null.");
            if (indices == null)
                return Fail(MeshBufferImportStatus.InvalidInput, "indices buffer is null.");

            MeshBufferImportOptions opts = options ?? DefaultImportOptions;
            string? policyErr = ValidateImportOptions(opts);
            if (policyErr != null)
                return Fail(MeshBufferImportStatus.InvalidInput, policyErr);

            bool hasN = normals != null, hasU = uvs != null, hasC = colors != null, hasG = faceGroups != null;
            string? err = ValidateAttributeArrays(
                positions.Length, indices.Length,
                normals?.Length, uvs?.Length, colors?.Length, faceGroups?.Length,
                hasN, hasU, hasC, hasG);
            if (err != null)
                return Fail(MeshBufferImportStatus.InvalidInput, err);

            if (opts.RejectNonFinite && !IsFiniteVec3(opts.OriginOffset))
                return Fail(MeshBufferImportStatus.NonFiniteCoordinates, "OriginOffset contains non-finite coordinates.");

            int nv = positions.Length / 3;
            int rawNt = indices.Length / 3;
            if (nv == 0 && rawNt == 0) {
                var emptyComps = BuildComponents(hasN, hasC, hasU, hasG);
                return new MeshBufferImportResult(MeshBufferImportStatus.Empty, new DMesh3(emptyComps), string.Empty);
            }

            if (opts.RejectNonFinite) {
                string? nfErr = CheckFiniteFloat(positions, opts.OriginOffset, normals, uvs, colors);
                if (nfErr != null)
                    return Fail(MeshBufferImportStatus.NonFiniteCoordinates, nfErr);
            }

            return ImportCoreFloatArray(
                positions, nv, indices, rawNt, opts,
                normals, uvs, colors, faceGroups,
                hasN, hasU, hasC, hasG);
        }

#if NET8_0_OR_GREATER
        /// <summary>
        /// Imports double-precision indexed triangle spans into a <see cref="DMesh3"/>.
        /// Never throws on geometric or buffer defects; check <see cref="MeshBufferImportResult.Status"/>.
        /// </summary>
        public static MeshBufferImportResult FromIndexedTriangles(
            ReadOnlySpan<double> positions,
            ReadOnlySpan<int> indices,
            MeshBufferImportOptions? options = null,
            ReadOnlySpan<float> normals = default,
            ReadOnlySpan<float> uvs = default,
            ReadOnlySpan<float> colors = default,
            ReadOnlySpan<int> faceGroups = default)
        {
            MeshBufferImportOptions opts = options ?? DefaultImportOptions;
            string? policyErr = ValidateImportOptions(opts);
            if (policyErr != null)
                return Fail(MeshBufferImportStatus.InvalidInput, policyErr);

            bool hasN = !normals.IsEmpty, hasU = !uvs.IsEmpty, hasC = !colors.IsEmpty, hasG = !faceGroups.IsEmpty;
            string? err = ValidateAttributeArrays(
                positions.Length, indices.Length,
                normals.Length, uvs.Length, colors.Length, faceGroups.Length,
                hasN, hasU, hasC, hasG);
            if (err != null)
                return Fail(MeshBufferImportStatus.InvalidInput, err);

            if (opts.RejectNonFinite && !IsFiniteVec3(opts.OriginOffset))
                return Fail(MeshBufferImportStatus.NonFiniteCoordinates, "OriginOffset contains non-finite coordinates.");

            int nv = positions.Length / 3;
            int rawNt = indices.Length / 3;
            if (nv == 0 && rawNt == 0)
                return new MeshBufferImportResult(MeshBufferImportStatus.Empty, new DMesh3(MeshComponents.None), string.Empty);

            if (opts.RejectNonFinite) {
                string? nfErr = CheckFiniteDoubleSpan(positions, opts.OriginOffset, normals, uvs, colors);
                if (nfErr != null)
                    return Fail(MeshBufferImportStatus.NonFiniteCoordinates, nfErr);
            }

            if (3L * rawNt > int.MaxValue)
                return Fail(MeshBufferImportStatus.InvalidInput, "Triangle count exceeds maximum buffer capacity.");

            if (!PrepareCleanTrianglesFromSpan(indices, nv, rawNt, opts, faceGroups, hasG,
                    out int[] tris, out int nt, out int skippedDegenerate,
                    out int[]? compactedGroups, out MeshBufferImportResult? failResult))
                return failResult!;

            double[] posDoubles = BuildDoublePositions(positions, nv, opts.OriginOffset);
            ReadOnlySpan<int> effectiveGroups = compactedGroups != null ? compactedGroups.AsSpan() : faceGroups;
            return BuildMeshFromCleanTrianglesSpan(
                posDoubles, nv, tris, nt, opts,
                normals, uvs, colors, effectiveGroups,
                hasN, hasU, hasC, hasG, skippedDegenerate);
        }

        /// <summary>
        /// Imports single-precision indexed triangle spans into a <see cref="DMesh3"/>.
        /// Never throws on geometric or buffer defects; check <see cref="MeshBufferImportResult.Status"/>.
        /// </summary>
        public static MeshBufferImportResult FromIndexedTriangles(
            ReadOnlySpan<float> positions,
            ReadOnlySpan<int> indices,
            MeshBufferImportOptions? options = null,
            ReadOnlySpan<float> normals = default,
            ReadOnlySpan<float> uvs = default,
            ReadOnlySpan<float> colors = default,
            ReadOnlySpan<int> faceGroups = default)
        {
            MeshBufferImportOptions opts = options ?? DefaultImportOptions;
            string? policyErr = ValidateImportOptions(opts);
            if (policyErr != null)
                return Fail(MeshBufferImportStatus.InvalidInput, policyErr);

            bool hasN = !normals.IsEmpty, hasU = !uvs.IsEmpty, hasC = !colors.IsEmpty, hasG = !faceGroups.IsEmpty;
            string? err = ValidateAttributeArrays(
                positions.Length, indices.Length,
                normals.Length, uvs.Length, colors.Length, faceGroups.Length,
                hasN, hasU, hasC, hasG);
            if (err != null)
                return Fail(MeshBufferImportStatus.InvalidInput, err);

            if (opts.RejectNonFinite && !IsFiniteVec3(opts.OriginOffset))
                return Fail(MeshBufferImportStatus.NonFiniteCoordinates, "OriginOffset contains non-finite coordinates.");

            int nv = positions.Length / 3;
            int rawNt = indices.Length / 3;
            if (nv == 0 && rawNt == 0)
                return new MeshBufferImportResult(MeshBufferImportStatus.Empty, new DMesh3(MeshComponents.None), string.Empty);

            if (opts.RejectNonFinite) {
                string? nfErr = CheckFiniteFloatSpan(positions, opts.OriginOffset, normals, uvs, colors);
                if (nfErr != null)
                    return Fail(MeshBufferImportStatus.NonFiniteCoordinates, nfErr);
            }

            if (3L * rawNt > int.MaxValue)
                return Fail(MeshBufferImportStatus.InvalidInput, "Triangle count exceeds maximum buffer capacity.");

            if (!PrepareCleanTrianglesFromSpan(indices, nv, rawNt, opts, faceGroups, hasG,
                    out int[] tris, out int nt, out int skippedDegenerate,
                    out int[]? compactedGroups, out MeshBufferImportResult? failResult))
                return failResult!;

            double[] posDoubles = BuildDoublePositionsFromFloat(positions, nv, opts.OriginOffset);
            ReadOnlySpan<int> effectiveGroups = compactedGroups != null ? compactedGroups.AsSpan() : faceGroups;
            return BuildMeshFromCleanTrianglesSpan(
                posDoubles, nv, tris, nt, opts,
                normals, uvs, colors, effectiveGroups,
                hasN, hasU, hasC, hasG, skippedDegenerate);
        }
#endif

        // ---------------- Export (array & list overloads) ----------------

        /// <summary>
        /// Exports a <see cref="DMesh3"/> into compact flat double-precision buffers.
        /// </summary>
        public static CompactMeshBuffersDouble ToCompactBuffersDouble(DMesh3 mesh, MeshBufferExportOptions? options = null)
        {
            if (mesh == null) throw new ArgumentNullException(nameof(mesh));
            MeshBufferExportOptions opts = options ?? DefaultExportOptions;
            return ExportCompactDouble(mesh, opts);
        }

        /// <summary>
        /// Exports a <see cref="DMesh3"/> into compact flat single-precision buffers.
        /// Note: coordinates exceeding <c>float.MaxValue</c> after subtracting <see cref="MeshBufferExportOptions.OriginOffset"/> will overflow to <c>±Infinity</c>.
        /// </summary>
        public static CompactMeshBuffersFloat ToCompactBuffersFloat(DMesh3 mesh, MeshBufferExportOptions? options = null)
        {
            if (mesh == null) throw new ArgumentNullException(nameof(mesh));
            MeshBufferExportOptions opts = options ?? DefaultExportOptions;
            return ExportCompactFloat(mesh, opts);
        }

        /// <summary>
        /// Splits a <see cref="DMesh3"/> by triangle group ID into independent compact double-precision surface buffers,
        /// ordered deterministically by ascending <see cref="SurfaceMeshBuffersDouble.GroupId"/>.
        /// If the mesh has no triangle groups, returns a single surface with <c>GroupId = 0</c> (or empty list if the mesh has 0 triangles).
        /// </summary>
        public static IReadOnlyList<SurfaceMeshBuffersDouble> ToSurfaceBuffersByGroupDouble(DMesh3 mesh, MeshBufferExportOptions? options = null)
        {
            if (mesh == null) throw new ArgumentNullException(nameof(mesh));
            MeshBufferExportOptions opts = options ?? DefaultExportOptions;
            return ExportSurfacesDouble(mesh, opts);
        }

        /// <summary>
        /// Splits a <see cref="DMesh3"/> by triangle group ID into independent compact single-precision surface buffers,
        /// ordered deterministically by ascending <see cref="SurfaceMeshBuffersFloat.GroupId"/>.
        /// If the mesh has no triangle groups, returns a single surface with <c>GroupId = 0</c> (or empty list if the mesh has 0 triangles).
        /// Note: coordinates exceeding <c>float.MaxValue</c> after subtracting <see cref="MeshBufferExportOptions.OriginOffset"/> will overflow to <c>±Infinity</c>.
        /// </summary>
        public static IReadOnlyList<SurfaceMeshBuffersFloat> ToSurfaceBuffersByGroupFloat(DMesh3 mesh, MeshBufferExportOptions? options = null)
        {
            if (mesh == null) throw new ArgumentNullException(nameof(mesh));
            MeshBufferExportOptions opts = options ?? DefaultExportOptions;
            return ExportSurfacesFloat(mesh, opts);
        }

        /// <summary>
        /// Exports a <see cref="DMesh3"/> as an unindexed double-precision triangle soup of length <c>9 * mesh.TriangleCount</c>.
        /// </summary>
        public static double[] ToTriangleSoupDouble(DMesh3 mesh, bool flipTriangleWinding = false, Vector3d originOffset = default)
        {
            if (mesh == null) throw new ArgumentNullException(nameof(mesh));
            int nt = mesh.TriangleCount;
            if (nt == 0)
                return Array.Empty<double>();
            if (9L * nt > int.MaxValue)
                throw new OverflowException("Triangle soup length exceeds Int32.MaxValue.");
            double[] soup = new double[9 * nt];
            WriteTriangleSoupDouble(mesh, soup, 0, flipTriangleWinding, originOffset);
            return soup;
        }

        /// <summary>
        /// Exports a <see cref="DMesh3"/> as an unindexed single-precision triangle soup of length <c>9 * mesh.TriangleCount</c>.
        /// Note: coordinates exceeding <c>float.MaxValue</c> after subtracting <paramref name="originOffset"/> will overflow to <c>±Infinity</c>.
        /// </summary>
        public static float[] ToTriangleSoupFloat(DMesh3 mesh, bool flipTriangleWinding = false, Vector3d originOffset = default)
        {
            if (mesh == null) throw new ArgumentNullException(nameof(mesh));
            int nt = mesh.TriangleCount;
            if (nt == 0)
                return Array.Empty<float>();
            if (9L * nt > int.MaxValue)
                throw new OverflowException("Triangle soup length exceeds Int32.MaxValue.");
            float[] soup = new float[9 * nt];
            WriteTriangleSoupFloat(mesh, soup, 0, flipTriangleWinding, originOffset);
            return soup;
        }

#if NET8_0_OR_GREATER
        /// <summary>
        /// Copies compact double-precision vertex positions and triangle indices directly into caller-provided spans.
        /// </summary>
        public static void CopyCompactBuffers(
            DMesh3 mesh,
            Span<double> positions,
            Span<int> indices,
            bool flipTriangleWinding = false,
            Vector3d originOffset = default)
        {
            if (mesh == null) throw new ArgumentNullException(nameof(mesh));
            int nv = mesh.VertexCount;
            int nt = mesh.TriangleCount;
            if (positions.Length < 3L * nv)
                throw new ArgumentException("positions span length must be at least 3 * mesh.VertexCount.", nameof(positions));
            if (indices.Length < 3L * nt)
                throw new ArgumentException("indices span length must be at least 3 * mesh.TriangleCount.", nameof(indices));

            if (nv == 0 && nt == 0)
                return;

            bool hasOffset = originOffset.x != 0.0 || originOffset.y != 0.0 || originOffset.z != 0.0;
            if (mesh.IsCompact) {
                CopyDVectorDouble(mesh.VerticesBuffer, nv * 3, positions, originOffset, hasOffset);
                CopyDVectorTriangles(mesh.TrianglesBuffer, nt, indices, flipTriangleWinding);
                return;
            }

            int maxVid = mesh.MaxVertexID;
            int[]? rented = maxVid > 0 ? ArrayPool<int>.Shared.Rent(maxVid) : null;
            try {
                int[] vMap = rented ?? Array.Empty<int>();
                int cv = 0;
                DVector<double> verts = mesh.VerticesBuffer;
                RefCountVector vref = mesh.VerticesRefCounts;
                for (int vid = 0; vid < maxVid; ++vid) {
                    if (!vref.isValidUnsafe(vid))
                        continue;
                    vMap[vid] = cv;
                    int si = 3 * vid;
                    int di = 3 * cv;
                    if (hasOffset) {
                        positions[di] = verts[si] - originOffset.x;
                        positions[di + 1] = verts[si + 1] - originOffset.y;
                        positions[di + 2] = verts[si + 2] - originOffset.z;
                    } else {
                        positions[di] = verts[si];
                        positions[di + 1] = verts[si + 1];
                        positions[di + 2] = verts[si + 2];
                    }
                    cv++;
                }

                int ct = 0;
                DVector<int> tris = mesh.TrianglesBuffer;
                RefCountVector tref = mesh.TrianglesRefCounts;
                int maxTid = mesh.MaxTriangleID;
                for (int tid = 0; tid < maxTid; ++tid) {
                    if (!tref.isValidUnsafe(tid))
                        continue;
                    int si = 3 * tid;
                    int di = 3 * ct;
                    indices[di] = vMap[tris[si]];
                    if (flipTriangleWinding) {
                        indices[di + 1] = vMap[tris[si + 2]];
                        indices[di + 2] = vMap[tris[si + 1]];
                    } else {
                        indices[di + 1] = vMap[tris[si + 1]];
                        indices[di + 2] = vMap[tris[si + 2]];
                    }
                    ct++;
                }
            } finally {
                if (rented != null)
                    ArrayPool<int>.Shared.Return(rented);
            }
        }

        /// <summary>
        /// Copies compact single-precision vertex positions and triangle indices directly into caller-provided spans.
        /// Note: coordinates exceeding <c>float.MaxValue</c> after subtracting <paramref name="originOffset"/> will overflow to <c>±Infinity</c>.
        /// </summary>
        public static void CopyCompactBuffers(
            DMesh3 mesh,
            Span<float> positions,
            Span<int> indices,
            bool flipTriangleWinding = false,
            Vector3d originOffset = default)
        {
            if (mesh == null) throw new ArgumentNullException(nameof(mesh));
            int nv = mesh.VertexCount;
            int nt = mesh.TriangleCount;
            if (positions.Length < 3L * nv)
                throw new ArgumentException("positions span length must be at least 3 * mesh.VertexCount.", nameof(positions));
            if (indices.Length < 3L * nt)
                throw new ArgumentException("indices span length must be at least 3 * mesh.TriangleCount.", nameof(indices));

            if (nv == 0 && nt == 0)
                return;

            bool hasOffset = originOffset.x != 0.0 || originOffset.y != 0.0 || originOffset.z != 0.0;
            if (mesh.IsCompact) {
                CopyDVectorFloat(mesh.VerticesBuffer, nv * 3, positions, originOffset, hasOffset);
                CopyDVectorTriangles(mesh.TrianglesBuffer, nt, indices, flipTriangleWinding);
                return;
            }

            int maxVid = mesh.MaxVertexID;
            int[]? rented = maxVid > 0 ? ArrayPool<int>.Shared.Rent(maxVid) : null;
            try {
                int[] vMap = rented ?? Array.Empty<int>();
                int cv = 0;
                DVector<double> verts = mesh.VerticesBuffer;
                RefCountVector vref = mesh.VerticesRefCounts;
                for (int vid = 0; vid < maxVid; ++vid) {
                    if (!vref.isValidUnsafe(vid))
                        continue;
                    vMap[vid] = cv;
                    int si = 3 * vid;
                    int di = 3 * cv;
                    if (hasOffset) {
                        positions[di] = (float)(verts[si] - originOffset.x);
                        positions[di + 1] = (float)(verts[si + 1] - originOffset.y);
                        positions[di + 2] = (float)(verts[si + 2] - originOffset.z);
                    } else {
                        positions[di] = (float)verts[si];
                        positions[di + 1] = (float)verts[si + 1];
                        positions[di + 2] = (float)verts[si + 2];
                    }
                    cv++;
                }

                int ct = 0;
                DVector<int> tris = mesh.TrianglesBuffer;
                RefCountVector tref = mesh.TrianglesRefCounts;
                int maxTid = mesh.MaxTriangleID;
                for (int tid = 0; tid < maxTid; ++tid) {
                    if (!tref.isValidUnsafe(tid))
                        continue;
                    int si = 3 * tid;
                    int di = 3 * ct;
                    indices[di] = vMap[tris[si]];
                    if (flipTriangleWinding) {
                        indices[di + 1] = vMap[tris[si + 2]];
                        indices[di + 2] = vMap[tris[si + 1]];
                    } else {
                        indices[di + 1] = vMap[tris[si + 1]];
                        indices[di + 2] = vMap[tris[si + 2]];
                    }
                    ct++;
                }
            } finally {
                if (rented != null)
                    ArrayPool<int>.Shared.Return(rented);
            }
        }

        /// <summary>
        /// Copies unindexed double-precision triangle soup (<c>9 * mesh.TriangleCount</c> doubles) directly into <paramref name="soup"/>.
        /// </summary>
        public static void CopyTriangleSoup(
            DMesh3 mesh,
            Span<double> soup,
            bool flipTriangleWinding = false,
            Vector3d originOffset = default)
        {
            if (mesh == null) throw new ArgumentNullException(nameof(mesh));
            int nt = mesh.TriangleCount;
            if (soup.Length < 9L * nt)
                throw new ArgumentException("soup span length must be at least 9 * mesh.TriangleCount.", nameof(soup));
            if (nt == 0)
                return;

            bool hasOffset = originOffset.x != 0.0 || originOffset.y != 0.0 || originOffset.z != 0.0;
            DVector<double> verts = mesh.VerticesBuffer;
            DVector<int> tris = mesh.TrianglesBuffer;
            RefCountVector tref = mesh.TrianglesRefCounts;
            int maxTid = mesh.MaxTriangleID;
            int di = 0;
            int c1Offset = flipTriangleWinding ? 2 : 1;
            int c2Offset = flipTriangleWinding ? 1 : 2;
            for (int tid = 0; tid < maxTid; ++tid) {
                if (!tref.isValidUnsafe(tid))
                    continue;
                int ti = 3 * tid;
                int a = 3 * tris[ti];
                int b = 3 * tris[ti + c1Offset];
                int c = 3 * tris[ti + c2Offset];
                if (hasOffset) {
                    soup[di] = verts[a] - originOffset.x;
                    soup[di + 1] = verts[a + 1] - originOffset.y;
                    soup[di + 2] = verts[a + 2] - originOffset.z;
                    soup[di + 3] = verts[b] - originOffset.x;
                    soup[di + 4] = verts[b + 1] - originOffset.y;
                    soup[di + 5] = verts[b + 2] - originOffset.z;
                    soup[di + 6] = verts[c] - originOffset.x;
                    soup[di + 7] = verts[c + 1] - originOffset.y;
                    soup[di + 8] = verts[c + 2] - originOffset.z;
                } else {
                    soup[di] = verts[a];
                    soup[di + 1] = verts[a + 1];
                    soup[di + 2] = verts[a + 2];
                    soup[di + 3] = verts[b];
                    soup[di + 4] = verts[b + 1];
                    soup[di + 5] = verts[b + 2];
                    soup[di + 6] = verts[c];
                    soup[di + 7] = verts[c + 1];
                    soup[di + 8] = verts[c + 2];
                }
                di += 9;
            }
        }

        /// <summary>
        /// Copies unindexed single-precision triangle soup (<c>9 * mesh.TriangleCount</c> floats) directly into <paramref name="soup"/>.
        /// Note: coordinates exceeding <c>float.MaxValue</c> after subtracting <paramref name="originOffset"/> will overflow to <c>±Infinity</c>.
        /// </summary>
        public static void CopyTriangleSoup(
            DMesh3 mesh,
            Span<float> soup,
            bool flipTriangleWinding = false,
            Vector3d originOffset = default)
        {
            if (mesh == null) throw new ArgumentNullException(nameof(mesh));
            int nt = mesh.TriangleCount;
            if (soup.Length < 9L * nt)
                throw new ArgumentException("soup span length must be at least 9 * mesh.TriangleCount.", nameof(soup));
            if (nt == 0)
                return;

            bool hasOffset = originOffset.x != 0.0 || originOffset.y != 0.0 || originOffset.z != 0.0;
            DVector<double> verts = mesh.VerticesBuffer;
            DVector<int> tris = mesh.TrianglesBuffer;
            RefCountVector tref = mesh.TrianglesRefCounts;
            int maxTid = mesh.MaxTriangleID;
            int di = 0;
            int c1Offset = flipTriangleWinding ? 2 : 1;
            int c2Offset = flipTriangleWinding ? 1 : 2;
            for (int tid = 0; tid < maxTid; ++tid) {
                if (!tref.isValidUnsafe(tid))
                    continue;
                int ti = 3 * tid;
                int a = 3 * tris[ti];
                int b = 3 * tris[ti + c1Offset];
                int c = 3 * tris[ti + c2Offset];
                if (hasOffset) {
                    soup[di] = (float)(verts[a] - originOffset.x);
                    soup[di + 1] = (float)(verts[a + 1] - originOffset.y);
                    soup[di + 2] = (float)(verts[a + 2] - originOffset.z);
                    soup[di + 3] = (float)(verts[b] - originOffset.x);
                    soup[di + 4] = (float)(verts[b + 1] - originOffset.y);
                    soup[di + 5] = (float)(verts[b + 2] - originOffset.z);
                    soup[di + 6] = (float)(verts[c] - originOffset.x);
                    soup[di + 7] = (float)(verts[c + 1] - originOffset.y);
                    soup[di + 8] = (float)(verts[c + 2] - originOffset.z);
                } else {
                    soup[di] = (float)verts[a];
                    soup[di + 1] = (float)verts[a + 1];
                    soup[di + 2] = (float)verts[a + 2];
                    soup[di + 3] = (float)verts[b];
                    soup[di + 4] = (float)verts[b + 1];
                    soup[di + 5] = (float)verts[b + 2];
                    soup[di + 6] = (float)verts[c];
                    soup[di + 7] = (float)verts[c + 1];
                    soup[di + 8] = (float)verts[c + 2];
                }
                di += 9;
            }
        }

        static void CopyDVectorDouble(DVector<double> verts, int count, Span<double> dst, Vector3d offset, bool hasOffset)
        {
            int blockSize = verts.BlockCount;
            int done = 0;
            if (!hasOffset) {
                for (int b = 0; done < count; ++b) {
                    int n = Math.Min(blockSize, count - done);
                    verts.RawBlock(b).AsSpan(0, n).CopyTo(dst.Slice(done, n));
                    done += n;
                }
                return;
            }
            double ox = offset.x, oy = offset.y, oz = offset.z;
            for (int b = 0; done < count; ++b) {
                int n = Math.Min(blockSize, count - done);
                double[] block = verts.RawBlock(b);
                int k = 0;
                int phase = done % 3;
                if (phase == 1) {
                    if (k < n) dst[done + k] = block[k++] - oy;
                    if (k < n) dst[done + k] = block[k++] - oz;
                } else if (phase == 2) {
                    if (k < n) dst[done + k] = block[k++] - oz;
                }
                while (k + 3 <= n) {
                    dst[done + k] = block[k] - ox;
                    dst[done + k + 1] = block[k + 1] - oy;
                    dst[done + k + 2] = block[k + 2] - oz;
                    k += 3;
                }
                if (k < n) {
                    dst[done + k] = block[k++] - ox;
                    if (k < n) dst[done + k] = block[k++] - oy;
                }
                done += n;
            }
        }

        static void CopyDVectorFloat(DVector<double> verts, int count, Span<float> dst, Vector3d offset, bool hasOffset)
        {
            int blockSize = verts.BlockCount;
            int done = 0;
            if (!hasOffset) {
                for (int b = 0; done < count; ++b) {
                    int n = Math.Min(blockSize, count - done);
                    double[] block = verts.RawBlock(b);
                    for (int k = 0; k < n; ++k)
                        dst[done + k] = (float)block[k];
                    done += n;
                }
                return;
            }
            double ox = offset.x, oy = offset.y, oz = offset.z;
            for (int b = 0; done < count; ++b) {
                int n = Math.Min(blockSize, count - done);
                double[] block = verts.RawBlock(b);
                int k = 0;
                int phase = done % 3;
                if (phase == 1) {
                    if (k < n) dst[done + k] = (float)(block[k++] - oy);
                    if (k < n) dst[done + k] = (float)(block[k++] - oz);
                } else if (phase == 2) {
                    if (k < n) dst[done + k] = (float)(block[k++] - oz);
                }
                while (k + 3 <= n) {
                    dst[done + k] = (float)(block[k] - ox);
                    dst[done + k + 1] = (float)(block[k + 1] - oy);
                    dst[done + k + 2] = (float)(block[k + 2] - oz);
                    k += 3;
                }
                if (k < n) {
                    dst[done + k] = (float)(block[k++] - ox);
                    if (k < n) dst[done + k] = (float)(block[k++] - oy);
                }
                done += n;
            }
        }

        static void CopyDVectorTriangles(DVector<int> tris, int nt, Span<int> dst, bool flip)
        {
            int count = nt * 3;
            int blockSize = tris.BlockCount;
            int done = 0;
            if (!flip) {
                for (int b = 0; done < count; ++b) {
                    int n = Math.Min(blockSize, count - done);
                    tris.RawBlock(b).AsSpan(0, n).CopyTo(dst.Slice(done, n));
                    done += n;
                }
                return;
            }

            // Note: DVector block size (2048) is not divisible by 3, so index directly when flipping.
            for (int t = 0; t < nt; ++t) {
                int si = 3 * t;
                dst[si] = tris[si];
                dst[si + 1] = tris[si + 2];
                dst[si + 2] = tris[si + 1];
            }
        }
#endif

        // ---------------- Internal import helpers ----------------

        static MeshBufferImportResult Fail(MeshBufferImportStatus status, string error)
        {
            return new MeshBufferImportResult(status, null, error);
        }

        static MeshComponents BuildComponents(bool hasN, bool hasC, bool hasU, bool hasG)
        {
            MeshComponents c = MeshComponents.None;
            if (hasN) c |= MeshComponents.VertexNormals;
            if (hasC) c |= MeshComponents.VertexColors;
            if (hasU) c |= MeshComponents.VertexUVs;
            if (hasG) c |= MeshComponents.FaceGroups;
            return c;
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static bool IsFinite(double v) => !double.IsNaN(v) && !double.IsInfinity(v);

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static bool IsFinite(float v) => !float.IsNaN(v) && !float.IsInfinity(v);

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static bool IsFiniteVec3(Vector3d v) => IsFinite(v.x) && IsFinite(v.y) && IsFinite(v.z);

        static string? ValidateImportOptions(MeshBufferImportOptions opts)
        {
            if (opts.NonManifoldPolicy != NonManifoldPolicy.Refuse &&
                opts.NonManifoldPolicy != NonManifoldPolicy.SplitVertices &&
                opts.NonManifoldPolicy != NonManifoldPolicy.SkipTriangles)
                return "Unsupported NonManifoldPolicy value: " + opts.NonManifoldPolicy + ".";
            return null;
        }

        static string? ValidateAttributeArrays(
            int posLen, int idxLen,
            int? nLen, int? uLen, int? cLen, int? gLen,
            bool hasN, bool hasU, bool hasC, bool hasG)
        {
            if (posLen % 3 != 0)
                return "positions length (" + posLen + ") must be a multiple of 3.";
            if (idxLen % 3 != 0)
                return "indices length (" + idxLen + ") must be a multiple of 3.";

            int nv = posLen / 3;
            int nt = idxLen / 3;
            if (hasN && nLen != posLen)
                return "normals length (" + nLen + ") must equal positions length (" + posLen + ").";
            if (hasU && uLen != 2 * nv)
                return "uvs length (" + uLen + ") must equal 2 * vertexCount (" + (2 * nv) + ").";
            if (hasC && cLen != posLen)
                return "colors length (" + cLen + ") must equal positions length (" + posLen + ").";
            if (hasG && gLen != nt)
                return "faceGroups length (" + gLen + ") must equal triangleCount (" + nt + ").";

            return null;
        }

        static string? CheckFiniteDouble(double[] positions, Vector3d offset, float[]? normals, float[]? uvs, float[]? colors)
        {
            if (!IsFinite(offset.x) || !IsFinite(offset.y) || !IsFinite(offset.z))
                return "OriginOffset contains non-finite coordinates.";
            bool hasOffset = offset.x != 0.0 || offset.y != 0.0 || offset.z != 0.0;
            for (int i = 0; i < positions.Length; i += 3) {
                double x = positions[i], y = positions[i + 1], z = positions[i + 2];
                if (!IsFinite(x) || !IsFinite(y) || !IsFinite(z))
                    return "Non-finite position at vertex " + (i / 3) + ".";
                if (hasOffset && (!IsFinite(x + offset.x) || !IsFinite(y + offset.y) || !IsFinite(z + offset.z)))
                    return "Shifted position overflows to non-finite at vertex " + (i / 3) + ".";
            }
            return CheckFiniteOptionalAttributes(normals, uvs, colors);
        }

        static string? CheckFiniteFloat(float[] positions, Vector3d offset, float[]? normals, float[]? uvs, float[]? colors)
        {
            if (!IsFinite(offset.x) || !IsFinite(offset.y) || !IsFinite(offset.z))
                return "OriginOffset contains non-finite coordinates.";
            bool hasOffset = offset.x != 0.0 || offset.y != 0.0 || offset.z != 0.0;
            for (int i = 0; i < positions.Length; i += 3) {
                float x = positions[i], y = positions[i + 1], z = positions[i + 2];
                if (!IsFinite(x) || !IsFinite(y) || !IsFinite(z))
                    return "Non-finite position at vertex " + (i / 3) + ".";
                if (hasOffset && (!IsFinite(x + offset.x) || !IsFinite(y + offset.y) || !IsFinite(z + offset.z)))
                    return "Shifted position overflows to non-finite at vertex " + (i / 3) + ".";
            }
            return CheckFiniteOptionalAttributes(normals, uvs, colors);
        }

        static string? CheckFiniteOptionalAttributes(float[]? normals, float[]? uvs, float[]? colors)
        {
            if (normals != null) {
                for (int i = 0; i < normals.Length; ++i)
                    if (!IsFinite(normals[i]))
                        return "Non-finite normal at float index " + i + ".";
            }
            if (uvs != null) {
                for (int i = 0; i < uvs.Length; ++i)
                    if (!IsFinite(uvs[i]))
                        return "Non-finite UV at float index " + i + ".";
            }
            if (colors != null) {
                for (int i = 0; i < colors.Length; ++i)
                    if (!IsFinite(colors[i]))
                        return "Non-finite color at float index " + i + ".";
            }
            return null;
        }

#if NET8_0_OR_GREATER
        static string? CheckFiniteDoubleSpan(ReadOnlySpan<double> positions, Vector3d offset, ReadOnlySpan<float> normals, ReadOnlySpan<float> uvs, ReadOnlySpan<float> colors)
        {
            if (!IsFinite(offset.x) || !IsFinite(offset.y) || !IsFinite(offset.z))
                return "OriginOffset contains non-finite coordinates.";
            bool hasOffset = offset.x != 0.0 || offset.y != 0.0 || offset.z != 0.0;
            for (int i = 0; i < positions.Length; i += 3) {
                double x = positions[i], y = positions[i + 1], z = positions[i + 2];
                if (!IsFinite(x) || !IsFinite(y) || !IsFinite(z))
                    return "Non-finite position at vertex " + (i / 3) + ".";
                if (hasOffset && (!IsFinite(x + offset.x) || !IsFinite(y + offset.y) || !IsFinite(z + offset.z)))
                    return "Shifted position overflows to non-finite at vertex " + (i / 3) + ".";
            }
            return CheckFiniteOptionalAttributeSpans(normals, uvs, colors);
        }

        static string? CheckFiniteFloatSpan(ReadOnlySpan<float> positions, Vector3d offset, ReadOnlySpan<float> normals, ReadOnlySpan<float> uvs, ReadOnlySpan<float> colors)
        {
            if (!IsFinite(offset.x) || !IsFinite(offset.y) || !IsFinite(offset.z))
                return "OriginOffset contains non-finite coordinates.";
            bool hasOffset = offset.x != 0.0 || offset.y != 0.0 || offset.z != 0.0;
            for (int i = 0; i < positions.Length; i += 3) {
                float x = positions[i], y = positions[i + 1], z = positions[i + 2];
                if (!IsFinite(x) || !IsFinite(y) || !IsFinite(z))
                    return "Non-finite position at vertex " + (i / 3) + ".";
                if (hasOffset && (!IsFinite(x + offset.x) || !IsFinite(y + offset.y) || !IsFinite(z + offset.z)))
                    return "Shifted position overflows to non-finite at vertex " + (i / 3) + ".";
            }
            return CheckFiniteOptionalAttributeSpans(normals, uvs, colors);
        }

        static string? CheckFiniteOptionalAttributeSpans(ReadOnlySpan<float> normals, ReadOnlySpan<float> uvs, ReadOnlySpan<float> colors)
        {
            for (int i = 0; i < normals.Length; ++i)
                if (!IsFinite(normals[i]))
                    return "Non-finite normal at float index " + i + ".";
            for (int i = 0; i < uvs.Length; ++i)
                if (!IsFinite(uvs[i]))
                    return "Non-finite UV at float index " + i + ".";
            for (int i = 0; i < colors.Length; ++i)
                if (!IsFinite(colors[i]))
                    return "Non-finite color at float index " + i + ".";
            return null;
        }

        static double[] BuildDoublePositions(ReadOnlySpan<double> positions, int nv, Vector3d offset)
        {
            double[] dst = new double[3 * nv];
            if (offset.x == 0.0 && offset.y == 0.0 && offset.z == 0.0) {
                positions.CopyTo(dst);
                return dst;
            }
            for (int i = 0; i < 3 * nv; i += 3) {
                dst[i] = positions[i] + offset.x;
                dst[i + 1] = positions[i + 1] + offset.y;
                dst[i + 2] = positions[i + 2] + offset.z;
            }
            return dst;
        }

        static double[] BuildDoublePositionsFromFloat(ReadOnlySpan<float> positions, int nv, Vector3d offset)
        {
            double[] dst = new double[3 * nv];
            if (offset.x == 0.0 && offset.y == 0.0 && offset.z == 0.0) {
                for (int i = 0; i < 3 * nv; ++i)
                    dst[i] = positions[i];
                return dst;
            }
            for (int i = 0; i < 3 * nv; i += 3) {
                dst[i] = positions[i] + offset.x;
                dst[i + 1] = positions[i + 1] + offset.y;
                dst[i + 2] = positions[i + 2] + offset.z;
            }
            return dst;
        }
#endif

        static MeshBufferImportResult ImportCoreDoubleArray(
            double[] positions, int nv, int[] indices, int rawNt,
            MeshBufferImportOptions opts,
            float[]? normals, float[]? uvs, float[]? colors, int[]? faceGroups,
            bool hasN, bool hasU, bool hasC, bool hasG)
        {
            if (3L * nv > int.MaxValue || 3L * rawNt > int.MaxValue)
                return Fail(MeshBufferImportStatus.InvalidInput, "Mesh buffer exceeds maximum vertex or triangle capacity.");

            Vector3d offset = opts.OriginOffset;
            bool hasOffset = offset.x != 0.0 || offset.y != 0.0 || offset.z != 0.0;
            double[] posDoubles;
            if (!hasOffset) {
                posDoubles = positions;
            } else {
                posDoubles = new double[3 * nv];
                for (int i = 0; i < 3 * nv; i += 3) {
                    posDoubles[i] = positions[i] + offset.x;
                    posDoubles[i + 1] = positions[i + 1] + offset.y;
                    posDoubles[i + 2] = positions[i + 2] + offset.z;
                }
            }

            if (!PrepareCleanTrianglesArray(indices, nv, rawNt, opts, faceGroups, hasG,
                    out int[] tris, out int nt, out int skippedDegenerate,
                    out int[]? effectiveGroups, out MeshBufferImportResult? failResult))
                return failResult!;

#if NET8_0_OR_GREATER
            return BuildMeshFromCleanTrianglesSpan(
                posDoubles, nv, tris, nt, opts,
                hasN ? normals.AsSpan() : default,
                hasU ? uvs.AsSpan() : default,
                hasC ? colors.AsSpan() : default,
                hasG ? effectiveGroups.AsSpan() : default,
                hasN, hasU, hasC, hasG, skippedDegenerate);
#else
            return BuildMeshFromCleanTrianglesArray(
                posDoubles, nv, tris, nt, opts,
                normals, uvs, colors, effectiveGroups,
                hasN, hasU, hasC, hasG, skippedDegenerate);
#endif
        }

        static MeshBufferImportResult ImportCoreFloatArray(
            float[] positions, int nv, int[] indices, int rawNt,
            MeshBufferImportOptions opts,
            float[]? normals, float[]? uvs, float[]? colors, int[]? faceGroups,
            bool hasN, bool hasU, bool hasC, bool hasG)
        {
            if (3L * nv > int.MaxValue || 3L * rawNt > int.MaxValue)
                return Fail(MeshBufferImportStatus.InvalidInput, "Mesh buffer exceeds maximum vertex or triangle capacity.");

            Vector3d offset = opts.OriginOffset;
            bool hasOffset = offset.x != 0.0 || offset.y != 0.0 || offset.z != 0.0;
            double[] posDoubles = new double[3 * nv];
            if (!hasOffset) {
                for (int i = 0; i < 3 * nv; ++i)
                    posDoubles[i] = positions[i];
            } else {
                for (int i = 0; i < 3 * nv; i += 3) {
                    posDoubles[i] = positions[i] + offset.x;
                    posDoubles[i + 1] = positions[i + 1] + offset.y;
                    posDoubles[i + 2] = positions[i + 2] + offset.z;
                }
            }

            if (!PrepareCleanTrianglesArray(indices, nv, rawNt, opts, faceGroups, hasG,
                    out int[] tris, out int nt, out int skippedDegenerate,
                    out int[]? effectiveGroups, out MeshBufferImportResult? failResult))
                return failResult!;

#if NET8_0_OR_GREATER
            return BuildMeshFromCleanTrianglesSpan(
                posDoubles, nv, tris, nt, opts,
                hasN ? normals.AsSpan() : default,
                hasU ? uvs.AsSpan() : default,
                hasC ? colors.AsSpan() : default,
                hasG ? effectiveGroups.AsSpan() : default,
                hasN, hasU, hasC, hasG, skippedDegenerate);
#else
            return BuildMeshFromCleanTrianglesArray(
                posDoubles, nv, tris, nt, opts,
                normals, uvs, colors, effectiveGroups,
                hasN, hasU, hasC, hasG, skippedDegenerate);
#endif
        }

        static bool PrepareCleanTrianglesArray(
            int[] rawIndices, int nv, int rawNt,
            MeshBufferImportOptions opts, int[]? faceGroups, bool hasG,
            out int[] tris, out int nt, out int skippedDegenerate,
            out int[]? effectiveGroups, out MeshBufferImportResult? failResult)
        {
            skippedDegenerate = 0;
            effectiveGroups = faceGroups;
            failResult = null;

            bool anyDegenerate = false;
            for (int t = 0; t < rawNt; ++t) {
                int i = 3 * t;
                int a = rawIndices[i], b = rawIndices[i + 1], c = rawIndices[i + 2];
                if ((uint)a >= (uint)nv || (uint)b >= (uint)nv || (uint)c >= (uint)nv) {
                    failResult = Fail(MeshBufferImportStatus.IndexOutOfRange, "Triangle " + t + " references out-of-range vertex index (" + a + ", " + b + ", " + c + ") for vertexCount=" + nv + ".");
                    tris = Array.Empty<int>();
                    nt = 0;
                    return false;
                }
                if (a == b || b == c || c == a) {
                    if (!opts.SkipDegenerateTriangles) {
                        failResult = Fail(MeshBufferImportStatus.InvalidInput, "Degenerate triangle at index " + t + " with repeated vertices (" + a + ", " + b + ", " + c + ").");
                        tris = Array.Empty<int>();
                        nt = 0;
                        return false;
                    }
                    anyDegenerate = true;
                    skippedDegenerate++;
                }
            }

            if (!anyDegenerate && !opts.FlipTriangleWinding) {
                tris = rawIndices;
                nt = rawNt;
            } else {
                nt = rawNt - skippedDegenerate;
                tris = nt == 0 ? Array.Empty<int>() : new int[3 * nt];
                int[]? compactedGroups = (hasG && faceGroups != null && anyDegenerate) ? (nt == 0 ? Array.Empty<int>() : new int[nt]) : null;
                int dst = 0;
                bool flip = opts.FlipTriangleWinding;
                for (int t = 0; t < rawNt; ++t) {
                    int si = 3 * t;
                    int a = rawIndices[si], b = rawIndices[si + 1], c = rawIndices[si + 2];
                    if (a == b || b == c || c == a)
                        continue;
                    int di = 3 * dst;
                    tris[di] = a;
                    tris[di + 1] = flip ? c : b;
                    tris[di + 2] = flip ? b : c;
                    if (compactedGroups != null && faceGroups != null)
                        compactedGroups[dst] = faceGroups[t];
                    dst++;
                }
                if (compactedGroups != null)
                    effectiveGroups = compactedGroups;
            }

            return true;
        }

#if NET8_0_OR_GREATER
        static bool PrepareCleanTrianglesFromSpan(
            ReadOnlySpan<int> rawIndices, int nv, int rawNt,
            MeshBufferImportOptions opts, ReadOnlySpan<int> faceGroups, bool hasG,
            out int[] tris, out int nt, out int skippedDegenerate,
            out int[]? compactedGroups, out MeshBufferImportResult? failResult)
        {
            skippedDegenerate = 0;
            compactedGroups = null;
            failResult = null;

            bool anyDegenerate = false;
            for (int t = 0; t < rawNt; ++t) {
                int i = 3 * t;
                int a = rawIndices[i], b = rawIndices[i + 1], c = rawIndices[i + 2];
                if ((uint)a >= (uint)nv || (uint)b >= (uint)nv || (uint)c >= (uint)nv) {
                    failResult = Fail(MeshBufferImportStatus.IndexOutOfRange, "Triangle " + t + " references out-of-range vertex index (" + a + ", " + b + ", " + c + ") for vertexCount=" + nv + ".");
                    tris = Array.Empty<int>();
                    nt = 0;
                    return false;
                }
                if (a == b || b == c || c == a) {
                    if (!opts.SkipDegenerateTriangles) {
                        failResult = Fail(MeshBufferImportStatus.InvalidInput, "Degenerate triangle at index " + t + " with repeated vertices (" + a + ", " + b + ", " + c + ").");
                        tris = Array.Empty<int>();
                        nt = 0;
                        return false;
                    }
                    anyDegenerate = true;
                    skippedDegenerate++;
                }
            }

            nt = rawNt - skippedDegenerate;
            if (nt == 0) {
                tris = Array.Empty<int>();
                if (hasG)
                    compactedGroups = Array.Empty<int>();
                return true;
            }

            tris = new int[3 * nt];
            if (!anyDegenerate && !opts.FlipTriangleWinding) {
                rawIndices.CopyTo(tris);
            } else {
                if (hasG && anyDegenerate)
                    compactedGroups = new int[nt];
                int dst = 0;
                bool flip = opts.FlipTriangleWinding;
                for (int t = 0; t < rawNt; ++t) {
                    int si = 3 * t;
                    int a = rawIndices[si], b = rawIndices[si + 1], c = rawIndices[si + 2];
                    if (a == b || b == c || c == a)
                        continue;
                    int di = 3 * dst;
                    tris[di] = a;
                    tris[di + 1] = flip ? c : b;
                    tris[di + 2] = flip ? b : c;
                    if (compactedGroups != null)
                        compactedGroups[dst] = faceGroups[t];
                    dst++;
                }
            }

            return true;
        }

        static MeshBufferImportResult BuildMeshFromCleanTrianglesSpan(
            double[] posDoubles, int nv, int[] tris, int nt,
            MeshBufferImportOptions opts,
            ReadOnlySpan<float> normals, ReadOnlySpan<float> uvs, ReadOnlySpan<float> colors, ReadOnlySpan<int> groups,
            bool hasN, bool hasU, bool hasC, bool hasG,
            int skippedDegenerate)
        {
            if (nt == 0) {
                DMesh3 emptyTriMesh = DMesh3.FromEdgeStructure(
                    posDoubles, Array.Empty<int>(), Array.Empty<int>(), Array.Empty<int>(),
                    new int[nv + 1], Array.Empty<int>());
                AttachAttributeSpans(emptyTriMesh, nv, 0, normals, uvs, colors, groups, hasN, hasU, hasC, hasG);
                return new MeshBufferImportResult(
                    MeshBufferImportStatus.Success, emptyTriMesh, string.Empty,
                    0, skippedDegenerate, 0, 0);
            }

            if (3L * nt > int.MaxValue)
                return Fail(MeshBufferImportStatus.InvalidInput, "Triangle count exceeds maximum buffer capacity.");

            int slots = 3 * nt;
            int[]? corners = null;
            int[]? head = null;
            int[]? otherV = null;
            int[]? halfSlot = null;
            int[]? partner = null;
            long[]? sortKeys = null;
            int[]? triEdges = null;
            int[]? begin = null;
            int[]? vertexEdges = null;

            MeshBufferImportResult? fastResult = null;
            bool valenceRefuse = false;
            bool highValence = false;
            bool hasNonManifold = false;
            bool edgeOverflow = false;

            try {
                corners = ArrayPool<int>.Shared.Rent(nv);
                head = ArrayPool<int>.Shared.Rent(nv + 1);
                Array.Clear(corners, 0, nv);
                Array.Clear(head, 0, nv + 1);

                for (int t = 0; t < nt; ++t) {
                    int s = 3 * t;
                    int a = tris[s], b = tris[s + 1], c = tris[s + 2];
                    corners[a]++;
                    corners[b]++;
                    corners[c]++;
                    head[(a < b ? a : b) + 1]++;
                    head[(b < c ? b : c) + 1]++;
                    head[(c < a ? c : a) + 1]++;
                }

                for (int v = 0; v < nv; ++v) {
                    if (corners[v] > MaxDMesh3VertexValence) {
                        highValence = true;
                        break;
                    }
                    head[v + 1] += head[v];
                }

                if (highValence) {
                    if (!opts.SplitHighValenceVertices && opts.NonManifoldPolicy == NonManifoldPolicy.Refuse)
                        valenceRefuse = true;
                } else {
                    Array.Clear(corners, 0, nv);
                    otherV = ArrayPool<int>.Shared.Rent(slots);
                    halfSlot = ArrayPool<int>.Shared.Rent(slots);
                    partner = ArrayPool<int>.Shared.Rent(slots);

                    for (int t = 0; t < nt; ++t) {
                        int s = 3 * t;
                        int a = tris[s], b = tris[s + 1], c = tris[s + 2];
                        int u0 = a < b ? a : b, w0 = a < b ? b : a;
                        int p0 = head[u0] + corners[u0]++;
                        otherV[p0] = w0;
                        halfSlot[p0] = s;

                        int u1 = b < c ? b : c, w1 = b < c ? c : b;
                        int p1 = head[u1] + corners[u1]++;
                        otherV[p1] = w1;
                        halfSlot[p1] = s + 1;

                        int u2 = c < a ? c : a, w2 = c < a ? a : c;
                        int p2 = head[u2] + corners[u2]++;
                        otherV[p2] = w2;
                        halfSlot[p2] = s + 2;
                    }

                    int ne = 0;
                    for (int u = 0; u < nv; ++u) {
                        int start = head[u], end = head[u + 1];
                        int len = end - start;
                        if (len == 0)
                            continue;
                        if (len <= 32) {
                            for (int i = start + 1; i < end; ++i) {
                                int ov = otherV[i];
                                int hs = halfSlot[i];
                                int j = i - 1;
                                while (j >= start && (otherV[j] > ov || (otherV[j] == ov && halfSlot[j] > hs))) {
                                    otherV[j + 1] = otherV[j];
                                    halfSlot[j + 1] = halfSlot[j];
                                    j--;
                                }
                                otherV[j + 1] = ov;
                                halfSlot[j + 1] = hs;
                            }
                        } else {
                            if (sortKeys == null || sortKeys.Length < len) {
                                if (sortKeys != null)
                                    ArrayPool<long>.Shared.Return(sortKeys);
                                sortKeys = ArrayPool<long>.Shared.Rent(len);
                            }
                            for (int i = 0; i < len; ++i) {
                                int p = start + i;
                                sortKeys[i] = ((long)(uint)otherV[p] << 32) | (uint)halfSlot[p];
                            }
                            Array.Sort(sortKeys, 0, len);
                            for (int i = 0; i < len; ++i) {
                                int p = start + i;
                                long k = sortKeys[i];
                                otherV[p] = (int)(k >> 32);
                                halfSlot[p] = (int)(uint)k;
                            }
                        }

                        int g0 = start;
                        while (g0 < end) {
                            int w = otherV[g0];
                            int g1 = g0 + 1;
                            while (g1 < end && otherV[g1] == w) g1++;
                            if (g1 - g0 > 2) {
                                hasNonManifold = true;
                                break;
                            }
                            if (g1 - g0 == 1) {
                                partner[halfSlot[g0]] = -1;
                            } else {
                                int s1 = halfSlot[g0], s2 = halfSlot[g0 + 1];
                                if ((tris[s1] == u) == (tris[s2] == u)) {
                                    hasNonManifold = true;
                                    break;
                                }
                                partner[s1] = s2;
                                partner[s2] = -2;
                            }
                            ne++;
                            g0 = g1;
                        }
                        if (hasNonManifold)
                            break;
                    }

                    if (!hasNonManifold) {
                        if (4L * ne > int.MaxValue || 2L * ne > int.MaxValue) {
                            edgeOverflow = true;
                        } else {
                            int[] edges = new int[4 * ne];
                            triEdges = ArrayPool<int>.Shared.Rent(slots);
                            begin = ArrayPool<int>.Shared.Rent(nv + 1);
                            Array.Clear(begin, 0, nv + 1);

                            // Number undirected edges in first-corner (triangle, corner) order
                            // matching serial DMesh3.AppendTriangle.
                            int e = 0;
                            for (int s = 0; s < slots; ++s) {
                                int p = partner[s];
                                if (p == -2)
                                    continue;
                                int t1 = s / 3;
                                int nextS = (s - 3 * t1 == 2) ? s - 2 : s + 1;
                                int a = tris[s], b = tris[nextS];
                                int u = a < b ? a : b;
                                int w = a < b ? b : a;
                                edges[4 * e] = u;
                                edges[4 * e + 1] = w;
                                edges[4 * e + 2] = t1;
                                triEdges[s] = e;
                                if (p < 0) {
                                    edges[4 * e + 3] = DMesh3.InvalidID;
                                } else {
                                    edges[4 * e + 3] = p / 3;
                                    triEdges[p] = e;
                                }
                                begin[u + 1]++;
                                begin[w + 1]++;
                                e++;
                            }

                            for (int v = 0; v < nv; ++v)
                                begin[v + 1] += begin[v];
                            Array.Clear(corners, 0, nv);
                            vertexEdges = ArrayPool<int>.Shared.Rent(2 * ne);
                            for (int ei = 0; ei < ne; ++ei) {
                                int u = edges[4 * ei], w = edges[4 * ei + 1];
                                vertexEdges[begin[u] + corners[u]++] = ei;
                                vertexEdges[begin[w] + corners[w]++] = ei;
                            }

                            DMesh3? mesh = DMesh3.FromEdgeStructure(posDoubles, tris, edges, triEdges, begin, vertexEdges);
                            if (mesh != null) {
                                AttachAttributeSpans(mesh, nv, nt, normals, uvs, colors, groups, hasN, hasU, hasC, hasG);
                                fastResult = new MeshBufferImportResult(
                                    MeshBufferImportStatus.Success, mesh, string.Empty,
                                    0, skippedDegenerate, 0, 0);
                            }
                        }
                    }
                }
            } finally {
                if (corners != null) ArrayPool<int>.Shared.Return(corners);
                if (head != null) ArrayPool<int>.Shared.Return(head);
                if (otherV != null) ArrayPool<int>.Shared.Return(otherV);
                if (halfSlot != null) ArrayPool<int>.Shared.Return(halfSlot);
                if (partner != null) ArrayPool<int>.Shared.Return(partner);
                if (sortKeys != null) ArrayPool<long>.Shared.Return(sortKeys);
                if (triEdges != null) ArrayPool<int>.Shared.Return(triEdges);
                if (begin != null) ArrayPool<int>.Shared.Return(begin);
                if (vertexEdges != null) ArrayPool<int>.Shared.Return(vertexEdges);
            }

            if (fastResult != null)
                return fastResult;
            if (valenceRefuse)
                return Fail(MeshBufferImportStatus.VertexValenceExceeded, "A vertex has more than " + MaxDMesh3VertexValence + " incident triangles.");
            if (edgeOverflow)
                return Fail(MeshBufferImportStatus.InvalidInput, "Edge count exceeds maximum buffer capacity.");
            if (hasNonManifold && opts.NonManifoldPolicy == NonManifoldPolicy.Refuse)
                return Fail(MeshBufferImportStatus.NonManifoldEdge, "Input contains a non-manifold edge or conflicting edge orientation.");

            return BuildWithPoliciesSpan(
                posDoubles, nv, tris, nt, opts,
                normals, uvs, colors, groups,
                hasN, hasU, hasC, hasG, skippedDegenerate);
        }

        static void SetFirstSpan<T>(DVector<T> dst, ReadOnlySpan<T> src, int count)
        {
            for (int done = 0, block = 0; done < count; ++block) {
                T[] target = dst.RawBlock(block);
                int n = Math.Min(target.Length, count - done);
                src.Slice(done, n).CopyTo(target);
                done += n;
            }
        }

        static void AttachAttributeSpans(
            DMesh3 mesh, int nv, int nt,
            ReadOnlySpan<float> normals, ReadOnlySpan<float> uvs, ReadOnlySpan<float> colors, ReadOnlySpan<int> groups,
            bool hasN, bool hasU, bool hasC, bool hasG)
        {
            if (hasN) {
                SetFirstSpan(mesh.NormalsBuffer, normals, 3 * nv);
            } else {
                // DMesh3.FromEdgeStructure pre-allocates default normals; discard when not requested.
                mesh.DiscardVertexNormals();
            }

            if (hasC) {
                var c = new DVector<float>();
                c.ResizeLikePushBack(3 * nv);
                SetFirstSpan(c, colors, 3 * nv);
                mesh.ColorsBuffer = c;
            }

            if (hasU) {
                var u = new DVector<float>();
                u.ResizeLikePushBack(2 * nv);
                SetFirstSpan(u, uvs, 2 * nv);
                mesh.UVBuffer = u;
            }

            if (hasG) {
                var g = new DVector<int>();
                g.ResizeLikePushBack(nt);
                SetFirstSpan(g, groups, nt);
                mesh.GroupsBuffer = g;
                if (nt > 0) {
                    int maxG = int.MinValue;
                    for (int i = 0; i < nt; ++i)
                        if (groups[i] > maxG) maxG = groups[i];
                    if (maxG >= 0) {
                        int orig0 = groups[0];
                        int clamped = maxG < int.MaxValue ? maxG : int.MaxValue - 1;
                        mesh.SetTriangleGroup(0, clamped);
                        mesh.SetTriangleGroup(0, orig0);
                    }
                }
            }
        }

        static MeshBufferImportResult BuildWithPoliciesSpan(
            double[] posDoubles, int nv, int[] tris, int nt,
            MeshBufferImportOptions opts,
            ReadOnlySpan<float> normals, ReadOnlySpan<float> uvs, ReadOnlySpan<float> colors, ReadOnlySpan<int> groups,
            bool hasN, bool hasU, bool hasC, bool hasG,
            int skippedDegenerate)
        {
            MeshComponents comps = BuildComponents(hasN, hasC, hasU, hasG);
            var mesh = new DMesh3(comps);

            var vinfo = new NewVertexInfo();
            vinfo.bHaveN = hasN;
            vinfo.bHaveC = hasC;
            vinfo.bHaveUV = hasU;

            for (int v = 0; v < nv; ++v) {
                int vi = 3 * v;
                vinfo.v.Set(posDoubles[vi], posDoubles[vi + 1], posDoubles[vi + 2]);
                if (hasN)
                    vinfo.n.Set(normals[vi], normals[vi + 1], normals[vi + 2]);
                if (hasC)
                    vinfo.c.Set(colors[vi], colors[vi + 1], colors[vi + 2]);
                if (hasU) {
                    int ui = 2 * v;
                    vinfo.uv.Set(uvs[ui], uvs[ui + 1]);
                }
                mesh.AppendVertex(ref vinfo);
            }

            int[]? activeDouble = opts.SplitHighValenceVertices ? new int[nv] : null;
            if (activeDouble != null) {
                for (int i = 0; i < nv; ++i)
                    activeDouble[i] = -1;
            }

            int skippedNonManifold = 0;
            int splitNonManifold = 0;
            int doubledHighValence = 0;

            for (int t = 0; t < nt; ++t) {
                int ti = 3 * t;
                int a0 = tris[ti], a1 = tris[ti + 1], a2 = tris[ti + 2];
                int gid = hasG ? groups[t] : -1;
                int safeGid = (hasG && gid == int.MaxValue) ? int.MaxValue - 1 : gid;

                int r0 = PeekTargetVertex(mesh, a0, activeDouble, opts.SplitHighValenceVertices);
                int r1 = PeekTargetVertex(mesh, a1, activeDouble, opts.SplitHighValenceVertices);
                int r2 = PeekTargetVertex(mesh, a2, activeDouble, opts.SplitHighValenceVertices);

                bool c0 = HasEdgeConflict(mesh, r0, r1);
                bool c1 = HasEdgeConflict(mesh, r1, r2);
                bool c2 = HasEdgeConflict(mesh, r2, r0);

                if (c0 || c1 || c2) {
                    if (opts.NonManifoldPolicy == NonManifoldPolicy.Refuse)
                        return Fail(MeshBufferImportStatus.NonManifoldEdge, "Input contains a non-manifold edge or conflicting edge orientation near triangle " + t + ".");

                    if (opts.NonManifoldPolicy == NonManifoldPolicy.SkipTriangles) {
                        skippedNonManifold++;
                        continue;
                    }

                    bool s0 = c0 || c2;
                    bool s1 = c0 || c1;
                    bool s2 = c1 || c2;

                    int v0 = s0 ? AppendCopyVertex(mesh, a0, ref splitNonManifold) : MaterializeTargetVertex(mesh, a0, r0, activeDouble, ref doubledHighValence);
                    if (v0 < 0)
                        return Fail(MeshBufferImportStatus.VertexValenceExceeded, "Vertex " + a0 + " exceeded maximum incident triangle valence (" + MaxDMesh3VertexValence + ").");

                    int v1 = s1 ? AppendCopyVertex(mesh, a1, ref splitNonManifold) : MaterializeTargetVertex(mesh, a1, r1, activeDouble, ref doubledHighValence);
                    if (v1 < 0)
                        return Fail(MeshBufferImportStatus.VertexValenceExceeded, "Vertex " + a1 + " exceeded maximum incident triangle valence (" + MaxDMesh3VertexValence + ").");

                    int v2 = s2 ? AppendCopyVertex(mesh, a2, ref splitNonManifold) : MaterializeTargetVertex(mesh, a2, r2, activeDouble, ref doubledHighValence);
                    if (v2 < 0)
                        return Fail(MeshBufferImportStatus.VertexValenceExceeded, "Vertex " + a2 + " exceeded maximum incident triangle valence (" + MaxDMesh3VertexValence + ").");

                    int newTid = mesh.AppendTriangle(v0, v1, v2, safeGid);
                    if (newTid < 0)
                        return Fail(MeshBufferImportStatus.InvalidInput, "Failed to append triangle " + t + " (status " + newTid + ").");
                    if (hasG && gid == int.MaxValue)
                        mesh.SetTriangleGroup(newTid, int.MaxValue);
                    continue;
                }

                if (r0 == -1 || r1 == -1 || r2 == -1) {
                    int badV = r0 == -1 ? a0 : (r1 == -1 ? a1 : a2);
                    return Fail(MeshBufferImportStatus.VertexValenceExceeded, "Vertex " + badV + " exceeded maximum incident triangle valence (" + MaxDMesh3VertexValence + ").");
                }

                int mv0 = MaterializeTargetVertex(mesh, a0, r0, activeDouble, ref doubledHighValence);
                int mv1 = MaterializeTargetVertex(mesh, a1, r1, activeDouble, ref doubledHighValence);
                int mv2 = MaterializeTargetVertex(mesh, a2, r2, activeDouble, ref doubledHighValence);
                int tid = mesh.AppendTriangle(mv0, mv1, mv2, safeGid);
                if (tid < 0)
                    return Fail(MeshBufferImportStatus.InvalidInput, "Failed to append triangle " + t + " (status " + tid + ").");
                if (hasG && gid == int.MaxValue)
                    mesh.SetTriangleGroup(tid, int.MaxValue);
            }

            return new MeshBufferImportResult(
                MeshBufferImportStatus.Success,
                mesh,
                string.Empty,
                skippedNonManifold,
                skippedDegenerate,
                splitNonManifold,
                doubledHighValence);
        }
#else
        static MeshBufferImportResult BuildMeshFromCleanTrianglesArray(
            double[] posDoubles, int nv, int[] tris, int nt,
            MeshBufferImportOptions opts,
            float[]? normals, float[]? uvs, float[]? colors, int[]? groups,
            bool hasN, bool hasU, bool hasC, bool hasG,
            int skippedDegenerate)
        {
            if (nt == 0) {
                DMesh3 emptyTriMesh = DMesh3.FromEdgeStructure(
                    posDoubles, Array.Empty<int>(), Array.Empty<int>(), Array.Empty<int>(),
                    new int[nv + 1], Array.Empty<int>());
                AttachAttributes(emptyTriMesh, nv, 0, normals, uvs, colors, groups, hasN, hasU, hasC, hasG);
                return new MeshBufferImportResult(
                    MeshBufferImportStatus.Success, emptyTriMesh, string.Empty,
                    0, skippedDegenerate, 0, 0);
            }

            if (3L * nt > int.MaxValue)
                return Fail(MeshBufferImportStatus.InvalidInput, "Triangle count exceeds maximum buffer capacity.");

            int slots = 3 * nt;
            int[] corners = new int[nv];
            int[] head = new int[nv + 1];

            for (int t = 0; t < nt; ++t) {
                int s = 3 * t;
                int a = tris[s], b = tris[s + 1], c = tris[s + 2];
                corners[a]++;
                corners[b]++;
                corners[c]++;
                head[(a < b ? a : b) + 1]++;
                head[(b < c ? b : c) + 1]++;
                head[(c < a ? c : a) + 1]++;
            }

            bool highValence = false;
            for (int v = 0; v < nv; ++v) {
                if (corners[v] > MaxDMesh3VertexValence) {
                    highValence = true;
                    break;
                }
                head[v + 1] += head[v];
            }

            if (highValence) {
                if (!opts.SplitHighValenceVertices && opts.NonManifoldPolicy == NonManifoldPolicy.Refuse)
                    return Fail(MeshBufferImportStatus.VertexValenceExceeded, "A vertex has more than " + MaxDMesh3VertexValence + " incident triangles.");
                return BuildWithPolicies(
                    posDoubles, nv, tris, nt, opts,
                    normals, uvs, colors, groups, hasN, hasU, hasC, hasG, skippedDegenerate);
            }

            Array.Clear(corners, 0, nv);
            int[] otherV = new int[slots];
            int[] halfSlot = new int[slots];
            int[] partner = new int[slots];
            long[]? sortKeys = null;

            for (int t = 0; t < nt; ++t) {
                int s = 3 * t;
                int a = tris[s], b = tris[s + 1], c = tris[s + 2];
                int u0 = a < b ? a : b, w0 = a < b ? b : a;
                int p0 = head[u0] + corners[u0]++;
                otherV[p0] = w0;
                halfSlot[p0] = s;

                int u1 = b < c ? b : c, w1 = b < c ? c : b;
                int p1 = head[u1] + corners[u1]++;
                otherV[p1] = w1;
                halfSlot[p1] = s + 1;

                int u2 = c < a ? c : a, w2 = c < a ? a : c;
                int p2 = head[u2] + corners[u2]++;
                otherV[p2] = w2;
                halfSlot[p2] = s + 2;
            }

            bool hasNonManifold = false;
            int ne = 0;
            for (int u = 0; u < nv; ++u) {
                int start = head[u], end = head[u + 1];
                int len = end - start;
                if (len == 0)
                    continue;
                if (len <= 32) {
                    for (int i = start + 1; i < end; ++i) {
                        int ov = otherV[i];
                        int hs = halfSlot[i];
                        int j = i - 1;
                        while (j >= start && (otherV[j] > ov || (otherV[j] == ov && halfSlot[j] > hs))) {
                            otherV[j + 1] = otherV[j];
                            halfSlot[j + 1] = halfSlot[j];
                            j--;
                        }
                        otherV[j + 1] = ov;
                        halfSlot[j + 1] = hs;
                    }
                } else {
                    if (sortKeys == null || sortKeys.Length < len)
                        sortKeys = new long[len];
                    for (int i = 0; i < len; ++i) {
                        int p = start + i;
                        sortKeys[i] = ((long)(uint)otherV[p] << 32) | (uint)halfSlot[p];
                    }
                    Array.Sort(sortKeys, 0, len);
                    for (int i = 0; i < len; ++i) {
                        int p = start + i;
                        long k = sortKeys[i];
                        otherV[p] = (int)(k >> 32);
                        halfSlot[p] = (int)(uint)k;
                    }
                }

                int g0 = start;
                while (g0 < end) {
                    int w = otherV[g0];
                    int g1 = g0 + 1;
                    while (g1 < end && otherV[g1] == w) g1++;
                    if (g1 - g0 > 2) {
                        hasNonManifold = true;
                        break;
                    }
                    if (g1 - g0 == 1) {
                        partner[halfSlot[g0]] = -1;
                    } else {
                        int s1 = halfSlot[g0], s2 = halfSlot[g0 + 1];
                        if ((tris[s1] == u) == (tris[s2] == u)) {
                            hasNonManifold = true;
                            break;
                        }
                        partner[s1] = s2;
                        partner[s2] = -2;
                    }
                    ne++;
                    g0 = g1;
                }
                if (hasNonManifold)
                    break;
            }

            if (!hasNonManifold) {
                if (4L * ne > int.MaxValue || 2L * ne > int.MaxValue)
                    return Fail(MeshBufferImportStatus.InvalidInput, "Edge count exceeds maximum buffer capacity.");

                int[] edges = new int[4 * ne];
                int[] triEdges = new int[slots];
                int[] begin = new int[nv + 1];

                int e = 0;
                for (int s = 0; s < slots; ++s) {
                    int p = partner[s];
                    if (p == -2)
                        continue;
                    int t1 = s / 3;
                    int nextS = (s - 3 * t1 == 2) ? s - 2 : s + 1;
                    int a = tris[s], b = tris[nextS];
                    int u = a < b ? a : b;
                    int w = a < b ? b : a;
                    edges[4 * e] = u;
                    edges[4 * e + 1] = w;
                    edges[4 * e + 2] = t1;
                    triEdges[s] = e;
                    if (p < 0) {
                        edges[4 * e + 3] = DMesh3.InvalidID;
                    } else {
                        edges[4 * e + 3] = p / 3;
                        triEdges[p] = e;
                    }
                    begin[u + 1]++;
                    begin[w + 1]++;
                    e++;
                }

                for (int v = 0; v < nv; ++v)
                    begin[v + 1] += begin[v];
                Array.Clear(corners, 0, nv);
                int[] vertexEdges = new int[2 * ne];
                for (int ei = 0; ei < ne; ++ei) {
                    int u = edges[4 * ei], w = edges[4 * ei + 1];
                    vertexEdges[begin[u] + corners[u]++] = ei;
                    vertexEdges[begin[w] + corners[w]++] = ei;
                }

                DMesh3? mesh = DMesh3.FromEdgeStructure(posDoubles, tris, edges, triEdges, begin, vertexEdges);
                if (mesh != null) {
                    AttachAttributes(mesh, nv, nt, normals, uvs, colors, groups, hasN, hasU, hasC, hasG);
                    return new MeshBufferImportResult(
                        MeshBufferImportStatus.Success, mesh, string.Empty,
                        0, skippedDegenerate, 0, 0);
                }
            } else if (opts.NonManifoldPolicy == NonManifoldPolicy.Refuse) {
                return Fail(MeshBufferImportStatus.NonManifoldEdge, "Input contains a non-manifold edge or conflicting edge orientation.");
            }

            return BuildWithPolicies(
                posDoubles, nv, tris, nt, opts,
                normals, uvs, colors, groups, hasN, hasU, hasC, hasG, skippedDegenerate);
        }

        static void AttachAttributes(
            DMesh3 mesh, int nv, int nt,
            float[]? normals, float[]? uvs, float[]? colors, int[]? groups,
            bool hasN, bool hasU, bool hasC, bool hasG)
        {
            if (hasN && normals != null) {
                mesh.NormalsBuffer.SetFirst(normals, 3 * nv);
            } else {
                // DMesh3.FromEdgeStructure pre-allocates default normals; discard when not requested.
                mesh.DiscardVertexNormals();
            }

            if (hasC && colors != null) {
                var c = new DVector<float>();
                c.ResizeLikePushBack(3 * nv);
                c.SetFirst(colors, 3 * nv);
                mesh.ColorsBuffer = c;
            }

            if (hasU && uvs != null) {
                var u = new DVector<float>();
                u.ResizeLikePushBack(2 * nv);
                u.SetFirst(uvs, 2 * nv);
                mesh.UVBuffer = u;
            }

            if (hasG && groups != null) {
                var g = new DVector<int>();
                g.ResizeLikePushBack(nt);
                g.SetFirst(groups, nt);
                mesh.GroupsBuffer = g;
                if (nt > 0) {
                    int maxG = int.MinValue;
                    for (int i = 0; i < nt; ++i)
                        if (groups[i] > maxG) maxG = groups[i];
                    if (maxG >= 0) {
                        int orig0 = groups[0];
                        int clamped = maxG < int.MaxValue ? maxG : int.MaxValue - 1;
                        mesh.SetTriangleGroup(0, clamped);
                        mesh.SetTriangleGroup(0, orig0);
                    }
                }
            }
        }

        static MeshBufferImportResult BuildWithPolicies(
            double[] posDoubles, int nv, int[] tris, int nt,
            MeshBufferImportOptions opts,
            float[]? normals, float[]? uvs, float[]? colors, int[]? groups,
            bool hasN, bool hasU, bool hasC, bool hasG,
            int skippedDegenerate)
        {
            MeshComponents comps = BuildComponents(hasN, hasC, hasU, hasG);
            var mesh = new DMesh3(comps);

            var vinfo = new NewVertexInfo();
            vinfo.bHaveN = hasN;
            vinfo.bHaveC = hasC;
            vinfo.bHaveUV = hasU;

            for (int v = 0; v < nv; ++v) {
                int vi = 3 * v;
                vinfo.v.Set(posDoubles[vi], posDoubles[vi + 1], posDoubles[vi + 2]);
                if (hasN && normals != null)
                    vinfo.n.Set(normals[vi], normals[vi + 1], normals[vi + 2]);
                if (hasC && colors != null)
                    vinfo.c.Set(colors[vi], colors[vi + 1], colors[vi + 2]);
                if (hasU && uvs != null) {
                    int ui = 2 * v;
                    vinfo.uv.Set(uvs[ui], uvs[ui + 1]);
                }
                mesh.AppendVertex(ref vinfo);
            }

            int[]? activeDouble = opts.SplitHighValenceVertices ? new int[nv] : null;
            if (activeDouble != null) {
                for (int i = 0; i < nv; ++i)
                    activeDouble[i] = -1;
            }

            int skippedNonManifold = 0;
            int splitNonManifold = 0;
            int doubledHighValence = 0;

            for (int t = 0; t < nt; ++t) {
                int ti = 3 * t;
                int a0 = tris[ti], a1 = tris[ti + 1], a2 = tris[ti + 2];
                int gid = (hasG && groups != null) ? groups[t] : -1;
                int safeGid = (hasG && gid == int.MaxValue) ? int.MaxValue - 1 : gid;

                int r0 = PeekTargetVertex(mesh, a0, activeDouble, opts.SplitHighValenceVertices);
                int r1 = PeekTargetVertex(mesh, a1, activeDouble, opts.SplitHighValenceVertices);
                int r2 = PeekTargetVertex(mesh, a2, activeDouble, opts.SplitHighValenceVertices);

                bool c0 = HasEdgeConflict(mesh, r0, r1);
                bool c1 = HasEdgeConflict(mesh, r1, r2);
                bool c2 = HasEdgeConflict(mesh, r2, r0);

                if (c0 || c1 || c2) {
                    if (opts.NonManifoldPolicy == NonManifoldPolicy.Refuse)
                        return Fail(MeshBufferImportStatus.NonManifoldEdge, "Input contains a non-manifold edge or conflicting edge orientation near triangle " + t + ".");

                    if (opts.NonManifoldPolicy == NonManifoldPolicy.SkipTriangles) {
                        skippedNonManifold++;
                        continue;
                    }

                    bool s0 = c0 || c2;
                    bool s1 = c0 || c1;
                    bool s2 = c1 || c2;

                    int v0 = s0 ? AppendCopyVertex(mesh, a0, ref splitNonManifold) : MaterializeTargetVertex(mesh, a0, r0, activeDouble, ref doubledHighValence);
                    if (v0 < 0)
                        return Fail(MeshBufferImportStatus.VertexValenceExceeded, "Vertex " + a0 + " exceeded maximum incident triangle valence (" + MaxDMesh3VertexValence + ").");

                    int v1 = s1 ? AppendCopyVertex(mesh, a1, ref splitNonManifold) : MaterializeTargetVertex(mesh, a1, r1, activeDouble, ref doubledHighValence);
                    if (v1 < 0)
                        return Fail(MeshBufferImportStatus.VertexValenceExceeded, "Vertex " + a1 + " exceeded maximum incident triangle valence (" + MaxDMesh3VertexValence + ").");

                    int v2 = s2 ? AppendCopyVertex(mesh, a2, ref splitNonManifold) : MaterializeTargetVertex(mesh, a2, r2, activeDouble, ref doubledHighValence);
                    if (v2 < 0)
                        return Fail(MeshBufferImportStatus.VertexValenceExceeded, "Vertex " + a2 + " exceeded maximum incident triangle valence (" + MaxDMesh3VertexValence + ").");

                    int newTid = mesh.AppendTriangle(v0, v1, v2, safeGid);
                    if (newTid < 0)
                        return Fail(MeshBufferImportStatus.InvalidInput, "Failed to append triangle " + t + " (status " + newTid + ").");
                    if (hasG && gid == int.MaxValue)
                        mesh.SetTriangleGroup(newTid, int.MaxValue);
                    continue;
                }

                if (r0 == -1 || r1 == -1 || r2 == -1) {
                    int badV = r0 == -1 ? a0 : (r1 == -1 ? a1 : a2);
                    return Fail(MeshBufferImportStatus.VertexValenceExceeded, "Vertex " + badV + " exceeded maximum incident triangle valence (" + MaxDMesh3VertexValence + ").");
                }

                int mv0 = MaterializeTargetVertex(mesh, a0, r0, activeDouble, ref doubledHighValence);
                int mv1 = MaterializeTargetVertex(mesh, a1, r1, activeDouble, ref doubledHighValence);
                int mv2 = MaterializeTargetVertex(mesh, a2, r2, activeDouble, ref doubledHighValence);
                int tid = mesh.AppendTriangle(mv0, mv1, mv2, safeGid);
                if (tid < 0)
                    return Fail(MeshBufferImportStatus.InvalidInput, "Failed to append triangle " + t + " (status " + tid + ").");
                if (hasG && gid == int.MaxValue)
                    mesh.SetTriangleGroup(tid, int.MaxValue);
            }

            return new MeshBufferImportResult(
                MeshBufferImportStatus.Success,
                mesh,
                string.Empty,
                skippedNonManifold,
                skippedDegenerate,
                splitNonManifold,
                doubledHighValence);
        }
#endif

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static int PeekTargetVertex(DMesh3 mesh, int origV, int[]? activeDouble, bool allowSplit)
        {
            if (mesh.VerticesRefCounts.rawRefCount(origV) < short.MaxValue)
                return origV;
            if (!allowSplit)
                return -1;
            if (activeDouble != null) {
                int dbl = activeDouble[origV];
                if (dbl >= 0 && mesh.VerticesRefCounts.rawRefCount(dbl) < short.MaxValue)
                    return dbl;
            }
            return -2;
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static int MaterializeTargetVertex(DMesh3 mesh, int origV, int peek, int[]? activeDouble, ref int doubledCount)
        {
            if (peek >= 0)
                return peek;
            if (peek == -1)
                return -1;
            int dbl = mesh.AppendVertex(mesh, origV);
            if (activeDouble != null)
                activeDouble[origV] = dbl;
            doubledCount++;
            return dbl;
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static int AppendCopyVertex(DMesh3 mesh, int origV, ref int splitCount)
        {
            splitCount++;
            return mesh.AppendVertex(mesh, origV);
        }

        static bool HasEdgeConflict(DMesh3 mesh, int u, int w)
        {
            if (u < 0 || w < 0)
                return false;
            int eid = mesh.FindEdge(u, w);
            if (eid == DMesh3.InvalidID)
                return false;
            if (!mesh.IsBoundaryEdge(eid))
                return true;
            int t0 = mesh.GetEdgeT(eid).a;
            Index3i tv0 = mesh.GetTriangle(t0);
            return IndexUtil.find_tri_ordered_edge(u, w, ref tv0) != DMesh3.InvalidID;
        }

        // ---------------- Internal export helpers ----------------

        static CompactMeshBuffersDouble ExportCompactDouble(DMesh3 mesh, MeshBufferExportOptions opts)
        {
            bool wantN = opts.IncludeNormals && mesh.HasVertexNormals;
            bool wantU = opts.IncludeUVs && mesh.HasVertexUVs;
            bool wantC = opts.IncludeColors && mesh.HasVertexColors;
            bool wantG = opts.IncludeFaceGroups && mesh.HasTriangleGroups;
            bool wantMaps = opts.IncludeIdMaps;
            bool flip = opts.FlipTriangleWinding;
            Vector3d offset = opts.OriginOffset;
            bool hasOffset = offset.x != 0.0 || offset.y != 0.0 || offset.z != 0.0;

            int nt = mesh.TriangleCount;

            if (mesh.IsCompact && !opts.OmitUnusedVertices) {
                int nv = mesh.VertexCount;
                double[] positions = nv == 0 ? Array.Empty<double>() : new double[3 * nv];
                if (nv > 0)
                    CopyDVectorToDoubleArray(mesh.VerticesBuffer, 3 * nv, positions, offset, hasOffset);

                int[] indices = nt == 0 ? Array.Empty<int>() : new int[3 * nt];
                if (nt > 0)
                    CopyDVectorTrianglesToArray(mesh.TrianglesBuffer, nt, indices, flip);

                float[]? normals = wantN ? CopyDVectorFloatArray(mesh.NormalsBuffer, 3 * nv) : null;
                float[]? uvs = wantU ? CopyDVectorFloatArray(mesh.UVBuffer, 2 * nv) : null;
                float[]? colors = wantC ? CopyDVectorFloatArray(mesh.ColorsBuffer, 3 * nv) : null;
                int[]? groups = wantG ? CopyDVectorIntArray(mesh.GroupsBuffer, nt) : null;

                int[]? vIdMap = null;
                int[]? tIdMap = null;
                if (wantMaps) {
                    vIdMap = nv == 0 ? Array.Empty<int>() : new int[nv];
                    for (int i = 0; i < nv; ++i) vIdMap[i] = i;
                    tIdMap = nt == 0 ? Array.Empty<int>() : new int[nt];
                    for (int i = 0; i < nt; ++i) tIdMap[i] = i;
                }

                return new CompactMeshBuffersDouble(
                    positions, indices, normals, uvs, colors, groups,
                    nv, nt, vIdMap, tIdMap);
            }

            int maxVid = mesh.MaxVertexID;
            int maxTid = mesh.MaxTriangleID;
            RefCountVector vref = mesh.VerticesRefCounts;
            RefCountVector tref = mesh.TrianglesRefCounts;
            DVector<int> triBuf = mesh.TrianglesBuffer;

            bool[]? usedVerts = null;
            int nvOut;
            if (opts.OmitUnusedVertices) {
                usedVerts = maxVid == 0 ? Array.Empty<bool>() : new bool[maxVid];
                nvOut = 0;
                for (int tid = 0; tid < maxTid; ++tid) {
                    if (!tref.isValidUnsafe(tid))
                        continue;
                    int ti = 3 * tid;
                    for (int k = 0; k < 3; ++k) {
                        int v = triBuf[ti + k];
                        if (!usedVerts[v]) {
                            usedVerts[v] = true;
                            nvOut++;
                        }
                    }
                }
            } else {
                nvOut = mesh.VertexCount;
            }

            int[] vMap = maxVid == 0 ? Array.Empty<int>() : new int[maxVid];
            double[] posOut = nvOut == 0 ? Array.Empty<double>() : new double[3 * nvOut];
            float[]? nOut = wantN ? (nvOut == 0 ? Array.Empty<float>() : new float[3 * nvOut]) : null;
            float[]? uOut = wantU ? (nvOut == 0 ? Array.Empty<float>() : new float[2 * nvOut]) : null;
            float[]? cOut = wantC ? (nvOut == 0 ? Array.Empty<float>() : new float[3 * nvOut]) : null;
            int[]? vMapOut = wantMaps ? (nvOut == 0 ? Array.Empty<int>() : new int[nvOut]) : null;

            DVector<double> verts = mesh.VerticesBuffer;
            DVector<float> nBuf = mesh.NormalsBuffer;
            DVector<float> uBuf = mesh.UVBuffer;
            DVector<float> cBuf = mesh.ColorsBuffer;

            int cv = 0;
            for (int vid = 0; vid < maxVid; ++vid) {
                if (!vref.isValidUnsafe(vid))
                    continue;
                if (usedVerts != null && !usedVerts[vid])
                    continue;
                vMap[vid] = cv;
                if (vMapOut != null)
                    vMapOut[cv] = vid;
                int si = 3 * vid;
                int di = 3 * cv;
                if (hasOffset) {
                    posOut[di] = verts[si] - offset.x;
                    posOut[di + 1] = verts[si + 1] - offset.y;
                    posOut[di + 2] = verts[si + 2] - offset.z;
                } else {
                    posOut[di] = verts[si];
                    posOut[di + 1] = verts[si + 1];
                    posOut[di + 2] = verts[si + 2];
                }
                if (nOut != null) {
                    nOut[di] = nBuf[si];
                    nOut[di + 1] = nBuf[si + 1];
                    nOut[di + 2] = nBuf[si + 2];
                }
                if (cOut != null) {
                    cOut[di] = cBuf[si];
                    cOut[di + 1] = cBuf[si + 1];
                    cOut[di + 2] = cBuf[si + 2];
                }
                if (uOut != null) {
                    int usi = 2 * vid, udi = 2 * cv;
                    uOut[udi] = uBuf[usi];
                    uOut[udi + 1] = uBuf[usi + 1];
                }
                cv++;
            }

            int[] idxOut = nt == 0 ? Array.Empty<int>() : new int[3 * nt];
            int[]? gOut = wantG ? (nt == 0 ? Array.Empty<int>() : new int[nt]) : null;
            int[]? tMapOut = wantMaps ? (nt == 0 ? Array.Empty<int>() : new int[nt]) : null;
            DVector<int> gBuf = mesh.GroupsBuffer;

            int ct = 0;
            for (int tid = 0; tid < maxTid; ++tid) {
                if (!tref.isValidUnsafe(tid))
                    continue;
                int si = 3 * tid;
                int di = 3 * ct;
                idxOut[di] = vMap[triBuf[si]];
                if (flip) {
                    idxOut[di + 1] = vMap[triBuf[si + 2]];
                    idxOut[di + 2] = vMap[triBuf[si + 1]];
                } else {
                    idxOut[di + 1] = vMap[triBuf[si + 1]];
                    idxOut[di + 2] = vMap[triBuf[si + 2]];
                }
                if (gOut != null)
                    gOut[ct] = gBuf[tid];
                if (tMapOut != null)
                    tMapOut[ct] = tid;
                ct++;
            }

            return new CompactMeshBuffersDouble(
                posOut, idxOut, nOut, uOut, cOut, gOut,
                nvOut, nt, vMapOut, tMapOut);
        }

        static CompactMeshBuffersFloat ExportCompactFloat(DMesh3 mesh, MeshBufferExportOptions opts)
        {
            bool wantN = opts.IncludeNormals && mesh.HasVertexNormals;
            bool wantU = opts.IncludeUVs && mesh.HasVertexUVs;
            bool wantC = opts.IncludeColors && mesh.HasVertexColors;
            bool wantG = opts.IncludeFaceGroups && mesh.HasTriangleGroups;
            bool wantMaps = opts.IncludeIdMaps;
            bool flip = opts.FlipTriangleWinding;
            Vector3d offset = opts.OriginOffset;
            bool hasOffset = offset.x != 0.0 || offset.y != 0.0 || offset.z != 0.0;

            int nt = mesh.TriangleCount;

            if (mesh.IsCompact && !opts.OmitUnusedVertices) {
                int nv = mesh.VertexCount;
                float[] positions = nv == 0 ? Array.Empty<float>() : new float[3 * nv];
                if (nv > 0)
                    CopyDVectorToFloatArray(mesh.VerticesBuffer, 3 * nv, positions, offset, hasOffset);

                int[] indices = nt == 0 ? Array.Empty<int>() : new int[3 * nt];
                if (nt > 0)
                    CopyDVectorTrianglesToArray(mesh.TrianglesBuffer, nt, indices, flip);

                float[]? normals = wantN ? CopyDVectorFloatArray(mesh.NormalsBuffer, 3 * nv) : null;
                float[]? uvs = wantU ? CopyDVectorFloatArray(mesh.UVBuffer, 2 * nv) : null;
                float[]? colors = wantC ? CopyDVectorFloatArray(mesh.ColorsBuffer, 3 * nv) : null;
                int[]? groups = wantG ? CopyDVectorIntArray(mesh.GroupsBuffer, nt) : null;

                int[]? vIdMap = null;
                int[]? tIdMap = null;
                if (wantMaps) {
                    vIdMap = nv == 0 ? Array.Empty<int>() : new int[nv];
                    for (int i = 0; i < nv; ++i) vIdMap[i] = i;
                    tIdMap = nt == 0 ? Array.Empty<int>() : new int[nt];
                    for (int i = 0; i < nt; ++i) tIdMap[i] = i;
                }

                return new CompactMeshBuffersFloat(
                    positions, indices, normals, uvs, colors, groups,
                    nv, nt, vIdMap, tIdMap);
            }

            int maxVid = mesh.MaxVertexID;
            int maxTid = mesh.MaxTriangleID;
            RefCountVector vref = mesh.VerticesRefCounts;
            RefCountVector tref = mesh.TrianglesRefCounts;
            DVector<int> triBuf = mesh.TrianglesBuffer;

            bool[]? usedVerts = null;
            int nvOut;
            if (opts.OmitUnusedVertices) {
                usedVerts = maxVid == 0 ? Array.Empty<bool>() : new bool[maxVid];
                nvOut = 0;
                for (int tid = 0; tid < maxTid; ++tid) {
                    if (!tref.isValidUnsafe(tid))
                        continue;
                    int ti = 3 * tid;
                    for (int k = 0; k < 3; ++k) {
                        int v = triBuf[ti + k];
                        if (!usedVerts[v]) {
                            usedVerts[v] = true;
                            nvOut++;
                        }
                    }
                }
            } else {
                nvOut = mesh.VertexCount;
            }

            int[] vMap = maxVid == 0 ? Array.Empty<int>() : new int[maxVid];
            float[] posOut = nvOut == 0 ? Array.Empty<float>() : new float[3 * nvOut];
            float[]? nOut = wantN ? (nvOut == 0 ? Array.Empty<float>() : new float[3 * nvOut]) : null;
            float[]? uOut = wantU ? (nvOut == 0 ? Array.Empty<float>() : new float[2 * nvOut]) : null;
            float[]? cOut = wantC ? (nvOut == 0 ? Array.Empty<float>() : new float[3 * nvOut]) : null;
            int[]? vMapOut = wantMaps ? (nvOut == 0 ? Array.Empty<int>() : new int[nvOut]) : null;

            DVector<double> verts = mesh.VerticesBuffer;
            DVector<float> nBuf = mesh.NormalsBuffer;
            DVector<float> uBuf = mesh.UVBuffer;
            DVector<float> cBuf = mesh.ColorsBuffer;

            int cv = 0;
            for (int vid = 0; vid < maxVid; ++vid) {
                if (!vref.isValidUnsafe(vid))
                    continue;
                if (usedVerts != null && !usedVerts[vid])
                    continue;
                vMap[vid] = cv;
                if (vMapOut != null)
                    vMapOut[cv] = vid;
                int si = 3 * vid;
                int di = 3 * cv;
                if (hasOffset) {
                    posOut[di] = (float)(verts[si] - offset.x);
                    posOut[di + 1] = (float)(verts[si + 1] - offset.y);
                    posOut[di + 2] = (float)(verts[si + 2] - offset.z);
                } else {
                    posOut[di] = (float)verts[si];
                    posOut[di + 1] = (float)verts[si + 1];
                    posOut[di + 2] = (float)verts[si + 2];
                }
                if (nOut != null) {
                    nOut[di] = nBuf[si];
                    nOut[di + 1] = nBuf[si + 1];
                    nOut[di + 2] = nBuf[si + 2];
                }
                if (cOut != null) {
                    cOut[di] = cBuf[si];
                    cOut[di + 1] = cBuf[si + 1];
                    cOut[di + 2] = cBuf[si + 2];
                }
                if (uOut != null) {
                    int usi = 2 * vid, udi = 2 * cv;
                    uOut[udi] = uBuf[usi];
                    uOut[udi + 1] = uBuf[usi + 1];
                }
                cv++;
            }

            int[] idxOut = nt == 0 ? Array.Empty<int>() : new int[3 * nt];
            int[]? gOut = wantG ? (nt == 0 ? Array.Empty<int>() : new int[nt]) : null;
            int[]? tMapOut = wantMaps ? (nt == 0 ? Array.Empty<int>() : new int[nt]) : null;
            DVector<int> gBuf = mesh.GroupsBuffer;

            int ct = 0;
            for (int tid = 0; tid < maxTid; ++tid) {
                if (!tref.isValidUnsafe(tid))
                    continue;
                int si = 3 * tid;
                int di = 3 * ct;
                idxOut[di] = vMap[triBuf[si]];
                if (flip) {
                    idxOut[di + 1] = vMap[triBuf[si + 2]];
                    idxOut[di + 2] = vMap[triBuf[si + 1]];
                } else {
                    idxOut[di + 1] = vMap[triBuf[si + 1]];
                    idxOut[di + 2] = vMap[triBuf[si + 2]];
                }
                if (gOut != null)
                    gOut[ct] = gBuf[tid];
                if (tMapOut != null)
                    tMapOut[ct] = tid;
                ct++;
            }

            return new CompactMeshBuffersFloat(
                posOut, idxOut, nOut, uOut, cOut, gOut,
                nvOut, nt, vMapOut, tMapOut);
        }

        static IReadOnlyList<SurfaceMeshBuffersDouble> ExportSurfacesDouble(DMesh3 mesh, MeshBufferExportOptions opts)
        {
            int nt = mesh.TriangleCount;
            if (nt == 0)
                return Array.Empty<SurfaceMeshBuffersDouble>();

            if (!mesh.HasTriangleGroups) {
                var singleOpts = CloneWithOmitUnused(opts);
                CompactMeshBuffersDouble buf = ExportCompactDouble(mesh, singleOpts);
                return new SurfaceMeshBuffersDouble[] { new SurfaceMeshBuffersDouble(0, buf) };
            }

            PartitionByGroup(mesh, out int[] sortedGroupIds, out int[] groupOffsets, out int[] groupedTids);
            int ng = sortedGroupIds.Length;
            var result = new SurfaceMeshBuffersDouble[ng];

            int maxVid = mesh.MaxVertexID;
            int[] stamp = new int[maxVid];
            int[] vMap = new int[maxVid];
            var usedVids = new List<int>();

            bool wantN = opts.IncludeNormals && mesh.HasVertexNormals;
            bool wantU = opts.IncludeUVs && mesh.HasVertexUVs;
            bool wantC = opts.IncludeColors && mesh.HasVertexColors;
            bool wantG = opts.IncludeFaceGroups;
            bool wantMaps = opts.IncludeIdMaps;
            bool flip = opts.FlipTriangleWinding;
            Vector3d offset = opts.OriginOffset;
            bool hasOffset = offset.x != 0.0 || offset.y != 0.0 || offset.z != 0.0;

            DVector<double> verts = mesh.VerticesBuffer;
            DVector<int> tris = mesh.TrianglesBuffer;
            DVector<float> nBuf = mesh.NormalsBuffer;
            DVector<float> uBuf = mesh.UVBuffer;
            DVector<float> cBuf = mesh.ColorsBuffer;

            for (int gi = 0; gi < ng; ++gi) {
                int gid = sortedGroupIds[gi];
                int tStart = groupOffsets[gi], tEnd = groupOffsets[gi + 1];
                int gNt = tEnd - tStart;
                int mark = gi + 1;

                usedVids.Clear();
                for (int p = tStart; p < tEnd; ++p) {
                    int ti = 3 * groupedTids[p];
                    for (int k = 0; k < 3; ++k) {
                        int v = tris[ti + k];
                        if (stamp[v] != mark) {
                            stamp[v] = mark;
                            usedVids.Add(v);
                        }
                    }
                }
                usedVids.Sort();

                int gNv = usedVids.Count;
                double[] posOut = new double[3 * gNv];
                float[]? nOut = wantN ? new float[3 * gNv] : null;
                float[]? uOut = wantU ? new float[2 * gNv] : null;
                float[]? cOut = wantC ? new float[3 * gNv] : null;
                int[]? vMapOut = wantMaps ? new int[gNv] : null;

                for (int cv = 0; cv < gNv; ++cv) {
                    int vid = usedVids[cv];
                    vMap[vid] = cv;
                    if (vMapOut != null)
                        vMapOut[cv] = vid;
                    int si = 3 * vid, di = 3 * cv;
                    if (hasOffset) {
                        posOut[di] = verts[si] - offset.x;
                        posOut[di + 1] = verts[si + 1] - offset.y;
                        posOut[di + 2] = verts[si + 2] - offset.z;
                    } else {
                        posOut[di] = verts[si];
                        posOut[di + 1] = verts[si + 1];
                        posOut[di + 2] = verts[si + 2];
                    }
                    if (nOut != null) {
                        nOut[di] = nBuf[si];
                        nOut[di + 1] = nBuf[si + 1];
                        nOut[di + 2] = nBuf[si + 2];
                    }
                    if (cOut != null) {
                        cOut[di] = cBuf[si];
                        cOut[di + 1] = cBuf[si + 1];
                        cOut[di + 2] = cBuf[si + 2];
                    }
                    if (uOut != null) {
                        int usi = 2 * vid, udi = 2 * cv;
                        uOut[udi] = uBuf[usi];
                        uOut[udi + 1] = uBuf[usi + 1];
                    }
                }

                int[] idxOut = new int[3 * gNt];
                int[]? gOut = wantG ? new int[gNt] : null;
                int[]? tMapOut = wantMaps ? new int[gNt] : null;

                for (int ct = 0; ct < gNt; ++ct) {
                    int tid = groupedTids[tStart + ct];
                    int si = 3 * tid, di = 3 * ct;
                    idxOut[di] = vMap[tris[si]];
                    if (flip) {
                        idxOut[di + 1] = vMap[tris[si + 2]];
                        idxOut[di + 2] = vMap[tris[si + 1]];
                    } else {
                        idxOut[di + 1] = vMap[tris[si + 1]];
                        idxOut[di + 2] = vMap[tris[si + 2]];
                    }
                    if (gOut != null)
                        gOut[ct] = gid;
                    if (tMapOut != null)
                        tMapOut[ct] = tid;
                }

                var buffers = new CompactMeshBuffersDouble(
                    posOut, idxOut, nOut, uOut, cOut, gOut,
                    gNv, gNt, vMapOut, tMapOut);
                result[gi] = new SurfaceMeshBuffersDouble(gid, buffers);
            }

            return result;
        }

        static IReadOnlyList<SurfaceMeshBuffersFloat> ExportSurfacesFloat(DMesh3 mesh, MeshBufferExportOptions opts)
        {
            int nt = mesh.TriangleCount;
            if (nt == 0)
                return Array.Empty<SurfaceMeshBuffersFloat>();

            if (!mesh.HasTriangleGroups) {
                var singleOpts = CloneWithOmitUnused(opts);
                CompactMeshBuffersFloat buf = ExportCompactFloat(mesh, singleOpts);
                return new SurfaceMeshBuffersFloat[] { new SurfaceMeshBuffersFloat(0, buf) };
            }

            PartitionByGroup(mesh, out int[] sortedGroupIds, out int[] groupOffsets, out int[] groupedTids);
            int ng = sortedGroupIds.Length;
            var result = new SurfaceMeshBuffersFloat[ng];

            int maxVid = mesh.MaxVertexID;
            int[] stamp = new int[maxVid];
            int[] vMap = new int[maxVid];
            var usedVids = new List<int>();

            bool wantN = opts.IncludeNormals && mesh.HasVertexNormals;
            bool wantU = opts.IncludeUVs && mesh.HasVertexUVs;
            bool wantC = opts.IncludeColors && mesh.HasVertexColors;
            bool wantG = opts.IncludeFaceGroups;
            bool wantMaps = opts.IncludeIdMaps;
            bool flip = opts.FlipTriangleWinding;
            Vector3d offset = opts.OriginOffset;
            bool hasOffset = offset.x != 0.0 || offset.y != 0.0 || offset.z != 0.0;

            DVector<double> verts = mesh.VerticesBuffer;
            DVector<int> tris = mesh.TrianglesBuffer;
            DVector<float> nBuf = mesh.NormalsBuffer;
            DVector<float> uBuf = mesh.UVBuffer;
            DVector<float> cBuf = mesh.ColorsBuffer;

            for (int gi = 0; gi < ng; ++gi) {
                int gid = sortedGroupIds[gi];
                int tStart = groupOffsets[gi], tEnd = groupOffsets[gi + 1];
                int gNt = tEnd - tStart;
                int mark = gi + 1;

                usedVids.Clear();
                for (int p = tStart; p < tEnd; ++p) {
                    int ti = 3 * groupedTids[p];
                    for (int k = 0; k < 3; ++k) {
                        int v = tris[ti + k];
                        if (stamp[v] != mark) {
                            stamp[v] = mark;
                            usedVids.Add(v);
                        }
                    }
                }
                usedVids.Sort();

                int gNv = usedVids.Count;
                float[] posOut = new float[3 * gNv];
                float[]? nOut = wantN ? new float[3 * gNv] : null;
                float[]? uOut = wantU ? new float[2 * gNv] : null;
                float[]? cOut = wantC ? new float[3 * gNv] : null;
                int[]? vMapOut = wantMaps ? new int[gNv] : null;

                for (int cv = 0; cv < gNv; ++cv) {
                    int vid = usedVids[cv];
                    vMap[vid] = cv;
                    if (vMapOut != null)
                        vMapOut[cv] = vid;
                    int si = 3 * vid, di = 3 * cv;
                    if (hasOffset) {
                        posOut[di] = (float)(verts[si] - offset.x);
                        posOut[di + 1] = (float)(verts[si + 1] - offset.y);
                        posOut[di + 2] = (float)(verts[si + 2] - offset.z);
                    } else {
                        posOut[di] = (float)verts[si];
                        posOut[di + 1] = (float)verts[si + 1];
                        posOut[di + 2] = (float)verts[si + 2];
                    }
                    if (nOut != null) {
                        nOut[di] = nBuf[si];
                        nOut[di + 1] = nBuf[si + 1];
                        nOut[di + 2] = nBuf[si + 2];
                    }
                    if (cOut != null) {
                        cOut[di] = cBuf[si];
                        cOut[di + 1] = cBuf[si + 1];
                        cOut[di + 2] = cBuf[si + 2];
                    }
                    if (uOut != null) {
                        int usi = 2 * vid, udi = 2 * cv;
                        uOut[udi] = uBuf[usi];
                        uOut[udi + 1] = uBuf[usi + 1];
                    }
                }

                int[] idxOut = new int[3 * gNt];
                int[]? gOut = wantG ? new int[gNt] : null;
                int[]? tMapOut = wantMaps ? new int[gNt] : null;

                for (int ct = 0; ct < gNt; ++ct) {
                    int tid = groupedTids[tStart + ct];
                    int si = 3 * tid, di = 3 * ct;
                    idxOut[di] = vMap[tris[si]];
                    if (flip) {
                        idxOut[di + 1] = vMap[tris[si + 2]];
                        idxOut[di + 2] = vMap[tris[si + 1]];
                    } else {
                        idxOut[di + 1] = vMap[tris[si + 1]];
                        idxOut[di + 2] = vMap[tris[si + 2]];
                    }
                    if (gOut != null)
                        gOut[ct] = gid;
                    if (tMapOut != null)
                        tMapOut[ct] = tid;
                }

                var buffers = new CompactMeshBuffersFloat(
                    posOut, idxOut, nOut, uOut, cOut, gOut,
                    gNv, gNt, vMapOut, tMapOut);
                result[gi] = new SurfaceMeshBuffersFloat(gid, buffers);
            }

            return result;
        }

        static MeshBufferExportOptions CloneWithOmitUnused(MeshBufferExportOptions opts)
        {
            if (opts.OmitUnusedVertices)
                return opts;
            return new MeshBufferExportOptions {
                FlipTriangleWinding = opts.FlipTriangleWinding,
                OriginOffset = opts.OriginOffset,
                IncludeNormals = opts.IncludeNormals,
                IncludeUVs = opts.IncludeUVs,
                IncludeColors = opts.IncludeColors,
                IncludeFaceGroups = opts.IncludeFaceGroups,
                IncludeIdMaps = opts.IncludeIdMaps,
                OmitUnusedVertices = true
            };
        }

        static void PartitionByGroup(DMesh3 mesh, out int[] sortedGroupIds, out int[] groupOffsets, out int[] groupedTids)
        {
            int nt = mesh.TriangleCount;
            int maxTid = mesh.MaxTriangleID;
            RefCountVector tref = mesh.TrianglesRefCounts;
            DVector<int> gBuf = mesh.GroupsBuffer;

            var countsByGroup = new Dictionary<int, int>();
            for (int tid = 0; tid < maxTid; ++tid) {
                if (!tref.isValidUnsafe(tid))
                    continue;
                int g = gBuf[tid];
                countsByGroup.TryGetValue(g, out int c);
                countsByGroup[g] = c + 1;
            }

            int ng = countsByGroup.Count;
            sortedGroupIds = new int[ng];
            int k = 0;
            foreach (int g in countsByGroup.Keys)
                sortedGroupIds[k++] = g;
            Array.Sort(sortedGroupIds);

            var groupIndex = new Dictionary<int, int>(ng);
            groupOffsets = new int[ng + 1];
            for (int i = 0; i < ng; ++i) {
                int gid = sortedGroupIds[i];
                groupIndex[gid] = i;
                groupOffsets[i + 1] = groupOffsets[i] + countsByGroup[gid];
            }

            int[] cursor = new int[ng];
            groupedTids = new int[nt];
            for (int tid = 0; tid < maxTid; ++tid) {
                if (!tref.isValidUnsafe(tid))
                    continue;
                int gi = groupIndex[gBuf[tid]];
                groupedTids[groupOffsets[gi] + cursor[gi]++] = tid;
            }
        }

        static void WriteTriangleSoupDouble(DMesh3 mesh, double[] soup, int startIndex, bool flip, Vector3d offset)
        {
            bool hasOffset = offset.x != 0.0 || offset.y != 0.0 || offset.z != 0.0;
            DVector<double> verts = mesh.VerticesBuffer;
            DVector<int> tris = mesh.TrianglesBuffer;
            RefCountVector tref = mesh.TrianglesRefCounts;
            int maxTid = mesh.MaxTriangleID;
            int di = startIndex;
            int c1Offset = flip ? 2 : 1;
            int c2Offset = flip ? 1 : 2;
            for (int tid = 0; tid < maxTid; ++tid) {
                if (!tref.isValidUnsafe(tid))
                    continue;
                int ti = 3 * tid;
                int a = 3 * tris[ti];
                int b = 3 * tris[ti + c1Offset];
                int c = 3 * tris[ti + c2Offset];
                if (hasOffset) {
                    soup[di] = verts[a] - offset.x;
                    soup[di + 1] = verts[a + 1] - offset.y;
                    soup[di + 2] = verts[a + 2] - offset.z;
                    soup[di + 3] = verts[b] - offset.x;
                    soup[di + 4] = verts[b + 1] - offset.y;
                    soup[di + 5] = verts[b + 2] - offset.z;
                    soup[di + 6] = verts[c] - offset.x;
                    soup[di + 7] = verts[c + 1] - offset.y;
                    soup[di + 8] = verts[c + 2] - offset.z;
                } else {
                    soup[di] = verts[a];
                    soup[di + 1] = verts[a + 1];
                    soup[di + 2] = verts[a + 2];
                    soup[di + 3] = verts[b];
                    soup[di + 4] = verts[b + 1];
                    soup[di + 5] = verts[b + 2];
                    soup[di + 6] = verts[c];
                    soup[di + 7] = verts[c + 1];
                    soup[di + 8] = verts[c + 2];
                }
                di += 9;
            }
        }

        static void WriteTriangleSoupFloat(DMesh3 mesh, float[] soup, int startIndex, bool flip, Vector3d offset)
        {
            bool hasOffset = offset.x != 0.0 || offset.y != 0.0 || offset.z != 0.0;
            DVector<double> verts = mesh.VerticesBuffer;
            DVector<int> tris = mesh.TrianglesBuffer;
            RefCountVector tref = mesh.TrianglesRefCounts;
            int maxTid = mesh.MaxTriangleID;
            int di = startIndex;
            int c1Offset = flip ? 2 : 1;
            int c2Offset = flip ? 1 : 2;
            for (int tid = 0; tid < maxTid; ++tid) {
                if (!tref.isValidUnsafe(tid))
                    continue;
                int ti = 3 * tid;
                int a = 3 * tris[ti];
                int b = 3 * tris[ti + c1Offset];
                int c = 3 * tris[ti + c2Offset];
                if (hasOffset) {
                    soup[di] = (float)(verts[a] - offset.x);
                    soup[di + 1] = (float)(verts[a + 1] - offset.y);
                    soup[di + 2] = (float)(verts[a + 2] - offset.z);
                    soup[di + 3] = (float)(verts[b] - offset.x);
                    soup[di + 4] = (float)(verts[b + 1] - offset.y);
                    soup[di + 5] = (float)(verts[b + 2] - offset.z);
                    soup[di + 6] = (float)(verts[c] - offset.x);
                    soup[di + 7] = (float)(verts[c + 1] - offset.y);
                    soup[di + 8] = (float)(verts[c + 2] - offset.z);
                } else {
                    soup[di] = (float)verts[a];
                    soup[di + 1] = (float)verts[a + 1];
                    soup[di + 2] = (float)verts[a + 2];
                    soup[di + 3] = (float)verts[b];
                    soup[di + 4] = (float)verts[b + 1];
                    soup[di + 5] = (float)verts[b + 2];
                    soup[di + 6] = (float)verts[c];
                    soup[di + 7] = (float)verts[c + 1];
                    soup[di + 8] = (float)verts[c + 2];
                }
                di += 9;
            }
        }

        static void CopyDVectorToDoubleArray(DVector<double> src, int count, double[] dst, Vector3d offset, bool hasOffset)
        {
            int blockSize = src.BlockCount;
            int done = 0;
            if (!hasOffset) {
                for (int b = 0; done < count; ++b) {
                    int n = Math.Min(blockSize, count - done);
                    Array.Copy(src.RawBlock(b), 0, dst, done, n);
                    done += n;
                }
                return;
            }
            double ox = offset.x, oy = offset.y, oz = offset.z;
            for (int b = 0; done < count; ++b) {
                int n = Math.Min(blockSize, count - done);
                double[] block = src.RawBlock(b);
                int k = 0;
                int phase = done % 3;
                if (phase == 1) {
                    if (k < n) dst[done + k] = block[k++] - oy;
                    if (k < n) dst[done + k] = block[k++] - oz;
                } else if (phase == 2) {
                    if (k < n) dst[done + k] = block[k++] - oz;
                }
                while (k + 3 <= n) {
                    dst[done + k] = block[k] - ox;
                    dst[done + k + 1] = block[k + 1] - oy;
                    dst[done + k + 2] = block[k + 2] - oz;
                    k += 3;
                }
                if (k < n) {
                    dst[done + k] = block[k++] - ox;
                    if (k < n) dst[done + k] = block[k++] - oy;
                }
                done += n;
            }
        }

        static void CopyDVectorToFloatArray(DVector<double> src, int count, float[] dst, Vector3d offset, bool hasOffset)
        {
            int blockSize = src.BlockCount;
            int done = 0;
            if (!hasOffset) {
                for (int b = 0; done < count; ++b) {
                    int n = Math.Min(blockSize, count - done);
                    double[] block = src.RawBlock(b);
                    for (int k = 0; k < n; ++k)
                        dst[done + k] = (float)block[k];
                    done += n;
                }
                return;
            }
            double ox = offset.x, oy = offset.y, oz = offset.z;
            for (int b = 0; done < count; ++b) {
                int n = Math.Min(blockSize, count - done);
                double[] block = src.RawBlock(b);
                int k = 0;
                int phase = done % 3;
                if (phase == 1) {
                    if (k < n) dst[done + k] = (float)(block[k++] - oy);
                    if (k < n) dst[done + k] = (float)(block[k++] - oz);
                } else if (phase == 2) {
                    if (k < n) dst[done + k] = (float)(block[k++] - oz);
                }
                while (k + 3 <= n) {
                    dst[done + k] = (float)(block[k] - ox);
                    dst[done + k + 1] = (float)(block[k + 1] - oy);
                    dst[done + k + 2] = (float)(block[k + 2] - oz);
                    k += 3;
                }
                if (k < n) {
                    dst[done + k] = (float)(block[k++] - ox);
                    if (k < n) dst[done + k] = (float)(block[k++] - oy);
                }
                done += n;
            }
        }

        static void CopyDVectorTrianglesToArray(DVector<int> tris, int nt, int[] dst, bool flip)
        {
            int count = nt * 3;
            int blockSize = tris.BlockCount;
            int done = 0;
            if (!flip) {
                for (int b = 0; done < count; ++b) {
                    int n = Math.Min(blockSize, count - done);
                    Array.Copy(tris.RawBlock(b), 0, dst, done, n);
                    done += n;
                }
                return;
            }

            for (int t = 0; t < nt; ++t) {
                int si = 3 * t;
                dst[si] = tris[si];
                dst[si + 1] = tris[si + 2];
                dst[si + 2] = tris[si + 1];
            }
        }

        static float[] CopyDVectorFloatArray(DVector<float> src, int count)
        {
            if (count == 0)
                return Array.Empty<float>();
            float[] dst = new float[count];
            int blockSize = src.BlockCount;
            int done = 0;
            for (int b = 0; done < count; ++b) {
                int n = Math.Min(blockSize, count - done);
                Array.Copy(src.RawBlock(b), 0, dst, done, n);
                done += n;
            }
            return dst;
        }

        static int[] CopyDVectorIntArray(DVector<int> src, int count)
        {
            if (count == 0)
                return Array.Empty<int>();
            int[] dst = new int[count];
            int blockSize = src.BlockCount;
            int done = 0;
            for (int b = 0; done < count; ++b) {
                int n = Math.Min(blockSize, count - done);
                Array.Copy(src.RawBlock(b), 0, dst, done, n);
                done += n;
            }
            return dst;
        }
    }
}
