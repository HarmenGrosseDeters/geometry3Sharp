#nullable enable
using System;
using System.Collections.Generic;
using System.Runtime.CompilerServices;

namespace g3
{
    /// <summary>
    /// Outcome status of importing flat polygon buffers into a <see cref="DPolyMesh"/>.
    /// </summary>
    public enum PolyMeshBufferImportStatus
    {
        /// <summary>Input buffers were non-empty and imported into a valid <see cref="DPolyMesh"/>.</summary>
        Success = 0,
        /// <summary>Input buffers were empty; an empty <see cref="DPolyMesh"/> was produced.</summary>
        Empty = 1,
        /// <summary>Input buffers were null, had mismatched lengths, invalid CSR offsets, faces with fewer than 3 vertices, or repeated vertices within a face.</summary>
        InvalidInput = 2,
        /// <summary>Coordinates or <c>originOffset</c> contained NaN or Infinity.</summary>
        NonFiniteCoordinates = 3,
        /// <summary>At least one face vertex index was negative or greater than or equal to the vertex count.</summary>
        IndexOutOfRange = 4
    }

    /// <summary>
    /// Result returned by <see cref="DPolyMeshBuffers"/> import methods. Never throws on invalid polygon buffers.
    /// </summary>
    public sealed class PolyMeshBufferImportResult
    {
        /// <summary>Initializes a new <see cref="PolyMeshBufferImportResult"/>.</summary>
        internal PolyMeshBufferImportResult(PolyMeshBufferImportStatus status, DPolyMesh? mesh, string error)
        {
            Status = status;
            Mesh = mesh;
            Error = error;
        }

        /// <summary>Import outcome status.</summary>
        public PolyMeshBufferImportStatus Status { get; }

        /// <summary>True when <see cref="Status"/> is <see cref="PolyMeshBufferImportStatus.Success"/> or <see cref="PolyMeshBufferImportStatus.Empty"/>.</summary>
        public bool Succeeded => Status == PolyMeshBufferImportStatus.Success || Status == PolyMeshBufferImportStatus.Empty;

        /// <summary>Imported polygon mesh when <see cref="Succeeded"/> is true; otherwise <c>null</c>.</summary>
        public DPolyMesh? Mesh { get; }

        /// <summary>Diagnostic message describing why import failed, or empty string on success.</summary>
        public string Error { get; }
    }

    /// <summary>
    /// Compact flat polygon mesh buffers with double-precision vertex positions and CSR face offsets.
    /// </summary>
    public sealed class CompactPolyMeshBuffersDouble
    {
        /// <summary>Initializes a new <see cref="CompactPolyMeshBuffersDouble"/>.</summary>
        internal CompactPolyMeshBuffersDouble(
            double[] positions,
            int[] faceOffsets,
            int[] faceIndices,
            int[] faceGroups,
            int vertexCount,
            int faceCount)
        {
            Positions = positions;
            FaceOffsets = faceOffsets;
            FaceIndices = faceIndices;
            FaceGroups = faceGroups;
            VertexCount = vertexCount;
            FaceCount = faceCount;
        }

        /// <summary>Packed vertex positions <c>(x, y, z)</c> of length <c>3 * VertexCount</c>.</summary>
        public double[] Positions { get; }

        /// <summary>CSR face start offsets of length <c>FaceCount + 1</c>; face <c>f</c> spans <c>FaceIndices[FaceOffsets[f] .. FaceOffsets[f + 1])</c>.</summary>
        public int[] FaceOffsets { get; }

        /// <summary>Concatenated vertex indices of all polygon faces.</summary>
        public int[] FaceIndices { get; }

        /// <summary>Per-face group IDs of length <c>FaceCount</c>.</summary>
        public int[] FaceGroups { get; }

        /// <summary>Number of vertices in <see cref="Positions"/>.</summary>
        public int VertexCount { get; }

        /// <summary>Number of polygon faces.</summary>
        public int FaceCount { get; }
    }

    /// <summary>
    /// Compact flat polygon mesh buffers with single-precision vertex positions and CSR face offsets.
    /// </summary>
    public sealed class CompactPolyMeshBuffersFloat
    {
        /// <summary>Initializes a new <see cref="CompactPolyMeshBuffersFloat"/>.</summary>
        internal CompactPolyMeshBuffersFloat(
            float[] positions,
            int[] faceOffsets,
            int[] faceIndices,
            int[] faceGroups,
            int vertexCount,
            int faceCount)
        {
            Positions = positions;
            FaceOffsets = faceOffsets;
            FaceIndices = faceIndices;
            FaceGroups = faceGroups;
            VertexCount = vertexCount;
            FaceCount = faceCount;
        }

        /// <summary>Packed vertex positions <c>(x, y, z)</c> of length <c>3 * VertexCount</c>.</summary>
        public float[] Positions { get; }

        /// <summary>CSR face start offsets of length <c>FaceCount + 1</c>; face <c>f</c> spans <c>FaceIndices[FaceOffsets[f] .. FaceOffsets[f + 1])</c>.</summary>
        public int[] FaceOffsets { get; }

        /// <summary>Concatenated vertex indices of all polygon faces.</summary>
        public int[] FaceIndices { get; }

        /// <summary>Per-face group IDs of length <c>FaceCount</c>.</summary>
        public int[] FaceGroups { get; }

        /// <summary>Number of vertices in <see cref="Positions"/>.</summary>
        public int VertexCount { get; }

        /// <summary>Number of polygon faces.</summary>
        public int FaceCount { get; }
    }

    /// <summary>
    /// Fast flat-buffer import and export bridge for <see cref="DPolyMesh"/> (quads and general n-gons),
    /// including direct triangulated export via <see cref="DPolyMesh.ToDMesh3"/> and <see cref="DMesh3Buffers"/>.
    /// </summary>
    public static class DPolyMeshBuffers
    {
        // ---------------- Import (array overloads) ----------------

        /// <summary>
        /// Imports double-precision vertex positions and CSR polygon face buffers into a <see cref="DPolyMesh"/>.
        /// Never throws on invalid buffers; check <see cref="PolyMeshBufferImportResult.Status"/>.
        /// </summary>
        public static PolyMeshBufferImportResult FromPolygonBuffers(
            double[] positions,
            int[] faceOffsets,
            int[] faceIndices,
            int[]? faceGroups = null,
            bool flipWinding = false,
            bool rejectNonFinite = true,
            Vector3d originOffset = default)
        {
            if (positions == null)
                return Fail(PolyMeshBufferImportStatus.InvalidInput, "positions buffer is null.");
            if (faceOffsets == null)
                return Fail(PolyMeshBufferImportStatus.InvalidInput, "faceOffsets buffer is null.");
            if (faceIndices == null)
                return Fail(PolyMeshBufferImportStatus.InvalidInput, "faceIndices buffer is null.");

            if (positions.Length % 3 != 0)
                return Fail(PolyMeshBufferImportStatus.InvalidInput, "positions length (" + positions.Length + ") must be a multiple of 3.");

            if (rejectNonFinite && (!IsFinite(originOffset.x) || !IsFinite(originOffset.y) || !IsFinite(originOffset.z)))
                return Fail(PolyMeshBufferImportStatus.NonFiniteCoordinates, "originOffset contains non-finite coordinates.");

            if (positions.Length == 0 && faceIndices.Length == 0
                && (faceOffsets.Length == 0 || (faceOffsets.Length == 1 && faceOffsets[0] == 0))
                && (faceGroups == null || faceGroups.Length == 0)) {
                return new PolyMeshBufferImportResult(PolyMeshBufferImportStatus.Empty, new DPolyMesh(), string.Empty);
            }

            if (faceOffsets.Length == 0)
                return Fail(PolyMeshBufferImportStatus.InvalidInput, "faceOffsets must contain at least one element.");

            int nv = positions.Length / 3;
            int faceCount = faceOffsets.Length - 1;
            if (faceGroups != null && faceGroups.Length != faceCount)
                return Fail(PolyMeshBufferImportStatus.InvalidInput, "faceGroups length (" + faceGroups.Length + ") must equal faceCount (" + faceCount + ").");

            if (rejectNonFinite) {
                string? nfErr = CheckFiniteDouble(positions, originOffset);
                if (nfErr != null)
                    return Fail(PolyMeshBufferImportStatus.NonFiniteCoordinates, nfErr);
            }

            string? topoErr = ValidateFaces(nv, faceOffsets, faceIndices, faceCount, out PolyMeshBufferImportStatus errStatus);
            if (topoErr != null)
                return Fail(errStatus, topoErr);

            double[] posDoubles = ShiftDoublePositions(positions, originOffset);
            return BuildPolyMesh(posDoubles, nv, faceOffsets, faceIndices, faceGroups, faceCount, flipWinding);
        }

        /// <summary>
        /// Imports single-precision vertex positions and CSR polygon face buffers into a <see cref="DPolyMesh"/>.
        /// Never throws on invalid buffers; check <see cref="PolyMeshBufferImportResult.Status"/>.
        /// </summary>
        public static PolyMeshBufferImportResult FromPolygonBuffers(
            float[] positions,
            int[] faceOffsets,
            int[] faceIndices,
            int[]? faceGroups = null,
            bool flipWinding = false,
            bool rejectNonFinite = true,
            Vector3d originOffset = default)
        {
            if (positions == null)
                return Fail(PolyMeshBufferImportStatus.InvalidInput, "positions buffer is null.");
            if (faceOffsets == null)
                return Fail(PolyMeshBufferImportStatus.InvalidInput, "faceOffsets buffer is null.");
            if (faceIndices == null)
                return Fail(PolyMeshBufferImportStatus.InvalidInput, "faceIndices buffer is null.");

            if (positions.Length % 3 != 0)
                return Fail(PolyMeshBufferImportStatus.InvalidInput, "positions length (" + positions.Length + ") must be a multiple of 3.");

            if (rejectNonFinite && (!IsFinite(originOffset.x) || !IsFinite(originOffset.y) || !IsFinite(originOffset.z)))
                return Fail(PolyMeshBufferImportStatus.NonFiniteCoordinates, "originOffset contains non-finite coordinates.");

            if (positions.Length == 0 && faceIndices.Length == 0
                && (faceOffsets.Length == 0 || (faceOffsets.Length == 1 && faceOffsets[0] == 0))
                && (faceGroups == null || faceGroups.Length == 0)) {
                return new PolyMeshBufferImportResult(PolyMeshBufferImportStatus.Empty, new DPolyMesh(), string.Empty);
            }

            if (faceOffsets.Length == 0)
                return Fail(PolyMeshBufferImportStatus.InvalidInput, "faceOffsets must contain at least one element.");

            int nv = positions.Length / 3;
            int faceCount = faceOffsets.Length - 1;
            if (faceGroups != null && faceGroups.Length != faceCount)
                return Fail(PolyMeshBufferImportStatus.InvalidInput, "faceGroups length (" + faceGroups.Length + ") must equal faceCount (" + faceCount + ").");

            if (rejectNonFinite) {
                string? nfErr = CheckFiniteFloat(positions, originOffset);
                if (nfErr != null)
                    return Fail(PolyMeshBufferImportStatus.NonFiniteCoordinates, nfErr);
            }

            string? topoErr = ValidateFaces(nv, faceOffsets, faceIndices, faceCount, out PolyMeshBufferImportStatus errStatus);
            if (topoErr != null)
                return Fail(errStatus, topoErr);

            double[] posDoubles = ShiftFloatPositions(positions, originOffset);
            return BuildPolyMesh(posDoubles, nv, faceOffsets, faceIndices, faceGroups, faceCount, flipWinding);
        }

#if NET8_0_OR_GREATER
        /// <summary>
        /// Imports double-precision vertex position and CSR polygon face spans into a <see cref="DPolyMesh"/>.
        /// Never throws on invalid buffers; check <see cref="PolyMeshBufferImportResult.Status"/>.
        /// </summary>
        public static PolyMeshBufferImportResult FromPolygonBuffers(
            ReadOnlySpan<double> positions,
            ReadOnlySpan<int> faceOffsets,
            ReadOnlySpan<int> faceIndices,
            ReadOnlySpan<int> faceGroups = default,
            bool flipWinding = false,
            bool rejectNonFinite = true,
            Vector3d originOffset = default)
        {
            if (positions.Length % 3 != 0)
                return Fail(PolyMeshBufferImportStatus.InvalidInput, "positions length (" + positions.Length + ") must be a multiple of 3.");

            if (rejectNonFinite && (!IsFinite(originOffset.x) || !IsFinite(originOffset.y) || !IsFinite(originOffset.z)))
                return Fail(PolyMeshBufferImportStatus.NonFiniteCoordinates, "originOffset contains non-finite coordinates.");

            if (positions.Length == 0 && faceIndices.Length == 0
                && (faceOffsets.Length == 0 || (faceOffsets.Length == 1 && faceOffsets[0] == 0))
                && faceGroups.IsEmpty) {
                return new PolyMeshBufferImportResult(PolyMeshBufferImportStatus.Empty, new DPolyMesh(), string.Empty);
            }

            if (faceOffsets.Length == 0)
                return Fail(PolyMeshBufferImportStatus.InvalidInput, "faceOffsets must contain at least one element.");

            int nv = positions.Length / 3;
            int faceCount = faceOffsets.Length - 1;
            bool hasGroups = !faceGroups.IsEmpty;
            if (hasGroups && faceGroups.Length != faceCount)
                return Fail(PolyMeshBufferImportStatus.InvalidInput, "faceGroups length (" + faceGroups.Length + ") must equal faceCount (" + faceCount + ").");

            if (rejectNonFinite) {
                string? nfErr = CheckFiniteDoubleSpan(positions, originOffset);
                if (nfErr != null)
                    return Fail(PolyMeshBufferImportStatus.NonFiniteCoordinates, nfErr);
            }

            string? topoErr = ValidateFacesSpan(nv, faceOffsets, faceIndices, faceCount, out PolyMeshBufferImportStatus errStatus);
            if (topoErr != null)
                return Fail(errStatus, topoErr);

            return BuildPolyMeshFromDoubleSpan(positions, nv, faceOffsets, faceIndices, faceGroups, hasGroups, faceCount, flipWinding, originOffset);
        }

        /// <summary>
        /// Imports single-precision vertex position and CSR polygon face spans into a <see cref="DPolyMesh"/>.
        /// Never throws on invalid buffers; check <see cref="PolyMeshBufferImportResult.Status"/>.
        /// </summary>
        public static PolyMeshBufferImportResult FromPolygonBuffers(
            ReadOnlySpan<float> positions,
            ReadOnlySpan<int> faceOffsets,
            ReadOnlySpan<int> faceIndices,
            ReadOnlySpan<int> faceGroups = default,
            bool flipWinding = false,
            bool rejectNonFinite = true,
            Vector3d originOffset = default)
        {
            if (positions.Length % 3 != 0)
                return Fail(PolyMeshBufferImportStatus.InvalidInput, "positions length (" + positions.Length + ") must be a multiple of 3.");

            if (rejectNonFinite && (!IsFinite(originOffset.x) || !IsFinite(originOffset.y) || !IsFinite(originOffset.z)))
                return Fail(PolyMeshBufferImportStatus.NonFiniteCoordinates, "originOffset contains non-finite coordinates.");

            if (positions.Length == 0 && faceIndices.Length == 0
                && (faceOffsets.Length == 0 || (faceOffsets.Length == 1 && faceOffsets[0] == 0))
                && faceGroups.IsEmpty) {
                return new PolyMeshBufferImportResult(PolyMeshBufferImportStatus.Empty, new DPolyMesh(), string.Empty);
            }

            if (faceOffsets.Length == 0)
                return Fail(PolyMeshBufferImportStatus.InvalidInput, "faceOffsets must contain at least one element.");

            int nv = positions.Length / 3;
            int faceCount = faceOffsets.Length - 1;
            bool hasGroups = !faceGroups.IsEmpty;
            if (hasGroups && faceGroups.Length != faceCount)
                return Fail(PolyMeshBufferImportStatus.InvalidInput, "faceGroups length (" + faceGroups.Length + ") must equal faceCount (" + faceCount + ").");

            if (rejectNonFinite) {
                string? nfErr = CheckFiniteFloatSpan(positions, originOffset);
                if (nfErr != null)
                    return Fail(PolyMeshBufferImportStatus.NonFiniteCoordinates, nfErr);
            }

            string? topoErr = ValidateFacesSpan(nv, faceOffsets, faceIndices, faceCount, out PolyMeshBufferImportStatus errStatus);
            if (topoErr != null)
                return Fail(errStatus, topoErr);

            return BuildPolyMeshFromFloatSpan(positions, nv, faceOffsets, faceIndices, faceGroups, hasGroups, faceCount, flipWinding, originOffset);
        }
#endif

        // ---------------- Export ----------------

        /// <summary>
        /// Exports a <see cref="DPolyMesh"/> into compact double-precision polygon buffers.
        /// </summary>
        public static CompactPolyMeshBuffersDouble ToCompactBuffersDouble(
            DPolyMesh mesh,
            bool flipWinding = false,
            Vector3d originOffset = default)
        {
            if (mesh == null) throw new ArgumentNullException(nameof(mesh));

            int nv = mesh.VertexCount;
            int nf = mesh.FaceCount;
            IReadOnlyList<double> coords = mesh.VertexCoordinates;
            IReadOnlyList<int> srcOffsets = mesh.FaceOffsets;
            IReadOnlyList<int> srcIndices = mesh.FaceIndices;
            IReadOnlyList<int> srcGroups = mesh.FaceGroups;

            bool hasOffset = originOffset.x != 0.0 || originOffset.y != 0.0 || originOffset.z != 0.0;
            double[] posOut = nv == 0 ? Array.Empty<double>() : new double[3 * nv];
            if (hasOffset) {
                for (int i = 0; i < 3 * nv; i += 3) {
                    posOut[i] = coords[i] - originOffset.x;
                    posOut[i + 1] = coords[i + 1] - originOffset.y;
                    posOut[i + 2] = coords[i + 2] - originOffset.z;
                }
            } else {
                for (int i = 0; i < 3 * nv; ++i)
                    posOut[i] = coords[i];
            }

            int[] offOut = new int[nf + 1];
            for (int i = 0; i <= nf; ++i)
                offOut[i] = srcOffsets[i];

            int nIdx = srcIndices.Count;
            int[] idxOut = nIdx == 0 ? Array.Empty<int>() : new int[nIdx];
            if (!flipWinding) {
                for (int i = 0; i < nIdx; ++i)
                    idxOut[i] = srcIndices[i];
            } else {
                for (int f = 0; f < nf; ++f) {
                    int a = offOut[f], b = offOut[f + 1];
                    if (b <= a) continue;
                    idxOut[a] = srcIndices[a];
                    for (int k = 1; k < b - a; ++k)
                        idxOut[a + k] = srcIndices[b - k];
                }
            }

            int[] grpOut = nf == 0 ? Array.Empty<int>() : new int[nf];
            for (int f = 0; f < nf; ++f)
                grpOut[f] = srcGroups[f];

            return new CompactPolyMeshBuffersDouble(posOut, offOut, idxOut, grpOut, nv, nf);
        }

        /// <summary>
        /// Exports a <see cref="DPolyMesh"/> into compact single-precision polygon buffers.
        /// Note: coordinates whose shifted values exceed <see cref="float.MaxValue"/> overflow to ±Infinity in single precision.
        /// </summary>
        public static CompactPolyMeshBuffersFloat ToCompactBuffersFloat(
            DPolyMesh mesh,
            bool flipWinding = false,
            Vector3d originOffset = default)
        {
            if (mesh == null) throw new ArgumentNullException(nameof(mesh));

            int nv = mesh.VertexCount;
            int nf = mesh.FaceCount;
            IReadOnlyList<double> coords = mesh.VertexCoordinates;
            IReadOnlyList<int> srcOffsets = mesh.FaceOffsets;
            IReadOnlyList<int> srcIndices = mesh.FaceIndices;
            IReadOnlyList<int> srcGroups = mesh.FaceGroups;

            bool hasOffset = originOffset.x != 0.0 || originOffset.y != 0.0 || originOffset.z != 0.0;
            float[] posOut = nv == 0 ? Array.Empty<float>() : new float[3 * nv];
            if (hasOffset) {
                for (int i = 0; i < 3 * nv; i += 3) {
                    posOut[i] = (float)(coords[i] - originOffset.x);
                    posOut[i + 1] = (float)(coords[i + 1] - originOffset.y);
                    posOut[i + 2] = (float)(coords[i + 2] - originOffset.z);
                }
            } else {
                for (int i = 0; i < 3 * nv; ++i)
                    posOut[i] = (float)coords[i];
            }

            int[] offOut = new int[nf + 1];
            for (int i = 0; i <= nf; ++i)
                offOut[i] = srcOffsets[i];

            int nIdx = srcIndices.Count;
            int[] idxOut = nIdx == 0 ? Array.Empty<int>() : new int[nIdx];
            if (!flipWinding) {
                for (int i = 0; i < nIdx; ++i)
                    idxOut[i] = srcIndices[i];
            } else {
                for (int f = 0; f < nf; ++f) {
                    int a = offOut[f], b = offOut[f + 1];
                    if (b <= a) continue;
                    idxOut[a] = srcIndices[a];
                    for (int k = 1; k < b - a; ++k)
                        idxOut[a + k] = srcIndices[b - k];
                }
            }

            int[] grpOut = nf == 0 ? Array.Empty<int>() : new int[nf];
            for (int f = 0; f < nf; ++f)
                grpOut[f] = srcGroups[f];

            return new CompactPolyMeshBuffersFloat(posOut, offOut, idxOut, grpOut, nv, nf);
        }

        /// <summary>
        /// Triangulates a <see cref="DPolyMesh"/> via <see cref="DPolyMesh.ToDMesh3"/> and exports compact double-precision buffers.
        /// Use the overload with <c>out int skippedFaces</c> to detect invalid or non-manifold faces skipped during conversion.
        /// </summary>
        public static CompactMeshBuffersDouble ToTriangulatedBuffersDouble(DPolyMesh mesh, MeshBufferExportOptions? options = null)
        {
            return ToTriangulatedBuffersDouble(mesh, out _, options);
        }

        /// <summary>
        /// Triangulates a <see cref="DPolyMesh"/> via <see cref="DPolyMesh.ToDMesh3"/>, reporting the number of
        /// invalid or non-manifold faces skipped during conversion in <paramref name="skippedFaces"/>, and exports compact double-precision buffers.
        /// </summary>
        public static CompactMeshBuffersDouble ToTriangulatedBuffersDouble(DPolyMesh mesh, out int skippedFaces, MeshBufferExportOptions? options = null)
        {
            if (mesh == null) throw new ArgumentNullException(nameof(mesh));
            var skipped = new List<int>();
            DMesh3 triMesh = mesh.ToDMesh3(out _, skipped);
            skippedFaces = skipped.Count;
            return DMesh3Buffers.ToCompactBuffersDouble(triMesh, options);
        }

        /// <summary>
        /// Triangulates a <see cref="DPolyMesh"/> via <see cref="DPolyMesh.ToDMesh3"/> and exports compact single-precision buffers.
        /// Note: coordinates whose shifted values exceed <see cref="float.MaxValue"/> overflow to ±Infinity in single precision.
        /// Use the overload with <c>out int skippedFaces</c> to detect invalid or non-manifold faces skipped during conversion.
        /// </summary>
        public static CompactMeshBuffersFloat ToTriangulatedBuffersFloat(DPolyMesh mesh, MeshBufferExportOptions? options = null)
        {
            return ToTriangulatedBuffersFloat(mesh, out _, options);
        }

        /// <summary>
        /// Triangulates a <see cref="DPolyMesh"/> via <see cref="DPolyMesh.ToDMesh3"/>, reporting the number of
        /// invalid or non-manifold faces skipped during conversion in <paramref name="skippedFaces"/>, and exports compact single-precision buffers.
        /// Note: coordinates whose shifted values exceed <see cref="float.MaxValue"/> overflow to ±Infinity in single precision.
        /// </summary>
        public static CompactMeshBuffersFloat ToTriangulatedBuffersFloat(DPolyMesh mesh, out int skippedFaces, MeshBufferExportOptions? options = null)
        {
            if (mesh == null) throw new ArgumentNullException(nameof(mesh));
            var skipped = new List<int>();
            DMesh3 triMesh = mesh.ToDMesh3(out _, skipped);
            skippedFaces = skipped.Count;
            return DMesh3Buffers.ToCompactBuffersFloat(triMesh, options);
        }

        // ---------------- Internal helpers ----------------

        static PolyMeshBufferImportResult Fail(PolyMeshBufferImportStatus status, string error)
        {
            return new PolyMeshBufferImportResult(status, null, error);
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static bool IsFinite(double v) => !double.IsNaN(v) && !double.IsInfinity(v);

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static bool IsFinite(float v) => !float.IsNaN(v) && !float.IsInfinity(v);

        static string? CheckFiniteDouble(double[] positions, Vector3d offset)
        {
            if (!IsFinite(offset.x) || !IsFinite(offset.y) || !IsFinite(offset.z))
                return "originOffset contains non-finite coordinates.";
            bool hasOffset = offset.x != 0.0 || offset.y != 0.0 || offset.z != 0.0;
            for (int i = 0; i < positions.Length; i += 3) {
                double x = positions[i], y = positions[i + 1], z = positions[i + 2];
                if (!IsFinite(x) || !IsFinite(y) || !IsFinite(z))
                    return "Non-finite position at vertex " + (i / 3) + ".";
                if (hasOffset && (!IsFinite(x + offset.x) || !IsFinite(y + offset.y) || !IsFinite(z + offset.z)))
                    return "Shifted position overflows to non-finite at vertex " + (i / 3) + ".";
            }
            return null;
        }

        static string? CheckFiniteFloat(float[] positions, Vector3d offset)
        {
            if (!IsFinite(offset.x) || !IsFinite(offset.y) || !IsFinite(offset.z))
                return "originOffset contains non-finite coordinates.";
            bool hasOffset = offset.x != 0.0 || offset.y != 0.0 || offset.z != 0.0;
            for (int i = 0; i < positions.Length; i += 3) {
                float x = positions[i], y = positions[i + 1], z = positions[i + 2];
                if (!IsFinite(x) || !IsFinite(y) || !IsFinite(z))
                    return "Non-finite position at vertex " + (i / 3) + ".";
                if (hasOffset && (!IsFinite(x + offset.x) || !IsFinite(y + offset.y) || !IsFinite(z + offset.z)))
                    return "Shifted position overflows to non-finite at vertex " + (i / 3) + ".";
            }
            return null;
        }

        static string? ValidateFaces(int nv, int[] faceOffsets, int[] faceIndices, int faceCount, out PolyMeshBufferImportStatus status)
        {
            status = PolyMeshBufferImportStatus.InvalidInput;
            if (faceOffsets[0] != 0)
                return "faceOffsets[0] must be 0.";
            if (faceOffsets[faceCount] != faceIndices.Length)
                return "faceOffsets[faceCount] (" + faceOffsets[faceCount] + ") must equal faceIndices length (" + faceIndices.Length + ").";

            for (int f = 0; f < faceCount; ++f) {
                int a = faceOffsets[f], b = faceOffsets[f + 1];
                if (b < a)
                    return "faceOffsets is not monotonically non-decreasing at face " + f + ".";
                if (b - a < 3)
                    return "Face " + f + " has fewer than 3 vertices (" + (b - a) + ").";
            }

            for (int i = 0; i < faceIndices.Length; ++i) {
                int v = faceIndices[i];
                if ((uint)v >= (uint)nv) {
                    status = PolyMeshBufferImportStatus.IndexOutOfRange;
                    return "Face vertex index " + v + " at slot " + i + " is out of range [0, " + nv + ").";
                }
            }

            int[] stamp = nv == 0 ? Array.Empty<int>() : new int[nv];
            for (int f = 0; f < faceCount; ++f) {
                int a = faceOffsets[f], b = faceOffsets[f + 1];
                int mark = f + 1;
                for (int k = a; k < b; ++k) {
                    int v = faceIndices[k];
                    if (stamp[v] == mark)
                        return "Face " + f + " repeats vertex index " + v + ".";
                    stamp[v] = mark;
                }
            }

            return null;
        }

#if NET8_0_OR_GREATER
        static string? CheckFiniteDoubleSpan(ReadOnlySpan<double> positions, Vector3d offset)
        {
            if (!IsFinite(offset.x) || !IsFinite(offset.y) || !IsFinite(offset.z))
                return "originOffset contains non-finite coordinates.";
            bool hasOffset = offset.x != 0.0 || offset.y != 0.0 || offset.z != 0.0;
            for (int i = 0; i < positions.Length; i += 3) {
                double x = positions[i], y = positions[i + 1], z = positions[i + 2];
                if (!IsFinite(x) || !IsFinite(y) || !IsFinite(z))
                    return "Non-finite position at vertex " + (i / 3) + ".";
                if (hasOffset && (!IsFinite(x + offset.x) || !IsFinite(y + offset.y) || !IsFinite(z + offset.z)))
                    return "Shifted position overflows to non-finite at vertex " + (i / 3) + ".";
            }
            return null;
        }

        static string? CheckFiniteFloatSpan(ReadOnlySpan<float> positions, Vector3d offset)
        {
            if (!IsFinite(offset.x) || !IsFinite(offset.y) || !IsFinite(offset.z))
                return "originOffset contains non-finite coordinates.";
            bool hasOffset = offset.x != 0.0 || offset.y != 0.0 || offset.z != 0.0;
            for (int i = 0; i < positions.Length; i += 3) {
                float x = positions[i], y = positions[i + 1], z = positions[i + 2];
                if (!IsFinite(x) || !IsFinite(y) || !IsFinite(z))
                    return "Non-finite position at vertex " + (i / 3) + ".";
                if (hasOffset && (!IsFinite(x + offset.x) || !IsFinite(y + offset.y) || !IsFinite(z + offset.z)))
                    return "Shifted position overflows to non-finite at vertex " + (i / 3) + ".";
            }
            return null;
        }

        static string? ValidateFacesSpan(int nv, ReadOnlySpan<int> faceOffsets, ReadOnlySpan<int> faceIndices, int faceCount, out PolyMeshBufferImportStatus status)
        {
            status = PolyMeshBufferImportStatus.InvalidInput;
            if (faceOffsets[0] != 0)
                return "faceOffsets[0] must be 0.";
            if (faceOffsets[faceCount] != faceIndices.Length)
                return "faceOffsets[faceCount] (" + faceOffsets[faceCount] + ") must equal faceIndices length (" + faceIndices.Length + ").";

            for (int f = 0; f < faceCount; ++f) {
                int a = faceOffsets[f], b = faceOffsets[f + 1];
                if (b < a)
                    return "faceOffsets is not monotonically non-decreasing at face " + f + ".";
                if (b - a < 3)
                    return "Face " + f + " has fewer than 3 vertices (" + (b - a) + ").";
            }

            for (int i = 0; i < faceIndices.Length; ++i) {
                int v = faceIndices[i];
                if ((uint)v >= (uint)nv) {
                    status = PolyMeshBufferImportStatus.IndexOutOfRange;
                    return "Face vertex index " + v + " at slot " + i + " is out of range [0, " + nv + ").";
                }
            }

            int[] stamp = nv == 0 ? Array.Empty<int>() : new int[nv];
            for (int f = 0; f < faceCount; ++f) {
                int a = faceOffsets[f], b = faceOffsets[f + 1];
                int mark = f + 1;
                for (int k = a; k < b; ++k) {
                    int v = faceIndices[k];
                    if (stamp[v] == mark)
                        return "Face " + f + " repeats vertex index " + v + ".";
                    stamp[v] = mark;
                }
            }

            return null;
        }

        static PolyMeshBufferImportResult BuildPolyMeshFromDoubleSpan(
            ReadOnlySpan<double> positions,
            int nv,
            ReadOnlySpan<int> faceOffsets,
            ReadOnlySpan<int> faceIndices,
            ReadOnlySpan<int> faceGroups,
            bool hasGroups,
            int faceCount,
            bool flipWinding,
            Vector3d offset)
        {
            var poly = new DPolyMesh(nv, faceCount, faceIndices.Length);
            bool hasOffset = offset.x != 0.0 || offset.y != 0.0 || offset.z != 0.0;
            if (!hasOffset) {
                for (int i = 0; i < positions.Length; i += 3)
                    poly.AppendVertex(positions[i], positions[i + 1], positions[i + 2]);
            } else {
                for (int i = 0; i < positions.Length; i += 3)
                    poly.AppendVertex(positions[i] + offset.x, positions[i + 1] + offset.y, positions[i + 2] + offset.z);
            }
            AppendFacesFromSpan(poly, faceOffsets, faceIndices, faceGroups, hasGroups, faceCount, flipWinding);
            return new PolyMeshBufferImportResult(PolyMeshBufferImportStatus.Success, poly, string.Empty);
        }

        static PolyMeshBufferImportResult BuildPolyMeshFromFloatSpan(
            ReadOnlySpan<float> positions,
            int nv,
            ReadOnlySpan<int> faceOffsets,
            ReadOnlySpan<int> faceIndices,
            ReadOnlySpan<int> faceGroups,
            bool hasGroups,
            int faceCount,
            bool flipWinding,
            Vector3d offset)
        {
            var poly = new DPolyMesh(nv, faceCount, faceIndices.Length);
            bool hasOffset = offset.x != 0.0 || offset.y != 0.0 || offset.z != 0.0;
            if (!hasOffset) {
                for (int i = 0; i < positions.Length; i += 3)
                    poly.AppendVertex(positions[i], positions[i + 1], positions[i + 2]);
            } else {
                for (int i = 0; i < positions.Length; i += 3)
                    poly.AppendVertex(positions[i] + offset.x, positions[i + 1] + offset.y, positions[i + 2] + offset.z);
            }
            AppendFacesFromSpan(poly, faceOffsets, faceIndices, faceGroups, hasGroups, faceCount, flipWinding);
            return new PolyMeshBufferImportResult(PolyMeshBufferImportStatus.Success, poly, string.Empty);
        }

        static void AppendFacesFromSpan(
            DPolyMesh poly,
            ReadOnlySpan<int> faceOffsets,
            ReadOnlySpan<int> faceIndices,
            ReadOnlySpan<int> faceGroups,
            bool hasGroups,
            int faceCount,
            bool flipWinding)
        {
            if (faceCount <= 0)
                return;

            List<int>? scratch = null;
            for (int f = 0; f < faceCount; ++f) {
                int a = faceOffsets[f], b = faceOffsets[f + 1];
                int len = b - a;
                int grp = hasGroups ? faceGroups[f] : 0;
                if (len == 3) {
                    if (!flipWinding)
                        poly.AppendTriangle(faceIndices[a], faceIndices[a + 1], faceIndices[a + 2], grp);
                    else
                        poly.AppendTriangle(faceIndices[a], faceIndices[a + 2], faceIndices[a + 1], grp);
                } else if (len == 4) {
                    if (!flipWinding)
                        poly.AppendQuad(faceIndices[a], faceIndices[a + 1], faceIndices[a + 2], faceIndices[a + 3], grp);
                    else
                        poly.AppendQuad(faceIndices[a], faceIndices[a + 3], faceIndices[a + 2], faceIndices[a + 1], grp);
                } else {
                    if (scratch == null)
                        scratch = new List<int>(len);
                    else
                        scratch.Clear();
                    scratch.Add(faceIndices[a]);
                    if (!flipWinding) {
                        for (int k = 1; k < len; ++k)
                            scratch.Add(faceIndices[a + k]);
                    } else {
                        for (int k = 1; k < len; ++k)
                            scratch.Add(faceIndices[b - k]);
                    }
                    poly.AppendFace(scratch, grp);
                }
            }
        }
#endif

        static double[] ShiftDoublePositions(double[] positions, Vector3d offset)
        {
            if (offset.x == 0.0 && offset.y == 0.0 && offset.z == 0.0)
                return positions;
            double[] dst = new double[positions.Length];
            for (int i = 0; i < positions.Length; i += 3) {
                dst[i] = positions[i] + offset.x;
                dst[i + 1] = positions[i + 1] + offset.y;
                dst[i + 2] = positions[i + 2] + offset.z;
            }
            return dst;
        }

        static double[] ShiftFloatPositions(float[] positions, Vector3d offset)
        {
            double[] dst = new double[positions.Length];
            if (offset.x == 0.0 && offset.y == 0.0 && offset.z == 0.0) {
                for (int i = 0; i < positions.Length; ++i)
                    dst[i] = positions[i];
                return dst;
            }
            for (int i = 0; i < positions.Length; i += 3) {
                dst[i] = positions[i] + offset.x;
                dst[i + 1] = positions[i + 1] + offset.y;
                dst[i + 2] = positions[i + 2] + offset.z;
            }
            return dst;
        }

        static PolyMeshBufferImportResult BuildPolyMesh(
            double[] posDoubles,
            int nv,
            int[] faceOffsets,
            int[] faceIndices,
            int[]? faceGroups,
            int faceCount,
            bool flipWinding)
        {
            var poly = new DPolyMesh(nv, faceCount, faceIndices.Length);
            if (nv > 0)
                poly.AppendVertices(posDoubles);

            if (faceCount > 0) {
                int[] counts = new int[faceCount];
                for (int f = 0; f < faceCount; ++f)
                    counts[f] = faceOffsets[f + 1] - faceOffsets[f];

                int[] idxToAdd;
                if (!flipWinding) {
                    idxToAdd = faceIndices;
                } else {
                    idxToAdd = new int[faceIndices.Length];
                    for (int f = 0; f < faceCount; ++f) {
                        int a = faceOffsets[f], b = faceOffsets[f + 1];
                        idxToAdd[a] = faceIndices[a];
                        for (int k = 1; k < b - a; ++k)
                            idxToAdd[a + k] = faceIndices[b - k];
                    }
                }

                poly.AppendFaces(counts, idxToAdd, faceGroups);
            }

            return new PolyMeshBufferImportResult(PolyMeshBufferImportStatus.Success, poly, string.Empty);
        }
    }
}
