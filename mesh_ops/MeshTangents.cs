// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
#nullable enable
using System;
using System.Collections.Generic;
using System.Threading;
using g3.CoreMathPort;

namespace g3
{
    /// <summary>Result status of <see cref="MeshTangents"/>.</summary>
    public enum MeshTangentsStatus
    {
        /// <summary>Per-corner tangents and handedness signs were computed successfully.</summary>
        Success = 0,
        /// <summary>Input mesh, buffers, or optional corner attribute arrays are missing, empty, mismatched, or contain non-finite values.</summary>
        InvalidInput = 1,
        /// <summary>Computation was stopped via <see cref="MeshTangents.Cancel"/>.</summary>
        Cancelled = 2
    }

    /// <summary>UV vertical axis convention controlling tangent handedness (<c>tangent.w</c>).</summary>
    public enum UvOrigin
    {
        /// <summary>
        /// Bottom-left UV origin (<c>V = 0</c> at image bottom, <c>+V</c> points up; OpenGL / Blender / raw MikkTSpace convention).
        /// Reconstructed bitangent <c>B = sign * cross(N, T)</c> aligns with <c>+dP/dv</c>.
        /// </summary>
        BottomLeft = 0,
        /// <summary>
        /// Top-left UV origin (<c>V = 0</c> at image top, <c>+V</c> points down; glTF 2.0 / Godot / DirectX / Vulkan convention).
        /// Negates raw MikkTSpace handedness so <c>B = sign * cross(N, T)</c> aligns with image-up (<c>-dP/dv</c>),
        /// matching glTF 2.0 and OpenGL-style normal maps on top-down UVs.
        /// </summary>
        TopLeft = 1
    }

    /// <summary>
    /// Compact, render-ready vertex/index layout with vertices split along UV, normal, tangent, and handedness seams.
    /// Ready for direct upload to GPU vertex buffers (glTF, Godot, Unity, OpenGL, DirectX) or export to
    /// <see cref="CompactMeshBuffersDouble"/> / <see cref="CompactMeshBuffersFloat"/>.
    /// </summary>
    public sealed class MeshRenderLayout
    {
        /// <summary>Compact vertex positions in double precision (length <see cref="VertexCount"/>).</summary>
        public Vector3d[] Positions { get; }
        /// <summary>
        /// Compact vertex positions converted to float32 (length <see cref="VertexCount"/>).
        /// Values outside the float32 range (e.g. <c>2^540</c>) overflow to <c>±Infinity</c>; use <see cref="Positions"/> for full double range.
        /// </summary>
        public Vector3f[] PositionsF { get; }
        /// <summary>Compact unit vertex normals (length <see cref="VertexCount"/>).</summary>
        public Vector3f[] Normals { get; }
        /// <summary>Compact vertex UVs (length <see cref="VertexCount"/>).</summary>
        public Vector2f[] UVs { get; }
        /// <summary>Packed per-vertex tangents (length <c>4 * VertexCount</c>): <c>(tx, ty, tz, sign)</c> where <c>sign</c> is <c>+1</c> or <c>-1</c>.</summary>
        public float[] Tangents { get; }
        /// <summary>Compact triangle indices (length <c>3 * TriangleCount</c>).</summary>
        public int[] Indices { get; }
        /// <summary>Map from output vertex index to source <see cref="DMesh3"/> vertex ID (or source compact vertex index for buffer inputs; length <see cref="VertexCount"/>).</summary>
        public int[] SourceVertexIds { get; }
        /// <summary>Map from output triangle index to source <see cref="DMesh3"/> triangle ID (or source triangle index for buffer inputs; length <see cref="TriangleCount"/>).</summary>
        public int[] SourceTriangleIds { get; }
        /// <summary>Number of split output vertices.</summary>
        public int VertexCount => Positions.Length;
        /// <summary>Number of output triangles.</summary>
        public int TriangleCount => SourceTriangleIds.Length;

        internal MeshRenderLayout(
            Vector3d[] positions,
            Vector3f[] positionsF,
            Vector3f[] normals,
            Vector2f[] uvs,
            float[] tangents,
            int[] indices,
            int[] sourceVertexIds,
            int[] sourceTriangleIds)
        {
            Positions = positions;
            PositionsF = positionsF;
            Normals = normals;
            UVs = uvs;
            Tangents = tangents;
            Indices = indices;
            SourceVertexIds = sourceVertexIds;
            SourceTriangleIds = sourceTriangleIds;
        }

        /// <summary>
        /// Exports this split render layout as <see cref="CompactMeshBuffersDouble"/> (positions, indices, normals, UVs,
        /// and source ID maps; pair with <see cref="Tangents"/> for packed <c>float[4 * V]</c> tangents).
        /// </summary>
        public CompactMeshBuffersDouble ToCompactBuffersDouble()
        {
            int nv = VertexCount;
            int nt = TriangleCount;
            var pos = new double[checked(3 * nv)];
            var nrm = new float[checked(3 * nv)];
            var uv = new float[checked(2 * nv)];
            for (int i = 0; i < nv; ++i) {
                int p3 = 3 * i;
                Vector3d p = Positions[i];
                pos[p3] = p.x;
                pos[p3 + 1] = p.y;
                pos[p3 + 2] = p.z;
                Vector3f n = Normals[i];
                nrm[p3] = n.x;
                nrm[p3 + 1] = n.y;
                nrm[p3 + 2] = n.z;
                int p2 = 2 * i;
                Vector2f t = UVs[i];
                uv[p2] = t.x;
                uv[p2 + 1] = t.y;
            }
            var idxCopy = new int[Indices.Length];
            Array.Copy(Indices, idxCopy, Indices.Length);
            var vMapCopy = new int[SourceVertexIds.Length];
            Array.Copy(SourceVertexIds, vMapCopy, SourceVertexIds.Length);
            var tMapCopy = new int[SourceTriangleIds.Length];
            Array.Copy(SourceTriangleIds, tMapCopy, SourceTriangleIds.Length);
            return new CompactMeshBuffersDouble(pos, idxCopy, nrm, uv, null, null, nv, nt, vMapCopy, tMapCopy);
        }

        /// <summary>
        /// Exports this split render layout as <see cref="CompactMeshBuffersFloat"/> (single-precision positions, indices,
        /// normals, UVs, and source ID maps; pair with <see cref="Tangents"/> for packed <c>float[4 * V]</c> tangents).
        /// </summary>
        public CompactMeshBuffersFloat ToCompactBuffersFloat(Vector3d originOffset = default)
        {
            int nv = VertexCount;
            int nt = TriangleCount;
            var pos = new float[checked(3 * nv)];
            var nrm = new float[checked(3 * nv)];
            var uv = new float[checked(2 * nv)];
            bool hasOffset = originOffset.x != 0.0 || originOffset.y != 0.0 || originOffset.z != 0.0;
            for (int i = 0; i < nv; ++i) {
                int p3 = 3 * i;
                if (hasOffset) {
                    Vector3d p = Positions[i] - originOffset;
                    pos[p3] = (float)p.x;
                    pos[p3 + 1] = (float)p.y;
                    pos[p3 + 2] = (float)p.z;
                } else {
                    Vector3f pf = PositionsF[i];
                    pos[p3] = pf.x;
                    pos[p3 + 1] = pf.y;
                    pos[p3 + 2] = pf.z;
                }
                Vector3f n = Normals[i];
                nrm[p3] = n.x;
                nrm[p3 + 1] = n.y;
                nrm[p3 + 2] = n.z;
                int p2 = 2 * i;
                Vector2f t = UVs[i];
                uv[p2] = t.x;
                uv[p2 + 1] = t.y;
            }
            var idxCopy = new int[Indices.Length];
            Array.Copy(Indices, idxCopy, Indices.Length);
            var vMapCopy = new int[SourceVertexIds.Length];
            Array.Copy(SourceVertexIds, vMapCopy, SourceVertexIds.Length);
            var tMapCopy = new int[SourceTriangleIds.Length];
            Array.Copy(SourceTriangleIds, tMapCopy, SourceTriangleIds.Length);
            return new CompactMeshBuffersFloat(pos, idxCopy, nrm, uv, null, null, nv, nt, vMapCopy, tMapCopy);
        }
    }

    /// <summary>
    /// Computes deterministic, scale-invariant per-triangle-corner MikkTSpace tangent frames
    /// <c>(tx, ty, tz, sign)</c> following Mortensen (2008), <em>Simulation of Wrinkled Surfaces Revisited</em>.
    /// Bitangent is reconstructed in shaders as <c>B = sign * cross(N, T)</c>.
    /// Uses <see cref="DMesh3Buffers"/> for compact geometry extraction and supports both <see cref="DMesh3"/>
    /// and flat <see cref="CompactMeshBuffersDouble"/> / <see cref="CompactMeshBuffersFloat"/> inputs.
    /// </summary>
    /// <remarks>
    /// Matches reference MikkTSpace conventions:
    /// <list type="bullet">
    /// <item>Bitangent handedness sign (<c>+1</c> or <c>-1</c>) comes from the UV triangle determinant sign (<c>det &gt;= 0</c>, negated when <see cref="UvOrigin"/> is <see cref="UvOrigin.TopLeft"/> for glTF 2.0 / Godot top-down UVs), preventing sign flips on bevels or slivers whose vertex normal tilts past 90° from the geometric face normal.</item>
    /// <item>Incident triangle tangents are weighted by the interior corner angle projected onto the vertex normal plane (<c>CalcVertexAngle</c>), including collinear zero-3D-area triangles with non-zero UV area and non-zero tangent/bitangent basis.</item>
    /// <item>Corners are welded by exact 3D position into edge-connected 4-rule smooth fans matching UV, normal, and handedness across oppositely oriented shared edges, so triangle soups and attribute-split vertices match reference MikkTSpace while keeping mirrored UV seams and disconnected fans separate.</item>
    /// <item>Degenerate UV/coincident/projected corners inherit their tangent frame from a compatible valid neighbor at the same 3D position (<c>GROUP_WITH_ANY</c>), falling back to a deterministic orthonormal tangent only when isolated.</item>
    /// </list>
    /// Positions and UVs are shifted per triangle (with half-scaling near <c>double.MaxValue</c>) and scaled by exact powers
    /// of two before forming cross products and projections, so unit tangents and handedness stay finite and bit-identical
    /// across uniform power-of-two scales (including <c>2^-540</c> and <c>2^540</c>) and far-from-origin offsets.
    /// </remarks>
    public sealed class MeshTangents
    {
        // Relative threshold below which a UV or 3D triangle determinant is treated as degenerate.
        const double DegenerateAreaRelTol = 1e-15;
        // Relative threshold below which a projected tangent or averaged group tangent is treated as degenerate.
        const double DegenerateTangentRelTol = 1e-12;
        // Exact (position, normal, UV) grouping by default, matching reference MikkTSpace.
        const double DefaultGroupNormalAngleDeg = 0.0;
        const double DefaultGroupUvTolerance = 0.0;
        // Default tolerances for merging split-layout vertices in BuildRenderReadyLayout.
        const double DefaultLayoutNormalAngleDeg = 0.5;
        const double DefaultLayoutUvTolerance = 1e-6;
        const double DefaultLayoutTangentAngleDeg = 0.5;

        DMesh3? inputMesh;
        CompactMeshBuffersDouble? inputBuffersDouble;
        CompactMeshBuffersFloat? inputBuffersFloat;

        /// <summary>Input mesh (never modified). Setting this clears any previously assigned buffer input.</summary>
        public DMesh3? Mesh
        {
            get => inputMesh;
            set {
                inputMesh = value;
                if (value != null) {
                    inputBuffersDouble = null;
                    inputBuffersFloat = null;
                }
            }
        }

        /// <summary>Optional double-precision per-corner UVs (length &gt;= <c>3 * MaxTriangleID</c> for mesh input, or <c>3 * TriangleCount</c> for buffer input).</summary>
        public Vector2d[]? CornerUVs { get; set; }
        /// <summary>Optional double-precision per-corner unit normals (length &gt;= <c>3 * MaxTriangleID</c> for mesh input, or <c>3 * TriangleCount</c> for buffer input).</summary>
        public Vector3d[]? CornerNormals { get; set; }
        /// <summary>
        /// UV vertical axis convention controlling bitangent handedness sign (<c>tangent.w</c>; default <see cref="UvOrigin.BottomLeft"/>).
        /// Set to <see cref="UvOrigin.TopLeft"/> for glTF 2.0 / Godot top-down UVs so <c>B = sign * cross(N, T)</c> aligns with image-up (<c>-V</c>).
        /// </summary>
        public UvOrigin UvOrigin { get; set; } = UvOrigin.BottomLeft;
        /// <summary>UV tolerance used when grouping corners sharing a 3D position during tangent accumulation (default <c>0.0</c>, exact MikkTSpace match).</summary>
        public double UvSeamTolerance { get; set; } = DefaultGroupUvTolerance;
        /// <summary>Normal angle threshold in degrees used when grouping corners sharing a 3D position (default <c>0.0</c>, exact MikkTSpace match).</summary>
        public double NormalSeamAngleDeg { get; set; } = DefaultGroupNormalAngleDeg;
        /// <summary>When true (default), per-triangle and per-vertex passes run in parallel with bit-identical output to serial execution.</summary>
        public bool Parallel { get; set; } = true;
        /// <summary>Optional cooperative cancellation source checked periodically inside processing loops.</summary>
        public ProgressCancel? Cancel { get; set; }

        /// <summary>Status of the most recent <see cref="Compute"/> call.</summary>
        public MeshTangentsStatus Status { get; private set; } = MeshTangentsStatus.InvalidInput;
        /// <summary>Error description when <see cref="Status"/> is not <see cref="MeshTangentsStatus.Success"/>.</summary>
        public string Error { get; private set; } = string.Empty;
        /// <summary>
        /// Computed per-corner tangents indexed by <c>3 * tid + corner</c> (length <c>3 * Mesh.MaxTriangleID</c> for mesh inputs
        /// or <c>3 * TriangleCount</c> for buffer inputs). <c>w</c> holds the bitangent handedness sign (<c>+1f</c> or <c>-1f</c>).
        /// </summary>
        public Vector4f[] CornerTangents { get; private set; } = Array.Empty<Vector4f>();
        /// <summary>Double-precision corner normals used during tangent computation.</summary>
        public Vector3d[] ResolvedCornerNormals { get; private set; } = Array.Empty<Vector3d>();
        /// <summary>Double-precision corner UVs used during tangent computation.</summary>
        public Vector2d[] ResolvedCornerUVs { get; private set; } = Array.Empty<Vector2d>();
        /// <summary>Number of triangles whose UV, 3D, or projected tangent frame was degenerate and required neighbor inheritance or orthonormal fallback.</summary>
        public int DegenerateTriangleCount { get; private set; }

        DMesh3? computedMesh;
        int computedMeshTimestamp;
        CompactMeshBuffersDouble? computedBuffersDouble;
        CompactMeshBuffersFloat? computedBuffersFloat;
        double[] computedCompactPositions = Array.Empty<double>();
        int[] computedCompactIndices = Array.Empty<int>();
        int[] computedCompactToSourceVert = Array.Empty<int>();
        int[] computedCompactToSourceTri = Array.Empty<int>();
        int computedCompactVertCount;
        int computedCompactTriCount;
        int maxTriangleId;

        /// <summary>Creates a new tangent calculator for <paramref name="mesh"/>.</summary>
        public MeshTangents(DMesh3 mesh)
        {
            inputMesh = mesh;
        }

        /// <summary>Creates a new tangent calculator directly from flat double-precision <see cref="DMesh3Buffers"/>.</summary>
        public MeshTangents(CompactMeshBuffersDouble buffers)
        {
            inputBuffersDouble = buffers;
        }

        /// <summary>Creates a new tangent calculator directly from flat single-precision <see cref="DMesh3Buffers"/>.</summary>
        public MeshTangents(CompactMeshBuffersFloat buffers)
        {
            inputBuffersFloat = buffers;
        }

        /// <summary>Creates an uninitialized tangent calculator; assign <see cref="Mesh"/> or call <see cref="SetBuffers(CompactMeshBuffersDouble)"/> before <see cref="Compute"/>.</summary>
        public MeshTangents()
        {
        }

        /// <summary>Assigns a <see cref="DMesh3"/> input (clearing any previously assigned buffer input).</summary>
        public void SetMesh(DMesh3? mesh)
        {
            inputMesh = mesh;
            inputBuffersDouble = null;
            inputBuffersFloat = null;
        }

        /// <summary>Assigns a <see cref="CompactMeshBuffersDouble"/> input (clearing any previously assigned mesh or float buffer input).</summary>
        public void SetBuffers(CompactMeshBuffersDouble buffers)
        {
            inputMesh = null;
            inputBuffersDouble = buffers;
            inputBuffersFloat = null;
        }

        /// <summary>Assigns a <see cref="CompactMeshBuffersFloat"/> input (clearing any previously assigned mesh or double buffer input).</summary>
        public void SetBuffers(CompactMeshBuffersFloat buffers)
        {
            inputMesh = null;
            inputBuffersDouble = null;
            inputBuffersFloat = buffers;
        }

        /// <summary>
        /// Returns the computed tangent and handedness sign for corner <paramref name="corner"/> (0..2) of triangle <paramref name="tid"/>.
        /// Slots belonging to deleted triangle IDs within <c>[0, MaxTriangleID)</c> return <c>(0, 0, 0, 0)</c>.
        /// </summary>
        public Vector4f GetCornerTangent(int tid, int corner)
        {
            if (Status != MeshTangentsStatus.Success)
                throw new InvalidOperationException("MeshTangents has no valid result (call Compute() first).");
            if (corner < 0 || corner > 2)
                throw new ArgumentOutOfRangeException(nameof(corner), "Corner index must be 0, 1, or 2.");
            if (tid < 0 || tid >= maxTriangleId)
                throw new ArgumentOutOfRangeException(nameof(tid), "Triangle ID is outside the computed mesh range.");
            return CornerTangents[3 * tid + corner];
        }

        /// <summary>Computes per-corner MikkTSpace tangents for <see cref="Mesh"/> or the assigned compact buffers.</summary>
        /// <returns><c>true</c> if <see cref="Status"/> is <see cref="MeshTangentsStatus.Success"/>.</returns>
        public bool Compute()
        {
            ResetState();

            if (!MathUtil.IsFinite(UvSeamTolerance) || UvSeamTolerance < 0.0)
                return Fail(MeshTangentsStatus.InvalidInput, "UvSeamTolerance must be finite and non-negative.");
            if (!MathUtil.IsFinite(NormalSeamAngleDeg) || NormalSeamAngleDeg < 0.0)
                return Fail(MeshTangentsStatus.InvalidInput, "NormalSeamAngleDeg must be finite and non-negative.");
            if (UvOrigin != UvOrigin.BottomLeft && UvOrigin != UvOrigin.TopLeft)
                return Fail(MeshTangentsStatus.InvalidInput, "Unsupported UvOrigin value.");

            ProgressCancel? cancel = Cancel;
            object cancelGate = new object();
            int cancelled = 0;
            if (CheckCancelled(cancel, cancelGate, ref cancelled))
                return Fail(MeshTangentsStatus.Cancelled, "Operation cancelled.");

            bool useCornerUv = CornerUVs != null;
            bool useCornerNorm = CornerNormals != null;
            Vector2d[]? srcCornerUv = CornerUVs;
            Vector3d[]? srcCornerNorm = CornerNormals;

            DMesh3? mesh = inputMesh;
            CompactMeshBuffersDouble? bufD = inputBuffersDouble;
            CompactMeshBuffersFloat? bufF = inputBuffersFloat;

            double[] cPos;
            int[] cIdx;
            float[]? cNrm;
            float[]? cUv;
            int[] cToSrcVert;
            int[] cToSrcTri;
            int nv;
            int nt;
            int outMaxTid;

            if (mesh != null) {
                if (mesh.TriangleCount <= 0)
                    return Fail(MeshTangentsStatus.InvalidInput, "Input mesh has no triangles.");
                outMaxTid = mesh.MaxTriangleID;
                long slotCountLong = (long)outMaxTid * 3L;
                if (slotCountLong > int.MaxValue)
                    return Fail(MeshTangentsStatus.InvalidInput, "Triangle slot count exceeds Int32 range.");
                int slotCountCheck = (int)slotCountLong;
                if (!useCornerUv && !mesh.HasVertexUVs)
                    return Fail(MeshTangentsStatus.InvalidInput, "Input mesh has no vertex UVs and CornerUVs was not supplied.");
                if (useCornerUv && srcCornerUv!.Length < slotCountCheck)
                    return Fail(MeshTangentsStatus.InvalidInput, "CornerUVs length must be at least 3 * Mesh.MaxTriangleID.");
                if (useCornerNorm && srcCornerNorm!.Length < slotCountCheck)
                    return Fail(MeshTangentsStatus.InvalidInput, "CornerNormals length must be at least 3 * Mesh.MaxTriangleID.");

                CompactMeshBuffersDouble compact = DMesh3Buffers.ToCompactBuffersDouble(mesh, new MeshBufferExportOptions {
                    IncludeNormals = !useCornerNorm && mesh.HasVertexNormals,
                    IncludeUVs = !useCornerUv && mesh.HasVertexUVs,
                    IncludeColors = false,
                    IncludeFaceGroups = false,
                    IncludeIdMaps = true,
                    OmitUnusedVertices = true
                });

                cPos = compact.Positions;
                cIdx = compact.Indices;
                cNrm = compact.Normals;
                cUv = compact.UVs;
                nv = compact.VertexCount;
                nt = compact.TriangleCount;
                cToSrcVert = compact.CompactToMeshVertexId ?? IdentityArray(nv);
                cToSrcTri = compact.CompactToMeshTriangleId ?? IdentityArray(nt);
            } else if (bufD != null) {
                nv = bufD.VertexCount;
                nt = bufD.TriangleCount;
                if (nt <= 0 || nv <= 0)
                    return Fail(MeshTangentsStatus.InvalidInput, "Input buffer has no triangles.");
                if (bufD.Positions.Length < checked(3 * nv) || bufD.Indices.Length < checked(3 * nt))
                    return Fail(MeshTangentsStatus.InvalidInput, "Input buffer array lengths do not match vertex/triangle counts.");
                outMaxTid = nt;
                long slotCountLong = (long)outMaxTid * 3L;
                if (slotCountLong > int.MaxValue)
                    return Fail(MeshTangentsStatus.InvalidInput, "Triangle slot count exceeds Int32 range.");
                int slotCountCheck = (int)slotCountLong;
                if (!useCornerUv && bufD.UVs == null)
                    return Fail(MeshTangentsStatus.InvalidInput, "Input buffer has no vertex UVs and CornerUVs was not supplied.");
                if (useCornerUv && srcCornerUv!.Length < slotCountCheck)
                    return Fail(MeshTangentsStatus.InvalidInput, "CornerUVs length must be at least 3 * TriangleCount.");
                if (useCornerNorm && srcCornerNorm!.Length < slotCountCheck)
                    return Fail(MeshTangentsStatus.InvalidInput, "CornerNormals length must be at least 3 * TriangleCount.");

                cPos = bufD.Positions;
                cIdx = bufD.Indices;
                cNrm = useCornerNorm ? null : bufD.Normals;
                cUv = useCornerUv ? null : bufD.UVs;
                cToSrcVert = bufD.CompactToMeshVertexId ?? IdentityArray(nv);
                cToSrcTri = bufD.CompactToMeshTriangleId ?? IdentityArray(nt);
            } else if (bufF != null) {
                nv = bufF.VertexCount;
                nt = bufF.TriangleCount;
                if (nt <= 0 || nv <= 0)
                    return Fail(MeshTangentsStatus.InvalidInput, "Input buffer has no triangles.");
                if (bufF.Positions.Length < checked(3 * nv) || bufF.Indices.Length < checked(3 * nt))
                    return Fail(MeshTangentsStatus.InvalidInput, "Input buffer array lengths do not match vertex/triangle counts.");
                outMaxTid = nt;
                long slotCountLong = (long)outMaxTid * 3L;
                if (slotCountLong > int.MaxValue)
                    return Fail(MeshTangentsStatus.InvalidInput, "Triangle slot count exceeds Int32 range.");
                int slotCountCheck = (int)slotCountLong;
                if (!useCornerUv && bufF.UVs == null)
                    return Fail(MeshTangentsStatus.InvalidInput, "Input buffer has no vertex UVs and CornerUVs was not supplied.");
                if (useCornerUv && srcCornerUv!.Length < slotCountCheck)
                    return Fail(MeshTangentsStatus.InvalidInput, "CornerUVs length must be at least 3 * TriangleCount.");
                if (useCornerNorm && srcCornerNorm!.Length < slotCountCheck)
                    return Fail(MeshTangentsStatus.InvalidInput, "CornerNormals length must be at least 3 * TriangleCount.");

                cPos = new double[checked(3 * nv)];
                for (int i = 0; i < cPos.Length; ++i)
                    cPos[i] = bufF.Positions[i];
                cIdx = bufF.Indices;
                cNrm = useCornerNorm ? null : bufF.Normals;
                cUv = useCornerUv ? null : bufF.UVs;
                cToSrcVert = bufF.CompactToMeshVertexId ?? IdentityArray(nv);
                cToSrcTri = bufF.CompactToMeshTriangleId ?? IdentityArray(nt);
            } else {
                return Fail(MeshTangentsStatus.InvalidInput, "Input mesh is null.");
            }

            if (CheckCancelled(cancel, cancelGate, ref cancelled))
                return Fail(MeshTangentsStatus.Cancelled, "Operation cancelled.");

            int compactSlotCount = checked(3 * nt);
            int outSlotCount = checked(3 * outMaxTid);
            bool hasVertNorm = cNrm != null;

            // Validate used vertex indices, positions, UVs, and normals serially for deterministic error reporting.
            var cResolvedUVs = new Vector2d[compactSlotCount];
            for (int t = 0; t < nt; ++t) {
                if ((t & 255) == 0 && CheckCancelled(cancel, cancelGate, ref cancelled))
                    return Fail(MeshTangentsStatus.Cancelled, "Operation cancelled.");
                int cornerTid = mesh != null ? cToSrcTri[t] : t;
                int ib = 3 * t;
                for (int k = 0; k < 3; ++k) {
                    int cv = cIdx[ib + k];
                    if (cv < 0 || cv >= nv)
                        return Fail(MeshTangentsStatus.InvalidInput, "Triangle references an out-of-range vertex index.");
                    int p3 = 3 * cv;
                    if (!MathUtil.IsFinite(cPos[p3]) || !MathUtil.IsFinite(cPos[p3 + 1]) || !MathUtil.IsFinite(cPos[p3 + 2]))
                        return Fail(MeshTangentsStatus.InvalidInput, "Mesh contains non-finite vertex positions.");

                    Vector2d uv;
                    if (useCornerUv) {
                        uv = srcCornerUv![3 * cornerTid + k];
                    } else {
                        int p2 = 2 * cv;
                        uv = new Vector2d(cUv![p2], cUv[p2 + 1]);
                    }
                    if (!IsFinite(uv))
                        return Fail(MeshTangentsStatus.InvalidInput, "Mesh contains non-finite UV coordinates.");
                    cResolvedUVs[ib + k] = uv;

                    if (useCornerNorm) {
                        if (!IsFinite(srcCornerNorm![3 * cornerTid + k]))
                            return Fail(MeshTangentsStatus.InvalidInput, "CornerNormals contains non-finite values.");
                    } else if (hasVertNorm) {
                        if (!MathUtil.IsFinite(cNrm![p3]) || !MathUtil.IsFinite(cNrm[p3 + 1]) || !MathUtil.IsFinite(cNrm[p3 + 2]))
                            return Fail(MeshTangentsStatus.InvalidInput, "Mesh contains non-finite vertex normals.");
                    }
                }
            }

            // Per-triangle pass: compute scale-invariant tangent/bitangent basis, orientation sign (det >= 0),
            // face normals, scaled edges (for projected corner angles), and 3D corner angles.
            var faceNormals = new Vector3d[nt];
            var triSe01 = new Vector3d[nt];
            var triSe02 = new Vector3d[nt];
            var triSe12 = new Vector3d[nt];
            var triT = new Vector3d[nt];
            var triB = new Vector3d[nt];
            var triUvValid = new bool[nt];
            var triOrient = new bool[nt];
            var cornerAngles3d = new double[compactSlotCount];
            var triFallbackFlags = new int[nt];

            Action<int> computeTri = t => {
                if ((t & 255) == 0 && CheckCancelled(cancel, cancelGate, ref cancelled))
                    return;
                if (Volatile.Read(ref cancelled) != 0)
                    return;

                int ib = 3 * t;
                int v0 = cIdx[ib];
                int v1 = cIdx[ib + 1];
                int v2 = cIdx[ib + 2];
                Vector3d p0 = ReadVec3(cPos, v0);
                Vector3d p1 = ReadVec3(cPos, v1);
                Vector3d p2 = ReadVec3(cPos, v2);
                Vector2d uv0 = cResolvedUVs[ib];
                Vector2d uv1 = cResolvedUVs[ib + 1];
                Vector2d uv2 = cResolvedUVs[ib + 2];

                ComputeSafeTriangleEdges(p0, p1, p2, out Vector3d e01, out Vector3d e02, out Vector3d e12);

                double len01Max = MaxAbs(e01);
                double len02Max = MaxAbs(e02);
                double len12Max = MaxAbs(e12);
                double maxPosEdge = Math.Max(len01Max, Math.Max(len02Max, len12Max));
                double minPosEdge = Math.Min(len01Max, Math.Min(len02Max, len12Max));
                if (!(minPosEdge > 0.0) || !MathUtil.IsFinite(maxPosEdge)) {
                    triUvValid[t] = false;
                    triOrient[t] = true;
                    triFallbackFlags[t] = 1;
                    return;
                }

                // Shift to local triangle frame and scale by an exact power of two so all products stay in [0, 4).
                int posShift = -MathUtil.FloorLog2(maxPosEdge);
                Vector3d se01 = ScalePow2(e01, posShift);
                Vector3d se02 = ScalePow2(e02, posShift);
                Vector3d se12 = ScalePow2(e12, posShift);
                triSe01[t] = se01;
                triSe02[t] = se02;
                triSe12[t] = se12;

                // Keep zero-3D-area collinear triangles with distinct vertices flowing into UV evaluation (matching
                // reference MikkTSpace); only compute face normals and 3D corner angles when 3D area is non-zero.
                Vector3d cross = se01.Cross(se02);
                double len01 = se01.Length;
                double len02 = se02.Length;
                double crossLen = cross.Length;
                double refProd = len01 * len02;
                if (crossLen > DegenerateAreaRelTol * refProd && MathUtil.IsFinite(crossLen)) {
                    Vector3d fn = NormalizeSafe(cross);
                    faceNormals[t] = fn;

                    // 3D corner angles for scale-invariant auto-normal fallback when mesh has no normals.
                    Vector3d u01 = NormalizeSafe(se01);
                    Vector3d u02 = NormalizeSafe(se02);
                    Vector3d u12 = NormalizeSafe(se12);
                    cornerAngles3d[ib] = ComputeAngle(u01, u02);
                    cornerAngles3d[ib + 1] = ComputeAngle(-u01, u12);
                    cornerAngles3d[ib + 2] = ComputeAngle(-u02, -u12);
                }

                double maxUvCoord = Math.Max(
                    Math.Max(Math.Max(Math.Abs(uv0.x), Math.Abs(uv0.y)), Math.Max(Math.Abs(uv1.x), Math.Abs(uv1.y))),
                    Math.Max(Math.Abs(uv2.x), Math.Abs(uv2.y)));
                double du1, dv1, du2, dv2;
                bool halfUv = maxUvCoord > 0.25 * double.MaxValue;
                if (halfUv) {
                    du1 = 0.5 * uv1.x - 0.5 * uv0.x;
                    dv1 = 0.5 * uv1.y - 0.5 * uv0.y;
                    du2 = 0.5 * uv2.x - 0.5 * uv0.x;
                    dv2 = 0.5 * uv2.y - 0.5 * uv0.y;
                } else {
                    du1 = uv1.x - uv0.x;
                    dv1 = uv1.y - uv0.y;
                    du2 = uv2.x - uv0.x;
                    dv2 = uv2.y - uv0.y;
                }
                double maxUv = Math.Max(Math.Max(Math.Abs(du1), Math.Abs(dv1)), Math.Max(Math.Abs(du2), Math.Abs(dv2)));
                if (!(maxUv > 0.0) || !MathUtil.IsFinite(maxUv)) {
                    triUvValid[t] = false;
                    triOrient[t] = true;
                    triFallbackFlags[t] = 1;
                    return;
                }

                int uvShift = -MathUtil.FloorLog2(maxUv);
                double sdu1 = ScalePow2(du1, uvShift);
                double sdv1 = ScalePow2(dv1, uvShift);
                double sdu2 = ScalePow2(du2, uvShift);
                double sdv2 = ScalePow2(dv2, uvShift);

                double det = sdu1 * sdv2 - sdu2 * sdv1;
                double uvScale = Math.Max(Math.Abs(sdu1 * sdv2), Math.Abs(sdu2 * sdv1));
                if (!(Math.Abs(det) > DegenerateAreaRelTol * uvScale) || !MathUtil.IsFinite(det)) {
                    triUvValid[t] = false;
                    triOrient[t] = true;
                    triFallbackFlags[t] = 1;
                    return;
                }

                // MikkTSpace orientation (bOrient): strictly determined by UV triangle determinant sign.
                bool orient = det >= 0.0;
                double signDet = orient ? 1.0 : -1.0;
                Vector3d rawT = (sdv2 * se01 - sdv1 * se02) * signDet;
                Vector3d rawB = (sdu1 * se02 - sdu2 * se01) * signDet;
                Vector3d unitT = NormalizeSafe(rawT);
                Vector3d unitB = NormalizeSafe(rawB);
                if (unitT == Vector3d.Zero || unitB == Vector3d.Zero) {
                    triUvValid[t] = false;
                    triOrient[t] = true;
                    triFallbackFlags[t] = 1;
                    return;
                }

                triT[t] = unitT;
                triB[t] = unitB;
                triOrient[t] = orient;
                triUvValid[t] = true;
            };

            if (Parallel && nt > 64)
                gParallel.ForRange(nt, computeTri);
            else {
                for (int t = 0; t < nt; ++t)
                    computeTri(t);
            }

            if (Volatile.Read(ref cancelled) != 0)
                return Fail(MeshTangentsStatus.Cancelled, "Operation cancelled.");

            // Weld compact vertices that share an exact 3D position into deterministic position IDs so
            // triangle soups and attribute-split meshes (e.g. glTF primitives with duplicate vertices) form
            // reference MikkTSpace edge-connected 4-rule smooth fans whenever (position, normal, UV) match.
            var posIdByKey = new Dictionary<PosKey, int>(nv);
            var cvToPosId = new int[nv];
            int nPos = 0;
            for (int cv = 0; cv < nv; ++cv) {
                if ((cv & 255) == 0 && CheckCancelled(cancel, cancelGate, ref cancelled))
                    return Fail(MeshTangentsStatus.Cancelled, "Operation cancelled.");
                PosKey pk = PosKey.From(cPos, cv);
                if (!posIdByKey.TryGetValue(pk, out int pid)) {
                    pid = nPos++;
                    posIdByKey[pk] = pid;
                }
                cvToPosId[cv] = pid;
            }

            var pIdx = new int[compactSlotCount];
            var posCounts = new int[nPos];
            var edgeMap = new Dictionary<long, List<int>>(nt * 2, EdgeKeyComparer.Instance);
            for (int t = 0; t < nt; ++t) {
                if ((t & 255) == 0 && CheckCancelled(cancel, cancelGate, ref cancelled))
                    return Fail(MeshTangentsStatus.Cancelled, "Operation cancelled.");
                int ib = 3 * t;
                int a = cvToPosId[cIdx[ib]];
                int b = cvToPosId[cIdx[ib + 1]];
                int c = cvToPosId[cIdx[ib + 2]];
                pIdx[ib] = a;
                pIdx[ib + 1] = b;
                pIdx[ib + 2] = c;
                posCounts[a]++;
                posCounts[b]++;
                posCounts[c]++;
                AddEdgeTriangle(edgeMap, a, b, t);
                AddEdgeTriangle(edgeMap, b, c, t);
                AddEdgeTriangle(edgeMap, c, a, t);
            }

            var posOffsets = new int[nPos + 1];
            for (int pid = 0; pid < nPos; ++pid)
                posOffsets[pid + 1] = posOffsets[pid] + posCounts[pid];

            var cursor = new int[nPos];
            Array.Copy(posOffsets, cursor, nPos);
            var incidentSlots = new int[posOffsets[nPos]];
            for (int t = 0; t < nt; ++t) {
                if ((t & 255) == 0 && CheckCancelled(cancel, cancelGate, ref cancelled))
                    return Fail(MeshTangentsStatus.Cancelled, "Operation cancelled.");
                int ib = 3 * t;
                incidentSlots[cursor[pIdx[ib]]++] = ib;
                incidentSlots[cursor[pIdx[ib + 1]]++] = ib + 1;
                incidentSlots[cursor[pIdx[ib + 2]]++] = ib + 2;
            }

            // Compute scale-invariant angle-weighted vertex normals only when neither CornerNormals nor vertex normals exist.
            Vector3d[]? autoVertNormals = null;
            if (!useCornerNorm && !hasVertNorm) {
                autoVertNormals = ComputeScaleInvariantVertexNormals(nv, nt, cIdx, faceNormals, cornerAngles3d, cancel, cancelGate, ref cancelled);
                if (Volatile.Read(ref cancelled) != 0)
                    return Fail(MeshTangentsStatus.Cancelled, "Operation cancelled.");
            }

            // Resolve per-corner unit normals (with fallback to face normal or +Y for degenerate vertices).
            var cResolvedNormals = new Vector3d[compactSlotCount];
            for (int t = 0; t < nt; ++t) {
                if ((t & 255) == 0 && CheckCancelled(cancel, cancelGate, ref cancelled))
                    return Fail(MeshTangentsStatus.Cancelled, "Operation cancelled.");
                int cornerTid = mesh != null ? cToSrcTri[t] : t;
                int ib = 3 * t;
                Vector3d fn = faceNormals[t];
                for (int k = 0; k < 3; ++k) {
                    int cv = cIdx[ib + k];
                    Vector3d n;
                    if (useCornerNorm) {
                        n = NormalizeSafe(srcCornerNorm![3 * cornerTid + k]);
                    } else if (hasVertNorm) {
                        int p3 = 3 * cv;
                        n = NormalizeSafe(new Vector3d(cNrm![p3], cNrm[p3 + 1], cNrm[p3 + 2]));
                    } else {
                        n = autoVertNormals![cv];
                    }
                    if (n == Vector3d.Zero)
                        n = fn != Vector3d.Zero ? fn : Vector3d.AxisY;
                    cResolvedNormals[ib + k] = n;
                }
            }

            double uvTol = UvSeamTolerance;
            double normDeg = NormalSeamAngleDeg;
            double clampedNormDeg = Math.Min(180.0, normDeg);
            double normCosMin = clampedNormDeg >= 180.0 ? -1.0 : CoreMath.Cos(clampedNormDeg * MathUtil.Deg2Rad);
            bool negateHandedness = UvOrigin == UvOrigin.TopLeft;
            float fallbackSign = negateHandedness ? -1.0f : 1.0f;

            var cOutTangents = new Vector4f[compactSlotCount];

            // Resolve each unique 3D position independently: every corner slot belongs to one position bucket,
            // so parallel execution is bit-identical to serial execution.
            Action<int> resolvePosition = pid => {
                if ((pid & 255) == 0 && CheckCancelled(cancel, cancelGate, ref cancelled))
                    return;
                if (Volatile.Read(ref cancelled) != 0)
                    return;

                int start = posOffsets[pid];
                int end = posOffsets[pid + 1];
                int count = end - start;
                if (count == 0)
                    return;

                var cornerT = new Vector3d[count];
                var cornerOrient = new bool[count];
                var cornerValid = new bool[count];
                var cornerWeight = new double[count];
                var localTris = new int[count];

                for (int i = 0; i < count; ++i) {
                    int slot = incidentSlots[start + i];
                    int t = slot / 3;
                    int k = slot - 3 * t;
                    localTris[i] = t;
                    Vector3d n = cResolvedNormals[slot];

                    if (!triUvValid[t]) {
                        cornerT[i] = OrthonormalTangent(n);
                        cornerOrient[i] = true;
                        cornerValid[i] = false;
                        cornerWeight[i] = 0.0;
                        continue;
                    }

                    Vector3d projT = ProjectOrthoNormalized(triT[t], n, DegenerateTangentRelTol);
                    Vector3d projB = ProjectOrthoNormalized(triB[t], n, DegenerateTangentRelTol);
                    if (projT == Vector3d.Zero || projB == Vector3d.Zero) {
                        cornerT[i] = OrthonormalTangent(n);
                        cornerOrient[i] = true;
                        cornerValid[i] = false;
                        cornerWeight[i] = 0.0;
                        Volatile.Write(ref triFallbackFlags[t], 1);
                        continue;
                    }

                    cornerT[i] = projT;
                    cornerOrient[i] = triOrient[t];
                    cornerValid[i] = true;

                    // Mortensen (2008) CalcVertexAngle: interior angle of triangle edges projected onto vertex normal plane.
                    Vector3d eA, eB;
                    if (k == 0) {
                        eA = triSe01[t];
                        eB = triSe02[t];
                    } else if (k == 1) {
                        eA = -triSe01[t];
                        eB = triSe12[t];
                    } else {
                        eA = -triSe02[t];
                        eB = -triSe12[t];
                    }
                    Vector3d pea = ProjectOrthoNormalized(eA, n);
                    Vector3d peb = ProjectOrthoNormalized(eB, n);
                    cornerWeight[i] = (pea != Vector3d.Zero && peb != Vector3d.Zero) ? ComputeAngle(pea, peb) : 0.0;
                }

                // Edge-connected 4-rule smooth fan clustering among valid corners (with degenerate corners bridging across edges).
                var validAssigned = new bool[count];
                var degenAssigned = new bool[count];
                var validGroupNormals = new List<Vector3d>();
                var validGroupTangents = new List<Vector3d>();
                var validGroupSigns = new List<float>();

                var queue = new Queue<int>(count);
                var members = new List<int>(count);

                for (int seed = 0; seed < count; ++seed) {
                    if (!cornerValid[seed] || validAssigned[seed])
                        continue;

                    bool seedOrient = cornerOrient[seed];
                    int seedSlot = incidentSlots[start + seed];
                    Vector2d seedUv = cResolvedUVs[seedSlot];
                    Vector3d seedN = cResolvedNormals[seedSlot];

                    members.Clear();
                    queue.Clear();
                    var inThisBfs = new bool[count];
                    inThisBfs[seed] = true;
                    validAssigned[seed] = true;
                    queue.Enqueue(seed);

                    while (queue.Count > 0) {
                        int cur = queue.Dequeue();
                        members.Add(cur);
                        int curTri = localTris[cur];
                        int curSlot = incidentSlots[start + cur];
                        int curIb = 3 * curTri;
                        int curCorner = curSlot - curIb;

                        // Explore the two directed triangle half-edges incident to pid:
                        // edgeChoice == 0: forward (pid -> otherPid); edgeChoice == 1: backward (otherPid -> pid).
                        for (int edgeChoice = 0; edgeChoice < 2; ++edgeChoice) {
                            bool curForward = edgeChoice == 0;
                            int curOtherCorner = (curCorner + (curForward ? 1 : 2)) % 3;
                            int otherPid = pIdx[curIb + curOtherCorner];
                            if (otherPid == pid)
                                continue;

                            if (!edgeMap.TryGetValue(PackEdgeKey(pid, otherPid), out List<int>? adjTris))
                                continue;

                            int curOtherSlot = curIb + curOtherCorner;
                            for (int ai = 0; ai < adjTris.Count; ++ai) {
                                int nbTri = adjTris[ai];
                                if (nbTri == curTri)
                                    continue;

                                // localTris is sorted in non-decreasing triangle order; binary search locates nbTri in O(log count).
                                int jFirst = LowerBound(localTris, nbTri);
                                if (jFirst >= count || localTris[jFirst] != nbTri)
                                    continue;

                                int nbIb = 3 * nbTri;
                                for (int j = jFirst; j < count && localTris[j] == nbTri; ++j) {
                                    if (inThisBfs[j])
                                        continue;
                                    int nbSlot = incidentSlots[start + j];
                                    int nbCorner = nbSlot - nbIb;
                                    // Reference MikkTSpace pairs opposite half-edges: pid->otherPid pairs with otherPid->pid.
                                    int nbOtherCorner = (nbCorner + (curForward ? 2 : 1)) % 3;
                                    if (pIdx[nbIb + nbOtherCorner] != otherPid)
                                        continue;
                                    int nbOtherSlot = nbIb + nbOtherCorner;

                                    // 4-rule check across shared edge: both endpoints must match UV and normal,
                                    // including when cur or nb has no UV area, so degenerate triangles cannot bridge separate fans.
                                    if (!UvsWithinTolerance(cResolvedUVs[curSlot], cResolvedUVs[nbSlot], uvTol) ||
                                        !NormalsCompatible(cResolvedNormals[curSlot], cResolvedNormals[nbSlot], normDeg, normCosMin) ||
                                        !UvsWithinTolerance(cResolvedUVs[curOtherSlot], cResolvedUVs[nbOtherSlot], uvTol) ||
                                        !NormalsCompatible(cResolvedNormals[curOtherSlot], cResolvedNormals[nbOtherSlot], normDeg, normCosMin))
                                        continue;

                                    if (cornerValid[j]) {
                                        if (validAssigned[j] || cornerOrient[j] != seedOrient)
                                            continue;
                                        if (!UvsWithinTolerance(seedUv, cResolvedUVs[nbSlot], uvTol))
                                            continue;
                                        if (!NormalsCompatible(seedN, cResolvedNormals[nbSlot], normDeg, normCosMin))
                                            continue;
                                        inThisBfs[j] = true;
                                        validAssigned[j] = true;
                                        queue.Enqueue(j);
                                    } else {
                                        // GROUP_WITH_ANY: degenerate triangle joins only across a UV/normal-matched edge.
                                        if (!NormalsCompatible(seedN, cResolvedNormals[nbSlot], normDeg, normCosMin))
                                            continue;
                                        inThisBfs[j] = true;
                                        queue.Enqueue(j);
                                    }
                                }
                            }
                        }
                    }

                    // Accumulate projected-angle-weighted tangents over valid corners in ascending slot order for determinism.
                    members.Sort();
                    Vector3d sumT = Vector3d.Zero;
                    double weightSum = 0.0;
                    for (int m = 0; m < members.Count; ++m) {
                        int idx = members[m];
                        if (!cornerValid[idx])
                            continue;
                        double w = cornerWeight[idx];
                        if (w > 0.0 && MathUtil.IsFinite(w)) {
                            sumT += w * cornerT[idx];
                            weightSum += w;
                        }
                    }
                    if (!(weightSum > 0.0)) {
                        for (int m = 0; m < members.Count; ++m) {
                            int idx = members[m];
                            if (!cornerValid[idx])
                                continue;
                            sumT += cornerT[idx];
                            weightSum += 1.0;
                        }
                    }

                    Vector3d avgT = Vector3d.Zero;
                    if (weightSum > 0.0 && sumT.Length > DegenerateTangentRelTol * weightSum)
                        avgT = NormalizeSafe(sumT);

                    float sign = (seedOrient ^ negateHandedness) ? 1.0f : -1.0f;
                    if (avgT != Vector3d.Zero) {
                        validGroupNormals.Add(seedN);
                        validGroupTangents.Add(avgT);
                        validGroupSigns.Add(sign);
                    }

                    for (int m = 0; m < members.Count; ++m) {
                        int idx = members[m];
                        if (!cornerValid[idx] && degenAssigned[idx])
                            continue;
                        int slot = incidentSlots[start + idx];
                        Vector3d n = cResolvedNormals[slot];
                        Vector3d finalT = avgT != Vector3d.Zero ? ProjectOrthoNormalized(avgT, n, DegenerateTangentRelTol) : Vector3d.Zero;
                        if (finalT == Vector3d.Zero) {
                            finalT = cornerT[idx];
                            if (cornerValid[idx])
                                Volatile.Write(ref triFallbackFlags[localTris[idx]], 1);
                        }
                        if (finalT == Vector3d.Zero)
                            finalT = OrthonormalTangent(n);
                        cOutTangents[slot] = new Vector4f((float)finalT.x, (float)finalT.y, (float)finalT.z, sign);
                        if (!cornerValid[idx])
                            degenAssigned[idx] = true;
                    }
                }

                // Any remaining degenerate corner at this 3D position inherits from a compatible valid group at the same
                // 3D position (matching MikkTSpace DegenEpilogue), falling back to an orthonormal tangent only if isolated.
                for (int i = 0; i < count; ++i) {
                    if (cornerValid[i] || degenAssigned[i])
                        continue;
                    int slot = incidentSlots[start + i];
                    Vector3d n = cResolvedNormals[slot];
                    bool inherited = false;
                    for (int g = 0; g < validGroupTangents.Count; ++g) {
                        if (!NormalsCompatible(n, validGroupNormals[g], normDeg, normCosMin))
                            continue;
                        Vector3d proj = ProjectOrthoNormalized(validGroupTangents[g], n, DegenerateTangentRelTol);
                        if (proj != Vector3d.Zero) {
                            cOutTangents[slot] = new Vector4f((float)proj.x, (float)proj.y, (float)proj.z, validGroupSigns[g]);
                            degenAssigned[i] = true;
                            inherited = true;
                            break;
                        }
                    }
                    if (!inherited) {
                        Vector3d fb = OrthonormalTangent(n);
                        cOutTangents[slot] = new Vector4f((float)fb.x, (float)fb.y, (float)fb.z, fallbackSign);
                        degenAssigned[i] = true;
                    }
                }
            };

            if (Parallel && nPos > 64)
                gParallel.ForRange(nPos, resolvePosition);
            else {
                for (int pid = 0; pid < nPos; ++pid)
                    resolvePosition(pid);
            }

            if (Volatile.Read(ref cancelled) != 0)
                return Fail(MeshTangentsStatus.Cancelled, "Operation cancelled.");

            int totalDegCount = 0;
            for (int t = 0; t < nt; ++t)
                totalDegCount += triFallbackFlags[t];

            // Scatter compact results into output arrays indexed by 3 * origTid + corner.
            Vector4f[] outTangents;
            Vector3d[] outNormals;
            Vector2d[] outUVs;
            if (mesh != null) {
                outTangents = new Vector4f[outSlotCount];
                outNormals = new Vector3d[outSlotCount];
                outUVs = new Vector2d[outSlotCount];
                for (int t = 0; t < nt; ++t) {
                    int origTid = cToSrcTri[t];
                    int cb = 3 * t;
                    int ob = 3 * origTid;
                    outTangents[ob] = cOutTangents[cb];
                    outTangents[ob + 1] = cOutTangents[cb + 1];
                    outTangents[ob + 2] = cOutTangents[cb + 2];
                    outNormals[ob] = cResolvedNormals[cb];
                    outNormals[ob + 1] = cResolvedNormals[cb + 1];
                    outNormals[ob + 2] = cResolvedNormals[cb + 2];
                    outUVs[ob] = cResolvedUVs[cb];
                    outUVs[ob + 1] = cResolvedUVs[cb + 1];
                    outUVs[ob + 2] = cResolvedUVs[cb + 2];
                }
            } else {
                outTangents = cOutTangents;
                outNormals = cResolvedNormals;
                outUVs = cResolvedUVs;
            }

            CornerTangents = outTangents;
            ResolvedCornerNormals = outNormals;
            ResolvedCornerUVs = outUVs;
            DegenerateTriangleCount = totalDegCount;
            computedMesh = mesh;
            computedMeshTimestamp = mesh != null ? mesh.ShapeTimestamp : 0;
            computedBuffersDouble = bufD;
            computedBuffersFloat = bufF;
            computedCompactPositions = cPos;
            computedCompactIndices = cIdx;
            computedCompactToSourceVert = cToSrcVert;
            computedCompactToSourceTri = cToSrcTri;
            computedCompactVertCount = nv;
            computedCompactTriCount = nt;
            maxTriangleId = outMaxTid;
            Status = MeshTangentsStatus.Success;
            Error = string.Empty;
            return true;
        }

        /// <summary>
        /// Splits shared mesh vertices wherever incident triangle corners disagree on UV, normal, tangent direction,
        /// or bitangent handedness sign, producing compact GPU-ready vertex and index arrays with packed <c>float[4 * V]</c> tangents.
        /// Throws <see cref="InvalidOperationException"/> if <see cref="Compute"/> has not succeeded or the input changed since then.
        /// </summary>
        public MeshRenderLayout BuildRenderReadyLayout(
            double uvTolerance = DefaultLayoutUvTolerance,
            double normalAngleDeg = DefaultLayoutNormalAngleDeg,
            double tangentAngleDeg = DefaultLayoutTangentAngleDeg)
        {
            if (Status != MeshTangentsStatus.Success)
                throw new InvalidOperationException("MeshTangents has no valid result (call Compute() first).");
            if (computedMesh != null) {
                if (!ReferenceEquals(inputMesh, computedMesh) || inputMesh.ShapeTimestamp != computedMeshTimestamp)
                    throw new InvalidOperationException("MeshTangents input mesh was replaced or modified after Compute() (call Compute() again).");
            } else if (computedBuffersDouble != null) {
                if (!ReferenceEquals(inputBuffersDouble, computedBuffersDouble))
                    throw new InvalidOperationException("MeshTangents input buffer was replaced after Compute() (call Compute() again).");
            } else if (computedBuffersFloat != null) {
                if (!ReferenceEquals(inputBuffersFloat, computedBuffersFloat))
                    throw new InvalidOperationException("MeshTangents input buffer was replaced after Compute() (call Compute() again).");
            } else {
                throw new InvalidOperationException("MeshTangents has no valid result (call Compute() first).");
            }
            if (!MathUtil.IsFinite(uvTolerance) || uvTolerance < 0.0)
                throw new ArgumentOutOfRangeException(nameof(uvTolerance), "uvTolerance must be finite and non-negative.");
            if (!MathUtil.IsFinite(normalAngleDeg) || normalAngleDeg < 0.0)
                throw new ArgumentOutOfRangeException(nameof(normalAngleDeg), "normalAngleDeg must be finite and non-negative.");
            if (!MathUtil.IsFinite(tangentAngleDeg) || tangentAngleDeg < 0.0)
                throw new ArgumentOutOfRangeException(nameof(tangentAngleDeg), "tangentAngleDeg must be finite and non-negative.");

            int nv = computedCompactVertCount;
            int nt = computedCompactTriCount;
            double[] cPos = computedCompactPositions;
            int[] cIdx = computedCompactIndices;
            int[] cToSrcVert = computedCompactToSourceVert;
            int[] cToSrcTri = computedCompactToSourceTri;

            var incidentByCv = new List<int>[nv];
            for (int t = 0; t < nt; ++t) {
                int ib = 3 * t;
                for (int k = 0; k < 3; ++k) {
                    int cv = cIdx[ib + k];
                    List<int>? list = incidentByCv[cv];
                    if (list == null)
                        incidentByCv[cv] = list = new List<int>(6);
                    list.Add(ib + k);
                }
            }

            double clampedNormDeg = Math.Min(180.0, normalAngleDeg);
            double normCosMin = clampedNormDeg >= 180.0 ? -1.0 : CoreMath.Cos(clampedNormDeg * MathUtil.Deg2Rad);
            double clampedTanDeg = Math.Min(180.0, tangentAngleDeg);
            double tanCosMin = clampedTanDeg >= 180.0 ? -1.0 : CoreMath.Cos(clampedTanDeg * MathUtil.Deg2Rad);

            var compactSlotToOutVert = new int[3 * nt];
            for (int i = 0; i < compactSlotToOutVert.Length; ++i)
                compactSlotToOutVert[i] = -1;

            var positions = new List<Vector3d>(nv);
            var positionsF = new List<Vector3f>(nv);
            var normals = new List<Vector3f>(nv);
            var uvs = new List<Vector2f>(nv);
            var tangents = new List<float>(nv * 4);
            var sourceVertexIds = new List<int>(nv);

            bool useMeshTriIds = computedMesh != null;
            for (int cv = 0; cv < nv; ++cv) {
                List<int>? slots = incidentByCv[cv];
                if (slots == null || slots.Count == 0)
                    continue;

                Vector3d pos = ReadVec3(cPos, cv);
                int srcVid = cToSrcVert[cv];
                var clusters = new List<List<int>>();
                for (int i = 0; i < slots.Count; ++i) {
                    int cSlotA = slots[i];
                    int oSlotA = useMeshTriIds ? 3 * cToSrcTri[cSlotA / 3] + (cSlotA % 3) : cSlotA;
                    Vector2d uvA = ResolvedCornerUVs[oSlotA];
                    Vector3d nA = ResolvedCornerNormals[oSlotA];
                    Vector4f tA = CornerTangents[oSlotA];
                    Vector3d tvA = new Vector3d(tA.x, tA.y, tA.z);

                    int matched = -1;
                    for (int c = 0; c < clusters.Count; ++c) {
                        List<int> cl = clusters[c];
                        bool compat = true;
                        for (int j = 0; j < cl.Count; ++j) {
                            int cSlotB = cl[j];
                            int oSlotB = useMeshTriIds ? 3 * cToSrcTri[cSlotB / 3] + (cSlotB % 3) : cSlotB;
                            Vector4f tB = CornerTangents[oSlotB];
                            if (tA.w != tB.w) {
                                compat = false;
                                break;
                            }
                            if (!UvsWithinTolerance(uvA, ResolvedCornerUVs[oSlotB], uvTolerance)) {
                                compat = false;
                                break;
                            }
                            if (!NormalsCompatible(nA, ResolvedCornerNormals[oSlotB], normalAngleDeg, normCosMin)) {
                                compat = false;
                                break;
                            }
                            Vector3d tvB = new Vector3d(tB.x, tB.y, tB.z);
                            if (!NormalsCompatible(tvA, tvB, tangentAngleDeg, tanCosMin)) {
                                compat = false;
                                break;
                            }
                        }
                        if (compat) {
                            matched = c;
                            break;
                        }
                    }

                    if (matched < 0)
                        clusters.Add(new List<int> { cSlotA });
                    else
                        clusters[matched].Add(cSlotA);
                }

                for (int c = 0; c < clusters.Count; ++c) {
                    List<int> cl = clusters[c];
                    int outVid = positions.Count;
                    positions.Add(pos);
                    positionsF.Add(new Vector3f((float)pos.x, (float)pos.y, (float)pos.z));
                    sourceVertexIds.Add(srcVid);

                    Vector2d sumUv = Vector2d.Zero;
                    Vector3d sumN = Vector3d.Zero;
                    Vector3d sumT = Vector3d.Zero;
                    int firstOSlot = useMeshTriIds ? 3 * cToSrcTri[cl[0] / 3] + (cl[0] % 3) : cl[0];
                    float sign = CornerTangents[firstOSlot].w >= 0.0f ? 1.0f : -1.0f;

                    for (int j = 0; j < cl.Count; ++j) {
                        int cSlot = cl[j];
                        int oSlot = useMeshTriIds ? 3 * cToSrcTri[cSlot / 3] + (cSlot % 3) : cSlot;
                        compactSlotToOutVert[cSlot] = outVid;
                        sumUv += ResolvedCornerUVs[oSlot];
                        sumN += ResolvedCornerNormals[oSlot];
                        Vector4f tf = CornerTangents[oSlot];
                        sumT += new Vector3d(tf.x, tf.y, tf.z);
                    }

                    Vector2d avgUv = sumUv / cl.Count;
                    Vector3d avgN = NormalizeSafe(sumN);
                    if (avgN == Vector3d.Zero)
                        avgN = ResolvedCornerNormals[firstOSlot];
                    Vector3d avgT = ProjectOrthoNormalized(sumT, avgN);
                    if (avgT == Vector3d.Zero)
                        avgT = OrthonormalTangent(avgN);

                    uvs.Add(new Vector2f((float)avgUv.x, (float)avgUv.y));
                    normals.Add(new Vector3f((float)avgN.x, (float)avgN.y, (float)avgN.z));
                    tangents.Add((float)avgT.x);
                    tangents.Add((float)avgT.y);
                    tangents.Add((float)avgT.z);
                    tangents.Add(sign);
                }
            }

            var indices = new int[nt * 3];
            var srcTriCopy = new int[nt];
            for (int t = 0; t < nt; ++t) {
                int ib = 3 * t;
                indices[ib] = compactSlotToOutVert[ib];
                indices[ib + 1] = compactSlotToOutVert[ib + 1];
                indices[ib + 2] = compactSlotToOutVert[ib + 2];
                srcTriCopy[t] = cToSrcTri[t];
            }

            return new MeshRenderLayout(
                positions.ToArray(),
                positionsF.ToArray(),
                normals.ToArray(),
                uvs.ToArray(),
                tangents.ToArray(),
                indices,
                sourceVertexIds.ToArray(),
                srcTriCopy);
        }

        void ResetState()
        {
            Status = MeshTangentsStatus.InvalidInput;
            Error = string.Empty;
            CornerTangents = Array.Empty<Vector4f>();
            ResolvedCornerNormals = Array.Empty<Vector3d>();
            ResolvedCornerUVs = Array.Empty<Vector2d>();
            DegenerateTriangleCount = 0;
            computedMesh = null;
            computedMeshTimestamp = 0;
            computedBuffersDouble = null;
            computedBuffersFloat = null;
            computedCompactPositions = Array.Empty<double>();
            computedCompactIndices = Array.Empty<int>();
            computedCompactToSourceVert = Array.Empty<int>();
            computedCompactToSourceTri = Array.Empty<int>();
            computedCompactVertCount = 0;
            computedCompactTriCount = 0;
            maxTriangleId = 0;
        }

        bool Fail(MeshTangentsStatus status, string error)
        {
            ResetState();
            Status = status;
            Error = error;
            return false;
        }

        internal readonly struct PosKey : IEquatable<PosKey>
        {
            public readonly long X;
            public readonly long Y;
            public readonly long Z;

            PosKey(long x, long y, long z)
            {
                X = x;
                Y = y;
                Z = z;
            }

            public static PosKey From(double[] positions, int cv)
            {
                int p3 = 3 * cv;
                return new PosKey(NormBits(positions[p3]), NormBits(positions[p3 + 1]), NormBits(positions[p3 + 2]));
            }

            static long NormBits(double v) => v == 0.0 ? 0L : BitConverter.DoubleToInt64Bits(v);

            public bool Equals(PosKey other) => X == other.X && Y == other.Y && Z == other.Z;
            public override bool Equals(object? obj) => obj is PosKey other && Equals(other);
            public override int GetHashCode()
            {
                unchecked {
                    int h = (int)(X ^ (X >> 32));
                    h = (h * 397) ^ (int)(Y ^ (Y >> 32));
                    h = (h * 397) ^ (int)(Z ^ (Z >> 32));
                    return h;
                }
            }
        }

        static long PackEdgeKey(int a, int b)
        {
            long lo = a < b ? a : b;
            long hi = a < b ? b : a;
            return (lo << 32) | (hi & 0xFFFFFFFFL);
        }

        static void AddEdgeTriangle(Dictionary<long, List<int>> edgeMap, int a, int b, int t)
        {
            if (a == b)
                return;
            long key = PackEdgeKey(a, b);
            if (!edgeMap.TryGetValue(key, out List<int>? list)) {
                list = new List<int>(2);
                edgeMap[key] = list;
            }
            list.Add(t);
        }

        static int LowerBound(int[] sorted, int target)
        {
            int lo = 0;
            int hi = sorted.Length;
            while (lo < hi) {
                int mid = lo + ((hi - lo) >> 1);
                if (sorted[mid] < target)
                    lo = mid + 1;
                else
                    hi = mid;
            }
            return lo;
        }

        static Vector3d ReadVec3(double[] arr, int v)
        {
            int p3 = 3 * v;
            return new Vector3d(arr[p3], arr[p3 + 1], arr[p3 + 2]);
        }

        static int[] IdentityArray(int length)
        {
            var a = new int[length];
            for (int i = 0; i < length; ++i)
                a[i] = i;
            return a;
        }

        static Vector3d[] ComputeScaleInvariantVertexNormals(
            int nv,
            int nt,
            int[] indices,
            Vector3d[] faceNormals,
            double[] cornerAngles,
            ProgressCancel? cancel,
            object cancelGate,
            ref int cancelled)
        {
            var accum = new Vector3d[nv];
            for (int t = 0; t < nt; ++t) {
                if ((t & 255) == 0 && CheckCancelled(cancel, cancelGate, ref cancelled))
                    return Array.Empty<Vector3d>();
                Vector3d fn = faceNormals[t];
                if (fn == Vector3d.Zero)
                    continue;
                int ib = 3 * t;
                double w0 = cornerAngles[ib];
                double w1 = cornerAngles[ib + 1];
                double w2 = cornerAngles[ib + 2];
                if (w0 > 0.0 && MathUtil.IsFinite(w0)) accum[indices[ib]] += w0 * fn;
                if (w1 > 0.0 && MathUtil.IsFinite(w1)) accum[indices[ib + 1]] += w1 * fn;
                if (w2 > 0.0 && MathUtil.IsFinite(w2)) accum[indices[ib + 2]] += w2 * fn;
            }
            for (int cv = 0; cv < nv; ++cv)
                accum[cv] = NormalizeSafe(accum[cv]);
            return accum;
        }

        static bool NormalsCompatible(Vector3d a, Vector3d b, double angleDeg, double cosMin)
        {
            if (angleDeg >= 180.0)
                return true;
            if (angleDeg == 0.0)
                return a.x == b.x && a.y == b.y && a.z == b.z;
            return a.Dot(b) >= cosMin;
        }

        static bool UvsWithinTolerance(Vector2d a, Vector2d b, double tol)
        {
            if (double.IsPositiveInfinity(tol))
                return true;
            if (tol == 0.0)
                return a.x == b.x && a.y == b.y;
            double maxCoord = Math.Max(Math.Max(Math.Abs(a.x), Math.Abs(b.x)), Math.Max(Math.Abs(a.y), Math.Abs(b.y)));
            if (maxCoord > 0.25 * double.MaxValue) {
                double hx = Math.Abs(0.5 * a.x - 0.5 * b.x);
                double hy = Math.Abs(0.5 * a.y - 0.5 * b.y);
                double htol = 0.5 * tol;
                if (hx > htol || hy > htol)
                    return false;
                if (htol == 0.0)
                    return hx == 0.0 && hy == 0.0;
                double hsx = hx / htol;
                double hsy = hy / htol;
                return hsx * hsx + hsy * hsy <= 1.0;
            }
            double ax = Math.Abs(a.x - b.x);
            double ay = Math.Abs(a.y - b.y);
            if (ax > tol || ay > tol)
                return false;
            double sx = ax / tol;
            double sy = ay / tol;
            return sx * sx + sy * sy <= 1.0;
        }

        internal static void ComputeSafeTriangleEdges(
            Vector3d p0, Vector3d p1, Vector3d p2, out Vector3d e01, out Vector3d e02, out Vector3d e12)
        {
            double maxCoord = Math.Max(MaxAbs(p0), Math.Max(MaxAbs(p1), MaxAbs(p2)));
            if (maxCoord > 0.25 * double.MaxValue) {
                Vector3d h0 = new Vector3d(0.5 * p0.x, 0.5 * p0.y, 0.5 * p0.z);
                Vector3d h1 = new Vector3d(0.5 * p1.x, 0.5 * p1.y, 0.5 * p1.z);
                Vector3d h2 = new Vector3d(0.5 * p2.x, 0.5 * p2.y, 0.5 * p2.z);
                e01 = h1 - h0;
                e02 = h2 - h0;
                e12 = h2 - h1;
            } else {
                e01 = p1 - p0;
                e02 = p2 - p0;
                e12 = p2 - p1;
            }
        }

        internal static Vector3d ComputeTriangleFaceNormal(Vector3d p0, Vector3d p1, Vector3d p2)
        {
            ComputeSafeTriangleEdges(p0, p1, p2, out Vector3d e01, out Vector3d e02, out _);
            double maxEdge = Math.Max(MaxAbs(e01), MaxAbs(e02));
            if (!(maxEdge > 0.0) || !MathUtil.IsFinite(maxEdge))
                return Vector3d.Zero;
            int shift = -MathUtil.FloorLog2(maxEdge);
            Vector3d se01 = ScalePow2(e01, shift);
            Vector3d se02 = ScalePow2(e02, shift);
            return NormalizeSafe(se01.Cross(se02));
        }

        static double ComputeAngle(Vector3d u, Vector3d v)
        {
            double sinA = u.Cross(v).Length;
            double cosA = u.Dot(v);
            return CoreMath.Atan2(sinA, cosA);
        }

        static bool CheckCancelled(ProgressCancel? cancel, object cancelGate, ref int cancelled)
        {
            if (cancel == null)
                return false;
            if (Volatile.Read(ref cancelled) != 0)
                return true;
            lock (cancelGate) {
                if (Volatile.Read(ref cancelled) != 0)
                    return true;
                if (cancel.Cancelled()) {
                    Volatile.Write(ref cancelled, 1);
                    return true;
                }
            }
            return false;
        }

        internal static bool IsFinite(Vector3d v)
        {
            return MathUtil.IsFinite(v.x) && MathUtil.IsFinite(v.y) && MathUtil.IsFinite(v.z);
        }

        internal static bool IsFinite(Vector2d v)
        {
            return MathUtil.IsFinite(v.x) && MathUtil.IsFinite(v.y);
        }

        internal static double MaxAbs(Vector3d v)
        {
            return Math.Max(Math.Abs(v.x), Math.Max(Math.Abs(v.y), Math.Abs(v.z)));
        }

        internal static double ScalePow2(double x, int shift)
        {
            if (x == 0.0 || shift == 0)
                return x;
            while (shift > 512) {
                x *= BitConverter.Int64BitsToDouble((long)(1023 + 512) << 52);
                shift -= 512;
            }
            while (shift < -512) {
                x *= BitConverter.Int64BitsToDouble((long)(1023 - 512) << 52);
                shift += 512;
            }
            return x * BitConverter.Int64BitsToDouble((long)(shift + 1023) << 52);
        }

        internal static Vector3d ScalePow2(Vector3d v, int shift)
        {
            return new Vector3d(ScalePow2(v.x, shift), ScalePow2(v.y, shift), ScalePow2(v.z, shift));
        }

        internal static Vector3d NormalizeSafe(Vector3d v)
        {
            if (!IsFinite(v))
                return Vector3d.Zero;
            double m = MaxAbs(v);
            if (!(m > 0.0) || !MathUtil.IsFinite(m))
                return Vector3d.Zero;
            Vector3d s = ScalePow2(v, -MathUtil.FloorLog2(m));
            double len = s.Length;
            if (!(len > 0.0) || !MathUtil.IsFinite(len))
                return Vector3d.Zero;
            Vector3d u = s / len;
            return IsFinite(u) ? u : Vector3d.Zero;
        }

        internal static Vector3d ProjectOrthoNormalized(Vector3d v, Vector3d unitNormal, double minProjectedLength = 0.0)
        {
            Vector3d p = v - unitNormal * v.Dot(unitNormal);
            if (!IsFinite(p))
                return Vector3d.Zero;
            if (minProjectedLength > 0.0 && p.Length <= minProjectedLength)
                return Vector3d.Zero;
            Vector3d u = NormalizeSafe(p);
            if (u == Vector3d.Zero)
                return Vector3d.Zero;
            // Second Gram-Schmidt pass removes rounding drift near 90-degree projections.
            if (Math.Abs(u.Dot(unitNormal)) > 1e-14) {
                Vector3d p2 = u - unitNormal * u.Dot(unitNormal);
                Vector3d u2 = NormalizeSafe(p2);
                if (u2 != Vector3d.Zero)
                    return u2;
            }
            return u;
        }

        internal static Vector3d OrthonormalTangent(Vector3d unitNormal)
        {
            Vector3d refAxis = Math.Abs(unitNormal.x) < 0.9 ? Vector3d.AxisX : Vector3d.AxisY;
            Vector3d t = ProjectOrthoNormalized(refAxis, unitNormal);
            return t != Vector3d.Zero ? t : Vector3d.AxisZ;
        }
    }
}
