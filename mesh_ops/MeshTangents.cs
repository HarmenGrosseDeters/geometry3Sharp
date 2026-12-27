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
        /// <summary>Input mesh or optional corner attribute arrays are missing, empty, mismatched, or contain non-finite values.</summary>
        InvalidInput = 1,
        /// <summary>Computation was stopped via <see cref="MeshTangents.Cancel"/>.</summary>
        Cancelled = 2
    }

    /// <summary>
    /// Compact, render-ready vertex/index layout with vertices split along UV, normal, tangent, and handedness seams.
    /// Ready for direct upload to GPU vertex buffers (glTF, Godot, Unity, OpenGL, DirectX).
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
        /// <summary>Map from output vertex index to source <see cref="DMesh3"/> vertex ID (length <see cref="VertexCount"/>).</summary>
        public int[] SourceVertexIds { get; }
        /// <summary>Map from output triangle index to source <see cref="DMesh3"/> triangle ID (length <see cref="TriangleCount"/>).</summary>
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
    }

    /// <summary>
    /// Computes deterministic, scale-invariant per-triangle-corner MikkTSpace tangent frames
    /// <c>(tx, ty, tz, sign)</c> following Mortensen (2008), <em>Simulation of Wrinkled Surfaces Revisited</em>.
    /// Bitangent is reconstructed in shaders as <c>B = sign * cross(N, T)</c>.
    /// Corners at a shared vertex are grouped only when their UV, normal, and bitangent handedness match,
    /// preserving mirrored UV seams without tangent cancellation.
    /// </summary>
    /// <remarks>
    /// Positions and UVs are shifted per triangle (with half-scaling near <c>double.MaxValue</c>) and scaled by exact powers
    /// of two before forming cross products and projections, so unit tangents and handedness stay finite and bit-identical
    /// across uniform power-of-two scales (including <c>2^-540</c> and <c>2^540</c>) and far-from-origin offsets.
    /// Equivalence grouping clusters corners per vertex in ascending <c>(tid, corner)</c> order (non-transitive,
    /// deterministic for a fixed mesh topology) and handles bowtie or non-adjacent fans per vertex.
    /// Degenerate UV, 3D, or near-parallel projected frames receive a deterministic orthonormal fallback tangent with zero NaNs.
    /// </remarks>
    public sealed class MeshTangents
    {
        // Relative threshold below which a UV or 3D triangle determinant is treated as degenerate.
        const double DegenerateAreaRelTol = 1e-15;
        // Relative threshold below which a projected tangent or averaged group tangent is treated as degenerate.
        const double DegenerateTangentRelTol = 1e-12;
        // Relative cosine limit below which normals are separated into different tangent groups.
        const double DefaultGroupNormalAngleDeg = 0.5;
        // Relative UV Euclidean distance limit for grouping shared corners at the same vertex.
        const double DefaultGroupUvTolerance = 1e-6;
        // Minimum cos(angle) for merging split-layout tangents at the same vertex.
        const double DefaultLayoutTangentAngleDeg = 0.5;

        /// <summary>Input mesh (never modified).</summary>
        public DMesh3? Mesh { get; set; }
        /// <summary>Optional double-precision per-corner UVs (length &gt;= <c>3 * Mesh.MaxTriangleID</c>).</summary>
        public Vector2d[]? CornerUVs { get; set; }
        /// <summary>Optional double-precision per-corner unit normals (length &gt;= <c>3 * Mesh.MaxTriangleID</c>).</summary>
        public Vector3d[]? CornerNormals { get; set; }
        /// <summary>UV tolerance used when grouping corners sharing a vertex during tangent accumulation (default <c>1e-6</c>).</summary>
        public double UvSeamTolerance { get; set; } = DefaultGroupUvTolerance;
        /// <summary>Normal angle threshold in degrees used when grouping corners sharing a vertex (default <c>0.5</c>).</summary>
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
        /// Computed per-corner tangents indexed by <c>3 * tid + corner</c> (length <c>3 * Mesh.MaxTriangleID</c>).
        /// <c>w</c> holds the bitangent handedness sign (<c>+1f</c> or <c>-1f</c>).
        /// </summary>
        public Vector4f[] CornerTangents { get; private set; } = Array.Empty<Vector4f>();
        /// <summary>Double-precision corner normals used during tangent computation (length <c>3 * Mesh.MaxTriangleID</c>).</summary>
        public Vector3d[] ResolvedCornerNormals { get; private set; } = Array.Empty<Vector3d>();
        /// <summary>Double-precision corner UVs used during tangent computation (length <c>3 * Mesh.MaxTriangleID</c>).</summary>
        public Vector2d[] ResolvedCornerUVs { get; private set; } = Array.Empty<Vector2d>();
        /// <summary>Number of triangles whose UV, 3D, or projected tangent frame fell back to a deterministic orthonormal tangent.</summary>
        public int DegenerateTriangleCount { get; private set; }

        DMesh3? computedMesh;
        int computedMeshTimestamp;
        int maxTriangleId;
        int maxVertexId;

        /// <summary>Creates a new tangent calculator for <paramref name="mesh"/>.</summary>
        public MeshTangents(DMesh3 mesh)
        {
            Mesh = mesh;
        }

        /// <summary>Creates an uninitialized tangent calculator; assign <see cref="Mesh"/> before calling <see cref="Compute"/>.</summary>
        public MeshTangents()
        {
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

        /// <summary>Computes per-corner MikkTSpace tangents for <see cref="Mesh"/>.</summary>
        /// <returns><c>true</c> if <see cref="Status"/> is <see cref="MeshTangentsStatus.Success"/>.</returns>
        public bool Compute()
        {
            ResetState();

            DMesh3? mesh = Mesh;
            if (mesh == null)
                return Fail(MeshTangentsStatus.InvalidInput, "Input mesh is null.");
            if (mesh.TriangleCount <= 0)
                return Fail(MeshTangentsStatus.InvalidInput, "Input mesh has no triangles.");
            if (!MathUtil.IsFinite(UvSeamTolerance) || UvSeamTolerance < 0.0)
                return Fail(MeshTangentsStatus.InvalidInput, "UvSeamTolerance must be finite and non-negative.");
            if (!MathUtil.IsFinite(NormalSeamAngleDeg) || NormalSeamAngleDeg < 0.0)
                return Fail(MeshTangentsStatus.InvalidInput, "NormalSeamAngleDeg must be finite and non-negative.");

            int maxTid = mesh.MaxTriangleID;
            int maxVid = mesh.MaxVertexID;
            long slotCountLong = (long)maxTid * 3L;
            if (slotCountLong > int.MaxValue)
                return Fail(MeshTangentsStatus.InvalidInput, "Triangle slot count exceeds Int32 range.");
            int slotCount = (int)slotCountLong;

            if (CornerUVs == null && !mesh.HasVertexUVs)
                return Fail(MeshTangentsStatus.InvalidInput, "Input mesh has no vertex UVs and CornerUVs was not supplied.");
            if (CornerUVs != null && CornerUVs.Length < slotCount)
                return Fail(MeshTangentsStatus.InvalidInput, "CornerUVs length must be at least 3 * Mesh.MaxTriangleID.");
            if (CornerNormals != null && CornerNormals.Length < slotCount)
                return Fail(MeshTangentsStatus.InvalidInput, "CornerNormals length must be at least 3 * Mesh.MaxTriangleID.");

            ProgressCancel? cancel = Cancel;
            object cancelGate = new object();
            int cancelled = 0;
            if (CheckCancelled(cancel, cancelGate, ref cancelled))
                return Fail(MeshTangentsStatus.Cancelled, "Operation cancelled.");

            // Gather live triangle IDs in strict ascending order for determinism.
            var liveTris = new int[mesh.TriangleCount];
            int triIdx = 0;
            foreach (int tid in mesh.TriangleIndices()) {
                if ((triIdx & 255) == 0 && CheckCancelled(cancel, cancelGate, ref cancelled))
                    return Fail(MeshTangentsStatus.Cancelled, "Operation cancelled.");
                liveTris[triIdx++] = tid;
            }
            Array.Sort(liveTris);

            // Validate used vertex coordinates, UVs, and normals before allocation of heavy tables.
            var resolvedUVs = new Vector2d[slotCount];
            var resolvedNormals = new Vector3d[slotCount];
            var faceNormals = new Vector3d[maxTid];
            var triT = new Vector3d[maxTid];
            var triB = new Vector3d[maxTid];
            var triUvValid = new bool[maxTid];
            var cornerAngles = new double[slotCount];

            bool useCornerUv = CornerUVs != null;
            bool useCornerNorm = CornerNormals != null;
            bool hasMeshNorm = mesh.HasVertexNormals;
            Vector2d[]? srcCornerUv = CornerUVs;
            Vector3d[]? srcCornerNorm = CornerNormals;

            // Validate input finiteness on used corners (strictly serial so invalid input errors are deterministic).
            for (int i = 0; i < liveTris.Length; ++i) {
                if ((i & 255) == 0 && CheckCancelled(cancel, cancelGate, ref cancelled))
                    return Fail(MeshTangentsStatus.Cancelled, "Operation cancelled.");
                int tid = liveTris[i];
                Index3i tv = mesh.GetTriangle(tid);
                if (!mesh.IsVertex(tv.a) || !mesh.IsVertex(tv.b) || !mesh.IsVertex(tv.c))
                    return Fail(MeshTangentsStatus.InvalidInput, "Mesh triangle references an invalid vertex ID.");
                for (int k = 0; k < 3; ++k) {
                    int vid = k == 0 ? tv.a : (k == 1 ? tv.b : tv.c);
                    Vector3d p = mesh.GetVertex(vid);
                    if (!IsFinite(p))
                        return Fail(MeshTangentsStatus.InvalidInput, "Mesh contains non-finite vertex positions.");
                    int slot = 3 * tid + k;
                    Vector2d uv;
                    if (useCornerUv) {
                        uv = srcCornerUv![slot];
                    } else {
                        Vector2f fuv = mesh.GetVertexUV(vid);
                        uv = new Vector2d(fuv.x, fuv.y);
                    }
                    if (!IsFinite(uv))
                        return Fail(MeshTangentsStatus.InvalidInput, "Mesh contains non-finite UV coordinates.");
                    resolvedUVs[slot] = uv;

                    if (useCornerNorm) {
                        Vector3d n = srcCornerNorm![slot];
                        if (!IsFinite(n))
                            return Fail(MeshTangentsStatus.InvalidInput, "CornerNormals contains non-finite values.");
                    } else if (hasMeshNorm) {
                        Vector3f fn = mesh.GetVertexNormal(vid);
                        if (!MathUtil.IsFinite(fn.x) || !MathUtil.IsFinite(fn.y) || !MathUtil.IsFinite(fn.z))
                            return Fail(MeshTangentsStatus.InvalidInput, "Mesh contains non-finite vertex normals.");
                    }
                }
            }

            // Compute scale-invariant per-triangle tangent/bitangent basis, face normals, and corner angles.
            var degenerateFlags = new int[liveTris.Length];
            Action<int> computeTri = i => {
                if ((i & 255) == 0 && CheckCancelled(cancel, cancelGate, ref cancelled))
                    return;
                if (Volatile.Read(ref cancelled) != 0)
                    return;

                int tid = liveTris[i];
                Index3i tv = mesh.GetTriangle(tid);
                Vector3d p0 = mesh.GetVertex(tv.a);
                Vector3d p1 = mesh.GetVertex(tv.b);
                Vector3d p2 = mesh.GetVertex(tv.c);
                int s0 = 3 * tid;
                Vector2d uv0 = resolvedUVs[s0];
                Vector2d uv1 = resolvedUVs[s0 + 1];
                Vector2d uv2 = resolvedUVs[s0 + 2];

                Vector3d e01, e02, e12;
                ComputeSafeTriangleEdges(p0, p1, p2, out e01, out e02, out e12);

                double maxPosEdge = Math.Max(MaxAbs(e01), Math.Max(MaxAbs(e02), MaxAbs(e12)));
                if (!(maxPosEdge > 0.0) || !MathUtil.IsFinite(maxPosEdge)) {
                    faceNormals[tid] = Vector3d.Zero;
                    triT[tid] = Vector3d.Zero;
                    triB[tid] = Vector3d.Zero;
                    triUvValid[tid] = false;
                    degenerateFlags[i] = 1;
                    return;
                }

                // Shift to local triangle frame and scale by an exact power of two so all products stay in [0, 4).
                int posShift = -MathUtil.FloorLog2(maxPosEdge);
                Vector3d se01 = ScalePow2(e01, posShift);
                Vector3d se02 = ScalePow2(e02, posShift);
                Vector3d se12 = ScalePow2(e12, posShift);

                Vector3d cross = se01.Cross(se02);
                double len01 = se01.Length;
                double len02 = se02.Length;
                double crossLen = cross.Length;
                double refProd = len01 * len02;
                if (!(crossLen > DegenerateAreaRelTol * refProd) || !MathUtil.IsFinite(crossLen)) {
                    faceNormals[tid] = Vector3d.Zero;
                    triT[tid] = Vector3d.Zero;
                    triB[tid] = Vector3d.Zero;
                    triUvValid[tid] = false;
                    degenerateFlags[i] = 1;
                    return;
                }

                Vector3d fn = NormalizeSafe(cross);
                faceNormals[tid] = fn;

                // Corner interior angles via correctly rounded CoreMath.Atan2(|u x v|, u . v).
                Vector3d u01 = NormalizeSafe(se01);
                Vector3d u02 = NormalizeSafe(se02);
                Vector3d u12 = NormalizeSafe(se12);
                cornerAngles[s0] = ComputeAngle(u01, u02);
                cornerAngles[s0 + 1] = ComputeAngle(-u01, u12);
                cornerAngles[s0 + 2] = ComputeAngle(-u02, -u12);

                double maxUvCoord = Math.Max(
                    Math.Max(Math.Max(Math.Abs(uv0.x), Math.Abs(uv0.y)), Math.Max(Math.Abs(uv1.x), Math.Abs(uv1.y))),
                    Math.Max(Math.Abs(uv2.x), Math.Abs(uv2.y)));
                double du1, dv1, du2, dv2;
                if (maxUvCoord > 0.25 * double.MaxValue) {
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
                    triT[tid] = Vector3d.Zero;
                    triB[tid] = Vector3d.Zero;
                    triUvValid[tid] = false;
                    degenerateFlags[i] = 1;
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
                    triT[tid] = Vector3d.Zero;
                    triB[tid] = Vector3d.Zero;
                    triUvValid[tid] = false;
                    degenerateFlags[i] = 1;
                    return;
                }

                // Using sign(det) instead of 1/det avoids overflow when det is tiny while keeping exact direction.
                double signDet = det >= 0.0 ? 1.0 : -1.0;
                Vector3d rawT = (sdv2 * se01 - sdv1 * se02) * signDet;
                Vector3d rawB = (sdu1 * se02 - sdu2 * se01) * signDet;
                Vector3d unitT = NormalizeSafe(rawT);
                Vector3d unitB = NormalizeSafe(rawB);
                if (unitT == Vector3d.Zero || unitB == Vector3d.Zero) {
                    triT[tid] = Vector3d.Zero;
                    triB[tid] = Vector3d.Zero;
                    triUvValid[tid] = false;
                    degenerateFlags[i] = 1;
                    return;
                }

                triT[tid] = unitT;
                triB[tid] = unitB;
                triUvValid[tid] = true;
            };

            if (Parallel && liveTris.Length > 64)
                gParallel.ForRange(liveTris.Length, computeTri);
            else {
                for (int i = 0; i < liveTris.Length; ++i)
                    computeTri(i);
            }

            if (Volatile.Read(ref cancelled) != 0)
                return Fail(MeshTangentsStatus.Cancelled, "Operation cancelled.");

            int degCount = 0;
            for (int i = 0; i < degenerateFlags.Length; ++i)
                degCount += degenerateFlags[i];

            // Build deterministic incident corner CSR grouped by vertex ID in ascending (tid, corner) order.
            var vtxCounts = new int[maxVid];
            for (int i = 0; i < liveTris.Length; ++i) {
                Index3i tv = mesh.GetTriangle(liveTris[i]);
                vtxCounts[tv.a]++;
                vtxCounts[tv.b]++;
                vtxCounts[tv.c]++;
            }
            var vtxOffsets = new int[maxVid + 1];
            for (int vid = 0; vid < maxVid; ++vid)
                vtxOffsets[vid + 1] = vtxOffsets[vid] + vtxCounts[vid];

            var cursor = new int[maxVid];
            Array.Copy(vtxOffsets, cursor, maxVid);
            var incidentSlots = new int[vtxOffsets[maxVid]];
            for (int i = 0; i < liveTris.Length; ++i) {
                if ((i & 255) == 0 && CheckCancelled(cancel, cancelGate, ref cancelled))
                    return Fail(MeshTangentsStatus.Cancelled, "Operation cancelled.");
                int tid = liveTris[i];
                Index3i tv = mesh.GetTriangle(tid);
                int s0 = 3 * tid;
                incidentSlots[cursor[tv.a]++] = s0;
                incidentSlots[cursor[tv.b]++] = s0 + 1;
                incidentSlots[cursor[tv.c]++] = s0 + 2;
            }

            // Compute per-triangle-scaled angle-weighted smooth normals only when neither CornerNormals nor VertexNormals exist.
            Vector3d[]? autoVertNormals = null;
            if (!useCornerNorm && !hasMeshNorm) {
                autoVertNormals = ComputeScaleInvariantVertexNormals(mesh, liveTris, faceNormals, cornerAngles, cancel, cancelGate, ref cancelled);
                if (Volatile.Read(ref cancelled) != 0)
                    return Fail(MeshTangentsStatus.Cancelled, "Operation cancelled.");
            }

            // Resolve per-corner unit normals (with fallback to face normal or +Y for degenerate vertices).
            for (int i = 0; i < liveTris.Length; ++i) {
                if ((i & 255) == 0 && CheckCancelled(cancel, cancelGate, ref cancelled))
                    return Fail(MeshTangentsStatus.Cancelled, "Operation cancelled.");
                int tid = liveTris[i];
                Index3i tv = mesh.GetTriangle(tid);
                Vector3d fn = faceNormals[tid];
                for (int k = 0; k < 3; ++k) {
                    int slot = 3 * tid + k;
                    int vid = k == 0 ? tv.a : (k == 1 ? tv.b : tv.c);
                    Vector3d n;
                    if (useCornerNorm)
                        n = NormalizeSafe(srcCornerNorm![slot]);
                    else if (hasMeshNorm) {
                        Vector3f vnf = mesh.GetVertexNormal(vid);
                        n = NormalizeSafe(new Vector3d(vnf.x, vnf.y, vnf.z));
                    } else {
                        n = autoVertNormals![vid];
                    }
                    if (n == Vector3d.Zero)
                        n = fn != Vector3d.Zero ? fn : Vector3d.AxisY;
                    resolvedNormals[slot] = n;
                }
            }

            double uvTol = UvSeamTolerance;
            double normDeg = NormalSeamAngleDeg;
            double clampedNormDeg = Math.Min(180.0, normDeg);
            double normCosMin = clampedNormDeg >= 180.0 ? -1.0 : CoreMath.Cos(clampedNormDeg * MathUtil.Deg2Rad);

            var outTangents = new Vector4f[slotCount];
            var triFallbackFlags = new int[maxTid];
            for (int i = 0; i < liveTris.Length; ++i) {
                if (degenerateFlags[i] != 0)
                    triFallbackFlags[liveTris[i]] = 1;
            }

            // Resolve each vertex independently: every corner slot belongs to exactly one vertex, so parallel == serial bit-for-bit.
            Action<int> resolveVertex = vid => {
                if ((vid & 255) == 0 && CheckCancelled(cancel, cancelGate, ref cancelled))
                    return;
                if (Volatile.Read(ref cancelled) != 0)
                    return;

                int start = vtxOffsets[vid];
                int end = vtxOffsets[vid + 1];
                int count = end - start;
                if (count == 0)
                    return;

                var cornerT = new Vector3d[count];
                var cornerOrient = new bool[count];
                var cornerValid = new bool[count];

                for (int i = 0; i < count; ++i) {
                    int slot = incidentSlots[start + i];
                    int tid = slot / 3;
                    Vector3d n = resolvedNormals[slot];
                    if (!triUvValid[tid]) {
                        cornerT[i] = OrthonormalTangent(n);
                        cornerOrient[i] = true;
                        cornerValid[i] = false;
                        continue;
                    }

                    Vector3d projT = ProjectOrthoNormalized(triT[tid], n, DegenerateTangentRelTol);
                    Vector3d projB = ProjectOrthoNormalized(triB[tid], n, DegenerateTangentRelTol);
                    if (projT == Vector3d.Zero || projB == Vector3d.Zero) {
                        cornerT[i] = OrthonormalTangent(n);
                        cornerOrient[i] = true;
                        cornerValid[i] = false;
                        Volatile.Write(ref triFallbackFlags[tid], 1);
                        continue;
                    }

                    double handed = n.Cross(projT).Dot(projB);
                    if (Math.Abs(handed) <= DegenerateTangentRelTol || !MathUtil.IsFinite(handed)) {
                        cornerT[i] = OrthonormalTangent(n);
                        cornerOrient[i] = true;
                        cornerValid[i] = false;
                        Volatile.Write(ref triFallbackFlags[tid], 1);
                        continue;
                    }

                    cornerT[i] = projT;
                    cornerOrient[i] = handed >= 0.0;
                    cornerValid[i] = true;
                }

                // Deterministic non-transitive clustering in ascending (tid, corner) order.
                // Corners only merge when position (vid), UV, normal, and handedness sign all match.
                var groupHeads = new List<List<int>>(count);
                for (int i = 0; i < count; ++i) {
                    int slotI = incidentSlots[start + i];
                    Vector2d uvI = resolvedUVs[slotI];
                    Vector3d nI = resolvedNormals[slotI];
                    bool orientI = cornerOrient[i];
                    bool validI = cornerValid[i];

                    int matched = -1;
                    for (int g = 0; g < groupHeads.Count; ++g) {
                        List<int> members = groupHeads[g];
                        bool compatible = true;
                        for (int m = 0; m < members.Count; ++m) {
                            int j = members[m];
                            if (cornerValid[j] != validI || cornerOrient[j] != orientI) {
                                compatible = false;
                                break;
                            }
                            int slotJ = incidentSlots[start + j];
                            if (!UvsWithinTolerance(uvI, resolvedUVs[slotJ], uvTol)) {
                                compatible = false;
                                break;
                            }
                            if (!NormalsCompatible(nI, resolvedNormals[slotJ], normDeg, normCosMin)) {
                                compatible = false;
                                break;
                            }
                        }
                        if (compatible) {
                            matched = g;
                            break;
                        }
                    }

                    if (matched < 0)
                        groupHeads.Add(new List<int> { i });
                    else
                        groupHeads[matched].Add(i);
                }

                for (int g = 0; g < groupHeads.Count; ++g) {
                    List<int> members = groupHeads[g];
                    int firstIdx = members[0];
                    bool orient = cornerOrient[firstIdx];
                    float sign = orient ? 1.0f : -1.0f;

                    Vector3d sumT = Vector3d.Zero;
                    double weightSum = 0.0;
                    bool anyValid = false;
                    for (int m = 0; m < members.Count; ++m) {
                        int idx = members[m];
                        int slot = incidentSlots[start + idx];
                        if (cornerValid[idx]) {
                            double w = cornerAngles[slot];
                            if (!(w > 0.0) || !MathUtil.IsFinite(w))
                                w = 1.0;
                            sumT += w * cornerT[idx];
                            weightSum += w;
                            anyValid = true;
                        }
                    }
                    Vector3d avgT = Vector3d.Zero;
                    if (anyValid && weightSum > 0.0 && sumT.Length > DegenerateTangentRelTol * weightSum)
                        avgT = NormalizeSafe(sumT);

                    for (int m = 0; m < members.Count; ++m) {
                        int idx = members[m];
                        int slot = incidentSlots[start + idx];
                        Vector3d n = resolvedNormals[slot];
                        Vector3d finalT = avgT != Vector3d.Zero ? ProjectOrthoNormalized(avgT, n, DegenerateTangentRelTol) : Vector3d.Zero;
                        if (finalT == Vector3d.Zero) {
                            finalT = cornerT[idx];
                            if (cornerValid[idx])
                                Volatile.Write(ref triFallbackFlags[slot / 3], 1);
                        }
                        if (finalT == Vector3d.Zero)
                            finalT = OrthonormalTangent(n);
                        outTangents[slot] = new Vector4f((float)finalT.x, (float)finalT.y, (float)finalT.z, sign);
                    }
                }
            };

            if (Parallel && maxVid > 64)
                gParallel.ForRange(maxVid, resolveVertex);
            else {
                for (int vid = 0; vid < maxVid; ++vid)
                    resolveVertex(vid);
            }

            if (Volatile.Read(ref cancelled) != 0)
                return Fail(MeshTangentsStatus.Cancelled, "Operation cancelled.");

            int totalDegCount = 0;
            for (int i = 0; i < liveTris.Length; ++i)
                totalDegCount += triFallbackFlags[liveTris[i]];

            CornerTangents = outTangents;
            ResolvedCornerNormals = resolvedNormals;
            ResolvedCornerUVs = resolvedUVs;
            DegenerateTriangleCount = totalDegCount;
            computedMesh = mesh;
            computedMeshTimestamp = mesh.ShapeTimestamp;
            maxTriangleId = maxTid;
            maxVertexId = maxVid;
            Status = MeshTangentsStatus.Success;
            Error = string.Empty;
            return true;
        }

        /// <summary>
        /// Splits shared mesh vertices wherever incident triangle corners disagree on UV, normal, tangent direction,
        /// or bitangent handedness sign, producing compact GPU-ready vertex and index arrays with packed <c>float[4 * V]</c> tangents.
        /// Throws <see cref="InvalidOperationException"/> if <see cref="Compute"/> has not succeeded or <see cref="Mesh"/> changed since then.
        /// </summary>
        public MeshRenderLayout BuildRenderReadyLayout(
            double uvTolerance = DefaultGroupUvTolerance,
            double normalAngleDeg = DefaultGroupNormalAngleDeg,
            double tangentAngleDeg = DefaultLayoutTangentAngleDeg)
        {
            if (Status != MeshTangentsStatus.Success || Mesh == null || computedMesh == null)
                throw new InvalidOperationException("MeshTangents has no valid result (call Compute() first).");
            if (!ReferenceEquals(Mesh, computedMesh) || Mesh.ShapeTimestamp != computedMeshTimestamp)
                throw new InvalidOperationException("MeshTangents input mesh was replaced or modified after Compute() (call Compute() again).");
            if (!MathUtil.IsFinite(uvTolerance) || uvTolerance < 0.0)
                throw new ArgumentOutOfRangeException(nameof(uvTolerance), "uvTolerance must be finite and non-negative.");
            if (!MathUtil.IsFinite(normalAngleDeg) || normalAngleDeg < 0.0)
                throw new ArgumentOutOfRangeException(nameof(normalAngleDeg), "normalAngleDeg must be finite and non-negative.");
            if (!MathUtil.IsFinite(tangentAngleDeg) || tangentAngleDeg < 0.0)
                throw new ArgumentOutOfRangeException(nameof(tangentAngleDeg), "tangentAngleDeg must be finite and non-negative.");

            DMesh3 mesh = computedMesh;
            var liveTris = new int[mesh.TriangleCount];
            int ti = 0;
            foreach (int tid in mesh.TriangleIndices())
                liveTris[ti++] = tid;
            Array.Sort(liveTris);

            var incidentByVid = new List<int>[maxVertexId];
            for (int i = 0; i < liveTris.Length; ++i) {
                int tid = liveTris[i];
                Index3i tv = mesh.GetTriangle(tid);
                int s0 = 3 * tid;
                for (int k = 0; k < 3; ++k) {
                    int vid = k == 0 ? tv.a : (k == 1 ? tv.b : tv.c);
                    List<int>? list = incidentByVid[vid];
                    if (list == null)
                        incidentByVid[vid] = list = new List<int>(6);
                    list.Add(s0 + k);
                }
            }

            double clampedNormDeg = Math.Min(180.0, normalAngleDeg);
            double normCosMin = clampedNormDeg >= 180.0 ? -1.0 : CoreMath.Cos(clampedNormDeg * MathUtil.Deg2Rad);
            double clampedTanDeg = Math.Min(180.0, tangentAngleDeg);
            double tanCosMin = clampedTanDeg >= 180.0 ? -1.0 : CoreMath.Cos(clampedTanDeg * MathUtil.Deg2Rad);

            var slotToOutVert = new int[3 * maxTriangleId];
            for (int i = 0; i < slotToOutVert.Length; ++i)
                slotToOutVert[i] = -1;

            var positions = new List<Vector3d>(mesh.VertexCount);
            var positionsF = new List<Vector3f>(mesh.VertexCount);
            var normals = new List<Vector3f>(mesh.VertexCount);
            var uvs = new List<Vector2f>(mesh.VertexCount);
            var tangents = new List<float>(mesh.VertexCount * 4);
            var sourceVertexIds = new List<int>(mesh.VertexCount);

            for (int vid = 0; vid < maxVertexId; ++vid) {
                List<int>? slots = incidentByVid[vid];
                if (slots == null || slots.Count == 0)
                    continue;

                Vector3d pos = mesh.GetVertex(vid);
                var clusters = new List<List<int>>();
                for (int i = 0; i < slots.Count; ++i) {
                    int slotA = slots[i];
                    Vector2d uvA = ResolvedCornerUVs[slotA];
                    Vector3d nA = ResolvedCornerNormals[slotA];
                    Vector4f tA = CornerTangents[slotA];
                    Vector3d tvA = new Vector3d(tA.x, tA.y, tA.z);

                    int matched = -1;
                    for (int c = 0; c < clusters.Count; ++c) {
                        List<int> cl = clusters[c];
                        bool compat = true;
                        for (int j = 0; j < cl.Count; ++j) {
                            int slotB = cl[j];
                            Vector4f tB = CornerTangents[slotB];
                            if (tA.w != tB.w) {
                                compat = false;
                                break;
                            }
                            if (!UvsWithinTolerance(uvA, ResolvedCornerUVs[slotB], uvTolerance)) {
                                compat = false;
                                break;
                            }
                            if (!NormalsCompatible(nA, ResolvedCornerNormals[slotB], normalAngleDeg, normCosMin)) {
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
                        clusters.Add(new List<int> { slotA });
                    else
                        clusters[matched].Add(slotA);
                }

                for (int c = 0; c < clusters.Count; ++c) {
                    List<int> cl = clusters[c];
                    int outVid = positions.Count;
                    positions.Add(pos);
                    positionsF.Add(new Vector3f((float)pos.x, (float)pos.y, (float)pos.z));
                    sourceVertexIds.Add(vid);

                    Vector2d sumUv = Vector2d.Zero;
                    Vector3d sumN = Vector3d.Zero;
                    Vector3d sumT = Vector3d.Zero;
                    float sign = CornerTangents[cl[0]].w >= 0.0f ? 1.0f : -1.0f;

                    for (int j = 0; j < cl.Count; ++j) {
                        int slot = cl[j];
                        slotToOutVert[slot] = outVid;
                        sumUv += ResolvedCornerUVs[slot];
                        sumN += ResolvedCornerNormals[slot];
                        Vector4f tf = CornerTangents[slot];
                        sumT += new Vector3d(tf.x, tf.y, tf.z);
                    }

                    Vector2d avgUv = sumUv / cl.Count;
                    Vector3d avgN = NormalizeSafe(sumN);
                    if (avgN == Vector3d.Zero)
                        avgN = ResolvedCornerNormals[cl[0]];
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

            var indices = new int[liveTris.Length * 3];
            for (int i = 0; i < liveTris.Length; ++i) {
                int s0 = 3 * liveTris[i];
                indices[3 * i] = slotToOutVert[s0];
                indices[3 * i + 1] = slotToOutVert[s0 + 1];
                indices[3 * i + 2] = slotToOutVert[s0 + 2];
            }

            return new MeshRenderLayout(
                positions.ToArray(),
                positionsF.ToArray(),
                normals.ToArray(),
                uvs.ToArray(),
                tangents.ToArray(),
                indices,
                sourceVertexIds.ToArray(),
                liveTris);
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
            maxTriangleId = 0;
            maxVertexId = 0;
        }

        bool Fail(MeshTangentsStatus status, string error)
        {
            ResetState();
            Status = status;
            Error = error;
            return false;
        }

        static Vector3d[] ComputeScaleInvariantVertexNormals(
            DMesh3 mesh,
            int[] liveTris,
            Vector3d[] faceNormals,
            double[] cornerAngles,
            ProgressCancel? cancel,
            object cancelGate,
            ref int cancelled)
        {
            var accum = new Vector3d[mesh.MaxVertexID];
            for (int i = 0; i < liveTris.Length; ++i) {
                if ((i & 255) == 0 && CheckCancelled(cancel, cancelGate, ref cancelled))
                    return Array.Empty<Vector3d>();
                int tid = liveTris[i];
                Vector3d fn = faceNormals[tid];
                if (fn == Vector3d.Zero)
                    continue;
                Index3i tv = mesh.GetTriangle(tid);
                int s0 = 3 * tid;
                double w0 = cornerAngles[s0];
                double w1 = cornerAngles[s0 + 1];
                double w2 = cornerAngles[s0 + 2];
                if (w0 > 0.0 && MathUtil.IsFinite(w0)) accum[tv.a] += w0 * fn;
                if (w1 > 0.0 && MathUtil.IsFinite(w1)) accum[tv.b] += w1 * fn;
                if (w2 > 0.0 && MathUtil.IsFinite(w2)) accum[tv.c] += w2 * fn;
            }
            for (int vid = 0; vid < accum.Length; ++vid)
                accum[vid] = NormalizeSafe(accum[vid]);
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
