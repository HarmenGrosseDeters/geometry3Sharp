// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using Godot;

namespace g3
{
    /// <summary>
    /// Options controlling export from <see cref="DMesh3"/> or <see cref="DPolyMesh"/> to <see cref="GodotMeshData"/>.
    /// </summary>
    public sealed class GodotMeshExportOptions
    {
        /// <summary>
        /// Swap triangle index order from <c>(a, b, c)</c> to <c>(a, c, b)</c>.
        /// Defaults to <c>true</c> because <see cref="DMesh3"/> uses CCW front faces whereas Godot <c>ArrayMesh</c> uses CW front faces.
        /// Vertex normals are not negated.
        /// </summary>
        public bool FlipWinding { get; set; } = true;

        /// <summary>Flip the V texture coordinate (<c>v' = 1 - v</c>). Defaults to <c>false</c>.</summary>
        public bool FlipV { get; set; } = false;

        /// <summary>
        /// World-space origin subtracted from each vertex position in <c>double</c> precision before narrowing to <c>float</c>.
        /// Use this for UTM or other large world coordinates. Defaults to <see cref="Vector3d.Zero"/>.
        /// </summary>
        public Vector3d OriginOffset { get; set; } = Vector3d.Zero;

        /// <summary>
        /// Partition triangles into separate <see cref="GodotSurfaceData"/> entries ordered ascending by <c>FaceGroupId</c>
        /// when the source mesh carries face groups. Defaults to <c>true</c>.
        /// </summary>
        public bool SplitByFaceGroups { get; set; } = true;

        /// <summary>Export per-vertex normals when available (or computed if <see cref="ComputeNormalsIfMissing"/> is <c>true</c>). Defaults to <c>true</c>.</summary>
        public bool IncludeNormals { get; set; } = true;

        /// <summary>Export per-vertex UVs when present on the source mesh. Defaults to <c>true</c>.</summary>
        public bool IncludeUVs { get; set; } = true;

        /// <summary>Export per-vertex RGB colors (alpha <c>1.0</c>) when present on the source mesh. Defaults to <c>true</c>.</summary>
        public bool IncludeColors { get; set; } = true;

        /// <summary>
        /// Compute area-weighted vertex normals without mutating the source mesh when <see cref="IncludeNormals"/> is <c>true</c>
        /// and the source mesh has no vertex normals. Defaults to <c>true</c>.
        /// </summary>
        public bool ComputeNormalsIfMissing { get; set; } = true;

        /// <summary>
        /// Throw <see cref="ArgumentException"/> on NaN, infinity, or <c>double</c>-to-<c>float</c> overflow in
        /// <see cref="OriginOffset"/>, exported positions, normals, UVs, or colors. Defaults to <c>true</c>.
        /// </summary>
        public bool RejectNonFinite { get; set; } = true;

        /// <summary>
        /// Treat the source g3 mesh as Z-up and rotate positions and normals to Godot Y-up
        /// (<c>(x, y, z)</c> to <c>(x, z, -y)</c>) via <see cref="GodotMathInterop.ToGodotFromZUp"/> after subtracting
        /// <see cref="OriginOffset"/> in g3 axes. UVs, colors, and <see cref="FlipWinding"/> are unchanged.
        /// Experimental (#4778, review 2027-01-28): stays off by default — callers whose data has z as up turn it on,
        /// and all others must not change.
        /// </summary>
        public bool ZUpMesh { get; set; } = false;
    }

    /// <summary>
    /// Options controlling import from <see cref="GodotMeshData"/> to <see cref="DMesh3"/>.
    /// </summary>
    public sealed class GodotMeshImportOptions
    {
        /// <summary>
        /// Swap triangle index order from <c>(a, b, c)</c> to <c>(a, c, b)</c>.
        /// Defaults to <c>true</c> to convert Godot CW front faces back to <see cref="DMesh3"/> CCW front faces.
        /// </summary>
        public bool FlipWinding { get; set; } = true;

        /// <summary>Flip the V texture coordinate (<c>v' = 1 - v</c>). Defaults to <c>false</c>.</summary>
        public bool FlipV { get; set; } = false;

        /// <summary>
        /// World-space origin added back to each vertex position in <c>double</c> precision after widening from <c>float</c>.
        /// Defaults to <see cref="Vector3d.Zero"/>.
        /// </summary>
        public Vector3d OriginOffset { get; set; } = Vector3d.Zero;

        /// <summary>
        /// Deterministically weld vertices whose local positions lie within <see cref="WeldTolerance"/> (for example,
        /// to re-stitch vertices duplicated across face-group surface seams). Attributes of the lowest-index vertex are kept,
        /// and triangles collapsed to repeated indices by welding are skipped. Defaults to <c>false</c>.
        /// </summary>
        public bool WeldVertices { get; set; } = false;

        /// <summary>
        /// Euclidean weld tolerance in local surface units (must be finite and &gt;= 0). Defaults to <c>1e-6</c>.
        /// </summary>
        public double WeldTolerance { get; set; } = 1e-6;

        /// <summary>
        /// Throw <see cref="ArgumentException"/> on NaN or infinity in <see cref="OriginOffset"/>, vertex positions,
        /// normals, tangents, UVs, colors, or shifted world coordinates. Defaults to <c>true</c>.
        /// </summary>
        public bool RejectNonFinite { get; set; } = true;

        /// <summary>
        /// Enable triangle groups on the resulting <see cref="DMesh3"/> and assign each surface's
        /// <see cref="GodotSurfaceData.FaceGroupId"/>. Defaults to <c>true</c>.
        /// </summary>
        public bool PreserveFaceGroups { get; set; } = true;

        /// <summary>
        /// Rotate imported Godot Y-up positions and normals back to a Z-up g3 mesh
        /// (<c>(x, y, z)</c> to <c>(x, -z, y)</c>) via <see cref="GodotMathInterop.ToG3dZUp"/> before adding
        /// <see cref="OriginOffset"/> in g3 axes. UVs, colors, and <see cref="FlipWinding"/> are unchanged.
        /// Experimental (#4778, review 2027-01-28): stays off by default — callers whose data has z as up turn it on,
        /// and all others must not change.
        /// </summary>
        public bool ZUpMesh { get; set; } = false;
    }

    /// <summary>
    /// Pure managed triangle-surface arrays matching Godot's <c>ArrayMesh</c> surface layout.
    /// Headless-testable without a Godot engine runtime.
    /// </summary>
    public sealed class GodotSurfaceData
    {
        /// <summary>Vertex positions in local coordinates.</summary>
        public Vector3[] Vertices { get; }

        /// <summary>Optional per-vertex normals (length equal to <see cref="Vertices"/>).</summary>
        public Vector3[]? Normals { get; }

        /// <summary>Optional per-vertex tangents packed as <c>(tx, ty, tz, binormalSign)</c> (length <c>4 * Vertices.Length</c>).</summary>
        public float[]? Tangents { get; }

        /// <summary>Optional per-vertex texture coordinates (length equal to <see cref="Vertices"/>).</summary>
        public Vector2[]? UVs { get; }

        /// <summary>Optional per-vertex RGBA colors (length equal to <see cref="Vertices"/>).</summary>
        public Color[]? Colors { get; }

        /// <summary>Triangle vertex indices (length is a multiple of 3).</summary>
        public int[] Indices { get; }

        /// <summary>Source or target triangle face-group identifier.</summary>
        public int FaceGroupId { get; }

        /// <summary>Number of triangles in this surface (<c>Indices.Length / 3</c>).</summary>
        public int TriangleCount => Indices.Length / 3;

        /// <summary>Construct a validated surface buffer container.</summary>
        public GodotSurfaceData(
            Vector3[] vertices,
            int[] indices,
            int faceGroupId = 0,
            Vector3[]? normals = null,
            float[]? tangents = null,
            Vector2[]? uvs = null,
            Color[]? colors = null)
        {
            Vertices = vertices ?? throw new ArgumentNullException(nameof(vertices));
            Indices = indices ?? throw new ArgumentNullException(nameof(indices));
            if (indices.Length % 3 != 0)
                throw new ArgumentException("Triangle index array length must be a multiple of 3.", nameof(indices));
            int nv = vertices.Length;
            if (normals != null && normals.Length != nv)
                throw new ArgumentException($"Normals length ({normals.Length}) must match vertex count ({nv}).", nameof(normals));
            if (tangents != null && tangents.Length != checked(4 * nv))
                throw new ArgumentException($"Tangents length ({tangents.Length}) must equal 4 * vertex count ({checked(4 * nv)}).", nameof(tangents));
            if (uvs != null && uvs.Length != nv)
                throw new ArgumentException($"UVs length ({uvs.Length}) must match vertex count ({nv}).", nameof(uvs));
            if (colors != null && colors.Length != nv)
                throw new ArgumentException($"Colors length ({colors.Length}) must match vertex count ({nv}).", nameof(colors));
            for (int i = 0; i < indices.Length; ++i)
            {
                int idx = indices[i];
                if (idx < 0 || idx >= nv)
                    throw new ArgumentOutOfRangeException(nameof(indices), $"Triangle index {idx} at slot {i} is out of range [0, {nv}).");
            }

            FaceGroupId = faceGroupId;
            Normals = normals;
            Tangents = tangents;
            UVs = uvs;
            Colors = colors;
        }
    }

    /// <summary>
    /// Pure managed multi-surface mesh exchange container between <see cref="DMesh3"/> / <see cref="DPolyMesh"/>
    /// and Godot's <c>ArrayMesh</c>. All packing, face-group sorting, winding flips, and precision checks run here
    /// without touching the Godot native runtime.
    /// </summary>
    public sealed class GodotMeshData
    {
        /// <summary>Ordered surfaces comprising this mesh.</summary>
        public IReadOnlyList<GodotSurfaceData> Surfaces { get; }

        /// <summary>Sum of vertex counts across all surfaces (checked).</summary>
        public int TotalVertexCount { get; }

        /// <summary>Sum of triangle counts across all surfaces (checked).</summary>
        public int TotalTriangleCount { get; }

        /// <summary>Construct a <see cref="GodotMeshData"/> wrapping the supplied surfaces.</summary>
        public GodotMeshData(IReadOnlyList<GodotSurfaceData> surfaces)
        {
            if (surfaces == null)
                throw new ArgumentNullException(nameof(surfaces));
            var copy = new GodotSurfaceData[surfaces.Count];
            int totalV = 0;
            int totalT = 0;
            for (int i = 0; i < surfaces.Count; ++i)
            {
                GodotSurfaceData s = surfaces[i] ?? throw new ArgumentException($"Surface at index {i} is null.", nameof(surfaces));
                copy[i] = s;
                checked
                {
                    totalV += s.Vertices.Length;
                    totalT += s.TriangleCount;
                }
            }
            Surfaces = copy;
            TotalVertexCount = totalV;
            TotalTriangleCount = totalT;
        }

        /// <summary>
        /// Export a <see cref="DMesh3"/> via <see cref="DMesh3Buffers"/>, handling sparse post-deletion IDs and optional
        /// multi-surface face-group partitioning sorted ascending by <see cref="GodotSurfaceData.FaceGroupId"/>.
        /// Never mutates <paramref name="mesh"/>.
        /// </summary>
        public static GodotMeshData FromDMesh3(DMesh3 mesh, GodotMeshExportOptions? options = null)
        {
            if (mesh == null)
                throw new ArgumentNullException(nameof(mesh));
            GodotMeshExportOptions opt = options ?? new GodotMeshExportOptions();
            bool reject = opt.RejectNonFinite;
            Vector3d offset = opt.OriginOffset;
            if (reject)
                ValidateFinite(offset, "OriginOffset");

            if (mesh.TriangleCount == 0)
                return new GodotMeshData(Array.Empty<GodotSurfaceData>());

            bool hasMeshNormals = mesh.HasVertexNormals;
            MeshNormals? computedNormals = null;
            bool includeNormals = opt.IncludeNormals && (hasMeshNormals || opt.ComputeNormalsIfMissing);
            if (includeNormals && !hasMeshNormals)
            {
                computedNormals = new MeshNormals(mesh);
                computedNormals.Compute();
            }

            var bufOpts = new MeshBufferExportOptions
            {
                FlipTriangleWinding = opt.FlipWinding,
                OriginOffset = offset,
                IncludeNormals = opt.IncludeNormals && hasMeshNormals,
                IncludeUVs = opt.IncludeUVs && mesh.HasVertexUVs,
                IncludeColors = opt.IncludeColors && mesh.HasVertexColors,
                IncludeFaceGroups = false,
                IncludeIdMaps = computedNormals != null,
                OmitUnusedVertices = true
            };

            bool splitGroups = opt.SplitByFaceGroups && mesh.HasTriangleGroups;
            bool flipV = opt.FlipV;
            bool zUpMesh = opt.ZUpMesh;

            if (!splitGroups)
            {
                CompactMeshBuffersFloat compact = DMesh3Buffers.ToCompactBuffersFloat(mesh, bufOpts);
                return new GodotMeshData(new[] { BuildSurfaceFromBuffers(0, compact, computedNormals, flipV, zUpMesh, reject, nameof(mesh)) });
            }

            IReadOnlyList<SurfaceMeshBuffersFloat> rawSurfaces = DMesh3Buffers.ToSurfaceBuffersByGroupFloat(mesh, bufOpts);
            var surfaces = new GodotSurfaceData[rawSurfaces.Count];
            for (int i = 0; i < rawSurfaces.Count; ++i)
                surfaces[i] = BuildSurfaceFromBuffers(rawSurfaces[i].GroupId, rawSurfaces[i].Buffers, computedNormals, flipV, zUpMesh, reject, nameof(mesh));

            return new GodotMeshData(surfaces);
        }

        /// <summary>
        /// Export a <see cref="DPolyMesh"/> using <see cref="DPolyMesh.TriangulateFace(int, List{Index3i})"/>
        /// (ear-clipping with fan fallback for degenerate or large faces) and <see cref="DMesh3Buffers"/>, preserving
        /// face groups sorted ascending by <see cref="GodotSurfaceData.FaceGroupId"/>. Throws <see cref="ArgumentException"/>
        /// for invalid faces (and non-finite vertices when <see cref="GodotMeshExportOptions.RejectNonFinite"/> is <c>true</c>).
        /// </summary>
        public static GodotMeshData FromDPolyMesh(DPolyMesh polyMesh, GodotMeshExportOptions? options = null)
        {
            if (polyMesh == null)
                throw new ArgumentNullException(nameof(polyMesh));
            GodotMeshExportOptions opt = options ?? new GodotMeshExportOptions();
            bool reject = opt.RejectNonFinite;
            Vector3d offset = opt.OriginOffset;
            if (reject)
                ValidateFinite(offset, "OriginOffset");

            PolyMeshReport report = polyMesh.Validate();
            if (report.InvalidFaces.Count > 0)
            {
                int first = report.InvalidFaces[0];
                throw new ArgumentException($"DPolyMesh contains {report.InvalidFaces.Count} invalid face(s); first invalid face {first} ({report.Issues[0]}).", nameof(polyMesh));
            }
            if (reject && report.NonFiniteVertices.Count > 0)
                throw new ArgumentException($"DPolyMesh contains {report.NonFiniteVertices.Count} non-finite vertex coordinate(s); first vertex {report.NonFiniteVertices[0]}.", nameof(polyMesh));

            if (polyMesh.FaceCount == 0)
                return new GodotMeshData(Array.Empty<GodotSurfaceData>());

            var allTris = new List<Index3i>(polyMesh.FaceCount);
            var triGroups = new List<int>(polyMesh.FaceCount);
            var faceTris = new List<Index3i>();
            bool includeNormals = opt.IncludeNormals && opt.ComputeNormalsIfMissing;
            bool splitGroups = opt.SplitByFaceGroups;

            for (int f = 0; f < polyMesh.FaceCount; ++f)
            {
                faceTris.Clear();
                int count = polyMesh.TriangulateFace(f, faceTris);
                if (count == 0)
                    throw new ArgumentException($"DPolyMesh face {f} failed triangulation.", nameof(polyMesh));
                int gid = splitGroups ? polyMesh.GetFaceGroup(f) : 0;
                for (int k = 0; k < faceTris.Count; ++k)
                {
                    allTris.Add(faceTris[k]);
                    triGroups.Add(gid);
                }
            }

            int nv = polyMesh.VertexCount;
            float[]? vertexNormals = null;
            if (includeNormals)
            {
                int[] maxExp = new int[nv];
                Array.Fill(maxExp, int.MinValue);

                // Pass 1: find a single uniform power-of-two scale per vertex across all incident triangles so mixed
                // extreme scales keep exact relative area weighting and cannot overflow accumNormals.
                for (int i = 0; i < allTris.Count; ++i)
                {
                    Index3i t = allTris[i];
                    Vector3d p0 = polyMesh.GetVertex(t.a) - offset;
                    Vector3d p1 = polyMesh.GetVertex(t.b) - offset;
                    Vector3d p2 = polyMesh.GetVertex(t.c) - offset;
                    if (!TryMaxEdgeExponent(p0, p1, p2, out int exp))
                        continue;
                    if (exp > maxExp[t.a]) maxExp[t.a] = exp;
                    if (exp > maxExp[t.b]) maxExp[t.b] = exp;
                    if (exp > maxExp[t.c]) maxExp[t.c] = exp;
                }

                var scales = new double[nv];
                for (int i = 0; i < nv; ++i)
                {
                    if (maxExp[i] != int.MinValue)
                        scales[i] = BitConverter.Int64BitsToDouble((long)Math.Clamp(2046 - maxExp[i], 1, 2046) << 52);
                }

                var accumNormals = new Vector3d[nv];
                for (int i = 0; i < allTris.Count; ++i)
                {
                    Index3i t = allTris[i];
                    Vector3d p0 = polyMesh.GetVertex(t.a) - offset;
                    Vector3d p1 = polyMesh.GetVertex(t.b) - offset;
                    Vector3d p2 = polyMesh.GetVertex(t.c) - offset;
                    if (maxExp[t.a] != int.MinValue) accumNormals[t.a] += ScaledCross(p0, p1, p2, scales[t.a]);
                    if (maxExp[t.b] != int.MinValue) accumNormals[t.b] += ScaledCross(p0, p1, p2, scales[t.b]);
                    if (maxExp[t.c] != int.MinValue) accumNormals[t.c] += ScaledCross(p0, p1, p2, scales[t.c]);
                }

                vertexNormals = new float[checked(3 * nv)];
                for (int i = 0; i < nv; ++i)
                {
                    Vector3d n = SafeNormalize(accumNormals[i]);
                    float nx = (float)n.x, ny = (float)n.y, nz = (float)n.z;
                    if (reject && (!float.IsFinite(nx) || !float.IsFinite(ny) || !float.IsFinite(nz)))
                        throw new ArgumentException($"Computed normal for DPolyMesh vertex {i} is non-finite.", nameof(polyMesh));
                    int di = 3 * i;
                    vertexNormals[di] = nx;
                    vertexNormals[di + 1] = ny;
                    vertexNormals[di + 2] = nz;
                }
            }

            IReadOnlyList<double> coords = polyMesh.VertexCoordinates;
            var positions = new double[checked(3 * nv)];
            for (int i = 0; i < positions.Length; ++i)
                positions[i] = coords[i];

            int nt = allTris.Count;
            var indices = new int[checked(3 * nt)];
            for (int i = 0; i < nt; ++i)
            {
                Index3i t = allTris[i];
                int di = 3 * i;
                indices[di] = t.a;
                indices[di + 1] = t.b;
                indices[di + 2] = t.c;
            }

            int[]? faceGroups = splitGroups ? triGroups.ToArray() : null;
            var importOpts = new MeshBufferImportOptions
            {
                FlipTriangleWinding = false,
                NonManifoldPolicy = NonManifoldPolicy.SplitVertices,
                RejectNonFinite = false,
                SplitHighValenceVertices = true,
                SkipDegenerateTriangles = false,
                OriginOffset = Vector3d.Zero
            };

            MeshBufferImportResult triResult = DMesh3Buffers.FromIndexedTriangles(
                positions, indices, importOpts,
                normals: vertexNormals,
                faceGroups: faceGroups);
            if (!triResult.Succeeded || triResult.Mesh == null)
                throw new ArgumentException($"DPolyMesh triangulated buffer import failed ({triResult.Status}): {triResult.Error}", nameof(polyMesh));

            return FromDMesh3(triResult.Mesh, new GodotMeshExportOptions
            {
                FlipWinding = opt.FlipWinding,
                FlipV = false,
                OriginOffset = offset,
                SplitByFaceGroups = splitGroups,
                IncludeNormals = includeNormals,
                IncludeUVs = false,
                IncludeColors = false,
                ComputeNormalsIfMissing = false,
                RejectNonFinite = reject,
                ZUpMesh = opt.ZUpMesh
            });
        }

        /// <summary>
        /// Reconstruct a <see cref="DMesh3"/> from all surfaces in this container via <see cref="DMesh3Buffers.FromIndexedTriangles(float[], int[], MeshBufferImportOptions, float[], float[], float[], int[])"/>,
        /// preserving normals, UVs, colors (RGB), and face groups. Note that Godot tangent arrays have no native <see cref="DMesh3"/> attribute slot
        /// and are validated (when <see cref="GodotMeshImportOptions.RejectNonFinite"/> is <c>true</c>) then ignored.
        /// Throws on out-of-range indices, non-finite values, or rejected triangles (such as non-manifold edges).
        /// </summary>
        public DMesh3 ToDMesh3(GodotMeshImportOptions? options = null)
        {
            GodotMeshImportOptions opt = options ?? new GodotMeshImportOptions();
            bool reject = opt.RejectNonFinite;
            Vector3d offset = opt.OriginOffset;
            if (reject)
                ValidateFinite(offset, "OriginOffset");
            if (opt.WeldVertices && (!double.IsFinite(opt.WeldTolerance) || opt.WeldTolerance < 0.0))
                throw new ArgumentOutOfRangeException(nameof(options), "WeldTolerance must be finite and non-negative.");

            if (Surfaces.Count == 0)
                return new DMesh3(false, false, false, false);

            bool hasAnyNormals = false;
            bool hasAnyColors = false;
            bool hasAnyUVs = false;
            for (int si = 0; si < Surfaces.Count; ++si)
            {
                GodotSurfaceData s = Surfaces[si];
                ValidateSurface(s, si, reject);
                if (s.Normals != null) hasAnyNormals = true;
                if (s.Colors != null) hasAnyColors = true;
                if (s.UVs != null) hasAnyUVs = true;
            }

            bool preserveGroups = opt.PreserveFaceGroups;
            bool flipWinding = opt.FlipWinding;
            bool flipV = opt.FlipV;
            bool weld = opt.WeldVertices;
            bool zUpMesh = opt.ZUpMesh;

            float[] positions;
            float[]? normals;
            float[]? uvs;
            float[]? colors;
            int[] indices;
            int[]? faceGroups;

            int totalT = TotalTriangleCount;
            indices = totalT == 0 ? Array.Empty<int>() : new int[checked(3 * totalT)];
            faceGroups = preserveGroups ? (totalT == 0 ? Array.Empty<int>() : new int[totalT]) : null;

            if (!weld)
            {
                int totalV = TotalVertexCount;
                positions = totalV == 0 ? Array.Empty<float>() : new float[checked(3 * totalV)];
                normals = hasAnyNormals ? (totalV == 0 ? Array.Empty<float>() : new float[checked(3 * totalV)]) : null;
                uvs = hasAnyUVs ? (totalV == 0 ? Array.Empty<float>() : new float[checked(2 * totalV)]) : null;
                colors = hasAnyColors ? (totalV == 0 ? Array.Empty<float>() : new float[checked(3 * totalV)]) : null;

                int vBase = 0;
                int tBase = 0;
                for (int si = 0; si < Surfaces.Count; ++si)
                {
                    GodotSurfaceData s = Surfaces[si];
                    int nv = s.Vertices.Length;
                    for (int vi = 0; vi < nv; ++vi)
                    {
                        int vOut = vBase + vi;
                        int p3 = 3 * vOut;
                        WriteImportedVector3(positions, p3, s.Vertices[vi], zUpMesh);

                        if (normals != null)
                        {
                            if (s.Normals != null)
                                WriteImportedVector3(normals, p3, s.Normals[vi], zUpMesh);
                            else
                                WriteImportedVector3(normals, p3, new Vector3(0.0f, 1.0f, 0.0f), zUpMesh);
                        }

                        if (colors != null)
                        {
                            if (s.Colors != null)
                            {
                                Color c = s.Colors[vi];
                                colors[p3] = c.R;
                                colors[p3 + 1] = c.G;
                                colors[p3 + 2] = c.B;
                            }
                            else
                            {
                                colors[p3] = 1.0f;
                                colors[p3 + 1] = 1.0f;
                                colors[p3 + 2] = 1.0f;
                            }
                        }

                        if (uvs != null)
                        {
                            int p2 = 2 * vOut;
                            if (s.UVs != null)
                            {
                                Vector2 u = s.UVs[vi];
                                uvs[p2] = u.X;
                                uvs[p2 + 1] = flipV ? 1.0f - u.Y : u.Y;
                            }
                            else
                            {
                                uvs[p2] = 0.0f;
                                uvs[p2 + 1] = 0.0f;
                            }
                        }
                    }

                    int[] srcIdx = s.Indices;
                    int sNt = s.TriangleCount;
                    int dstIdxOffset = 3 * tBase;
                    for (int i = 0; i < srcIdx.Length; ++i)
                        indices[dstIdxOffset + i] = vBase + srcIdx[i];

                    if (faceGroups != null)
                    {
                        int gid = s.FaceGroupId;
                        for (int ti = 0; ti < sNt; ++ti)
                            faceGroups[tBase + ti] = gid;
                    }

                    vBase += nv;
                    tBase += sNt;
                }
            }
            else
            {
                var welder = new VertexWelder(Surfaces, opt.WeldTolerance);
                int weldedCount = welder.UniqueVertexCount;

                positions = weldedCount == 0 ? Array.Empty<float>() : new float[checked(3 * weldedCount)];
                normals = hasAnyNormals ? (weldedCount == 0 ? Array.Empty<float>() : new float[checked(3 * weldedCount)]) : null;
                uvs = hasAnyUVs ? (weldedCount == 0 ? Array.Empty<float>() : new float[checked(2 * weldedCount)]) : null;
                colors = hasAnyColors ? (weldedCount == 0 ? Array.Empty<float>() : new float[checked(3 * weldedCount)]) : null;
                byte[]? realAttrFlags = (hasAnyNormals || hasAnyColors || hasAnyUVs) && weldedCount > 0 ? new byte[weldedCount] : null;

                int[][] surfaceVertexMaps = new int[Surfaces.Count][];
                int globalLocalIndex = 0;
                int nextOutVid = 0;

                for (int si = 0; si < Surfaces.Count; ++si)
                {
                    GodotSurfaceData s = Surfaces[si];
                    int nv = s.Vertices.Length;
                    int[] vmap = new int[nv];
                    surfaceVertexMaps[si] = vmap;

                    for (int vi = 0; vi < nv; ++vi)
                    {
                        int flatIdx = globalLocalIndex++;
                        if (welder.TryGetExistingMeshId(flatIdx, out int existingVid))
                        {
                            vmap[vi] = existingVid;
                            if (realAttrFlags != null)
                            {
                                byte flags = realAttrFlags[existingVid];
                                int p3 = 3 * existingVid;
                                if (normals != null && s.Normals != null && (flags & 1) == 0)
                                {
                                    WriteImportedVector3(normals, p3, s.Normals[vi], zUpMesh);
                                    flags |= 1;
                                }
                                if (colors != null && s.Colors != null && (flags & 2) == 0)
                                {
                                    Color c = s.Colors[vi];
                                    colors[p3] = c.R;
                                    colors[p3 + 1] = c.G;
                                    colors[p3 + 2] = c.B;
                                    flags |= 2;
                                }
                                if (uvs != null && s.UVs != null && (flags & 4) == 0)
                                {
                                    int p2 = 2 * existingVid;
                                    Vector2 u = s.UVs[vi];
                                    uvs[p2] = u.X;
                                    uvs[p2 + 1] = flipV ? 1.0f - u.Y : u.Y;
                                    flags |= 4;
                                }
                                realAttrFlags[existingVid] = flags;
                            }
                            continue;
                        }

                        int vid = nextOutVid++;
                        vmap[vi] = vid;
                        welder.RegisterMeshId(flatIdx, vid);

                        int out3 = 3 * vid;
                        WriteImportedVector3(positions, out3, s.Vertices[vi], zUpMesh);

                        byte newFlags = 0;
                        if (normals != null)
                        {
                            if (s.Normals != null)
                            {
                                WriteImportedVector3(normals, out3, s.Normals[vi], zUpMesh);
                                newFlags |= 1;
                            }
                            else
                            {
                                WriteImportedVector3(normals, out3, new Vector3(0.0f, 1.0f, 0.0f), zUpMesh);
                            }
                        }
                        if (colors != null)
                        {
                            if (s.Colors != null)
                            {
                                Color c = s.Colors[vi];
                                colors[out3] = c.R;
                                colors[out3 + 1] = c.G;
                                colors[out3 + 2] = c.B;
                                newFlags |= 2;
                            }
                            else
                            {
                                colors[out3] = 1.0f;
                                colors[out3 + 1] = 1.0f;
                                colors[out3 + 2] = 1.0f;
                            }
                        }
                        if (uvs != null)
                        {
                            int out2 = 2 * vid;
                            if (s.UVs != null)
                            {
                                Vector2 u = s.UVs[vi];
                                uvs[out2] = u.X;
                                uvs[out2 + 1] = flipV ? 1.0f - u.Y : u.Y;
                                newFlags |= 4;
                            }
                            else
                            {
                                uvs[out2] = 0.0f;
                                uvs[out2 + 1] = 0.0f;
                            }
                        }
                        if (realAttrFlags != null)
                            realAttrFlags[vid] = newFlags;
                    }
                }

                int tBase = 0;
                for (int si = 0; si < Surfaces.Count; ++si)
                {
                    GodotSurfaceData s = Surfaces[si];
                    int[] vmap = surfaceVertexMaps[si];
                    int[] srcIdx = s.Indices;
                    int sNt = s.TriangleCount;
                    int dstIdxOffset = 3 * tBase;
                    for (int i = 0; i < srcIdx.Length; ++i)
                        indices[dstIdxOffset + i] = vmap[srcIdx[i]];

                    if (faceGroups != null)
                    {
                        int gid = s.FaceGroupId;
                        for (int ti = 0; ti < sNt; ++ti)
                            faceGroups[tBase + ti] = gid;
                    }
                    tBase += sNt;
                }
            }

            var importOpts = new MeshBufferImportOptions
            {
                FlipTriangleWinding = flipWinding,
                NonManifoldPolicy = NonManifoldPolicy.Refuse,
                RejectNonFinite = reject,
                SplitHighValenceVertices = false,
                SkipDegenerateTriangles = weld,
                OriginOffset = offset
            };

            MeshBufferImportResult result = DMesh3Buffers.FromIndexedTriangles(
                positions, indices, importOpts, normals, uvs, colors, faceGroups);

            if (result.Succeeded && result.Mesh != null)
                return result.Mesh;

            switch (result.Status)
            {
                case MeshBufferImportStatus.NonFiniteCoordinates:
                    throw new ArgumentException(result.Error, nameof(options));
                case MeshBufferImportStatus.IndexOutOfRange:
                    throw new ArgumentOutOfRangeException(nameof(Surfaces), result.Error);
                default:
                    throw new InvalidOperationException(result.Error);
            }
        }

        // --- Helpers ---

        static void WriteImportedVector3(float[] dst, int offset3, Vector3 v, bool zUpMesh)
        {
            if (zUpMesh)
            {
                Vector3d g = GodotMathInterop.ConvertGodotToZUp(v);
                dst[offset3] = (float)g.x;
                dst[offset3 + 1] = (float)g.y;
                dst[offset3 + 2] = (float)g.z;
            }
            else
            {
                dst[offset3] = v.X;
                dst[offset3 + 1] = v.Y;
                dst[offset3 + 2] = v.Z;
            }
        }

        static GodotSurfaceData BuildSurfaceFromBuffers(
            int groupId,
            CompactMeshBuffersFloat buf,
            MeshNormals? computedNormals,
            bool flipV,
            bool zUpMesh,
            bool reject,
            string paramName)
        {
            int nv = buf.VertexCount;
            Vector3[] vertices = UnpackVector3(buf.Positions, nv, reject, "vertex position", paramName, zUpMesh);

            Vector3[]? normals = null;
            if (buf.Normals != null)
            {
                normals = UnpackVector3(buf.Normals, nv, reject, "vertex normal", paramName, zUpMesh);
            }
            else if (computedNormals != null)
            {
                int[] vMap = buf.CompactToMeshVertexId ?? throw new InvalidOperationException("Missing vertex ID map for computed normals.");
                normals = new Vector3[nv];
                for (int i = 0; i < nv; ++i)
                {
                    Vector3d nd = computedNormals[vMap[i]];
                    Vector3 nf = zUpMesh
                        ? GodotMathInterop.ConvertZUpToGodot(nd.x, nd.y, nd.z)
                        : new Vector3((float)nd.x, (float)nd.y, (float)nd.z);
                    if (reject && !IsFinite(nf))
                        throw new ArgumentException($"DMesh3 vertex {vMap[i]} normal is non-finite.", paramName);
                    normals[i] = nf;
                }
            }

            Vector2[]? uvs = null;
            if (buf.UVs != null)
            {
                float[] srcU = buf.UVs;
                uvs = new Vector2[nv];
                for (int i = 0; i < nv; ++i)
                {
                    int si = 2 * i;
                    float ux = srcU[si];
                    float uy = flipV ? 1.0f - srcU[si + 1] : srcU[si + 1];
                    if (reject && (!float.IsFinite(ux) || !float.IsFinite(uy)))
                        throw new ArgumentException($"DMesh3 compact vertex {i} UV is non-finite.", paramName);
                    uvs[i] = new Vector2(ux, uy);
                }
            }

            Color[]? colors = null;
            if (buf.Colors != null)
            {
                float[] srcC = buf.Colors;
                colors = new Color[nv];
                for (int i = 0; i < nv; ++i)
                {
                    int si = 3 * i;
                    float r = srcC[si], g = srcC[si + 1], b = srcC[si + 2];
                    if (reject && (!float.IsFinite(r) || !float.IsFinite(g) || !float.IsFinite(b)))
                        throw new ArgumentException($"DMesh3 compact vertex {i} color is non-finite.", paramName);
                    colors[i] = new Color(r, g, b, 1.0f);
                }
            }

            return new GodotSurfaceData(vertices, buf.Indices, groupId, normals, null, uvs, colors);
        }

        internal static Vector3[] UnpackVector3(float[] flat, int count, bool reject, string label, string paramName, bool zUpMesh = false)
        {
            if (count == 0)
                return Array.Empty<Vector3>();
            var dst = new Vector3[count];
            for (int i = 0; i < count; ++i)
            {
                int si = 3 * i;
                float x = flat[si], y = flat[si + 1], z = flat[si + 2];
                if (reject && (!float.IsFinite(x) || !float.IsFinite(y) || !float.IsFinite(z)))
                    throw new ArgumentException($"{label} at compact index {i} is non-finite or overflows float.", paramName);
                dst[i] = zUpMesh ? GodotMathInterop.ConvertZUpToGodot(x, y, z) : new Vector3(x, y, z);
            }
            return dst;
        }

        static void ValidateSurface(GodotSurfaceData s, int surfaceIndex, bool reject)
        {
            int nv = s.Vertices.Length;
            int[] idx = s.Indices;
            for (int i = 0; i < idx.Length; ++i)
            {
                int vi = idx[i];
                if (vi < 0 || vi >= nv)
                    throw new ArgumentOutOfRangeException(
                        nameof(Surfaces),
                        $"Surface {surfaceIndex} (FaceGroupId={s.FaceGroupId}) index[{i}]={vi} is outside [0, {nv}).");
            }
            if (!reject)
                return;

            for (int i = 0; i < nv; ++i)
            {
                if (!IsFinite(s.Vertices[i]))
                    throw new ArgumentException($"Surface {surfaceIndex} vertex[{i}] is non-finite.");
            }
            if (s.Normals != null)
            {
                for (int i = 0; i < nv; ++i)
                {
                    if (!IsFinite(s.Normals[i]))
                        throw new ArgumentException($"Surface {surfaceIndex} normal[{i}] is non-finite.");
                }
            }
            if (s.Tangents != null)
            {
                for (int i = 0; i < s.Tangents.Length; ++i)
                {
                    if (!float.IsFinite(s.Tangents[i]))
                        throw new ArgumentException($"Surface {surfaceIndex} tangent[{i}] is non-finite.");
                }
            }
            if (s.UVs != null)
            {
                for (int i = 0; i < nv; ++i)
                {
                    if (!float.IsFinite(s.UVs[i].X) || !float.IsFinite(s.UVs[i].Y))
                        throw new ArgumentException($"Surface {surfaceIndex} uv[{i}] is non-finite.");
                }
            }
            if (s.Colors != null)
            {
                for (int i = 0; i < nv; ++i)
                {
                    Color c = s.Colors[i];
                    if (!float.IsFinite(c.R) || !float.IsFinite(c.G) || !float.IsFinite(c.B) || !float.IsFinite(c.A))
                        throw new ArgumentException($"Surface {surfaceIndex} color[{i}] is non-finite.");
                }
            }
        }

        internal static bool IsFinite(Vector3 v)
            => float.IsFinite(v.X) && float.IsFinite(v.Y) && float.IsFinite(v.Z);

        internal static void ValidateFinite(Vector3d v, string name)
        {
            if (!v.IsFinite)
                throw new ArgumentException($"{name} must be finite, got {v}.", name);
        }

        static bool TryMaxEdgeExponent(Vector3d p0, Vector3d p1, Vector3d p2, out int biasedExp)
        {
            Vector3d e1 = p1 - p0;
            Vector3d e2 = p2 - p0;
            int extraShift = 0;
            if (!e1.IsFinite || !e2.IsFinite)
            {
                if (!p0.IsFinite || !p1.IsFinite || !p2.IsFinite)
                {
                    biasedExp = 0;
                    return false;
                }
                e1 = (p1 * 0.25) - (p0 * 0.25);
                e2 = (p2 * 0.25) - (p0 * 0.25);
                extraShift = 2;
            }
            double m = Math.Max(
                Math.Max(Math.Max(Math.Abs(e1.x), Math.Abs(e1.y)), Math.Abs(e1.z)),
                Math.Max(Math.Max(Math.Abs(e2.x), Math.Abs(e2.y)), Math.Abs(e2.z)));
            if (m == 0.0 || !double.IsFinite(m))
            {
                biasedExp = 0;
                return false;
            }
            biasedExp = (int)((BitConverter.DoubleToInt64Bits(m) >> 52) & 0x7ff) + extraShift;
            return true;
        }

        static Vector3d ScaledCross(Vector3d p0, Vector3d p1, Vector3d p2, double scale)
        {
            Vector3d e1 = p1 - p0;
            Vector3d e2 = p2 - p0;
            if (e1.IsFinite && e2.IsFinite)
                return (e1 * scale).Cross(e2 * scale);
            if (!p0.IsFinite || !p1.IsFinite || !p2.IsFinite)
                return Vector3d.Zero;
            return ((p1 * scale) - (p0 * scale)).Cross((p2 * scale) - (p0 * scale));
        }

        static Vector3d SafeNormalize(Vector3d v)
        {
            double m = Math.Max(Math.Abs(v.x), Math.Max(Math.Abs(v.y), Math.Abs(v.z)));
            if (m == 0.0 || !double.IsFinite(m))
                return Vector3d.Zero;
            double s = InversePowerOfTwo(m);
            Vector3d sv = v * s;
            double len = Math.Sqrt(sv.x * sv.x + sv.y * sv.y + sv.z * sv.z);
            return len > 0.0 ? sv / len : Vector3d.Zero;
        }

        static double InversePowerOfTwo(double x)
        {
            int exponent = (int)((BitConverter.DoubleToInt64Bits(x) >> 52) & 0x7ff);
            return BitConverter.Int64BitsToDouble((long)Math.Clamp(2046 - exponent, 1, 2046) << 52);
        }

        /// <summary>
        /// Deterministic vertex welder operating strictly in local coordinates so <see cref="GodotMeshImportOptions.OriginOffset"/>
        /// never degrades weld precision. Picks the lowest-index representative within Euclidean distance <c>tol</c>.
        /// </summary>
        sealed class VertexWelder
        {
            readonly int[] canonicalFlat;
            readonly int[] flatToMeshId;

            public int UniqueVertexCount { get; }

            public VertexWelder(IReadOnlyList<GodotSurfaceData> surfaces, double tol)
            {
                int total = 0;
                for (int si = 0; si < surfaces.Count; ++si)
                    checked { total += surfaces[si].Vertices.Length; }

                canonicalFlat = new int[total];
                flatToMeshId = new int[total];
                Array.Fill(flatToMeshId, -1);
                if (total == 0)
                    return;

                var pts = new Vector3d[total];
                int k = 0;
                Vector3d minP = new Vector3d(double.PositiveInfinity, double.PositiveInfinity, double.PositiveInfinity);
                Vector3d maxP = new Vector3d(double.NegativeInfinity, double.NegativeInfinity, double.NegativeInfinity);
                for (int si = 0; si < surfaces.Count; ++si)
                {
                    Vector3[] verts = surfaces[si].Vertices;
                    for (int vi = 0; vi < verts.Length; ++vi)
                    {
                        double x = NormalizeZero(verts[vi].X);
                        double y = NormalizeZero(verts[vi].Y);
                        double z = NormalizeZero(verts[vi].Z);
                        pts[k++] = new Vector3d(x, y, z);
                        if (x < minP.x) minP.x = x;
                        if (y < minP.y) minP.y = y;
                        if (z < minP.z) minP.z = z;
                        if (x > maxP.x) maxP.x = x;
                        if (y > maxP.y) maxP.y = y;
                        if (z > maxP.z) maxP.z = z;
                    }
                }

                if (tol == 0.0)
                {
                    int unique = 0;
                    var exact = new Dictionary<(double, double, double), int>(total);
                    for (int i = 0; i < total; ++i)
                    {
                        var key = (pts[i].x, pts[i].y, pts[i].z);
                        if (exact.TryGetValue(key, out int rep))
                            canonicalFlat[i] = rep;
                        else
                        {
                            exact[key] = i;
                            canonicalFlat[i] = i;
                            unique++;
                        }
                    }
                    UniqueVertexCount = unique;
                    return;
                }

                double maxExtent = Math.Max(maxP.x - minP.x, Math.Max(maxP.y - minP.y, maxP.z - minP.z));
                bool hugeTol = tol > double.MaxValue * 0.5;
                double cell = hugeTol ? double.PositiveInfinity : tol * 1.01;
                bool canUseGrid = double.IsFinite(maxExtent) && (hugeTol || maxExtent == 0.0 || maxExtent / tol <= 1e13);
                if (canUseGrid)
                {
                    int unique = 0;
                    var grid = new Dictionary<(long, long, long), List<int>>(total);
                    for (int i = 0; i < total; ++i)
                    {
                        Vector3d p = pts[i];
                        long cx = hugeTol ? 0L : (long)Math.Floor((p.x - minP.x) / cell);
                        long cy = hugeTol ? 0L : (long)Math.Floor((p.y - minP.y) / cell);
                        long cz = hugeTol ? 0L : (long)Math.Floor((p.z - minP.z) / cell);

                        int best = int.MaxValue;
                        for (long dx = -1; dx <= 1; ++dx)
                            for (long dy = -1; dy <= 1; ++dy)
                                for (long dz = -1; dz <= 1; ++dz)
                                {
                                    if (!grid.TryGetValue((cx + dx, cy + dy, cz + dz), out List<int>? bucket))
                                        continue;
                                    for (int bi = 0; bi < bucket.Count; ++bi)
                                    {
                                        int cand = bucket[bi];
                                        if (cand < best && WithinTolerance(p, pts[cand], tol))
                                            best = cand;
                                    }
                                }

                        if (best < int.MaxValue)
                        {
                            canonicalFlat[i] = best;
                        }
                        else
                        {
                            canonicalFlat[i] = i;
                            unique++;
                            var key = (cx, cy, cz);
                            if (!grid.TryGetValue(key, out List<int>? list))
                            {
                                list = new List<int>(1);
                                grid[key] = list;
                            }
                            list.Add(i);
                        }
                    }
                    UniqueVertexCount = unique;
                    return;
                }

                // Fallback for extreme extent-to-tolerance ratios (or non-finite extents when RejectNonFinite=false):
                // keep an X-sorted index array and query [x - tol, x + tol] in ascending original-index order so
                // canonicalFlat[i] <= i always holds and pairs where a higher-index vertex has smaller X are never missed.
                int[] order = new int[total];
                for (int i = 0; i < total; ++i)
                    order[i] = i;
                Array.Sort(order, (a, b) =>
                {
                    int c = pts[a].x.CompareTo(pts[b].x);
                    if (c != 0) return c;
                    c = pts[a].y.CompareTo(pts[b].y);
                    if (c != 0) return c;
                    c = pts[a].z.CompareTo(pts[b].z);
                    return c != 0 ? c : a.CompareTo(b);
                });

                double[] sortedX = new double[total];
                for (int sk = 0; sk < total; ++sk)
                    sortedX[sk] = pts[order[sk]].x;

                int sweepUnique = 0;
                double searchPad = tol <= double.MaxValue * 0.5 ? tol * 1.01 : double.PositiveInfinity;
                for (int i = 0; i < total; ++i)
                {
                    Vector3d p = pts[i];
                    int best = i;
                    if (double.IsFinite(p.x))
                    {
                        double xLo = double.IsInfinity(searchPad) ? double.NegativeInfinity : Math.BitDecrement(p.x - searchPad);
                        double xHi = double.IsInfinity(searchPad) ? double.PositiveInfinity : Math.BitIncrement(p.x + searchPad);
                        if (double.IsNaN(xLo)) xLo = double.NegativeInfinity;
                        if (double.IsNaN(xHi)) xHi = double.PositiveInfinity;

                        int lo = 0, hi = total;
                        while (lo < hi)
                        {
                            int mid = lo + ((hi - lo) >> 1);
                            if (double.IsNaN(sortedX[mid]) || sortedX[mid] < xLo)
                                lo = mid + 1;
                            else
                                hi = mid;
                        }

                        for (int sk = lo; sk < total && sortedX[sk] <= xHi; ++sk)
                        {
                            int cand = order[sk];
                            if (cand < i && canonicalFlat[cand] == cand && cand < best && WithinTolerance(p, pts[cand], tol))
                                best = cand;
                        }
                    }
                    canonicalFlat[i] = best;
                    if (best == i)
                        sweepUnique++;
                }
                UniqueVertexCount = sweepUnique;
            }

            public bool TryGetExistingMeshId(int flatIdx, out int meshVid)
            {
                int rep = canonicalFlat[flatIdx];
                if (rep != flatIdx)
                {
                    meshVid = flatToMeshId[rep];
                    return meshVid >= 0;
                }
                meshVid = -1;
                return false;
            }

            public void RegisterMeshId(int flatIdx, int meshVid)
            {
                flatToMeshId[flatIdx] = meshVid;
            }

            static double NormalizeZero(double v) => v == 0.0 ? 0.0 : v;

            static bool WithinTolerance(Vector3d a, Vector3d b, double tol)
            {
                // Divide differences by tol before squaring so very small or very large tolerances do not underflow/overflow.
                double dx = (a.x - b.x) / tol;
                if (Math.Abs(dx) > 1.0) return false;
                double dy = (a.y - b.y) / tol;
                if (Math.Abs(dy) > 1.0) return false;
                double dz = (a.z - b.z) / tol;
                if (Math.Abs(dz) > 1.0) return false;
                return dx * dx + dy * dy + dz * dz <= 1.0;
            }
        }
    }

    /// <summary>Extension methods exporting <see cref="DMesh3"/> and <see cref="DPolyMesh"/> to <see cref="GodotMeshData"/>.</summary>
    public static class GodotMeshDataExtensions
    {
        /// <summary>Export this <see cref="DMesh3"/> to a headless-testable <see cref="GodotMeshData"/> container.</summary>
        public static GodotMeshData ToGodotMeshData(this DMesh3 mesh, GodotMeshExportOptions? options = null)
            => GodotMeshData.FromDMesh3(mesh, options);

        /// <summary>Export this <see cref="DPolyMesh"/> to a headless-testable <see cref="GodotMeshData"/> container.</summary>
        public static GodotMeshData ToGodotMeshData(this DPolyMesh polyMesh, GodotMeshExportOptions? options = null)
            => GodotMeshData.FromDPolyMesh(polyMesh, options);
    }
}
