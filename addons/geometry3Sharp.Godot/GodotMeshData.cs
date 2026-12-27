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
        /// Export a <see cref="DMesh3"/> in a compact single pass, handling sparse post-deletion IDs and optional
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

            bool includeUVs = opt.IncludeUVs && mesh.HasVertexUVs;
            bool includeColors = opt.IncludeColors && mesh.HasVertexColors;
            bool splitGroups = opt.SplitByFaceGroups && mesh.HasTriangleGroups;
            bool flipWinding = opt.FlipWinding;
            bool flipV = opt.FlipV;

            if (!splitGroups)
            {
                var builder = new SurfaceBuilder(0, includeNormals, includeUVs, includeColors, mesh.VertexCount, checked(mesh.TriangleCount * 3));
                int[] localMap = new int[mesh.MaxVertexID];
                Array.Fill(localMap, -1);

                foreach (int tid in mesh.TriangleIndices())
                {
                    Index3i tri = mesh.GetTriangle(tid);
                    int a = GetOrAddDMeshVertex(tri.a, mesh, localMap, builder, computedNormals, offset, flipV, reject);
                    int b = GetOrAddDMeshVertex(tri.b, mesh, localMap, builder, computedNormals, offset, flipV, reject);
                    int c = GetOrAddDMeshVertex(tri.c, mesh, localMap, builder, computedNormals, offset, flipV, reject);
                    if (flipWinding)
                        builder.AddTriangle(a, c, b);
                    else
                        builder.AddTriangle(a, b, c);
                }

                return new GodotMeshData(new[] { builder.Build() });
            }

            var builders = new Dictionary<int, SurfaceBuilder>();
            var maps = new Dictionary<int, Dictionary<int, int>>();
            foreach (int tid in mesh.TriangleIndices())
            {
                int gid = mesh.GetTriangleGroup(tid);
                if (!builders.TryGetValue(gid, out SurfaceBuilder? builder))
                {
                    builder = new SurfaceBuilder(gid, includeNormals, includeUVs, includeColors);
                    builders[gid] = builder;
                    maps[gid] = new Dictionary<int, int>();
                }
                Dictionary<int, int> map = maps[gid];
                Index3i tri = mesh.GetTriangle(tid);
                int a = GetOrAddDMeshVertex(tri.a, mesh, map, builder, computedNormals, offset, flipV, reject);
                int b = GetOrAddDMeshVertex(tri.b, mesh, map, builder, computedNormals, offset, flipV, reject);
                int c = GetOrAddDMeshVertex(tri.c, mesh, map, builder, computedNormals, offset, flipV, reject);
                if (flipWinding)
                    builder.AddTriangle(a, c, b);
                else
                    builder.AddTriangle(a, b, c);
            }

            int[] groupIds = new int[builders.Count];
            builders.Keys.CopyTo(groupIds, 0);
            Array.Sort(groupIds);

            var surfaces = new GodotSurfaceData[groupIds.Length];
            for (int i = 0; i < groupIds.Length; ++i)
                surfaces[i] = builders[groupIds[i]].Build();

            return new GodotMeshData(surfaces);
        }

        /// <summary>
        /// Export a <see cref="DPolyMesh"/> using <see cref="DPolyMesh.TriangulateFace(int, List{Index3i})"/>
        /// (ear-clipping with fan fallback for degenerate or large faces), preserving face groups sorted ascending by
        /// <see cref="GodotSurfaceData.FaceGroupId"/>. Throws <see cref="ArgumentException"/> for invalid faces
        /// (and non-finite vertices when <see cref="GodotMeshExportOptions.RejectNonFinite"/> is <c>true</c>).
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
            bool flipWinding = opt.FlipWinding;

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

            Vector3[]? vertexNormals = null;
            if (includeNormals)
            {
                int nv = polyMesh.VertexCount;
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

                vertexNormals = new Vector3[nv];
                for (int i = 0; i < nv; ++i)
                {
                    Vector3d n = SafeNormalize(accumNormals[i]);
                    Vector3 nf = new Vector3((float)n.x, (float)n.y, (float)n.z);
                    if (reject && !IsFinite(nf))
                        throw new ArgumentException($"Computed normal for DPolyMesh vertex {i} is non-finite.", nameof(polyMesh));
                    vertexNormals[i] = nf;
                }
            }

            var builders = new Dictionary<int, SurfaceBuilder>();
            var maps = new Dictionary<int, Dictionary<int, int>>();
            for (int i = 0; i < allTris.Count; ++i)
            {
                int gid = triGroups[i];
                if (!builders.TryGetValue(gid, out SurfaceBuilder? builder))
                {
                    builder = new SurfaceBuilder(gid, includeNormals, false, false);
                    builders[gid] = builder;
                    maps[gid] = new Dictionary<int, int>();
                }
                Dictionary<int, int> map = maps[gid];
                Index3i t = allTris[i];
                int a = GetOrAddPolyVertex(t.a, polyMesh, vertexNormals, map, builder, offset, reject);
                int b = GetOrAddPolyVertex(t.b, polyMesh, vertexNormals, map, builder, offset, reject);
                int c = GetOrAddPolyVertex(t.c, polyMesh, vertexNormals, map, builder, offset, reject);
                if (flipWinding)
                    builder.AddTriangle(a, c, b);
                else
                    builder.AddTriangle(a, b, c);
            }

            int[] groupIds = new int[builders.Count];
            builders.Keys.CopyTo(groupIds, 0);
            Array.Sort(groupIds);

            var surfaces = new GodotSurfaceData[groupIds.Length];
            for (int i = 0; i < groupIds.Length; ++i)
                surfaces[i] = builders[groupIds[i]].Build();

            return new GodotMeshData(surfaces);
        }

        /// <summary>
        /// Reconstruct a <see cref="DMesh3"/> from all surfaces in this container, preserving normals, UVs, colors
        /// (RGB), and face groups. Note that Godot tangent arrays have no native <see cref="DMesh3"/> attribute slot
        /// and are validated (when <see cref="GodotMeshImportOptions.RejectNonFinite"/> is <c>true</c>) then ignored.
        /// Throws on out-of-range indices, non-finite values, or rejected triangles (<see cref="DMesh3.AppendTriangle(int, int, int, int)"/> &lt; 0).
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
            var mesh = new DMesh3(hasAnyNormals, hasAnyColors, hasAnyUVs, preserveGroups);
            bool flipWinding = opt.FlipWinding;
            bool flipV = opt.FlipV;
            bool weld = opt.WeldVertices;

            VertexWelder? welder = null;
            if (weld)
                welder = new VertexWelder(Surfaces, opt.WeldTolerance);

            int[][] surfaceVertexMaps = new int[Surfaces.Count][];
            List<byte>? realAttrFlags = (weld && (hasAnyNormals || hasAnyColors || hasAnyUVs)) ? new List<byte>() : null;
            int globalLocalIndex = 0;
            for (int si = 0; si < Surfaces.Count; ++si)
            {
                GodotSurfaceData s = Surfaces[si];
                int nv = s.Vertices.Length;
                int[] vmap = new int[nv];
                surfaceVertexMaps[si] = vmap;

                for (int vi = 0; vi < nv; ++vi)
                {
                    int flatIdx = globalLocalIndex++;
                    Vector3 vLocal = s.Vertices[vi];
                    if (welder != null && welder.TryGetExistingMeshId(flatIdx, out int existingVid))
                    {
                        vmap[vi] = existingVid;
                        if (realAttrFlags != null)
                        {
                            byte flags = realAttrFlags[existingVid];
                            if (hasAnyNormals && s.Normals != null && (flags & 1) == 0)
                            {
                                mesh.SetVertexNormal(existingVid, s.Normals[vi].ToG3f());
                                flags |= 1;
                            }
                            if (hasAnyColors && s.Colors != null && (flags & 2) == 0)
                            {
                                Color col = s.Colors[vi];
                                mesh.SetVertexColor(existingVid, new Vector3f(col.R, col.G, col.B));
                                flags |= 2;
                            }
                            if (hasAnyUVs && s.UVs != null && (flags & 4) == 0)
                            {
                                Vector2 uv = s.UVs[vi];
                                mesh.SetVertexUV(existingVid, new Vector2f(uv.X, flipV ? 1.0f - uv.Y : uv.Y));
                                flags |= 4;
                            }
                            realAttrFlags[existingVid] = flags;
                        }
                        continue;
                    }

                    Vector3d worldPos = vLocal.ToG3d(offset);
                    if (reject && !worldPos.IsFinite)
                        throw new ArgumentException($"Surface {si} vertex {vi} overflows double when adding OriginOffset.", nameof(options));

                    byte newFlags = 0;
                    var info = new NewVertexInfo(worldPos);
                    if (hasAnyNormals)
                    {
                        info.bHaveN = true;
                        if (s.Normals != null)
                        {
                            info.n = s.Normals[vi].ToG3f();
                            newFlags |= 1;
                        }
                        else
                        {
                            info.n = Vector3f.AxisY;
                        }
                    }
                    if (hasAnyColors)
                    {
                        info.bHaveC = true;
                        if (s.Colors != null)
                        {
                            info.c = new Vector3f(s.Colors[vi].R, s.Colors[vi].G, s.Colors[vi].B);
                            newFlags |= 2;
                        }
                        else
                        {
                            info.c = Vector3f.One;
                        }
                    }
                    if (hasAnyUVs)
                    {
                        info.bHaveUV = true;
                        if (s.UVs != null)
                        {
                            Vector2 uv = s.UVs[vi];
                            info.uv = new Vector2f(uv.X, flipV ? 1.0f - uv.Y : uv.Y);
                            newFlags |= 4;
                        }
                        else
                        {
                            info.uv = Vector2f.Zero;
                        }
                    }

                    int vid = mesh.AppendVertex(info);
                    vmap[vi] = vid;
                    if (realAttrFlags != null)
                    {
                        while (realAttrFlags.Count <= vid)
                            realAttrFlags.Add(0);
                        realAttrFlags[vid] = newFlags;
                    }
                    welder?.RegisterMeshId(flatIdx, vid);
                }
            }

            for (int si = 0; si < Surfaces.Count; ++si)
            {
                GodotSurfaceData s = Surfaces[si];
                int[] vmap = surfaceVertexMaps[si];
                int[] idx = s.Indices;
                int gid = preserveGroups ? s.FaceGroupId : -1;

                for (int ti = 0; ti < idx.Length; ti += 3)
                {
                    int a = vmap[idx[ti]];
                    int b = flipWinding ? vmap[idx[ti + 2]] : vmap[idx[ti + 1]];
                    int c = flipWinding ? vmap[idx[ti + 1]] : vmap[idx[ti + 2]];

                    if (weld && (a == b || b == c || c == a))
                        continue;

                    int tid = preserveGroups ? mesh.AppendTriangle(a, b, c, gid) : mesh.AppendTriangle(a, b, c);
                    if (tid < 0)
                    {
                        string reason = tid == DMesh3.NonManifoldID ? "NonManifoldID" : $"InvalidID ({tid})";
                        throw new InvalidOperationException(
                            $"DMesh3.AppendTriangle failed with {reason} on surface {si} (FaceGroupId={s.FaceGroupId}), triangle {ti / 3}, indices ({a}, {b}, {c}).");
                    }
                }
            }

            return mesh;
        }

        // --- Helpers ---

        static int GetOrAddDMeshVertex(
            int vid,
            DMesh3 mesh,
            int[] localMap,
            SurfaceBuilder builder,
            MeshNormals? computedNormals,
            Vector3d offset,
            bool flipV,
            bool reject)
        {
            int existing = localMap[vid];
            if (existing >= 0)
                return existing;
            int added = AddDMeshVertex(vid, mesh, builder, computedNormals, offset, flipV, reject);
            localMap[vid] = added;
            return added;
        }

        static int GetOrAddDMeshVertex(
            int vid,
            DMesh3 mesh,
            Dictionary<int, int> map,
            SurfaceBuilder builder,
            MeshNormals? computedNormals,
            Vector3d offset,
            bool flipV,
            bool reject)
        {
            if (map.TryGetValue(vid, out int existing))
                return existing;
            int added = AddDMeshVertex(vid, mesh, builder, computedNormals, offset, flipV, reject);
            map[vid] = added;
            return added;
        }

        static int AddDMeshVertex(
            int vid,
            DMesh3 mesh,
            SurfaceBuilder builder,
            MeshNormals? computedNormals,
            Vector3d offset,
            bool flipV,
            bool reject)
        {
            Vector3d p = mesh.GetVertex(vid);
            if (reject && !p.IsFinite)
                throw new ArgumentException($"DMesh3 vertex {vid} is non-finite: {p}.", nameof(mesh));
            Vector3 pf = p.ToGodot(offset);
            if (reject && !IsFinite(pf))
                throw new ArgumentException($"DMesh3 vertex {vid} overflows float after applying OriginOffset.", nameof(mesh));

            Vector3? n = null;
            if (builder.HasNormals)
            {
                Vector3 nf;
                if (computedNormals != null)
                {
                    Vector3d nd = computedNormals[vid];
                    nf = new Vector3((float)nd.x, (float)nd.y, (float)nd.z);
                }
                else
                {
                    Vector3f n3 = mesh.GetVertexNormal(vid);
                    nf = new Vector3(n3.x, n3.y, n3.z);
                }
                if (reject && !IsFinite(nf))
                    throw new ArgumentException($"DMesh3 vertex {vid} normal is non-finite.", nameof(mesh));
                n = nf;
            }

            Vector2? uv = null;
            if (builder.HasUVs)
            {
                Vector2f u = mesh.GetVertexUV(vid);
                Vector2 uvf = new Vector2(u.x, flipV ? 1.0f - u.y : u.y);
                if (reject && (!float.IsFinite(uvf.X) || !float.IsFinite(uvf.Y)))
                    throw new ArgumentException($"DMesh3 vertex {vid} UV is non-finite.", nameof(mesh));
                uv = uvf;
            }

            Color? c = null;
            if (builder.HasColors)
            {
                Vector3f col = mesh.GetVertexColor(vid);
                Color cf = new Color(col.x, col.y, col.z, 1.0f);
                if (reject && (!float.IsFinite(cf.R) || !float.IsFinite(cf.G) || !float.IsFinite(cf.B) || !float.IsFinite(cf.A)))
                    throw new ArgumentException($"DMesh3 vertex {vid} color is non-finite.", nameof(mesh));
                c = cf;
            }

            return builder.AddVertex(pf, n, uv, c);
        }

        static int GetOrAddPolyVertex(
            int vid,
            DPolyMesh polyMesh,
            Vector3[]? vertexNormals,
            Dictionary<int, int> map,
            SurfaceBuilder builder,
            Vector3d offset,
            bool reject)
        {
            if (map.TryGetValue(vid, out int existing))
                return existing;
            Vector3d p = polyMesh.GetVertex(vid);
            Vector3 pf = p.ToGodot(offset);
            if (reject && !IsFinite(pf))
                throw new ArgumentException($"DPolyMesh vertex {vid} overflows float after applying OriginOffset.", nameof(polyMesh));
            Vector3? n = vertexNormals != null ? vertexNormals[vid] : (Vector3?)null;
            int added = builder.AddVertex(pf, n, null, null);
            map[vid] = added;
            return added;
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

        sealed class SurfaceBuilder
        {
            readonly int faceGroupId;
            readonly List<Vector3> vertices;
            readonly List<Vector3>? normals;
            readonly List<Vector2>? uvs;
            readonly List<Color>? colors;
            readonly List<int> indices;

            public bool HasNormals => normals != null;
            public bool HasUVs => uvs != null;
            public bool HasColors => colors != null;

            public SurfaceBuilder(int faceGroupId, bool hasNormals, bool hasUVs, bool hasColors, int vCap = 0, int iCap = 0)
            {
                this.faceGroupId = faceGroupId;
                vertices = vCap > 0 ? new List<Vector3>(vCap) : new List<Vector3>();
                normals = hasNormals ? (vCap > 0 ? new List<Vector3>(vCap) : new List<Vector3>()) : null;
                uvs = hasUVs ? (vCap > 0 ? new List<Vector2>(vCap) : new List<Vector2>()) : null;
                colors = hasColors ? (vCap > 0 ? new List<Color>(vCap) : new List<Color>()) : null;
                indices = iCap > 0 ? new List<int>(iCap) : new List<int>();
            }

            public int AddVertex(Vector3 v, Vector3? n, Vector2? uv, Color? c)
            {
                int id = vertices.Count;
                vertices.Add(v);
                normals?.Add(n ?? Vector3.Up);
                uvs?.Add(uv ?? Vector2.Zero);
                colors?.Add(c ?? Colors.White);
                return id;
            }

            public void AddTriangle(int a, int b, int c)
            {
                indices.Add(a);
                indices.Add(b);
                indices.Add(c);
            }

            public GodotSurfaceData Build()
                => new GodotSurfaceData(
                    vertices.ToArray(),
                    indices.ToArray(),
                    faceGroupId,
                    normals?.ToArray(),
                    null,
                    uvs?.ToArray(),
                    colors?.ToArray());
        }

        /// <summary>
        /// Deterministic vertex welder operating strictly in local coordinates so <see cref="GodotMeshImportOptions.OriginOffset"/>
        /// never degrades weld precision. Picks the lowest-index representative within Euclidean distance <c>tol</c>.
        /// </summary>
        sealed class VertexWelder
        {
            readonly int[] canonicalFlat;
            readonly int[] flatToMeshId;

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
                        }
                    }
                    return;
                }

                double maxExtent = Math.Max(maxP.x - minP.x, Math.Max(maxP.y - minP.y, maxP.z - minP.z));
                bool hugeTol = tol > double.MaxValue * 0.5;
                double cell = hugeTol ? double.PositiveInfinity : tol * 1.01;
                bool canUseGrid = double.IsFinite(maxExtent) && (hugeTol || maxExtent == 0.0 || maxExtent / tol <= 1e13);
                if (canUseGrid)
                {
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
                            var key = (cx, cy, cz);
                            if (!grid.TryGetValue(key, out List<int>? list))
                            {
                                list = new List<int>(1);
                                grid[key] = list;
                            }
                            list.Add(i);
                        }
                    }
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
                }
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
