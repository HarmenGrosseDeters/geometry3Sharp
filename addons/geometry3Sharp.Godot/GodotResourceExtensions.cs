// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Globalization;
using Godot;

namespace g3
{
    /// <summary>
    /// Thin runtime glue converting pure managed geometry3Sharp.Godot buffers into Godot engine resources
    /// (<see cref="ArrayMesh"/>, <see cref="ConvexPolygonShape3D"/>, <see cref="ConcavePolygonShape3D"/>) and back.
    /// These methods invoke native Godot runtime bindings and are intended to run inside Godot 4.
    /// </summary>
    public static class GodotResourceExtensions
    {
        /// <summary>Maximum number of surfaces supported by a Godot 4 <see cref="ArrayMesh"/> (<c>RenderingServer.MaxMeshSurfaces</c>).</summary>
        public const int MaxArrayMeshSurfaces = 256;

        const string GroupSurfaceNamePrefix = "group_";

        /// <summary>
        /// Build a Godot <see cref="ArrayMesh"/> from all non-empty surfaces in <paramref name="data"/>.
        /// Each non-empty <see cref="GodotSurfaceData"/> becomes one triangle surface in order; empty surfaces
        /// (<c>Vertices.Length == 0</c> or <c>Indices.Length == 0</c>) are skipped.
        /// Throws <see cref="InvalidOperationException"/> if <paramref name="data"/> contains more than
        /// <see cref="MaxArrayMeshSurfaces"/> (256) non-empty surfaces.
        /// </summary>
        public static ArrayMesh ToArrayMesh(this GodotMeshData data)
        {
            if (data == null)
                throw new ArgumentNullException(nameof(data));

            ValidateSurfaceCount(data);
            var mesh = new ArrayMesh();
            mesh.UpdateArrayMesh(data);
            return mesh;
        }

        /// <summary>
        /// Validates that <paramref name="data"/> does not exceed Godot's <see cref="MaxArrayMeshSurfaces"/> (256) limit.
        /// Returns the number of non-empty surfaces, or throws <see cref="InvalidOperationException"/> before mutating
        /// any target <see cref="ArrayMesh"/>.
        /// </summary>
        internal static int ValidateSurfaceCount(GodotMeshData data)
        {
            int nonEmpty = 0;
            for (int i = 0; i < data.Surfaces.Count; ++i)
            {
                GodotSurfaceData s = data.Surfaces[i];
                if (s.Vertices.Length > 0 && s.Indices.Length > 0)
                    nonEmpty++;
            }
            if (nonEmpty > MaxArrayMeshSurfaces)
            {
                throw new InvalidOperationException(
                    $"Godot ArrayMesh supports at most {MaxArrayMeshSurfaces} surfaces, but the mesh data has {nonEmpty} non-empty surfaces (face groups). " +
                    "Set GodotMeshExportOptions.SplitByFaceGroups = false to export all triangles as a single surface.");
            }
            return nonEmpty;
        }

        internal static string FormatGroupSurfaceName(int faceGroupId)
            => string.Concat(GroupSurfaceNamePrefix, faceGroupId.ToString(CultureInfo.InvariantCulture));

        internal static bool TryParseGroupSurfaceName(string? name, out int faceGroupId)
        {
            if (name != null &&
                name.StartsWith(GroupSurfaceNamePrefix, StringComparison.Ordinal) &&
                int.TryParse(name.AsSpan(GroupSurfaceNamePrefix.Length), NumberStyles.Integer, CultureInfo.InvariantCulture, out faceGroupId))
            {
                return true;
            }
            faceGroupId = 0;
            return false;
        }

        /// <summary>
        /// Clear all existing surfaces on <paramref name="target"/> and repopulate it in place from
        /// <paramref name="data"/> without allocating a new <see cref="ArrayMesh"/> resource.
        /// Throws <see cref="InvalidOperationException"/> before clearing <paramref name="target"/> if
        /// <paramref name="data"/> contains more than <see cref="MaxArrayMeshSurfaces"/> (256) non-empty surfaces.
        /// Each created surface is named <c>group_&lt;FaceGroupId&gt;</c>, and materials previously assigned via
        /// <see cref="Mesh.SurfaceSetMaterial"/> are automatically restored matched by face group ID
        /// (even when groups appear, vanish, or reorder). Note that Godot's default <c>AddSurfaceFromArrays</c>
        /// compresses normals (octahedral, ~1e-5) and vertex colors (RGBA8, step 1/255).
        /// </summary>
        public static void UpdateArrayMesh(this ArrayMesh target, GodotMeshData data)
        {
            if (target == null)
                throw new ArgumentNullException(nameof(target));
            if (data == null)
                throw new ArgumentNullException(nameof(data));

            // Validate before ClearSurfaces so a refused update leaves the existing ArrayMesh untouched.
            int nonEmptyCount = ValidateSurfaceCount(data);

            // Preserve surface materials assigned on the ArrayMesh, matched by face group name (group_<id>).
            Dictionary<int, Material>? savedByGroup = null;
            Dictionary<int, Material>? savedByIndex = null;
            bool hasGroupNamedSurfaces = false;
            int prevSurfaceCount = target.GetSurfaceCount();
            for (int i = 0; i < prevSurfaceCount; ++i)
            {
                string prevName = target.SurfaceGetName(i);
                bool isGroupName = TryParseGroupSurfaceName(prevName, out int prevGroupId);
                if (isGroupName)
                    hasGroupNamedSurfaces = true;

                Material? prevMat = target.SurfaceGetMaterial(i);
                if (prevMat == null)
                    continue;

                if (isGroupName)
                {
                    savedByGroup ??= new Dictionary<int, Material>();
                    savedByGroup[prevGroupId] = prevMat;
                }
                else
                {
                    savedByIndex ??= new Dictionary<int, Material>();
                    savedByIndex[i] = prevMat;
                }
            }

            target.ClearSurfaces();
            if (nonEmptyCount == 0)
            {
                GC.KeepAlive(target);
                return;
            }

            // Explicitly allocate and keep alive empty blendShapes / lods containers across AddSurfaceFromArrays
            // so a concurrent .NET GC cannot finalize GodotSharp's temporary default wrappers mid-call.
            var noShapes = new Godot.Collections.Array<Godot.Collections.Array>();
            using var noLods = new Godot.Collections.Dictionary();
            int surfaceIndex = 0;

            for (int i = 0; i < data.Surfaces.Count; ++i)
            {
                GodotSurfaceData s = data.Surfaces[i];
                if (s.Vertices.Length == 0 || s.Indices.Length == 0)
                    continue;
                using var arrays = new Godot.Collections.Array();
                arrays.Resize((int)Mesh.ArrayType.Max);
                using (Variant v = Variant.CreateFrom(s.Vertices))
                    arrays[(int)Mesh.ArrayType.Vertex] = v;
                if (s.Normals != null)
                {
                    using Variant v = Variant.CreateFrom(s.Normals);
                    arrays[(int)Mesh.ArrayType.Normal] = v;
                }
                if (s.Tangents != null)
                {
                    using Variant v = Variant.CreateFrom(s.Tangents);
                    arrays[(int)Mesh.ArrayType.Tangent] = v;
                }
                if (s.UVs != null)
                {
                    using Variant v = Variant.CreateFrom(s.UVs);
                    arrays[(int)Mesh.ArrayType.TexUV] = v;
                }
                if (s.Colors != null)
                {
                    using Variant v = Variant.CreateFrom(s.Colors);
                    arrays[(int)Mesh.ArrayType.Color] = v;
                }
                using (Variant v = Variant.CreateFrom(s.Indices))
                    arrays[(int)Mesh.ArrayType.Index] = v;

                target.AddSurfaceFromArrays(Mesh.PrimitiveType.Triangles, arrays, noShapes, noLods);
                GC.KeepAlive(arrays);
                GC.KeepAlive(noShapes);
                GC.KeepAlive(noLods);

                target.SurfaceSetName(surfaceIndex, FormatGroupSurfaceName(s.FaceGroupId));
                Material? restoredMat = null;
                if (savedByGroup != null && savedByGroup.TryGetValue(s.FaceGroupId, out Material? byGroup))
                    restoredMat = byGroup;
                else if (!hasGroupNamedSurfaces && savedByIndex != null && savedByIndex.TryGetValue(surfaceIndex, out Material? byIdx))
                    restoredMat = byIdx;

                if (restoredMat != null)
                {
                    target.SurfaceSetMaterial(surfaceIndex, restoredMat);
                    GC.KeepAlive(restoredMat);
                }

                surfaceIndex++;
            }

            GC.KeepAlive(noShapes);
            GC.KeepAlive(noLods);
            GC.KeepAlive(savedByGroup);
            GC.KeepAlive(savedByIndex);
            GC.KeepAlive(target);
        }

        /// <summary>
        /// Clear all existing surfaces on <paramref name="target"/> and repopulate it in place from
        /// <paramref name="mesh"/> without allocating a new <see cref="ArrayMesh"/> resource.
        /// Per-surface materials set via <see cref="Mesh.SurfaceSetMaterial"/> are preserved matched by face group
        /// (for a single material across all surfaces including empty clears, use <c>MeshInstance3D.MaterialOverride</c>).
        /// </summary>
        public static void UpdateArrayMesh(this ArrayMesh target, DMesh3 mesh, GodotMeshExportOptions? options = null)
        {
            if (target == null)
                throw new ArgumentNullException(nameof(target));
            if (mesh == null)
                throw new ArgumentNullException(nameof(mesh));

            target.UpdateArrayMesh(GodotMeshData.FromDMesh3(mesh, options));
        }

        /// <summary>
        /// Clear all existing surfaces on <paramref name="target"/> and repopulate it in place from
        /// <paramref name="polyMesh"/> without allocating a new <see cref="ArrayMesh"/> resource.
        /// Per-surface materials set via <see cref="Mesh.SurfaceSetMaterial"/> are preserved matched by face group
        /// (for a single material across all surfaces including empty clears, use <c>MeshInstance3D.MaterialOverride</c>).
        /// </summary>
        public static void UpdateArrayMesh(this ArrayMesh target, DPolyMesh polyMesh, GodotMeshExportOptions? options = null)
        {
            if (target == null)
                throw new ArgumentNullException(nameof(target));
            if (polyMesh == null)
                throw new ArgumentNullException(nameof(polyMesh));

            target.UpdateArrayMesh(GodotMeshData.FromDPolyMesh(polyMesh, options));
        }

        /// <summary>Export a <see cref="DMesh3"/> directly to a Godot <see cref="ArrayMesh"/>.</summary>
        public static ArrayMesh ToArrayMesh(this DMesh3 mesh, GodotMeshExportOptions? options = null)
            => GodotMeshData.FromDMesh3(mesh, options).ToArrayMesh();

        /// <summary>Export a <see cref="DPolyMesh"/> directly to a Godot <see cref="ArrayMesh"/>.</summary>
        public static ArrayMesh ToArrayMesh(this DPolyMesh polyMesh, GodotMeshExportOptions? options = null)
            => GodotMeshData.FromDPolyMesh(polyMesh, options).ToArrayMesh();

        /// <summary>
        /// Extract pure managed <see cref="GodotMeshData"/> from a triangle <see cref="ArrayMesh"/>.
        /// Reads <c>Vertex</c>, <c>Normal</c>, <c>Tangent</c>, <c>TexUV</c>, <c>Color</c>, and <c>Index</c> arrays;
        /// <c>TexUV2</c>, bones/weights, custom channels, and surface materials are dropped.
        /// Each surface's zero-based surface index (<c>0, 1, 2, ...</c>) is assigned as
        /// <see cref="GodotSurfaceData.FaceGroupId"/>, so arbitrary <see cref="DMesh3"/> face group IDs (for example
        /// <c>7, 42, 100</c>) are not preserved across an <see cref="ArrayMesh"/> round-trip. Non-indexed surfaces are
        /// assigned sequential indices <c>0, 1, ..., VertexCount - 1</c>. Throws
        /// <see cref="NotSupportedException"/> if any surface uses a non-triangle primitive type.
        /// </summary>
        public static GodotMeshData ToGodotMeshData(this ArrayMesh mesh)
        {
            if (mesh == null)
                throw new ArgumentNullException(nameof(mesh));

            int surfaceCount = mesh.GetSurfaceCount();
            var surfaces = new GodotSurfaceData[surfaceCount];
            for (int si = 0; si < surfaceCount; ++si)
            {
                Mesh.PrimitiveType prim = mesh.SurfaceGetPrimitiveType(si);
                if (prim != Mesh.PrimitiveType.Triangles)
                    throw new NotSupportedException($"ArrayMesh surface {si} uses unsupported primitive type {prim}; only Triangles are supported.");

                using Godot.Collections.Array arrays = mesh.SurfaceGetArrays(si);
                using Variant vVerts = arrays[(int)Mesh.ArrayType.Vertex];
                if (vVerts.VariantType == Variant.Type.Nil)
                    throw new InvalidOperationException($"ArrayMesh surface {si} has no vertex array.");
                Vector3[] vertices = vVerts.AsVector3Array();

                using Variant vNormals = arrays[(int)Mesh.ArrayType.Normal];
                Vector3[]? normals = vNormals.VariantType == Variant.Type.Nil ? null : vNormals.AsVector3Array();

                using Variant vTangents = arrays[(int)Mesh.ArrayType.Tangent];
                float[]? tangents = vTangents.VariantType == Variant.Type.Nil ? null : vTangents.AsFloat32Array();

                using Variant vUVs = arrays[(int)Mesh.ArrayType.TexUV];
                Vector2[]? uvs = vUVs.VariantType == Variant.Type.Nil ? null : vUVs.AsVector2Array();

                using Variant vColors = arrays[(int)Mesh.ArrayType.Color];
                Color[]? colors = vColors.VariantType == Variant.Type.Nil ? null : vColors.AsColorArray();

                using Variant vIndices = arrays[(int)Mesh.ArrayType.Index];
                int[] indices;
                if (vIndices.VariantType == Variant.Type.Nil)
                {
                    if (vertices.Length % 3 != 0)
                        throw new InvalidOperationException($"Non-indexed ArrayMesh surface {si} vertex count ({vertices.Length}) is not a multiple of 3.");
                    indices = new int[vertices.Length];
                    for (int k = 0; k < indices.Length; ++k)
                        indices[k] = k;
                }
                else
                {
                    indices = vIndices.AsInt32Array();
                }

                surfaces[si] = new GodotSurfaceData(vertices, indices, si, normals, tangents, uvs, colors);
            }

            return new GodotMeshData(surfaces);
        }

        /// <summary>Import a triangle <see cref="ArrayMesh"/> into a <see cref="DMesh3"/>.</summary>
        public static DMesh3 ToDMesh3(this ArrayMesh mesh, GodotMeshImportOptions? options = null)
            => mesh.ToGodotMeshData().ToDMesh3(options);

        /// <summary>
        /// Create one <see cref="ConvexPolygonShape3D"/> per hull point array.
        /// Godot physics expects at least 4 non-coplanar points per 3D convex collision shape.
        /// </summary>
        public static ConvexPolygonShape3D[] ToConvexPolygonShapes(this Vector3[][] hulls)
        {
            if (hulls == null)
                throw new ArgumentNullException(nameof(hulls));

            var shapes = new ConvexPolygonShape3D[hulls.Length];
            for (int i = 0; i < hulls.Length; ++i)
            {
                Vector3[] pts = hulls[i] ?? throw new ArgumentException($"Hull point array at index {i} is null.", nameof(hulls));
                shapes[i] = new ConvexPolygonShape3D { Points = pts };
            }
            return shapes;
        }

        /// <summary>
        /// Create a single <see cref="ConvexPolygonShape3D"/> from a hull point array.
        /// Godot physics expects at least 4 non-coplanar points for a 3D convex collision shape.
        /// </summary>
        public static ConvexPolygonShape3D ToConvexPolygonShape(this Vector3[] hullPoints)
        {
            if (hullPoints == null)
                throw new ArgumentNullException(nameof(hullPoints));
            return new ConvexPolygonShape3D { Points = hullPoints };
        }

        /// <summary>Create a <see cref="ConcavePolygonShape3D"/> from a flat triangle soup (<c>3 * TriangleCount</c> vertices).</summary>
        public static ConcavePolygonShape3D ToConcavePolygonShape(this Vector3[] faces)
        {
            if (faces == null)
                throw new ArgumentNullException(nameof(faces));
            if (faces.Length % 3 != 0)
                throw new ArgumentException("Triangle soup length must be a multiple of 3.", nameof(faces));
            var shape = new ConcavePolygonShape3D();
            shape.SetFaces(faces);
            return shape;
        }

        /// <summary>
        /// Create a <see cref="ConcavePolygonShape3D"/> directly from a <see cref="DMesh3"/>.
        /// When <paramref name="zUpMesh"/> is <c>true</c>, the g3 Z-up vertices are rotated to Godot Y-up
        /// (<c>(x, y, z)</c> to <c>(x, z, -y)</c>) via <see cref="GodotMathInterop.ToGodotFromZUp"/> after subtracting
        /// <paramref name="originOffset"/> in g3 axes. Experimental (#4778, review 2027-01-28): stays off by default;
        /// callers whose data has z as up turn it on, and all others must not change.
        /// </summary>
        public static ConcavePolygonShape3D ToConcavePolygonShape(this DMesh3 mesh, bool flipWinding = true, Vector3d originOffset = default, bool zUpMesh = false)
            => GodotCollisionData.ToConcaveTriangleSoup(mesh, flipWinding, originOffset, zUpMesh).ToConcavePolygonShape();
    }
}
