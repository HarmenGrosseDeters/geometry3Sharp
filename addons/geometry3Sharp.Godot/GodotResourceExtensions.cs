// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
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
        /// <summary>
        /// Build a Godot <see cref="ArrayMesh"/> from all non-empty surfaces in <paramref name="data"/>.
        /// Each non-empty <see cref="GodotSurfaceData"/> becomes one triangle surface in order; empty surfaces
        /// (<c>Vertices.Length == 0</c> or <c>Indices.Length == 0</c>) are skipped.
        /// </summary>
        public static ArrayMesh ToArrayMesh(this GodotMeshData data)
        {
            if (data == null)
                throw new ArgumentNullException(nameof(data));

            var mesh = new ArrayMesh();
            mesh.UpdateArrayMesh(data);
            return mesh;
        }

        /// <summary>
        /// Clear all existing surfaces on <paramref name="target"/> and repopulate it in place from
        /// <paramref name="data"/> without allocating a new <see cref="ArrayMesh"/> resource.
        /// Note that Godot's default <c>AddSurfaceFromArrays</c> compresses normals (octahedral, ~1e-5)
        /// and vertex colors (RGBA8, step 1/255).
        /// </summary>
        public static void UpdateArrayMesh(this ArrayMesh target, GodotMeshData data)
        {
            if (target == null)
                throw new ArgumentNullException(nameof(target));
            if (data == null)
                throw new ArgumentNullException(nameof(data));

            target.ClearSurfaces();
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
                target.AddSurfaceFromArrays(Mesh.PrimitiveType.Triangles, arrays);
            }
        }

        /// <summary>
        /// Clear all existing surfaces on <paramref name="target"/> and repopulate it in place from
        /// <paramref name="mesh"/> without allocating a new <see cref="ArrayMesh"/> resource.
        /// Note that <c>ClearSurfaces()</c> clears surface materials stored on the <see cref="ArrayMesh"/>;
        /// attach persistent materials via <c>MeshInstance3D.SetSurfaceOverrideMaterial</c>.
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

        /// <summary>Create a <see cref="ConcavePolygonShape3D"/> directly from a <see cref="DMesh3"/>.</summary>
        public static ConcavePolygonShape3D ToConcavePolygonShape(this DMesh3 mesh, bool flipWinding = true, Vector3d originOffset = default)
            => GodotCollisionData.ToConcaveTriangleSoup(mesh, flipWinding, originOffset).ToConcavePolygonShape();
    }
}
