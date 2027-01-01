// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Runtime.InteropServices;
using Godot;
using gs;

namespace g3
{
    /// <summary>
    /// Pure managed extraction of Godot physics collision buffers from <see cref="ConvexHull3"/>,
    /// <see cref="MeshConvexDecomposition"/>, and <see cref="DMesh3"/>. Headless-testable without a Godot runtime.
    /// </summary>
    public static class GodotCollisionData
    {
        /// <summary>
        /// Extract hull point coordinates from a completed <see cref="ConvexHull3"/>, shifted by
        /// <paramref name="originOffset"/> in <c>double</c> precision before narrowing to <c>float</c>.
        /// When <paramref name="zUpMesh"/> is <c>true</c>, the g3 Z-up points are rotated to Godot Y-up
        /// (<c>(x, y, z)</c> to <c>(x, z, -y)</c>) via <see cref="GodotMathInterop.ToGodotFromZUp"/> after subtracting
        /// <paramref name="originOffset"/> in g3 axes. Experimental (#4778, review 2027-01-28): stays off by default;
        /// callers whose data has z as up turn it on, and all others must not change.
        /// Throws <see cref="InvalidOperationException"/> if <see cref="ConvexHull3.Status"/> is not
        /// <see cref="ConvexHull3.HullStatus.Success"/>, and <see cref="ArgumentException"/> on non-finite or overflowing values.
        /// </summary>
        public static Vector3[] FromConvexHull(ConvexHull3 hull, Vector3d originOffset = default, bool zUpMesh = false)
        {
            if (hull == null)
                throw new ArgumentNullException(nameof(hull));
            if (hull.Status != ConvexHull3.HullStatus.Success)
                throw new InvalidOperationException($"ConvexHull3 has not succeeded (Status={hull.Status}): {hull.Error}");
            GodotMeshData.ValidateFinite(originOffset, nameof(originOffset));

            Vector3d[] src = hull.HullVertices;
            var pts = new Vector3[src.Length];
            for (int i = 0; i < src.Length; ++i)
            {
                Vector3d p = src[i];
                if (!p.IsFinite)
                    throw new ArgumentException($"ConvexHull3 vertex {i} is non-finite: {p}.", nameof(hull));
                Vector3 pf = zUpMesh ? p.ToGodotFromZUp(originOffset) : p.ToGodot(originOffset);
                if (!GodotMeshData.IsFinite(pf))
                    throw new ArgumentException($"ConvexHull3 vertex {i} overflows float after applying originOffset.", nameof(hull));
                pts[i] = pf;
            }
            return pts;
        }

        /// <summary>
        /// Extract per-piece convex hull point arrays from <see cref="ConvexDecompositionPiece"/> entries,
        /// keeping only live vertices referenced by triangles in ascending vertex-ID order.
        /// When <paramref name="zUpMesh"/> is <c>true</c>, the g3 Z-up points are rotated to Godot Y-up
        /// (<c>(x, y, z)</c> to <c>(x, z, -y)</c>) via <see cref="GodotMathInterop.ToGodotFromZUp"/> after subtracting
        /// <paramref name="originOffset"/> in g3 axes. Experimental (#4778, review 2027-01-28): stays off by default;
        /// callers whose data has z as up turn it on, and all others must not change.
        /// </summary>
        public static Vector3[][] FromConvexDecomposition(IReadOnlyList<ConvexDecompositionPiece> pieces, Vector3d originOffset = default, bool zUpMesh = false)
        {
            if (pieces == null)
                throw new ArgumentNullException(nameof(pieces));
            GodotMeshData.ValidateFinite(originOffset, nameof(originOffset));

            var hulls = new Vector3[pieces.Count][];
            for (int i = 0; i < pieces.Count; ++i)
            {
                ConvexDecompositionPiece piece = pieces[i] ?? throw new ArgumentException($"Piece at index {i} is null.", nameof(pieces));
                if (piece.Hull == null)
                    throw new ArgumentException($"Piece at index {i} has a null Hull mesh.", nameof(pieces));
                hulls[i] = ExtractReferencedVertices(piece.Hull, originOffset, zUpMesh, $"pieces[{i}].Hull");
            }
            return hulls;
        }

        /// <summary>
        /// Extract per-piece convex hull point arrays from <see cref="MeshConvexDecomposition.Pieces"/>.
        /// Requires <see cref="ConvexDecompositionStatus.Success"/> by default and throws
        /// <see cref="InvalidOperationException"/> for all other statuses, including
        /// <see cref="ConvexDecompositionStatus.BudgetExceeded"/> (which may have overlapping hulls,
        /// missed vertex caps, or concavity above the threshold). Pass <paramref name="allowBestEffort"/> = <c>true</c>
        /// to explicitly accept <see cref="ConvexDecompositionStatus.BudgetExceeded"/> best-effort hulls;
        /// <c>NotComputed</c>, <c>InvalidInput</c>, <c>NotCleanInput</c>, <c>CutFailed</c>, and <c>Cancelled</c> always throw.
        /// A <c>Success</c> with <see cref="MeshConvexDecomposition.UsedOverlapFallback"/> is returned as it is: its hulls may overlap.
        /// When <paramref name="zUpMesh"/> is <c>true</c>, the g3 Z-up points are rotated to Godot Y-up
        /// (<c>(x, y, z)</c> to <c>(x, z, -y)</c>) via <see cref="GodotMathInterop.ToGodotFromZUp"/> after subtracting
        /// <paramref name="originOffset"/> in g3 axes. Experimental (#4778, review 2027-01-28): stays off by default;
        /// callers whose data has z as up turn it on, and all others must not change.
        /// </summary>
        public static Vector3[][] FromConvexDecomposition(
            MeshConvexDecomposition decomposition,
            Vector3d originOffset = default,
            bool allowBestEffort = false,
            bool zUpMesh = false)
        {
            if (decomposition == null)
                throw new ArgumentNullException(nameof(decomposition));
            if (decomposition.Status == ConvexDecompositionStatus.BudgetExceeded && !allowBestEffort)
            {
                throw new InvalidOperationException(
                    $"MeshConvexDecomposition stopped with Status={decomposition.Status} (best-effort hulls may overlap, exceed vertex caps, or exceed the concavity threshold): {decomposition.Error}. Pass allowBestEffort: true to use them explicitly.");
            }
            if (decomposition.Status != ConvexDecompositionStatus.Success &&
                !(allowBestEffort && decomposition.Status == ConvexDecompositionStatus.BudgetExceeded))
            {
                throw new InvalidOperationException(
                    $"MeshConvexDecomposition did not succeed (Status={decomposition.Status}): {decomposition.Error}");
            }
            return FromConvexDecomposition(decomposition.Pieces, originOffset, zUpMesh);
        }

        /// <summary>
        /// Extract per-mesh compact convex hull point arrays from a sequence of convex <see cref="DMesh3"/> hulls,
        /// keeping only live vertices referenced by triangles in ascending vertex-ID order.
        /// When <paramref name="zUpMesh"/> is <c>true</c>, the g3 Z-up points are rotated to Godot Y-up
        /// (<c>(x, y, z)</c> to <c>(x, z, -y)</c>) via <see cref="GodotMathInterop.ToGodotFromZUp"/> after subtracting
        /// <paramref name="originOffset"/> in g3 axes. Experimental (#4778, review 2027-01-28): stays off by default;
        /// callers whose data has z as up turn it on, and all others must not change.
        /// </summary>
        public static Vector3[][] FromConvexMeshes(IEnumerable<DMesh3> meshes, Vector3d originOffset = default, bool zUpMesh = false)
        {
            if (meshes == null)
                throw new ArgumentNullException(nameof(meshes));
            GodotMeshData.ValidateFinite(originOffset, nameof(originOffset));

            var result = new List<Vector3[]>();
            int idx = 0;
            foreach (DMesh3 mesh in meshes)
            {
                if (mesh == null)
                    throw new ArgumentException($"Hull mesh at index {idx} is null.", nameof(meshes));
                result.Add(ExtractReferencedVertices(mesh, originOffset, zUpMesh, $"meshes[{idx}]"));
                idx++;
            }
            return result.ToArray();
        }

        /// <summary>
        /// Export a <see cref="DMesh3"/> via <see cref="DMesh3Buffers.CopyTriangleSoup(DMesh3, Span{float}, bool, Vector3d)"/>
        /// as a flat <c>3 * TriangleCount</c> triangle soup suitable for Godot's <c>ConcavePolygonShape3D</c>.
        /// Defaults to <paramref name="flipWinding"/> = <c>true</c> to match Godot's clockwise front-face convention.
        /// When <paramref name="zUpMesh"/> is <c>true</c>, the g3 Z-up vertices are rotated to Godot Y-up
        /// (<c>(x, y, z)</c> to <c>(x, z, -y)</c>) via <see cref="GodotMathInterop.ToGodotFromZUp"/> after subtracting
        /// <paramref name="originOffset"/> in g3 axes. Experimental (#4778, review 2027-01-28): stays off by default;
        /// callers whose data has z as up turn it on, and all others must not change.
        /// Handles sparse post-deletion IDs deterministically.
        /// </summary>
        public static Vector3[] ToConcaveTriangleSoup(DMesh3 mesh, bool flipWinding = true, Vector3d originOffset = default, bool zUpMesh = false)
        {
            if (mesh == null)
                throw new ArgumentNullException(nameof(mesh));
            GodotMeshData.ValidateFinite(originOffset, nameof(originOffset));

            int triCount = mesh.TriangleCount;
            if (triCount == 0)
                return Array.Empty<Vector3>();

            var faces = new Vector3[checked(3 * triCount)];
            DMesh3Buffers.CopyTriangleSoup(mesh, MemoryMarshal.Cast<Vector3, float>(faces.AsSpan()), flipWinding, originOffset);
            for (int i = 0; i < faces.Length; ++i)
            {
                Vector3 v = faces[i];
                if (!GodotMeshData.IsFinite(v))
                    throw new ArgumentException($"DMesh3 triangle soup vertex {i} is non-finite or overflows float after applying originOffset.", nameof(mesh));
                if (zUpMesh)
                    faces[i] = GodotMathInterop.ConvertZUpToGodot(v);
            }
            return faces;
        }

        static Vector3[] ExtractReferencedVertices(DMesh3 mesh, Vector3d originOffset, bool zUpMesh, string label)
        {
            if (mesh.TriangleCount == 0)
                return Array.Empty<Vector3>();

            CompactMeshBuffersFloat compact = DMesh3Buffers.ToCompactBuffersFloat(mesh, new MeshBufferExportOptions
            {
                OriginOffset = originOffset,
                IncludeNormals = false,
                IncludeUVs = false,
                IncludeColors = false,
                IncludeFaceGroups = false,
                IncludeIdMaps = false,
                OmitUnusedVertices = true
            });

            return GodotMeshData.UnpackVector3(compact.Positions, compact.VertexCount, reject: true, label, nameof(mesh), zUpMesh);
        }
    }
}
