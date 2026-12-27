// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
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
        /// Throws <see cref="InvalidOperationException"/> if <see cref="ConvexHull3.Status"/> is not
        /// <see cref="ConvexHull3.HullStatus.Success"/>, and <see cref="ArgumentException"/> on non-finite or overflowing values.
        /// </summary>
        public static Vector3[] FromConvexHull(ConvexHull3 hull, Vector3d originOffset = default)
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
                Vector3 pf = p.ToGodot(originOffset);
                if (!GodotMeshData.IsFinite(pf))
                    throw new ArgumentException($"ConvexHull3 vertex {i} overflows float after applying originOffset.", nameof(hull));
                pts[i] = pf;
            }
            return pts;
        }

        /// <summary>
        /// Extract per-piece convex hull point arrays from <see cref="ConvexDecompositionPiece"/> entries,
        /// keeping only live vertices referenced by triangles in ascending vertex-ID order.
        /// </summary>
        public static Vector3[][] FromConvexDecomposition(IReadOnlyList<ConvexDecompositionPiece> pieces, Vector3d originOffset = default)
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
                hulls[i] = ExtractReferencedVertices(piece.Hull, originOffset, $"pieces[{i}].Hull");
            }
            return hulls;
        }

        /// <summary>
        /// Extract per-piece convex hull point arrays from <see cref="MeshConvexDecomposition.Pieces"/>.
        /// Accepts <see cref="ConvexDecompositionStatus.Success"/> and best-effort
        /// <see cref="ConvexDecompositionStatus.BudgetExceeded"/> results; throws <see cref="InvalidOperationException"/>
        /// for all other statuses (<c>NotComputed</c>, <c>InvalidInput</c>, <c>NotCleanInput</c>, <c>CutFailed</c>, <c>Cancelled</c>).
        /// </summary>
        public static Vector3[][] FromConvexDecomposition(MeshConvexDecomposition decomposition, Vector3d originOffset = default)
        {
            if (decomposition == null)
                throw new ArgumentNullException(nameof(decomposition));
            if (decomposition.Status != ConvexDecompositionStatus.Success &&
                decomposition.Status != ConvexDecompositionStatus.BudgetExceeded)
            {
                throw new InvalidOperationException(
                    $"MeshConvexDecomposition did not succeed (Status={decomposition.Status}): {decomposition.Error}");
            }
            return FromConvexDecomposition(decomposition.Pieces, originOffset);
        }

        /// <summary>
        /// Extract per-mesh compact convex hull point arrays from a sequence of convex <see cref="DMesh3"/> hulls,
        /// keeping only live vertices referenced by triangles in ascending vertex-ID order.
        /// </summary>
        public static Vector3[][] FromConvexMeshes(IEnumerable<DMesh3> meshes, Vector3d originOffset = default)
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
                result.Add(ExtractReferencedVertices(mesh, originOffset, $"meshes[{idx}]"));
                idx++;
            }
            return result.ToArray();
        }

        /// <summary>
        /// Export a <see cref="DMesh3"/> as a flat <c>3 * TriangleCount</c> triangle soup suitable for
        /// Godot's <c>ConcavePolygonShape3D</c>. Defaults to <paramref name="flipWinding"/> = <c>true</c>
        /// to match Godot's clockwise front-face convention. Handles sparse post-deletion IDs deterministically.
        /// </summary>
        public static Vector3[] ToConcaveTriangleSoup(DMesh3 mesh, bool flipWinding = true, Vector3d originOffset = default)
        {
            if (mesh == null)
                throw new ArgumentNullException(nameof(mesh));
            GodotMeshData.ValidateFinite(originOffset, nameof(originOffset));

            int triCount = mesh.TriangleCount;
            if (triCount == 0)
                return Array.Empty<Vector3>();

            var faces = new Vector3[checked(3 * triCount)];
            int k = 0;
            foreach (int tid in mesh.TriangleIndices())
            {
                Index3i t = mesh.GetTriangle(tid);
                Vector3 a = ConvertVertex(mesh, t.a, originOffset);
                Vector3 b = ConvertVertex(mesh, t.b, originOffset);
                Vector3 c = ConvertVertex(mesh, t.c, originOffset);
                faces[k++] = a;
                faces[k++] = flipWinding ? c : b;
                faces[k++] = flipWinding ? b : c;
            }
            return faces;
        }

        static Vector3[] ExtractReferencedVertices(DMesh3 mesh, Vector3d originOffset, string label)
        {
            if (mesh.TriangleCount == 0)
                return Array.Empty<Vector3>();

            bool[] used = new bool[mesh.MaxVertexID];
            int count = 0;
            foreach (int tid in mesh.TriangleIndices())
            {
                Index3i t = mesh.GetTriangle(tid);
                if (!used[t.a]) { used[t.a] = true; count++; }
                if (!used[t.b]) { used[t.b] = true; count++; }
                if (!used[t.c]) { used[t.c] = true; count++; }
            }

            var pts = new Vector3[count];
            int k = 0;
            for (int vid = 0; vid < used.Length; ++vid)
            {
                if (!used[vid])
                    continue;
                Vector3d p = mesh.GetVertex(vid);
                if (!p.IsFinite)
                    throw new ArgumentException($"{label} vertex {vid} is non-finite: {p}.");
                Vector3 pf = p.ToGodot(originOffset);
                if (!GodotMeshData.IsFinite(pf))
                    throw new ArgumentException($"{label} vertex {vid} overflows float after applying originOffset.");
                pts[k++] = pf;
            }
            return pts;
        }

        static Vector3 ConvertVertex(DMesh3 mesh, int vid, Vector3d originOffset)
        {
            Vector3d p = mesh.GetVertex(vid);
            if (!p.IsFinite)
                throw new ArgumentException($"DMesh3 vertex {vid} is non-finite: {p}.", nameof(mesh));
            Vector3 pf = p.ToGodot(originOffset);
            if (!GodotMeshData.IsFinite(pf))
                throw new ArgumentException($"DMesh3 vertex {vid} overflows float after applying originOffset.", nameof(mesh));
            return pf;
        }
    }
}
