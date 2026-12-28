using System;
using System.Collections.Generic;

namespace g3
{
    /// <summary>
    /// Several materials that fill space side by side, as one mesh of the walls between them: neighbours share a wall once, with the same corners, and each
    /// triangle knows the material on both of its sides. This is the result of an <see cref="ExactMeshPartition"/>
    /// (<c>new MaterialComplex(p.Complex, p.InterfaceMaterials)</c>), and what <see cref="MaterialComplexIO"/> writes to a file and reads back.
    /// </summary>
    public sealed class MaterialComplex
    {
        /// <summary>The walls. A corner line where three materials meet is an edge with three triangles, so this is no manifold.</summary>
        public NTMesh3 Mesh { get; }

        /// <summary>
        /// For each triangle ID of <see cref="Mesh"/> the materials (behind, in front): the normal of the triangle points from <c>a</c> to <c>b</c>, and
        /// <c>a &gt; b &gt;= 0</c>. 0 is the outside (no material). Entries of unused IDs have no meaning.
        /// </summary>
        public Index2i[] Materials { get; }

        /// <summary>Takes both as they are, without a copy.</summary>
        /// <exception cref="ArgumentException">A triangle has no entry, a negative material, or not <c>a &gt; b</c>.</exception>
        public MaterialComplex(NTMesh3 mesh, Index2i[] materials)
        {
            if (mesh == null) throw new ArgumentNullException(nameof(mesh));
            if (materials == null) throw new ArgumentNullException(nameof(materials));
            if (materials.Length < mesh.MaxTriangleID)
                throw new ArgumentException("MaterialComplex: " + materials.Length + " material pairs for triangle IDs up to " + (mesh.MaxTriangleID - 1), nameof(materials));
            foreach (int t in mesh.TriangleIndices())
                if (materials[t].b < 0 || materials[t].a <= materials[t].b)
                    throw new ArgumentException("MaterialComplex: triangle " + t + " has the materials " + materials[t].a + " and " + materials[t].b + ", the first must be the larger one and none negative", nameof(materials));
            Mesh = mesh;
            Materials = materials;
        }

        /// <summary>The materials that have a wall, sorted, without the outside (0).</summary>
        public int[] MaterialIds()
        {
            var ids = new SortedSet<int>();
            foreach (int t in Mesh.TriangleIndices()) {
                ids.Add(Materials[t].a);
                if (Materials[t].b > 0) ids.Add(Materials[t].b);
            }
            var result = new int[ids.Count];
            ids.CopyTo(result);
            return result;
        }

        /// <summary>One material as a mesh of its own, as <see cref="ExactMeshPartition.ExtractMaterial"/>: closed if the walls around it are complete. Empty for a material without a wall.</summary>
        public DMesh3 ExtractMaterial(int materialId)
        {
            return materialId <= 0 ? DMesh3.WithoutNormals() : ExactMeshPartition.extract_material(Mesh, Materials, materialId);
        }

        /// <summary>The common wall of two materials (either can be 0, the outside), as <see cref="ExactMeshPartition.ExtractInterface"/>.</summary>
        public DMesh3 ExtractInterface(int materialId, int otherId)
        {
            return ExactMeshPartition.extract_interface(Mesh, Materials, materialId, otherId);
        }

        /// <summary>The pairs of materials with a common wall and its area, as <see cref="ExactMeshPartition.Interfaces"/>.</summary>
        public MaterialInterface[] Interfaces()
        {
            return ExactMeshPartition.interfaces_of(Mesh, Materials);
        }

        /// <summary>The materials that have a common wall with this one, as <see cref="ExactMeshPartition.NeighborsOf"/>.</summary>
        public int[] NeighborsOf(int materialId)
        {
            return ExactMeshPartition.neighbors_of(Mesh, Materials, materialId);
        }
    }
}
