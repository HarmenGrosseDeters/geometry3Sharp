using System;
using System.Collections.Generic;

namespace g3
{
    /// <summary>The common wall of two materials of an <see cref="ExactMeshPartition"/> (see <see cref="ExactMeshPartition.Interfaces"/>).</summary>
    public readonly struct MaterialInterface
    {
        /// <summary>The material with the larger ID (always &gt; 0).</summary>
        public int Material { get; }
        /// <summary>The material on the other side; 0 is the outside (no material).</summary>
        public int Other { get; }
        /// <summary>The area of the wall in <see cref="ExactMeshPartition.Complex"/>, each triangle counted once.</summary>
        public double Area { get; }
        /// <summary>The number of triangles of the wall in <see cref="ExactMeshPartition.Complex"/>.</summary>
        public int TriangleCount { get; }

        /// <summary>Creates the description of a common wall.</summary>
        public MaterialInterface(int material, int other, double area, int triangleCount)
        {
            Material = material; Other = other; Area = area; TriangleCount = triangleCount;
        }
    }

    // which materials have a common wall, and how large it is
    public sealed partial class ExactMeshPartition
    {
        /// <summary>
        /// The walls between the materials: one entry for each pair with at least one common triangle, sorted by <see cref="MaterialInterface.Material"/>
        /// and <see cref="MaterialInterface.Other"/>; pairs with 0 are the walls to the outside. Two materials that meet only along edges or at corners have
        /// no common wall and no entry. The areas are those of the rounded <see cref="Complex"/>, summed in floating point
        /// (right for coordinates in the range of <see cref="SafeRounding"/>, 2^-200 to 2^200). Computed at each call.
        /// </summary>
        /// <returns>The walls; empty without a successful <see cref="Compute"/>.</returns>
        public MaterialInterface[] Interfaces()
        {
            return Complex == null ? new MaterialInterface[0] : interfaces_of(Complex, InterfaceMaterials);
        }

        // Interfaces, NeighborsOf, ExtractInterface and ExtractMaterial of a complex with the two materials of each triangle (also for MaterialComplex)
        internal static MaterialInterface[] interfaces_of(NTMesh3 complex, Index2i[] materials)
        {
            var walls = new SortedDictionary<(int, int), (double area, int count)>();
            int maxT = complex.MaxTriangleID;
            for (int tid = 0; tid < maxT; ++tid) {
                if (!complex.IsTriangle(tid)) continue;
                Index2i im = materials[tid];
                walls.TryGetValue((im.a, im.b), out (double area, int count) sum);
                Index3i t = complex.GetTriangle(tid);
                walls[(im.a, im.b)] = (sum.area + MathUtil.Area(complex.GetVertex(t.a), complex.GetVertex(t.b), complex.GetVertex(t.c)), sum.count + 1);
            }
            var result = new List<MaterialInterface>(walls.Count);
            foreach (var w in walls)
                result.Add(new MaterialInterface(w.Key.Item1, w.Key.Item2, w.Value.area, w.Value.count));
            return result.ToArray();
        }

        /// <summary>The materials that have a common wall with <paramref name="materialId"/>, sorted, without the outside (0). For 0: the materials with a wall to the outside.</summary>
        /// <returns>Material IDs; empty when the material does not exist or without a successful <see cref="Compute"/>.</returns>
        public int[] NeighborsOf(int materialId)
        {
            return Complex == null ? new int[0] : neighbors_of(Complex, InterfaceMaterials, materialId);
        }

        internal static int[] neighbors_of(NTMesh3 complex, Index2i[] materials, int materialId)
        {
            var result = new List<int>();
            int maxT = complex.MaxTriangleID;
            for (int tid = 0; tid < maxT; ++tid) {
                if (!complex.IsTriangle(tid)) continue;
                Index2i im = materials[tid];
                int other = im.a == materialId ? im.b : (im.b == materialId ? im.a : 0);
                if (other > 0)
                    add_sorted_unique(result, other);
            }
            return result.ToArray();
        }

        /// <summary>
        /// The common wall of two materials as a mesh, with normals from <paramref name="materialId"/> to <paramref name="otherId"/> (either can be 0, the
        /// outside). The mesh is open where the wall ends at a third material. Its triangles are those of <see cref="Complex"/>, bit for bit, except where the
        /// wall touches itself: it is separated there as in <see cref="ExtractMaterial"/>, at an edge if necessary by splitting its triangles at the middle
        /// of the edge. The mesh can then have more triangles than <see cref="MaterialInterface.TriangleCount"/>.
        /// </summary>
        /// <returns>The wall; empty when there is none or without a successful <see cref="Compute"/>.</returns>
        public DMesh3 ExtractInterface(int materialId, int otherId)
        {
            return Complex == null ? DMesh3.WithoutNormals() : extract_interface(Complex, InterfaceMaterials, materialId, otherId);
        }

        internal static DMesh3 extract_interface(NTMesh3 complex, Index2i[] materials, int materialId, int otherId)
        {
            var tris = new List<Index3i>();
            int maxT = complex.MaxTriangleID;
            for (int tid = 0; tid < maxT; ++tid) {
                if (!complex.IsTriangle(tid)) continue;
                Index2i im = materials[tid];
                Index3i t = complex.GetTriangle(tid);
                // (the normals of the complex point from im.a to im.b)
                if (im.a == materialId && im.b == otherId)
                    tris.Add(t);
                else if (im.b == materialId && im.a == otherId)
                    tris.Add(new Index3i(t.a, t.c, t.b));
            }
            return build_manifold(complex, tris);
        }
    }
}
