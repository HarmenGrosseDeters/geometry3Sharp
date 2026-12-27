using System.Collections.Generic;
using g3;

namespace g3.Examples
{
    /// <summary>
    /// Exact multi-material conformal partitioning of overlapping closed solids in a single exact arrangement,
    /// producing a shared-vertex <see cref="NTMesh3"/> complex, certified exact per-material volume intervals,
    /// and clean closed 2-manifold per-material extractions with bit-identical shared interfaces.
    /// </summary>
    public static class ExactMeshPartitionExample
    {
        static DMesh3 Box(Vector3d min, Vector3d max)
        {
            return new TrivialBox3Generator() {
                Box = new Box3d(0.5 * (min + max), 0.5 * (max - min))
            }.Generate().MakeDMesh();
        }

        /// <summary>
        /// Partitions three overlapping boxes under the default <see cref="PartitionMaterialRule.LowestIndexWins"/>
        /// rule (first input takes precedence on overlaps) and extracts one closed 2-manifold <see cref="DMesh3"/>
        /// per material with conformal bit-identical shared interface triangles.
        /// </summary>
        public static ExactMeshPartition PartitionThreeBoxes(out Dictionary<int, DMesh3> materials)
        {
            DMesh3 a = Box(new Vector3d(0, 0, 0), new Vector3d(2, 2, 2));
            DMesh3 b = Box(new Vector3d(1, 0.5, 0.5), new Vector3d(3, 2.5, 2.5));
            DMesh3 c = Box(new Vector3d(0.5, 1, 0.25), new Vector3d(2.5, 3, 2.25));

            var partition = new ExactMeshPartition(a, b, c) {
                Rule = PartitionMaterialRule.LowestIndexWins,   // default
                StrictRounding = true,
                TrackFaceProvenance = true
            };
            materials = new Dictionary<int, DMesh3>();
            if (!partition.Compute() || !partition.RoundingClean)
                return partition;

            foreach (int matId in partition.MaterialIds)
                materials[matId] = partition.ExtractMaterial(matId);
            return partition;
        }

        /// <summary>
        /// Partitions three overlapping boxes into all 7 distinct non-empty boolean occupancy regions
        /// (<see cref="PartitionMaterialRule.ExactOccupancyMask"/>) with deterministic lexicographic material IDs.
        /// </summary>
        public static ExactMeshPartition PartitionByOccupancyMask()
        {
            DMesh3 a = Box(new Vector3d(0, 0, 0), new Vector3d(2, 2, 2));
            DMesh3 b = Box(new Vector3d(1, 0.5, 0.5), new Vector3d(3, 2.5, 2.5));
            DMesh3 c = Box(new Vector3d(0.5, 1, 0.25), new Vector3d(2.5, 3, 2.25));

            var partition = new ExactMeshPartition(a, b, c) {
                Rule = PartitionMaterialRule.ExactOccupancyMask
            };
            partition.Compute();
            return partition;
        }

        /// <summary>
        /// A block with a core: the area that each pair of materials has in common (each wall once; 0 is the outside),
        /// the neighbours of the core, and the wall between core and block as a mesh with normals out of the core.
        /// </summary>
        public static MaterialInterface[] ListWalls(out int[] neighborsOfCore, out DMesh3 wallOfCore)
        {
            DMesh3 core = Box(new Vector3d(1, 1, 0), new Vector3d(2, 2, 3));     // material 1, from the bottom of the block to its top
            DMesh3 block = Box(new Vector3d(0, 0, 0), new Vector3d(3, 3, 3));    // material 2, the rest of the block

            var partition = new ExactMeshPartition(new[] { core, block }) { StrictRounding = true };
            partition.Compute();
            neighborsOfCore = partition.NeighborsOf(1);
            wallOfCore = partition.ExtractInterface(1, 2);
            return partition.Interfaces();
        }

        /// <summary>
        /// Saves all materials of a partition in one PLY file, each wall once with the materials on both of its sides, and reads it back:
        /// every material can be taken out of the file as a closed mesh. Returns null if a step fails.
        /// </summary>
        public static MaterialComplex SaveAndLoad(string path)
        {
            DMesh3 core = Box(new Vector3d(1, 1, 0), new Vector3d(2, 2, 3));
            DMesh3 block = Box(new Vector3d(0, 0, 0), new Vector3d(3, 3, 3));
            var partition = new ExactMeshPartition(new[] { core, block }) { StrictRounding = true };
            if (!partition.Compute())
                return null;

            var walls = new MaterialComplex(partition.Complex, partition.InterfaceMaterials);
            if (MaterialComplexIO.WriteFile(path, walls).code != IOCode.Ok)
                return null;
            IOReadResult read = MaterialComplexIO.ReadFile(path, ReadOptions.Defaults, out MaterialComplex loaded);
            return read.code == IOCode.Ok ? loaded : null;      // loaded.ExtractMaterial(1) is the core
        }
    }
}
