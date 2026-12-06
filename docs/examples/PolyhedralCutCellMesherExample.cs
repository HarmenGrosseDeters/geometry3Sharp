using System.Collections.Generic;
using g3;

namespace g3.Examples
{
    /// <summary>
    /// Exact multi-material polyhedral and cut-cell volumetric meshing via <see cref="PolyhedralCutCellMesher"/>,
    /// producing zero-offset conformal <see cref="PolyhedralMesh3"/> cell complexes with bit-identical shared faces,
    /// zero hanging nodes, and exact rational per-cell and per-material volume conservation.
    /// </summary>
    public static class PolyhedralCutCellMesherExample
    {
        static DMesh3 Box(Vector3d min, Vector3d max)
        {
            return new TrivialBox3Generator() {
                Box = new Box3d(0.5 * (min + max), 0.5 * (max - min))
            }.Generate().MakeDMesh();
        }

        /// <summary>
        /// Meshes two overlapping boxes into a conformal 2-material cut-cell complex on a 2x2x2 uniform grid.
        /// </summary>
        public static PolyhedralCutCellMesher MeshTwoMaterialUniformGrid()
        {
            DMesh3 outer = Box(new Vector3d(0, 0, 0), new Vector3d(4, 4, 4));
            DMesh3 insert = Box(new Vector3d(1, 1, 1), new Vector3d(3, 3, 3));

            var mesher = new PolyhedralCutCellMesher(new[] { outer, insert }) {
                Rule = PartitionMaterialRule.HighestIndexWins,
                CutMode = PolyhedralCutMode.UniformGrid,
                GridResolution = new Index3i(2, 2, 2)
            };
            mesher.Compute();
            return mesher;
        }

        /// <summary>
        /// Meshes a hollow box (<c>[0,4]^3</c> minus void cavity <c>[1,3]^3</c>) split across the cavity by an
        /// exact custom rational plane at <c>x = 2</c>, producing two conformal cells with an annular shared cap face.
        /// </summary>
        public static PolyhedralCutCellMesher MeshHollowBoxCustomPlane()
        {
            DMesh3 outer = Box(new Vector3d(0, 0, 0), new Vector3d(4, 4, 4));
            DMesh3 cavity = Box(new Vector3d(1, 1, 1), new Vector3d(3, 3, 3));

            var mesher = new PolyhedralCutCellMesher(new[] { outer, cavity }) {
                Rule = PartitionMaterialRule.Custom,
                MaterialOf = w => (w[0] > 0 && w[1] == 0) ? 1 : 0,
                CutMode = PolyhedralCutMode.CustomPlanes,
                CustomPlanes = new List<RationalPlane> { new RationalPlane(0, 2, 1) }
            };
            mesher.Compute();
            return mesher;
        }
    }
}
