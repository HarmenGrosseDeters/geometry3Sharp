using g3;
using gs;

namespace g3.Examples
{
    /// <summary>
    /// Opt-in tetrahedral meshing size controls: curvature-driven sizing with boundary refinement
    /// (CurvatureSizingFactor + BoundaryFollowsSize) and target element count budgeting (TargetTetCount).
    /// </summary>
    public static class TetMeshSizeControlExample
    {
        /// <summary>
        /// Meshes a cylinder with curvature-driven interior and boundary sizing, and meshes a box
        /// toward an opt-in target tet count.
        /// </summary>
        public static void Run(out MeshTetrahedralization curvatureWithBoundary, out MeshTetrahedralization targeted)
        {
            DMesh3 cylinder = new CappedCylinderGenerator() {
                BaseRadius = 0.5f,
                TopRadius = 0.5f,
                Height = 1.5f,
                Slices = 24
            }.Generate().MakeDMesh();

            curvatureWithBoundary = new MeshTetrahedralization(cylinder) {
                RelativeAlpha = 12,
                RelativeOffset = 200,
                CurvatureSizingFactor = 0.2,
                BoundaryFollowsSize = true
            };
            curvatureWithBoundary.Compute();

            DMesh3 box = new TrivialBox3Generator() {
                Box = new Box3d(Vector3d.Zero, new Vector3d(1, 1, 1))
            }.Generate().MakeDMesh();

            targeted = new MeshTetrahedralization(box) {
                TargetTetCount = 2000
            };
            targeted.Compute();
        }
    }
}
