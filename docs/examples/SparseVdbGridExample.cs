using g3;

namespace g3.Examples
{
    /// <summary>
    /// Narrow-band sparse VDB-style SDF workflow: mesh-to-SDF conversion, CSG difference,
    /// morphological dilation beyond the narrow band, and active-leaf Marching Cubes extraction.
    /// </summary>
    public static class SparseVdbGridExample
    {
        /// <summary>
        /// Build two closed primitives on a shared sparse grid, subtract a sphere from a box,
        /// dilate outward, and extract a watertight triangle mesh.
        /// </summary>
        public static DMesh3 Run(double voxelSize = 0.08, int halfWidthVoxels = 3)
        {
            var origin = new Vector3d(-2.0, -2.0, -2.0);
            DMesh3 box = new TrivialBox3Generator {
                Box = new Box3d(Vector3d.Zero, new Vector3d(1.0, 1.0, 1.0))
            }.Generate().MakeDMesh();
            DMesh3 cutter = new Sphere3Generator_NormalizedCube {
                Radius = 0.7,
                EdgeVertices = 12
            }.Generate().MakeDMesh();
            MeshTransforms.Translate(cutter, new Vector3d(0.6, 0.0, 0.0));

            SparseVoxelGrid<double> sdfBox = SparseMeshSdfBuilder.BuildDouble(
                box, voxelSize, halfWidthVoxels, origin);
            SparseVoxelGrid<double> sdfCutter = SparseMeshSdfBuilder.BuildDouble(
                cutter, voxelSize, halfWidthVoxels, origin);

            SparseVoxelGrid<double> carved = SparseLevelSetOps.Difference(sdfBox, sdfCutter);
            SparseVoxelGrid<double> dilated = SparseLevelSetOps.Dilate(carved, voxelSize * 1.5);
            return SparseMarchingCubes.ExtractMesh(dilated);
        }
    }
}
