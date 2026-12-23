using g3;
using gs;

namespace g3.Examples
{
    /// <summary>
    /// Tets of a finely meshed ball within a tolerance of its surface (MeshTetrahedralization.SurfaceTolerance): far fewer than from the alpha wrap, which stays the fallback.
    /// </summary>
    public static class TetSurfaceToleranceExample
    {
        /// <summary> usedFallback: the input did not suit the tolerance and the wrap ran (MeshTetrahedralization.SurfaceToleranceRefusal says why); null if that failed too </summary>
        public static TetMesh3 Run(out bool usedFallback)
        {
            DMesh3 ball = new Sphere3Generator_NormalizedCube() { Radius = 10, EdgeVertices = 12 }.Generate().MakeDMesh();

            var tet = new MeshTetrahedralization(ball) { SurfaceTolerance = 0.005 };    // 0.5 % of the bounding box diagonal
            bool ok = tet.Compute();
            usedFallback = tet.SurfaceToleranceRefusal != null;
            return ok ? tet.Result : null;
        }
    }
}
