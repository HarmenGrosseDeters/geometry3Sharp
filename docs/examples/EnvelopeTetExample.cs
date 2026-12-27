using g3;
using gs;

namespace g3.Examples
{
    /// <summary>
    /// Tets inside a ball with a hollow in it, directly on its surface (MeshEnvelopeTetrahedralization, experimental): the border stays within a tolerance, the hollow stays empty.
    /// </summary>
    public static class EnvelopeTetExample
    {
        /// <summary> null if the tets missed a limit; why then says which one </summary>
        public static TetMesh3 Run(out string why)
        {
            DMesh3 ball = new Sphere3Generator_NormalizedCube() { Radius = 10, EdgeVertices = 10 }.Generate().MakeDMesh();
            DMesh3 hollow = new Sphere3Generator_NormalizedCube() { Radius = 6, EdgeVertices = 8 }.Generate().MakeDMesh();
            hollow.ReverseOrientation();        // (its faces look into the empty space)
            new MeshEditor(ball).AppendMesh(hollow);

            var tet = new MeshEnvelopeTetrahedralization(ball) { Tolerance = 0.002 };    // 0.2 % of the bounding box diagonal
            bool ok = tet.Compute();
            why = tet.Error;
            return ok ? tet.Result : null;
        }
    }
}
