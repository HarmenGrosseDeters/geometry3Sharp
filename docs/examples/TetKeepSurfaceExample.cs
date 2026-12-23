using g3;
using gs;

namespace g3.Examples
{
    /// <summary>
    /// Tets that fill the input itself instead of an alpha wrap (MeshTetrahedralization.KeepInputSurface): sharp edges stay, a box needs a handful of tets.
    /// </summary>
    public static class TetKeepSurfaceExample
    {
        /// <summary> Meshes a flat plate, 10 x 6 x 0.5; null if the input is refused (see MeshTetrahedralization.Status and Error). </summary>
        public static TetMesh3 Run(out double volumeDrift)
        {
            var box = new Box3d(Vector3d.Zero, new Vector3d(5, 3, 0.25));
            DMesh3 plate = new TrivialBox3Generator() { Box = box }.Generate().MakeDMesh();

            var tet = new MeshTetrahedralization(plate) { KeepInputSurface = true };
            volumeDrift = double.NaN;
            if (!tet.Compute())
                return null;

            volumeDrift = tet.Fidelity.VolumeDrift;
            return tet.Result;
        }
    }
}
