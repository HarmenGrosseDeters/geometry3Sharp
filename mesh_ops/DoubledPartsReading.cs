using g3;

namespace gs
{
    /// <summary>
    /// A solid as an operation takes it: the mesh itself, or a copy with one side of the parts that it stores with both sides of every triangle (DoubledParts, #3729), which would be nothing for
    /// the operation. SolidBooleanPipeline has its own way (DoubledPartsMode), because it can also refuse such an input
    /// </summary>
    internal sealed class DoubledPartsReading
    {
        /// <summary> the mesh that was read </summary>
        public readonly DMesh3 Given;
        /// <summary> the mesh to work on. Triangles and vertices keep their ids </summary>
        public readonly DMesh3 Mesh;
        /// <summary> the parts, or null if there are none </summary>
        public readonly SolidBooleanDoubledInput Doubled;

        /// <summary> oneSide false: the parts are named only </summary>
        public DoubledPartsReading(DMesh3 mesh, bool oneSide, int index = 0)
        {
            Given = mesh;
            DoubledParts parts = mesh == null || DoubledParts.NoRepeats(mesh) ? null : DoubledParts.Find(mesh, SolidBooleanPipeline.DoubledMaxOpenShare);
            Doubled = parts == null ? null : SolidBooleanPipeline.DoubledEntry(index, parts, oneSide && parts.Any);
            Mesh = Doubled != null && Doubled.ReadOneSide ? parts.OneSide(mesh) : mesh;
        }
    }
}
