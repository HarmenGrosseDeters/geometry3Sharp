// The repair moves the sheets of solids that touch apart (SeparateTouchingVertices), because a mesh that touches itself is not clean. An exact boolean reads such contacts as they are, and the gap
// is a deviation there: two cubes that touch along an edge lost 3e-5 of their volume. So SolidBooleanPipeline puts the vertices of its copy back to where they touched.
using System.Collections.Generic;
using g3;

namespace gs
{
    public partial class MeshRobustRepair
    {
        // the vertices the last Apply() moved apart, in its working frame: where each went -> where it was
        readonly Dictionary<Vector3d, Vector3d> movedApart = new Dictionary<Vector3d, Vector3d>();

        /// <summary>
        /// After Apply(): moves the vertices of Mesh that the repair moved apart, and that nothing moved since, back to the point where their sheets touch. The mesh is closed as before, but it touches
        /// itself there, so it is no longer clean in the sense of NotCleanReason: only for a copy that goes into an exact boolean. Returns the number of vertices.
        /// </summary>
        internal static bool KeepGap;
        internal static int Closed;
        internal int CloseContacts()
        {
            int count = 0;
            if (KeepGap) return count;      // (run branch)
            if (movedApart.Count == 0)
                return count;
            // (a power of two: exact)
            foreach (int vid in Mesh.VertexIndices())
                if (movedApart.TryGetValue(LastFrameScale * Mesh.GetVertex(vid), out Vector3d at)) {
                    Mesh.SetVertex(vid, (1 / LastFrameScale) * at);
                    ++count; ++Closed;
                }
            return count;
        }

        // (moved a second time by a later round: back to the first place)
        internal void remember_contact(Vector3d from, Vector3d to)
        {
            movedApart[to] = movedApart.TryGetValue(from, out Vector3d first) ? first : from;
        }
    }
}
