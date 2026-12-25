using g3;
using gs;

namespace g3.Examples
{
    /// <summary> Cut a closed solid with a plane into two closed solids. The input is not changed. </summary>
    public static class SolidPlaneCutExample
    {
        public static SolidPlaneCut Run(DMesh3 solid, Vector3d origin, Vector3d normal)
        {
            var cut = new SolidPlaneCut(solid, origin, normal);
            if (!cut.Compute())
                throw new System.InvalidOperationException(cut.Status + ": " + cut.Error);      // eg OpenInput: repair the mesh first
            return cut;      // cut.Kept: the side the normal points away from; cut.Removed: the other side; either may be empty
        }

        /// <summary>
        /// Enables triangle groups on a copy of the solid before cutting so SolidPlaneCut assigns
        /// a fresh positive CutGroupID to all newly created cut-face triangles on both halves.
        /// </summary>
        public static SolidPlaneCut CutWithGroupTag(DMesh3 solid, Vector3d origin, Vector3d normal)
        {
            var copy = new DMesh3(solid, bCompact: true);
            if (!copy.HasTriangleGroups)
                copy.EnableTriangleGroups(0);

            var cut = new SolidPlaneCut(copy, origin, normal) { ComputeRemoved = true };
            if (!cut.Compute() || cut.Status != SolidPlaneCut.CutStatus.Success)
                throw new System.InvalidOperationException(cut.Status + ": " + cut.Error);
            return cut;      // cut.CutGroupID > 0 tags the cut cap triangles; cut.KeptKind / cut.RemovedKind report HalfKind
        }

        /// <summary> Cuts the same solid independently with several planes in parallel via SolidPlaneCut.CutEach. </summary>
        public static SolidPlaneCut[] CutMultiplePlanes(DMesh3 solid)
        {
            var origins = new[] { Vector3d.Zero, Vector3d.Zero };
            var normals = new[] { Vector3d.AxisX, Vector3d.AxisY };
            return SolidPlaneCut.CutEach(solid, origins, normals, computeRemoved: true);
        }
    }
}
