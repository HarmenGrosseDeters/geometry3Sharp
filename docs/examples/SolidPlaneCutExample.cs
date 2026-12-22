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
    }
}
