using System.Collections.Generic;
using System.Globalization;

namespace g3
{
    public partial class MeshRoundingRepair
    {
        /// <summary>
        /// why IsClean is false: everything that blocks it, eg "2 intersecting pairs, 1 degenerate triangles"; "" if it is true. For a Boolean:
        /// ExactMeshBoolean.Rounding.NotCleanReason. MeshRobustRepair.NotCleanReason(mesh) sees the mesh alone, so it can be "" where this is not: it cannot
        /// know that a part was removed, or that a part is kept that the repair took as too thin (the volume of such a part can be many times the exact one,
        /// see VolumeChange)
        /// </summary>
        public string NotCleanReason {
            get {
                var reasons = new List<string>();
                void add(int count, string what)
                {
                    if (count > 0)
                        reasons.Add(count.ToString(CultureInfo.InvariantCulture) + " " + what);
                }
                if (OutsideRange)
                    reasons.Add("coordinates outside the supported range");
                if (ScaleNotFinite)
                    reasons.Add("scale not finite");
                add(RemainingIntersections, "intersecting pairs");
                add(RemainingDegenerate, "degenerate triangles");
                add(RemainingFalseContacts, "contacts made by the rounding");
                add(crossed_left(), "edges where the solid touches itself with the sheets crossed");
                add(KeptWhenEmptied, "parts kept although too thin for the rounding, as nothing else would be left (their volume is not reliable)");
                add(ScaleDisparity - KeptWhenEmptied, "parts kept that the bound took as thin (scale disparity)");
                add(RemovedResolvable, "parts removed that their coordinates resolve");
                return string.Join(", ", reasons);
            }
        }
    }
}
