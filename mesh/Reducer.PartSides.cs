using System;

namespace g3
{
	public partial class Reducer
	{
        /// <summary>
        /// (internal) false: no check for jumped parts, as before issue 3698 (tests and benchmarks; passes that are checked as a whole at their end,
        /// ReduceToMaxQuadricErrorWithLocalizedReplay: there the surface may also cross a part and leave it again on the other side)
        /// </summary>
        internal bool PreventPartJumps = true;

        /// <summary> (tests, benchmarks) collapses refused because they would have jumped over a part, summed over all reductions of this instance </summary>
        internal long PartJumpsRefused;

        PartSides parts;                // null: at most one part, or the check is off
        // the box of all triangles around a and b after the collapse, from the self-intersection check that has just passed (saves a walk around both; with a twin edge
        // it is the box of both pairs of rings, whose ends lie at the positions of a and b)
        AxisAlignedBox3d newRingBox;
        bool newRingBoxValid;

        void ensure_parts()
        {
            parts = PreventSelfIntersections && PreventPartJumps ? PartSides.Of(mesh) : null;
        }

        /// <summary> (tests) "" if every part has a live triangle of its own as its probe and the point (and the grid) follow it, else the first difference </summary>
        internal string PartProbeDifference()
        {
            return parts == null ? "no parts" : parts.Difference();
        }

        // would collapsing (a, b) to newPos jump over another part of the mesh (or turn its own inside out)?
        bool collapse_jumps_part(int a, int b, Vector3d newPos)
        {
            return parts.CollapseJumps(a, b, newPos, newRingBoxValid ? newRingBox : (AxisAlignedBox3d?)null);
        }
	}
}
